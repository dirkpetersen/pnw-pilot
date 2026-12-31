"""teslanet3pnw: Jetlink over a USB Ethernet adapter in the Tesla. A made /sys tree, and real TCP and the real jetlink_shadowd loop over the loopback."""
import contextlib
import json
import re
import shutil
import socket
import threading
import time
from types import SimpleNamespace

import pytest

from jetlink import protocol as P
from jetlink.transport.tcp import TcpTransport
from opendbc.car.structs import car
from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.selfdrive.modeld import modeld
from openpilot.system.jetlink_pnw import adapter as J, net, shadowd, tap
from openpilot.system.jetlink_pnw.tests.loopback import SPEC, Server, wait_for
from openpilot.system.manager.process import ensure_running
from openpilot.system.manager.process_config import JetlinkProcess, managed_processes

LIGHTNING = ("ford", "FORD_F_150_LIGHTNING_MK1")
TESLA = ("tesla", "TESLA_MODEL_S_HW3")
LOOPBACKS = ("lo", "loopback0")   # the second one: WSL 2 with mirrored networking
PANDA_PORT = "devices/platform/soc/a600000.ssusb/a600000.dwc3/xhci-hcd.1.auto"
MODEM_PORT = "devices/platform/soc/a800000.ssusb/a800000.dwc3/xhci-hcd.0.auto"


class Sys:
  """/sys as on the comma: the interfaces it has today (2026-12-28), and what a test plugs in."""
  def __init__(self, root):
    self.root, self.net = root, root / "class/net"
    self.net.mkdir(parents=True)
    for name in ("lo", "ppp0", "tailscale0", "rmnet_ipa0"):
      (self.net / name).mkdir()
    self.plug("wlan0", "icnss", "devices/platform/soc/18800000.qcom,icnss")
    self.plug("wwan0", "qmi_wwan", f"{MODEM_PORT}/usb1/1-1/1-1:1.4")

  def plug(self, name="eth0", driver="r8152", device=f"{PANDA_PORT}/usb4/4-1/4-1.2/4-1.2:1.0", usb=5000, speed=1000, carrier=1):
    self.driver, self.device = self.root / "bus/drivers" / driver, self.root / device
    self.driver.mkdir(parents=True, exist_ok=True)
    self.device.mkdir(parents=True)
    (self.device / "driver").symlink_to(self.driver)
    (self.device.parent / "speed").write_text(f"{usb}\n")
    (self.net / name).mkdir()
    (self.net / name / "device").symlink_to(self.device)
    self.write(name, flags="0x1003", speed=speed, carrier=carrier)

  def write(self, name, **files):
    for file, text in files.items():
      (self.net / name / file).write_text(f"{text}\n")

  def unplug(self, name="eth0"):
    shutil.rmtree((self.net / name / "device").resolve())
    shutil.rmtree(self.net / name)


@pytest.fixture
def sys_(tmp_path, monkeypatch):
  s = Sys(tmp_path / "sys")
  monkeypatch.setattr(net, "INTERFACES", s.net)
  return s


def set_car(who):
  Params().put("CarParams", car.CarParams.new_message(brand=who[0], carFingerprint=who[1]).to_bytes(), block=True)


@pytest.fixture
def tesla(sys_, tmp_path, monkeypatch):
  """A started Tesla with its panda, the toggle OFF; the log lines."""
  for name in ("READY", "DRIVES", "REFUSED", "DRAW_CUT", "LOST"):
    monkeypatch.setattr(J, name, tmp_path / name)
  usb = tmp_path / "usb/1-1"
  usb.mkdir(parents=True)
  (usb / "idVendor").write_text("3801\n")
  (usb / "idProduct").write_text("ddcc\n")
  monkeypatch.setattr(J, "USB_DEVICES", tmp_path / "usb")
  monkeypatch.setattr(J, "_last_block", "off")
  lines = []

  class Log:
    def __getattr__(self, name):
      return lambda msg, *args, **kw: lines.append(msg % args if args else msg)
  monkeypatch.setattr(J, "_log", Log)
  monkeypatch.setattr(net, "_log", Log)
  Params().put_bool("DisableJetlink", False, block=True)
  set_car(TESLA)
  return SimpleNamespace(params=Params(), lines=lines, sys=sys_)


# -- the adapter ----------------------------------------------------------------------

@pytest.mark.parametrize("name, driver", [("eth0", "r8152"), ("enx001122334455", "ax88179_178a"), ("usb0", "cdc_ncm"), ("eth1", "cdc_ether")])
def test_the_adapter_is_found_by_its_driver_whatever_its_name(sys_, name, driver):
  assert net.find() is None, "wlan0 and the modem are none"
  sys_.plug(name, driver)
  assert net.find() == name
  sys_.unplug(name)
  assert net.find() is None


@pytest.mark.parametrize("driver, device", [
  ("rndis_host", f"{MODEM_PORT}/usb1/1-1/1-1:1.0"), ("cdc_ether", f"{MODEM_PORT}/usb1/1-1/1-1:1.0"), ("cdc_ncm", f"{MODEM_PORT}/usb2/2-1/2-1:1.0"),
  ("configfs-gadget", "devices/platform/soc/a600000.ssusb/a600000.dwc3/gadget"), ("qmi_wwan", f"{PANDA_PORT}/usb4/4-1/4-1:1.4")])
def test_the_modem_and_a_gadget_are_no_adapter(sys_, driver, device):
  sys_.plug("usb0", driver, device)
  assert net.find() is None


@pytest.mark.parametrize("usb, speed, says", [
  (5000, 1000, None), (5000, 2500, None), (5000, -1, None), (10000, 1000, None), (5000, 100, "only 100 Mbit/s"), (5000, 10, "only 10 Mbit/s"),
  (480, 1000, "USB 2"), (480, 100, "USB 2"), (12, 1000, "USB 2")])
def test_a_slow_adapter_is_said(sys_, usb, speed, says):
  sys_.plug(usb=usb, speed=speed)
  assert (says in net.too_slow("eth0")) if says else net.too_slow("eth0") == ""
  sys_.unplug()
  assert net.too_slow("eth0") == "", "not known is not slow"


def test_nobody_is_there(sys_, monkeypatch):
  up = [True]
  monkeypatch.setattr(net, "is_set_up", lambda name: up[0])
  assert net.nobody()
  sys_.plug()
  assert not net.nobody()
  sys_.write("eth0", carrier=0)
  assert net.nobody()
  up[0] = False
  assert not net.nobody(), "an adapter that cannot be set up is a failure"


# -- its address ----------------------------------------------------------------------

@pytest.fixture
def commands(monkeypatch):
  """The commands of set_up(), and which of them fails: its first word, with a return code or an exception."""
  now = SimpleNamespace(asked=[], up=False, bad={}, works=True)

  def run(cmd, **kw):
    assert cmd[:2] == ["sudo", "-n"] and kw["timeout"] and "shell" not in kw
    now.asked.append(" ".join(cmd[2:]))
    what = now.bad.get(cmd[2])
    if isinstance(what, Exception):
      raise what
    now.up = now.works and not what and cmd[2:5] == ["ip", "-4", "addr"]
    return SimpleNamespace(returncode=what or 0, stderr="it says no\n" if what else "")
  monkeypatch.setattr(net, "is_set_up", lambda name: now.up)
  monkeypatch.setattr(net, "subprocess", SimpleNamespace(run=run, TimeoutExpired=net.subprocess.TimeoutExpired))
  return now


def test_the_address_is_for_this_boot_only_and_without_a_route(tesla, commands):
  tesla.sys.plug()
  net.set_up("eth0")
  assert commands.asked == ["nmcli device set eth0 managed no", "sysctl -qw net.ipv6.conf.eth0.disable_ipv6=1", "ip link set dev eth0 up",
                            "ip -4 addr replace 169.254.60.1/16 dev eth0"]
  net.set_up("eth0")
  assert len(commands.asked) == 4, "once"
  commands.up = False   # the hub was loose, or NetworkManager took the address
  net.set_up("eth0")
  assert len(commands.asked) == 8 and len(tesla.lines) == 2


@pytest.mark.parametrize("which", ["nmcli", "sysctl", "ip", "all work, but no address"])
@pytest.mark.parametrize("how", [4, net.subprocess.TimeoutExpired("x", 5)])
def test_a_failed_command_says_which_and_why(tesla, commands, which, how):
  commands.bad[which], commands.works = how, False
  with pytest.raises(OSError, match="did not keep" if "all" in which else which) as e:
    net.set_up("eth0")
  assert "all" in which or ("it says no" if how == 4 else "did not end") in str(e.value)


def test_the_state_of_a_real_interface(monkeypatch):
  """lo is up, with another address."""
  assert not net.is_set_up("lo") and not net.is_set_up("nothing")
  monkeypatch.setattr(net, "ADDRESS", "127.0.0.1")
  assert net.is_set_up("lo")


def test_an_interface_that_is_down_is_not_set_up(sys_, monkeypatch):
  monkeypatch.setattr(net, "ADDRESS", "127.0.0.1")
  sys_.write("lo", flags="0x8")
  assert not net.is_set_up("lo")
  sys_.write("lo", flags="0x9")
  assert net.is_set_up("lo")


# -- the dial -------------------------------------------------------------------------

@pytest.fixture
def cable(tesla, monkeypatch):
  """The adapter is `lo`, and the computer dials 127.0.0.1. dial(): a new connection."""
  from jetlink.transport import tcp
  with socket.socket() as s:
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
  monkeypatch.setattr(tcp, "DEFAULT_PORT", port)
  monkeypatch.setattr(tcp, "_tune", tcp._tune)   # net_link() replaces it: back again after the test
  monkeypatch.setattr(net, "ADDRESS", "127.0.0.1")
  monkeypatch.setattr(net, "PEERS", net.ipaddress.ip_network("127.0.0.0/8"))
  monkeypatch.setattr(net, "POLL_S", .02)
  came_in_on = net.came_in_on
  monkeypatch.setattr(net, "came_in_on", lambda conn: "lo" if came_in_on(conn) in LOOPBACKS else "another")
  (tesla.sys.net / "lo").rmdir()
  tesla.sys.plug("lo")
  socks = []
  tesla.waits = []

  def dial():
    for _ in range(200):
      try:
        socks.append(socket.create_connection(("127.0.0.1", port), timeout=5))
        return socks[-1]
      except ConnectionRefusedError:
        time.sleep(.02)
    pytest.fail("nobody listens")
  tesla.dial, tesla.port = dial, port
  yield tesla
  for s in socks:
    s.close()


def closed(sock) -> bool:
  sock.settimeout(5)
  try:
    return sock.recv(1) == b""
  except ConnectionResetError:
    return True


@contextlib.contextmanager
def taking(w):
  """take_dial() in a thread, as jetlink_shadowd calls it. The list of what it took."""
  took, stop = [], []

  def waits():
    w.waits.append(1)
    if stop:
      raise OSError("the test is over")

  def loop():
    with contextlib.suppress(OSError):
      took.append(net.take_dial(waits))
  t = threading.Thread(target=loop)
  t.start()
  try:
    yield took
  finally:
    stop.append(1)
    t.join(10)
    for conn in took:
      conn.close()
    assert not t.is_alive()


def test_one_dial_is_taken_and_then_nobody_listens(cable):
  """The computer drops a connection that stays silent for 5 s, so none may wait in a queue, and it never holds two."""
  with taking(cable) as took:
    wait_for(lambda: cable.waits)
    sock = cable.dial()
    wait_for(lambda: took)
    conn = took[0]
    assert conn.getpeername() == sock.getsockname() and conn.gettimeout() is None and conn.getblocking()
    with pytest.raises(ConnectionRefusedError):
      socket.create_connection(("127.0.0.1", cable.port), timeout=5)
    options = [conn.getsockopt(socket.IPPROTO_TCP, o) for o in (socket.TCP_KEEPIDLE, socket.TCP_KEEPINTVL, socket.TCP_KEEPCNT, socket.TCP_USER_TIMEOUT)]
    assert options == [2, 1, 3, 5000], "a pulled cable is found out"
    assert conn.getsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE) and conn.getsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY), "Jetlink does not here"


def test_the_kernel_sizes_the_send_buffer(cable, monkeypatch):
  """Once set, the size is cut to wmem_max (AGNOS: 458752, about one frame) and does not grow any more."""
  from jetlink.client import JetlinkClient
  monkeypatch.setattr(JetlinkClient, "hello", lambda self: None)
  with taking(cable) as took:
    wait_for(lambda: cable.waits)
    cable.dial()
    wait_for(lambda: took)
    before = took[0].getsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF)
    monkeypatch.setattr(net, "take_dial", lambda waits: took[0])
    shadowd.net_link(J._log(), None).open()
    assert took[0].getsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF) == before


def test_it_listens_on_its_own_address_only(cable):
  with taking(cable):
    wait_for(lambda: cable.waits)
    with pytest.raises(ConnectionRefusedError):
      socket.create_connection(("127.0.0.2", cable.port), timeout=5)


@pytest.mark.parametrize("why", ["address", "interface"])
def test_a_foreign_dial_is_refused_and_the_computer_still_gets_in(cable, monkeypatch, why):
  """The kernel takes a packet for our address from Wi-Fi too."""
  real, seen = net.came_in_on, []
  if why == "address":
    monkeypatch.setattr(net, "PEERS", net.ipaddress.ip_network("127.0.0.1/32"))
  else:
    monkeypatch.setattr(net, "came_in_on", lambda conn: seen.append(1) or ("wlan0" if len(seen) == 1 else real(conn)))
  with taking(cable) as took:
    wait_for(lambda: cable.waits)
    with socket.create_connection(("127.0.0.1", cable.port), timeout=5, source_address=("127.0.0.7", 0)) as bad:
      assert closed(bad) and not took
    good = cable.dial()
    wait_for(lambda: took)
    assert took[0].getpeername() == good.getsockname() and sum("refused a dial" in line for line in cable.lines) == 1


def test_only_the_link_local_net_may_dial():
  assert str(net.PEERS) == "169.254.0.0/16" and net.ipaddress.ip_address(net.ADDRESS) in net.PEERS


def test_the_kernel_says_the_interface():
  with TcpTransport.listen("127.0.0.1", 0) as listener, socket.create_connection(listener.getsockname()):
    with listener.accept()[0] as conn:
      assert net.came_in_on(conn) in LOOPBACKS


def test_no_adapter_is_an_error(cable):
  cable.sys.unplug("lo")
  with pytest.raises(OSError, match="no network adapter"):
    net.take_dial(lambda: None)


# -- who may run ----------------------------------------------------------------------

def test_in_the_tesla_only_shadowd_runs_and_only_with_an_adapter(tesla):
  p = tesla.params
  assert J.should_run(True, p, None) is False and J.ui_text(True, p) == net.NO_ADAPTER and J.ui_mark(p) is None
  tesla.sys.plug()
  assert J.should_run(True, p, None) is True and J.owner_should_run(True, p, None) is False
  assert J.start_block(True, p) == "not supported on this car", "the USB lock itself"
  assert J.should_run(False, p, None) is False and "waiting for the car to start" in J.ui_text(False, p)
  tesla.sys.unplug()
  assert J.should_run(True, p, None) is False
  tesla.sys.plug()
  p.put_bool("DisableJetlink", True, block=True)
  assert J.should_run(True, p, None) is False and J.ui_mark(p) is None and J.ui_text(True, p) == "off"


@pytest.mark.parametrize("panda", [True, False])
@pytest.mark.parametrize("adapter", [True, False])
@pytest.mark.parametrize("who, started, usb", [(TESLA, True, False), (TESLA, False, False), (("ford", "FORD_ESCAPE_MK4"), True, False), (("", ""), True, False),
                                               (None, True, False), (LIGHTNING, True, True), (LIGHTNING, False, False)])
def test_manager_starts_jetlinkd_only_in_the_truck(tesla, monkeypatch, who, started, usb, adapter, panda):
  """The Tesla's panda is on this port: it is missing for a moment at its start and after a bad contact, and jetlinkd may not run then either."""
  if adapter:
    tesla.sys.plug()
  if not panda:
    monkeypatch.setattr(J, "PANDA_USB_IDS", frozenset())
  set_car(who) if who else tesla.params.remove("CarParams")
  runs = []
  monkeypatch.setattr(JetlinkProcess, "start", lambda self: runs.append(self.name))
  monkeypatch.setattr(J, "_hooks", SimpleNamespace(should_run=lambda *a: True, status=lambda: None, reason=lambda: None))
  procs = [managed_processes[n] for n in ("jetlinkd", "jetlink_shadowd")]
  for p in procs:
    monkeypatch.setattr(p, "enabled", True)
  ensure_running(procs, started, params=tesla.params, CP=None)
  assert runs == (["jetlinkd", "jetlink_shadowd"] if usb and not panda else ["jetlink_shadowd"] if who == TESLA and started and adapter else [])


def test_a_lock_that_fails_keeps_jetlinkd_off(tesla):
  tesla.params.put("CarParams", b"garbage", block=True)
  assert J.owner_should_run(True, tesla.params, None) is False
  assert J.should_run(True, tesla.params, None) is False and any("start lock failed" in line for line in tesla.lines)


def test_a_jetlink_that_does_not_load_is_said(tesla, monkeypatch):
  tesla.sys.plug()
  monkeypatch.setattr(J, "_hooks", J._Off("jetlink_repo is empty"))
  assert J.should_run(True, tesla.params, None) is False and J.ui_text(True, tesla.params) == "jetlink_repo is empty" and J.ui_mark(tesla.params) == "dropped"


# -- all of it, with nothing near the USB port ----------------------------------------------

@pytest.fixture
def no_usb(monkeypatch):
  """Everything of Jetlink's that writes to the port, starts its root helper or asks jetlinkd. The list of what was touched must stay empty."""
  from jetlink.comma import gadget, lending, port, root
  from jetlink.transport import ffs
  touched = []

  def forbid(where, name):
    monkeypatch.setattr(where, name, lambda *a, **kw: touched.append(f"{where.__name__}.{name}") or pytest.fail(touched[-1]))
  for where, names in ((root, ("run",)), (lending, ("borrow", "_listen")), (gadget, ("wait_for_host", "note_link", "_write")),
                       (ffs, ("FfsTransport",)), (port.Port, ("__init__",)), (J, ("_owner_class", "main"))):
    for name in names:
      forbid(where, name)

  def run(cmd, *a, **kw):
    touched.append(f"subprocess {cmd}")
    raise AssertionError(touched[-1])
  monkeypatch.setattr("subprocess.Popen", run)
  return touched


class Ear(TcpTransport):
  """Keeps the hellos, each with the time since the dial."""
  def __init__(self, hellos, sock):
    super().__init__(sock)
    self.hellos, self.at = hellos, time.monotonic()

  def recv(self, *args, **kw):
    msg = super().recv(*args, **kw)
    if msg.msg_type == P.Msg.HELLO_REQ:
      self.hellos.append((time.monotonic() - self.at, json.loads(bytes(msg.payload))))
    return msg


class Computer(Server):
  """Loopback's server, but it dials the comma, again and again like Jetlink's --dial."""
  def __init__(self, w, **kw):
    self.w, self.stop, self.sock, self.hellos = w, False, None, []
    super().__init__(**kw)

  def close(self):
    self.stop = True
    super().close()

  def close_clients(self):
    if self.stop and self.sock is not None:
      self.sock.close()

  def _serve(self):
    from jetlink.transport.base import LinkError
    while not self.stop:
      try:
        self.sock = Ear(self.hellos, socket.create_connection(("127.0.0.1", self.w.port), timeout=5))
      except OSError:
        time.sleep(.02)
        continue
      self.connections += 1
      try:
        while self._answer(self.sock):
          pass
      except (LinkError, OSError):
        pass   # the comma left, or the test closed it
      finally:
        self.sock.close()


@pytest.fixture
def run(cable, no_usb, tmp_path, monkeypatch):
  """The real shadowd.run() with Jetlink's real open_link(), which gets its model from an index file. `with run():`"""
  from jetlink.comma import gadget
  from jetlink.registry.index import SCHEMA
  from jetlink.openpilot.parts import for_this_process
  op = J.adapter()
  monkeypatch.setattr(type(op), "model_root", lambda self: tmp_path)
  monkeypatch.setattr(gadget, "SERVER", tmp_path / "server.json")
  index = for_this_process(op).models.index_path()
  index.parent.mkdir(parents=True)
  index.write_text(json.dumps({"schema": SCHEMA, "models": [{"ref": "b" * 40, "name": "big", "oid": SPEC.sha256, "size": SPEC.nbytes}]}))
  monkeypatch.setattr(shadowd, "RETRY_MIN_S", .05)
  monkeypatch.setattr(shadowd, "RETRY_MAX_S", .2)
  monkeypatch.setattr(shadowd, "PORT_POLL_S", .02)
  monkeypatch.setattr(shadowd, "FRAME_TIMEOUT_MS", 50)
  stop, beat = [], J.beat

  class Stop(KeyboardInterrupt):
    pass

  def stopping(real):
    def call(*args):
      if stop:
        raise Stop
      return real(*args)
    return call
  monkeypatch.setattr(J, "beat", stopping(beat))
  monkeypatch.setattr(net, "find", stopping(net.find))
  monkeypatch.setattr(net, "take_dial", stopping(net.take_dial))

  def loop():
    try:
      shadowd.run()
    except Stop:
      pass
  cable.thread = threading.Thread(target=loop, daemon=True)
  cable.start = cable.thread.start
  yield cable
  stop.append(1)
  cable.thread.join(20)
  assert not cable.thread.is_alive() and not J.READY.exists() and no_usb == []


def frame(frame_id):
  msg = messaging.new_message("customReserved16", valid=True)
  f = msg.customReserved16
  f.frameId, f.timestampEof, f.frame, f.vEgo = frame_id, time.monotonic_ns(), bytes(SPEC.warped_nbytes), 10.
  f.desire, f.trafficConvention, f.actionT, f.steeredCurvature = [0.] * 8, [1., 0.], [.2, .5], 0.
  return msg


def answers(pm, sock, first, n=3):
  """Frames until so many good answers came."""
  good, end = 0, time.monotonic() + 30
  while good < n:
    assert time.monotonic() < end, "no answers"
    pm.send("customReserved16", frame(first))
    first += 1
    msg = messaging.recv_one_or_none(sock)
    good += msg is not None and not msg.customReserved7.answer.dropReason and msg.customReserved7.answer.bigAcceleration > 0
    time.sleep(.01)
  return first


def test_the_computer_dials_frames_go_and_nothing_touches_the_usb_port(run):
  """The most important one: `no_usb` fails for the gadget, the port role, the current limit, `udc apply` and jetlinkd."""
  run.start()
  p = run.params
  wait_for(lambda: J.ui_text(True, p).startswith(net.WAITS))
  assert J.ui_mark(p) == "no link" and not J.link_is_up()
  sock, pm = messaging.sub_sock("customReserved7", timeout=20), messaging.PubMaster(["customReserved16"])
  computer = Computer(run)
  wait_for(J.link_is_up)
  J.tell_refused("")
  first = answers(pm, sock, 1)
  assert J.ui_text(True, p).startswith("the small model drives: connected, ") and J.ui_mark(p) == "ready" and p.get("JetlinkProgress") is None

  assert computer.hellos[0][1]["client"]["link"] == {"kind": "tcp"}, "the server shows it"
  with pytest.raises(ConnectionRefusedError):   # one connection at a time
    socket.create_connection(("127.0.0.1", run.port), timeout=5)

  computer.close()   # the program ends, and starts again
  wait_for(lambda: not J.link_is_up())
  computer = Computer(run)
  first = answers(pm, sock, first)
  computer.close()


def test_a_dead_link_without_a_word_ends_at_the_frame_limit_and_the_next_dial_is_taken(run, monkeypatch):
  """A pulled cable sends no end of the connection: here the computer just says nothing more, and the connection stays open."""
  run.start()
  monkeypatch.setattr(shadowd, "ANSWER_S", .3)
  dead = Computer(run, fault=lambda frame_id, server: "silent" if server.frames > 3 else None)
  sock, pm = messaging.sub_sock("customReserved7", timeout=20), messaging.PubMaster(["customReserved16"])
  first = answers(pm, sock, 1)
  dead.stop = True   # it does not dial again
  start = time.monotonic()
  while J.link_is_up():
    pm.send("customReserved16", frame(first := first + 1))
    time.sleep(.01)
  assert time.monotonic() - start < 5
  alive = Computer(run)
  answers(pm, sock, first + 1)
  assert alive.connections >= 1
  alive.close()
  dead.close()


def test_the_hello_comes_at_once_and_no_dial_waits_while_shadowd_is_not_ready(run, monkeypatch):
  """The computer drops a connection that stays silent for 5 s. Here open_link() is slow, and then shadowd pauses after a failure."""
  from jetlink.openpilot import link
  opens, go = [], threading.Event()

  def slow(*args, **kw):
    opens.append(1)
    go.wait(20)
    raise RuntimeError("no model")
  monkeypatch.setattr(link, "open_link", slow)
  monkeypatch.setattr(shadowd, "RETRY_MIN_S", 60.)
  run.start()
  computer = Computer(run)
  try:
    wait_for(lambda: opens)
    assert len(computer.hellos) == 1 and computer.hellos[0][0] < 1 and J.ui_mark(run.params) == "ready"
    assert J.ui_text(True, run.params).startswith("the computer gets ready")
    go.set()
    wait_for(lambda: "no model" in J.ui_text(True, run.params))
    assert J.ui_mark(run.params) == "dropped"
    with pytest.raises(ConnectionRefusedError):
      socket.create_connection(("127.0.0.1", run.port), timeout=5)
    run.sys.write("lo", carrier=0)   # the cable is out: no failure any more, as an empty port in the truck
    wait_for(lambda: J.ui_mark(run.params) == "no link")
  finally:
    go.set()
    computer.close()


def test_a_slow_network_gets_to_the_frame_loop(run):
  run.sys.write("lo", speed=100)
  shadows, real = [], shadowd.serve
  try:
    shadowd.serve = lambda shadow, *a: shadows.append(shadow) or real(shadow, *a)
    run.start()
    computer = Computer(run)
    wait_for(lambda: shadows)
    computer.close()
  finally:
    shadowd.serve = real
  assert "100 Mbit/s" in shadows[0].network


def test_a_replug_in_the_wait_sets_the_address_again(run, commands):
  run.start()
  wait_for(lambda: run.waits is not None and J.ui_text(True, run.params).startswith(net.WAITS) or commands.asked)
  wait_for(lambda: len(commands.asked) >= 4)
  commands.up = False
  wait_for(lambda: len(commands.asked) >= 8)


def test_an_adapter_that_cannot_be_set_up_is_an_error_on_the_screen(run, commands):
  commands.bad["nmcli"] = 4
  run.start()
  wait_for(lambda: J.ui_mark(run.params) == "dropped")
  assert re.search("error .*nmcli device set lo managed no. failed: it says no", J.ui_text(True, run.params))


def test_only_the_network_link_goes_past_the_gadget(monkeypatch):
  """The truck's link is Jetlink's own class, as before."""
  from jetlink.openpilot import link
  made = []
  monkeypatch.setattr(link, "Link", lambda *a, **kw: made.append((a, kw)) or pytest.fail("enough"))
  set_car(LIGHTNING)
  with pytest.raises(pytest.fail.Exception):
    shadowd.run()
  assert len(made) == 1 and made[0][1] == {"name": "shadow"}


# -- modeld ---------------------------------------------------------------------------

def test_modeld_has_a_tap_only_with_an_adapter(tesla, monkeypatch):
  cp = car.CarParams.new_message(brand=TESLA[0], carFingerprint=TESLA[1]).as_reader()
  made = []
  monkeypatch.setattr(tap, "FrameTap", lambda: made.append(1) or "tap")
  assert modeld.jetlink_tap(cp) is None and not made
  tesla.sys.plug()
  assert modeld.jetlink_tap(cp) == "tap"
  tesla.params.put_bool("DisableJetlink", True, block=True)
  assert modeld.jetlink_tap(cp) is None and len(made) == 1


# -- the mark and the row ---------------------------------------------------------------

@pytest.mark.parametrize("progress, mark, row", [
  (None, "no link", "jetlink_shadowd is starting, or it is dead"),
  ({"stage": "connect", "msg": net.WAITS}, "no link", net.WAITS),
  ({"stage": "load", "msg": "the computer gets ready"}, "ready", "the computer gets ready"),
  ({"stage": "build", "msg": ""}, "ready", "build"),
  ({"stage": "failed", "msg": "no answer"}, "dropped", "error no answer"),
  ({"stage": "new", "msg": "?"}, "dropped", "?")])
def test_without_a_link_the_mark_and_the_row_follow_shadowd(tesla, progress, mark, row):
  tesla.sys.plug()
  J.tell_refused("")
  if progress:
    tesla.params.put("JetlinkProgress", progress, block=True)
  assert J.ui_mark(tesla.params) == mark and J.ui_text(True, tesla.params) == row
  tesla.sys.write("eth0", speed=100)
  assert J.ui_text(True, tesla.params).startswith(f"{row}; the network runs at only 100 Mbit/s")
  tesla.sys.unplug()
  assert J.ui_mark(tesla.params) is None and J.ui_text(True, tesla.params) == net.NO_ADAPTER


def test_with_a_link_it_is_as_in_the_truck(tesla):
  p = tesla.params
  tesla.sys.plug()
  J.tell_refused("")
  for text, mark in ((J.RUNS, "runs"), (J.GETS_READY, "ready"), (J.SLOW, "slow"), (J.COME_LATE, "slow"), ("not finite", "dropped")):
    J.beat(text)
    assert J.ui_mark(p) == mark and J.ui_text(True, p) == f"the small model drives: connected, {text}"
  tesla.sys.write("eth0", speed=100)
  J.beat(J.RUNS)
  assert "only 100 Mbit/s" in J.ui_text(True, p)
  tesla.sys.write("eth0", speed=1000)
  J.tell_drives(True)
  assert J.ui_mark(p) == "drives" and J.ui_text(True, p) == f"{J.BIG_DRIVES}: connected, {J.RUNS}"


def test_a_hub_that_came_after_the_start_is_said(tesla):
  """modeld made no tap then."""
  tesla.sys.plug()
  J.beat(shadowd.NO_FRAMES)
  assert J.ui_mark(tesla.params) == "dropped" and "plugged in after the start of the car" in J.ui_text(True, tesla.params)
  J.READY.unlink()
  assert "plugged in after the start of the car" in J.ui_text(True, tesla.params)
  J.tell_refused("")
  assert "after the start" not in J.ui_text(True, tesla.params)


@pytest.mark.parametrize("own, slow, start, says", [(62., "", J.SLOW, "close other programs"), (20., "", J.COME_LATE, "the network 42 ms"),
                                                    (20., "the network runs at only 100 Mbit/s", J.COME_LATE, "only 100 Mbit/s")])
def test_too_slow_names_the_network(own, slow, start, says):
  s = shadowd.Shadow(SimpleNamespace(last_timings=(0, 0, 0)), SPEC, J.adapter().model_face())
  s.network, s.too_slow, s.lost, s.usb = slow, True, 50, "usb2"
  s.lates.append((1, 1, own + 42., own))
  assert s.state().startswith(f"{start}, connected over the network: 25 % late answers") and says in s.state() and "USB" not in s.state()


def test_the_capability():
  from openpilot.selfdrive.controls.lib.pnw_vehicle import PnwVehicle
  kinds = [PnwVehicle(car.CarParams.new_message(brand=b, carFingerprint=f)).jetlink for b, f in (LIGHTNING, TESLA, ("tesla", "TESLA_MODEL_3"), ("", ""))]
  assert kinds == ["usb", "net", "", ""]
