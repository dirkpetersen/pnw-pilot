"""jetlink2pnw: Jetlink's own checks over our adapter, and how jetlinkd stops and fails."""
import os
import signal
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

from jetlink.openpilot.testing import check_adapter, check_fallback
from openpilot.common.params import Params
from openpilot.system.jetlink_pnw import adapter as J

HEAVY = ("openpilot.common.params", "openpilot.common.swaglog", "openpilot.selfdrive", "openpilot.common.hardware", "openpilot.cereal")


def test_jetlinks_own_adapter_check():
  assert check_adapter(J, heavy=HEAVY) == []


def test_jetlinks_own_fallback_check():
  hooks = ("should_run", "status", "reason")
  assert check_fallback(J._Off("test"), hooks, link_on=lambda: True) == []


def test_keys_and_ids():
  op = J.adapter()
  params = Params()
  for key in (op.keys.link, op.keys.offroad, op.keys.progress, op.keys.spec):
    params.check_key(key)
  assert J.PANDA_USB_IDS <= op.owner_config().chestnut_ids, "jetlinkd itself stands aside for a panda"
  assert op.owner_config().adapter == J.__name__
  op.put("JetlinkSpec", {"a": 1}, block=True)
  assert op.get("JetlinkSpec") == {"a": 1}
  op.remove("JetlinkSpec")
  assert op.camera() == (1928, 1208, 512, 256)


@pytest.mark.parametrize("disabled, mode", [(None, "off"), (False, "usb"), (True, "off")])
def test_jetlink_reads_our_opt_out_as_its_setting(disabled, mode):
  """In every process that has our adapter: jetlinkd and its children read the params file themselves. None: no file, a fault."""
  from jetlink.openpilot.parts import for_this_process
  if disabled is not None:
    Params().put_bool("DisableJetlink", disabled, block=True)
  assert for_this_process(J.adapter()).settings.mode() == mode
  assert J.hooks().should_run(True, None, None) is (mode == "usb")


# -- jetlinkd ------------------------------------------------------------------------------

@pytest.fixture
def world(monkeypatch, tmp_path):
  """Our jetlinkd in a running Lightning, all of its files in tmp_path. `now` is the outside: the port, what root commands fail, the
  start lock. `done` is what jetlinkd did to the outside, in order."""
  from jetlink.comma import gadget, owner as comma_owner, port, root
  from jetlink.openpilot.owner import worker
  from jetlink.openpilot.settings import FileParams, Settings
  from jetlink.transport import ffs
  for name, path in list(vars(gadget).items()):
    if isinstance(path, Path) and str(path).startswith("/dev/shm/"):
      monkeypatch.setattr(gadget, name, tmp_path / path.name)
  monkeypatch.setattr(gadget, "GADGET_PATH", tmp_path / "gadget")
  monkeypatch.setattr(gadget, "FFS_MOUNT", tmp_path / "gadget" / "ffs")
  monkeypatch.setattr(comma_owner, "WORKER_GRACE", comma_owner.WORKER_GRACE)   # restored after the test
  monkeypatch.setattr(J, "DRAW_CUT", tmp_path / "draw_cut")
  monkeypatch.setattr(J, "ROOT_RETRY_S", 0.)
  monkeypatch.setattr(port, "USB_PSY", tmp_path)
  now, done, ever = SimpleNamespace(role="none", fails=set()), [], []
  (tmp_path / "present").write_text("0\n")

  def root_run(*args, timeout=None):
    command = " ".join(args)
    done.append(command)
    ever.append(command)
    if command in now.fails:
      return False
    if command == "gadget":
      (tmp_path / "gadget" / "ffs").mkdir(parents=True)
      (tmp_path / "gadget" / "ffs" / "ep0").touch()
    if command == "teardown":
      (tmp_path / "gadget" / "ffs" / "ep0").unlink()
      (tmp_path / "gadget" / "ffs").rmdir()
      (tmp_path / "gadget").rmdir()
    return True

  class Transport:
    lendable = True

    def __init__(self, *args, **kw):
      done.append("the computer can see the comma")

    def close(self):
      done.append("link closed")
  monkeypatch.setattr(root, "run", root_run)
  monkeypatch.setattr(port, "power_role", lambda: now.role)
  monkeypatch.setattr(ffs, "FfsTransport", Transport)
  Params().put_bool("DisableJetlink", False, block=True)
  config = J.owner_config()

  def make():
    return J._owner_class()(worker(config), settings=Settings(FileParams(config.params_dir), config.keys), chestnut_ids=config.chestnut_ids, fetcher=["false"])
  o = make()
  yield o, now, done, make
  o.lender.stop()
  assert not {"port off", "draw on"} & set(ever), "with a computer in, the comma can draw from it or come out as the end that gives power"


def test_the_current_is_cut_before_a_computer_can_see_the_comma(world):
  o, _, done, _ = world
  o.step()
  assert o.why is None and J.DRAW_CUT.exists() and o.transport is not None
  assert done.index("draw off") == 0 < done.index("udc apply") < done.index("gadget") < done.index("the computer can see the comma")
  assert "vm apply" not in done, "it moves openpilot's memory use nearer to its LOW MEMORY alert, which blocks engagement"
  assert o.fetch_argv is None and o.fetcher is None and o.worker is None, "nothing that downloads is started"
  for _ in range(5):
    o.step()
  assert done.count("draw off") == 1


@pytest.mark.parametrize("what, why", [
  ("draw off fails", "could not be set"), ("plugged in", "unplug it"), ("the comma gives power", "unplug it"), ("role unknown", "cannot be read"),
  ("fed through this port", "gets power at its USB input"), ("supply unknown", "gets power at its USB input")])
def test_no_link_unless_the_current_is_cut_on_an_empty_port(world, tmp_path, what, why):
  """A computer that is in at the start of the comma is refused, and said on the settings row, until it was out."""
  o, now, done, _ = world
  if what == "draw off fails":
    now.fails.add("draw off")
  elif what == "fed through this port":
    (tmp_path / "present").write_text("1\n")
  elif what == "supply unknown":
    (tmp_path / "present").unlink()
  else:
    now.role = {"plugged in": "sink", "the comma gives power": "source", "role unknown": None}[what]
  for _ in range(3):
    o.step()
  assert why in o.status_record()["error"] and not J.DRAW_CUT.exists()
  assert not {"gadget", "udc apply", "the computer can see the comma"} & set(done)
  assert what == "draw off fails" or "draw off" not in done, "never cut a current the comma may live on"
  now.role = "none"
  now.fails.clear()
  (tmp_path / "present").write_text("0\n")
  o.step()
  assert o.why is None and o.transport is not None and o.status_record()["error"] != why


def test_a_restart_with_the_computer_in_goes_on_because_the_current_is_still_cut(world):
  """A new jetlinkd without a reboot: a crash, or openpilot started again."""
  o, now, done, make = world
  o.step()
  o.lender.stop()
  now.role = "sink"
  done.clear()
  new = make()
  new.step()
  assert new.why is None and "draw off" not in done
  new.lender.stop()


@pytest.mark.parametrize("role", ["none", None])
def test_a_held_port_role_stays(world, monkeypatch, role):
  """A cable pulled out, or a port that cannot be read. The fixture looks for `port off`."""
  from jetlink.comma import port
  o, now, done, _ = world
  o.step()
  now.role = "source"
  o.port.held, o.port.settled = True, False
  o.step()
  now.role = role
  o.step()
  clock = time.monotonic() + port.RELEASE_AFTER + 1
  monkeypatch.setattr(port, "time", SimpleNamespace(monotonic=lambda: clock))
  o.step()
  assert not o.port.held and o.port.role == role, "Jetlink's own note only: with it, the next plug would never be looked at"


def test_a_second_jetlinkd_waits_and_says_so(world):
  """An orphan of a killed manager has the lock. Without the error manager would start this one twice a second."""
  first, _, done, make = world
  assert first.take_lock()
  second = make()
  try:
    with pytest.raises(RuntimeError, match="another jetlinkd"):
      second.run()
  finally:
    os.close(first.lock_fd)
  assert done == []


@pytest.mark.parametrize("policy, controller, loud", [("Y", "Y", False), ("Y", "1", False), ("N", "Y", True), ("Y", "N", True), ("Y", None, True)])
def test_a_failed_udc_apply_is_in_the_drive_log_when_the_link_needs_it(world, monkeypatch, tmp_path, policy, controller, loud):
  from jetlink.comma import root
  o, now, done, _ = world
  now.fails.add("udc apply")
  monkeypatch.setattr(J, "USB_KEPT", [tmp_path / "policy", tmp_path / "controller"])
  for path, value in zip(J.USB_KEPT, (policy, controller), strict=True):
    if value is not None:   # None: it cannot be read
      path.write_text(value + "\n")
  lines, timeouts, run = [], [], root.run
  monkeypatch.setattr(J, "_log", lambda: SimpleNamespace(warning=lambda *a: None, error=lambda *a: lines.append(a[0])))
  monkeypatch.setattr(root, "run", lambda *a, timeout=root.TIMEOUT: timeouts.append(timeout) or run(*a, timeout=timeout))
  o.step()
  o.step()
  assert len(lines) == loud and all("udc apply" in line for line in lines) and done.count("udc apply") == 1 and o.transport is not None
  assert timeouts[done.index("udc apply")] == root.PORT_TIMEOUT, "a stop has 5 s"


def test_a_mark_that_cannot_be_written_is_said_and_there_is_no_link(world, monkeypatch, tmp_path):
  o, _, done, _ = world
  monkeypatch.setattr(J, "DRAW_CUT", tmp_path / "missing" / "draw_cut")
  monkeypatch.setattr(J, "ROOT_RETRY_S", 60.)
  for _ in range(3):
    o.step()
    assert "cannot be written" in o.status_record()["error"]
  assert done == ["draw off"] and o.transport is None


@pytest.mark.parametrize("computer_in", [True, False])
def test_a_stop_closes_the_link_and_gives_nothing_back(world, computer_in):
  """Toggle OFF, a USB panda, ADB or the end of the drive. A current limit or a port role that is given back can make the comma draw
  from a computer that is still in, or that reads as gone for a moment. Only a restart of the comma does it."""
  o, now, done, _ = world
  o.step()
  now.role = "sink" if computer_in else "none"
  o.port.held, o.stop = True, True   # what SIGINT sets
  done.clear()
  start = time.monotonic()
  o.run()
  assert time.monotonic() - start < 4, "at a shutdown manager kills it after 5 s"
  assert done == ["link closed", "teardown"] and J.DRAW_CUT.exists()


def test_the_link_switched_off_gives_nothing_back_either(world):
  """jetlinkd sees the toggle before manager stops it, and a borrower can still be on the gadget."""
  o, _, done, _ = world
  o.step()
  Params().put_bool("DisableJetlink", True, block=True)
  o.lender._lent.set()
  done.clear()
  o.step()
  assert done == ["link closed"]
  o.lender._lent.clear()
  o.step()
  o.step()
  assert done == ["link closed", "teardown"] and J.DRAW_CUT.exists()


@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM])
def test_a_jetlinkd_that_cannot_run_waits_and_still_stops_at_once(sig):
  """No 2 Hz crash loop under manager. The failure is after Jetlink took the signals over."""
  code = """
import signal
from openpilot.system.jetlink_pnw import adapter as J
class Broken:
  @staticmethod
  def main():
    signal.signal(signal.SIGINT, lambda *a: None)
    signal.signal(signal.SIGTERM, lambda *a: None)
    raise RuntimeError("broken")
J._adapter_class = lambda: Broken
J._owner_class = lambda: object
class Log:
  def exception(self, *a): print("failed", signal.getsignal(signal.SIGINT) is signal.default_int_handler, flush=True)
J._log = Log
J.main()
"""
  p = subprocess.Popen([sys.executable, "-c", code], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True,
                       env=dict(os.environ, PYTHONPATH=":".join(x for x in sys.path if x)))
  assert p.stdout.readline() == "failed True\n", "a stop during the log line counts too"
  with pytest.raises(subprocess.TimeoutExpired):
    p.wait(1.5)
  p.send_signal(sig)
  assert p.wait(3) != 0
  p.stdout.close()
