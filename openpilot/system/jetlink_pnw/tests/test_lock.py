"""jetlink2pnw: the start lock, the toggle OFF, the missing submodule, the download rule. No car, no USB, no network."""
import os
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

from opendbc.car.structs import car
from openpilot.common.params import Params, UnknownKeyName
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
from openpilot.system.jetlink_pnw import adapter as J
from openpilot.system.manager.process_config import JetlinkProcess, managed_processes

LIGHTNING = ("ford", "FORD_F_150_LIGHTNING_MK1")
TESLA = ("tesla", "TESLA_MODEL_S_HW3")


def usb(tmp_path, *ids):
  for i, (vid, pid) in enumerate(ids):
    d = tmp_path / f"1-{i + 1}"
    d.mkdir()
    (d / "idVendor").write_text(f"{vid:04x}\n")
    (d / "idProduct").write_text(f"{pid:04x}\n")
    (tmp_path / f"1-{i + 1}:1.0").mkdir()   # its interface, which has no ids
  return tmp_path


@pytest.fixture
def world(tmp_path, tmp_path_factory, monkeypatch):
  """The toggle ON in a running Lightning, a hub on the bus and no panda; the log lines."""
  monkeypatch.setattr(J, "USB_DEVICES", usb(tmp_path, (0x1d6b, 0x0002)))
  monkeypatch.setattr(J, "_hooks", None)
  monkeypatch.setattr(J, "_last_block", "off")
  monkeypatch.setattr(J, "_last_fault", None)
  monkeypatch.setattr(J, "REFUSED", tmp_path_factory.mktemp("told") / "refused")
  monkeypatch.setattr(J, "DRAW_CUT", (shm := tmp_path_factory.mktemp("shm")) / "draw_cut")
  monkeypatch.setattr(J, "READY", shm / "ready")
  lines = []

  class Log:
    def __getattr__(self, name):
      return lambda msg, *args, **kw: lines.append(msg % args if args else msg)
  monkeypatch.setattr(J, "_log", Log)
  params = Params()
  params.put_bool("DisableJetlink", False, block=True)
  set_car(params, LIGHTNING)
  return params, lines


def set_car(params, who):
  params.put("CarParams", car.CarParams.new_message(brand=who[0], carFingerprint=who[1]).to_bytes(), block=True)


def test_the_lightning_may_start(world):
  params, lines = world
  assert J.should_run(True, params, None) is True
  assert lines == ["jetlink: allowed to run"]


def test_jetlink_works_by_default_and_disabled_starts_nothing(world):
  params, lines = world
  assert params.get_default_value("DisableJetlink") is False
  params.put_bool("DisableJetlink", True, block=True)
  assert J.should_run(True, params, None) is False
  assert J.ui_text(True, params) == "off"
  assert lines == [] and J._hooks is None, "OFF must not even load jetlink"


@pytest.mark.parametrize("raw", [b"", b"1\n", b"0\n", b"\x00", b"true", b"00", None, "directory"])
def test_only_a_whole_0_on_the_disk_starts_it(world, raw):
  """Neon: get_bool() reads all of these as False, and then the big model steers against the driver's switch."""
  from jetlink.openpilot.parts import for_this_process
  params, lines = world
  path = Path(params.get_param_path("DisableJetlink"))
  path.unlink()
  if raw == "directory":
    path.mkdir()
  elif raw is not None:
    path.write_bytes(raw)
  try:
    for _ in range(3):
      assert not J.enabled(params) and J.ui_mark(params) is None
    assert len(lines) == 1 and "missing or damaged" in lines[0], "once, not 5 times a second"
    assert not J.should_run(True, params, None) and not J.should_run(True, params, None) and len(lines) == 2
    assert J.ui_text(True, params).startswith("error toggle file missing or damaged") and "ON and OFF" in J.ui_text(True, params)
    assert J._hooks is None
    assert for_this_process(J.adapter()).settings.mode() == "off"
  finally:
    if raw == "directory":
      path.rmdir()
  params.put_bool("DisableJetlink", False, block=True)
  assert J.enabled(params)
  path.write_bytes(b"")
  assert not J.enabled(params) and len(lines) == 3, "a new fault after a good read"


@pytest.mark.parametrize("who, why", [(TESLA, "not supported on this car"), (("ford", "FORD_ESCAPE_MK4"), "not supported on this car"),
                                      (("mock", "MOCK"), "unknown"), (("", ""), "unknown")])
def test_any_other_car_does_not_start(world, who, why):
  params, lines = world
  set_car(params, who)
  for _ in range(3):
    assert J.should_run(True, params, None) is False
  assert len(lines) == 1 and why in lines[0], "logged once, not twice a second"


def test_no_car_yet_does_not_start(world):
  params, lines = world
  params.remove("CarParams")
  # the Lightning of the drive before, and manager's copy of it, do not count
  params.put("CarParamsPersistent", car.CarParams.new_message(brand=LIGHTNING[0], carFingerprint=LIGHTNING[1]).to_bytes(), block=True)
  assert J.should_run(True, params, car.CarParams.new_message(brand=LIGHTNING[0], carFingerprint=LIGHTNING[1])) is False
  assert "not identified yet" in lines[0]


def test_offroad_does_not_start(world):
  params, lines = world
  assert J.should_run(False, params, None) is False
  assert "waiting for the car to start" in lines[0]


@pytest.mark.parametrize("ids", sorted(J.PANDA_USB_IDS))
def test_an_external_panda_blocks_and_stops(world, ids, tmp_path):
  params, lines = world
  assert J.should_run(True, params, None) is True
  usb_panda = tmp_path / "9-1"
  usb_panda.mkdir()
  (usb_panda / "idVendor").write_text(f"{ids[0]:04x}\n")
  (usb_panda / "idProduct").write_text(f"{ids[1]:04x}\n")
  assert J.should_run(True, params, None) is False, "a panda that appears later stops jetlinkd"
  assert "external USB panda" in lines[-1]


def test_the_ids_are_the_ones_the_panda_library_looks_for():
  from panda import Panda
  assert {(v, p) for v in Panda.USB_VIDS for p in Panda.USB_PIDS} <= J.PANDA_USB_IDS


@pytest.mark.parametrize("broken", ["no bus", "no ids", "bad ids"])
def test_an_unknown_panda_state_blocks(world, monkeypatch, tmp_path, broken):
  params, lines = world
  if broken == "no bus":
    monkeypatch.setattr(J, "USB_DEVICES", tmp_path / "missing")
  elif broken == "no ids":
    (tmp_path / "9-1").mkdir()
  else:
    (tmp_path / "1-1" / "idVendor").write_text("")
  assert J.should_run(True, params, None) is False
  assert "cannot be read" in lines[0]


def test_a_device_that_leaves_while_we_look_is_no_panda(world, monkeypatch):
  """Finding 3: it stopped both processes for a moment, in a drive."""
  params, _ = world
  real = J.os.listdir
  monkeypatch.setattr(J.os, "listdir", lambda path: [*real(path), "9-9"])
  assert J.should_run(True, params, None) is True


def test_the_car_is_looked_at_once_until_it_changes(world, monkeypatch):
  """Finding 8: PnwVehicle reads files, and manager asks four times a second."""
  from openpilot.selfdrive.controls.lib import pnw_vehicle
  params, _ = world
  J._car_block.cache_clear()
  real, built = pnw_vehicle.PnwVehicle, []
  monkeypatch.setattr(pnw_vehicle, "PnwVehicle", lambda CP: built.append(1) or real(CP))
  for _ in range(5):
    assert J.should_run(True, params, None)
  assert len(built) == 1
  set_car(params, TESLA)
  assert not J.should_run(True, params, None) and len(built) == 2


@pytest.mark.parametrize("where", ["DisableJetlink", "CarParams", "AdbEnabled", "PnwVehicle", "hooks"])
@pytest.mark.parametrize("error", [UnknownKeyName("DisableJetlink"), OSError(5, "I/O error"), RuntimeError("anything")])
def test_no_error_reaches_manager(world, monkeypatch, where, error):
  """manager asks twice a second on every car, also with the toggle OFF: an error that got out would stop all of openpilot."""
  from openpilot.selfdrive.controls.lib import pnw_vehicle
  from openpilot.system.manager.process import ensure_running
  params, lines = world

  def broken(*args):
    raise error

  class Broken:
    def get(self, key):
      return broken() if key == where else params.get(key)

    def get_bool(self, key):
      return broken() if key == where else params.get_bool(key)

    def get_param_path(self, key):
      return broken() if key == where else params.get_param_path(key)
  J._car_block.cache_clear()
  if where == "PnwVehicle":
    monkeypatch.setattr(pnw_vehicle, "PnwVehicle", broken)
  if where == "hooks":
    monkeypatch.setattr(J, "_hooks", SimpleNamespace(should_run=broken))
  procs = [managed_processes[n] for n in ("jetlinkd", "jetlink_shadowd")]
  monkeypatch.setattr(JetlinkProcess, "start", lambda self: pytest.fail("started"))
  for p in procs:
    monkeypatch.setattr(p, "enabled", True)
  for _ in range(3):
    ensure_running(procs, True, params=Broken(), CP=None)
  assert len(lines) == 1 and type(error).__name__ in lines[0], "said once"
  assert type(error).__name__ in J.ui_text(True, Broken())


def test_adb_keeps_its_port(world):
  params, lines = world
  params.put_bool("AdbEnabled", True, block=True)
  assert J.should_run(True, params, None) is False
  assert "ADB" in lines[0]


def test_a_lock_that_fails_is_a_no_and_never_raises_into_manager(world):
  params, lines = world
  params.put("CarParams", b"garbage", block=True)
  assert J.should_run(True, params, None) is False
  assert any("start lock failed" in line for line in lines)


@pytest.mark.parametrize("state", ["missing", "empty", "broken"])
def test_a_submodule_that_is_not_there_is_logged_and_stays_off(world, monkeypatch, tmp_path_factory, state):
  params, lines = world
  for name in [n for n in sys.modules if n == "jetlink" or n.startswith("jetlink.")]:
    monkeypatch.delitem(sys.modules, name)
  root = tmp_path_factory.mktemp("path")
  if state != "missing":
    (root / "jetlink").mkdir()
  if state == "broken":
    (root / "jetlink" / "__init__.py").write_text("raise RuntimeError('half a checkout')")
  real = [p for p in sys.path if not (J.Path(p or ".") / "jetlink").exists()]
  monkeypatch.setattr(sys, "path", [str(root), *real])
  assert J.should_run(True, params, None) is False
  expected = {"missing": "not checked out", "empty": "is empty", "broken": "half a checkout"}[state]
  assert any(expected in line and "no shadow model" in line for line in lines)
  assert expected in J.ui_text(True, params)


@pytest.mark.parametrize("name", ["jetlinkd", "jetlink_shadowd"])
def test_manager_runs_both_under_the_lock_and_their_death_is_not_essential(name):
  import inspect
  p = managed_processes[name]
  assert p.should_run is J.should_run and p.restart_if_crash and type(p) is JetlinkProcess, "a stock process makes manager wait"
  src = inspect.getsource(SelfdriveD.update_events)
  essential = next(line for line in src.splitlines() if "NON_ESSENTIAL_PROCS = " in line)
  assert f'"{name}"' in essential


def test_manager_never_waits_for_a_process_that_does_not_end(monkeypatch):
  """Finding 3, with manager's own loop: the stock stop held it for 5 s for each of the two."""
  from openpilot.system.manager.process import ensure_running
  allowed = True
  p = JetlinkProcess("jetlinkd", "openpilot.system.jetlink_pnw.tests.stubborn", lambda *a: allowed, restart_if_crash=True)

  def loop():
    start = time.monotonic()
    ensure_running([p], True, Params(), None)
    assert time.monotonic() - start < 1
  loop()
  first = p.proc
  time.sleep(1.5)   # it ignores SIGINT now
  for now in (False, False, True, True, False):   # the lock may open again while it ends
    allowed = now
    loop()
  assert p.proc is first and first.is_alive() and p.shutting_down
  monkeypatch.setattr(p, "KILL_AFTER_S", 0.)
  loop()
  first.join(5)
  assert first.exitcode == -9, "it gets SIGKILL in the end"
  loop()
  assert p.proc is None
  allowed = True
  loop()
  assert p.proc is not first and p.proc.is_alive()
  p.stop(sig=9)


@pytest.mark.parametrize("module", ["openpilot.system.jetlink_pnw.adapter"])
def test_the_top_level_costs_manager_nothing(module):
  code = f"import sys; import {module}; print([m for m in sys.modules if m.split('.')[0] in ('jetlink', 'tinygrad', 'numpy', 'capnp', 'zmq')])"
  out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=True, env={"PYTHONPATH": ":".join(p for p in sys.path if p)})
  assert out.stdout.strip() == "[]"


# -- the settings row -------------------------------------------------------------------

def test_the_row_says_when_to_plug_in_and_what_is_wrong(world, monkeypatch):
  params, _ = world
  status = SimpleNamespace(reason=None, port="empty", phase="connecting", progress=None, active_model=None, model="Big")
  monkeypatch.setattr(J, "_hooks", SimpleNamespace(should_run=lambda *a: True, status=lambda: status))
  J.tell_refused("")
  text = lambda: J.ui_text(True, params)   # noqa: E731
  assert "do not plug in" in text()
  J.DRAW_CUT.touch()
  assert "plug in the computer now" in text()
  status.port, status.phase, status.progress = "host", "failed", {"msg": "no jetson attached"}
  assert text() == "failed - no jetson attached"
  J.beat("the big model runs, 31 ms")
  monkeypatch.setattr(J, "DRIVES", J.READY.with_name("drives"))
  J.REFUSED.unlink()
  assert text() == "the small model drives, modeld is starting, it is dead, or it cannot tell: the big model runs, 31 ms"
  J.tell_refused("")
  assert text() == "the small model drives: the big model runs, 31 ms"
  J.tell_drives(True)
  assert text() == "THE BIG MODEL DRIVES: the big model runs, 31 ms"
  J.tell_drives(True, "start by the small model")
  assert text() == "the big model steers, start by the small model: the big model runs, 31 ms"
  J.tell_drives(False)
  J.READY.unlink()
  with monkeypatch.context() as m:
    m.setattr(J, "link_is_up", lambda: True)   # it went down between the two looks
    assert text() == "failed - no jetson attached"
  J.beat("the big model runs, 31 ms")
  monkeypatch.setattr(J, "BEAT_S", 0)
  assert text() == "failed - no jetson attached", "a dead jetlink_shadowd is not shown as running"
  status.reason = "unplug it"
  assert text() == "no link: unplug it"
  assert J.ui_text(False, params) == f"waiting for the car to start. {J.RESTART_HINT}", "the port is not as it was until a restart"
  J.DRAW_CUT.unlink()
  assert J.ui_text(False, params) == "waiting for the car to start"


def test_the_row_says_who_drives_and_why(world, monkeypatch):
  params, _ = world
  monkeypatch.setattr(J, "DRIVES", J.READY.with_name("drives"))
  status = SimpleNamespace(reason=None, port="empty", phase="connecting", progress=None, active_model=None, model="Big")
  monkeypatch.setattr(J, "_hooks", SimpleNamespace(should_run=lambda *a: True, status=lambda: status))
  J.DRAW_CUT.touch()
  text = lambda: J.ui_text(True, params)   # noqa: E731
  J.tell_refused("")
  assert text() == "no computer, ready: plug in the computer now"
  for unknown in (J.REFUSED.unlink, lambda: J.REFUSED.write_text("1 1\n"), lambda: J.REFUSED.write_text("garbage")):
    unknown()
    assert text() == "no computer, ready: plug in the computer now; the small model drives, modeld is starting, it is dead, or it cannot tell"
  J.tell_refused("the choice failed (X)")
  assert text() == "no computer, ready: plug in the computer now; the small model drives, the choice failed (X)"
  J.beat("the big model runs, 31 ms")
  assert text() == "the small model drives, the choice failed (X): the big model runs, 31 ms"
  J.tell_refused("")
  assert text() == "the small model drives: the big model runs, 31 ms"


@pytest.mark.parametrize("disabled", [False, True])
@pytest.mark.parametrize("old", ["0", "1"])
def test_old_stored_toggles_mean_nothing(world, old, disabled):
  params, _ = world
  for key in ("Jetlink", "JetlinkDrive", "JetlinkSwitchTest"):
    with pytest.raises(UnknownKeyName):
      params.get_bool(key)
    Path(params.get_param_path(key)).write_text(old)
  params.put_bool("DisableJetlink", disabled, block=True)
  assert J.enabled(params) is not disabled
  assert J.should_run(True, params, None) is not disabled


@pytest.mark.parametrize("ended", ["dead", "zombie", "same number, later"])
def test_a_refusal_ends_with_its_modeld(world, monkeypatch, ended):
  """Carbon 7: it showed in the next drive, and a dead modeld was "waiting for good answers"."""
  params, _ = world
  p = subprocess.Popen(["sleep", "60"])
  try:
    with monkeypatch.context() as m:
      m.setattr(J.os, "getpid", lambda: p.pid)
      J.tell_refused("gave up: too many changes")
    J.beat("the big model runs, 31 ms")
    assert J.refused() == "gave up: too many changes" and J.ui_text(True, params).startswith("the small model drives, gave up: too many changes: the big")
    if ended == "same number, later":
      who, _, why = J.REFUSED.read_text().partition("\n")
      J.REFUSED.write_text(f"{p.pid} {int(who.split()[1]) - 1}\n{why}")
    else:
      p.kill()
      os.waitid(os.P_PID, p.pid, os.WEXITED | os.WNOWAIT)   # a zombie from here on
      if ended == "dead":
        p.wait()
    assert J.refused() is None and "modeld is starting, it is dead, or it cannot tell" in J.ui_text(True, params)
  finally:
    p.kill()
    p.wait()


# -- the download rule ----------------------------------------------------------------

@pytest.fixture
def net(monkeypatch):
  """{"iface", "metered"} of the default route, as NetworkManager's profile has it; an exception as a value is raised."""
  from jetlink.client import JetlinkClient
  from jetlink.registry import index
  from openpilot.common import hardware
  now = {"iface": "wlan0", "metered": "no", "asked": []}

  def value(key):
    if isinstance(now[key], Exception):
      raise now[key]
    return now[key]

  def nmcli(cmd, **kw):
    now["asked"].append(cmd)
    what = {"GENERAL.CON-UUID": lambda: "" if now["iface"] == "ppp0" else "uuid-1", "connection.metered": lambda: value("metered")}[cmd[2]]()
    return SimpleNamespace(stdout=f"{what}\n")
  monkeypatch.setattr(hardware, "HARDWARE", SimpleNamespace(_default_route_iface=lambda: value("iface")))
  monkeypatch.setattr(J, "subprocess", SimpleNamespace(run=nmcli))
  monkeypatch.setattr(index, "fetch_index", index.fetch_index)   # put back after the test
  monkeypatch.setattr(JetlinkClient, "ensure_engine", JetlinkClient.ensure_engine)
  return now


def test_the_route_reader_we_use_exists_on_the_comma():
  from openpilot.common.hardware.comma.hardware import HardwareComma
  assert callable(HardwareComma._default_route_iface)


@pytest.mark.parametrize("iface, metered, allowed", [
  ("wlan0", "no", True), ("eth0", "no", True), ("wlan0", "yes", False), ("wlan0", "unknown", False), ("wlan0", "", False), ("ppp0", "no", False),
  ("", "no", False), (None, "no", False), (RuntimeError("route"), "no", False), ("wlan0", subprocess.TimeoutExpired("nmcli", 5), False)])
def test_only_a_network_whose_profile_says_unmetered_is_used(world, net, monkeypatch, iface, metered, allowed):
  """Finding 5: "unknown" is the mobile Starlink, which NetworkManager guesses to be free."""
  from jetlink.registry import index
  asked = []
  monkeypatch.setattr(index, "fetch_index", lambda *a: asked.append(1) or "the index")
  net.update(iface=iface, metered=metered)
  J.adapter()
  J.adapter()   # a second one does not wrap the wrap
  assert (J.network_block() is None) is allowed
  if allowed:
    assert index.fetch_index() == "the index"
    net["metered"] = "yes"   # Wi-Fi changed to the Starlink before the next try
  with pytest.raises(index.NetworkError):
    index.fetch_index()
  assert len(asked) == allowed


def test_jetlinks_model_list_asks_through_the_rule(world, net):
  """Models.refresh_index() takes the function at each call, so the wrap reaches it."""
  from jetlink.openpilot.parts import for_this_process
  from jetlink.registry.index import NetworkError
  net["metered"] = "unknown"
  with pytest.raises(NetworkError):
    for_this_process(J.adapter()).models.refresh_index()


def test_the_computer_is_never_asked_to_download(world, net, monkeypatch):
  """Its internet can be the comma's own hotspot, which is LTE."""
  import functools
  from jetlink.client import JetlinkClient
  from jetlink.openpilot import link
  from jetlink.registry import index
  asked = []
  monkeypatch.setattr(JetlinkClient, "ensure_engine", lambda self, *a, **kw: asked.append(kw["fetch"]))
  monkeypatch.setattr(index, "fetch_index", lambda: None)   # unwrapped again, or the wrap of an earlier test stands
  J.adapter()
  client = SimpleNamespace(ensure_engine=functools.partial(JetlinkClient.ensure_engine, None))
  link.ensure(SimpleNamespace(spec=SimpleNamespace(store=lambda spec: None)), client, "a" * 64, 1, None)   # by default it would ask
  assert asked == [False]
