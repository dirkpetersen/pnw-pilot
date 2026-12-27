"""Review of the port (UI part): nothing in the settings restarts openpilot while it steers, also when only MADS steers, and a dead selfdrived is loud then."""
import re
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.cereal import messaging
from openpilot.selfdrive.ui import soundd, ui_state as U
from openpilot.selfdrive.ui.layouts.settings import developer as D, toggles as T
from openpilot.selfdrive.ui.lib.in_control import in_control
from openpilot.selfdrive.ui.onroad import alert_renderer as A

RESTARTS = ("OpenpilotEnabledToggle", "DisengageOnBrake", "NoFordAngleSteering", "RecordFront", "RecordAudio")


class Sm(dict):
  pass


def ui_sm(engaged=False, mads=False, available=True, v_ego=0., alive=True):
  names = ("selfdriveState", "madsState", "carState", "deviceState")
  sm = Sm({s: getattr(messaging.new_message(s), s) for s in names})
  sm["selfdriveState"].enabled = engaged
  sm["madsState"].enabled, sm["madsState"].available = mads, available
  sm["carState"].vEgo = v_ego
  sm["deviceState"].started = True
  sm.alive = dict.fromkeys(names, alive)
  sm.updated = dict.fromkeys(names, False)
  sm.recv_time = dict.fromkeys(names, time.monotonic() - 6)
  return sm


STATES = [({}, False), ({"engaged": True}, True), ({"mads": True}, True), ({"mads": True, "available": False}, False)]


@pytest.mark.parametrize("state, steers", STATES)
def test_in_control(state, steers):
  assert in_control(ui_sm(**state)) is steers


@pytest.mark.parametrize("state, steers", STATES)
def test_a_dead_selfdrived_is_loud_and_red_when_it_was_steering(monkeypatch, state, steers):
  sm = ui_sm(**state)
  monkeypatch.setattr(A, "COMMA_HARDWARE", True)
  monkeypatch.setattr(A, "ui_state", SimpleNamespace(started_time=0., received_since_started=lambda s: True))
  assert soundd.check_selfdrive_timeout_alert(sm) is steers
  assert A.get_alert(sm) is (A.ALERT_CRITICAL_TIMEOUT if steers else A.ALERT_CRITICAL_REBOOT)


def test_soundd_gets_the_message():
  assert "'madsState'" in re.search(r"sm = messaging.SubMaster\((.*)\)", Path(soundd.__file__).read_text())[1]


@pytest.mark.parametrize("state, steers", STATES[:3])
def test_no_restart_switch_works_while_openpilot_steers(monkeypatch, state, steers):
  import raylib_nb as rl
  from openpilot.common.params import Params
  from openpilot.system.ui.lib.application import gui_app
  from openpilot.selfdrive.ui.tests.test_car_gating import CARS
  monkeypatch.setattr(type(gui_app), "font", lambda self, weight=None: rl.Font())
  monkeypatch.setattr(type(gui_app), "texture", lambda self, *args, **kw: rl.Texture())
  sm = ui_sm()
  monkeypatch.setattr(U.ui_state, "sm", sm)
  monkeypatch.setattr(U.ui_state, "started", True)
  monkeypatch.setattr(U.ui_state, "CP", CARS["lightning"], raising=False)
  params = Params()
  params.put_bool("PandaMadsSafety", True, block=True)
  layout = T.TogglesLayout()
  layout._update_toggles()   # the panel is open before openpilot steers
  assert {p for p, d in layout._toggle_defs.items() if d[3]} == set(RESTARTS) | set(T.JETLINK_TOGGLES), "a new one must be in this test"
  sm["selfdriveState"].enabled, sm["madsState"].enabled = state.get("engaged", False), state.get("mads", False)
  for param in RESTARTS:
    assert layout._toggles[param].action_item.enabled is not steers, param
    params.remove("OnroadCycleRequested")
    before = params.get_bool(param)
    layout._toggles[param].action_item.set_state(not before)
    layout._toggle_callback(not before, param)
    assert params.get_bool("OnroadCycleRequested") is not steers and params.get_bool(param) is (before if steers else not before), param
    assert layout._toggles[param].action_item.get_state() is params.get_bool(param), param


def test_no_gate_of_a_restart_or_reboot_forgets_steering_only():
  """`engaged` alone is for the colours and the transitions"""
  ui = Path(U.__file__).parent
  code = {f: re.sub(r'""".*?"""', "", f.read_text(), flags=re.S) for f in ui.rglob("*.py") if "tests" not in f.parts}
  used = {str(f.relative_to(ui)) for f, text in code.items() if "ui_state.engaged" in text}
  assert used == {"onroad/driver_state.py"}


@pytest.mark.parametrize("alive, started, mads, allowed", [(False, False, False, False), (True, False, False, True), (True, True, True, False)])
def test_op_long_does_not_switch_on_an_unknown_state(monkeypatch, alive, started, mads, allowed):
  """hardwared or card stalls, or the UI starts again in a drive: deviceState.started reads False then, which looked like offroad"""
  sm = ui_sm(mads=mads, alive=alive)
  sm["deviceState"].started = started
  sm.alive["carState"] = started
  monkeypatch.setattr(U.ui_state, "sm", sm)
  monkeypatch.setattr(U.ui_state, "started", True)
  state = D.DeveloperLayout._car_state_now()
  assert D.alpha_long_confirm_should_enable(*state) is D.alpha_long_toggle_should_disable(*state) is allowed


def test_a_refused_op_long_off_is_logged(monkeypatch):
  logged, writes = [], []
  monkeypatch.setattr(D.cloudlog, "warning", logged.append)
  me = SimpleNamespace(_car_state_now=lambda: (30., False, True, True), _params=SimpleNamespace(put_bool=lambda *a, **kw: writes.append(a)),
                       _update_toggles=lambda: None)
  D.DeveloperLayout._on_alpha_long_enabled(me, False)
  assert len(logged) == 1 and writes == []


def test_the_params_thread_survives_an_error_and_logs_it_once(monkeypatch):
  logged, calls = [], []
  monkeypatch.setattr(U.cloudlog, "exception", logged.append)
  monkeypatch.setattr(U, "use_helper_cores", lambda: None)
  monkeypatch.setattr(U, "drop_realtime", lambda: None)

  def update():
    calls.append(1)
    if len(calls) in (1, 2, 4):
      raise RuntimeError("params")

  def sleep(t):
    if len(calls) == 5:
      raise SystemExit
  monkeypatch.setattr(U.time, "sleep", sleep)
  with pytest.raises(SystemExit):
    U.UIState._params_refresh_worker(SimpleNamespace(update_params=update))
  assert len(calls) == 5 and len(logged) == 2, "one line for each time it begins to fail"


def test_a_new_car_never_shows_with_the_capabilities_of_the_old_one(monkeypatch):
  from openpilot.common.params import Params
  from opendbc.car.structs import car
  seen = []
  ui = U.ui_state
  monkeypatch.setattr(ui, "CP", SimpleNamespace(carFingerprint="old"), raising=False)
  monkeypatch.setattr(ui, "op_long_native", False)
  monkeypatch.setattr(ui, "has_longitudinal_control", False)
  monkeypatch.setattr(ui, "_caps_cp_bytes", None)
  monkeypatch.setattr(ui, "params", Params())
  monkeypatch.setattr(U, "PnwVehicle", lambda CP: seen.append(ui.CP.carFingerprint) or SimpleNamespace(op_long_native=True, icbm_display_ceiling=False))
  Params().put("CarParamsPersistent", car.CarParams.new_message(carFingerprint="new").to_bytes(), block=True)
  ui.update_params()
  assert seen == ["old"], "still the old car while the files are read"
  assert ui.CP.carFingerprint == "new" and ui.op_long_native


def test_the_overlays_log_what_they_cannot_read_and_take_a_null(monkeypatch):
  from openpilot.selfdrive.ui.onroad import location_services_status as L
  logged = []
  monkeypatch.setattr(L.cloudlog, "exception", logged.append)
  monkeypatch.setattr(L, "ui_state", SimpleNamespace(params=SimpleNamespace(get_bool=lambda k: False)))
  monkeypatch.setattr(L.gui_app, "font", lambda weight=None: None)
  monkeypatch.setattr(L, "measure_text_cached", lambda font, text, size: SimpleNamespace(x=len(text) * size / 2, y=size))
  monkeypatch.setattr(L, "_REFRESH_S", 0.)
  box = L.LocationServicesStatusRenderer()
  box._mem = SimpleNamespace(get=lambda *a, **kw: 1 / 0)
  for _ in range(3):
    box._update_state()
  assert len(logged) == 1 and box._st == {}
  box._mem = SimpleNamespace(get=lambda *a, **kw: {"enabled": True, "police": None, "rest": None, "ev": None})
  box._update_state()
  assert box._st["enabled"] and not box._read_failed


def test_no_silent_except_in_the_warning_boxes():
  """a box that shows nothing must have said why. ValueError and TypeError: no value yet, for example FordLatStatus on the Tesla"""
  for name in ("ces_status", "location_services_status", "confidence_ball"):
    lines = Path(A.__file__).with_name(f"{name}.py").read_text().splitlines()
    for n, line in enumerate(lines):
      if line.strip() == "except Exception:":
        assert re.search("cloudlog|_log_once|_read_failed", lines[n + 1]) or "v_ego = 0.0" in lines[n + 1] or "v_now = 1.0" in lines[n + 1], f"{name}:{n + 1}"


@pytest.mark.parametrize("state", [{"engaged": True}, {"mads": True}])
@pytest.mark.parametrize("silent_s, locked", [(0., True), (14., True), (16., False)])
def test_the_lock_needs_no_ignition_and_ends_after_a_dead_selfdrived(monkeypatch, state, silent_s, locked):
  """`started` is False in an ignition flicker, and after a UI restart until pandaStates comes"""
  sm = ui_sm(**state)
  sm.recv_time["selfdriveState"] = time.monotonic() - silent_s
  monkeypatch.setattr(U.ui_state, "sm", sm)
  monkeypatch.setattr(U.ui_state, "ignition", False)
  monkeypatch.setattr(U.ui_state, "started", False)
  assert U.ui_state.in_control is locked


def test_the_lock_lasts_as_long_as_the_red_alert():
  assert U.LAST_STATE_COUNTS == A.SELFDRIVE_STATE_TIMEOUT + A.SELFDRIVE_UNRESPONSIVE_TIMEOUT


@pytest.fixture(params=[False, True], ids=["free", "steers"])
def steers(request, monkeypatch):
  """the real lock and the real log line; the params, dialogs and reboots of every page in `done`"""
  import openpilot.common.hardware as H
  done, logged, dialogs = [], [], []
  sm = ui_sm()
  sm.recv_time["selfdriveState"] = time.monotonic()
  monkeypatch.setattr(U.ui_state, "sm", sm)
  monkeypatch.setattr(U.ui_state, "params", SimpleNamespace(put_bool=lambda k, v, **kw: done.append(k), remove=lambda k: None, get=lambda k: None))
  monkeypatch.setattr(U.cloudlog, "warning", logged.append)
  monkeypatch.setattr(type(H.HARDWARE), "reboot", lambda *a, **kw: done.append("reboot"))
  monkeypatch.setattr(U.gui_app, "push_widget", dialogs.append)
  monkeypatch.setattr(U.gui_app, "texture", lambda *a, **kw: None)

  def check(what):
    assert (done, len(logged)) == (([], 1) if request.param else ([what], 0))
  # openpilot begins to steer after the page or its dialog opened
  return SimpleNamespace(begin=lambda: setattr(sm["selfdriveState"], "enabled", request.param), check=check, dialogs=dialogs, params=U.ui_state.params)


@pytest.mark.parametrize("page, prompt, key", [("device", "_reboot_prompt", "DoReboot"), ("device", "_power_off_prompt", "DoShutdown"),
                                               ("device", "_reset_calibration_prompt", "OnroadCycleRequested"), ("software", "_on_uninstall", "DoUninstall")])
def test_a_confirm_is_refused_with_a_log_line(steers, monkeypatch, page, prompt, key):
  from openpilot.selfdrive.ui.layouts.settings import device, software
  from openpilot.system.ui.widgets import DialogResult
  module = {"device": device, "software": software}[page]
  monkeypatch.setattr(module, "ConfirmDialog", lambda *a, callback: callback)
  monkeypatch.setattr(module, "alert_dialog", lambda text: text)
  layout = getattr(module, {"device": "DeviceLayout", "software": "SoftwareLayout"}[page])
  me = SimpleNamespace(_params=steers.params, _update_calib_description=lambda: None)
  getattr(layout, prompt)(me)
  steers.begin()
  steers.dialogs[0](DialogResult.CONFIRM)
  steers.check(key)
  getattr(layout, prompt)(me)
  assert isinstance(steers.dialogs[1], str) is U.ui_state.in_control, "the prompt itself says Disengage"


def test_install_update_asks_at_the_tap(steers):
  from openpilot.selfdrive.ui.layouts.settings.software import SoftwareLayout
  steers.begin()
  SoftwareLayout._on_install_update(SimpleNamespace(_install_btn=SimpleNamespace(action_item=SimpleNamespace(set_enabled=lambda on: None))))
  steers.check("DoReboot")


def test_reboot_and_update_on_the_home_page(steers, monkeypatch):
  """an ignition flicker in a drive opens the home page with this button"""
  from openpilot.selfdrive.ui.widgets import offroad_alerts as W
  monkeypatch.setattr(W.gui_app, "font", lambda *a: None)
  for name in ("HtmlRenderer", "GuiScrollPanel"):
    monkeypatch.setattr(W, name, lambda *a, **kw: None)
  alert = W.UpdateAlert()
  steers.begin()
  alert.reboot_btn._click_callback()
  steers.check("reboot")


@pytest.mark.parametrize("which", [0, 1])
def test_mici_confirms(steers, monkeypatch, which):
  from openpilot.selfdrive.ui.mici.layouts import offroad_alerts as W
  from openpilot.selfdrive.ui.mici.layouts.settings.device import device_layout as M
  monkeypatch.setattr(W, "BigConfirmationDialog", lambda text, icon, confirm, **kw: confirm)
  monkeypatch.setattr(M, "BigConfirmationDialog", lambda text, icon, confirm, **kw: confirm)
  W.MiciOffroadAlerts._confirm_uninstall(SimpleNamespace(params=steers.params))
  M._engaged_confirmation_click(lambda: steers.params.put_bool("DoUninstall", True), "uninstall", None)
  steers.begin()
  steers.dialogs[which]()
  steers.check("DoUninstall")


def test_no_page_reboots_without_the_question():
  lines = [line for f in Path(U.__file__).parent.rglob("*.py") if "tests" not in f.parts for line in f.read_text().splitlines() if "HARDWARE.reboot" in line]
  assert len(lines) == 2 and all("may_restart" in line for line in lines), "Reboot and Update, big and mici"


def test_mici_update_button_comes_back_when_idle(monkeypatch):
  from openpilot.selfdrive.ui.mici.layouts.settings import software as M
  monkeypatch.setattr(M.BigButton, "_update_state", lambda self: None)
  monkeypatch.setattr(M, "ui_state", SimpleNamespace(started=False, params=SimpleNamespace(get=lambda k: None, get_bool=lambda k: False)))
  button = object.__new__(M.CheckUpdateButton)
  enabled = []
  button.__dict__.update(_state=M.UpdaterState.IDLE, _hide_value_t=None, set_enabled=enabled.append, set_rotate_icon=lambda on: None, get_value=lambda: "")
  button._update_state()
  assert enabled == [True]


def test_both_uis_take_the_same_alert():
  from openpilot.selfdrive.ui.mici.onroad import alert_renderer as M
  assert M.get_alert is A.get_alert


def test_the_locked_reboot_button_is_grey_and_no_other_button_takes_its_place(steers, monkeypatch):
  """a hidden one left its place to "Acknowledge Excessive Actuation", where a tap deletes that alert"""
  from openpilot.selfdrive.ui.widgets import offroad_alerts as W
  monkeypatch.setattr(W.gui_app, "font", lambda *a: None)
  for name in ("HtmlRenderer", "GuiScrollPanel"):
    monkeypatch.setattr(W, name, lambda *a, **kw: None)
  alert, drawn = W.UpdateAlert(), []
  for name in ("dismiss_btn", "reboot_btn", "excessive_actuation_btn", "snooze_btn"):
    monkeypatch.setattr(getattr(alert, name), "render", lambda name=name: drawn.append(name))
  steers.begin()
  alert._render_footer(W.rl.Rectangle(0, 0, 2000, 1000))
  assert drawn == ["dismiss_btn", "reboot_btn"] and alert.reboot_btn.enabled is not U.ui_state.in_control
