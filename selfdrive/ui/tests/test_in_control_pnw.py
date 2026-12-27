"""reviewfix2pnw: nothing in the settings restarts openpilot while it steers, also when only MADS steers, and a dead selfdrived is loud then."""
import re
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

from cereal import messaging
from openpilot.selfdrive.ui import soundd, ui_state as U
from openpilot.selfdrive.ui.layouts.settings import developer as D, device as V, software as S, toggles as T
from openpilot.selfdrive.ui.lib.in_control import in_control
from openpilot.selfdrive.ui.mici.layouts import offroad_alerts as MO
from openpilot.selfdrive.ui.mici.layouts.settings import device as MD
from openpilot.selfdrive.ui.mici.onroad import alert_renderer as MA
from openpilot.selfdrive.ui.onroad import alert_renderer as A
from openpilot.selfdrive.ui.widgets import offroad_alerts as O

RESTARTS = ("OpenpilotEnabledToggle", "DisengageOnBrake", "NoFordAngleSteering", "RecordFront", "RecordAudio")


@pytest.fixture(autouse=True)
def no_font(monkeypatch):
  """There is no window, so the fonts here are empty ones: raylib reads their null glyph table and the process crashes."""
  import pyray as rl
  from openpilot.system.ui.lib import text_measure
  monkeypatch.setattr(rl, "measure_text_ex", lambda font, text, size, spacing: rl.Vector2(len(text) * size / 2, size))
  monkeypatch.setattr(text_measure, "_cache", {})   # these sizes stay in this file


class Sm(dict):
  pass


def ui_sm(engaged=False, mads=False, available=True, v_ego=0., alive=True, silent=0.):
  names = ("selfdriveState", "madsState", "carState", "deviceState")
  sm = Sm({s: getattr(messaging.new_message(s), s) for s in names})
  sm["selfdriveState"].enabled = engaged
  sm["madsState"].enabled, sm["madsState"].available = mads, available
  sm["carState"].vEgo = v_ego
  sm["deviceState"].started = True
  sm.alive = dict.fromkeys(names, alive)
  sm.updated = dict.fromkeys(names, False)
  sm.recv_frame = dict.fromkeys(names, 1)
  sm.recv_time = dict.fromkeys(names, time.monotonic() - silent)
  return sm


STATES = [({}, False), ({"engaged": True}, True), ({"mads": True}, True), ({"mads": True, "available": False}, False)]


@pytest.mark.parametrize("state, steers", STATES)
def test_in_control(state, steers):
  assert in_control(ui_sm(**state)) is steers


@pytest.mark.parametrize("state, steers", STATES)
def test_a_dead_selfdrived_is_loud_and_red_when_it_was_steering(monkeypatch, state, steers):
  sm = ui_sm(**state, silent=6.)
  monkeypatch.setattr(A, "TICI", True)
  monkeypatch.setattr(A, "ui_state", SimpleNamespace(started_time=0., started_frame=0))
  assert soundd.check_selfdrive_timeout_alert(sm) is steers
  assert A.AlertRenderer.get_alert(None, sm) is (A.ALERT_CRITICAL_TIMEOUT if steers else A.ALERT_CRITICAL_REBOOT)
  monkeypatch.setattr(MA, "TICI", True)
  monkeypatch.setattr(MA, "ui_state", A.ui_state)
  assert MA.AlertRenderer.get_alert(None, sm) is (MA.ALERT_CRITICAL_TIMEOUT if steers else MA.ALERT_CRITICAL_REBOOT)


def test_soundd_gets_the_message():
  assert "'madsState'" in re.search(r"sm = messaging.SubMaster\((.*)\)", Path(soundd.__file__).read_text())[1]


@pytest.mark.parametrize("state, steers", STATES[:3])
def test_no_restart_switch_works_while_openpilot_steers(monkeypatch, state, steers):
  import pyray as rl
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
  monkeypatch.setattr(U.ui_state, "params", params)   # not the host's own CarParamsPersistent
  params.put_bool("PandaMadsSafety", True)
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


@pytest.mark.parametrize("state, steers", STATES[:3])
def test_install_and_uninstall_are_locked(monkeypatch, state, steers):
  """also with `started` False, as in an ignition flicker"""
  import pyray as rl
  from openpilot.common.params import Params
  from openpilot.system.ui.lib.application import gui_app
  from openpilot.system.ui.widgets import DialogResult
  monkeypatch.setattr(type(gui_app), "font", lambda self, weight=None: rl.Font())
  monkeypatch.setattr(type(gui_app), "texture", lambda self, *args, **kw: rl.Texture())
  params, dialogs = Params(), []
  monkeypatch.setattr(U.ui_state, "sm", ui_sm(**state))
  monkeypatch.setattr(U.ui_state, "started", False)
  monkeypatch.setattr(U.ui_state, "params", params)
  monkeypatch.setattr(S, "ConfirmDialog", lambda *a, callback, **kw: callback)
  monkeypatch.setattr(gui_app, "push_widget", dialogs.append)
  params.put_bool("UpdateAvailable", True)
  layout = S.SoftwareLayout()
  layout._update_state()
  uninstall = next(i for i in layout._scroller._items if getattr(i, "title", None) == "Uninstall")
  assert layout._install_btn.is_visible is not steers and uninstall.action_item.enabled is not steers
  layout._on_uninstall()
  dialogs[0](DialogResult.CONFIRM)
  assert params.get_bool("DoUninstall") is not steers


@pytest.fixture
def screen(monkeypatch):
  """`tap(confirm)` accepts the last dialog, `done` is what then restarts something, `logged` the refusals"""
  import pyray as rl
  from openpilot.common.params import Params
  from openpilot.system.ui.lib.application import gui_app
  from openpilot.system.ui.widgets import DialogResult
  s = SimpleNamespace(sm=ui_sm(), params=Params(), dialogs=[], done=[], logged=[])
  monkeypatch.setattr(type(gui_app), "font", lambda self, weight=None: rl.Font())
  monkeypatch.setattr(type(gui_app), "texture", lambda self, *args, **kw: rl.Texture())
  monkeypatch.setattr(gui_app, "push_widget", s.dialogs.append)
  monkeypatch.setattr(U.ui_state, "sm", s.sm)
  monkeypatch.setattr(U.ui_state, "started", False)
  monkeypatch.setattr(U.ui_state, "params", s.params)
  monkeypatch.setattr(U.cloudlog, "warning", lambda text: s.logged.append(text) if "refused" in text else None)
  for m in (S, V):
    monkeypatch.setattr(m, "ConfirmDialog", lambda *a, callback, **kw: lambda: callback(DialogResult.CONFIRM))
  monkeypatch.setattr(MD, "BigConfirmationDialog", lambda title, icon, callback, **kw: callback)
  for m in (O, MO):
    monkeypatch.setattr(m, "HARDWARE", SimpleNamespace(reboot=lambda: s.done.append("reboot")))
  return s


def confirmed(s, open_dialog):
  open_dialog()
  return s.dialogs.pop()


RESTART_TAPS = {
  "home screen": lambda s: O.UpdateAlert().reboot_btn._click_callback,
  "home screen, comma 4": lambda s: MO.MiciOffroadAlerts().alert_items[0]._click_callback,
  "install update": lambda s: S.SoftwareLayout()._on_install_update,
  "uninstall": lambda s: confirmed(s, S.SoftwareLayout()._on_uninstall),
  "reboot": lambda s: confirmed(s, V.DeviceLayout()._reboot_prompt),
  "power off": lambda s: confirmed(s, V.DeviceLayout()._power_off_prompt),
  "reset calibration": lambda s: confirmed(s, V.DeviceLayout()._reset_calibration_prompt),
  "comma 4 settings": lambda s: confirmed(s, lambda: MD._engaged_confirmation_click(lambda: s.done.append("reboot"), "reboot", None)),
}


@pytest.mark.parametrize("state, steers", STATES[:3])
@pytest.mark.parametrize("tap", RESTART_TAPS.values(), ids=RESTART_TAPS)
def test_a_tap_that_comes_after_openpilot_took_control_is_refused_and_logged(screen, tap, state, steers):
  s = screen
  tapped = tap(s)   # the button or the dialog is on the screen already
  s.sm["selfdriveState"].enabled, s.sm["madsState"].enabled = state.get("engaged", False), state.get("mads", False)
  tapped()
  time.sleep(0.2)   # put_bool_nonblocking
  did = s.done or [p for p in ("DoReboot", "DoShutdown", "DoUninstall", "OnroadCycleRequested") if s.params.get_bool(p)]
  assert bool(did) is not steers and len(s.logged) == steers


def test_the_home_screen_button_is_grey_while_openpilot_steers(screen):
  button = O.UpdateAlert().reboot_btn
  assert button.enabled
  screen.sm["madsState"].enabled = True
  assert not button.enabled


def test_the_update_button_of_the_comma_4_comes_back_after_the_lock(screen):
  button = MD.UpdateOpenpilotBigButton()
  screen.sm["madsState"].enabled = True
  button._update_state()
  assert not button.enabled
  screen.sm["madsState"].enabled = False
  button._update_state()
  assert button.enabled


def test_update_now_of_the_comma_4_is_refused_too(screen, monkeypatch):
  monkeypatch.setattr(MD, "system_time_valid", lambda: True)
  button = MD.UpdateOpenpilotBigButton()
  button.set_value("update now")
  for steers in (True, False):   # no frame between the engagement and the tap
    screen.sm["selfdriveState"].enabled = steers
    button._handle_mouse_release(None)
    time.sleep(0.2)
    assert screen.params.get_bool("DoReboot") is not steers and len(screen.logged) == 1
