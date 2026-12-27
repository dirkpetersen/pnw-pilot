"""port0113: what came back on top of the 0.11.3 interface: the mode button, the Chill path colour and the firehose state."""
import os
import subprocess
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.common.params import Params
from openpilot.selfdrive.ui.mici.layouts.settings import firehose
from openpilot.selfdrive.ui.mici.layouts.settings.firehose import FirehoseLayoutBase
from openpilot.selfdrive.ui.onroad import augmented_road_view as view, model_renderer as mr
from openpilot.selfdrive.ui.soundd import BASEDIR, LOST_FILE, SIREN_FILE, Soundd
from openpilot.system.loggerd import uploader


def ui(exp, long=True, throttle=True):
  return SimpleNamespace(sm={"selfdriveStatePnw": SimpleNamespace(experimentalMode=exp), "longitudinalPlan": SimpleNamespace(allowThrottle=throttle)},
                         has_longitudinal_control=long)


def path(monkeypatch, state, frames=200):
  """The gradient of the path after `frames` drawn frames."""
  got = []
  monkeypatch.setattr(mr, "ui_state", state)
  monkeypatch.setattr(mr, "draw_polygon", lambda rect, points, color=None, gradient=None: got.append(gradient))
  r = object.__new__(mr.ModelRenderer)
  r._rect = None
  r._path = SimpleNamespace(projected_points=np.ones((4, 2)))
  r._path_gradient = mr.Gradient(start=(0., 1.), end=(0., 0.), colors=["acceleration"] * 2, stops=[0., 1.])
  r._blend_filter = mr.FirstOrderFilter(1.0, 0.25, 1 / 20)
  for _ in range(frames):
    r._draw_path()
  return got[-1].colors


def rgba(colors):
  return [(c.r, c.g, c.b, c.a) for c in colors]


def test_path_shows_acceleration_only_in_experimental(monkeypatch):
  assert path(monkeypatch, ui(exp=True)) == ["acceleration"] * 2
  assert rgba(path(monkeypatch, ui(exp=False))) == rgba(mr.STOCK_PATH_GRADIENT.colors)


@pytest.mark.parametrize("long, want", [(True, mr.NO_THROTTLE_COLORS), (False, mr.STOCK_PATH_GRADIENT.colors)])
def test_path_is_grey_in_chill_while_the_planner_allows_no_gas(monkeypatch, long, want):
  assert rgba(path(monkeypatch, ui(exp=False, long=long, throttle=False))) == rgba(want)


@pytest.mark.parametrize("on_button", [True, False])
def test_a_touch_on_the_mode_button_does_not_also_open_the_sidebar(on_button):
  clicks = []
  v = SimpleNamespace(_hud_renderer=SimpleNamespace(user_interacting=lambda: on_button), _click_callback=lambda: clicks.append(1))
  view.AugmentedRoadView._handle_mouse_press(v, None)
  assert bool(clicks) != on_button


@pytest.mark.parametrize("net, reason, color", [(0, None, "RED"), (1, "not_preferred_wifi", "RED"), (1, None, "GREEN"), (1, ZeroDivisionError, "RED")])
def test_firehose_says_what_the_uploader_does(monkeypatch, net, reason, color):
  def pause(network_type, at_home):
    if reason is ZeroDivisionError:
      raise reason
    return reason
  monkeypatch.setattr(uploader, "upload_pause_reason", pause)
  logged = []
  monkeypatch.setattr(firehose.cloudlog, "exception", logged.append)
  from openpilot.cereal import messaging
  ds = messaging.new_message("deviceState").deviceState
  ds.networkType = net
  monkeypatch.setattr(firehose, "ui_state", SimpleNamespace(sm={"deviceState": ds}))
  page = SimpleNamespace(_params=Params(), RED="RED", GREEN="GREEN")
  text, got = FirehoseLayoutBase._compute_status(page)
  assert got == color and text.startswith("ACTIVE") == (color == "GREEN")
  assert ("UNKNOWN" in text) == bool(logged) == (reason is ZeroDivisionError)


def test_our_two_sounds_load(monkeypatch):
  """A wrong folder only gives a log line and silence, so check it here."""
  for name in (LOST_FILE, SIREN_FILE):
    with open(f"{BASEDIR}/openpilot/selfdrive/assets/sounds/{name}", "rb") as f:
      if f.read(7) == b"version":
        pytest.skip("the sounds are git LFS pointers here")
  s = Soundd()
  assert s.tone_sound is not None and s.siren_sound is not None


DRAW = '''
import raylib_nb as rl
rl.set_config_flags(rl.ConfigFlags.FLAG_WINDOW_HIDDEN)
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
from openpilot.system.ui.lib.application import gui_app
from openpilot.selfdrive.ui.onroad.augmented_road_view import AugmentedRoadView
gui_app.init_window("test", fps=60)
v = AugmentedRoadView()
gui_app.push_widget(v)
ui_state.started, ui_state.status = True, UIStatus.ENGAGED
frames = gui_app.render()
for _ in range(3):
  next(frames)
box = rl.Rectangle(0, 0, 2160, 1080)
v.location_services_renderer._draw_police_banner(box, {"dist_mi": .3, "town": "Town", "dir": "N"})
v.speed_limit_renderer.speed_limit, v.speed_limit_renderer.speed_limit_valid = 45., True
v.speed_limit_renderer._warn_value, v.speed_limit_renderer._warn_until = 45., 1e12
v.speed_limit_renderer._render(box)
v.jetlink_lost_renderer._left = 3.
v.jetlink_lost_renderer._render(box)
v._hud_renderer._exp_button._render_hint()
next(frames)
print("drawn", flush=True)
import os
os._exit(0)
'''


def test_the_driving_view_draws_with_the_real_raylib():
  """raylib_nb checks the type of every argument, and the other tests use a fake one: a wrong call is a UI that crashes only while driving."""
  env = {**os.environ, "BIG": "1", "OFFSCREEN": "1", "SCALE": "0.25", "RAYLIB_BACKEND": "headless"}
  got = subprocess.run([sys.executable, "-c", DRAW], env=env, capture_output=True, text=True, timeout=120)
  assert "drawn" in got.stdout, got.stderr[-3000:]


def test_a_car_name_that_fails_is_logged_once_and_shows_online(monkeypatch):
  from openpilot.selfdrive.ui.layouts import sidebar as M
  logged = []
  monkeypatch.setattr(M, "display_name", lambda CP: 1 / 0)
  monkeypatch.setattr(M.cloudlog, "exception", logged.append)
  monkeypatch.setattr(M, "ui_state", SimpleNamespace(panda_type=M.log.PandaState.PandaType.tres, started=False, CP=None))
  me = SimpleNamespace(_name_error_logged=False, _panda_status=M.MetricData("VEHICLE", "", M.Colors.GOOD))
  for _ in range(3):
    M.Sidebar._update_panda_status(me)
  assert len(logged) == 1 and me._panda_status.value == "ONLINE"


def test_the_driver_monitoring_text_tells_the_real_lockout():
  from openpilot.common.realtime import DT_DMON
  from openpilot.selfdrive.monitoring.policy_pnw import PnwDriverMonitoring
  from openpilot.selfdrive.ui.layouts.settings.toggles import DESCRIPTIONS
  s = PnwDriverMonitoring().settings
  assert (s._MAX_ALERT_3, s._MAX_NO_RESPONSE, s._NO_RESPONSE_TIMEOUT) == (2, 1, 5.)
  assert [round(t * DT_DMON / 60) for t in s._LOCKOUT_TIMES] == [1, 5, 15, 30]
  text = DESCRIPTIONS["DmMode"]
  assert "two red alerts, or one that stays red for 5 s, block engagement for 1 minute" in text
  assert "the next blocks last 5, 15 and then 30 minutes, until the next ignition cycle" in text


ALERTS = '''
import os
import re
import time
import raylib_nb as rl
rl.set_config_flags(rl.ConfigFlags.FLAG_WINDOW_HIDDEN)
from opendbc.car.structs import car
from openpilot.cereal import log, messaging
from openpilot.selfdrive.selfdrived import events
from openpilot.selfdrive.selfdrived.events import EVENTS, EVENT_NAME, Alert
from openpilot.selfdrive.ui.onroad import alert_renderer as A
from openpilot.selfdrive.ui.soundd import sound_list
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app

gui_app.init_window("test", fps=60)
renderer = A.AlertRenderer()
sm = ui_state.sm
# selfdrived has more services than the UI
events_sm = messaging.SubMaster(sorted(set(re.findall(r"sm(?:\\.\\w+)?\\['(\\w+)'\\]", open(events.__file__).read()))))
ui_state.started, ui_state.started_frame, ui_state.started_time = True, 0, time.monotonic()
CP, CS = car.CarParams.new_message(), car.CarState.new_message()
drawn, green = 0, set()
gui_app.push_widget(renderer)
frames = gui_app.render()
for event, types in EVENTS.items():
  for kind, alert in types.items():
    if not isinstance(alert, Alert):
      alert = alert(CP, CS, events_sm, False, 100, log.LongitudinalPersonality.standard)
    msg = messaging.new_message("selfdriveState")
    ss = msg.selfdriveState
    ss.alertText1, ss.alertText2, ss.alertSize, ss.alertStatus = alert.alert_text_1, alert.alert_text_2, alert.alert_size, alert.alert_status
    ss.alertHudVisual, ss.alertSound, ss.alertType = alert.visual_alert, alert.audible_alert, f"{EVENT_NAME[event]}/{kind}"
    assert ss.alertSound.raw == 0 or ss.alertSound.raw in sound_list, ss.alertType
    sm.update_msgs(time.monotonic(), [msg.as_reader()])
    sm.frame += 1
    sm.recv_frame["selfdriveState"] = sm.frame
    got = A.get_alert(sm)
    assert (got is None) == (ss.alertSize.raw == 0), ss.alertType
    if got is not None:
      assert (got.text1, got.text2, got.alert_type) == (alert.alert_text_1, alert.alert_text_2, ss.alertType)
      next(frames)
      drawn += 1
      if ss.alertType.startswith(A.GREEN_LIGHT_ALERT_TYPES):
        green.add(EVENT_NAME[event])
print("drawn", drawn, sorted(green), flush=True)
os._exit(0)
'''


def test_every_real_alert_is_drawn_and_has_its_sound():
  env = {**os.environ, "BIG": "1", "OFFSCREEN": "1", "SCALE": "0.25", "RAYLIB_BACKEND": "headless"}
  got = subprocess.run([sys.executable, "-c", ALERTS], env=env, capture_output=True, text=True, timeout=120)
  line = next((x for x in got.stdout.splitlines() if x.startswith("drawn")), "")
  assert line and int(line.split()[1]) > 100, got.stderr[-3000:]
  assert line.endswith("['greenLight', 'leadDeparting']"), line
