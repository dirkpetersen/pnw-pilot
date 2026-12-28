"""jlswitch2pnw: the sign "BIG MODEL LOST": when, how long, what goes before it, and the words. The real file and renderers; no window."""
import os
from types import SimpleNamespace

import raylib_nb as rl
import pytest

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.selfdrive.ui.onroad import augmented_road_view as view, jetlink_lost as L, location_services_status as loc
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.jetlink_pnw import adapter as J
from openpilot.system.ui.lib.application import gui_app

AlertSize = log.SelfdriveState.AlertSize
SCREENS = [rl.Rectangle(30, 30, 2100, 1020), rl.Rectangle(330, 30, 1800, 1020)]   # without and with the sidebar
FPS = 20


class Raylib:
  """Real raylib, but what is drawn is kept."""
  def __init__(self):
    self.boxes, self.borders, self.texts = [], 0, []

  def __getattr__(self, name):
    if name == "draw_rectangle_rounded":
      return lambda rect, *a: self.boxes.append((rect, a[-1]))
    if name == "draw_rectangle_rounded_lines_ex":
      return lambda *a: setattr(self, "borders", self.borders + 1)
    if name == "draw_text_ex":
      return lambda font, text, at, size, *a: self.texts.append((text, at, size))
    return getattr(rl, name)


@pytest.fixture
def world(tmp_path, monkeypatch):
  monkeypatch.setattr(J, "LOST", tmp_path / "lost")
  Params().put_bool("DisableJetlink", False, block=True)
  monkeypatch.setattr(ui_state, "params", Params())
  monkeypatch.setattr(type(gui_app), "font", lambda self, weight=None: rl.Font())
  now, lines, drawn = [1000.0], [], Raylib()
  clock = SimpleNamespace(monotonic=lambda: now[0], monotonic_ns=lambda: round(now[0] * 1e9))
  for m in (L, J, loc):
    monkeypatch.setattr(m, "time", clock)
  monkeypatch.setattr(L, "cloudlog", SimpleNamespace(exception=lines.append, warning=lines.append))
  for m in (L, loc):
    monkeypatch.setattr(m, "rl", drawn)
    monkeypatch.setattr(m, "measure_text_cached", lambda font, text, size: rl.Vector2(len(text) * size * .7, size))
  alert = SimpleNamespace(alertSize=AlertSize.none)
  monkeypatch.setattr(ui_state, "sm", {"selfdriveState": alert})
  w = SimpleNamespace(now=now, lines=lines, drawn=drawn, alert=alert, sign=L.JetlinkLostRenderer(), screen=SCREENS[0])

  def frames(n):
    """How many of the next n frames show the sign."""
    shown = 0
    for _ in range(n):
      now[0] += 1 / FPS
      before = len(drawn.boxes)
      w.sign._update_state()
      w.sign._render(w.screen)
      shown += len(drawn.boxes) > before
    return shown
  w.frames = frames
  w.frames(5)
  return w


def test_four_seconds_for_each_loss_and_nothing_without_one(world):
  assert world.frames(100) == 0, "no file: the toggle is off, or nothing was lost"
  J.tell_lost()
  assert 4 * FPS - 2 <= world.frames(1000) <= 4 * FPS + 2
  J.tell_lost()
  assert world.frames(1000) >= 4 * FPS - 2
  assert world.lines == []


@pytest.mark.parametrize("raw", [b"1", b""])
def test_no_sign_when_jetlink_is_disabled_since(world, raw):
  """Neon: a loss in Park, the switch in the settings, and back to the road."""
  J.tell_lost()
  assert world.frames(FPS)
  with open(Params().get_param_path("DisableJetlink"), "wb") as f:
    f.write(raw)
  world.frames(FPS // 2)
  assert world.frames(1000) == 0


def test_the_words_are_true(world):
  J.tell_lost()
  world.frames(20)
  assert {t for t, _, _ in world.drawn.texts} == {"BIG MODEL LOST", "Small model drives"}


def test_an_old_loss_is_not_news(world):
  J.tell_lost()
  world.now[0] += L.OLD_S + 1   # the UI starts again, or the next drive
  world.sign = L.JetlinkLostRenderer()
  assert world.frames(200) == 0 and world.lines == []


def test_the_border_flashes_slower_than_two_times_a_second_and_the_words_stay(world):
  J.tell_lost()
  on = []
  for _ in range(4 * FPS):
    before = world.drawn.borders
    if world.frames(1):
      on.append(world.drawn.borders > before)
  starts = sum(b and not a for a, b in zip([False] + on, on, strict=False))
  assert on[0] and 5 <= starts <= 7 and .4 < sum(on) / len(on) < .6
  assert len(world.drawn.texts) == 2 * len(on)


def test_an_alert_goes_first_and_the_sign_comes_after_it(world):
  J.tell_lost()
  world.alert.alertSize = AlertSize.small
  assert world.frames(3 * FPS) == 0
  world.alert.alertSize = AlertSize.none
  assert world.frames(1000) >= 4 * FPS - 2
  J.tell_lost()
  world.sign.covered = True   # the police
  assert world.frames(1000) == 0 and len(world.lines) == 1, "never shown: that is said in the log"


def test_a_loss_between_two_reads_of_the_clock(world, monkeypatch):
  """Review finding 1: modeld writes the file while the UI reads it."""
  real = J.lost

  def lost():
    world.now[0] += .00005
    J.tell_lost()
    monkeypatch.setattr(J, "lost", real)
    return real()
  monkeypatch.setattr(J, "lost", lost)
  assert world.frames(1000) >= 4 * FPS - 2


def test_a_sign_that_began_late_is_shown_to_its_end(world):
  """Review finding 4: police for 14.8 s, then 0.2 s of the sign."""
  J.tell_lost()
  world.sign.covered = True
  world.frames(round((L.OLD_S - .3) * FPS))
  world.sign.covered = False
  assert world.frames(1000) >= 4 * FPS - 2 and world.lines == []


@pytest.mark.parametrize("away", [19, 3600])
def test_the_rest_of_an_old_sign_does_not_come_back(world, away):
  """Review 3, finding 2: half a second of it, then the settings, an alert or the next drive."""
  J.tell_lost()
  assert world.frames(15) >= 10
  world.sign.covered = True
  world.frames(1)
  world.sign.covered = False
  world.now[0] += away
  assert world.frames(1000) == 0 and world.lines == []


def test_nothing_later_than_19_s_after_the_loss(world):
  J.tell_lost()
  start = world.now[0]
  world.frames(10)
  world.sign.covered = True
  world.frames(round(17.5 * FPS))
  world.sign.covered = False
  assert 0 < world.frames(1000) <= 1.1 * FPS
  assert L.OLD_S + L.SHOW_S == 19 and world.now[0] > start + 19 and not world.sign.active()


@pytest.mark.parametrize("before", [.03, .06, .11])
def test_a_first_frame_at_the_edge_does_not_flicker(world, before):
  J.tell_lost()
  world.sign.covered = True
  world.frames(round((L.OLD_S - 1) * FPS))
  world.now[0] = world.sign._id * 1e-9 + L.OLD_S - before - 1 / FPS
  world.sign.covered = False
  assert world.frames(1000) >= 4 * FPS - 4 and world.lines == []


def test_a_new_loss_after_the_settings_gets_all_of_its_time(world):
  """Review 4, finding 3: 0.2 s of it went to the time away."""
  J.tell_lost()
  world.frames(10)
  world.now[0] += 25   # nothing is drawn
  J.tell_lost()
  assert world.frames(1000) >= 4 * FPS


def test_a_new_loss_during_a_sign_starts_again(world):
  J.tell_lost()
  world.frames(3 * FPS)
  J.tell_lost()
  assert world.frames(1000) >= 4 * FPS - 2


def test_a_file_that_cannot_be_read_is_logged_once(world, monkeypatch):
  (J.LOST.parent / "f").touch()
  monkeypatch.setattr(J, "LOST", J.LOST.parent / "f" / "lost")   # NotADirectoryError
  assert world.frames(200) == 0 and len(world.lines) == 1


@pytest.mark.parametrize("screen", SCREENS)
def test_it_stays_under_the_speed_and_its_words_stay_inside(world, screen):
  world.screen = screen
  J.tell_lost()
  world.frames(20)
  box, color = world.drawn.boxes[-1]
  assert box.y >= screen.y + loc.UI_CONFIG.header_height and box.y + box.height <= screen.y + screen.height
  assert box.x >= screen.x and box.x + box.width <= screen.x + screen.width
  assert max(color.r, color.g, color.b) < 40
  for text, at, size in world.drawn.texts:
    assert box.x + L.BORDER < at.x and at.x + len(text) * size * .7 < box.x + box.width - L.BORDER
    assert box.y + L.BORDER < at.y and at.y + size < box.y + box.height - L.BORDER


POLICE = {"enabled": True, "police": {"state": "alert", "dist_mi": .3, "uuid": "a"}}
JUICE = {"enabled": True, "juice": {"key": "j"}}


@pytest.mark.parametrize("st, warning, alert, shows", [
  ({"enabled": True}, False, AlertSize.none, "lost"), ({}, False, AlertSize.none, "lost"), (POLICE, False, AlertSize.none, "police"),
  (JUICE, False, AlertSize.none, "lost"), ({"enabled": True}, True, AlertSize.none, "nothing"), (POLICE, False, AlertSize.full, "nothing")])
def test_the_order_in_the_real_view(world, monkeypatch, st, warning, alert, shows):
  """Alert, then speed-limit warning and police, then this sign, then the price box: one of them at a time."""
  monkeypatch.setattr(ui_state, "params", Params())
  where = loc.LocationServicesStatusRenderer()
  seen = []
  monkeypatch.setattr(where, "_update_state", lambda: None)
  monkeypatch.setattr(where, "_draw_police_banner", lambda *a: seen.append("police"))
  monkeypatch.setattr(where, "_draw_juice_banner", lambda *a: seen.append("price"))
  where._st, where._cached_layout = st, ([], 40, 50, 100, 100) if st else None
  world.alert.alertSize = alert
  J.tell_lost()
  me = object.__new__(view.AugmentedRoadView)
  me.close = lambda: None
  for name in ("model_renderer", "_hud_renderer", "confidence_ball_renderer", "speed_limit_renderer", "everdrive_status_renderer", "ces_status_renderer",
               "jetlink_mark_renderer", "alert_renderer", "driver_state_renderer"):
    setattr(me, name, SimpleNamespace(render=lambda rect, name=name: seen.append(name), drives=False, stack_height=0.0, box_height=0.0, lift=0,
                                      warning_active=lambda: warning))

  def rendered(widget):
    def render(rect):
      widget._update_state()
      widget._render(rect)
    return render
  me.location_services_renderer, me.jetlink_lost_renderer = where, world.sign
  where.render, world.sign.render = rendered(where), rendered(world.sign)
  for name in ("_switch_stream_if_needed", "_update_calibration", "_draw_border"):
    monkeypatch.setattr(me, name, lambda *a: None, raising=False)
  monkeypatch.setattr(view.CameraView, "_render", lambda self, rect: None)
  monkeypatch.setattr(view, "get_alert", lambda sm: None)
  monkeypatch.setattr(view, "rl", SimpleNamespace(Rectangle=rl.Rectangle, begin_scissor_mode=lambda *a: None, end_scissor_mode=lambda: None))
  monkeypatch.setattr(ui_state, "started", True)
  for n in range(20):
    world.now[0] += 1 / FPS
    seen.clear()
    world.drawn.texts.clear()
    me._render(rl.Rectangle(0, 0, 2160, 1080))
    up = {"lost"} if "BIG MODEL LOST" in [t for t, _, _ in world.drawn.texts] else set()
    up |= {"police", "price"} & set(seen)
    if n > 0:   # the price box may go one frame later
      assert up == ({shows} - {"nothing"})
  assert seen[-2:] == ["alert_renderer", "driver_state_renderer"], "an alert is always drawn after it"


def test_only_a_loss_makes_the_file(world):
  assert J.lost() is None and not os.path.exists(J.LOST)
