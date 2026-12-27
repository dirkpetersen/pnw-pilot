"""jlball2pnw: the confidence ball shows the big model's value, a little bigger, while the JL mark is filled. Else it is as before."""
import math
import time
from types import SimpleNamespace

import raylib_nb as rl
import pytest

from openpilot.cereal import messaging
from openpilot.selfdrive.ui.onroad import confidence_ball as B
from openpilot.selfdrive.ui.ui_state import UIStatus

SMALL = 0.3


@pytest.fixture
def world(monkeypatch):
  md, source, lines = messaging.new_message("modelV2").modelV2, messaging.new_message("customReserved6").customReserved6, []
  md.meta.disengagePredictions.brakeDisengageProbs, md.meta.disengagePredictions.steerOverrideProbs = [1 - SMALL] * 5, [0.] * 5

  class Sm(dict):
    logMonoTime = {"customReserved6": 0}
  ui = SimpleNamespace(status=UIStatus.ENGAGED, started=True, sm=Sm(modelV2=md, customReserved6=source))
  monkeypatch.setattr(B, "ui_state", ui)
  monkeypatch.setattr(B, "cloudlog", SimpleNamespace(warning=lines.append))
  ball = B.ConfidenceBallRenderer()

  def show(drives, big=True, conf=.9, age=.02):
    """-> the value that goes into the filter, and the radius that is drawn."""
    source.big, source.confidence, ball.big_drives = big, conf, drives
    ui.sm.logMonoTime["customReserved6"] = time.monotonic_ns() - int(age * 1e9)
    values, circles = [], []
    with monkeypatch.context() as m:
      m.setattr(ball._filter, "update", values.append)
      m.setattr(B, "rl", SimpleNamespace(Rectangle=rl.Rectangle, Color=rl.Color, Vector2=rl.Vector2, draw_rectangle_rounded=lambda *a: None,
                                         draw_circle_gradient=lambda c, r, *a: circles.append(r)))
      ball._update_state()
      ball._render(rl.Rectangle(30, 30, 2100, 1020))
    return round(values[0], 5), circles[0]
  return SimpleNamespace(show=show, ball=ball, lines=lines, ui=ui, source=source)


def test_the_big_model_has_its_own_value_and_size(world):
  assert world.show(False) == (SMALL, 24), "the mark is not filled: no drive, a dry run, or a start by the small model"
  assert world.show(True) == (.9, 30)
  assert world.show(True, conf=0.) == (0., 30) and world.show(True, conf=1.) == (1., 30)
  assert world.show(False) == (SMALL, 24) and world.lines == []


@pytest.mark.parametrize("bad", [{"conf": math.nan}, {"conf": math.inf}, {"conf": 1.1}, {"conf": -.1}, {"age": .51}, {"age": 1e4}, {"age": -1.}])
def test_a_value_that_is_not_known_is_the_small_models_and_logged_once_per_change(world, bad):
  assert [world.show(True, **bad) for _ in range(5)] == [(SMALL, 24)] * 5 and len(world.lines) == 1
  assert world.show(True, age=.45) == (.9, 30) and len(world.lines) == 2
  assert world.show(True, **bad) == (SMALL, 24) and len(world.lines) == 3
  assert math.isfinite(world.ball._filter.x)


def test_the_next_drive_of_the_big_model_has_its_own_log_line(world):
  for n in (1, 2):
    assert world.show(True, conf=math.nan) == (SMALL, 24) and len(world.lines) == n
    world.show(False)
  assert world.show(True) == (.9, 30) and len(world.lines) == 2, "nothing is back: it was not away in this one"


@pytest.mark.parametrize("conf, lines", [(math.nan, 2), (.9, 1)])
def test_a_change_of_the_model_while_disengaged_also_ends_the_case(world, conf, lines):
  world.show(True, conf=math.nan)
  world.ui.status = UIStatus.DISENGAGED
  world.show(False)
  world.ui.status = UIStatus.ENGAGED
  world.show(True, conf=conf)
  assert len(world.lines) == lines


def test_never_sent_is_not_known(world):
  world.ui.sm["customReserved6"] = messaging.new_message("customReserved6").customReserved6
  world.ball.big_drives = True
  world.ball._update_state()   # logMonoTime 0
  assert world.ball._radius == 24 and len(world.lines) == 1


def test_a_hand_over_that_the_mark_does_not_show_yet_is_the_small_model_without_a_log_line(world):
  assert world.show(True, big=False, conf=math.nan) == (SMALL, 24) and world.lines == []


def test_disengaged_is_as_before(world):
  assert world.show(True) == (.9, 30)
  world.ui.status = UIStatus.DISENGAGED
  assert world.show(True) == (-.5, 24)


def test_a_change_of_the_source_goes_through_the_filter(world):
  ball = world.ball
  world.source.big, world.source.confidence = True, 1.
  for _ in range(1000):
    ball._update_state()
  before, ball.big_drives = ball._filter.x, True
  world.ui.sm.logMonoTime["customReserved6"] = time.monotonic_ns()
  ball._update_state()
  assert before == pytest.approx(SMALL, abs=1e-3) and before < ball._filter.x < before + .1


@pytest.mark.parametrize("screen", [rl.Rectangle(30, 30, 2100, 1020), rl.Rectangle(330, 30, 1800, 1020)])
def test_the_bigger_ball_stays_in_the_picture_and_off_the_wheel_button(world, monkeypatch, screen):
  from openpilot.selfdrive.ui.onroad.hud_renderer import UI_CONFIG
  got = []
  monkeypatch.setattr(B, "rl", SimpleNamespace(Rectangle=rl.Rectangle, Color=rl.Color, Vector2=rl.Vector2, draw_rectangle_rounded=lambda *a: None,
                                               draw_circle_gradient=lambda c, r, *a: got.append((c.x, c.y, r))))
  world.ball._radius = B.BIG_RADIUS
  for world.ball._filter.x in (-.5, 1.):
    world.ball._render(screen)
  size = UI_CONFIG.button_size / 2
  wheel = screen.x + screen.width - UI_CONFIG.border_size - size, screen.y + UI_CONFIG.border_size + size
  for x, y, r in got:
    assert x + r <= screen.x + screen.width and y + r <= screen.y + screen.height and math.dist((x, y), wheel) > r + size
