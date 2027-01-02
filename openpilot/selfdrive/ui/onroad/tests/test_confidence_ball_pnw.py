"""jlball2pnw: the confidence ball is a little bigger while the JL mark is filled. Its value is of the model that fills modelV2 (bigdrive3pnw)."""
import math
from types import SimpleNamespace

import raylib_nb as rl
import pytest

from openpilot.cereal import messaging
from openpilot.selfdrive.ui.onroad import confidence_ball as B
from openpilot.selfdrive.ui.ui_state import UIStatus

SMALL = 0.3


@pytest.fixture
def world(monkeypatch):
  md = messaging.new_message("modelV2").modelV2
  ui = SimpleNamespace(status=UIStatus.ENGAGED, started=True, sm={"modelV2": md})
  monkeypatch.setattr(B, "ui_state", ui)
  ball = B.ConfidenceBallRenderer()

  def show(drives, big=True, conf=.9):
    """-> the value that goes into the filter, and the radius that is drawn."""
    md.big, ball.big_drives = big, drives
    md.meta.disengagePredictions.brakeDisengageProbs, md.meta.disengagePredictions.steerOverrideProbs = [1 - conf] * 5, [0.] * 5
    values, circles = [], []
    with monkeypatch.context() as m:
      m.setattr(ball._filter, "update", values.append)
      m.setattr(B, "rl", SimpleNamespace(Rectangle=rl.Rectangle, Color=rl.Color, Vector2=rl.Vector2, draw_rectangle_rounded=lambda *a: None,
                                         draw_circle_gradient=lambda c, r, *a: circles.append(r)))
      ball._update_state()
      ball._render(rl.Rectangle(30, 30, 2100, 1020))
    return round(values[0], 5), circles[0]
  return SimpleNamespace(show=show, ball=ball, ui=ui)


def test_the_value_is_of_the_model_that_drives_and_the_big_one_is_bigger(world):
  assert world.show(False, big=False, conf=SMALL) == (SMALL, 24)
  assert world.show(True) == (.9, 30)
  assert world.show(False) == (.9, 24), "a start by the small model: the mark is not filled"
  assert world.show(True, big=False, conf=SMALL) == (SMALL, 24), "it has just handed over, the mark follows"


def test_disengaged_is_as_before(world):
  assert world.show(True) == (.9, 30)
  world.ui.status = UIStatus.DISENGAGED
  assert world.show(True) == (-.5, 24)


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
