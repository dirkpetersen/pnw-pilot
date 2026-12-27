"""port0113: every slowdown of ours lowers v_cruise. Upstream 0.11.3 brakes at most 0.5 m/s^2 for that, so the cruise speed stays an obstacle
in our MPC (docs/pnw/PLANNER0113.md). PEAK and T90 are what the planner of 3devpnw (0.11.1, 310e8d2d08) gave in this same scene."""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib import long_mpc
from openpilot.selfdrive.test.longitudinal_maneuvers.plant import Plant

SOURCES = ("vtsc", "speedadjust", "mapd", "set speed")   # vtsc: vision, map and the curve brain's need. speedadjust: posted limit and police
V0, V1, DT = 30., 15., 0.05
PEAK, T90 = -1.364, 11.75


def brake(source, e2e):
  """From 30 m/s, the source asks for 15 m/s after 2 s -> (hardest braking, s from the request until 90 % of the drop is done)."""
  p = Plant(speed=V0, e2e=e2e)
  update, target = p.planner.update, V0
  p.planner.vtsc.cap = lambda sm, v_cruise, v_ego: target if source == "vtsc" else v_cruise
  p.planner.speedadjust.cap = lambda sm, v_set, v_cruise, v_ego, ok: min(v_cruise, target) if source == "speedadjust" else v_cruise

  def with_map(sm):
    if source == "mapd":
      sm["mapdOut"] = SimpleNamespace(suggestedSpeed=target)
    update(sm)
  p.planner.update = with_map
  v, a = [], []
  for i in range(600):
    target = V0 if i < 40 else V1
    out = p.step(v_cruise=target if source == "set speed" else V0)
    v.append(out["speed"])
    a.append(out["acceleration"])
  return min(a), (np.argmax(np.array(v) < V0 - 0.9 * (V0 - V1)) - 40) * DT


@pytest.mark.parametrize("e2e", [False, True], ids=["chill", "experimental"])
@pytest.mark.parametrize("source", SOURCES)
def test_our_slowdowns_brake_as_in_3devpnw(source, e2e):
  peak, t90 = brake(source, e2e)
  assert peak == pytest.approx(PEAK, abs=0.03) and t90 == pytest.approx(T90, abs=0.2)


def test_the_check_sees_a_planner_that_brakes_softly(monkeypatch):
  """What upstream does: at most 0.5 m/s^2 for the cruise speed."""
  monkeypatch.setattr(long_mpc, "CRUISE_MIN_ACCEL", -0.5)
  assert brake("vtsc", False)[0] > PEAK + 0.3
