"""port0113: the speed loop of our two cars is the one of 3devpnw (0.11.1). data/longcontrol_3devpnw.json holds the output of its LongControl
(310e8d2d08, opendbc 87cd781b3) for series(), every 10th frame. Written by: run main() of this file in a 3devpnw tree."""
import json
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np

from opendbc.car.car_helpers import interfaces
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState

DATA = Path(__file__).parent / "data" / "longcontrol_3devpnw.json"
CARS = ("FORD_F_150_LIGHTNING_MK1", "TESLA_MODEL_S_HW3")
LIM = (-3.5, 2.0)


def series(n=12000):
  """2 min at 100 Hz: (active, a_target, should_stop, aEgo, vEgo, brake, cruise standstill, smoothing on), all states and the limits"""
  rng = np.random.default_rng(7)
  t = np.arange(n)
  plan = np.interp(t, np.arange(0, n, 150), rng.uniform(-4., 2.5, n // 150) * rng.choice([0.2, 1.], n // 150))
  a_ego = np.roll(plan, 25) * 0.9 + rng.normal(0., 0.25, n)
  v = 10. + 10. * np.sin(t / 700.)
  hold = np.repeat(rng.random((4, n // 200)) < [[0.85], [0.3], [0.1], [0.7]], 200, axis=1)
  return [(bool(hold[0, i]), float(plan[i]), bool(hold[1, i]), float(a_ego[i]), float(v[i]), bool(hold[2, i]), i % 1700 < 90, bool(hold[3, i])) for i in t]


def outputs(car):
  cp = interfaces[car].get_non_essential_params(car)
  cp.openpilotLongitudinalControl = True
  lc, out, states = LongControl(cp), [], set()
  for active, a, stop, a_ego, v, brake, still, smooth in series():
    lc.smooth_p_on = smooth
    out.append(float(lc.update(active, NS(vEgo=v, aEgo=a_ego, brakePressed=brake, cruiseState=NS(standstill=still)), a, stop, LIM)))
    states.add(lc.long_control_state)
  assert states == {LongCtrlState.off, LongCtrlState.stopping, LongCtrlState.pid}
  return out


def test_both_cars_get_the_command_of_3devpnw():
  want = json.loads(DATA.read_text())
  for car in CARS:
    np.testing.assert_allclose(outputs(car)[::10], want[car], atol=1e-6, rtol=0, err_msg=car)


def test_another_car_has_the_loop_of_upstream():
  cp = interfaces["FORD_MUSTANG_MACH_E_MK1"].get_non_essential_params("FORD_MUSTANG_MACH_E_MK1")
  lc = LongControl(cp)
  assert lc.pid.k_p == 0. and lc.stopping_decel_rate == 1. and not lc.smooth_p


if __name__ == "__main__":
  print(json.dumps({car: [round(x, 9) for x in outputs(car)[::10]] for car in CARS}))
