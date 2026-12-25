"""ssaactive2pnw closed-loop sim: the REAL LongitudinalPlanner and LongControl (Tesla HW3) with stopgo_sim's car (0.15 s delay, 0.25 s
lag). The driving model is a stub: it holds v0 with `hold` (0 = it does not care how fast the car is, the worst case), and from
stop_t on it asks for the constant braking that stops `see(v)` metres further on, reached at 1.5 m/s^3."""
import collections

import numpy as np
from openpilot.common.realtime import DT_CTRL, DT_MDL
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.lib.tests.stopgo_sim import make_cp
from openpilot.selfdrive.controls.lib.tests.test_setspeed_shadow_pnw import T_IDXS, build_sm

MODEL_JERK = 1.5  # m/s^3


def simulate(assist, v0, v_set, T=60., stop_t=np.inf, see=lambda v: 7. * v, hold=0., lead=None, experimental=lambda t: True, conf=lambda t, x: 1.):
  """-> array of (t, v, x, plan, a_car, lift, a_model, lead gap), and the stop line's x. lead: t, x -> (gap, v_lead) or None."""
  cp = make_cp()
  p, lc = LongitudinalPlanner(cp, init_v=v0), LongControl(cp)
  p._stopgo_mem = None
  p._set_speed_assist_on = lambda: assist
  p.ssa.conf.x = 1.
  v, x, a, a_model, v_lead = v0, 0., 0., 0., None
  line = np.inf
  queue = collections.deque([0.] * 15, maxlen=15)
  out = []
  for i in range(round(T / DT_CTRL)):
    t = i * DT_CTRL
    if i % round(DT_MDL / DT_CTRL) == 0:
      braking = t >= stop_t - 1e-6
      if braking and line == np.inf:
        line = x + see(v)
      want = hold * (v0 - v)
      if braking:
        want = min(want, -v ** 2 / (2. * max(line - x, 0.5)))
      a_model = float(np.clip(want, a_model - MODEL_JERK * DT_MDL, a_model + MODEL_JERK * DT_MDL))
      a_model = max(a_model, -3.5)
      ld = lead(t, x) if lead else None
      plan = v + a_model * T_IDXS if braking or not hold else v0 + (v - v0) * np.exp(-hold * T_IDXS)
      sm = build_sm(v, plan_v=np.maximum(plan, 0.), should_stop=bool(braking and v < 0.5), a_model=a_model, v_cruise=v_set,
                    lead=None if ld is None else (ld[0], ld[1] - v), experimental=experimental(t), conf=conf(t, x))
      sm['carState'].aEgo = float(a)
      if ld is not None:
        sm['radarState'].leadOne.aLeadK = 0. if v_lead is None else float((ld[1] - v_lead) / DT_MDL)
        v_lead = ld[1]
      p.update(sm)
      assert not p.ssa.err, p.ssa.err
      out.append((t, v, x, p.output_a_target, a, p.ssa.applied, a_model, np.inf if ld is None else ld[0]))
    if braking and v == 0.:
      break
    queue.append(lc.update(True, sm['carState'], p.output_a_target, p.output_should_stop, [-3.5, 2.0]))
    a += (queue[0] - a) * DT_CTRL / 0.25
    v_new = float(max(0., v + a * DT_CTRL))
    v, x = v_new, x + v_new * DT_CTRL
  return np.array(out), line
