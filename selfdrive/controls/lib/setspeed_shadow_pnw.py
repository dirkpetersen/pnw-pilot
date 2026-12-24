"""
Copyright (c) 2026-, Zeph Leggett.

The formula below (approach_accel, the gains, the rise and fall limits) is copied from zoompilot's Set Speed Assist
(e2e_set_speed/approach.py + controller.py, 2169d9bd2), which is licensed under the MIT License.
See the LICENSE.md file in the root directory of zoompilot for more details.

zoompilot's file headers say MIT, but its LICENSE.md is sunnypilot's custom license. Both notices are kept here; the full text
of that LICENSE.md is in setspeed_shadow_pnw_LICENSE.md next to this file.
Copyright (c) 2024, Haibin Wen, SUNNYPILOT LLC
"This software is licensed under a custom license requiring permission for use."
"This project uses software from Haibin Wen and SUNNYPILOT LLC and is licensed under a custom license requiring permission for use."

ssashadow2pnw: SHADOW (log-only). In Experimental mode the plan is min(mpc, model), and the model does not know the set
speed. Set Speed Assist lifts the model's acceleration toward what Chill would do. This computes that lift and logs it; it
returns nothing and the planner reads nothing back. Without the original's launch part (needs a radar lead under 8 m/s).

step() runs once per planner frame, status() feeds the "ssa" key of StopGoStatus -> ces_events. The first exception, or a
step that stays over its CPU budget, is logged once and turns the shadow off until plannerd restarts (= for the drive).
"""
import math
import time

import numpy as np

from cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.modeld.constants import ModelConstants

# ---- zoompilot's constants, unchanged (reasons and data: zoompilot docs/zoompilot/e2e-set-speed.md)
APPROACH_BP = [0., 4., 9., 14., 18., 25.]  # m/s
APPROACH_V = [1.5, 1.75, 1.45, 1.05, 0.85, 0.65]  # m/s^2
APPROACH_JERK_BP = [8., 14.]  # m/s
APPROACH_JERK_V = [0.1, 0.035]  # m/s^3
APPROACH_PERSONALITY_OFFSET = {
  log.LongitudinalPersonality.relaxed: -0.15,
  log.LongitudinalPersonality.standard: 0.,
  log.LongitudinalPersonality.aggressive: 0.15,
}  # m/s^2
MIN_SPEED = 5.0  # m/s
FULL_SPEED = 8.0  # m/s
GAIN_BP = [-0.3, -0.1]  # m/s^2
FADE_LAT_BP = [0.6, 1.0]  # m/s^2
HORIZON = 10.0  # s
LEAD_TTC_BP = [15., 25.]  # s
RISE_JERK = 0.2  # m/s^3
LIFT_FALL = 2.4  # m/s^3
FADE_JERK = 0.3  # m/s^3
MIN_GAP = 0.05  # m/s^2
HORIZON_MASK = np.asarray(ModelConstants.T_IDXS) <= HORIZON

# ---- the event record (ours)
EVENT_S = 10.0       # s watched after the last lifted frame, then the event closes
EVENT_MAX_S = 60.0   # s: a longer event is cut, its `n` ends in "+" and the next event goes on from there
ADD_ON = 0.05        # m/s^2 really added to the plan that counts as a lift
NEAR_STOP_V = 2.0    # m/s: "the car stopped", rolled stops included (2026-12-24: 1.4 and 1.6 m/s)
OP_BRAKE = -1.0      # m/s^2 plan: "openpilot braked"
EVENT_PUB_S = 5.0    # s a closed event stays in the status; ces_events samples it at ~1 Hz

# ---- CPU budget: this many frames in a row over it and the shadow is off
BUDGET_S = 0.003
BUDGET_FRAMES = 20


def approach_accel(v_ego: float, v_target: float, personality: int) -> float:
  """Max floor accel while closing on v_target; the (negative) gap at or above it."""
  gap = v_target - v_ego
  jerk = float(np.interp(v_ego, APPROACH_JERK_BP, APPROACH_JERK_V))
  ceiling = float(np.interp(v_ego, APPROACH_BP, APPROACH_V)) + APPROACH_PERSONALITY_OFFSET[personality]
  return min(math.sqrt(2. * jerk * max(gap, 0.)), gap, ceiling)


class SetSpeedShadow:
  def __init__(self, dt: float = DT_MDL):
    self.dt = dt
    self.err = ""     # not empty = off for the drive
    self.over = 0     # frames in a row over the CPU budget
    self.t = 0.
    self.ev: dict | None = None    # the open event
    self.last: dict | None = None  # the last closed one
    self.n = 0
    # like SteerEvent's evId: a counter alone would repeat after a plannerd restart
    self.salt = format(int(time.monotonic() * 1000) & 0xFFFFFF, "x")
    self.model_stop = False
    self.lift_t = self.closed_t = -math.inf
    self._reset("off")

  def _reset(self, why: str) -> None:
    self.why = why
    self.active = False
    self.lift = self.add = self.floor = self.fade = self.gain = self.a_model = self.set_gap = 0.
    self.e2e = -math.inf  # nothing to rise from yet: the next frame starts at the model's

  def _off(self, err: str) -> None:
    self.err = err
    try:
      cloudlog.exception(f"ssashadow2pnw: {err} -- shadow OFF for this drive, `ssa` telemetry stops; the planner is not affected")
    except Exception as e:   # an observer must not stop plannerd (never restarted): ces_events gets it through `ssa.err`
      self.err += f" (log failed: {type(e).__name__})"

  def step(self, sm, active: bool, long_active: bool, v_target: float, a_model: float, a_mpc: float, a_out: float,
           a_max: float) -> None:
    """long_active: openpilot controls the speed, not reset. active: that, in Experimental without a stop hand-off.
    v_target: the cruise speed after every cap. a_out / a_max: the plan that was really sent and its acceleration ceiling."""
    if self.err:
      return
    try:
      t0 = time.thread_time()
      self.t += self.dt
      cs = sm['carState']
      lead = sm['radarState'].leadOne if sm.alive['radarState'] else None
      self.model_stop = bool(sm['modelV2'].action.shouldStop)
      v_ego, a_out, a_max = float(cs.vEgo), float(a_out), float(a_max)
      finite = math.isfinite(v_ego) and math.isfinite(a_out) and math.isfinite(a_max)
      if not finite:
        self._reset("invalid")
      elif active:
        self.update(sm, cs, lead, float(v_target), float(a_model), float(a_mpc))
        # what the lift would have changed in the plan: the same min() and ceiling as the planner
        self.add = max(0., min(self.a_model + self.lift, float(a_mpc), a_max) - a_out) if self.lift > 0. else 0.
      else:
        self._reset("off")
      if finite:
        self._event(v_ego, a_out, long_active, bool(sm['selfdriveState'].enabled), bool(cs.brakePressed), lead)
      self.over = self.over + 1 if time.thread_time() - t0 > BUDGET_S else 0
      if self.over >= BUDGET_FRAMES:
        raise TimeoutError(f"over {BUDGET_S * 1e3:.0f} ms CPU for {BUDGET_FRAMES} frames in a row")
    except Exception as e:
      self._off(f"{type(e).__name__}: {e}"[:80])

  def update(self, sm, cs, lead, v_target: float, a_model: float, a_mpc: float) -> None:
    md = sm['modelV2']
    v_ego = cs.vEgo
    steer_lat = sm['controlsState'].curvature * v_ego ** 2
    has_lead = lead is not None and lead.status
    vel = np.asarray(md.velocity.x, dtype=float)
    yaw_rate = np.asarray(md.orientationRate.z, dtype=float)
    if (len(vel) != ModelConstants.IDX_N or len(yaw_rate) != ModelConstants.IDX_N or
        not (np.isfinite(vel).all() and np.isfinite(yaw_rate).all()) or
        not all(math.isfinite(x) for x in (v_ego, v_target, a_model, a_mpc, steer_lat)) or
        (has_lead and not (math.isfinite(lead.dRel) and math.isfinite(lead.vRel)))):
      self._reset("invalid")
      return

    self.active = True
    self.a_model = a_model
    self.set_gap = v_target - v_ego
    # what Chill would do, no harder than a production ACC. Our MPC already has the cruise speed in it
    pace = approach_accel(v_ego, v_target, sm['selfdriveState'].personality.raw)
    self.floor = min(a_mpc, pace)

    # the model's decision, now and over its plan; a closing lead counts as it nears contact
    lead_drop = 0.
    if has_lead and lead.vRel < 0.:
      lead_drop = -lead.vRel * float(np.interp(max(lead.dRel, 0.) / -lead.vRel, LEAD_TTC_BP, [1., 0.]))
    at_speed = float(np.interp(v_ego, [MIN_SPEED, FULL_SPEED], [0., 1.]))
    g_model = float(np.interp(a_model, GAIN_BP, [0., 1.]))
    g_plan = float(np.interp((float(np.min(vel[HORIZON_MASK])) - v_ego) / HORIZON, GAIN_BP, [0., 1.]))
    g_lead = float(np.interp(-lead_drop / HORIZON, GAIN_BP, [0., 1.]))
    self.gain = min(g_model, g_plan, g_lead) * at_speed

    # the road's bends at the current speed; falling on a jerk budget because the path flickers
    kappa_ahead = float(np.max((np.abs(yaw_rate) / np.maximum(vel, 1.))[HORIZON_MASK]))
    lat_ahead = max(abs(steer_lat), kappa_ahead * v_ego ** 2)
    gap = max(0., self.floor - a_model)
    self.fade = max(float(np.interp(lat_ahead, FADE_LAT_BP, [1., 0.])), self.fade - FADE_JERK * self.dt / max(gap, MIN_GAP))

    lane_change = md.meta.laneChangeState != log.LaneChangeState.off
    target = 0. if lane_change else self.gain * self.fade * gap
    rise = max(self.e2e + RISE_JERK * self.dt - a_model, 0.)
    fall = max(LIFT_FALL * self.dt, (1. - self.gain) * self.lift)
    self.lift = max(min(target, rise), self.lift - fall)
    self.e2e = a_model + self.lift

    # what holds the lift back most, "" = nothing
    if lane_change:
      self.why = "laneChange"
    elif self.model_stop and self.lift == 0.:
      self.why = "stop"
    elif gap == 0.:
      self.why = "leadMpc" if has_lead and a_mpc < pace else "noGap"
    else:
      worst, self.why = min((g_model, "model"), (g_plan, "plan"), (g_lead, "lead"), (at_speed, "lowSpeed"), (self.fade, "bend"))
      if worst >= 1.:
        self.why = ""

  def _event(self, v_ego: float, a_out: float, long_active: bool, enabled: bool, driver_brake: bool, lead) -> None:
    """Follow the car from the first lifted frame until EVENT_S without a lift. The *T fields are the seconds since the start
    when it FIRST happened, None = it did not."""
    lifting = self.add > ADD_ON
    if lifting:
      self.lift_t = self.t
    has_lead = lead is not None and bool(lead.status)
    ev = self.ev
    # not with under EVENT_PUB_S of watch left: the next event would close and replace this one before ces_events has read it
    cut = ev is not None and self.t - ev["t0"] >= EVENT_MAX_S and self.t - self.lift_t < EVENT_S - EVENT_PUB_S
    if ev is not None and (cut or self.t - self.lift_t >= EVENT_S):
      if cut:
        ev["n"] += "+"   # not finished: the next event starts on this frame and takes over the watch
      self.last, self.ev, self.closed_t = ev, None, self.t
    if self.ev is None:
      if not (lifting or cut):
        return
      self.n += 1
      self.ev = {"n": f"{self.salt}-{self.n}", "t0": self.t, "v0": v_ego, "gap": self.set_gap, "ld0": has_lead, "max": 0., "dv": 0.,
                 "onS": 0., "endT": self.lift_t - self.t, "vMin": v_ego, "aMin": None, "stopT": None, "mStopT": None, "drvT": None,
                 "opT": None, "leadT": None, "disT": None}
    ev = self.ev
    t = self.t - ev["t0"]
    if lifting:
      ev["max"] = max(ev["max"], self.add)
      ev["dv"] += self.add * self.dt
      ev["onS"] += self.dt
      ev["endT"] = t
    ev["vMin"] = min(ev["vMin"], v_ego)
    if long_active:
      ev["aMin"] = a_out if ev["aMin"] is None else min(ev["aMin"], a_out)
    for key, hit in (("stopT", v_ego < NEAR_STOP_V), ("mStopT", self.model_stop), ("drvT", driver_brake),
                     ("opT", long_active and a_out <= OP_BRAKE), ("leadT", has_lead and not ev["ld0"]), ("disT", not enabled)):
      if hit and ev[key] is None:
        ev[key] = t

  def status(self) -> dict | None:
    """The "ssa" value for ces_events. None = not in Experimental with openpilot on the pedals, and no event to report."""
    if self.err:
      return {"err": self.err}
    try:
      st: dict = {}
      if self.active or self.why == "invalid":
        st = {"lift": round(self.lift, 3), "add": round(self.add, 3), "floor": round(self.floor, 3), "aMod": round(self.a_model, 3),
              "gap": round(self.set_gap, 2), "gain": round(self.gain, 2), "fade": round(self.fade, 2), "stop": self.model_stop,
              "why": self.why}
      if self.last is not None and self.t - self.closed_t < EVENT_PUB_S:
        st["ev"] = {k: round(v, 2) if isinstance(v, float) else v for k, v in self.last.items() if k != "t0"}
      return st or None
    except Exception as e:
      self._off(f"status {type(e).__name__}: {e}"[:80])
      return {"err": self.err}
