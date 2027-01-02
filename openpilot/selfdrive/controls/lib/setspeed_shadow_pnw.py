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

Set Speed Assist. In Experimental mode the plan is min(mpc, model), and the model does not know the set speed. This lifts the
model's acceleration toward what Chill would do. Without the original's launch part (needs a radar lead under 8 m/s).

ssashadow2pnw: every car computes and logs the lift (the "ssa" key of StopGoStatus -> ces_events).
ssaactive2pnw: where openpilot controls the speed, unless the toggle DisableSetSpeedAssist is ON, lift_step() also hands the
lift to the planner, which adds it to the model's candidate before its min() with the MPC and its clips. Otherwise it returns 0.0.

Once per planner frame: lift_step() before that min(), step() after the plan is final. The first exception, or a frame time that
stays over the CPU budget, is logged once and turns both the lift and the log off until plannerd restarts (= for the drive).
"""
import math
import time

import numpy as np

from openpilot.cereal import log
from openpilot.common.filter_simple import FirstOrderFilter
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
# the confidence ball on the screen (selfdrive/ui/onroad/confidence_ball.py): same source and filter. Green and amber lift, red does not (owner 2026-12-26)
CONF_TAU = 0.5   # s
CONF_RED = 0.2    # at or under it the ball is red
CONF_RED_END = 0.25   # over it red has ended for the lift: a value that wanders around 0.2 must not pump it
RED_FALL = LIFT_FALL  # m/s^3: how fast red alone ends the lift. All other reasons stay at LIFT_FALL or at once
CONF_OFF = -0.5  # where the ball parks when openpilot is not engaged
SOURCE = 'customReserved6'   # jlball2pnw: modeld sends it right before each modelV2, unless Jetlink is disabled. Not in INPUTS: it is checked by frameId
SOURCE_HOLD = 3   # frames in a row without the message of this modelV2 that do not end a lift by themselves
INPUTS = ('modelV2', 'radarState', 'carState', 'controlsState', 'selfdriveState')   # dead or invalid: no lift on that frame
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


def model_confidence(probs) -> float | None:
  """The value behind the ball, before its filter, from modelV2.meta.disengagePredictions. None = missing or not a probability."""
  brake, steer = list(probs.brakeDisengageProbs), list(probs.steerOverrideProbs)
  if not (brake and steer and all(0. <= p <= 1. for p in brake + steer)):
    return None
  return (1. - max(brake)) * (1. - max(steer))


class SetSpeedShadow:
  def __init__(self, dt: float = DT_MDL):
    self.dt = dt
    self.err = ""     # not empty = off for the drive
    self.over = 0     # frames in a row over the CPU budget
    self.cpu = 0.     # s, the last frame's step
    self.on = False   # the lift goes to the planner
    self.applied = 0. # m/s^2 handed to the planner this frame
    self.conf = FirstOrderFilter(CONF_OFF, CONF_TAU, dt)
    self.red = True   # the ball is red, with CONF_RED_END
    self.source = "small"   # the model that `conf` is of: "small", "big", or "unknown" (then there is no lift)
    self.big_conf = math.nan  # the big model's value in the last message of the same frame, also while the small one drives
    self.small_conf = math.nan  # the small model's in it, only while modelV2 is the big one's
    self.cut_small = math.nan   # m/s^2, the small model's in this frame, when it brakes harder than the big one
    self.missed = 0    # frames in a row without the message of this modelV2
    self.misses = 0    # count: all of them, for the log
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
    self.cut_small = math.nan
    self.e2e = -math.inf  # nothing to rise from yet: the next frame starts at the model's
    if why == "invalid":
      self.conf.x = min(self.conf.x, 0.)   # unknown: the ball has to leave red again first
      self.red = True

  def _off(self, err: str) -> None:
    self.err = err
    self.applied = 0.
    self._reset("off")
    try:
      cloudlog.exception(f"ssashadow2pnw: {err} -- Set Speed Assist and its log OFF for this drive; the plan goes on without a lift")
    except Exception as e:   # an observer must not stop plannerd (never restarted): ces_events gets it through `ssa.err`
      self.err += f" (log failed: {type(e).__name__})"

  def _confidence(self, sm, md) -> float | None:
    """Of the model whose acceleration is in this modelV2, as the ball. None: not known, so no lift."""
    conf = model_confidence(md.meta.disengagePredictions)   # of the model that fills modelV2. Not a probability: modelV2 is bad, whoever drives
    if conf is None:
      return None
    source, values, same, was_cut, self.cut_small = "small", [conf], True, not math.isnan(self.cut_small), math.nan
    if sm.seen[SOURCE]:   # else Jetlink is disabled
      s = sm[SOURCE]
      same = s.frameId == md.frameId
      if same:
        small = s.smallConfidence if md.big else conf   # bigdrive3pnw: md.big without s.big is a start by the small model
        self.missed, self.big_conf, self.small_conf, values = 0, s.confidence, s.smallConfidence, [small]
        if s.big:
          self.cut_small = s.cutSmall
          # the small model brakes harder: that is its decision, so its red counts too
          source, values = "big", [s.confidence] if math.isnan(s.cutSmall) else [s.confidence, small]
      else:   # missed or shifted: who drives is not known, so the lowest of all values counts
        self.missed, self.misses = self.missed + 1, self.misses + 1
        source = self.source
        # nan while the small model drives: no good answer of the big one, so it cannot take over in these few frames.
        # shortcut: a big model whose meta does not fit also says nan. A missed take over then has 3 frames of the small one's value. Before such a model drives
        values += [x for x in (self.big_conf, s.confidence) if s.big or source == "big" or not math.isnan(x)]
        values += [x for x in (self.small_conf, s.smallConfidence) if not math.isnan(x)]
      if not sm.valid[SOURCE] or self.missed > SOURCE_HOLD or not all(0. <= x <= 1. for x in values):
        source = "unknown"
    if source != self.source and "unknown" in (source, self.source):
      cloudlog.warning(f"jlball2pnw: Set Speed Assist: the confidence is now of: {source}" + (", no lift" if source == "unknown" else ""))
    changed, self.source = source != self.source, source
    if source == "unknown":
      return None
    # the filter still has the other model's value: never over what the more careful model allows. The same when a cut begins
    if changed or not same or not (was_cut or math.isnan(self.cut_small)):
      self.conf.x = min(self.conf.x, *values)
    return min(values)

  def lift_step(self, sm, active: bool, on: bool, v_target: float, a_model: float, a_mpc: float) -> float:
    """-> what the planner adds to the model's acceleration, never negative, 0.0 unless `on` (or just switched off). active: Experimental, openpilot
    controls the speed, no stop hand-off. on: not disabled by the toggle. v_target: the cruise speed after every cap."""
    was, self.applied = self.applied, 0.
    if self.err:
      return 0.
    try:
      t0 = time.thread_time()
      if on and not self.on and self.active:
        self.lift, self.e2e = was, self.a_model + was   # switched on while the logged lift is up: go on from what the planner really has
      self.on = on
      cs = sm['carState']
      md = sm['modelV2']
      self.model_stop = bool(md.action.shouldStop)
      ss = sm['selfdriveState']
      # alive is always True for modelV2 here (the planner runs on it): freq_ok sees a model that has become slow
      good = sm.freq_ok['modelV2'] and all(sm.alive[k] and sm.valid[k] for k in INPUTS)
      conf = self._confidence(sm, md) if good else None   # a bad modelV2 is an old one sent again: its frame number would count as a miss
      if conf is None:
        self._reset("invalid")
      else:
        self.conf.update(conf if ss.enabled else CONF_OFF)
        self.red = self.conf.x <= (CONF_RED_END if self.red else CONF_RED)   # here, not in update(): the ball also moves while there is no lift
        # state enabled: not soft disabling, and not overriding (the driver steers against openpilot, the ball is white)
        if (active and ss.enabled and ss.active and ss.state == log.SelfdriveState.OpenpilotState.enabled and
            not (cs.brakePressed or cs.regenBraking or cs.gasPressed or sm['controlsState'].forceDecel or md.meta.hardBrakePredicted or
                 cs.stockAeb or cs.stockFcw or cs.steeringDisengage)):
          self.update(sm, cs, sm['radarState'].leadOne, float(v_target), float(a_model), float(a_mpc))
        else:
          self._reset("off")
      # switched off during a lift: it goes out at the normal fall rate
      self.applied = self.lift if on else max(0., min(self.lift, was - LIFT_FALL * self.dt))
      self.over = self.over + 1 if time.thread_time() - t0 + self.cpu > BUDGET_S else 0
      if self.over >= BUDGET_FRAMES:   # tripped here, so that this frame already has no lift
        raise TimeoutError(f"over {BUDGET_S * 1e3:.0f} ms CPU for {BUDGET_FRAMES} frames in a row")
    except Exception as e:
      self._off(f"{type(e).__name__}: {e}"[:80])
    return self.applied

  def step(self, sm, long_active: bool, a_mpc: float, a_out: float, a_max: float) -> None:
    """The log, after the plan is final. long_active: openpilot controls the speed, not reset. a_out / a_max: the plan that was
    really sent and its acceleration ceiling."""
    if self.err:
      return
    try:
      t0 = time.thread_time()
      self.t += self.dt
      cs = sm['carState']
      a_out, a_max = float(a_out), float(a_max)
      self.add = 0.
      if not (math.isfinite(cs.vEgo) and math.isfinite(a_out) and math.isfinite(a_max)):
        self._reset("invalid")
      else:
        if self.lift > 0.:
          # what the lift changes in the plan: the same min() and ceiling as the planner, against the plan without it
          without = min(self.a_model, float(a_mpc), a_max) if self.applied > 0. else a_out
          self.add = max(0., min(self.a_model + self.lift, float(a_mpc), a_max) - without)
        self._event(cs.vEgo, a_out, long_active, bool(sm['selfdriveState'].enabled), bool(cs.brakePressed),
                    sm['radarState'].leadOne if sm.alive['radarState'] else None)
      self.cpu = time.thread_time() - t0
    except Exception as e:
      self._off(f"{type(e).__name__}: {e}"[:80])

  def update(self, sm, cs, lead, v_target: float, a_model: float, a_mpc: float) -> None:
    md = sm['modelV2']
    v_ego = cs.vEgo
    steer_lat = sm['controlsState'].curvature * v_ego ** 2
    has_lead = lead is not None and lead.present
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
    # the small model brakes harder than the big one: its braking counts also while the fade is not there yet.
    # It can only take from the lift. min() keeps a_model when cut_small is NaN
    g_model = float(np.interp(min(a_model, self.cut_small), GAIN_BP, [0., 1.]))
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
    # the sum falls, not only the lift: when the model speeds up itself the lift gives way at once
    lift = max(min(target, rise), min(self.lift, self.e2e - a_model) - fall)
    if self.red:   # the sum, too
      lift = max(0., min(lift, min(self.lift, self.e2e - a_model) - RED_FALL * self.dt))
    # never against a stop request, not even for the frames the lift takes to fall
    self.lift = 0. if self.model_stop else lift
    self.e2e = a_model + self.lift

    # what holds the lift back most, "" = nothing
    if lane_change:
      self.why = "laneChange"
    elif self.model_stop and self.lift == 0.:
      self.why = "stop"
    elif self.red:
      self.why = "confidence"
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
    has_lead = lead is not None and bool(lead.present)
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
      self.ev = {"n": f"{self.salt}-{self.n}", "t0": self.t, "v0": v_ego, "gap": self.set_gap, "ld0": has_lead, "app": False, "max": 0., "dv": 0.,
                 "onS": 0., "endT": self.lift_t - self.t, "vMin": v_ego, "aMin": None, "stopT": None, "mStopT": None, "drvT": None,
                 "opT": None, "leadT": None, "disT": None}
    ev = self.ev
    t = self.t - ev["t0"]
    if lifting:
      ev["max"] = max(ev["max"], self.add)
      ev["dv"] += self.add * self.dt
      ev["onS"] += self.dt
      ev["endT"] = t
      ev["app"] = ev["app"] or self.applied > 0.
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
              "gap": round(self.set_gap, 2), "gain": round(self.gain, 2), "fade": round(self.fade, 2), "conf": round(self.conf.x, 2), "stop": self.model_stop,
              "src": self.source, "miss": self.misses, "on": self.on, "app": round(self.applied, 3), "why": self.why}
      if self.last is not None and self.t - self.closed_t < EVENT_PUB_S:
        st["ev"] = {k: round(v, 2) if isinstance(v, float) else v for k, v in self.last.items() if k != "t0"}
      return st or None
    except Exception as e:
      self._off(f"status {type(e).__name__}: {e}"[:80])
      return {"err": self.err}
