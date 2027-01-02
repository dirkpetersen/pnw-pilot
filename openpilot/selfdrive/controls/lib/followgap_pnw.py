"""followgap2pnw: steady following at road speed, the Lightning with openpilot longitudinal in Experimental only (docs/pnw/FOLLOWGAP2PNW.md).

Behind a moving car the driving model holds the truck back, and the lead plan (MPC) speeds up and brakes in turns: when the car ahead is 3 m/s slower it wants
36 m more room at once. While this runs, a plain following rule makes the plan: the gap of the truck's own setting, with at most a_min of slowing, which the
motor does alone. When a car ahead needs more than that, or the model really brakes, the plan is the one of before, in the same tick.
"""
import json
import math
import os
import stat
import time

from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE
from openpilot.selfdrive.controls.lib.pnw_vehicle import TRUCK_GAP_V, TRUCK_GAPS

TOGGLE = "DisableSteadyFollowing"
TUNING_PATH = "/data/pnw/followgap.json"   # read at 1 Hz, no restart
MAX_BYTES = 10000
# name: (built-in value, lowest, highest)
TUNING = {
  "kv": (0.25, 0.1, 0.8),          # 1/s: acceleration for each m/s of speed difference
  "kd": (0.02, 0.005, 0.1),        # 1/s2: acceleration for each m of gap error
  "near_m": (8.0, 2.0, 20.0),      # m: a gap that is more than this too short counts as this. So a car that cuts in is given room slowly
  "far_m": (20.0, 5.0, 40.0),      # m: the same for a gap that is too long. So the truck does not run up to the car
  "a_min": (-0.35, -0.5, -0.1),    # m/s2. The brake bit comes at -0.43 on a flat road
  "a_max": (0.5, 0.2, 1.2),        # m/s2
  "ahead_s": (1.0, 0.0, 3.0),      # s: the braking of the car ahead counts as if it went on this long. So the easing off starts early
  "need": (0.45, 0.1, 0.6),         # m/s2: when a car needs more slowing than this, the plan of before brakes
  "lead_s": (0.5, 0.3, 2.0),       # s: new braking of the car ahead counts for this long in need(), then longer while it lasts. 2.0 = in full at once
  "tau": (0.5, 0.05, 2.0),         # s: low pass, the speed from the camera is noisy
  "calm_s": (3.0, 0.0, 6.0),       # s: low pass of the speed of the car ahead, for the rule only. 0 = the camera's own, as before smoothfollow3pnw
  "calm_v": (0.5, 0.1, 1.0),       # m/s: the calm speed is never farther than this from the camera's. Its noise is 0.2 to 0.3
  "model_brakes": (-0.30, -0.6, -0.1),   # m/s2: a model that wants less than this decides itself
}
MAX_TABLE_S = 4.0     # s, for gap1 to gap4 in the file
SPEED_LOW = 0.35      # m/s: the camera reads the speed of the car ahead this much too low. Against Ford's radar at 15 to 60 m 0.27 to 0.42, 2026-12-27 0.33
ON_V, OFF_V = 18.0, 16.0   # m/s: 40 and 36 mph
MAX_GAP_S = 3.5       # s
MIN_PROB = 0.9
MAX_Y = 1.5           # m from the model's path
SURE_S = 0.5          # s that all must be true
TAKE_OVER = -0.5      # m/s2: the rule does not start while the plan of before brakes harder. The noise of the camera's speed makes need() small for a moment
QUICK_S = 0.5         # s: after a drop-out that is shorter, with the same car and a need under 2 x "need", the rule goes on at once
SAME_CAR_M = 8.0      # m: a larger step of the distance is another car
JERK = 0.6            # m/s3: how fast this rule changes the plan
SHORT_M = 3.0         # m: with a gap that is more than this too short the truck never speeds up
# nearer than SHORT_S the pull back grows, SHORT_K m for each s: a camera that reads the car CAMERA_FAST too fast cannot let the truck creep nearer than HOLD_S
SHORT_S, SHORT_K, HOLD_S = 1.0, 100.0, 0.8
CAMERA_FAST = 1.5     # m/s
CALM_BRAKE_S = 0.5    # s: the calm speed may be above the camera's by calm_v less this time of its braking, so with 0.5 not at all from 1 m/s2 on
SMALL_CAP = 0.6       # m/s: a cap that is not more than this under the set speed is no reason to hand over. VTSC takes 0.5 off at once, far before a curve
CAPPED = 0.5          # m/s: a cap (curve, speed limit) that is not at least this much over our speed is for the plan of before
CAP_K = 0.35          # 1/s: toward the set speed
MODEL_FADE = 0.2      # m/s2: from model_brakes to this over it the model holds back the speeding up, more and more
# need(): the slowing that brings our speed to the car's at SAFE_M behind it, when its braking goes on for a while and we react after REACT_S
SAFE_M = 10.0         # m, dRel
SAFE_S = 0.5          # s: nearer than this (or SAFE_M) is always for the plan of before
BRAKE_S = 2.0         # s: how long the braking of the car ahead goes on
# The camera often reads braking that is not there. So new braking counts for "lead_s", and for as much longer as it lasts, up to BRAKE_S.
# In full at once: braking of HARD or more, or a gap under NEAR_S. A short time to contact needs no line: under 6 s need() is 0.8 or more without any braking
BRAKE_ON = -0.5       # m/s2
HARD, NEAR_S = -2.5, 1.0   # m/s2, s
REACT_S = 1.0         # s
NEED_BACK = 0.1       # m/s2 under "need" before the rule starts again


def brake_time(v_ego: float, lead, lasted: float, lead_s: float) -> float:
  """s for which the braking of this car counts. lasted: s that it has been read already. lead_s: the value from the file."""
  if lead.aLeadK <= HARD or lead.dRel < NEAR_S * v_ego:
    return BRAKE_S
  return min(lead_s + lasted, BRAKE_S)


def need(v_ego: float, lead, brake_s: float = BRAKE_S) -> float:
  """m/s2 of slowing that this car asks for."""
  safe = max(SAFE_M, SAFE_S * v_ego)
  if lead.dRel <= safe:
    return math.inf
  closing = v_ego - max(lead.vLead + min(lead.aLeadK, 0.0) * brake_s, 0.0)
  if closing <= 0.0:
    return 0.0
  room = lead.dRel - safe - closing * REACT_S
  return closing * closing / (2.0 * room) if room > 0.0 else math.inf


def creeps(q: dict) -> bool:
  """These values let the truck creep nearer than HOLD_S when the camera reads the car CAMERA_FAST too fast. The pull back is in seconds, so this is the same at
  every speed. At HOLD_S the gap is at least STOP_DISTANCE too short: bad_gaps() sees to that."""
  return q["kd"] * (min(q["near_m"], STOP_DISTANCE) + SHORT_K * (SHORT_S - HOLD_S)) < q["kv"] * (CAMERA_FAST + SPEED_LOW)


def bad_gaps(gaps: dict) -> str:
  """What is wrong with this table of the four gaps, or ""."""
  for n, g in gaps.items():
    if type(g) not in (list, tuple) or len(g) != len(TRUCK_GAP_V) or not all(type(x) in (int, float) and math.isfinite(x) for x in g):
      return f"gap{n} is not {len(TRUCK_GAP_V)} numbers"
    if not all(HOLD_S + STOP_DISTANCE / v <= x <= MAX_TABLE_S for x, v in zip(g, TRUCK_GAP_V, strict=True)):
      return f"gap{n} too short or too long"
    d = [x * v for x, v in zip(g, TRUCK_GAP_V, strict=True)]
    if d != sorted(d):
      return f"gap{n}: fewer metres at a higher speed"
  if any(list(x) != sorted(x) for x in zip(*(gaps[n] for n in sorted(gaps)), strict=True)):
    return "a higher gap is shorter than a lower one"
  return ""


class FollowGap:
  def __init__(self, dt: float = DT_MDL):
    self.dt = dt
    self.on = False
    self.why = "off"                # why it is not on
    self.sure_s = 0.0
    self.quick_s = 0.0              # what is left of QUICK_S
    self.braking = [(math.inf, 0.0)] * 2   # for each lead: its distance (m) and the time (s) that it has been read as braking. See _count_braking
    self.calm = [(math.inf, 0.0)] * 2      # for each lead: its distance (m) and its calm speed (m/s). See _calm_speed
    self._d = 0.0                   # the distance in the step before
    self.a = 0.0
    self.need = 0.0
    self.enabled: bool | None = None   # not the opt-OUT toggle. None = not readable = off
    self.tune = {k: v[0] for k, v in TUNING.items()}
    self.gaps = TRUCK_GAPS             # the four gaps for PnwVehicle.truck_gap_t_follow
    self._read_t = self._err_t = -1e9
    self._bad = ""

  def read(self, params) -> None:
    """The toggle and the values, at 1 Hz. Never raises. It drives nearer to a car, so unreadable = off.
    The bytes on disk: get_bool() reads a damaged file as False = run"""
    now = time.monotonic()
    if now - self._read_t >= 1.0:
      self._read_t = now
      try:
        with open(params.get_param_path(TOGGLE), "rb") as f:
          on = {b"0": True, b"1": False}[f.read(2)]
        if on is not self.enabled:
          cloudlog.warning(f"followgap2pnw: steady following on = {on}")
        self.enabled = on
      except Exception:
        self.enabled = None
        if now - self._err_t >= 60.:
          self._err_t = now
          cloudlog.exception(f"followgap2pnw: {TOGGLE} unreadable, no steady following until it can be read")
      self._read_tuning()

  def _read_tuning(self) -> None:
    tune, gaps, bad = {k: v[0] for k, v in TUNING.items()}, TRUCK_GAPS, []
    try:
      st = os.stat(TUNING_PATH)
      if not stat.S_ISREG(st.st_mode) or st.st_size > MAX_BYTES:
        raise ValueError(f"not a regular file, or more than {MAX_BYTES} bytes")
      with open(TUNING_PATH) as f:
        raw = json.load(f)
      if not isinstance(raw, dict):
        raise ValueError("not an object")
      mine = TRUCK_GAPS | {n: raw.pop(f"gap{n}") for n in TRUCK_GAPS if f"gap{n}" in raw}
      if wrong := bad_gaps(mine):
        bad.append(f"all four gaps: {wrong}")
      else:
        gaps = mine
      for k, x in raw.items():
        if k in TUNING and type(x) in (int, float) and TUNING[k][1] <= x <= TUNING[k][2]:
          tune[k] = float(x)
        else:
          bad.append(f"{k}={x!r}")
      if creeps(tune):
        bad.append("all: kd={kd} or near_m={near_m} too small for kv={kv}, the truck could creep up to a car".format(**tune))
        tune = {k: v[0] for k, v in TUNING.items()}
    except FileNotFoundError:
      pass   # no file = the built-in values
    except Exception as e:   # a slip of the pen, or a file that is being written, must not change the gap
      text = f"{type(e).__name__}: {e}"
      if text != self._bad:
        cloudlog.error(f"followgap2pnw: {TUNING_PATH} not used, the values of before count: {text}"[:400])
      self._bad = text
      return
    text = ", ".join(bad)
    if text and text != self._bad:
      cloudlog.error(f"followgap2pnw: {TUNING_PATH}: the built-in value is used for: {text}"[:400])
    self._bad = text
    if (tune, gaps) != (self.tune, self.gaps):
      cloudlog.warning(f"followgap2pnw: values {tune}, gaps {gaps}")
      self.tune, self.gaps = tune, gaps

  def fail(self) -> None:
    self.on, self.why = False, "error"

  def _count_braking(self, leads) -> None:
    """Up while a car is read as braking, down as fast while not: one step without it in a real braking changes almost nothing. The time goes with the car,
    also into the other lead's place. Two cars that near to each other both get the longer time."""
    top = BRAKE_S - self.tune["lead_s"]
    now = []
    for q in leads:
      t = max((t for d, t in self.braking if abs(d - q.dRel) <= SAME_CAR_M), default=0.0) if q.present else 0.0
      now.append((q.dRel if q.present else math.inf, min(t + self.dt, top) if q.present and q.aLeadK < BRAKE_ON else max(t - self.dt, 0.0)))
    self.braking = now

  def _calm_speed(self, leads) -> None:
    """smoothfollow3pnw: the lead speed for the rule only. need() keeps the camera's own, so the hand-over to the brakes is as fast as before."""
    now = []
    for q in leads:
      if not q.present or not math.isfinite(q.dRel + q.vLead):
        now.append((math.inf, 0.0))
        continue
      step, v = min((abs(d - q.dRel), v) for d, v in self.calm)
      if step > SAME_CAR_M:
        v = q.vLead
      v += (q.vLead - v) * self.dt / (self.tune["calm_s"] + self.dt)
      above = max(self.tune["calm_v"] + CALM_BRAKE_S * min(q.aLeadK, 0.0), 0.0)
      now.append((q.dRel, max(q.vLead - self.tune["calm_v"], min(v, q.vLead + above))))
    self.calm = now

  def _why(self, active, danger, v_ego, v_cruise, capped, leads, path_y, t_follow, a_model, a_before) -> str:
    if not active:
      return "off"
    if danger:
      return "danger"
    if not all(map(math.isfinite, (v_ego, v_cruise, t_follow, a_model, a_before))):
      return "notFinite"
    if v_ego < (OFF_V if self.on else ON_V):
      return "speed"
    lead = leads[0]
    if not lead.present:
      return "noLead"
    if not all(map(math.isfinite, [path_y, lead.yRel, lead.modelProb] + [x for q in leads if q.present for x in (q.dRel, q.vLead, q.aLeadK)])):
      return "notFinite"
    self.need = max(need(v_ego, q, brake_time(v_ego, q, t, self.tune["lead_s"])) for q, (_, t) in zip(leads, self.braking, strict=True) if q.present)
    if a_model < self.tune["model_brakes"]:
      return "modelBrakes"
    if v_cruise < v_ego + (CAPPED if capped else -0.5):
      return "cap"      # the set speed, a curve or a speed limit slows the truck
    # only to start: the plan of before uses the same leads, and "need" watches them. Going back and forth gave brake requests without a need
    if not self.on and self.quick_s <= self.dt + 1e-6 and (lead.modelProb < MIN_PROB or abs(lead.yRel + path_y) > MAX_Y):
      return "notSure"
    if lead.dRel > MAX_GAP_S * v_ego:
      return "far"
    # last: step() goes on at once after a "need", and must not do that when one of the others is true too
    if self.need > self.tune["need"] - (0.0 if self.on else NEED_BACK):
      return "need"
    return ""

  def step(self, enabled, active, danger, v_ego, v_cruise, capped, leads, path_y, t_follow, a_model, a_before, a_old) -> float | None:
    """The plan (m/s2) in place of min(model, MPC), or None = that plan. active: openpilot controls the speed in Experimental and every input is good.
    danger: any collision warning or a stop of the model. v_cruise: after every cap. capped: that is under the set speed.
    path_y: m, the model's path beside the lead. a_before: the last plan. a_old: the plan of before for this step."""
    self._count_braking(leads)
    self._calm_speed(leads)
    if enabled:
      why = self._why(active, danger, v_ego, v_cruise, capped, leads, path_y, t_follow, a_model, a_before)
    else:
      why = "toggleUnreadable" if self.enabled is None else "toggle"
    braking = not min(a_old, a_before) >= TAKE_OVER   # also when a_old is not a number
    # braking ends both times, so one step with less braking does not start the rule, and _why() asks for a sure lead again
    self.sure_s = 0.0 if why or braking else self.sure_s + self.dt
    same = not braking and (not why or why == "need" and self.need <= 2.0 * self.tune["need"]) and abs(leads[0].dRel - self._d) <= SAME_CAR_M
    self.quick_s = 0.0 if not same else QUICK_S if self.on else max(self.quick_s - self.dt, 0.0)
    self._d = leads[0].dRel
    was, self.on = self.on, not why and (self.on or not braking and (self.quick_s > 1e-6 or self.sure_s >= SURE_S - 1e-6))
    self.why = why or ("" if self.on else "braking" if braking else "wait")
    if self.on != was and why != "off":
      cloudlog.event("follow_gap", on=self.on, why=self.why, v_ego=round(v_ego, 1), d=round(leads[0].dRel, 1), v_lead=round(leads[0].vLead, 1),
                     need=round(min(self.need, 9.0), 2), a_model=round(a_model, 2))
    if not self.on:
      return None
    q = self.tune
    a = min(q["a_max"], CAP_K * (v_cruise - v_ego),
            a_model + (a_model - q["model_brakes"]) / MODEL_FADE if a_model < q["model_brakes"] + MODEL_FADE else math.inf)
    for lead, (_, v_lead) in zip(leads, self.calm, strict=True):
      if lead.present:
        raw = lead.dRel - STOP_DISTANCE - t_follow * v_ego
        error = max(-q["near_m"], min(q["far_m"], raw))
        if raw < -SHORT_M:
          a = min(a, 0.0)
          error -= SHORT_K * max(SHORT_S - lead.dRel / v_ego, 0.0)
        if raw < 0.0:   # a gentle, long braking keeps the calm speed above the camera's all the time, and the gap would get up to 0.2 s shorter
          v_lead = min(v_lead, lead.vLead)
        a = min(a, q["kd"] * error + q["kv"] * (v_lead + min(lead.aLeadK, 0.0) * q["ahead_s"] + SPEED_LOW - v_ego))
    step = (max(a, q["a_min"]) - a_before) * self.dt / (q["tau"] + self.dt)
    self.a = a_before + max(-JERK * self.dt, min(JERK * self.dt, step))
    return self.a

  def status(self) -> dict:
    return {"on": self.on, "why": self.why, "a": round(self.a, 2) if self.on else None, "need": round(min(self.need, 9.0), 2),
            "calm": round(self.calm[0][1], 2) if self.calm[0][0] < math.inf else None}
