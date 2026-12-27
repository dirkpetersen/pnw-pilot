"""stopnear2pnw: the last metres behind a standing car, the Lightning with openpilot longitudinal only (docs/pnw/STOPNEAR2PNW.md).

Both driving models want to stand 6 to 9 m behind the car, and the MPC lets its braking go too slowly to come nearer. So below MAX_V, behind a car
that surely stands, the room that is left sets the speed, and the truck's gap setting the distance. The model has the brake back at once when it
sees something new. Without such a car, at more speed, at a standstill and with setting 4 the plan is the one of before.

All limits "recorded" are of the stops of 2026-12-25 to 12-27 that openpilot made behind a car (docs/pnw/STOPNEAR2PNW.md has the numbers).
"""
import math
from collections import deque

from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog

CAMERA_OFFSET = 0.9    # m: the real gap between the bumpers is this much smaller than dRel, which takes 1.52 m from the camera to the bumper on every
                       # car. Estimate 0.8 to 1.1, NOT measured: put the tape's value here (camera to front bumper minus 1.52)
REAL_GAP = {1: 2.7, 2: 4.1, 3: 5.5}   # m, bumper to bumper, 9 ft at 1. Even steps to today's 6.9 (median of 19 stops), which 4 and an unknown setting keep

MAX_V, MIN_V = 2.5, 0.3   # m/s: under MIN_V the truck stands: every stop is as before, and it never moves off for this
ROLL_V = 1.0           # m/s: the speed that it may hold or pick up again. Faster it only slows down
BRAKE = 0.4            # m/s2: the braking of a normal end
GAIN = 0.8             # 1/s
MAX_GAS = 0.3          # m/s2: the creep compensation of opendbc brakes by up to 0.6 without gas
JERK_UP, JERK_DOWN = 2.0, 3.0   # m/s3: from the plan's braking to this, and to LOST_BRAKE. Back to the plan: at once
MPC_HARD, MPC_OVER = -1.0, 0.6   # m/s2: with a lead plan that brakes harder the rule is off, and it never asks for more than this above it. Normal: -0.9, 0.54

LEAD_MAX_D = 12.0      # m
LEAD_MIN_PROB = 0.9    # recorded 0.99 and more. radard lets it fall for 3 ticks before it says that there is no lead
LEAD_MAX_Y = 0.7       # m: in our lane. Recorded at most 0.5
LEAD_STILL_V = 0.5     # m/s: up to 0.4 is camera noise of a standing car
LEAD_BACK_V = -0.3     # m/s: it rolls back
LEAD_JUMP = 1.5        # m from one tick to the next: another car
LEAD_S = 0.5           # s: for so long the same standing car
FORD_NEARER = 1.0      # m: Ford's own lead object is this much nearer than the camera's. Recorded 0.6 m nearer to 2.1 m farther
# m from the end of the model's path to the car. Recorded 4.5 to 8.4 where the rule starts. More: it stops for something before the car (a line, a
# person). Less: not for this car. Only at the start: a truck that rolls at 1 m/s has a path of 1 to 2 m whatever it stops for
MODEL_NEAR, MODEL_SHORT = 1.0, 8.0
CAMERA_TO_FRONT = 1.52   # m: RADAR_TO_CAMERA, the path starts at the camera
LOST_S, LOST_BRAKE = 3.0, -1.0   # s, m/s2: the camera loses the car that we roll up to: brake and stay for this long, also in Chill, where nothing else holds
# The model keeps the brake. Recorded: its wish fell by at most 0.36 in 1 s and was never under -1.40
MODEL_FALL, MODEL_FALL_S = 0.45, 1.0   # m/s2, s
MODEL_HARD = -1.4      # m/s2


class StopNear:
  def __init__(self, dt: float = DT_MDL):
    self.dt = dt
    self.seen_s = self.sure_s = 0.0   # the camera sees the same lead clearly; and it is surely a standing car that the model stops for
    self.d = math.nan               # m, the lead's distance at the last tick
    self.stop_m: float | None = None   # dRel to stop at, None = as before
    self.a: float | None = None     # the output while this is in charge or brakes for a lost car
    self.why = "off"                # why it is not in charge
    self.held = ""                  # why the model has the brake back, until the truck is faster than MAX_V again
    self.lost_s = 0.0               # s left to brake if the car is lost now
    self.wishes: deque[float] = deque(maxlen=round(MODEL_FALL_S / dt) + 1)

  def _unseen(self, lead, lead2) -> str:
    d, last = lead.dRel, self.d
    self.d = d if lead.status else math.nan
    if not lead.status:
      return "noLead"
    if not all(map(math.isfinite, (d, lead.vLead, lead.yRel, lead.modelProb, lead2.dRel))):
      return "notFinite"
    return "jump" if abs(d - last) > LEAD_JUMP else "notSure" if lead.modelProb < LEAD_MIN_PROB else ""

  def step(self, active: bool, gap: int | None, v_ego: float, lead, lead2, ford: float, danger: bool, path_end: float, a_model: float, experimental: bool,
           a_mpc: float, a: float, stop: bool, e2e_binds: bool) -> tuple[float, bool, bool]:
    """After combine_stop_plan() and with its three values. active: openpilot controls the speed, no start runs, every input is good. gap: None =
    unknown. ford: m, Ford's own lead object, NaN = none or not known. danger: Ford's obstacle or any collision warning. path_end: m, the model's path."""
    real = REAL_GAP.get(gap) if type(gap) is int else None   # True and 1.0 are no setting
    self.stop_m = None if real is None else real + CAMERA_OFFSET
    slow = MIN_V <= v_ego <= MAX_V   # False for NaN
    if v_ego > MAX_V:
      self.held = ""
    if active:
      if math.isfinite(a_model):
        self.wishes.append(a_model)
      if slow and not self.held:
        self.held = "danger" if danger else "modelBrakes" if not a_model >= MODEL_HARD else "modelFalls" if max(self.wishes) - a_model > MODEL_FALL else ""
      unseen = self._unseen(lead, lead2)
    else:
      if self.wishes:
        self.wishes.popleft()
      unseen, self.d = "off", math.nan
    was, out = self.a, a
    why = unseen
    if not why:
      if not 0. < lead.dRel <= LEAD_MAX_D:
        why = "far"
      elif not LEAD_BACK_V <= lead.vLead <= LEAD_STILL_V:
        why = "leadMoves"
      elif abs(lead.yRel) > LEAD_MAX_Y:
        why = "side"
      elif not ford >= lead.dRel - FORD_NEARER:
        why = "fordNearer" if math.isfinite(ford) else "noFord"   # it saw the car in every recorded stop with openpilot on
      elif not a_mpc >= MPC_HARD:
        why = "mpcBrakes"
      elif self.why and not MODEL_NEAR <= lead.dRel + CAMERA_TO_FRONT - path_end <= MODEL_SHORT:
        why = "path"
    self.seen_s = 0.0 if unseen else self.seen_s + self.dt
    self.sure_s = 0.0 if why else self.sure_s + self.dt
    seen = self.seen_s >= LEAD_S - 1e-6
    self.why = "off" if not active else "speed" if not slow else "setting" if self.stop_m is None else self.held or why or \
               ("" if self.sure_s >= LEAD_S - 1e-6 else "wait")
    # In Experimental the model holds a truck that stands, in Chill nothing else does
    if not self.why or not experimental and self.stop_m is not None and v_ego <= MAX_V and seen and why not in ("far", "leadMoves"):
      self.lost_s = LOST_S
    elif seen:
      self.lost_s = 0.0
    else:
      self.lost_s = max(0.0, self.lost_s - self.dt * (1 if active else 20))   # one bad message does not end it, the driver's pedal does
    lost = active and not seen and self.lost_s > 0.
    if not self.why:
      room = min(lead.dRel, ford, lead2.dRel if lead2.status else math.inf) - self.stop_m
      v_room = math.sqrt(2 * BRAKE * max(room, 0.0))
      # at the room's speed it brakes with BRAKE; slower than ROLL_V and with more room it holds the speed
      law = GAIN * (v_room - v_ego) - BRAKE if v_room < ROLL_V else min(GAIN * (v_room - v_ego) - BRAKE, GAIN * (ROLL_V - v_ego))
      if room > 0.:
        out, stop = min(max(law, a), MAX_GAS, a_mpc + MPC_OVER, (a if was is None else was) + JERK_UP * self.dt), False
      else:
        out, stop = min(law, a), stop or v_ego < 2 * MIN_V
      e2e_binds = False
    elif lost:
      out = min(a, max(LOST_BRAKE, (0. if was is None else was) - JERK_DOWN * self.dt))
      stop = stop or v_ego < 2 * MIN_V
    self.a = out if not self.why or lost else None
    if (was is None) != (self.a is None):
      cloudlog.event("stop_near", on=self.a is not None, why=self.why, v_ego=round(float(v_ego), 2), d=round(float(self.d), 1), stop_m=self.stop_m,
                     a=round(float(out), 2), a_plan=round(float(a), 2), a_mpc=round(float(a_mpc), 2), ford=round(float(ford), 1),
                     path_end=round(float(path_end), 1))
    return out, stop, e2e_binds

  def status(self) -> dict:
    return {"on": self.a is not None, "stopM": self.stop_m, "why": self.why}
