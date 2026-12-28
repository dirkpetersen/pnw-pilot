"""stopnear2pnw: the last metres behind a standing car, the Lightning with openpilot longitudinal in Experimental only (docs/pnw/STOPNEAR2PNW.md).

Both driving models want to stand 6 to 9 m behind the car. While this is on, the model's stop is left out, and the lead plan (MPC) stops the truck, at the
distance of the truck's gap setting. It says only when, and how many metres nearer: the plan is always the MPC's or the one of before.

"Recorded": the stops of 2026-12-25 to 12-27 that openpilot made behind a car.
"""
import math
from collections import deque

from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE

CAMERA_OFFSET = 0.9    # m: the real gap between the bumpers is this much smaller than dRel, which takes 1.52 m from the camera to the bumper on every
                       # car. Estimate 0.8 to 1.1, NOT measured: put the tape's value here (camera to front bumper minus 1.52)
REAL_GAP = {1: 2.7, 2: 4.1}   # m, bumper to bumper, 9 ft at 1. 3, 4 and an unknown setting stay as before: 5.5 at 3 would win nothing
STOP_M = {gap: real + CAMERA_OFFSET for gap, real in REAL_GAP.items()}   # m, dRel: 3.6 / 5.0, the lead plan's own stop distance, so never nearer
RATE = 5.0             # m/s, how fast the lead plan's stop distance changes. Slower: it brakes to under 0.5 m/s at first, and then the truck stops there

MAX_V = 3.0            # m/s. With 2.5 the lead plan has too little room, and brakes on to a stop: up to 1.1 m farther in the recorded stops
MIN_V = 0.3            # m/s: under it every stop is as before, and the truck never moves off for this
LEAD_MAX_D = 12.0      # m
LEAD_MIN_PROB = 0.9    # recorded 0.99 and more
LEAD_MAX_Y = 0.7       # m from the model's path. Recorded at most 0.5
LEAD_STILL_V = 0.5     # m/s: up to 0.4 is camera noise of a standing car
LEAD_BACK_V = -0.3     # m/s: it rolls back
LEAD_JUMP = 1.5        # m from one tick to the next: another car
LEAD_S = 0.5           # s: for so long all is true
NEARER_CAR = 1.0       # m: the second lead or Ford's own lead object is this much nearer: another car. Ford: recorded 0.6 m nearer to 2.1 m farther
FORD_FAR = 3.0         # m: Ford's object is this much farther: it does not see this car
# m from the end of the model's path to the car. Recorded 4.4 to 8.4 at the start. More: it stops for something before the car (a line, a person). Less: not
# for this car. The table in the doc has what other limits cost
MODEL_NEAR, MODEL_SHORT = 1.0, 7.0
MODEL_ROLL = 9.5       # m, while it runs: a truck that rolls slowly has a path of 0.5 to 2 m whatever it stops for
CAMERA_TO_FRONT = 1.52   # m: RADAR_TO_CAMERA, the path starts at the camera
# The model keeps the brake. Recorded: its wish fell by at most 0.36 in 1 s
MODEL_FALL, MODEL_FALL_S = 0.45, 1.0   # m/s2, s
MODEL_HARD = -1.25     # m/s2. With -1.2 half of the recorded near stops are lost


class StopNear:
  def __init__(self, dt: float = DT_MDL):
    self.dt = dt
    self.on = False
    self.why = "off"                # why it is not on
    self.held = ""                  # why the model has the brake back, until the truck is faster than MAX_V again
    self.sure_s = 0.0
    self.d = math.nan               # m, the lead's distance at the last tick
    self.nearer = 0.0               # m, for LongitudinalMpc.update()
    self.wishes: deque[float] = deque(maxlen=round(MODEL_FALL_S / dt) + 1)

  def _why(self, active, gap, v_ego, lead, lead2, ford, danger, path_y, ends, a_model) -> str:
    last, self.d = self.d, lead.dRel if lead.present else math.nan
    # before every return: a danger in the one tick of a bad message counts too
    if MAX_V < v_ego < math.inf:
      self.held = ""
    elif not self.held:
      self.held = "danger" if danger else "modelBrakes" if a_model < MODEL_HARD else ""
    if not active:
      return "off"
    if type(gap) is not int or gap not in STOP_M:   # True and 1.0 are no setting
      return "setting"
    if not MIN_V <= v_ego <= MAX_V:
      return "speed"
    if not all(map(math.isfinite, (a_model, path_y, *ends))):
      return "notFinite"
    self.wishes.append(a_model)
    if not self.held and max(self.wishes) - a_model > MODEL_FALL:
      self.held = "modelFalls"
    if self.held:
      return self.held
    if not lead.present:
      return "noLead"
    if not all(map(math.isfinite, (lead.dRel, lead.vLead, lead.yRel, lead.modelProb, lead2.dRel))):
      return "notFinite"
    if ford is None:
      return "noFordMsg"
    if not math.isfinite(ford):
      return "noFord"   # it saw the car in every recorded stop with openpilot on
    if lead.modelProb < LEAD_MIN_PROB or abs(lead.dRel - last) > LEAD_JUMP or not 0. < lead.dRel <= LEAD_MAX_D:
      return "notSure"
    if not LEAD_BACK_V <= lead.vLead <= LEAD_STILL_V:
      return "leadMoves"
    if abs(lead.yRel + path_y) > LEAD_MAX_Y:
      return "side"
    if min(ford, lead2.dRel if lead2.present else math.inf) < lead.dRel - NEARER_CAR:
      return "nearerCar"
    if ford > lead.dRel + FORD_FAR:
      return "fordFar"
    if lead.dRel < STOP_M[gap] - 0.3:   # that is the noise of a good stop
      return "near"
    short = MODEL_ROLL if self.on else MODEL_SHORT
    return "" if all(MODEL_NEAR <= lead.dRel + CAMERA_TO_FRONT - x <= short for x in ends) else "path"

  def step(self, active: bool, gap: int | None, v_ego: float, lead, lead2, ford: float | None, danger: bool, path_y: float, ends: list[float],
           a_model: float) -> bool:
    """Before the MPC. True: only the MPC plans, with self.nearer. active: openpilot controls the speed in Experimental, straight on, every input is
    good. ford: m, Ford's own lead object, NaN = none, None = no message. danger: Ford's obstacle or any collision warning. path_y: m, the model's
    path beside the lead. ends: m, the end of the path of each model that must agree."""
    why = self._why(active, gap, v_ego, lead, lead2, ford, danger, path_y, ends, a_model)
    self.sure_s = 0.0 if why else self.sure_s + self.dt
    if self.wishes and not (active and MIN_V <= v_ego <= MAX_V):
      self.wishes.popleft()   # they get old
    was, self.on = self.on, not why and self.sure_s >= LEAD_S - 1e-6
    self.why = why or ("" if self.on else "wait")
    # off: at once. It only brakes more, and a slow end would hide a cut-in from the lead plan
    if self.on:
      self.nearer += max(-RATE * self.dt, min(RATE * self.dt, STOP_DISTANCE - STOP_M[gap] - self.nearer))
    else:
      self.nearer = 0.0
    if self.on != was:
      cloudlog.event("stop_near", on=self.on, why=self.why, v_ego=round(v_ego, 2), d=round(self.d, 1), ford=ford, ends=[round(x, 1) for x in ends],
                     a_model=round(a_model, 2))
    return self.on

  def status(self) -> dict:
    return {"on": self.on, "nearer": round(self.nearer, 1), "why": self.why}
