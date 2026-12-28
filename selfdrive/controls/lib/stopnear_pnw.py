"""stopnear2pnw: the last metres behind a standing car, the Lightning with openpilot longitudinal in Experimental only (docs/pnw/STOPNEAR2PNW.md).

Both driving models want to stand 6 to 9 m behind the car. While this is on, the model's stop is left out, and the lead plan (MPC) stops the truck, at the
distance of the truck's gap setting. It says only when, and how many metres nearer: the plan is always the MPC's or the one of before.

"Recorded": the stops of 2026-12-25 to 12-27 that openpilot made behind a car.
"""
import math
from collections import deque

from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.autostart_pnw import FORD_NEAR_M, CamLead, FordLead
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE

CAMERA_OFFSET = 0.9    # m: the real gap between the bumpers is this much smaller than dRel, which takes 1.52 m from the camera to the bumper on every
                       # car. Estimate 0.8 to 1.1, NOT measured: put the tape's value here (camera to front bumper minus 1.52)
REAL_GAP = {1: 1.52, 2: 2.13, 3: 2.74, 4: 3.35}   # m, bumper to bumper: 5 / 7 / 9 / 11 ft (owner 2026-12-27). An unknown setting stays as before
STOP_M = {gap: real + CAMERA_OFFSET for gap, real in REAL_GAP.items()}   # m, dRel: 2.4 / 3.0 / 3.6 / 4.3, the lead plan's own stop distance
RATE = 5.0             # m/s, how fast the lead plan's stop distance changes. Slower: it brakes to under 0.5 m/s at first, and then the truck stops there

MAX_V = 3.0            # m/s. With 2.5 the lead plan has too little room, and brakes on to a stop: up to 1.1 m farther in the recorded stops
MIN_V = 0.3            # m/s: under it every stop is as before, and the truck never moves off for this
LEAD_MAX_D = 15.0      # m
LEAD_MIN_PROB = 0.9    # recorded 0.99 and more
LEAD_MAX_Y = 0.7       # m from the model's path. Recorded at most 0.5
LEAD_STILL_V = 0.5     # m/s: up to 0.4 is camera noise of a standing car
LEAD_BACK_V = -0.3     # m/s: it rolls back
LEAD_JUMP = 1.5        # m from one tick to the next: another car
LEAD_S = 0.5           # s: for so long all is true
NEARER_CAR = 0.7       # m: Ford's own lead object is this much nearer: another car. Recorded 0.6 m nearer to 2.1 m farther
NEARER_LEAD2 = 0.3     # m: the same for the second lead, which is the same car at every recorded stop, at most 0.02 m nearer
# m from the end of the model's path to the car. Recorded 5.0 to 7.6 at the start. More: it stops for something before the car (a line, a person). Less: not
# for this car. The table in the doc has what other limits cost
MODEL_NEAR, MODEL_SHORT = 1.0, 8.0
MODEL_ROLL = 10.0      # m, while it runs: a truck that rolls slowly has a path of 0.5 to 2 m whatever it stops for
# NearCar
SIDE_M, SIDE_N = 0.8, 3   # m, frames: the car turns off: in the last frames it is this much farther to the side of us than it was
SIDE_STEP = 0.4        # m from one frame to the next: another car
FORD_MORE = 3.5        # m: Ford's object of the same car says at most this much more than the camera
HOLD_M, HOLD_A = 2.0, -0.5   # m (dRel), m/s2: the hold stops the truck here, and brakes at least this much
CAMERA_TO_FRONT = 1.52   # m: RADAR_TO_CAMERA, the path starts at the camera
# The model keeps the brake. With these limits all 10 recorded stops behind a standing car start
MODEL_FALL, MODEL_FALL_S = 0.6, 1.0   # m/s2, s
MODEL_HARD = -2.0      # m/s2. A plain stop had -1.6 (12-27 19:36:23)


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
    last, self.d = self.d, lead.dRel if lead.status else math.nan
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
    if not lead.status:
      return "noLead"
    if not all(map(math.isfinite, (lead.dRel, lead.vLead, lead.yRel, lead.modelProb, lead2.dRel))):
      return "notFinite"
    if ford is None:
      return "noFordMsg"
    if math.isinf(ford) or lead2.status and not math.isfinite(lead2.vLead):
      return "notFinite"
    if lead.modelProb < LEAD_MIN_PROB or abs(lead.dRel - last) > LEAD_JUMP or not 0. < lead.dRel <= LEAD_MAX_D:
      return "notSure"
    if not LEAD_BACK_V <= lead.vLead <= LEAD_STILL_V or lead2.status and lead2.vLead < LEAD_BACK_V:
      return "leadMoves"
    if abs(lead.yRel + path_y) > LEAD_MAX_Y:
      return "side"
    if ford < lead.dRel - NEARER_CAR or lead2.status and lead2.dRel < lead.dRel - NEARER_LEAD2:   # ford NaN: no
      return "nearerCar"
    if lead.dRel < STOP_M[gap] - 0.3 or ford < STOP_M[gap] - 0.3:   # that is the noise of a good stop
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


class NearCar:
  """The car of a near stop, from its first tick until the truck drives again. The camera can lose it at 2 to 4 m, and then the lead plan and auto start
  have a free road. While it is lost and nothing showed that it left, hold is True: the truck stops and stays, until the driver's gas."""
  def __init__(self, dt: float = DT_MDL):
    self.dt = dt
    self.hold = False
    self.end("")

  def end(self, why: str) -> None:
    if self.hold:
      cloudlog.event("near_car_hold", on=False, why=why)
    self.hold, self.cam, self.ford = False, None, None   # nothing is kept from one stop to the next

  def _left(self, v_ego, lead, ford, path_y, new) -> str:
    """Follows the car. -> how it was seen to leave. Sets hold."""
    self.d -= v_ego * self.dt
    d, y = (lead.dRel, lead.yRel) if lead.status else (math.nan, math.nan)
    if abs(y - self.y) > SIDE_STEP:
      self.cam._new()
    self.y = y if math.isfinite(y) else self.y
    leaves = self.cam.update(d, v_ego, self.dt, lead.vLead, y + path_y, new)
    seen = self.cam.dist is not None
    ahead = abs(y + path_y) <= LEAD_MAX_Y   # a car beside us is not ours, and ends nothing
    # it is back. The next car in the queue is at least 3 m farther
    if seen and ahead and self.cam.n != self.cam_n and abs(d - self.d) <= LEAD_JUMP:
      self.cam_n = self.cam.n
    seen = seen and self.cam.n == self.cam_n
    # 0: only its own distance counts, without the way of the truck: that is no proof while the truck rolls and Ford's value lags. An old message does not grow
    self.ford.top = -math.inf   # its largest value is from the approach, and would mean "it came back" until the car is as far away as then
    ford_leaves = self.ford.update(ford, 0., self.dt) and self.ford.n == self.ford_n
    if seen:
      self.d = min(d, self.d + 0.1)   # m a tick: a glide of the camera to the next car does not move it away
      self.side = min(self.side, abs(y))   # not from the path: that gets shorter in a curve
      self.out = 0 if ahead or abs(y) - self.side < SIDE_M else self.out + new
      if ahead:
        self.cam.met = self.ford.met = True   # it is the car that we stopped behind
        self.ford_n = self.ford.n if -NEARER_CAR <= ford - d <= FORD_MORE else None
    else:
      self.out = 0
    self.hold = not seen
    return "cam" if seen and ahead and leaves and new else "side" if self.out >= SIDE_N else "ford" if ford_leaves and not seen else ""

  def step(self, near: bool, v_ego: float, lead, ford: float, path_y: float, new: bool = True) -> bool:
    """After StopNear.step. near: the near stop is on, only that starts it, and where the camera can judge a departure. lead: status False when
    radarState is bad. ford: m, NaN = none. path_y: as in StopNear.step, NaN = the car counts as lost. new: not the lead of the last tick again."""
    if near and self.cam is None and lead.dRel <= FORD_NEAR_M:
      self.cam, self.ford, self.d = CamLead(), FordLead(), lead.dRel
      self.y, self.side, self.out = lead.yRel, abs(lead.yRel), 0
      self.cam_n = self.ford_n = None
    if self.cam is None:
      return False
    was = self.hold
    left = self._left(v_ego if math.isfinite(v_ego) else 0., lead, ford, path_y, new)
    if left:
      self.hold = was
      self.end(left)
    elif self.hold != was:
      cloudlog.event("near_car_hold", on=self.hold, d=round(self.d, 1), v_ego=round(v_ego, 2), lead=round(lead.dRel, 1) if lead.status else None, ford=ford)
    return self.hold

  def error(self) -> bool:
    """An exception in this tick: as if the car was lost."""
    self.hold = self.cam is not None
    return self.hold

  def accel(self, v_ego: float) -> float:
    """m/s2, the most that the plan may ask for while hold is True."""
    return min(HOLD_A, -v_ego**2 / (2 * max(self.d - HOLD_M, 0.3)))
