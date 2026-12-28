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
CLOSE_M = 8.0          # m: it remembers a car that stands this near. At gap 4 the truck can rest at 6.6 m
SIDE_M = 1.5           # m from the path: as MAX_YREL of stopgo_pnw
SAME_CAR = 3.0         # m: a lead that is farther than this behind the last place is the next car in the queue
GONE_M = 1.0           # m: it moved this far away: it left (FORD_GAIN of autostart_pnw)
FORD_MORE = 3.5        # m: Ford's object of the same car says at most this much more than the camera
FORD_JUMP = 2.0        # m from one value to the next: another object
FORD_DRIFT = 0.1       # m/s: Ford's object of a standing car drifts away, 0.7 m in 12 s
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
    if math.isinf(ford) or lead2.present and not math.isfinite(lead2.vLead):
      return "notFinite"
    if lead.modelProb < LEAD_MIN_PROB or abs(lead.dRel - last) > LEAD_JUMP or not 0. < lead.dRel <= LEAD_MAX_D:
      return "notSure"
    if not LEAD_BACK_V <= lead.vLead <= LEAD_STILL_V or lead2.present and lead2.vLead < LEAD_BACK_V:
      return "leadMoves"
    if abs(lead.yRel + path_y) > LEAD_MAX_Y:
      return "side"
    if ford < lead.dRel - NEARER_CAR or lead2.present and lead2.dRel < lead.dRel - NEARER_LEAD2:   # ford NaN: no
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
  """A car that stood close ahead, remembered until something shows that it left. The camera can lose it at 2 to 4 m, and then the lead plan and auto
  start have a free road: hold is True, the truck stops and stays. The driver's gas ends it too. A car that leaves unseen by both sensors needs the gas."""
  def __init__(self, dt: float = DT_MDL):
    self.dt = dt
    self.hold = False
    self._forget()

  def _forget(self):
    # m from us now, dead reckoned: its nearest place, its last place, and both for Ford's object of it. NaN = none
    self.d = self.last = self.ford = self.ford_last = math.nan

  def step(self, active: bool, v_ego: float, gas: bool, lead, path_y: float, ford: float) -> bool:
    """active: openpilot controls the speed. lead: present False when radarState is bad. path_y, ford: as in StopNear.step, no message = NaN."""
    seen = False
    if not active or gas:
      self._forget()
    else:
      way = v_ego * self.dt if math.isfinite(v_ego) else 0.
      self.d, self.last, self.ford, self.ford_last = self.d - way, self.last - way, self.ford - way + FORD_DRIFT * self.dt, self.ford_last - way
      side = abs(lead.yRel + (path_y if math.isfinite(path_y) else 0.))
      seen = lead.present and 0. < lead.dRel < math.inf and side <= SIDE_M and not lead.dRel > self.last + SAME_CAR
      same_ford = abs(ford - self.ford_last) <= FORD_JUMP
      if seen:
        self.last = lead.dRel
        if math.isfinite(self.d):
          self.d = min(self.d, lead.dRel)
        elif lead.dRel <= CLOSE_M and lead.vLead <= LEAD_STILL_V and side <= LEAD_MAX_Y and v_ego <= MAX_V:
          self.d = lead.dRel
        if -NEARER_CAR <= ford - lead.dRel <= FORD_MORE:
          self.ford, self.ford_last = min(ford, self.ford) if same_ford else ford, ford
      elif same_ford:
        self.ford, self.ford_last = min(ford, self.ford), ford
      elif math.isfinite(ford):
        self.ford = self.ford_last = math.nan   # another object: Ford cannot say any more that the car left
      if seen and lead.vLead > LEAD_STILL_V and lead.dRel - self.d >= GONE_M or not seen and same_ford and ford - self.ford >= GONE_M:
        self._forget()
    was, self.hold = self.hold, math.isfinite(self.d) and not seen
    if self.hold != was:
      cloudlog.event("near_car_hold", on=self.hold, d=round(self.d, 1), v_ego=round(v_ego, 2), gas=gas, lead=round(lead.dRel, 1) if lead.present else None,
                     ford=ford)
    return self.hold

  def accel(self, v_ego: float) -> float:
    """m/s2, the most that the plan may ask for while hold is True."""
    return min(HOLD_A, -v_ego**2 / (2 * max(self.d - HOLD_M, 0.3)))
