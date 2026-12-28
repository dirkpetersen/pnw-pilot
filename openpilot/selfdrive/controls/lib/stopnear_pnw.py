"""stopnear2pnw: the last metres behind a standing car, the Lightning with openpilot longitudinal in Experimental only (docs/pnw/STOPNEAR2PNW.md).

Both driving models want to stand 6 to 9 m behind the car. While this is on, the model's stop is left out, and the lead plan (MPC) stops the truck, at the
distance of the truck's gap setting. It says only when, and how many metres nearer: the plan is always the MPC's or the one of before.

"Recorded": the stops of 2026-12-25 to 12-27 that openpilot made behind a car.
"""
import json
import math
from collections import Counter, deque

from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.autostart_pnw import FORD_NEAR_M, CamLead, FordLead
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE

TUNING_PATH = "/data/pnw/stopnear.json"   # any of these keys, read once a second, no restart. Missing = the value here
MAX_BYTES = 10000
# key: value, least, most
TUNING = {
  # ft, bumper to bumper, by the truck's gap setting (owner 2026-12-27)
  "gap1_ft": (5., 4., 20.), "gap2_ft": (7., 4., 20.), "gap3_ft": (9., 4., 20.), "gap4_ft": (11., 4., 20.),
  # m: the real gap between the bumpers is this much smaller than dRel, which takes 1.52 m from the camera to the bumper on every car. Estimate 0.8 to 1.1,
  # NOT measured: put the tape's value here (camera to front bumper minus 1.52)
  "camera_offset": (0.9, 0.5, 2.),
  "lead_max_d": (15., 5., 25.),   # m
  # m from the end of the model's path to the car, at the start. Recorded 5.0 to 7.6. More: it stops for something before the car (a line, a person)
  "model_short": (8., 3., 15.),
  "model_roll": (10., 3., 15.),   # m, the same while it runs: a truck that rolls slowly has a path of 0.5 to 2 m whatever it stops for
  # m/s2: the model has the brake with a harder wish, or one that falls by this much in 1 s. A plain stop had -1.6 (12-27 19:36:23)
  "model_hard": (-2., -3.5, -0.5),
  "model_fall": (0.6, 0.2, 2.),
  "start_accel": (1.0, 0.6, 1.2),   # m/s2: gentle_launch_accel at 0 m/s, and the least of an auto start. The owner starts with 1.0. 2.0 was the lurch of July
}
FT = 0.3048
MIN_STOP = 2.2         # m, dRel: never nearer, whatever the file says. The lead plan comes to rest up to 0.4 m nearer than it aims
RATE = 5.0             # m/s, how fast the lead plan's stop distance changes. Slower: it brakes to under 0.5 m/s at first, and then the truck stops there

MAX_V = 3.0            # m/s. With 2.5 the lead plan has too little room, and brakes on to a stop: up to 1.1 m farther in the recorded stops
MIN_V = 0.3            # m/s: under it every stop is as before, and the truck never moves off for this
LEAD_MIN_PROB = 0.9    # recorded 0.99 and more
LEAD_MAX_Y = 0.7       # m from the model's path. Recorded at most 0.5
LEAD_STILL_V = 0.5     # m/s: up to 0.4 is camera noise of a standing car
LEAD_BACK_V = -0.3     # m/s: it rolls back
LEAD_JUMP = 1.5        # m from one tick to the next: another car
LEAD_S = 0.5           # s: for so long all is true
NEARER_CAR = 0.7       # m: Ford's own lead object is this much nearer: another car. Recorded 0.6 m nearer to 2.1 m farther
NEARER_LEAD2 = 0.3     # m: the same for the second lead, which is the same car at every recorded stop, at most 0.02 m nearer
MODEL_NEAR = 1.0       # m, as model_short. Less: the model does not stop for this car
# NearCar
SIDE_M, SIDE_N = 0.8, 3   # m, frames: the car turns off: in the last frames it is this much farther to the side of us than it was
SIDE_STEP = 0.4        # m from one frame to the next: another car
FORD_MORE = 3.5        # m: Ford's object of the same car says at most this much more than the camera
HOLD_M, HOLD_A = 2.0, -0.5   # m (dRel), m/s2: the hold stops the truck here, and brakes at least this much
CAMERA_TO_FRONT = 1.52   # m: RADAR_TO_CAMERA, the path starts at the camera
MODEL_FALL_S = 1.0     # s
REST_S = 1.0           # s: the truck stands for so long: the stop is written down


class Tuning:
  """The values of TUNING_PATH. A file or a value that is not good is logged, and the last good one counts: a slip of the pen does not stop nearer."""
  def __init__(self):
    self.v = {k: d for k, (d, _, _) in TUNING.items()}
    self.raw: bytes | str = b"{}"   # str: the error of the last read
    self.t = -math.inf

  def read(self, now: float) -> None:
    if now - self.t < 1.:
      return
    self.t, bad = now, []
    try:
      with open(TUNING_PATH, "rb") as f:
        raw = f.read(MAX_BYTES + 1)
    except FileNotFoundError:
      raw = b"{}"
    except OSError as e:
      raw = repr(e)
    if raw == self.raw:
      return
    self.raw = raw
    try:
      if isinstance(raw, str) or len(raw) > MAX_BYTES:
        raise ValueError(raw if isinstance(raw, str) else "too large")
      new = json.loads(raw)
      if not isinstance(new, dict):
        raise ValueError("not an object")
    except (ValueError, RecursionError) as e:
      cloudlog.error(f"stopnear2pnw: {TUNING_PATH} not used, the values of before count, {self.changed()}: {e!r}")
      return
    was, self.v = self.v, {k: d for k, (d, _, _) in TUNING.items()}
    for k, x in new.items():
      if k in TUNING and type(x) in (int, float) and TUNING[k][1] <= x <= TUNING[k][2]:
        self.v[k] = float(x)
      else:
        self.v.update({k: was[k]} if k in TUNING else {})
        bad.append(f"{k}={x!r}")
    if self.v["model_roll"] < self.v["model_short"]:
      bad.append(f"model_roll under model_short, {self.v['model_short']} counts")
      self.v["model_roll"] = self.v["model_short"]   # else the near stop would go on and off
    bad += [f"gap{g}: stops at {MIN_STOP} m (dRel)" for g in (1, 2, 3, 4) if self.stop_m(g) == MIN_STOP]
    if bad:
      cloudlog.error(f"stopnear2pnw: {TUNING_PATH}: not used as written: {bad}")
    cloudlog.warning(f"stopnear2pnw: values that are not built in: {self.changed()}")

  def changed(self) -> dict:
    return {k: x for k, x in self.v.items() if x != TUNING[k][0]}

  def stop_m(self, gap: int) -> float:
    """m, dRel: the lead plan's own stop distance."""
    return max(MIN_STOP, self.v[f"gap{gap}_ft"] * FT + self.v["camera_offset"])


class StopNear:
  def __init__(self, dt: float = DT_MDL, tuning: Tuning | None = None):
    self.dt = dt
    self.tuning = tuning or Tuning()
    self.on = False
    self.why = "off"                # why it is not on
    self.held = ""                  # why the model has the brake back, until the truck is faster than MAX_V again
    self.sure_s = 0.0
    self.d = math.nan               # m, the lead's distance at the last tick
    self.nearer = 0.0               # m, for LongitudinalMpc.update()
    self.whys: Counter[str] = Counter()   # ticks under MAX_V of this stop, by why. "" = on
    self.rest_s = 0.0
    self.stop: dict | None = None   # the last stop, for the log
    self.wishes: deque[float] = deque(maxlen=round(MODEL_FALL_S / dt) + 1)

  def _why(self, active, gap, v_ego, lead, lead2, ford, danger, path_y, ends, a_model) -> str:
    v = self.tuning.v
    last, self.d = self.d, lead.dRel if lead.present else math.nan
    # before every return: a danger in the one tick of a bad message counts too
    if MAX_V < v_ego < math.inf:
      self.held = ""
    elif not self.held:
      self.held = "danger" if danger else "modelBrakes" if a_model < v["model_hard"] else ""
    if not active:
      return "off"
    if type(gap) is not int or not 1 <= gap <= 4:   # True and 1.0 are no setting
      return "setting"
    if not MIN_V <= v_ego <= MAX_V:
      return "speed"
    if not all(map(math.isfinite, (a_model, path_y, *ends))):
      return "notFinite"
    self.wishes.append(a_model)
    if not self.held and max(self.wishes) - a_model > v["model_fall"]:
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
    if lead.modelProb < LEAD_MIN_PROB or abs(lead.dRel - last) > LEAD_JUMP or not 0. < lead.dRel <= v["lead_max_d"]:
      return "notSure"
    if not LEAD_BACK_V <= lead.vLead <= LEAD_STILL_V or lead2.present and lead2.vLead < LEAD_BACK_V:
      return "leadMoves"
    if abs(lead.yRel + path_y) > LEAD_MAX_Y:
      return "side"
    if ford < lead.dRel - NEARER_CAR or lead2.present and lead2.dRel < lead.dRel - NEARER_LEAD2:   # ford NaN: no
      return "nearerCar"
    if min(lead.dRel, ford if ford == ford else math.inf) < self.tuning.stop_m(gap) - 0.3:   # that is the noise of a good stop
      return "near"
    short = v["model_roll" if self.on else "model_short"]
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
      self.nearer += max(-RATE * self.dt, min(RATE * self.dt, STOP_DISTANCE - self.tuning.stop_m(gap) - self.nearer))
    else:
      self.nearer = 0.0
    self._note_stop(gap, v_ego, lead, ford)
    if self.on != was:
      cloudlog.event("stop_near", on=self.on, why=self.why, v_ego=round(v_ego, 2), d=round(self.d, 1), ford=ford, ends=[round(x, 1) for x in ends],
                     a_model=round(a_model, 2))
    return self.on

  def _note_stop(self, gap, v_ego, lead, ford) -> None:
    """One entry per stop: where the truck stands, and what kept this off on the way."""
    if MIN_V <= v_ego <= MAX_V:
      self.whys[self.why] += 1
      self.rest_s = 0.0
    elif v_ego > MAX_V:
      self.whys.clear()
    elif 0. <= v_ego < 0.05 and self.whys:
      self.rest_s += self.dt
      if self.rest_s >= REST_S - 1e-6:
        num = lambda x: round(float(x), 2) if x is not None and math.isfinite(x) else None  # noqa: E731
        self.stop = {"n": 1 + (self.stop["n"] if self.stop else 0), "rest": num(lead.dRel) if lead.present else None, "ford": num(ford), "gap": gap,
                     "onS": round(self.whys.pop("", 0) * self.dt, 1), "why": {k: round(n * self.dt, 1) for k, n in self.whys.most_common(3)}}
        self.whys.clear()
        cloudlog.event("stop_near_rest", **self.stop, tuning=self.tuning.changed())

  def status(self) -> dict:
    return {"on": self.on, "nearer": round(self.nearer, 1), "why": self.why, "stop": self.stop, "set": self.tuning.changed()}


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
    d, y = (lead.dRel, lead.yRel) if lead.present else (math.nan, math.nan)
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
      cloudlog.event("near_car_hold", on=self.hold, d=round(self.d, 1), v_ego=round(v_ego, 2), lead=round(lead.dRel, 1) if lead.present else None, ford=ford)
    return self.hold

  def error(self) -> bool:
    """An exception in this tick: as if the car was lost."""
    self.hold = self.cam is not None
    return self.hold

  def accel(self, v_ego: float) -> float:
    """m/s2, the most that the plan may ask for while hold is True."""
    return min(HOLD_A, -v_ego**2 / (2 * max(self.d - HOLD_M, 0.3)))
