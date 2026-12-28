"""stopnear2pnw: the last metres behind a standing car, the Lightning with openpilot longitudinal in Experimental only (docs/pnw/STOPNEAR2PNW.md).

Both driving models want to stand 6 to 9 m behind the car. While this is on, the model's stop is left out, and accel() stops the truck with one steady
braking, at the distance of the truck's gap setting. The lead plan (MPC) does not: it spreads the last metres over its 10 s, and the truck crawls.

"Recorded": the stops of 2026-12-25 to 12-27 that openpilot made behind a car.
"""
import json
import math
from collections import Counter, deque

import numpy as np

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
  "lead_max_d": (20., 5., 25.),   # m. Recorded at 4.5 m/s: 17 to 23
  # m from the end of the model's path to the car, at the start. Recorded 5.0 to 7.6. More: it stops for something before the car (a line, a person)
  "model_short": (8., 3., 15.),
  "model_roll": (10., 3., 15.),   # m, the same while it runs: a truck that rolls slowly has a path of 0.5 to 2 m whatever it stops for
  # m/s2: the model has the brake with a harder wish, or one that falls by this much in 1 s. A plain stop had -1.6 (12-27 19:36:23)
  "model_hard": (-2., -3.5, -0.5),
  "model_fall": (0.6, 0.2, 2.),
  # ft: aims this much nearer than the setting. 3.5 until 2026-12-28, for the braking that opendbc adds: accel() knows that now
  "aim_ft": (0., 0., 4.),
  "end_decel": (0.75, 0.6, 1.5),   # m/s2, the braking of the last 1 m/s. Larger = quicker there, and a harder end
  "start_accel": (1.0, 0.6, 1.2),   # m/s2: gentle_launch_accel at 0 m/s, and the least of an auto start. The owner starts with 1.0. 2.0 was the lurch of July
}
FT = 0.3048
MIN_STOP = 2.2         # m, dRel: never nearer, whatever the file says. The lead plan comes to rest up to 0.4 m nearer than it aims
AIM_MIN = 1.35         # m, dRel: the lead plan never aims nearer, 1.5 ft between the bumpers. The truck stops short of it
CLOSE = 0.3            # m: nearer than the setting by this much is too near. The noise of a good stop
RATE = 5.0             # m/s, how fast the lead plan's stop distance changes. Slower: it brakes to under 0.5 m/s at first, and then the truck stops there

# accel(). The braking that opendbc (apply_creep_compensation) adds to a command of 0 or less, by speed. From 0 to CREEP_OFF it fades out: there 0.1 more
# or less command is up to 0.4 more or less brake, and the truck brakes and rolls in turn (2026-12-28). So the last metres are planned with more braking
CREEP_V, CREEP_A, CREEP_OFF = (1., 3.), (0.6, 0.), 0.2
KP, KI = 0.2, 0.3      # LongControl of the truck: it takes a part of that braking away again
END_V, END_A3 = (1., 3.), 0.1   # m/s, m/s2: the least braking is end_decel under 1 m/s and this at 3 m/s
JERK_UP, JERK_DOWN = 1.5, 5.0   # m/s3, how fast the wish goes from the braking of before to the needed one
ROOM_MIN = 0.25        # m, for the needed braking
ROOM_S = 0.3           # s, low pass on the camera's distance, without the way of the truck

MAX_V = 4.5            # m/s. The model comes with about 1.0 m/s2, more than needed. From 4.5 one braking of about 0.6 does it. 3.0 until 2026-12-28
DRIVES_V = 3.0         # m/s: faster = the truck drives again, for NearCar
MIN_V = 0.3            # m/s: under it every stop is as before, and the truck never moves off for this
LEAD_MIN_PROB = 0.9    # recorded 0.99 and more
LEAD_MAX_Y = 0.7       # m from the model's path. Recorded at most 0.5
LEAD_STILL_V = 0.5     # m/s: up to 0.4 is camera noise of a standing car
LEAD_FASTER = 0.3      # m/s: rolls so much faster than the truck: it leaves, and the model has the brake
LEAD_BRAKE = 1.0       # m/s2: a car that rolls is taken to stop with this
END_M = 1.0            # m: behind a car that rolls the truck brakes for this much after the end of the model's path (it can stop for a light)
END_A = 0.7            # m/s2, at most so hard. Harder is for the model, that takes over with modelFalls or modelBrakes
MOVED_M = 1.0          # m: only when the car ahead went so far on. A standing car can be read as 0.6 m/s
END_RATE = 5.0         # m/s: the path end that counts comes nearer no faster (jumps), and goes on no faster than the car ahead
END_ROLL_S = 1.0       # s of way, + 1 m: a shorter path is only the roll of the truck, and its end does not go on
LEAD_BACK_V = -0.3     # m/s: it rolls back
LEAD_JUMP = 1.5        # m from one tick to the next: another car
LEAD_S = 0.5           # s: for so long all is true
NEARER_CAR = 0.7       # m: Ford's own lead object is this much nearer: another car. Recorded 0.6 m nearer to 2.1 m farther
NEARER_LEAD2 = 0.3     # m: the same for the second lead, which is the same car at every recorded stop, at most 0.02 m nearer
PATH_S = 0.25          # s: a wrong path end for so long does not end it. Recorded: jumps of 5 m for 1 to 4 frames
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
    if not new.keys() <= TUNING.keys():   # maybe a wrong name for a key that is missing now: that gets the safer of its last good and built-in value
      self.v = {k: (max if k.startswith("gap") or k in ("camera_offset", "model_hard") else min)(was[k], d) for k, d in self.v.items()}
      bad += [f"{k} stays {x}" for k, x in self.v.items() if k not in new and x != TUNING[k][0]]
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
    bad += [f"gap{g}: aims at {AIM_MIN} m (dRel)" for g in (1, 2, 3, 4) if self.aim_m(g) == AIM_MIN]
    bad += [f"gap{g}: not farther than {STOP_DISTANCE} m (dRel), as without this" for g in (1, 2, 3, 4) if self.stop_m(g) == STOP_DISTANCE]
    if bad:
      cloudlog.error(f"stopnear2pnw: {TUNING_PATH}: not used as written: {bad}")
    cloudlog.warning(f"stopnear2pnw: values that are not built in: {self.changed()}")

  def changed(self) -> dict:
    return {k: x for k, x in self.v.items() if x != TUNING[k][0]}

  def stop_m(self, gap: int) -> float:
    """m, dRel: where the truck shall stop."""
    return min(STOP_DISTANCE, max(MIN_STOP, self.v[f"gap{gap}_ft"] * FT + self.v["camera_offset"]))

  def aim_m(self, gap: int) -> float:
    """m, dRel: where the lead plan aims."""
    stop = self.stop_m(gap)
    return stop if stop == STOP_DISTANCE else max(AIM_MIN, stop - self.v["aim_ft"] * FT)


class StopNear:
  def __init__(self, dt: float = DT_MDL, tuning: Tuning | None = None):
    self.dt = dt
    self.tuning = tuning or Tuning()
    self.on = False
    self.close = False              # too near, until the car ahead moves off
    self.why = "off"                # why it is not on
    self.held = ""                  # why the model has the brake back, until the truck is faster than MAX_V again
    self.sure_s = 0.0
    self.d = math.nan               # m, the lead's distance at the last tick
    self.d_near = math.nan          # m, the same, of the lead or of Ford's object if that is nearer
    self.nearer = 0.0               # m, for LongitudinalMpc.update()
    self.room = math.nan            # m, from here to where the truck shall stand
    self.end = math.nan             # m, from here to the end of the model's path, without its jumps
    self.moved = 0.0                # m, the way of the car ahead since then
    self.path_s = 0.0               # s, the path end is wrong
    self.a = 0.0                    # m/s2, the plan while on
    self.creep_i = 0.0              # m/s2, what LongControl's I part has of opendbc's braking
    self.whys: Counter[str] = Counter()   # ticks under MAX_V of this stop, by why. "" = on
    self.rest_s = 0.0
    self.stop: dict | None = None   # the last stop, for the log
    self.wishes: deque[float] = deque(maxlen=round(MODEL_FALL_S / dt) + 1)

  def _why(self, active, gap, v_ego, lead, lead2, ford, danger, path_y, ends, a_model) -> str:
    v = self.tuning.v
    last, self.d = self.d, lead.dRel if lead.present else math.nan
    # before every return: a danger in the one tick of a bad message counts too
    if MAX_V < v_ego < math.inf:
      self.held, self.close = "", False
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
    self.close = self.close and lead.vLead <= LEAD_STILL_V
    if not LEAD_BACK_V <= lead.vLead <= max(LEAD_STILL_V, v_ego + LEAD_FASTER) or lead2.present and lead2.vLead < LEAD_BACK_V:
      return "leadMoves"
    if abs(lead.yRel + path_y) > LEAD_MAX_Y:
      return "side"
    if ford < lead.dRel - NEARER_CAR or lead2.present and lead2.dRel < lead.dRel - NEARER_LEAD2:   # ford NaN: no
      return "nearerCar"
    was, self.d_near = self.d_near, min(lead.dRel, ford if ford == ford else math.inf)
    jump = was - self.d_near > CLOSE
    if self.d_near < self.tuning.stop_m(gap) - CLOSE:
      self.close = True
    if self.close and (jump or not (self.on and self.nearer > 0.)):   # a slow drift: the braking comes in 1 s, not in one tick, and then the model has it
      return "near"
    short = v["model_roll" if self.on else "model_short"]
    ok = all(MODEL_NEAR <= lead.dRel + CAMERA_TO_FRONT - x <= short for x in ends)
    self.path_s = 0. if ok else self.path_s + self.dt
    return "" if ok or self.on and self.path_s <= PATH_S + 1e-6 else "path"

  def step(self, active: bool, gap: int | None, v_ego: float, lead, lead2, ford: float | None, danger: bool, path_y: float, ends: list[float],
           a_model: float) -> bool:
    """Before the MPC. True: accel() plans. active: openpilot controls the speed in Experimental, straight on, every input is
    good. ford: m, Ford's own lead object, NaN = none, None = no message. danger: Ford's obstacle or any collision warning. path_y: m, the model's
    path beside the lead. ends: m, the end of the path of each model that must agree."""
    last = self.d
    why = self._why(active, gap, v_ego, lead, lead2, ford, danger, path_y, ends, a_model)
    self.sure_s = 0.0 if why else self.sure_s + self.dt
    if self.wishes and not (active and MIN_V <= v_ego <= MAX_V):
      self.wishes.popleft()   # they get old
    was, self.on = self.on, not why and self.sure_s >= LEAD_S - 1e-6
    self.why = why or ("" if self.on else "wait")
    # off: at once. It only brakes more, and a slow end would hide a cut-in from the lead plan
    if why:
      self.end, self.moved = math.nan, 0.0
    elif math.isnan(self.end):
      self.end = min(ends)
    else:
      self.moved += self.d - last + v_ego * self.dt
      old, on_by = self.end - v_ego * self.dt, max(lead.vLead, 0.) * self.dt if min(ends) > END_ROLL_S * v_ego + 1. else 0.
      self.end = max(old - END_RATE * self.dt, min(old + on_by, *ends))
    if self.on:
      aim = 0. if self.close else STOP_DISTANCE - self.tuning.aim_m(gap)
      self.nearer += max(-RATE * self.dt, min(RATE * self.dt, aim - self.nearer))
    else:
      self.nearer, self.room, self.creep_i = 0.0, math.nan, 0.0
    self._note_stop(gap, v_ego, lead, ford)
    if self.on != was:
      cloudlog.event("stop_near", on=self.on, why=self.why, v_ego=round(v_ego, 2), d=round(self.d, 1), ford=ford, ends=[round(x, 1) for x in ends],
                     a_model=round(a_model, 2))
    return self.on

  def accel(self, v_ego: float, lead, gap: int, a_last: float) -> float:
    """m/s2, the plan while on: one steady braking that ends at the setting. a_last: the plan of the last tick."""
    room = lead.dRel - self.tuning.aim_m(gap)
    old = self.room - v_ego * self.dt
    self.room = room if math.isnan(old) else old + (room - old) * self.dt / (ROOM_S + self.dt)
    room = self.room
    if lead.vLead > LEAD_STILL_V:
      room += lead.vLead**2 / (2 * LEAD_BRAKE)
      if self.moved > MOVED_M:
        room = min(room, max(self.end + END_M, v_ego**2 / (2 * END_A)))
    v = (np.arange(20) + .5) / 20 * v_ego
    least = lambda x: np.interp(x, END_V, (self.tuning.v["end_decel"], END_A3))  # noqa: E731
    a = np.linspace(3.5, .05, 70)
    ways = (v * v_ego / 20 / np.maximum(a[:, None], least(v))).sum(axis=1)   # m to a stop, with at least a
    if room <= ways[-1]:
      need = max(float(np.interp(max(room, ROOM_MIN), ways, a)), float(least(v_ego)))
    else:   # farther away than that: hardly brakes until it is not
      need = float(least(v_ego)) * (float(ways[-1]) / room)**2
    creep = float(np.interp(v_ego, CREEP_V, CREEP_A))
    cmd = creep - need if need >= creep else (creep - need) / (1 + creep / CREEP_OFF)   # what opendbc turns into this braking
    wish = (cmd - KP * need - self.creep_i) / (1 + KP)
    self.creep_i += KI * (wish + need) * self.dt
    return max(a_last - JERK_DOWN * self.dt, min(a_last + JERK_UP * self.dt, wish))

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
    self.hold, self.a, self.cam, self.ford = False, 0., None, None   # nothing is kept from one stop to the next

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

  def step(self, near: bool, v_ego: float, lead, ford: float, path_y: float, new: bool = True, a_last: float = 0.) -> bool:
    """After StopNear.step. near: the near stop is on, only that starts it, and where the camera can judge a departure. lead: status False when
    radarState is bad. ford: m, NaN = none. path_y: as in StopNear.step, NaN = the car counts as lost. new: not the lead of the last tick again.
    a_last: m/s2, the plan of the last tick."""
    if near and self.cam is None and lead.dRel <= FORD_NEAR_M:
      self.cam, self.ford, self.d = CamLead(), FordLead(), lead.dRel
      self.y, self.side, self.out = lead.yRel, abs(lead.yRel), 0
      self.cam_n = self.ford_n = None
    if self.cam is None:
      return False
    was = self.hold
    if not was:
      self.a = a_last if math.isfinite(a_last) else 0.   # 0: HOLD_A counts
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
    """m/s2, the most that the plan may ask for while hold is True. Not less braking than just before the car was lost."""
    return min(self.a, HOLD_A, -v_ego**2 / (2 * max(self.d - HOLD_M, 0.3)))
