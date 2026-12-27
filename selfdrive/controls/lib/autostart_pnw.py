"""autostart2pnw: the Lightning with openpilot longitudinal starts by itself from a stop (docs/pnw/AUTOSTART2PNW.md).

A GO replaces the model's stop for some seconds, so that a flicker of the model does not keep the truck standing. The MPC stays the ceiling. It starts by
  green / lead: the detector of the green light alert (GreenLightDetector) fires, also when the ding itself is held back by its cooldown;
  greenPath:    no lead, and the end of the model's path jumps from near to far. The models say "stop" for seconds longer, so the alert comes too late;
  ford:         Ford's own lead object (0x3D7) stood near us and drives off. The comma's camera is no condition here, only the ceiling through the MPC.
Pure logic, no I/O except cloudlog.event at the start and end of a GO.
"""
import math
from collections import deque

from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.ces_pnw.green_light import GL_EV_GREEN, GL_EV_LEAD, GL_FIRED, GL_MIN_STOP_S, GL_NO_LEAD_S, GreenLightDetector
from openpilot.selfdrive.controls.lib.stopgo_pnw import ACCEL_CAP, REARM_V, RELEASE_V, START_V

GO_MAX_S = 4.0         # s: a GO lasts at most this long, or until RELEASE_V (1.3 m/s)
GO_ACCEL = 0.6         # m/s^2: the least accel of a green / lead / greenPath GO (gentle_launch_accel at 0 m/s has the same value)
MODEL_BRAKE_A = -0.3   # m/s^2: a model accel below this ends a GO
FORD_NEAR_M = 14.0     # m: Ford's object stood at most this far ahead (it says 1 to 2 m more than the camera) ...
FORD_STOOD_S = 1.0     # s: ... for this long, within FORD_STILL
FORD_STILL = 0.5       # m
FORD_REF_S = 3.0       # s: its place is compared with the nearest one of this time: a standing object drifts away, 0.7 m in 12 s at 16:08
FORD_GAIN = 1.0        # m: it is this much further away: it leaves ...
FORD_GROW_S, FORD_GROW = 0.3, 0.1   # s, m: ... and still does, in both halves of this time: one step of the value is no departure
FORD_JUMP = 2.0        # m from one value to the next: another object
FORD_GAP_S = 0.3       # s: a shorter hole in the messages is the same object
FORD_STOP_S = 1.0      # s: after the start: it moved less than FORD_GROW in this time, so it stopped
FORD_BACK = 1.0        # m: after the start: it came back by this much
PATH_HOLD_M = 12.0     # m: greenPath: the path ended nearer than this in this stop ...
PATH_GO_M = 30.0       # m: ... and now ends further away than this ...
PATH_GO_S = 0.5        # s: ... for this long without a break
PATH_RULE = "big"      # which model must see it: "either", "both", or "big": Impala alone when it is there, else the small one
BIG_MAX_AGE = 3        # frames: an older answer of Impala is none
BIG_GONE_S = 2.0       # s: Impala counts as not there only after this, so a short loss does not hand the choice to the small model


def path_go(small: bool, big: bool | None, rule: str) -> bool:
  """small, big: this model's path has opened. big None = Impala is not there: the small model decides."""
  return small if big is None else small or big if rule == "either" else small and big if rule == "both" else big


class PathEnd:
  """The end of one model's path in this stop."""
  def __init__(self):
    self.x: float | None = None
    self.held = False
    self.go_s = 0.0

  def update(self, x: float | None, dt: float) -> bool:
    self.x = x if x is not None and math.isfinite(x) else None
    self.held |= self.x is not None and 0. < self.x < PATH_HOLD_M   # 0.0 = no data
    self.go_s = self.go_s + dt if self.held and self.x is not None and self.x > PATH_GO_M else 0.0
    return self.go_s >= PATH_GO_S - 1e-6


class FordLead:
  """Ford's own lead object. Its place counts, not its distance: the way of the truck is added."""
  def __init__(self):
    self.dist: float | None = None   # m now, None = no object
    self.n = 0                       # another number = not the same object
    self._new()

  def _new(self):
    self.n += 1
    self.stood_s = self.gap_s = self.ego = 0.0
    self.last = math.nan
    self.top = -math.inf
    self.places: deque[float] = deque(maxlen=round(FORD_REF_S / DT_MDL))

  def _moved(self, secs: float) -> float:
    n = round(secs / DT_MDL)
    return self.places[-1] - self.places[-1 - n] if len(self.places) > n else math.inf

  def update(self, ford: float, v_ego: float, dt: float) -> bool:
    """ford: m, NaN = none. True = it stood near us and drives off."""
    self.dist = ford if math.isfinite(ford) else None
    self.ego += v_ego * dt
    if self.dist is None:
      self.gap_s += dt
      if self.gap_s > FORD_GAP_S:
        self._new()
      return False
    if abs(ford - self.last) > FORD_JUMP:
      self._new()
    self.last, self.gap_s = ford, 0.0
    place = ford + self.ego
    self.places.append(place)
    self.top = max(self.top, place)
    gain = place - min(self.places)
    if gain < FORD_STILL and ford <= FORD_NEAR_M:
      self.stood_s += dt
    half = self._moved(FORD_GROW_S / 2)
    grows = len(self.places) > round(FORD_GROW_S / DT_MDL) and FORD_GROW / 2 <= half <= self._moved(FORD_GROW_S) - FORD_GROW / 2
    return self.stood_s >= FORD_STOOD_S and gain >= FORD_GAIN and grows

  def ended(self, n: int) -> str:
    """Why the start behind object n is over. Another object or none: nothing."""
    if n != self.n or not self.places:
      return ""
    return "fordBack" if self.places[-1] < self.top - FORD_BACK else "fordStopped" if self._moved(FORD_STOP_S) < FORD_GROW else ""


class AutoStart:
  def __init__(self):
    self.detector = GreenLightDetector()
    self.path: str | None = None    # what the running GO started by
    self.t = 0.0
    self.used = False               # one GO per stop: until REARM_V, the driver's gas or openpilot off
    self.n = 0
    self.last: str | None = None
    self.end = ""                   # why the last GO ended
    self.why = ""                   # why there is no GO now
    self.ford = FordLead()
    self._ford_n = 0                # the object that a `ford` GO started behind
    self._big_gone_s = math.inf
    self._new_paths()

  def _new_paths(self):
    self.small, self.big = PathEnd(), PathEnd()

  def event(self, dt, v_ego, gas, model_stop, end_x, lead, big_x: float | None = None) -> str | None:
    """end_x, big_x: m, the end of the path of the small model and of Impala. big_x None = no fresh answer."""
    has = bool(lead.status)
    fired = self.detector.state == GL_FIRED
    ev = self.detector.update(dt, v_ego, gas, model_stop, end_x, has, lead.dRel if has else 0., lead.vLead if has else 0.)
    if ev is None and not fired and self.detector.state == GL_FIRED:   # a "lead" whose ding is held back by the cooldown
      ev = GL_EV_LEAD
    if self.detector._stopped_s == 0.:   # it moves
      self._new_paths()
    self._big_gone_s = 0. if big_x is not None else self._big_gone_s + dt
    small, big = self.small.update(end_x, dt), self.big.update(big_x, dt)
    opened = path_go(small, None if self._big_gone_s >= BIG_GONE_S else big, PATH_RULE)
    if ev in (GL_EV_GREEN, GL_EV_LEAD):
      return ev
    settled = self.detector._stopped_s >= GL_MIN_STOP_S and self.detector._lead_absent_s >= GL_NO_LEAD_S
    behind_ford = self.ford.last <= FORD_NEAR_M   # Ford sees a car that the comma's camera does not: not a free path
    return "greenPath" if opened and settled and not behind_ford else None

  def step(self, active, stale, v_ego, event, ford, brake, gas, force_decel, a_model, a_mpc, stop_mpc, dt) -> float | None:
    """ford: m, Ford's object, NaN = none. -> the least accel to ask for (the MPC still limits it), None = no GO: today's plan."""
    if not active or gas or v_ego > REARM_V:
      self.used = False
      self._new_paths()   # a path that opened before openpilot was on starts nothing
    if stale:
      self.small.go_s = self.big.go_s = 0.0
    if self.path is None and v_ego >= START_V:
      self.ford._new()   # driving: the next stop needs its own standing object
    leaves = self.ford.update(ford, v_ego, dt)
    block = ("off" if not active else "gas" if gas else "brake" if brake else "forceDecel" if force_decel else "stale" if stale else
             "released" if not v_ego < RELEASE_V else "mpc" if stop_mpc or not a_mpc >= 0. else "modelBrakes" if not a_model >= MODEL_BRAKE_A else "")
    if self.path is not None:
      self.t += dt
      end = block or ("time" if self.t >= GO_MAX_S else self.ford.ended(self._ford_n) if self.path == "ford" else "")
      if end:
        self.stop(end, v_ego)
    else:
      path = event or ("ford" if leaves else None)
      self.why = block or ("used" if self.used else "moving" if v_ego >= START_V else "" if path else
                           "noFordObject" if self.ford.dist is None else "fordNotStood" if self.ford.stood_s < FORD_STOOD_S else "")
      if path and not self.why:
        self.path, self.last, self.t, self.used, self.n, self.end = path, path, 0., True, self.n + 1, ""
        self._ford_n = self.ford.n
        cloudlog.event("auto_start", on=True, path=path, ford=self.ford.dist, small=self.small.x, big=self.big.x,
                       a_mpc=round(float(a_mpc), 2), a_model=round(float(a_model), 2))
    if self.path is None:
      return None
    return ACCEL_CAP if self.path == "ford" else GO_ACCEL

  def stop(self, end: str, v_ego: float = math.nan) -> None:
    if self.path is not None:
      cloudlog.event("auto_start", on=False, path=self.path, why=end, dur=round(self.t, 2), v_ego=round(float(v_ego), 2))
      self.path, self.end = None, end

  def status(self) -> dict:
    return {"go": self.path, "last": self.last, "n": self.n, "end": self.end, "why": self.why,
            "ford": None if self.ford.dist is None else round(self.ford.dist, 1),
            "small": None if self.small.x is None else round(self.small.x, 1), "big": None if self.big.x is None else round(self.big.x, 1)}


def go_plan(floor: float, a_e2e: float, a_mpc: float, stop_mpc: bool):
  """The plan of a GO -> (a_target, should_stop, e2e_binds): the model may ask for more than the floor, the MPC limits both."""
  a = max(a_e2e, floor)
  return min(a_mpc, a), bool(stop_mpc), a_e2e >= floor and a_e2e < a_mpc
