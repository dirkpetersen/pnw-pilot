"""autostart2pnw: a car with openpilot longitudinal starts by itself from a stop (docs/pnw/AUTOSTART2PNW.md).

A GO replaces the model's stop for some seconds, so that a flicker of the model does not keep the car standing. The MPC stays the ceiling. It starts by
  green / lead: the detector of the green light alert (GreenLightDetector) fires, also when the ding itself is held back by its cooldown;
  greenPath:    the end of the model's path opens from near to far, no lead: the model's stop may stay on for seconds. While Jetlink's big model drives,
                the nearer end of both models counts;
  ford:         Ford's own lead object (0x3D7) stood near us and drives off. The comma's camera is no condition here, only the ceiling through the MPC;
  cam:          the comma's camera lead stood near us and drives off: Ford's object is often missing at a stop. Ford is the judge when it has a car.
                On a car with a radar both must see the lead: the place is the radar's.
                Without Ford's object (PnwVehicle.ford_lead_object) `ford` is always NaN here, and nothing waits for it.
  fordRoll / camRoll: the same, but the car never stood: we stopped behind it while it rolled. Only while the model's path ends far away.
Pure logic, no I/O except cloudlog.event at the start and end of a GO.
"""
import math
from collections import deque

from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.ces_pnw.green_light import (GL_EV_GREEN, GL_EV_LEAD, GL_FIRED, GL_LEAD_MOVING_V, GL_LEAD_NEAR_M, GL_MIN_STOP_S,
                                                                  GL_MOVING_V, GL_NO_LEAD_S, GL_X_GO_M, GreenLightDetector)
from openpilot.selfdrive.controls.lib.stopgo_pnw import JUMP, JUMP_S, MAX_YREL, MIN_MODEL_PROB, REARM_V, RELEASE_V, SIDE_JUMP, START_V

GO_MAX_S = 4.0         # s: a GO lasts at most this long, or until RELEASE_V (1.3 m/s)
GO_ACCEL = 0.6         # m/s^2: the least accel of a GO, a floor and not a cap. The planner lifts it to start_accel (stopnear_pnw)
MODEL_BRAKE_A = -0.3   # m/s^2: a model accel below this ends a GO
CLEAR_S = 0.5          # s: no start before every reason against it is gone for this long, so a flicker or the first tick after it starts nothing
PEND_S = 1.0           # s: the alert fires once. When the MPC or CLEAR_S holds it back, it waits this long
FORD_NEAR_M = 14.0     # m: Ford's object stood at most this far ahead (it says 1 to 2 m more than the camera) ...
FORD_FAR_M = 17.0      # m: before a start: further away than this it is no longer the car that stood near us
# Once near, a car counts as near up to FORD_FAR_M
FORD_STOOD_S = 1.0     # s: ... for this long, within FORD_STILL
FORD_STILL = 0.5       # m
FORD_REF_S = 3.0       # s: its place is compared with the nearest one of this time: a standing object drifts away, 0.7 m in 12 s at 16:08
FORD_GAIN = 1.0        # m: it is this much further away: it leaves ...
FORD_GROW_S, FORD_GROW = 0.3, 0.1   # s, m: ... and still does, in both halves of this time: one step of the value is no departure
ROLL_GAIN = 1.5        # m: a car that we stopped behind and that never stood: it is this much further away than its nearest place ...
ROLL_V, ROLL_S = 1.0, 0.5   # m/s, s: ... and moved at least this fast on average in this time
FORD_JUMP = 2.0        # m from one value to the next: another object
FORD_GAP_S = 0.3       # s: a shorter hole in the messages is the same object
FORD_STOP_S = 1.0      # s: after the start: it moved less than FORD_GROW in this time, so it stopped
FORD_BACK = 1.0        # m: after the start: it came back by this much
CAM_V, CAM_V_S = 0.5, 0.3   # m/s, s: cam: its speed too, for this long. Standing it was at most 0.27 in 4 minutes, but the place jumps by 1 m
PATH_HOLD_M, PATH_HOLD_S = 20.0, 1.0   # m, s: greenPath: the path ended nearer than this for this long (added up) in this stop ...
PATH_GO_M, PATH_GO_S = 30.0, 0.5       # m, s: ... and now ends at least this far away without a break
PATH_ROLL_S = 0.3      # s: fordRoll / camRoll: ... for this long. They end when it ends nearer than PATH_HOLD_M: a red light held it at 12 to 19 m
PATH_SHUT_M, PATH_SHUT_S = 10.0, 0.3   # m, s: after a green / greenPath start: it ends nearer than this: the way is closed again
LOST_S = 4.0           # s: a car that stood near us is gone, and nothing showed that it left: for so long it still stands there. In 47 min behind
                       # standing cars the Tesla's lead was gone for over 0.3 s 15 times, at most 3.8 s, and then it was back at the same place


class FordLead:
  """Ford's own lead object. Its place counts, not its distance: the way of the truck is added."""
  def __init__(self):
    self.dist: float | None = None   # m now, None = no object
    self.n = 0                       # another number = not the same object
    self.last = self.prev = math.nan   # m: the last distance of this object and of the one before it
    self._new()

  def _new(self):
    self.n += 1
    if math.isfinite(self.last):
      self.prev = self.last
    self.stood_s = self.gap_s = self.ego = 0.0
    self.met = False                 # we stopped behind it: the same object since the truck still drove
    self.last = math.nan
    self.top = -math.inf
    self.places: deque[float] = deque(maxlen=round(FORD_REF_S / DT_MDL))

  def _moved(self, secs: float) -> float:
    n = round(secs / DT_MDL)
    return self.places[-1] - self.places[-1 - n] if len(self.places) > n else math.inf

  def stood(self) -> bool:
    return self.stood_s >= FORD_STOOD_S

  def grows(self) -> bool:
    """It moves away now."""
    half = self._moved(FORD_GROW_S / 2)
    return len(self.places) > round(FORD_GROW_S / DT_MDL) and FORD_GROW / 2 <= half <= self._moved(FORD_GROW_S) - FORD_GROW / 2

  def update(self, ford: float, v_ego: float, dt: float) -> bool:
    """ford: m, NaN = none. True = it stood near us, or we stopped behind it while it rolled, and it drives off."""
    self.dist = ford if math.isfinite(ford) else None
    self.ego += v_ego * dt
    if self.dist is None:
      self.gap_s += dt
      if self.gap_s > FORD_GAP_S:
        self._new()
      elif self.places:
        self.places.append(self.places[-1])   # one value a tick, so that the windows are real time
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
    # ford - gain: how near it was, seen from here
    rolls = self.met and ford - gain <= FORD_NEAR_M and gain >= ROLL_GAIN and ROLL_V * ROLL_S <= self._moved(ROLL_S) < math.inf
    return (self.stood() and gain >= FORD_GAIN or rolls) and self.grows() and not self.ended(self.n)

  def ended(self, n: int) -> str:
    """Why the start behind object n is over. No object, or another one that is further away and drives: nothing."""
    if not self.places:
      return ""
    why = "fordBack" if self.places[-1] < self.top - FORD_BACK else "fordStopped" if self._moved(FORD_STOP_S) < FORD_GROW else ""
    if n == self.n:
      return why
    # no time for FORD_STOP_S: it stood behind the car that left. Not in a hole, where the place only repeats
    stands = self.gap_s == 0. and self.last <= FORD_NEAR_M and self._moved(FORD_GROW_S) < FORD_GROW
    return "fordOther" if why or stands or self.last < self.prev else ""


class CamLead(FordLead):
  """The camera's lead with the same limits. Only in our lane, and one whose place its speed explains: as StopGoHandoff._stood."""
  def _new(self):
    super()._new()
    self.v_s = 0.0
    self.place_exp = self.side = math.nan

  def grows(self) -> bool:
    # the speed is filtered and stays up for 0.3 s after the lead stopped: its place decides too
    return self.v_s >= CAM_V_S - 1e-6 and super().grows()

  def update(self, d: float, v_ego: float, dt: float, v_lead: float = math.nan, y: float = math.nan, new: bool = False) -> bool:
    """new: not the message of the last tick again."""
    if not (0. < d < math.inf and math.isfinite(v_lead) and abs(y) <= MAX_YREL):
      self.v_s = 0.0
      return super().update(math.nan, v_ego, dt)
    self.place_exp += v_lead * dt
    if abs(d + self.ego + v_ego * dt - self.place_exp) > JUMP or abs(y - self.side) > SIDE_JUMP:
      self._new()
    self.v_s = self.v_s + dt * new if v_lead >= CAM_V else 0.0
    leaves = super().update(d, v_ego, dt)   # it may begin a new object
    self.side = y
    self.place_exp = self.places[-1] if math.isnan(self.place_exp) else self.place_exp + (self.places[-1] - self.place_exp) * dt / JUMP_S
    return leaves


class AutoStart:
  def __init__(self, lost_hold: bool = False):
    """lost_hold: a close car that is lost while it stands holds a start. For a car without NearCar (stopnear_pnw), which does that for the Lightning."""
    self.close = CamLead() if lost_hold else None   # the car in front of us, also when only the radar or only the camera sees it now
    self.lost_s = math.inf          # since we saw it stand, inf = there is none, or it was seen to leave
    self.lost_d = math.nan          # m, how far ahead of us it stood
    self.detector = GreenLightDetector()
    self.path: str | None = None    # what the running GO started by
    self.roll = False               # ... behind a car that never stood
    self.t = 0.0
    self.used = False               # one GO per stop: until REARM_V, the driver's gas or openpilot off
    self.n = 0
    self.last: str | None = None
    self.end = ""                   # why the last GO ended
    self.why = ""                   # why there is no GO now
    self.ford = FordLead()
    self.cam = CamLead()
    self._ford_n = self._cam_n = 0  # the objects that a `ford` or `cam` GO started behind
    self.path_x = math.nan          # m, the end of the model's path
    self.source = None              # which model's path that is, the last known one
    self.held_s = self.open_s = self.shut_s = 0.0
    self.far_s = self.short_s = 0.0   # for a car that never stood: the path ends far away, or nearer than PATH_HOLD_M, without a break
    self.clear_s = 0.0              # since the last reason against a GO
    self.no_car_s = 0.0             # since Ford's last vehicle near us
    self.near = False               # Ford has a vehicle near us
    self.ford_nearer = False        # ... and it is not the camera's lead but one before it
    self.pending: str | None = None   # the alert's event that waits
    self.pend_s = 0.0

  def _new(self) -> None:
    """What happened before now starts nothing."""
    self.detector = GreenLightDetector()
    self.ford._new()
    self.cam._new()
    self.held_s = self.open_s = self.far_s = self.no_car_s = 0.0
    self.pending = None

  @property
  def lost(self) -> bool:
    return 0. < self.lost_s < LOST_S - 1e-6

  def _close_step(self, dt, v_ego, lead) -> None:
    car, v = self.close, lead.vLead if lead.present else math.nan
    # the camera must have seen it once: at an empty red light the radar has points at 3 to 14 m that come and go
    d = lead.dRel if lead.present and (car.met or lead.modelProb >= MIN_MODEL_PROB) else math.nan
    car.update(d, v_ego, dt, v, lead.yRel if lead.present else math.nan, True)
    car.met |= car.dist is not None and lead.modelProb >= MIN_MODEL_PROB   # another object begins with False
    self.lost_d -= v_ego * dt
    # one tick of the camera's own place, up to 5 m nearer, makes it a new object that never stood: its place says that it is the same car
    if car.dist is not None and car.grows() and car.last - (car.places[-1] - min(car.places)) <= self.lost_d + JUMP:
      self.lost_s = math.inf
    elif car.dist is None or not car.stood():
      self.lost_s += dt
    elif v < CAM_V:
      self.lost_s, self.lost_d = 0.0, car.last

  def event(self, dt, v_ego, gas, model_stop, end_x, lead, source=1) -> str | None:
    """source: which model's path end_x is, None = a lost message: no open and no closed path now, and the last known source stays."""
    if self.close is not None:
      self._close_step(dt, v_ego, lead)
    model_stop = model_stop and source is not None
    # what one model sees after another one is no path that opens: the new one must show a closed one first
    if source not in (None, self.source):
      self.source, self.detector, self.pending = source, GreenLightDetector(), None
      self.held_s = self.open_s = 0.0
    end_x = end_x if source is not None and math.isfinite(end_x) else 0.0
    has = bool(lead.present)
    d, v = (lead.dRel, lead.vLead) if has and 0. <= lead.dRel < math.inf and math.isfinite(lead.vLead) else (0., 0.)   # no number = it stands here
    lead_blocks = has and (self.pending == GL_EV_GREEN or (d < GL_LEAD_NEAR_M and v < GL_LEAD_MOVING_V))
    if model_stop or not end_x > GL_X_GO_M or lead_blocks or not v_ego <= GL_MOVING_V:   # the detector's own conditions, in every tick
      self.pending = None
    fired = self.detector.state == GL_FIRED
    ev = self.detector.update(dt, v_ego, gas, model_stop, end_x, has, d, v)
    if ev is None and not fired and self.detector.state == GL_FIRED:   # a "lead" whose ding is held back by the cooldown
      ev = GL_EV_LEAD
    self.path_x = x = end_x if end_x > 0. else math.nan   # 0.0 = no data
    self.shut_s = 0.0 if x >= PATH_SHUT_M else self.shut_s + dt   # also while the truck rolls. No data = shut
    self.short_s = 0.0 if x >= PATH_HOLD_M else self.short_s + dt
    if self.detector._stopped_s == 0.:   # it moves
      self.held_s = self.open_s = 0.0
    self.held_s += dt if x < PATH_HOLD_M else 0.0
    self.open_s = self.open_s + dt if x >= PATH_GO_M and self.held_s >= PATH_HOLD_S - 1e-6 else 0.0
    if ev in (GL_EV_GREEN, GL_EV_LEAD):
      return ev
    settled = self.detector._stopped_s >= GL_MIN_STOP_S and self.detector._lead_absent_s >= GL_NO_LEAD_S
    return "greenPath" if self.open_s >= PATH_GO_S - 1e-6 and settled else None

  def step(self, active, stale, v_ego, event, ford_msg, ford, obstacle, cam, brake, gas, force_decel, a_model, a_mpc, stop_mpc, dt,
           sonar=False) -> float | None:
    """ford_msg: carStatePnw is alive and valid. ford: m, Ford's object, NaN = none. obstacle: Ford has a near one that is not a vehicle.
    cam: the camera's lead: dRel, vLead, yRel (NaN = none), and if its message is new.
    sonar: we stand and the front ultrasonic sensors see something close (usshold_pnw). The alert waits for as long.
    -> the least accel to ask for (the MPC still limits it), None = no GO: today's plan."""
    if not math.isfinite(v_ego):
      stale, v_ego = True, 0.0
      self.ford._new()
      self.cam._new()
    if event in (GL_EV_GREEN, GL_EV_LEAD):
      self.pending, self.pend_s = event, 0.0
    elif self.pending is not None:
      self.pend_s += 0. if self.lost or sonar else dt   # it waits until the lost car counts as gone
      if self.pend_s > PEND_S + 1e-6:
        self.pending = None
    if not active or gas or v_ego > REARM_V:
      self.used = False
      self._new()
    if stale or obstacle:
      self.open_s = 0.0   # held_s stays: who crosses while it turns green only delays the start
    for who, d in ((self.ford, ford), (self.cam, cam[0])):
      if obstacle or (self.path is None and (v_ego >= START_V or d > FORD_FAR_M)):
        who._new()   # driving: the next stop needs its own object
    if self.close is not None and self.path is None and v_ego >= START_V:
      self.close._new()   # not when openpilot is off or with the gas: a car that is lost then still stands there
    far_prev = self.ford.prev if self.path == "cam" and self.ford.last > FORD_FAR_M else None
    # a car that never stood may pass a light that is red for us, or creep on in a queue: then the path ends near
    self.far_s = self.far_s + dt if self.path_x >= PATH_GO_M and not (stale or obstacle) else 0.0
    far = self.far_s >= PATH_ROLL_S - 1e-6
    leaves = self.ford.update(ford, v_ego, dt) and (far or self.ford.stood())
    if far_prev is not None:
      self.ford.prev = far_prev   # a far car is nothing to compare the next one with
    cam_leaves = self.cam.update(cam[0], v_ego, dt, *cam[1:]) and (far or self.cam.stood())
    if cam_leaves:
      self.lost_s = math.inf   # the camera and the radar saw it leave
    if v_ego >= START_V and active and not (gas or stale or obstacle):
      for who in (self.ford, self.cam):
        who.met = who.last <= FORD_FAR_M   # nan = there is none
    ford_has = self.ford.last <= FORD_FAR_M   # further away it does not judge a `cam` start
    # Another car: for the same one Ford said -0.6 to +3.3 m more. In a hole Ford's last value is old: the answer stays
    self.ford_nearer = ford_has and (self.ford.last < self.cam.last - FORD_BACK if self.ford.gap_s == 0. else self.ford_nearer)
    ford_unknown = ford_has and not self.cam.places and self.ford.n != self._ford_n   # the camera has lost its lead: nothing says whose car this is
    self.near = self.ford.last <= (FORD_FAR_M if self.near else FORD_NEAR_M)   # maybe the comma's camera does not see it: not a free path
    self.no_car_s = 0.0 if self.near else self.no_car_s + dt
    if self.near:
      self.open_s = 0.0
    block = ("off" if not active else "gas" if gas else "brake" if brake else "forceDecel" if force_decel else "stale" if stale else
             "noFordMsg" if not ford_msg else "fordObstacle" if obstacle else
             "modelBrakes" if not a_model >= MODEL_BRAKE_A else "mpc" if stop_mpc or not a_mpc >= 0. else "sonar" if sonar else "")
    if block not in ("", "mpc", "sonar"):
      self.pending = None
    self.clear_s = 0.0 if block else self.clear_s + dt
    block = block or ("released" if not v_ego < RELEASE_V else "")
    if self.path is not None:
      self.t += dt
      end = block or ("carLost" if self.lost else "time" if self.t >= GO_MAX_S else "pathShut" if self.roll and self.short_s >= PATH_SHUT_S - 1e-6 else
                      self.ford.ended(self._ford_n) if self.path == "ford" else
                      "fordOther" if (self.ford_nearer or ford_unknown) and self.path == "cam" else
                      (ford_has and self.ford.ended(self._ford_n)) or self.cam.ended(self._cam_n).replace("ford", "cam") if self.path == "cam" else
                      "" if self.path == GL_EV_LEAD else "fordCar" if self.near else
                      "pathShut" if self.shut_s >= PATH_SHUT_S - 1e-6 else "")
      if end:
        self.stop(end, v_ego)
    else:
      event = self.pending or event
      no_way = "pathShut" if event and self.shut_s > 0. else "fordCar" if self.no_car_s < CLEAR_S - 1e-6 and event in (GL_EV_GREEN, "greenPath") else ""
      if no_way:
        self.pending = None
      elif event and self.lost:
        no_way = "carLost"
      ford_goes = self.ford.grows() and not self.ford_nearer and not self.ford.ended(self.ford.n)
      path = event if event and not no_way else "ford" if leaves else "cam" if cam_leaves and (not ford_has or ford_goes) else None
      who = self.ford if ford_has else self.cam
      self.why = block or ("used" if self.used else "moving" if v_ego >= START_V else "justCleared" if self.clear_s < CLEAR_S - 1e-6 else
                           "" if path else no_way if no_way else "fordStands" if cam_leaves else "noLead" if not who.places else
                           ("cam" if who is self.cam else "ford") +
                           ("NotLeft" if who.stood() else "NotStood" if not who.met else "Rolls" if far else "RollsPathNear"))
      if path and not self.why:
        self.roll = path in ("ford", "cam") and not (self.ford if path == "ford" else self.cam).stood()
        self.path, self.last, self.t, self.used, self.n, self.end = path, path + "Roll" * self.roll, 0., True, self.n + 1, ""
        self._cam_n, self._ford_n, self.pending = self.cam.n, self.ford.n, None
        if path == "cam":
          if not ford_has:
            self.ford._new()   # what Ford sees from now on is not self._ford_n
          self.ford.prev = self.cam.last - FORD_BACK   # the first object of Ford after this: nearer is not the car that left
        cloudlog.event("auto_start", on=True, path=self.last, ford=self.ford.dist, cam=self.cam.dist, x=round(self.path_x, 1),
                       a_mpc=round(float(a_mpc), 2), a_model=round(float(a_model), 2))
    return None if self.path is None else GO_ACCEL

  def stop(self, end: str, v_ego: float = math.nan) -> None:
    if self.path is not None:
      cloudlog.event("auto_start", on=False, path=self.last, why=end, dur=round(self.t, 2), v_ego=round(float(v_ego), 2))
      self.path, self.end = None, end

  def error(self) -> None:
    """An exception in this tick: no GO, and the next start needs all its time again."""
    self.stop("error")
    self._new()
    self.clear_s, self.why = 0.0, "error"
    self.ford.dist = self.cam.dist = None
    self.path_x = math.nan

  def status(self) -> dict:
    return {"go": self.path and self.last, "last": self.last, "n": self.n, "end": self.end, "why": self.why,
            "ford": None if self.ford.dist is None else round(self.ford.dist, 1),
            "cam": None if self.cam.dist is None else round(self.cam.dist, 1),
            "pathX": None if math.isnan(self.path_x) else round(self.path_x, 1)}


def go_plan(floor: float, a_e2e: float, a_mpc: float, stop_mpc: bool):
  """The plan of a GO -> (a_target, should_stop, e2e_binds): the model may ask for more than the floor, the MPC limits both."""
  a = max(a_e2e, floor)
  return min(a_mpc, a), bool(stop_mpc), a_e2e >= floor and a_e2e < a_mpc
