"""jlswitch2pnw: which model drives, the big one (Jetlink) or the small one. The same code for the dry run (JetlinkSwitchTest: only
customReserved8, a log, comes out of it) and for the big model that drives (JetlinkDrive: ModeldSwitch.choose() also writes the result into
modelV2, the only place that does). docs/pnw/JLSWITCH2PNW.md"""
import math
import time
from collections import deque
from typing import NamedTuple

from opendbc.car.interfaces import ACCEL_MIN
from openpilot.cereal import log, messaging
from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.drive_helpers import MAX_CURVATURE
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.system.jetlink_pnw import adapter as J, tap

SERVICE, ANSWERS = "customReserved8", "customReserved7"
# Jetlink's rules for an answer that is late (jetlink_repo/jetlink/openpilot/model_state.py, HOLD_FRAME to PROVING_FRAMES and _note_hold())
WAIT_UNTIL_S = 0.046    # wait for the big model until this after the camera's end of frame. The small model's answer is there already
WAIT_STEP_S = 0.0005    # asleep in between: dmonitoringmodeld needs this core too
MAX_AGE_NS = 100_000_000   # the answer was made less than this ago, 50 ms more for each frame that it is held. Frame numbers can come back with camerad
HOLDS = 4               # so many frames in a row may use the last answer again, inside the rails around the small model's values of now. The 5th is a loss
HOLDS_MAX, HOLDS_FRAMES = 20, 200   # and so are more of them in 10 s
PROVING_FRAMES = 20     # and one of them in the first frames after a change to the big model
WAIT_LATE_S, WAIT_LATE_MAX = 0.047, 5   # a wait that ended after this, more often than this in a minute: no more waiting in this drive
HISTORY = 100           # frames the big model must have seen without a reset
GOOD_FRAMES = 40        # good answers, each in time for its own frame, before it may (again) drive, 2 s
GIVE_UP, GIVE_UP_FRAMES = 5, 6000   # so many real changes back to the small model within 5 min: small for RETRY_FRAMES
RETRY_FRAMES, RETRIES = 12000, 2    # after 10 min it may try again, so often in a drive (owner, 2026-12-25)
TURN_LAT, TURN_CURVATURE = 1.0, 0.01   # but not in a turn: the small model's curvature x v^2 in m/s2, or a radius under 100 m
# garbage only. A real emergency stop must stay inside: refused, the change to the small model could let go of the brake
MAX_LAT_ACCEL, MIN_ACCEL, MAX_ACCEL = 6.0, -10.0, 3.0   # m/s2
FADE_S = 0.5            # the difference of the two models' curvature at a change goes to zero in this time, or longer when this jerk would be passed
FADE_JERK = 3.0         # m/s3, for the acceleration too. The new model's own steps are never held back, and no braking of the small model is
# The rails: how far the big model may go from the small model's value for the same frame. One frame's values, m/s2
RAIL_LAT = 0.5          # lateral, curvature x v^2, to both sides. A lane change needs about 1, so a wrong answer is felt and can be corrected by hand.
                        # Not cut: the car steers with the action and with the path, which must fit together. Outside, the small model drives at once
RAIL_SPEED = 5.0        # m/s: under this the room is as at this speed (0.02 1/m); by v^2 alone there would be no rail at a stop
RAIL_GAS = 0.3          # more acceleration than the small model: a wrong "go" is a slow creep
RAIL_BRAKE = 1.5        # harder braking than the small model, and never under ACCEL_MIN: a wrong stop is firm, not an emergency stop
SMALL_BRAKES = -1.0     # when the small model brakes harder than this, or stops: the harder of the two wins. Under RAIL_SPEED: when it brakes at all
STOP_SPEED = 2.0        # m/s: over this only the small model's shouldStop counts. It opens the way to -2 m/s2 past the rail
FAR_FRAMES = 20         # on a rail longer than 1 s: one of the two models is wrong. The small one drives, and the driver is told. Not under RAIL_SPEED:
                        # near a stop the two often differ, and there the rail is enough. But the big model never takes over while a rail holds it
FULL_FRAMES = 36        # good frames of the small model after a bad one until its history is full (selfdrive/modeld/helpers.py, SETTLE_FRAMES)
PATH_POINTS = 10        # of orientationRate, to 0.79 s. The Ford steering (lateral_angle_pnw.py) reads it at most 0.3 s ahead, and logs 0.7
# What modelV2 takes from the big model when it drives, as comma's modeld does with its big model. The rest stays the small model's: the frame's numbers,
# the leads, hardBrakePredicted (collision warning) and the desire with the lane change, which modeld's own DesireHelper decides
WHOLE = ("position", "velocity", "acceleration", "orientation", "orientationRate", "laneLines", "laneLineProbs", "laneLineStds", "roadEdges", "roadEdgeStds",
         "confidence")
WHOLE_META = ("engagedProb", "disengagePredictions")
LOG_EVERY = 4           # frames, 5 Hz
MINUTE = 1200           # frames
SLOW_S, SLOW_MAX = 0.002, 20   # the choice with its report took longer than this so often in a minute: no more of it in this drive
CHOOSE_S, CHOOSE_MAX = 0.001, 5   # JetlinkDrive: the choice before modelV2, without wait(). More frames over 1 ms than this in a minute, and the
                        # big model does not drive any more. It counts from modeld's start, so a comma that is too slow refuses before it ever drives
MARK_EVERY = 20         # frames: DRIVES is written again once a second. adapter.DRIVES_S allows half a second more
# the driver is told about a loss (Loss): the sign on the screen and one tone
LOST_FRAMES = 10            # more than 0.5 s in all without a usable answer. A shorter gap changes to the small model too, for 2 s, but is only logged
OUT_S = 6.0                 # or the big model is out for this long, whatever the reason: then it is lost
TELL_S, TELL_PRACTICE_S = 30.0, 300.0   # not more often

PRACTICE_SLACK_S = 0.2   # the answers must be back so long after the planned end of a practice fault, else it is a real one
FAULTS = (("held back 0.1 s", 0.1), ("held back 0.5 s", 0.5), ("held back 3 s", 3.0), ("not finite", 0.0), ("out of limits", 0.0))   # name, seconds

LATE = "no answer in time"
TOO_MANY_HELD = "too many late answers"
COMING_BACK, GAVE_UP = "good again, not long enough yet", "gave up: too many changes"
TOO_FAR, LANE_CHANGE, TOO_SLOW = "too far from the small model", "turn signal or lane change", "gave up: the choice takes too long"
NO_FRAMES = "gave up: the big model gets no more frames"
NOT_WHOLE = "its modelV2 is not whole"
SLOW_FAR = "too far to the side from the small model at low speed"   # often a stop, where the curvature means little: no loss, like a lane change
SMALL_BAD, SMALL_NEW = "the small model's frame is bad", "the small model's history is not full"


class Answer(NamedTuple):
  """One customReserved15."""
  frame_id: int
  made_ns: int
  drop: str
  history: int
  practice: str
  curvature: float
  acceleration: float
  stop: bool


def in_time(a: Answer, now_ns: int, holds: int = 0) -> bool:
  return 0 <= now_ns - a.made_ns < MAX_AGE_NS + holds * DT_MDL * 1e9


def refuse(a: Answer | None, late: bool, v_ego: float) -> str:
  """Why this answer may not be used, or an empty string."""
  if a is None:
    return "no answer yet"
  if a.drop:
    return a.drop
  if late:
    return LATE
  if not (math.isfinite(a.curvature) and math.isfinite(a.acceleration)):
    return "not finite"
  if not (abs(a.curvature) <= MAX_CURVATURE and abs(a.curvature) * v_ego ** 2 <= MAX_LAT_ACCEL and MIN_ACCEL <= a.acceleration <= MAX_ACCEL):
    return "out of limits"
  if a.history < HISTORY:
    return "its history is not full"
  return ""


def rails(big: tuple[float, float, bool], small: tuple[float, float, bool], v_ego: float) -> tuple[tuple[float, float, bool], str]:
  """The big model's values with its acceleration inside the rails, and which rail it is on or outside of."""
  room = lateral_room(v_ego)
  hardest = min(small[1], max(small[1] - RAIL_BRAKE, ACCEL_MIN))
  acceleration = min(max(big[1], hardest), small[1] + RAIL_GAS)
  held = " and ".join(name for name, rail in (("lateral", not abs(big[0] - small[0]) <= room), ("acceleration", acceleration != big[1])) if rail)
  if small[1] < (SMALL_BRAKES if v_ego >= RAIL_SPEED else 0.0) or small[2]:
    acceleration = min(acceleration, small[1])
  return (big[0], acceleration, small[2] or big[2] and v_ego <= STOP_SPEED), held


def whole(model_v2, big) -> None:
  """The big model's part of modelV2 into modeld's message."""
  for name in WHOLE:
    setattr(model_v2, name, getattr(big, name))
  for name in WHOLE_META:
    setattr(model_v2.meta, name, getattr(big.meta, name))


def is_whole(big, frame_id: int) -> bool:
  """jetlink_shadowd has looked at every number (finite). Here: of this frame, and as long as everyone who reads modelV2 needs it."""
  n = ModelConstants.IDX_N
  return big.frameId == frame_id and len(big.laneLines) == len(big.laneLineProbs) == len(big.laneLineStds) == 4 and \
    len(big.roadEdges) == len(big.roadEdgeStds) == 2 and \
    all(len(getattr(big, name).x) == n for name in WHOLE[:5]) and all(len(line.y) == n for line in (*big.laneLines, *big.roadEdges))


def path_difference(big, small, v_ego: float) -> float:
  """m/s2: how far the two paths are apart to the side in the part that the car steers with. At RAIL_SPEED under it, like the action."""
  a, b = big.orientationRate.z, small.orientationRate.z   # pycapnp lists have no slices
  return max(abs(a[i] - b[i]) for i in range(PATH_POINTS)) * max(v_ego, RAIL_SPEED)


def lateral_room(v_ego: float) -> float:
  return RAIL_LAT / max(v_ego, RAIL_SPEED) ** 2


def too_often(frames: deque[int]) -> bool:
  """The deque is full, and all of it is within a minute."""
  return len(frames) == frames.maxlen and frames[-1] - frames[0] < MINUTE


def toward_zero(x: float, step: float) -> float:
  return math.copysign(max(abs(x) - step, 0.0), x)


class Choice:
  """The rules, frame by frame. No I/O and no clock."""
  def __init__(self, gives_up: bool = True):
    self.gives_up = gives_up
    self.big = False
    self.reason = "no answer yet"
    self.good = 0             # good answers, 0 after a loss, at most GOOD_FRAMES
    self.good_ns = 0          # when the last one came
    self.gap = 0              # frames in a row without an answer
    self.drives = 0           # frames in a row that the big model drove
    self.holds: deque[bool] = deque(maxlen=HOLDS_FRAMES)   # by frame since it drives: an old answer
    self.held_by_age = [0] * HOLDS   # count: frames that used an answer to the frame 1, 2, 3 or 4 before
    self.pending = False      # nobody waited for the answer to this frame, and it is not here yet
    self.eof = -1, 0          # the frame before: its number, and the camera's end of it in ns when the big model got it early
    self.seen: Answer | None = None   # the last answer
    self.new = False          # the answer to this frame is there
    self.missing = True       # no usable answer at this frame
    self.held = ""            # the rails that held the big model's values at this frame
    self.far = 0              # frames in a row on a rail, at RAIL_SPEED or faster
    self.practice_until = 0   # ns: until then what is missing is a practice fault
    self.practice = False     # it is one now
    self.uncounted = False    # the change to the small model was a practice fault: count it when the answers do not come back
    self.frame = 0
    self.falls: deque[int] = deque()
    self.changes = 0          # real ones, big to small
    self.gave_up = ""         # why
    self.gave_up_at = self.retries = 0   # frame; how often it tried again
    self.source: tuple[float, float, bool] | None = None   # curvature, acceleration, shouldStop of the model that drives, inside the rails
    self.out = (0.0, 0.0, False)   # the same after the fade
    self.offset = self.rate = 0.0   # of the curvature: what is left of the difference of the two models, and what goes per second
    self.offset_a = 0.0       # the same for the acceleration
    self.small: tuple[float, float, bool] | None = None   # of the frame before
    self.jump = (0.0, 0.0, 0.0, 0.0)   # at a change: lateral without and with the fade, acceleration without and with it
    self.since_good_ms = 0.0

  def step(self, a: Answer | None, frame_id: int, now_ns: int, v_ego: float, small: tuple[float, float, bool] | None, lane_change: bool = False,
           full: bool = True, eof_ns: int = 0, path: float = 0.0) -> bool:
    """One frame. True when the source, the reason or the rail changed. small None: its frame is bad and modeld sends the last message again.
    full: the small model's history is. eof_ns: the camera's end of this frame, 0 when the big model did not get it early.
    path: path_difference() of the answer."""
    self.frame += 1
    ready = self.ready
    before = self.big, self.reason, self.held
    unseen = a is not None and (self.seen is None or (a.frame_id, a.made_ns) != (self.seen.frame_id, self.seen.made_ns))
    self.new = unseen and a.frame_id == frame_id
    # nobody waits for a model that is not ready. Its answer to the frame before counts when it came before the wait would have ended
    proof = self.new or unseen and not ready and a.frame_id == self.eof[0] and 0 <= a.made_ns - self.eof[1] < WAIT_UNTIL_S * 1e9
    proof = proof and not a.drop
    if self.pending and self.new and self.seen is not None and a.history - self.seen.history != a.frame_id - self.seen.frame_id:
      self.good = 0   # there was none to the frame before; else it only came after that frame's modelV2, and this one took its place
    pending = not ready and not self.new and eof_ns > 0 and (proof or not (self.pending or self.gap))
    self.gap = 0 if proof or pending else self.gap + 1 + self.pending
    self.eof, self.pending = (frame_id, eof_ns), pending
    marked = False
    if unseen:
      self.seen = a
      marked = a.practice != "" and in_time(a, now_ns)   # a mark with a wrong time could hide a real loss for ever
      held = dict(FAULTS).get(a.practice, 0.0) if marked else 0.0   # 0: the fault is this one answer
      self.practice_until = a.made_ns + int((held + PRACTICE_SLACK_S) * 1e9) if held else now_ns
    self.practice = marked or now_ns < self.practice_until   # the one rule for what is practice, also for Loss and the log
    # Jetlink's rule. The way back needs all of GOOD_FRAMES without a gap, so a link that would fail in PROVING_FRAMES does not come so far
    late = self.gap > (HOLDS if self.big and self.drives >= PROVING_FRAMES else 0)
    why, big, self.held = refuse(a, late or a is not None and not in_time(a, now_ns, self.gap), v_ego), small, ""
    if small is None:
      why = SMALL_BAD   # there is nothing to put the rails around
    self.missing = bool(why)
    if not why:
      big, self.held = rails((a.curvature, a.acceleration, a.stop), small, v_ego)
      if not path <= RAIL_LAT and "lateral" not in self.held:
        self.held = " and ".join(filter(None, ("lateral", self.held)))
      if proof:
        self.good, self.good_ns = min(self.good + 1, GOOD_FRAMES), now_ns
    if self.big:
      self.holds.append(self.gap > 0)
    self.far = self.far + 1 if self.held and v_ego >= RAIL_SPEED and not lane_change else 0
    if why:
      pass
    elif lane_change:
      why = LANE_CHANGE
    elif not full:
      why = SMALL_NEW
    elif self.far > FAR_FRAMES or "lateral" in self.held if self.big else self.held:   # to come back it must be inside for all of GOOD_FRAMES
      why = SLOW_FAR if "lateral" in self.held and v_ego < RAIL_SPEED else TOO_FAR
    elif sum(self.holds) > HOLDS_MAX:
      why = TOO_MANY_HELD
    if why:
      self.good = 0
      self.holds.clear()
    if self.gave_up:
      turn = small is None or abs(small[0]) > TURN_CURVATURE or abs(small[0]) * v_ego ** 2 > TURN_LAT
      if self.may_retry and not (why or turn) and self.new and self.good >= GOOD_FRAMES:
        self.gave_up = ""
        self.retries += 1   # the old changes are out of GIVE_UP_FRAMES by now
      else:
        why = self.gave_up
    elif not why and not self.big and not (self.new and self.good >= GOOD_FRAMES):
      why = COMING_BACK
    self.big, self.reason = not why, why
    self.drives = self.drives + 1 if self.big else 0
    if self.big and self.gap:
      self.held_by_age[min(max(frame_id - a.frame_id, 1), HOLDS) - 1] += 1
    self.jump, self.since_good_ms = (0.0, 0.0, 0.0, 0.0), 0.0
    changed = self.big != before[0]
    if changed and not self.big:
      self.since_good_ms = (now_ns - self.good_ns) * 1e-6
      self.uncounted = self.practice
      if not self.uncounted and why not in (LANE_CHANGE, SLOW_FAR):
        self.count()
    elif self.uncounted and not self.missing:
      self.uncounted = False
    elif self.uncounted and now_ns > self.practice_until + PRACTICE_SLACK_S * 1e9:   # the fault is over and the answers are not back
      self.uncounted = False
      self.count()
    self.fade(big if self.big else small, small, changed, v_ego)
    return (self.big, self.reason, self.held) != before

  @property
  def may_retry(self) -> bool:
    return self.gave_up == GAVE_UP and self.retries < RETRIES and self.frame - self.gave_up_at >= RETRY_FRAMES

  @property
  def ready(self) -> bool:
    """It drives, or would drive with the answer to the next frame: worth to wait for."""
    return self.big or self.good >= GOOD_FRAMES and (not self.gave_up or self.may_retry)

  @property
  def fading(self) -> bool:
    return self.offset != 0 or self.offset_a != 0

  def count(self) -> None:
    """A real change to the small model."""
    self.changes += 1
    self.falls.append(self.frame)
    while self.frame - self.falls[0] > GIVE_UP_FRAMES:
      self.falls.popleft()
    if len(self.falls) >= GIVE_UP and not self.gave_up and self.gives_up:
      self.gave_up, self.gave_up_at = GAVE_UP, self.frame

  def fade(self, source, small, changed: bool, v_ego: float) -> None:
    """The output of this frame: the source, and what is left of the difference of the two models."""
    last, before, v2 = self.out, self.small, max(1.0, v_ego) ** 2
    if small is None:   # the last output is sent again; the difference is taken from the frame it was made for
      if changed:
        self.offset, self.offset_a = last[0] - before[0], min(last[1] - before[1], 0.0)
        self.rate = abs(self.offset) / FADE_S
      return
    self.source, self.small = source, small
    if changed:
      # against what the output would be now without the change: the last one and the small model's own step. So that step is not held back
      self.offset, self.offset_a = (last[n] + small[n] - before[n] - source[n] for n in (0, 1))
      if not self.big:
        self.offset_a = min(self.offset_a, 0.0)   # less braking than the small model's ends at once
      self.rate = abs(self.offset) / FADE_S
    self.offset = toward_zero(self.offset, min(self.rate, FADE_JERK / v2) * DT_MDL)
    self.offset_a = toward_zero(self.offset_a, FADE_JERK * DT_MDL)
    curvature, acceleration = source[0] + self.offset, source[1] + self.offset_a
    # what is left of the harder braking is not added to a model that starts to brake itself: no harder than the harder of the two
    acceleration = max(acceleration, min(source[1], last[1]))
    if self.big:
      room = lateral_room(v_ego)   # the fade may not leave the rail either
      curvature = min(max(curvature, small[0] - room), small[0] + room)
      self.offset = curvature - source[0]
      acceleration = min(acceleration, max(source[1], small[1]))   # the big model's extra braking fades in, the small one's is never held back
    self.offset_a = acceleration - source[1]
    self.out = curvature, acceleration, source[2]
    if changed:
      v2 = v_ego ** 2
      self.jump = ((source[0] - last[0]) * v2, (curvature - last[0]) * v2, source[1] - last[1], acceleration - last[1])


class Loss:
  """Which changes to the small model the driver is told about, by the sign and the tone. No I/O and no clock."""
  def __init__(self):
    self.open = False      # the big model drove, and its loss is not told yet
    self.out = False       # it drove, and it is out now
    self.practice = False  # that began with a practice fault, and that is still all it is
    self.missing = 0       # frames without a usable answer in this outage; good ones between them do not take any away
    self.real = 0          # those outside the time of a practice fault
    self.real_since: float | None = None   # since when the outage is outside of it
    self.far = False       # the two models were too far apart for 1 s in it: told at once
    self.told = {True: -math.inf, False: -math.inf}   # by practice

  def step(self, choice: Choice, now_s: float) -> bool:
    """One frame, after choice.step(). True: tell it now."""
    if choice.big:
      self.open, self.out = True, False
      return False
    if not self.out:
      if not self.open:
        return False   # it never drove
      self.out, self.practice, self.missing, self.real, self.real_since = True, choice.practice, 0, 0, None
      self.far = False
    self.far |= choice.far > FAR_FRAMES
    self.missing += choice.missing
    self.real += choice.missing and not choice.practice
    if choice.practice:
      self.real_since = None
    elif self.real_since is None or choice.reason in (LANE_CHANGE, SLOW_FAR):   # both are no loss: the 6 s count from their end
      self.real_since = now_s
    lost = self.real > LOST_FRAMES or self.far or choice.gave_up or (self.real_since is not None and now_s - self.real_since > OUT_S)
    if self.practice and lost:
      self.practice, self.open = False, True   # told again, if it was told as practice
    lost = lost or self.practice and self.missing > LOST_FRAMES
    if not self.open or not lost or now_s - self.told[self.practice] < (TELL_PRACTICE_S if self.practice else TELL_S):
      return False   # too soon after the last one: told later, if it is still lost then
    self.open, self.told[self.practice] = False, now_s
    return True


class ModeldSwitch:
  """modeld's side: read the newest answer, run Choice, log it. `drives`: write its result into modelV2. Never raises. It waits only in wait()."""
  def __init__(self, drives: bool):
    self.drives = drives
    for service in (SERVICE, ANSWERS):
      tap.reserve_queue(service)
    self.sock = messaging.sub_sock(ANSWERS, conflate=True)
    self.pub = messaging.pub_sock(SERVICE)
    self.choice, self.loss = Choice(), Loss()
    self.free = self.choice if drives else Choice(gives_up=False)   # what a dry run would do without the pause of RETRY_FRAMES
    self.answer: Answer | None = None
    self.big_v2 = None        # its modelV2
    self.path = 0.0           # path_difference() at this frame
    self.small = (0.0, 0.0, False)
    self.changed = False
    self.frames = 0
    self.drove = self.freely = 0   # one bit for each of the last 32 frames, the newest is bit 0: the big model; the same without the pause
    self.gap = 0              # frames of the gap in the answers that is open now, or ended at this frame
    self.gap_why = ""
    self.waited = self.longest_wait = 0.0   # seconds the choice took before modelV2 at this frame, without wait(); the longest since the last message
    self.waits = True         # wait() may still be used
    self.asleep = self.longest_asleep = 0.0   # seconds in wait(), the same way
    self.awake = self.latest_awake = 0.0      # and its end, after the camera's end of frame
    self.overran: deque[int] = deque(maxlen=WAIT_LATE_MAX + 1)   # the last frames where that was over WAIT_LATE_S
    self.late: deque[int] = deque(maxlen=CHOOSE_MAX + 1)   # the last frames over CHOOSE_S
    self.slow: deque[int] = deque(maxlen=SLOW_MAX)         # over SLOW_S
    self.longest = 0.0
    self.now_ns = 0           # the one clock read of a frame
    self.told_reason = ""     # why it gave up, as the driver can read it now
    self.failed: Exception | None = None   # in choose(): report() logs it, modelV2 does not wait for that
    self.dead = False
    if drives:
      J.tell_drives(False)    # from a modeld that was killed

  def choose(self, model_v2, frame_id: int, v_ego: float, action, signal: bool = False, good_run: int = FULL_FRAMES,
             eof: float | None = None) -> None:
    """Before modeld publishes `model_v2`, which holds the small model's `action`. An answer that comes later is late. No file and no log line here.
    signal: a turn signal is on, or that is not known. good_run: the small model's good frames in a row.
    eof: the camera's end of this frame on the monotonic clock, when the big model has the frame already."""
    if self.dead or self.failed is not None:
      return
    saved = None
    try:
      start = time.monotonic()
      self.small = float(action.desiredCurvature), float(action.desiredAcceleration), bool(action.shouldStop)
      signal = signal or model_v2.meta.laneChangeState != "off"
      self.receive()
      self.asleep = self.awake = 0.0
      if eof is not None and self.waits and self.free.ready and not signal and \
         time.monotonic_ns() > self.choice.practice_until - PRACTICE_SLACK_S * 1e9:   # else the small model drives in any case
        self.wait(frame_id, eof)
      self.path = path_difference(self.big_v2, model_v2, float(v_ego)) if self.big_v2 is not None else 0.0
      self.step(frame_id, v_ego, self.small, signal, good_run >= FULL_FRAMES, int((eof or 0) * 1e9))
      if self.drives:
        curvature, acceleration, stop = self.choice.out
        if not (math.isfinite(curvature) and math.isfinite(acceleration)):
          raise ValueError(f"the choice made {self.choice.out}")
        if self.choice.big:
          saved = model_v2.copy()
          whole(model_v2, self.big_v2)
        out = model_v2.action
        out.desiredCurvature, out.desiredAcceleration, out.shouldStop = curvature, acceleration, stop
      self.waited = time.monotonic() - start - self.asleep
    except Exception as e:
      self.failed = e
      if self.drives:
        try:
          model_v2.action = action
          if saved is not None:   # half of each model is worse than either
            whole(model_v2, saved)
        except Exception as again:   # then modeld could not have filled the message either
          self.failed = again

  def bad_frame(self, frame_id: int, v_ego: float, early) -> None:
    """The small model's frame is bad or not settled: modeld has sent its last message again. That is no frame of the big model."""
    if self.dead or self.failed is not None:
      return
    try:
      self.receive()
      self.step(frame_id, v_ego, None, True, False)
      self.waited = self.asleep = self.awake = 0.0
    except Exception as e:
      self.failed = e
    self.report(frame_id, early)

  def wait(self, frame_id: int, eof: float) -> None:
    """For the answer to this frame, as comma's modeld and Jetlink do. Everything else for modelV2 is done by now."""
    start = time.monotonic()
    while True:
      a, now = self.answer, time.monotonic()
      # an age under 0 is another clock: then never wait
      if a is not None and (a.frame_id >= frame_id or a.drop) or not 0 <= now - eof < WAIT_UNTIL_S:
        break
      time.sleep(min(WAIT_STEP_S, eof + WAIT_UNTIL_S - now))
      self.receive()
      self.awake = time.monotonic() - eof
    self.asleep = time.monotonic() - start

  def receive(self) -> None:
    dat = self.sock.receive(non_blocking=True)
    if dat is not None:
      event = messaging.log_from_bytes(dat)
      both = event.customReserved7
      r = both.answer
      drop, practice = r.dropReason, r.practice
      if self.drives and practice:   # jetlink_shadowd makes none then; if it does all the same, the answer is not for driving, and that is real
        drop, practice = f"practice fault while the big model drives: {practice}", ""
      self.big_v2 = None
      if not drop:
        self.big_v2 = messaging.log_from_bytes(both.model).modelV2 if both.model else None
        if self.big_v2 is None or not is_whole(self.big_v2, r.frameId):
          self.big_v2, drop = None, NOT_WHOLE
      self.answer = Answer(r.frameId, event.logMonoTime, drop, r.history, practice, r.bigCurvature, r.bigAcceleration, r.bigShouldStop)

  def step(self, frame_id: int, v_ego: float, small, lane_change: bool, full: bool, eof_ns: int = 0) -> None:
    self.now_ns = time.monotonic_ns()
    self.changed = self.choice.step(self.answer, frame_id, self.now_ns, float(v_ego), small, lane_change, full, eof_ns, self.path)
    if self.free is not self.choice:
      self.changed |= self.free.step(self.answer, frame_id, self.now_ns, float(v_ego), small, lane_change, full, eof_ns, self.path)
    self.drove, self.freely = ((bits << 1 | c.big) & 0xFFFFFFFF for bits, c in ((self.drove, self.choice), (self.freely, self.free)))
    if self.free.gap and not self.gap:
      dropped = self.answer.drop if self.answer is not None else ""
      self.gap_why = dropped or ("answer late" if eof_ns else "frame not handed over early")
    if self.free.gap:
      self.gap = self.free.gap
    elif self.gap:
      self.changed = True   # it ended: each one gets its own message

  def report(self, frame_id: int, early) -> None:
    """After modeld has published: tell the driver, and log."""
    if self.dead:
      return
    if self.failed is not None:
      self.stop(f"the choice failed ({type(self.failed).__name__})", self.failed)
      return
    try:
      start = time.monotonic()
      self.longest_wait, self.longest_asleep = max(self.longest_wait, self.waited), max(self.longest_asleep, self.asleep)
      self.latest_awake = max(self.latest_awake, self.awake)
      if self.loss.step(self.choice, self.now_ns * 1e-9):
        J.tell_lost(self.drives)
      if self.drives and (self.changed or self.choice.big and self.frames % MARK_EVERY == 0):
        J.tell_drives(self.choice.big)
      if self.changed or self.frames % LOG_EVERY == 0:
        self.log(frame_id, early)
      if self.choice.gave_up != self.told_reason:
        self.tell_gave_up()
      self.frames += 1
      took = self.waited + time.monotonic() - start
      self.longest = max(self.longest, took)
      if took > SLOW_S:
        self.slow.append(self.frames)
      if self.drives and self.waited > CHOOSE_S:
        self.late.append(self.frames)
      if self.awake > WAIT_LATE_S:
        self.overran.append(self.frames)
      if self.waits and too_often(self.overran):
        self.waits = False
        cloudlog.error(f"jetlink switch: the wait for the answer ended over {WAIT_LATE_S * 1e3:.0f} ms after the camera too often, " +
                       "no more waiting in this drive")
      if too_often(self.slow) or too_often(self.late):
        self.choice.gave_up = TOO_SLOW
      if self.choice.gave_up not in ("", GAVE_UP) and not self.choice.big and not self.choice.fading:   # not before: the end may not be a jump
        self.stop(f"{self.choice.gave_up}. Of the last frames {len(self.slow)} took over {SLOW_S * 1e3:.0f} ms, " +
                  f"{len(self.late)} over {CHOOSE_S * 1e3:.0f} ms before modelV2")
    except Exception as e:
      self.stop(f"the report failed ({type(e).__name__})", e)

  def tell_gave_up(self) -> None:
    self.told_reason = why = self.choice.gave_up
    if why == GAVE_UP:
      cloudlog.warning(f"jetlink switch: {why}. {GIVE_UP} changes to the small model in {GIVE_UP_FRAMES * DT_MDL / 60:.0f} min are the limit. " +
                       "The small model drives " + (f"for at least {RETRY_FRAMES * DT_MDL / 60:.0f} min" if self.choice.retries < RETRIES else
                                                    "for the rest of the drive"))
    elif not why:
      cloudlog.warning(f"jetlink switch: the big model tries again, {self.choice.retries} of {RETRIES}")
    if self.drives:
      J.tell_refused(why)

  def no_more_frames(self) -> None:
    """tap.py sends none for the rest of the drive, so no answer comes any more."""
    self.choice.gave_up = NO_FRAMES

  def stop(self, why: str, error: Exception | None = None) -> None:
    self.dead = True
    def lost():
      # it drove and its loss was not told yet; or it was to drive and never did
      if self.loss.open or self.drives and self.loss.told[False] == -math.inf:
        self.loss.open = False
        J.tell_lost(self.drives)
    for what, do in (("log", lambda: cloudlog.error(f"jetlink switch: {why}, no more of it in this drive. The small model drives", exc_info=error)),
                     ("JL mark", lambda: self.drives and J.tell_drives(False)),
                     ("reason in the settings", lambda: self.drives and J.tell_refused(why.split(".")[0])),
                     ("sign and the tone", lost)):   # one that fails must not take the next one with it
      try:
        do()
      except Exception:
        try:
          cloudlog.exception(f"jetlink switch: the driver cannot be told by the {what}")
        except Exception:
          pass   # the log itself is broken, and modeld must live. customReserved8 stops too, which the log shows

  def log(self, frame_id: int, early) -> None:
    c, a = self.choice, self.answer
    msg = log.Event.new_message()   # field by field, as in tap.py: modeld has the garbage collector off
    msg.valid, msg.logMonoTime = True, time.monotonic_ns()
    s = msg.init(SERVICE)
    s.frameId, s.big, s.reason, s.changes = frame_id, c.big, c.reason, c.changes
    s.drives, s.drove, s.held = self.drives, self.drove, c.held
    s.droveWithoutPause, s.gapFrames, s.gapOpen, s.gapReason = self.freely, self.gap, self.free.gap > 0, self.gap_why if self.gap else ""
    s.curvature, s.acceleration, s.shouldStop = c.out
    s.smallCurvature, s.smallAcceleration, s.smallShouldStop = self.small
    s.answerAge, s.newAnswer, s.reused, s.heldByAge = -1000, c.new, sum(c.held_by_age), c.held_by_age
    if a is not None:
      s.practice = a.practice if c.practice else ""
      s.answerAge = max(-1000, min(frame_id - a.frame_id, 1_000_000))
      s.bigCurvature, s.bigAcceleration, s.bigShouldStop = a.curvature, a.acceleration, a.stop
    s.jumpLatAccel, s.fadedLatAccel, s.jumpAccel, s.fadedAccel = c.jump
    s.pathLatAccel = self.path
    s.sinceGoodMs, s.switchMs = c.since_good_ms, self.longest * 1e3
    s.waitMs, s.answerWaitMs, s.waitEndMs, s.waits = self.longest_wait * 1e3, self.longest_asleep * 1e3, self.latest_awake * 1e3, self.waits
    if early is not None:
      s.submitMs, s.warpMs, s.handedMs, s.earlyMissed = *(x * 1e3 for x in early.ages), early.missed
      s.earlyStopped = early.dead
    self.pub.send(msg.to_bytes())
    if not self.free.gap:
      self.gap = 0
    self.longest = self.longest_wait = self.longest_asleep = self.latest_awake = 0.0


class Practice:
  """jetlink_shadowd's side, only in a dry run: about once a minute one fault, in turn, so the driver never has to touch the cable. The answer that a fault
  starts with, or right after, carries its name."""
  EVERY_S = 60.0
  READY = HISTORY + GOOD_FRAMES + 20   # frames of history: the big model would drive

  def __init__(self):
    self.next, self.turn, self.until = time.monotonic() + self.EVERY_S, 0, None

  def apply(self, r) -> bool:
    """Puts the fault into this customReserved15. False: hold it back."""
    now = time.monotonic()
    if self.until is not None:
      if now < self.until:
        return False
      self.until = None
    if now < self.next or r.history < self.READY or r.dropReason:
      return True
    name, held = FAULTS[self.turn % len(FAULTS)]
    self.next, self.turn, r.practice = now + self.EVERY_S, self.turn + 1, name
    if held:
      self.until = now + held + DT_MDL / 2   # this one is still good; the next ones are missing
    elif name == "not finite":
      r.bigCurvature = r.bigAcceleration = float("nan")
    else:
      r.bigCurvature, r.bigAcceleration = 1.0, 20.0
    cloudlog.warning(f"jetlink switch test: practice fault: {name}")
    return True
