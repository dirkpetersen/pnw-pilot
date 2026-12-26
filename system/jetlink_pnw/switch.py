"""jlswitch2pnw: which model WOULD drive, the big one (Jetlink) or the small one. DRY RUN: modeld has already published the small model's
values when this runs, and nothing goes back to modeld. Only customReserved8, a log, comes out of it. docs/pnw/JLSWITCH2PNW.md"""
import math
import time
from collections import deque
from typing import NamedTuple

from openpilot.cereal import log, messaging
from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.drive_helpers import MAX_CURVATURE
from openpilot.system.jetlink_pnw import adapter as J, tap

SERVICE, ANSWERS = "customReserved8", "customReserved15"
MAX_AGE = 1             # frames: the answer for this camera frame or for the one before it
MAX_AGE_NS = 100_000_000   # and it was made less than this ago: frame numbers can come back when camerad starts again
HISTORY = 100           # frames the big model must have seen without a reset
GOOD_FRAMES = 40        # new good answers before it may (again) drive, 2 s
HELD_COSTS = 2          # a frame without a new answer takes this many of them off again: with one in two missing the big model never drives, and
                        # one that drives is out after 4 s of that; one in three keeps it as it is
GIVE_UP, GIVE_UP_FRAMES = 5, 6000   # so many real changes back to the small model within 5 min: small for the rest of the drive
# garbage only. A real emergency stop must stay inside: refused, the change to the small model could let go of the brake
MAX_LAT_ACCEL, MIN_ACCEL, MAX_ACCEL = 6.0, -10.0, 3.0   # m/s2
FADE_S = 0.5            # the curvature's difference goes to zero in this time, or longer when this lateral jerk would be passed
FADE_JERK = 3.0         # m/s3, for the acceleration too, and there only upwards: more braking is never faded
LOG_EVERY = 4           # frames, 5 Hz
SLOW_S, SLOW_MAX = 0.002, 20   # the choice took longer than this so often: no more of it in this drive
# the driver is told about a loss (Loss): the sign on the screen and one tone
LOST_FRAMES = 10            # more than 0.5 s in all without a usable answer. A gap of one frame changes to the small model too, for 2 s, but is only logged
OUT_S = 6.0                 # or the big model is out for this long, whatever the reason: then it is lost
TELL_S, TELL_PRACTICE_S = 30.0, 300.0   # not more often

PRACTICE_SLACK_S = 0.2   # the answers must be back so long after the planned end of a practice fault, else it is a real one
FAULTS = (("held back 0.1 s", 0.1), ("held back 0.5 s", 0.5), ("held back 3 s", 3.0), ("not finite", 0.0), ("out of limits", 0.0))   # name, seconds

TOO_MANY_OLD = "too many frames without a new answer"
COMING_BACK, GAVE_UP = "good again, not long enough yet", "gave up: too many changes in this drive"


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


def in_time(a: Answer, now_ns: int) -> bool:
  return 0 <= now_ns - a.made_ns < MAX_AGE_NS


def refuse(a: Answer | None, frame_id: int, now_ns: int, v_ego: float) -> str:
  """Why this answer may not be used for this frame, or an empty string."""
  if a is None:
    return "no answer yet"
  if a.drop:
    return a.drop
  if not 0 <= frame_id - a.frame_id <= MAX_AGE or not in_time(a, now_ns):
    return "no answer in time"
  if not (math.isfinite(a.curvature) and math.isfinite(a.acceleration)):
    return "not finite"
  if not (abs(a.curvature) <= MAX_CURVATURE and abs(a.curvature) * v_ego ** 2 <= MAX_LAT_ACCEL and MIN_ACCEL <= a.acceleration <= MAX_ACCEL):
    return "out of limits"
  if a.history < HISTORY:
    return "its history is not full"
  return ""


def toward_zero(x: float, step: float) -> float:
  return math.copysign(max(abs(x) - step, 0.0), x)


class Choice:
  """The rules, frame by frame. No I/O and no clock."""
  def __init__(self):
    self.big = False
    self.reason = "no answer yet"
    self.good = 0             # new good answers, 0 after a bad one, at most GOOD_FRAMES
    self.good_ns = 0          # when the last one came
    self.seen: tuple[int, int] | None = None   # frame and time of the last answer
    self.new = False          # this frame has a new answer
    self.reused = 0           # frames that the big model drove on an old one
    self.missing = True       # no usable answer at this frame
    self.practice_until = 0   # ns: until then what is missing is a practice fault
    self.practice = False     # it is one now
    self.uncounted = False    # the change to the small model was a practice fault: count it when the answers do not come back
    self.frame = 0
    self.falls: deque[int] = deque()
    self.changes = 0          # real ones, big to small
    self.gave_up = False
    self.out: tuple[float, float, bool] | None = None   # curvature, acceleration, shouldStop
    self.offset = self.rate = 0.0   # of the curvature: what is left of the difference, and what goes per second
    self.rising = False       # the acceleration still comes up to its source
    self.jump = (0.0, 0.0, 0.0, 0.0)   # at a change: lateral without and with the fade, acceleration without and with it
    self.since_good_ms = 0.0

  def step(self, a: Answer | None, frame_id: int, now_ns: int, v_ego: float, small: tuple[float, float, bool]) -> bool:
    """One frame. True when the source or the reason changed."""
    self.frame += 1
    before = self.big, self.reason
    self.new = a is not None and (a.frame_id, a.made_ns) != self.seen
    marked = False
    if self.new:
      self.seen = a.frame_id, a.made_ns
      marked = a.practice != "" and in_time(a, now_ns)   # a mark with a wrong time could hide a real loss for ever
      held = dict(FAULTS).get(a.practice, 0.0) if marked else 0.0   # 0: the fault is this one answer
      self.practice_until = a.made_ns + int((held + PRACTICE_SLACK_S) * 1e9) if held else now_ns
    self.practice = marked or now_ns < self.practice_until   # the one rule for what is practice, also for Loss and the log
    why = refuse(a, frame_id, now_ns, v_ego)
    self.missing = bool(why)
    if why:
      self.good = 0
    elif self.new:
      self.good, self.good_ns = min(self.good + 1, GOOD_FRAMES), now_ns
    else:
      self.good = max(0, self.good - HELD_COSTS)
    if self.gave_up:
      why = GAVE_UP
    elif not why and self.good < (1 if self.big else GOOD_FRAMES):
      why = TOO_MANY_OLD if self.big else COMING_BACK
    self.big, self.reason = not why, why
    self.reused += self.big and not self.new
    self.jump, self.since_good_ms = (0.0, 0.0, 0.0, 0.0), 0.0
    source = (a.curvature, a.acceleration, a.stop) if self.big else small
    changed = self.big != before[0]
    if changed and not self.big:
      self.since_good_ms = (now_ns - self.good_ns) * 1e-6
      self.uncounted = self.practice
      if not self.practice:
        self.count()
    elif self.uncounted and not self.missing:
      self.uncounted = False
    elif self.uncounted and now_ns > self.practice_until + PRACTICE_SLACK_S * 1e9:   # the fault is over and the answers are not back
      self.uncounted = False
      self.count()
    last = self.out if self.out is not None else source
    self.out = self.fade(source, last, changed, max(1.0, v_ego) ** 2)
    if changed:
      v2 = v_ego ** 2
      self.jump = ((source[0] - last[0]) * v2, (self.out[0] - last[0]) * v2, source[1] - last[1], self.out[1] - last[1])
    return (self.big, self.reason) != before

  def count(self) -> None:
    """A real change to the small model."""
    self.changes += 1
    self.falls.append(self.frame)
    while self.frame - self.falls[0] > GIVE_UP_FRAMES:
      self.falls.popleft()
    self.gave_up = self.gave_up or len(self.falls) >= GIVE_UP

  def fade(self, source, last, changed: bool, v2: float) -> tuple[float, float, bool]:
    curvature, acceleration, stop = source
    if changed:
      self.offset, self.rising = last[0] - curvature, True
      self.rate = abs(self.offset) / FADE_S
    self.offset = toward_zero(self.offset, min(self.rate, FADE_JERK / v2) * DT_MDL)
    if self.rising:
      # never over the source, so braking and a stop are never late
      limited = min(acceleration, last[1] + FADE_JERK * DT_MDL)
      self.rising, acceleration = limited < acceleration, limited
    return curvature + self.offset, acceleration, stop


class Loss:
  """Which changes to the small model the driver is told about, by the sign and the tone. No I/O and no clock."""
  def __init__(self):
    self.open = False      # the big model drove, and its loss is not told yet
    self.out = False       # it drove, and it is out now
    self.practice = False  # that began with a practice fault, and that is still all it is
    self.missing = 0       # frames without a usable answer in this outage; good ones between them do not take any away
    self.real = 0          # those outside the time of a practice fault
    self.real_since: float | None = None   # when the outage was first outside of it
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
    self.missing += choice.missing
    self.real += choice.missing and not choice.practice
    if self.real_since is None and not choice.practice:
      self.real_since = now_s
    lost = self.real > LOST_FRAMES or choice.gave_up or (self.real_since is not None and now_s - self.real_since > OUT_S)
    if self.practice and lost:
      self.practice, self.open = False, True   # told again, if it was told as practice
    lost |= self.practice and self.missing > LOST_FRAMES
    if not self.open or not lost or now_s - self.told[self.practice] < (TELL_PRACTICE_S if self.practice else TELL_S):
      return False   # too soon after the last one: told later, if it is still lost then
    self.open, self.told[self.practice] = False, now_s
    return True


class SwitchTest:
  """modeld's side: read the newest answer, run Choice, log it. Never raises, never waits."""
  def __init__(self):
    for service in (SERVICE, ANSWERS):
      tap.reserve_queue(service)
    self.sock = messaging.sub_sock(ANSWERS, conflate=True)
    self.pub = messaging.pub_sock(SERVICE)
    self.choice, self.loss = Choice(), Loss()
    self.answer: Answer | None = None
    self.frames = self.slow = 0
    self.took = self.longest = 0.0
    self.now_ns = 0           # when modeld published this frame
    self.dead = False

  def take(self) -> bytes | None:
    """The newest answer that is there now. At the moment modeld publishes: one that comes later is late."""
    if self.dead:
      return None
    try:
      start = time.monotonic()
      dat = self.sock.receive(non_blocking=True)
      self.now_ns = time.monotonic_ns()   # the one clock of the choice: the late copy comes between here and look()
      self.took = time.monotonic() - start
      return dat
    except Exception:
      return self.stop("the answers cannot be read")

  def look(self, dat: bytes | None, frame_id: int, v_ego: float, action, early) -> None:
    if self.dead:
      return
    try:
      start = time.monotonic()
      if dat is not None:
        event = messaging.log_from_bytes(dat)
        r = event.customReserved15
        self.answer = Answer(r.frameId, event.logMonoTime, r.dropReason, r.history, r.practice, r.bigCurvature, r.bigAcceleration, r.bigShouldStop)
      small = float(action.desiredCurvature), float(action.desiredAcceleration), bool(action.shouldStop)
      gave_up = self.choice.gave_up
      changed = self.choice.step(self.answer, frame_id, self.now_ns, float(v_ego), small)
      if self.choice.gave_up and not gave_up:
        cloudlog.warning(f"jetlink switch test: {GIVE_UP} changes to the small model in {GIVE_UP_FRAMES * DT_MDL / 60:.0f} min, " +
                         "small for the rest of the drive")
      if self.loss.step(self.choice, self.now_ns * 1e-9):
        J.tell_lost(drove=False)
      if changed or self.frames % LOG_EVERY == 0:
        self.log(frame_id, small, early)
      self.frames += 1
      took = self.took + time.monotonic() - start
      self.longest = max(self.longest, took)
      self.slow += took > SLOW_S
      if self.slow >= SLOW_MAX:
        self.stop(f"{self.slow} frames took over {SLOW_S * 1e3:.0f} ms", error=False)
    except Exception:
      self.stop("the choice failed")

  def stop(self, why: str, error: bool = True) -> None:
    self.dead = True
    try:
      (cloudlog.exception if error else cloudlog.error)(f"jetlink switch test: {why}, no more of it in this drive. The small model drives, as always")
    except Exception:
      pass   # the log itself is broken, and modeld must live. customReserved8 stops too, which the log shows
    if not self.loss.open:
      return
    self.loss.open = False   # it drove, or its loss was not told yet
    try:
      J.tell_lost(drove=False)
    except Exception:
      try:
        cloudlog.exception("jetlink switch test: the driver cannot be told that the big model is lost, no sign and no tone")
      except Exception:
        pass   # both are broken, see above

  def log(self, frame_id: int, small, early) -> None:
    c, a = self.choice, self.answer
    msg = log.Event.new_message()   # field by field, as in tap.py: modeld has the garbage collector off
    msg.valid, msg.logMonoTime = True, time.monotonic_ns()
    s = msg.init(SERVICE)
    s.frameId, s.big, s.reason, s.changes = frame_id, c.big, c.reason, c.changes
    s.curvature, s.acceleration, s.shouldStop = c.out
    s.smallCurvature, s.smallAcceleration, s.smallShouldStop = small
    s.answerAge, s.newAnswer, s.reused = -1000, c.new, c.reused
    if a is not None:
      s.practice = a.practice if c.practice else ""
      s.answerAge = max(-1000, min(frame_id - a.frame_id, 1_000_000))
      s.bigCurvature, s.bigAcceleration, s.bigShouldStop = a.curvature, a.acceleration, a.stop
    s.jumpLatAccel, s.fadedLatAccel, s.jumpAccel, s.fadedAccel = c.jump
    s.sinceGoodMs, s.switchMs = c.since_good_ms, self.longest * 1e3
    if early is not None:
      s.submitMs, s.warpMs, s.handedMs, s.earlyMissed = *(x * 1e3 for x in early.ages), early.missed
      s.earlyStopped = early.dead
    self.pub.send(msg.to_bytes())
    self.longest = 0.0


class Practice:
  """jetlink_shadowd's side: about once a minute one fault, in turn, so the driver never has to touch the cable. The answer that a fault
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
