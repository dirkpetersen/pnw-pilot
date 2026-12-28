"""jlswitch2pnw: which model drives, the big one (Jetlink) or the small one. ModeldSwitch.choose() writes the result into modelV2, the only
place that does, says so in customReserved6, and logs it in customReserved8. docs/pnw/JLSWITCH2PNW.md"""
import math
import time
from collections import deque
from collections.abc import Sequence
from typing import NamedTuple

from opendbc.car.interfaces import ACCEL_MIN
from openpilot.cereal import log, messaging
from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.drive_helpers import MAX_CURVATURE
from openpilot.system.jetlink_pnw import adapter as J, tap
from openpilot.system.jetlink_pnw.adapter import GAVE_UP, LATE, NOT_FULL, OLD_FRAME, SLOW_FAR, TOO_FAR, TOO_MANY_HELD

SERVICE, ANSWERS = "customReserved8", "customReserved7"
SOURCE = "customReserved6"   # jlball2pnw: for the confidence ball and Set Speed Assist
# Jetlink's rules for an answer that is late (jetlink_repo/jetlink/openpilot/model_state.py, HOLD_FRAME to PROVING_FRAMES and _note_hold())
WAIT_UNTIL_S = 0.046    # wait for the big model until this after the camera's end of frame. The small model's answer is there already
WAIT_STEP_S = 0.0005    # asleep in between: dmonitoringmodeld needs this core too
MAX_AGE_NS = 100_000_000   # the camera's end of the answer's frame was less than this ago, 50 ms more for each frame that it is held
HOLDS = 4               # the answer to a frame at most so many before this one may be used again, inside the rails around the small model's
                        # values of now
HOLDS_MAX, HOLDS_FRAMES = 80, 200   # more of them in 10 s are a loss. Jetlink: 20. On 2026-12-26 it was 40, and 20 to 36 % of the frames before the
                        # losses held one, always one frame old. Each counts by its age, so 80 single ones pass, and 4 frames in a row
                        # with no answer at all only 8 times. This only says that the link is poor: each held answer has to be inside the rails
                        # around the small model of now
PROVING_FRAMES, PROVING_HOLDS = 20, 2   # and in the first frames after a change one that is over 2 frames old is a loss. Jetlink: none is allowed
WAIT_LATE_S, WAIT_LATE_MAX = 0.047, 5   # a wait that ended after this, more often than this in a minute: no more waiting in this drive
HISTORY = 100           # frames the big model must have seen without a reset
GOOD_FRAMES = 40        # good answers, each in time for its own frame, before it may (again) drive, 2 s
AGREE_FRAMES = 20       # the same, 1 s, when it went only because the two were too far apart, or with a turn signal, and the link was good all the time
LATE_COST, LATE_ROW = 4, 3   # one that is late or missing takes so many off that count, so many in a row all. 10 % late: about 4 s, 18 %: 20 s
GIVE_UP, GIVE_UP_FRAMES = 5, 6000   # so many real changes back to the small model within 5 min: small for RETRY_FRAMES
RETRY_FRAMES, RETRIES = 12000, 2    # after 10 min it may try again, so often in a drive (owner, 2026-12-25)
TURN_LAT, TURN_CURVATURE = 1.0, 0.01   # but not in a turn: the small model's curvature x v^2 in m/s2, or a radius under 100 m
# garbage only. A real emergency stop must stay inside: refused, the change to the small model could let go of the brake
MAX_LAT_ACCEL, MIN_ACCEL, MAX_ACCEL = 6.0, -10.0, 3.0   # m/s2
FADE_S = 0.5            # at a change, from the values of the one model to those of the other in this time, or longer when this jerk would be passed
FADE_JERK = 3.0         # m/s3, for the acceleration too, which also goes up no faster than this until it is there. No braking of the small model is held back
# The rails: how far the big model may go from the small model's value for the same frame. One frame's values, m/s2
RAIL_LAT = 0.5          # lateral, curvature x v^2, to both sides. A lane change needs about 1, so a wrong answer is felt and can be corrected by hand.
                        # Not cut: the car steers with the action and with the path, which must fit together. Outside, the small model drives at once
RAIL_LAT_SLOW = 1.0     # the same up to SLOW_V, then it falls to RAIL_LAT at FAST_V. side_limit(). In 52 slow curves that the driver steered, where the two
SLOW_V, FAST_V = 9.0, 11.2   # m/s, 20 and 25 mph. were 0.5 to 1.0 apart, the big one was nearer to him in 48 (2026-12-28, docs/pnw/JLSWITCH2PNW.md)
RAIL_SPEED = 5.0        # m/s: under this the room is as at this speed (0.02 1/m); by v^2 alone there would be no rail at a stop
RAIL_GAS = 0.3          # more acceleration than the small model: a wrong "go" is a slow creep
MERGE_GAS = 1.0         # it may want so much more and drive on, cut at RAIL_GAS, while the small model itself does not slow down. On-ramps, 2026-12-27: 0.36 to
                        # 0.43. Farther, or when the small model slows: FAR_FRAMES as on RAIL_BRAKE. And it never takes over so
RAIL_BRAKE = 1.5        # harder braking than the small model, and never under ACCEL_MIN: a wrong stop is firm, not an emergency stop
SMALL_BRAKES = -1.0     # when the small model brakes harder than this, or stops: the harder of the two wins. Under RAIL_SPEED: when it brakes at all
STOP_SPEED = 2.0        # m/s: over this only the small model's shouldStop counts. It opens the way to -2 m/s2 past the rail
# The start from a standstill: the small model alone decides it, as without the computer. On 2026-12-26 Impala did not start at any of 4 stops: its
# acceleration was 0.05 to 0.3 under the small model's, against the same limit for "stop"
STANDSTILL = 0.05       # m/s: only a truck that stands can start. While it moves a "stop" of the big model is a stop
START_FRAMES = 5        # so many new answers say "stop" and do not brake while the truck stands and the small model says "go": now acceleration and
                        # shouldStop are the small model's, until the big one wants START_GO, or over STOP_SPEED. Then FADE_S to its own
START_GO_FRAMES = 3     # so many "go" of the big one in a row begin that count again, or end a start. Fewer are a flicker at its limit: StopHold needs 2
                        # to release the stop
START_GO = 0.1          # m/s2: the limit of should_stop() in drive_helpers.py
START_BRAKE = -0.3      # m/s2: a big model that wants this, before or after the smoothing (which hides a sudden braking for 0.1 to 0.3 s), brakes and
                        # is obeyed at once. At rest its bias was never under -0.29 before the smoothing (2812 frames), never under -0.26 after it
START_WAIT_FRAMES = 20  # 1 s without braking before a new start, when its braking has ended the last one: no start and brake again and again
SIGNAL_FRAMES = 400     # a turn signal or lane change excuses "too far" for 20 s of driving at RAIL_SPEED or faster. Then it is a forgotten one
FAR_FRAMES = 20         # on RAIL_BRAKE, or on RAIL_GAS but for MERGE_GAS, longer than 1 s: one of the two is wrong. The small one
                        # drives, and the driver is told. Not under RAIL_SPEED: near a stop the two often differ, and there the rail
                        # is enough. But the big model never takes over while a rail holds it
FULL_FRAMES = 36        # good frames of the small model after a bad one until its history is full (selfdrive/modeld/helpers.py, SETTLE_FRAMES)
PATH_POINTS = 10        # of orientationRate, to 0.79 s. The Ford steering (lateral_angle_pnw.py) reads it at most 0.3 s ahead, and logs 0.7
# From the big model comes only what has a rail: the action and these points. All the rest of modelV2 stays the small model's (docs/pnw/JLSWITCH2PNW.md)
LOG_EVERY = 4           # frames, 5 Hz
MINUTE = 1200           # frames
SLOW_S, SLOW_MAX = 0.002, 20   # the choice with its report took longer than this so often in a minute: no more of it in this drive
CHOOSE_S, CHOOSE_MAX = 0.001, 5   # the choice before modelV2, without wait(). More frames over 1 ms than this in a minute, and the
                        # big model does not drive any more. It counts from modeld's start, so a comma that is too slow refuses before it ever drives
MARK_EVERY = 20         # frames: DRIVES is written again once a second. adapter.DRIVES_S allows half a second more
# the driver is told about a loss (Loss): the sign on the screen and one tone
LOST_FRAMES = 10            # more than 0.5 s in all without a usable answer. A shorter gap changes to the small model too, for 2 s, but is only logged
OUT_S = 6.0                 # or the big model is out for this long in all, whatever the reason: then it is lost
TELL_S = 30.0               # not more often

REFUSED_FRAMES = 200        # refused for longer than 10 s: the mark, the settings row and the log say why

ENDED = "gave up: "      # each reason that starts so is a refusal: the big model does not drive any more, or not for RETRY_FRAMES
WRONG_FRAME = "answer to a frame that modeld does not have"
NOT_YET, COMING_BACK = "no answer yet", "good again, not long enough yet"
LANE_CHANGE, TOO_SLOW = "turn signal, lane change, or a measurement in Park", ENDED + "the choice takes too long"
NO_RAW = "the big model drives without bigAccelerationRaw, so the small model never starts the car from a standstill"
START = "start by the small model"   # the one reason while the big model drives: it only steers now
NO_FRAMES = ENDED + "the big model gets no more frames"
NO_EARLY = ENDED + "the big model gets its frames too late"
NO_WAIT = ENDED + "the wait for the answers ends too late"
NOT_WHOLE = "its path is not whole"
NO_SPEED = "the speed is not known"
SMALL_BAD, SMALL_NEW = "the small model's frame is bad", "the small model's history is not full"


# What a model wants at a frame, "values" from here on: curvature, acceleration, shouldStop, and near_rate(), which is empty in a test of Choice alone
Values = tuple


class Answer(NamedTuple):
  """One customReserved15."""
  frame_id: int
  made_ns: int
  drop: str
  history: int
  curvature: float
  acceleration: float
  stop: bool
  eof_ns: int   # the camera's end of its frame
  path: float = 0.0   # path_difference() to the small model's frame before, when it is the answer to that one
  rates: Sequence[float] = ()   # near_rate()
  confidence: float = math.nan   # of the big model in itself. Nothing here chooses by it
  raw: float = math.nan   # the acceleration before modeld's smoothing. NaN: not known
  path_end: float = math.nan   # m, only told to plannerd (stopnear2pnw)


def in_time(a: Answer, frame_id: int, now_ns: int) -> bool:
  """By the clock. After a restart of camerad the same frame number is another picture."""
  return a.eof_ns <= a.made_ns <= now_ns < a.eof_ns + MAX_AGE_NS + min(max(frame_id - a.frame_id, 0), HOLDS) * DT_MDL * 1e9


def refuse(a: Answer | None, frame_id: int, late: bool, v_ego: float) -> str:
  """Why this answer may not be used, or an empty string."""
  if a is None:
    return NOT_YET
  if a.drop:
    return a.drop
  if a.frame_id > frame_id:
    return WRONG_FRAME
  if late:
    return LATE
  if frame_id - a.frame_id > HOLDS:
    return OLD_FRAME
  return unfit(a, v_ego)


def unfit(a: Answer, v_ego: float) -> str:
  """refuse() without the time."""
  if a.drop:
    return a.drop
  if not (math.isfinite(a.curvature) and math.isfinite(a.acceleration)):
    return "not finite"
  if not (abs(a.curvature) <= MAX_CURVATURE and abs(a.curvature) * v_ego ** 2 <= MAX_LAT_ACCEL and MIN_ACCEL <= a.acceleration <= MAX_ACCEL):
    return "out of limits"
  if a.history < HISTORY:
    return NOT_FULL
  return ""


def rails(big: Values, small: Values, v_ego: float, path: float = 0.0) -> tuple[Values, str]:
  """The big model's values with its acceleration inside the rails, and which rail it is on or outside of.
  path: path_difference()."""
  room = lateral_room(v_ego)
  hardest = min(small[1], max(small[1] - RAIL_BRAKE, ACCEL_MIN))
  acceleration = min(max(big[1], hardest), small[1] + RAIL_GAS)
  outside = not (abs(big[0] - small[0]) <= room and path <= side_limit(v_ego))
  held = " and ".join(name for name, rail in (("lateral", outside), ("acceleration", acceleration != big[1])) if rail)
  if small[1] < (SMALL_BRAKES if v_ego >= RAIL_SPEED else 0.0) or small[2]:
    acceleration = min(acceleration, small[1])
  return (big[0], acceleration, small[2] or big[2] and v_ego <= STOP_SPEED, *big[3:]), held


def far_reason(v_ego: float, signal: bool) -> str:
  """The reason for an answer on a rail, by the speed and the turn signal of its own frame."""
  return LANE_CHANGE if signal else SLOW_FAR if v_ego < RAIL_SPEED else TOO_FAR


def near_rate(model_v2) -> list[float]:
  z = model_v2.orientationRate.z
  return [z[i] for i in range(PATH_POINTS)]   # pycapnp lists have no slices


def path_difference(big: Sequence[float], small: Sequence[float], v_ego: float) -> float:
  """m/s2: how far the two paths are apart to the side in the part that the car steers with. At RAIL_SPEED under it, like the action."""
  return max(abs(a - b) for a, b in zip(big, small, strict=True)) * max(RAIL_SPEED, v_ego) if math.isfinite(v_ego) else math.inf


def side_limit(v_ego: float) -> float:
  """m/s2: the rail to the side, for the action, the path and the fade. NaN for a speed that is not known, and nothing is inside that."""
  return RAIL_LAT + (RAIL_LAT_SLOW - RAIL_LAT) * min(max((FAST_V - v_ego) / (FAST_V - SLOW_V), 0.0), 1.0)


def lateral_room(v_ego: float) -> float:
  return side_limit(v_ego) / max(RAIL_SPEED, v_ego) ** 2 if math.isfinite(v_ego) else 0.0


def to_the_rail(values: Values, small: Values, v_ego: float) -> Values:
  """The 11 values to the side, the curvature and near_rate(), not farther from the small model's than side_limit()."""
  room = lateral_room(v_ego)
  turn = room * max(RAIL_SPEED, v_ego)   # near_rate() is curvature x speed
  return (min(max(values[0], small[0] - room), small[0] + room), *values[1:3],
          *(min(max(x, s - turn), s + turn) for x, s in zip(values[3:], small[3:], strict=True)))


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
    self.reason = NOT_YET
    self.good = 0             # good answers, 0 after a loss, at most GOOD_FRAMES
    self.need = GOOD_FRAMES   # so many before it drives (again), or AGREE_FRAMES
    self.late = 0             # frames in a row whose answer was late or missing
    self.good_ns = 0          # when the last one came
    self.gap = 0              # frames in a row without an answer to it in time
    self.drives = 0           # frames in a row that the big model drove
    self.holds: deque[int] = deque(maxlen=HOLDS_FRAMES)   # by frame since it drives: the age of its answer in frames
    self.held_by_age = [0] * HOLDS   # count: frames that used an answer to the frame 1, 2, 3 or 4 before
    self.pending = False      # nobody waited for the answer to this frame, and it is not here yet
    self.asked: tuple = (-1, 0, 0.0, None)   # the frame before: its number, the camera's end of it in ns when the big model got it early, speed, small
    self.asked_signal = False # and if a turn signal excused it
    self.signals = 0          # frames at RAIL_SPEED or faster with this turn signal
    self.far_why = TOO_FAR    # far_reason() of the answer that `held` comes from
    self.gas_cut = False      # the big model drives and wants more than RAIL_GAS
    self.seen: Answer | None = None   # the last answer
    self.new = False          # the answer to this frame is there
    self.missing = True       # no usable answer at this frame
    self.held = ""            # the rails that held the big model's values at this frame
    self.path = math.nan      # path_difference() that `held` comes from; NaN: nothing was compared
    self.far = 0              # frames in a row on a rail, at RAIL_SPEED or faster
    self.excused = False      # a turn signal was on in one of them
    self.frame = 0
    self.falls: deque[int] = deque()
    self.changes = 0          # real ones, big to small
    self.gave_up = ""         # why
    self.gave_up_at = self.retries = 0   # frame; how often it tried again
    self.again = False        # it tries again now, and may not come back in a turn
    self.parked: bool | None = False   # None: not known
    self.was_parked = False   # when it was known last
    self.source: Values | None = None   # of the model that drives, inside the rails
    self.out: Values = (0.0, 0.0, False)   # the same after the fade
    self.left = 0.0, 0.0      # the part of the model that drove before in it: to the side, acceleration
    self.old: Values | None = None      # its values, when it has no usable ones of this frame
    self.old_now: Values | None = None  # its values at the last frame
    self.capped = False       # the acceleration is still under the source, so that it does not go up too fast
    # these three count only new answers, each once and in order, while the big model drives, and are 0 while it does not
    self.go = 0               # standing, the small model says "go", the big one "stop" without braking, in time
    self.big_go = 0           # in a row, the big one says "go", in a start: and wants START_GO, because over 0.3 m/s it never says "stop"
    self.counted = -1         # the frame of the last answer that start() has seen
    self.start_wait = 0       # START_WAIT_FRAMES that are left: every answer without braking takes one away, so it always ends
    self.starting = False     # the acceleration is the small model's
    self.start_part = 0.0     # its part in it, 1 while `starting`, then it fades
    self.stale = False        # the small model was out during a fade: it starts new when that is back
    self.jump = (0.0, 0.0, 0.0, 0.0)   # at a change: lateral without and with the fade, acceleration without and with it
    self.since_good_ms = 0.0

  def step(self, a: Answer | None, frame_id: int, now_ns: int, v_ego: float, small: Values | None, blocked: bool = False,
           full: bool = True, eof_ns: int = 0, path: float = 0.0, earlier: Sequence[Answer] = (), parked: bool | None = False, signal: bool = False) -> bool:
    """One frame. True when the source, the reason or the rail changed. small None: its frame is bad and modeld sends the last message again.
    full: the small model's history is. eof_ns: the camera's end of this frame, 0 when the big model did not get it early.
    path: path_difference() of the answer. earlier: the answers that came before it since the last frame, the oldest first.
    parked: Park and standing still. None: not known. blocked: only the small model may drive.
    signal: a turn signal is on, or in a lane change: there "too far" is no loss, the driver often steers himself."""
    ready = self.ready   # as ModeldSwitch.choose() saw it
    if self.was_parked and parked is False:   # a new drive. The other reasons to give up stay
      self.falls.clear()
      self.retries = 0
      if self.gave_up == GAVE_UP:   # it tries again now, after 2 good seconds and not in a turn. It is none of RETRIES
        self.gave_up, self.good, self.again = "", 0, True
    self.parked = parked
    if parked is not None:
      self.was_parked = parked
    self.frame += 1
    if signal:
      self.signals += v_ego >= RAIL_SPEED   # not at a red light
    elif not blocked:   # blocked: the signal is not known
      self.signals = 0
    signal = signal and self.signals <= SIGNAL_FRAMES
    before, before_path = (self.big, self.reason, self.held), self.path
    fresh = [x for x in (*earlier, a) if x is not None and (self.seen is None or (x.frame_id, x.made_ns) != (self.seen.frame_id, self.seen.made_ns))]
    self.late = 0 if self.new or any(map(self.came, fresh)) else self.late + 1   # the answer to the frame before
    if self.late:
      self.good = max(0, self.good - LATE_COST) if self.late < LATE_ROW else 0
    # all but the time of the answers: only then may a late one cost less than the whole way back
    sound = full and not blocked and all(self.sound(x, frame_id, now_ns, v_ego) for x in fresh)
    clean = sound and not any(x.frame_id != frame_id and self.held_before(x) for x in fresh)
    self.new = bool(fresh) and a.frame_id == frame_id
    proof, unfit_now, before_held, before_far = self.new and not a.drop, "", "", ""
    for x in fresh:
      unfit_now = unfit_now or self.unfit(x, v_ego)
      if x is a and self.new:
        continue   # below
      # nobody waits for a model that is not ready. The answer to the frame before counts when it came before the wait would have ended
      came, testable = self.came(x), self.testable(x, frame_id, now_ns)
      before_held, before_path = (self.held_before(x), x.path) if testable else ("", math.nan)
      before_far = far_reason(self.asked[2], self.asked_signal) if before_held else ""
      if came:   # the link is good, whatever the answer says
        self.pending = False
        proof |= not ready
        self.good, self.good_ns = min(self.good + 1, GOOD_FRAMES), now_ns   # and everything that is not `clean` sets it to 0 below
    # nobody waited for the answer to this frame, so it may still come; but not for a second one in a row
    unasked = not self.new and blocked and ready
    pending = unasked or not ready and not self.new and eof_ns > 0 and (proof or not (self.pending or self.gap))
    self.gap = 0 if proof or pending else self.gap + 1 + self.pending
    self.asked, self.asked_signal, self.pending = (frame_id, eof_ns, v_ego, small), signal, pending
    if fresh:
      self.seen = fresh[-1]
    # Right after a change PROVING_HOLDS are allowed (Jetlink: none): by then the fade has not ended and the rails are the same
    age = 0 if a is None else max(0, frame_id - a.frame_id)
    # While it drives not by `gap`, as Jetlink does: one stall makes many answers in a row late, each 1 or 2 frames old. HOLDS_MAX ends that
    late = (age > (HOLDS if self.drives >= PROVING_FRAMES else PROVING_HOLDS) if self.big else self.gap > 0) or \
           a is not None and not in_time(a, frame_id, now_ns)
    why, big, self.held, self.path = refuse(a, frame_id, late, v_ego), small, "", math.nan
    if why in ("", LATE):
      why = unfit_now or why
    if unasked and why in (LATE, OLD_FRAME):
      why = LANE_CHANGE   # nobody waited for it
    if small is None:
      why = SMALL_BAD   # there is nothing to put the rails around
    elif not math.isfinite(v_ego):
      why = NO_SPEED
    self.missing = why not in ("", LANE_CHANGE)
    if why == LATE and not self.big:   # on the way back the other reason counts. A turn signal does not hide a dead link
      if not full:
        why = SMALL_NEW
      elif before_held:
        why, self.held, self.path = before_far, before_held, before_path
    if not why and not self.big and not self.new:
      # against the small model's values of its own frame: those of now are other ones. No new answer: as before
      self.held, self.path = before_held if fresh else before[2], before_path
      before_far = before_far or self.far_why   # of its own frame
    elif not why:
      big, self.held = rails((a.curvature, a.acceleration, a.stop, *a.rates), small, v_ego, path)
      self.path = path
      if self.new:
        self.good, self.good_ns = min(self.good + 1, GOOD_FRAMES), now_ns
    usable = big if self.new and not why and "lateral" not in self.held else None
    if self.big:
      self.holds.append(age)
    more = a.acceleration - small[1] if self.big and not why else 0.0
    self.gas_cut = more > RAIL_GAS
    merging = self.gas_cut and more <= MERGE_GAS and small[1] >= 0 and not small[2] and "lateral" not in self.held
    self.far = self.far + 1 if self.held and v_ego >= RAIL_SPEED and not blocked and not merging else 0
    self.excused = signal or self.excused and self.far > 1
    self.far_why = before_far if before_far and not (self.big or self.new) else \
                   far_reason(v_ego, signal or self.excused and "lateral" not in self.held)
    if why:
      pass
    elif blocked:
      why = LANE_CHANGE
    elif not full:
      why = SMALL_NEW
    elif self.far > FAR_FRAMES or "lateral" in self.held if self.big else self.held:   # to come back it must be inside for all of GOOD_FRAMES
      why = self.far_why
    elif sum(self.holds) > HOLDS_MAX:
      why = TOO_MANY_HELD
    if why:
      self.holds.clear()
    if not clean or why not in ("", LATE) or why and self.big:
      self.good = 0
    if not sound or self.late >= LATE_ROW or self.gave_up or why not in ("", LATE, TOO_FAR, SLOW_FAR, LANE_CHANGE) or why == LATE and self.big:
      self.need = GOOD_FRAMES   # until it drives again
    elif why and self.big:
      self.need = AGREE_FRAMES
    if self.gave_up == GAVE_UP and self.retries < RETRIES and self.frame - self.gave_up_at >= RETRY_FRAMES:
      self.gave_up, self.again = "", True   # now, not when it is back: else this hides why it does not come back
      self.retries += 1   # the old changes are out of GIVE_UP_FRAMES by now
    if self.gave_up:
      why = self.gave_up
    elif not why and not self.big and (not (self.new and self.good >= self.need) or
                                       self.again and (abs(small[0]) > TURN_CURVATURE or abs(small[0]) * v_ego ** 2 > TURN_LAT)):
      why = COMING_BACK if clean else LATE
      if before_held:   # the answer to this frame is good, but the one before it came with it and was not
        why, self.held, self.path = before_far, before_held, before_path
        self.far_why = before_far
    if why == LANE_CHANGE:
      self.far = 0   # excused: after the signal it counts from the start
    self.big, self.reason = not why, why
    self.gas_cut &= self.big
    self.again = self.again and not self.big
    self.drives = self.drives + 1 if self.big else 0
    if self.big and self.gap:
      self.held_by_age[frame_id - a.frame_id - 1] += 1
    self.jump, self.since_good_ms = (0.0, 0.0, 0.0, 0.0), 0.0
    changed = self.big != before[0]
    if changed and not self.big:
      self.since_good_ms = (now_ns - self.good_ns) * 1e-6
      if why not in (LANE_CHANGE, SLOW_FAR):
        self.count()
    last, started = self.out[1], self.starting
    if self.big:
      big = self.start(big, fresh, small, v_ego)
      self.reason = START if self.start_part else ""
    else:
      if self.start_part:   # its own acceleration was not in use, so the fade begins at what was sent last
        usable = None
      self.starting, self.start_part = False, 0.0
      self.go = self.big_go = self.start_wait = 0
    self.fade(big if self.big else small, small if self.big else usable, small, changed, v_ego)
    started = self.starting and not started
    if started:   # in the log like a change
      self.jump = 0.0, 0.0, self.source[1] - last, self.out[1] - last
    return started or (self.big, self.reason, self.held) != before

  def start(self, big: Values, fresh: Sequence[Answer], small: Values, v_ego: float) -> Values:
    """`big` with the small model's acceleration and shouldStop in it, as far as this is a start. fresh: the answers since the last frame, the oldest first,
    before the rails. A late one can end a start or its fade, but it is not one of START_FRAMES: v_ego and small are not those of its frame.
    None: the last one is held, and nothing is counted."""
    self.capped |= self.start_part > 0   # fade(): the acceleration goes up with FADE_JERK at the most, until all of this is over
    stands = v_ego < STANDSTILL and not small[2]
    if not stands:
      self.go = 0
    if v_ego > STOP_SPEED:
      self.starting = False
    for x in fresh:
      if x.frame_id != self.counted + 1:   # one is lost
        self.go = self.big_go = 0
      self.counted = x.frame_id
      # raw not known (NaN): as braking. It may be one, and to give the big model's own values is never more than it wants
      if not (math.isfinite(x.raw) and x.raw > START_BRAKE) or x.acceleration <= START_BRAKE:
        if self.start_part:
          self.start_wait = START_WAIT_FRAMES
        self.starting, self.start_part = False, 0.0
        self.go = self.big_go = 0
        continue
      stop = x.stop and v_ego <= STOP_SPEED
      self.big_go = 0 if stop or self.starting and x.acceleration < START_GO else self.big_go + 1
      self.start_wait = max(0, self.start_wait - 1)
      if self.big_go >= START_GO_FRAMES:
        self.starting, self.go = False, 0
      elif stop and not self.starting:
        self.start_part = 0.0   # at once, also in the fade
        self.go += stands and x.frame_id == self.asked[0]   # the answer to this frame
        if self.go >= START_FRAMES and not self.start_wait:
          self.starting, self.start_part, self.capped = True, 1.0, True
          self.go = 0   # after this start all of it begins again
    if small[2] or big[2] and not self.starting:   # also a "stop" that is held
      self.starting, self.start_part = False, 0.0
    if not self.starting:
      self.start_part = max(0.0, round(self.start_part - DT_MDL / FADE_S, 9))
    acceleration = big[1] * (1 - self.start_part) + small[1] * self.start_part
    return (big[0], acceleration, small[2] if self.starting else big[2], *big[3:])

  @property
  def ready(self) -> bool:
    """Worth to wait for, also in all of GOOD_FRAMES: when nobody waits, modelV2 goes out earlier and more of the answers are late (measured 2 to 11 %).
    Not right after a wait in vain."""
    return self.big or self.good > 0 and not self.gap and not self.gave_up

  @property
  def fading(self) -> bool:
    return self.stale or self.capped or self.left != (0.0, 0.0)

  def count(self) -> None:
    """A real change to the small model."""
    self.changes += 1
    if self.parked:   # it says nothing about the drive: the cable is put in there and the engine starts
      return
    self.falls.append(self.frame)
    while self.frame - self.falls[0] > GIVE_UP_FRAMES:
      self.falls.popleft()
    if len(self.falls) >= GIVE_UP and not self.gave_up and self.gives_up:
      self.gave_up, self.gave_up_at = GAVE_UP, self.frame

  def came(self, x: Answer) -> bool:
    """This answer to the frame before came in time for wait(). Only that: it is what says if the link is good."""
    # a frame that the big model did not get early, or a bad one of the small model, or one without a speed, has none in time
    frame_id, eof_ns, v_ego, small = self.asked
    return eof_ns > 0 and small is not None and math.isfinite(v_ego) and x.frame_id == frame_id and 0 <= x.made_ns - eof_ns < WAIT_UNTIL_S * 1e9 and not x.drop

  def sound(self, x: Answer, frame_id: int, now_ns: int, v_ego: float) -> bool:
    """Nothing is wrong with it but that it may be late, or far from the small model."""
    return not self.unfit(x, v_ego) and (in_time if x.frame_id == frame_id else self.testable)(x, frame_id, now_ns)

  def unfit(self, x: Answer, v_ego: float) -> str:
    """unfit() at the speed of its own frame, when that is known."""
    before_id, _, before_v, _ = self.asked
    return unfit(x, before_v if x.frame_id == before_id and math.isfinite(before_v) else v_ego)

  def testable(self, x: Answer, frame_id: int, now_ns: int) -> bool:
    """Late or not, it can still be held against the small model of its own frame: that is the frame before, and the same picture."""
    before_id, eof_ns, v_ego, small = self.asked
    return x.frame_id == before_id and small is not None and math.isfinite(v_ego) and eof_ns in (0, x.eof_ns) and in_time(x, frame_id, now_ns)

  def held_before(self, x: Answer) -> str:
    """The rails that would have held it at that frame."""
    v_ego, small = self.asked[2:]
    return rails((x.curvature, x.acceleration, x.stop, *x.rates), small, v_ego, x.path)[1]

  def fade(self, source, other, small, changed: bool, v_ego: float) -> None:
    """The output of this frame. After a change: from the model that drove before to the source, always between the two.
    other: the values of the model that does not drive now, None when it has no usable ones for this frame.
    To the side: `source` and `old` are always inside the rail around the small model of now, so each mix of them is too. The difference that is left is then
    at most side_limit() on the way to the small model, so FADE_JERK never makes that fade longer, and it is over in FADE_S whatever the small model does.
    Only on the way to the big one the ends can be 2 x side_limit() apart (old values at the other rail): under FAST_V that takes up to 0.7 s."""
    last, v2 = self.out, max(1.0, v_ego) ** 2
    if small is None:   # the last output is sent again
      self.stale |= changed or self.fading
      return
    self.source = source
    if not math.isfinite(v_ego):   # no rail and no fade without it
      self.out, self.left, self.old, self.old_now, self.stale, self.capped = small, (0.0, 0.0), None, None, False, False
      return
    if changed or self.stale:   # in the middle of a fade, or after an outage of the small model: from what was sent last
      self.old = last if self.fading or other is None else None
      self.left, self.stale, changed = (1.0, 1.0), False, True
    fading = self.fading
    # one that is not usable any more stays at its last values until the end of this fade, or where the rail has put it since
    old = to_the_rail(self.old or other or self.old_now or source, small, v_ego)
    if other is None or self.old is not None:
      self.old = old
    self.old_now = old
    steps = (DT_MDL * min(1 / FADE_S, FADE_JERK / k / max(abs(old[n] - source[n]), 1e-9)) for n, k in enumerate((v2, 1.0)))
    self.left = tuple(max(0.0, round(left - step, 9)) for left, step in zip(self.left, steps, strict=True))
    part = self.left[0]   # one for all 11
    curvature, *rates = (s + part * (o - s) for s, o in zip((source[0], *source[3:]), (old[0], *old[3:]), strict=True))
    acceleration = source[1] + self.left[1] * (old[1] - source[1])
    # never more than both models want now, so the small model's braking comes at once, also when what was sent last was less
    acceleration = min(acceleration, max(source[1], small[1]))
    top = last[1] + FADE_JERK * DT_MDL if fading else math.inf
    self.capped = acceleration > top + 1e-9   # and this limit goes on until the source is reached: its end may not be a step
    self.out = curvature, top if self.capped else acceleration, source[2], *rates
    if changed:
      v2 = v_ego ** 2
      self.jump = ((source[0] - last[0]) * v2, (curvature - last[0]) * v2, source[1] - last[1], self.out[1] - last[1])


class Loss:
  """Which changes to the small model the driver is told about, by the sign and the tone. No I/O and no clock."""
  def __init__(self):
    self.open = False      # the big model drove, and its loss is not told yet
    self.out = False       # it drove, and it is out now
    self.missing = 0       # frames without a usable answer in this outage; good ones between them do not take any away
    self.real_s = self.at = 0.0   # seconds of this outage that count for OUT_S; when the last frame was
    self.far = False       # the two models were too far apart for 1 s in it: told at once
    self.told = -math.inf

  def step(self, choice: Choice, now_s: float) -> bool:
    """One frame, after choice.step(). True: tell it now."""
    since, self.at = now_s - self.at, now_s
    if choice.big:
      self.open, self.out = True, False
      return False
    if not self.out:
      if not self.open:
        return False   # it never drove
      self.out, self.missing, self.real_s = True, 0, 0.0
      self.far = False
    self.missing += choice.missing or choice.reason == TOO_FAR
    if choice.reason not in (LANE_CHANGE, SLOW_FAR):   # these stop the clock and do not set it back
      self.real_s += since
      self.far |= choice.far > FAR_FRAMES
    lost = self.missing > LOST_FRAMES or self.far or choice.gave_up or self.real_s > OUT_S
    if not self.open or not lost or now_s - self.told < TELL_S:
      return False   # too soon after the last one: told later, if it is still lost then
    self.open, self.told = False, now_s
    return True


class ModeldSwitch:
  """modeld's side: read the newest answer, run Choice, write its result into modelV2, log it. Never raises. It waits only in wait()."""
  def __init__(self):
    for service in (SERVICE, ANSWERS, SOURCE):
      tap.reserve_queue(service)
    self.sock = messaging.sub_sock(ANSWERS)   # all of them, in order: one that is not seen can hide a bad one
    self.pub = messaging.pub_sock(SERVICE)
    self.source_pub = messaging.pub_sock(SOURCE)
    self.choice, self.loss = Choice(), Loss()
    self.answer: Answer | None = None   # the newest
    self.fresh: list[Answer] = []       # all that came since the frame before
    self.asked: tuple | None = None   # number, near_rate() and speed of the small model's frame before
    self.small: Values = (0.0, 0.0, False)
    self.changed = False
    self.last_id = -1
    self.frames = 0
    self.drove = 0            # one bit for each of the last 32 frames, the newest is bit 0: the big model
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
    self.told_reason = ""     # why it does not drive, as the driver can read it now
    self.out_frames, self.refusal = 0, ""   # frames without the big model, and the last reason
    self.logged: set[str] = set()   # those reasons
    self.failed: Exception | None = None   # in choose(): report() logs it, modelV2 does not wait for that
    self.could_wait = False   # wait() was used since the last message
    self.counted = False      # this frame is in `drove`
    self.dead = False
    self.parked: bool | None = False   # as in Choice
    J.tell_drives(False)      # from a modeld that was killed

  def choose(self, model_v2, frame_id: int, v_ego: float, action, signal: bool = False, good_run: int = FULL_FRAMES,
             eof_ns: int = 0, parked: bool | None = False, blocked: bool = False) -> bool:
    """Before modeld publishes `model_v2`, which holds the small model's `action`. An answer that comes later is late. No file and no log line here.
    True: it waited for the answer.
    signal: a turn signal is on. blocked: as in Choice. good_run: the small model's good frames in a row.
    eof_ns: the camera's end of this frame on the monotonic clock, 0 when the big model does not have the frame yet.
    parked: Park and standing still. None: not known."""
    self.asleep = self.awake = 0.0
    self.parked = parked
    if self.dead or self.failed is not None:
      self.tell_source(frame_id, False)
      return False
    rate = None
    try:
      start = time.monotonic()
      rate = near_rate(model_v2)
      self.small = float(action.desiredCurvature), float(action.desiredAcceleration), bool(action.shouldStop), *rate
      signal = not blocked and (signal or model_v2.meta.laneChangeState != "off")
      self.new_frame(frame_id)
      if eof_ns and self.waits and self.choice.ready and not blocked:   # else the small model drives in any case
        self.could_wait = True
        self.wait(frame_id, eof_ns * 1e-9)
      path = path_difference(self.answer.rates, rate, float(v_ego)) if self.answer is not None and self.answer.rates else math.nan
      self.asked = frame_id, rate, float(v_ego)
      self.step(frame_id, v_ego, self.small, blocked, good_run >= FULL_FRAMES, eof_ns, path, signal)
      curvature, acceleration, stop, *rates = self.choice.out
      if not all(map(math.isfinite, self.choice.out)):
        raise ValueError(f"the choice made {self.choice.out}")
      z = model_v2.orientationRate.z
      for i, x in enumerate(rates):
        z[i] = x
      out = model_v2.action
      out.desiredCurvature, out.desiredAcceleration, out.shouldStop = curvature, acceleration, stop
      cut_small = self.small[1] if self.choice.gas_cut and not self.choice.reason else math.nan
      if not self.tell_source(frame_id, self.choice.big and not self.choice.reason, cut_small):   # with a reason it only steers, as for the JL mark
        raise RuntimeError("nobody can be told who drives")   # what cannot say that it drives does not drive
      self.waited = time.monotonic() - start - self.asleep
    except Exception as e:
      self.fail(e)
      if action is not None:
        model_v2.action = action
        for i, s in enumerate(rate or ()):   # half of each model is worse than either
          model_v2.orientationRate.z[i] = s
      self.tell_source(frame_id, False)
    return self.asleep > 0

  def tell_source(self, frame_id: int, big: bool, cut_small: float = math.nan) -> bool:
    """Before modelV2, so its readers have it with the same frame. Never raises. False: not sent, and it is not tried again in this drive.
    cut_small: the small model's acceleration, when the big model's is cut at RAIL_GAS over it."""
    if self.source_pub is None:
      return False
    try:
      msg = log.Event.new_message()   # as in log()
      msg.valid, msg.logMonoTime = True, time.monotonic_ns()
      s = msg.init(SOURCE)
      s.frameId, s.big, s.cutSmall = frame_id, big, cut_small
      if self.answer is not None:   # also while the small model drives: who misses the next message must know what may come
        s.confidence, s.pathEnd = self.answer.confidence, self.answer.path_end
      self.source_pub.send(msg.to_bytes())
      return True
    except Exception:
      self.source_pub = None
      try:
        cloudlog.exception(f"jetlink switch: {SOURCE} failed, no more of it in this drive: no big ball, and Set Speed Assist lifts nothing")
      except Exception:
        pass   # the log itself is broken, and modeld must live. The missing messages make plannerd log it too
      return False

  def fail(self, error: Exception) -> None:
    """The small model drives at this frame, and report() ends the choice."""
    self.failed = error
    # the log says who drove at each frame
    self.drove = (self.drove if self.counted else self.drove << 1) & 0xFFFFFFFE

  def bad_frame(self, frame_id: int, v_ego: float, early) -> None:
    """The small model's frame is bad or not settled: modeld has sent its last message again. That is no frame of the big model."""
    self.tell_source(frame_id, False)
    if self.dead or self.failed is not None:
      return
    try:
      self.new_frame(frame_id)
      self.step(frame_id, v_ego, None, True, False)
      self.waited = self.asleep = self.awake = 0.0
    except Exception as e:
      self.fail(e)
    self.report(frame_id, early)

  def new_frame(self, frame_id: int) -> None:
    if frame_id <= self.last_id:   # camerad has started again: the numbers mean other pictures now
      self.answer = None
    self.last_id, self.fresh = frame_id, []
    self.receive()

  def wait(self, frame_id: int, eof: float) -> None:
    """For the answer to this frame, as comma's modeld and Jetlink do. Everything else for modelV2 is done by now."""
    while True:
      a, now = self.answer, time.monotonic()
      # an age under 0 is another clock: then never wait
      if a is not None and (a.frame_id == frame_id or a.drop) or not 0 <= now - eof < WAIT_UNTIL_S:
        break
      time.sleep(min(WAIT_STEP_S, eof + WAIT_UNTIL_S - now))
      self.asleep += time.monotonic() - now   # only this. To read and check the answer is the choice's own time
      self.receive()
      self.awake = time.monotonic() - eof

  def receive(self) -> None:
    while (dat := self.sock.receive(non_blocking=True)) is not None:
      event = messaging.log_from_bytes(dat)
      both = event.customReserved7
      r = both.answer
      drop = r.dropReason
      rates = () if drop else tuple(both.path)
      if not drop and not (len(rates) == PATH_POINTS and all(map(math.isfinite, rates))):
        rates, drop = (), NOT_WHOLE
      path = 0.0
      if rates and self.asked is not None and self.asked[0] == r.frameId:
        path = path_difference(rates, *self.asked[1:])
      self.answer = Answer(r.frameId, event.logMonoTime, drop, r.history, r.bigCurvature, r.bigAcceleration, r.bigShouldStop,
                           r.timestampEof, path, rates, r.bigConfidence, r.bigAccelerationRaw, both.pathEnd)
      self.fresh.append(self.answer)

  def step(self, frame_id: int, v_ego: float, small, blocked: bool, full: bool, eof_ns: int = 0, path: float = math.nan,
           signal: bool = False) -> None:
    self.now_ns = time.monotonic_ns()
    self.changed = self.choice.step(self.answer, frame_id, self.now_ns, float(v_ego), small, blocked, full, eof_ns, path, self.fresh[:-1],
                                    self.parked, signal)
    self.drove = (self.drove << 1 | self.choice.big) & 0xFFFFFFFF
    self.counted = True
    if self.choice.gap and not self.gap:
      dropped = self.answer.drop if self.answer is not None else ""
      self.gap_why = dropped or ("answer late" if eof_ns else "frame not handed over early")
    if self.choice.gap:
      self.gap = self.choice.gap
    elif self.gap:
      self.changed = True   # it ended: each one gets its own message

  def report(self, frame_id: int, early) -> None:
    """After modeld has published: tell the driver, and log."""
    self.counted = False
    if self.dead:
      return
    if self.failed is not None:
      self.stop(f"the choice failed ({type(self.failed).__name__})", frame_id, early, self.failed)
      return
    try:
      start = time.monotonic()
      self.longest_wait, self.longest_asleep = max(self.longest_wait, self.waited), max(self.longest_asleep, self.asleep)
      self.latest_awake = max(self.latest_awake, self.awake)
      if self.loss.step(self.choice, self.now_ns * 1e-9):
        J.tell_lost()
      if self.changed or self.choice.big and self.frames % MARK_EVERY == 0:
        J.tell_drives(self.choice.big, self.choice.reason)
      if self.changed or self.frames % LOG_EVERY == 0:
        self.log(frame_id, early)
      why = self.why_refused()
      if self.choice.big and not math.isfinite(self.answer.raw) and NO_RAW not in self.logged:
        self.logged.add(NO_RAW)
        cloudlog.warning(f"jetlink switch: {NO_RAW}")
      if why != self.told_reason and (self.choice.gave_up or not why or self.frames % MARK_EVERY == 0):   # the reasons can change at each frame
        self.tell_refusal(why)
      self.frames += 1
      took = self.waited + time.monotonic() - start
      self.longest = max(self.longest, took)
      if took > SLOW_S:
        self.slow.append(self.frames)
      if self.waited > CHOOSE_S:
        self.late.append(self.frames)
      if self.awake > WAIT_LATE_S:
        self.overran.append(self.frames)
      self.waits = self.waits and not too_often(self.overran)
      if self.choice.gave_up in ("", GAVE_UP):   # without these two no answer comes in time, and good ones would prove nothing
        if early is not None and early.dead:
          self.choice.gave_up = NO_EARLY
        elif not self.waits:
          self.choice.gave_up = NO_WAIT
      if too_often(self.slow) or too_often(self.late):
        self.choice.gave_up = TOO_SLOW
      if self.choice.gave_up not in ("", GAVE_UP) and not self.choice.big and not self.choice.fading:   # not before: the end may not be a jump
        self.stop(f"{self.choice.gave_up}. Of the last frames {len(self.slow)} took over {SLOW_S * 1e3:.0f} ms, " +
                  f"{len(self.late)} over {CHOOSE_S * 1e3:.0f} ms before modelV2, " +
                  f"and {len(self.overran)} waits ended over {WAIT_LATE_S * 1e3:.0f} ms after the camera", frame_id, early)
    except Exception as e:
      self.stop(f"the report failed ({type(e).__name__})", frame_id, early, e)

  def why_refused(self) -> str:
    """Empty: it drives, or it is not out for long yet."""
    reason = self.choice.reason
    if self.told_reason == GAVE_UP and not self.choice.gave_up:   # it tries again: that is told now, and the next reason after REFUSED_FRAMES
      self.out_frames, self.refusal = 0, ""
    if self.choice.big:
      self.out_frames, self.refusal = 0, ""
    elif reason not in (NOT_YET, LANE_CHANGE):
      self.out_frames += 1
      if reason != COMING_BACK:
        self.refusal = reason
    return self.choice.gave_up or (self.refusal if self.out_frames > REFUSED_FRAMES else "")

  def tell_refusal(self, why: str) -> None:
    was, self.told_reason = self.told_reason, why
    if why == GAVE_UP:
      cloudlog.warning(f"jetlink switch: {why}. {GIVE_UP} changes to the small model in {GIVE_UP_FRAMES * DT_MDL / 60:.0f} min are the limit. " +
                       "The small model drives " + (f"for at least {RETRY_FRAMES * DT_MDL / 60:.0f} min" if self.choice.retries < RETRIES else
                                                    "for the rest of the drive"))
    elif was == GAVE_UP and not why:
      cloudlog.warning("jetlink switch: the big model tries again, " +
                       (f"{self.choice.retries} of {RETRIES}" if self.choice.retries else "the car has left Park"))
    elif why and why not in self.logged and not self.choice.gave_up:   # stop() logs the others
      self.logged.add(why)
      cloudlog.warning(f"jetlink switch: the big model does not come (back) for over {REFUSED_FRAMES * DT_MDL:.0f} s: {why}")
    J.tell_refused(why)

  def no_more_frames(self) -> None:
    """tap.py sends none for the rest of the drive, so no answer comes any more."""
    self.choice.gave_up = NO_FRAMES

  def stop(self, why: str, frame_id: int, early, error: Exception | None = None) -> None:
    self.dead = True
    short = why.split(".")[0]
    def last_message():
      self.choice.big, self.choice.reason = False, ENDED + short.removeprefix(ENDED)
      # this frame's times, also when a message has just gone out: they can be why it ends
      self.longest_wait, self.longest_asleep = max(self.longest_wait, self.waited), max(self.longest_asleep, self.asleep)
      self.latest_awake = max(self.latest_awake, self.awake)
      self.log(frame_id, early)
    def lost():
      if self.loss.open:   # it drove, and its loss is not told yet
        self.loss.open = False
        J.tell_lost()
    for what, do in (("log", lambda: cloudlog.error(f"jetlink switch: {why}, no more of it in this drive. The small model drives", exc_info=error)),
                     ("JL mark", lambda: J.tell_drives(False)),
                     ("reason in the settings", lambda: J.tell_refused(short)),
                     ("sign and the tone", lost),
                     ("last message", last_message)):   # one that fails must not take the next one with it
      try:
        do()
      except Exception:
        try:
          cloudlog.exception(f"jetlink switch: the driver cannot be told by the {what}")
        except Exception:
          pass   # the log itself is broken, and modeld must live. customReserved8 stops, and measure_early.py fails on that

  def log(self, frame_id: int, early) -> None:
    c, a = self.choice, self.answer
    msg = log.Event.new_message()   # field by field, as in tap.py: modeld has the garbage collector off
    msg.valid, msg.logMonoTime = True, time.monotonic_ns()
    s = msg.init(SERVICE)
    s.frameId, s.big, s.reason, s.changes = frame_id, c.big, c.reason, c.changes
    s.drives, s.drove, s.held = True, self.drove, c.held
    s.gapFrames, s.gapOpen, s.gapReason = self.gap, self.choice.gap > 0, self.gap_why if self.gap else ""
    s.curvature, s.acceleration, s.shouldStop = c.out[:3]
    s.smallCurvature, s.smallAcceleration, s.smallShouldStop = self.small[:3]
    s.answerAge, s.newAnswer, s.reused, s.heldByAge = -1000, c.new, sum(c.held_by_age), c.held_by_age
    if a is not None:
      if not a.drop:   # no answer that anyone can use has an age
        s.answerAge = max(-1000, min(frame_id - a.frame_id, 1_000_000))
      s.bigCurvature, s.bigAcceleration, s.bigShouldStop = a.curvature, a.acceleration, a.stop
    s.jumpLatAccel, s.fadedLatAccel, s.jumpAccel, s.fadedAccel = c.jump
    s.pathLatAccel = c.path
    s.sinceGoodMs, s.switchMs = c.since_good_ms, self.longest * 1e3
    s.waitMs, s.answerWaitMs, s.waitEndMs, s.waits = self.longest_wait * 1e3, self.longest_asleep * 1e3, self.latest_awake * 1e3, self.waits
    s.waitPossible = self.could_wait
    if early is not None:
      s.submitMs, s.warpMs, s.handedMs, s.earlyMissed = *(x * 1e3 for x in early.ages), early.missed
      s.earlyStopped = early.dead
    self.pub.send(msg.to_bytes())
    if not self.choice.gap:
      self.gap = 0
    self.longest = self.longest_wait = self.longest_asleep = self.latest_awake = 0.0
    self.could_wait = False
