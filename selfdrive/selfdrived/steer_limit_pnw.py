"""pscmtakecontrol2pnw: "Take Control" (steerSaturated) when the Lightning's steering module (PSCM) is at its limit
and the truck runs wide. Ported from BluePilot 6abd20e3a6 (#680, alan-polk), bluepilot/selfdrive/selfdrived/
steer_limit_bp.py. Owner decision 2026-12-20: port it, Lightning only.

The flag: Lane_Assist_Data3_FD1.LatCtlLim_D_Stat == 2 (LimitReached), which card publishes in carStatePnw
(pscmlim_pnw.py decodes it). The flag is the cause, not the outcome: BluePilot measured a module that reports it in
nearly every curve while the truck makes 0.95 to 1.00 of the turn. So the alert also needs one of two outcomes:

  - a shortfall: the turn asked (the model's curvature x speed^2, selfdrived's desired_lateral_accel) against the turn
    made (the calibrated IMU's yaw rate x speed), SHORTFALL or more for HOLD, while at the limit. The request is taken
    at its smallest over the response LAG, so a turn the truck has not had time to follow is no shortfall.
  - the outer lane line: with the flag seen in this curve, the truck's side within CLEARANCE of the model's outer lane
    line for NEAR_HOLD. Lines under LINE_PROB, and lines during a lane change, count for nothing.

Once per curve: after it fires, it comes back only once the request has dropped below TURNING or the gate (lateral
active, the driver hands off for 2 s) closed. While it fires it is HELD until the truck has been neither short nor
near the line for RELEASE, or the curve ends: a one-frame flicker of the flag or the shortfall must not end it
mid-washout (Carbon 0149c694 #3). openpilot's own check runs beside this, unchanged.

SIGNS (Carbon 0149c694 #1; measured on Lightning rlog 0000044b--d61c7c6182--16: desiredCurvature against
carState.steeringAngleDeg (ISO, + left) corr -0.96, against livePose yaw (z down) +0.84; laneLines[1].y median -1.89 m,
laneLines[2].y +1.55 m). desired_lateral_accel is POSITIVE TO THE RIGHT, and so is the calibrated yaw rate; the model's
y is positive to the right. A right turn (accel > 0) runs wide LEFT, so its outer line is laneLines[1]; a left turn's
is laneLines[2]. BluePilot's source takes accel > 0 as a left turn and so checks the INNER line; this port does not.

A curve is one turn direction: when the asked turn changes side (an S-bend can step from +2 to -1.2 m/s^2 in one 20 Hz
model update) or drops below TURNING, the curve state starts over (Carbon dc7a7caa #1).

Bad inputs, kept simple on purpose (Carbon bf0898b0): selfdrived calls this only when every input is trusted (else it
skips the frame, and the gap starts the curve over). A non-finite input (the yaw rate, the speed, the asked turn or
either lane line, turning or not) starts the curve over too, returns False and is named in `bad`. So no state ever
spans a bad frame; an active alert drops and re-arms. ReasonLog reports both (Rule 2), throttled.

Not ported: BluePilot's optional quiet "Steering at Limit" note (off by default there).
Numbers are BluePilot's, from five steering modules (Super Duty, F-150, Escape, Mach-E); HALF_WIDTH is a full-size
truck's, right for the Lightning.
"""
import math
from collections import deque

from cereal import log
from openpilot.common.realtime import DT_CTRL
from openpilot.common.swaglog import cloudlog

LIMIT_REACHED = 2  # LatCtlLim_D_Stat: 0 LimitNotReached, 1 LimitClose, 2 LimitReached, 3 LimitWithDriverActive

TURNING = 1.0     # m/s^2: selfdrived's `turning` threshold, which also re-arms the alert
SHORTFALL = 0.4   # m/s^2: the truck turns at least this much less than asked
HOLD = 0.5        # s
LAG = 0.3         # s: the truck's response lag, over which the request is taken at its smallest
CLEARANCE = 0.1   # m: the truck's side this close to the outer lane line (or over it)
NEAR_HOLD = 0.3   # s
RELEASE = 0.5     # s: while firing, neither short nor near the line this long before it stops
HALF_WIDTH = 1.0  # m: half a full-size truck's body
LINE_PROB = 0.5
LANE_CHANGING = (log.LaneChangeState.laneChangeStarting, log.LaneChangeState.laneChangeFinishing)

HOLD_FRAMES = int(round(HOLD / DT_CTRL))
LAG_FRAMES = int(round(LAG / DT_CTRL)) + 1
NEAR_HOLD_FRAMES = int(round(NEAR_HOLD / DT_CTRL))
RELEASE_FRAMES = int(round(RELEASE / DT_CTRL))
LOG_EVERY_FRAMES = int(round(5.0 / DT_CTRL))   # ReasonLog: at most one line per 5 s


def non_finite(desired_lateral_accel: float, speed: float, yaw_rate: float, model) -> str:
  """The inputs that are not finite, by name ("" = none). Both lane lines, so a bad one is seen on a straight too."""
  vals = [("desired_lateral_accel", desired_lateral_accel), ("speed", speed), ("yaw_rate", yaw_rate)]
  if len(model.laneLines) >= 3 and len(model.laneLineProbs) >= 3:
    for i in (1, 2):
      vals.append((f"laneLineProbs[{i}]", model.laneLineProbs[i]))
      if len(model.laneLines[i].y):
        vals.append((f"laneLines[{i}].y[0]", model.laneLines[i].y[0]))
  return "; ".join(f"{n} not finite ({x})" for n, x in vals if not math.isfinite(x))


class ReasonLog:
  """One throttled log line for why Take Control at the PSCM limit cannot decide: at most one per LOG_EVERY_FRAMES,
  naming the current reasons and every other one seen since the last line, so a short fault is never lost and a
  flickering one never floods the 100 Hz loop. selfdrived keeps one per cause, so neither silences the other."""
  def __init__(self, name: str):
    self.name = name
    self._logged = ""         # the reasons the last line named ("" = live)
    self._seen: set[str] = set()
    self._at: int | None = None

  def update(self, frame: int, why: str) -> None:
    if why:
      self._seen.add(why)
    others = sorted(self._seen - {why})
    if (why == self._logged and not others) or (self._at is not None and frame - self._at < LOG_EVERY_FRAMES):
      return
    extra = f" (also since the last line: {' | '.join(others)})" if others else ""
    if why:
      cloudlog.error(f"pscmtakecontrol2pnw {self.name}: {why}{extra} -- Take Control at the PSCM limit is DARK")
    else:
      cloudlog.warning(f"pscmtakecontrol2pnw {self.name}: live{extra} -- Take Control at the PSCM limit is armed")
    self._logged, self._seen, self._at = why, set(), frame


def outer_clearance(model, desired_lateral_accel: float) -> float | None:
  """From the truck's side to the lane line outside the turn, m (negative: over it). None without a line the model is
  sure of, or during a lane change. y is positive to the right; a RIGHT turn (accel > 0) runs wide LEFT, so its outer
  line is laneLines[1] (y < 0); a left turn's is laneLines[2] (y > 0)."""
  if len(model.laneLines) < 3 or len(model.laneLineProbs) < 3:
    return None
  if model.meta.laneChangeState in LANE_CHANGING:
    return None
  right = desired_lateral_accel > 0
  i = 1 if right else 2
  points = model.laneLines[i].y
  if len(points) == 0:
    return None
  if model.laneLineProbs[i] < LINE_PROB:
    return None
  return (-points[0] if right else points[0]) - HALF_WIDTH


class SteerLimitPnw:
  def __init__(self):
    self._requests: deque[float] = deque(maxlen=LAG_FRAMES)
    self._last_frame = -1
    self._reset()
    self.reason = ""          # why it fired: "shortfall" or "laneLine" (for the log)
    self.bad = ""             # the non-finite inputs this frame ("" = none)

  def _reset(self) -> None:
    self._requests.clear()
    self._new_curve(0)

  def _new_curve(self, side: int) -> None:
    self._side = side         # +1 right, -1 left, 0 not turning
    self._short_frames = 0
    self._near_frames = 0
    self._flag_seen = False   # the module's flag, in this curve
    self._armed = True
    self._firing = False
    self._quiet = 0           # while firing: frames neither short nor near the line

  def saturated(self, frame: int, desired_lateral_accel: float, speed: float, yaw_rate: float, at_limit_flag: bool,
                model) -> bool:
    """Whether steerSaturated is raised this frame. Call on EVERY frame inside selfdrived's gate with trusted inputs,
    whether or not openpilot's own check fires; a missed frame means the gate closed or an input was not trusted, and
    the alert starts over. yaw_rate: the calibrated IMU's, rad/s, + right like desired_lateral_accel. at_limit_flag:
    the PSCM reports LimitReached this frame. model: modelV2, for its lane lines. A non-finite input: see `bad`."""
    self.bad = non_finite(desired_lateral_accel, speed, yaw_rate, model)
    if self.bad or frame != self._last_frame + 1:
      self._reset()
    self._last_frame = frame
    if self.bad:
      return False
    turning = abs(desired_lateral_accel) > TURNING
    clearance = outer_clearance(model, desired_lateral_accel) if turning else None
    side = (1 if desired_lateral_accel > 0 else -1) if turning else 0
    if side != self._side:
      self._new_curve(side)

    # the smallest request over the response lag, with the sign it has now (none if the turn changed sides in it)
    self._requests.append(desired_lateral_accel)
    same_side = all((a > 0) == (desired_lateral_accel > 0) for a in self._requests)
    request = min(abs(a) for a in self._requests) if same_side else 0.

    short_now = False
    if request <= TURNING:
      self._short_frames = 0
    else:
      delivered = yaw_rate * speed * (1. if desired_lateral_accel > 0 else -1.)  # along the turn asked for (both + right)
      short_now = request - delivered > SHORTFALL
      self._short_frames = self._short_frames + 1 if short_now else 0

    at_limit = turning and at_limit_flag
    self._flag_seen = self._flag_seen or at_limit
    near_now = clearance is not None and clearance < CLEARANCE
    self._near_frames = self._near_frames + 1 if near_now else 0

    shortfall = at_limit and self._short_frames >= HOLD_FRAMES
    lane_line = self._flag_seen and self._near_frames >= NEAR_HOLD_FRAMES
    if (shortfall or lane_line) and self._armed:
      self._armed = False
      self._firing = True
      self._quiet = 0
      self.reason = "shortfall" if shortfall else "laneLine"
      return True
    if self._firing:
      # held while the truck still runs wide in this curve; ends after RELEASE of neither (the curve's end: _new_curve)
      self._quiet = 0 if (short_now or near_now) else self._quiet + 1
      self._firing = self._quiet < RELEASE_FRAMES
    return self._firing
