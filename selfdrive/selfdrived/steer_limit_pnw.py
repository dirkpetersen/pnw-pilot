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

Inputs must be finite (Carbon dc7a7caa #2). A non-finite PRIMARY input (desired_lateral_accel, speed) raises
ValueError; that frame still counts as seen, so the next good frame continues the curve. A non-finite SECONDARY input
(the yaw rate, a lane line) only turns its own rule off for that frame and is named in `degraded`, which selfdrived
logs (Rule 2), so the other rule stays live.

Not ported: BluePilot's optional quiet "Steering at Limit" note (off by default there).
Numbers are BluePilot's, from five steering modules (Super Duty, F-150, Escape, Mach-E); HALF_WIDTH is a full-size
truck's, right for the Lightning.
"""
import math
from collections import deque

from cereal import log
from openpilot.common.realtime import DT_CTRL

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


def _finite(name: str, x: float) -> float:
  if not math.isfinite(x):
    raise ValueError(f"{name} is not finite ({x})")
  return x


def outer_clearance(model, desired_lateral_accel: float) -> float | None:
  """From the truck's side to the lane line outside the turn, m (negative: over it). None without a line the model is
  sure of, or during a lane change. y is positive to the right; a RIGHT turn (accel > 0) runs wide LEFT, so its outer
  line is laneLines[1] (y < 0); a left turn's is laneLines[2] (y > 0)."""
  if model is None or len(model.laneLines) < 3 or len(model.laneLineProbs) < 3:
    return None
  if model.meta.laneChangeState in LANE_CHANGING:
    return None
  right = desired_lateral_accel > 0
  i = 1 if right else 2
  points = model.laneLines[i].y
  if len(points) == 0:
    return None
  if _finite(f"laneLineProbs[{i}]", model.laneLineProbs[i]) < LINE_PROB:
    return None
  y = _finite(f"laneLines[{i}].y[0]", points[0])
  return (-y if right else y) - HALF_WIDTH


class SteerLimitPnw:
  def __init__(self):
    self._requests: deque[float] = deque(maxlen=LAG_FRAMES)
    self._last_frame = -1
    self._reset()
    self.reason = ""          # why it fired: "shortfall" or "laneLine" (for the log)
    self.degraded = ""        # the secondary inputs dropped this frame as non-finite ("" = none)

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

  def saturated(self, frame: int, desired_lateral_accel: float, speed: float, yaw_rate: float | None,
                at_limit_flag: bool, model=None) -> bool:
    """Whether steerSaturated is raised this frame. Call on EVERY frame inside selfdrived's gate, whether or not
    openpilot's own check fires; a missed frame means the gate closed, and the alert starts over.
    yaw_rate: the calibrated IMU's, rad/s, + right like desired_lateral_accel (None: no trusted pose). at_limit_flag:
    the PSCM reports LimitReached this frame. model: modelV2 for its lane lines (None: no trusted model).
    Raises ValueError on a non-finite desired_lateral_accel or speed; non-finite secondary inputs: see `degraded`."""
    try:
      _finite("desired_lateral_accel", desired_lateral_accel)
      _finite("speed", speed)
    except ValueError:
      self._last_frame = frame   # a bad frame is no gate gap: the next good frame continues this curve
      raise
    dropped = []
    if yaw_rate is not None and not math.isfinite(yaw_rate):
      dropped.append(f"yaw_rate is not finite ({yaw_rate})")
      yaw_rate = None
    turning = abs(desired_lateral_accel) > TURNING
    clearance = None
    if turning:
      try:
        clearance = outer_clearance(model, desired_lateral_accel)
      except ValueError as e:
        dropped.append(str(e))
    self.degraded = "; ".join(dropped)

    if frame != self._last_frame + 1:
      self._reset()
    self._last_frame = frame
    side = (1 if desired_lateral_accel > 0 else -1) if turning else 0
    if side != self._side:
      self._new_curve(side)

    # the smallest request over the response lag, with the sign it has now (none if the turn changed sides in it)
    self._requests.append(desired_lateral_accel)
    same_side = all((a > 0) == (desired_lateral_accel > 0) for a in self._requests)
    request = min(abs(a) for a in self._requests) if same_side else 0.

    short_now = False
    if yaw_rate is None or request <= TURNING:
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
