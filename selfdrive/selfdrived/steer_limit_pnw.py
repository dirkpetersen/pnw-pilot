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
active, the driver hands off for 2 s) closed. openpilot's own check runs beside this, unchanged.

Not ported: BluePilot's optional quiet "Steering at Limit" note (off by default there).
Numbers are BluePilot's, from five steering modules (Super Duty, F-150, Escape, Mach-E); HALF_WIDTH is a full-size
truck's, right for the Lightning. Not yet seen on our truck.
"""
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
HALF_WIDTH = 1.0  # m: half a full-size truck's body
LINE_PROB = 0.5
LANE_CHANGING = (log.LaneChangeState.laneChangeStarting, log.LaneChangeState.laneChangeFinishing)

HOLD_FRAMES = int(round(HOLD / DT_CTRL))
LAG_FRAMES = int(round(LAG / DT_CTRL)) + 1
NEAR_HOLD_FRAMES = int(round(NEAR_HOLD / DT_CTRL))


def outer_clearance(model, desired_lateral_accel: float) -> float | None:
  """From the truck's side to the lane line outside the turn, m (negative: over it). None without a line the model is
  sure of, or during a lane change. The model's y is to the right; a left turn (positive accel) runs wide right."""
  if model is None or len(model.laneLines) < 3 or len(model.laneLineProbs) < 3:
    return None
  if model.meta.laneChangeState in LANE_CHANGING:
    return None
  left = desired_lateral_accel > 0
  i = 2 if left else 1
  points = model.laneLines[i].y
  if len(points) == 0 or model.laneLineProbs[i] < LINE_PROB:
    return None
  return (points[0] if left else -points[0]) - HALF_WIDTH


class SteerLimitPnw:
  def __init__(self):
    self._requests: deque[float] = deque(maxlen=LAG_FRAMES)
    self._last_frame = -1
    self._short_frames = 0
    self._near_frames = 0
    self._flag_seen = False   # the module's flag, in this curve
    self._armed = True
    self._firing = False
    self.reason = ""          # why the last True was returned: "shortfall" or "laneLine" (for the log)

  def _reset(self) -> None:
    self._requests.clear()
    self._short_frames = 0
    self._near_frames = 0
    self._flag_seen = False
    self._armed = True
    self._firing = False

  def saturated(self, frame: int, desired_lateral_accel: float, speed: float, yaw_rate: float | None,
                at_limit_flag: bool, model=None) -> bool:
    """Whether steerSaturated is raised this frame. Call on EVERY frame inside selfdrived's gate, whether or not
    openpilot's own check fires; a missed frame means the gate closed, and the alert starts over.
    yaw_rate: the calibrated IMU's, rad/s, curvature's sign (None: no pose yet). at_limit_flag: the PSCM reports
    LimitReached this frame. model: modelV2 for its lane lines (None: none)."""
    if frame != self._last_frame + 1:
      self._reset()
    self._last_frame = frame

    turning = abs(desired_lateral_accel) > TURNING
    if not turning:
      self._armed = True
      self._flag_seen = False

    # the smallest request over the response lag, with the sign it has now (none if the turn changed sides in it)
    self._requests.append(desired_lateral_accel)
    same_side = all((a > 0) == (desired_lateral_accel > 0) for a in self._requests)
    request = min(abs(a) for a in self._requests) if same_side else 0.

    if yaw_rate is None or request <= TURNING:
      self._short_frames = 0
    else:
      delivered = yaw_rate * speed * (1. if desired_lateral_accel > 0 else -1.)  # along the turn asked for
      self._short_frames = self._short_frames + 1 if request - delivered > SHORTFALL else 0

    at_limit = turning and at_limit_flag
    self._flag_seen = self._flag_seen or at_limit

    clearance = outer_clearance(model, desired_lateral_accel) if turning else None
    self._near_frames = self._near_frames + 1 if clearance is not None and clearance < CLEARANCE else 0

    shortfall = at_limit and self._short_frames >= HOLD_FRAMES
    lane_line = self._flag_seen and self._near_frames >= NEAR_HOLD_FRAMES
    if (shortfall or lane_line) and (self._armed or self._firing):
      self._armed = False
      self._firing = True
      self.reason = "shortfall" if shortfall else "laneLine"
      return True
    self._firing = False
    return False
