import math
from enum import StrEnum, auto

from cereal import car, messaging
from openpilot.common.realtime import DT_CTRL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.locationd.helpers import Pose
from opendbc.car import ACCELERATION_DUE_TO_GRAVITY
from opendbc.car.lateral import ISO_LATERAL_ACCEL
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX

MIN_EXCESSIVE_ACTUATION_COUNT = int(0.25 / DT_CTRL)
MIN_ENGAGE_BUFFER = int(1 / DT_CTRL)


class ExcessiveActuationType(StrEnum):
  LONGITUDINAL = auto()
  LATERAL = auto()


class ExcessiveActuationCheck:
  def __init__(self):
    self._excessive_counter = 0
    self._long_engaged_counter = 0
    self._lat_engaged_counter = 0
    self._suppressed_counter = 0  # actuation2pnw: frames a lateral trip was held off only by the steering agreement

  def update(self, sm: messaging.SubMaster, CS: car.CarState, calibrated_pose: Pose) -> ExcessiveActuationType | None:
    # CS.aEgo can be noisy to bumps in the road, transitioning from standstill, losing traction, etc.
    # longitudinal
    accel_calibrated = calibrated_pose.acceleration.x
    # actuation2pnw: ported from commaai 9ada6b94a -- 1 s of longActive first, as for lateral
    self._long_engaged_counter = self._long_engaged_counter + 1 if sm['carControl'].longActive else 0
    excessive_long_actuation = self._long_engaged_counter > MIN_ENGAGE_BUFFER and (accel_calibrated > ACCEL_MAX * 2 or accel_calibrated < ACCEL_MIN * 2)

    # lateral
    yaw_rate = calibrated_pose.angular_velocity.yaw
    roll = sm['liveParameters'].roll
    roll_compensated_lateral_accel = (CS.vEgo * yaw_rate) - (math.sin(roll) * ACCELERATION_DUE_TO_GRAVITY)

    # actuation2pnw: ported from commaai 9ada6b94a. A loose (quick-release) mount can give a false yaw rate, so the
    # steering angle must agree. Both need a valid paramsd roll and angle offset. The 2x ISO trip limit is unchanged.
    steering_lateral_accel = (CS.vEgo ** 2 * sm['controlsState'].curvature) - (math.sin(roll) * ACCELERATION_DUE_TO_GRAVITY)
    steering_agrees = roll_compensated_lateral_accel * steering_lateral_accel > 0 and abs(steering_lateral_accel) > ISO_LATERAL_ACCEL

    # Prevent false positives after overriding
    excessive_lat_actuation = False
    self._lat_engaged_counter = (self._lat_engaged_counter + 1 if sm['carControl'].latActive and not CS.steeringPressed
                                 and sm['liveParameters'].valid else 0)
    if self._lat_engaged_counter > MIN_ENGAGE_BUFFER:
      if abs(roll_compensated_lateral_accel) > ISO_LATERAL_ACCEL * 2 and steering_agrees:
        excessive_lat_actuation = True

    # livePose acceleration can be noisy due to bad mounting or aliased livePose measurements
    livepose_valid = abs(CS.aEgo - accel_calibrated) < 2
    self._excessive_counter = self._excessive_counter + 1 if livepose_valid and (excessive_long_actuation or excessive_lat_actuation) else 0

    # actuation2pnw (Rule 2): the yaw rate says "trip" but the steering does not agree. This is the loose-mount signal, and
    # the only trace if the agreement check hides a real event. One log line per episode.
    suppressed = (livepose_valid and self._lat_engaged_counter > MIN_ENGAGE_BUFFER and not steering_agrees and
                  abs(roll_compensated_lateral_accel) > ISO_LATERAL_ACCEL * 2)
    self._suppressed_counter = self._suppressed_counter + 1 if suppressed else 0
    if self._suppressed_counter == MIN_EXCESSIVE_ACTUATION_COUNT + 1:
      cloudlog.event("excessive_actuation_suppressed", error=False, yaw_lat_accel=round(roll_compensated_lateral_accel, 2),
                     steering_lat_accel=round(steering_lateral_accel, 2), v_ego=round(CS.vEgo, 2))

    excessive_type = None
    if self._excessive_counter > MIN_EXCESSIVE_ACTUATION_COUNT:
      if excessive_long_actuation:
        excessive_type = ExcessiveActuationType.LONGITUDINAL
      else:
        excessive_type = ExcessiveActuationType.LATERAL

    return excessive_type
