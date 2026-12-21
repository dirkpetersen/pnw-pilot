"""actuation2pnw: ExcessiveActuationCheck ported from commaai 9ada6b94a.

One trip on pnw sets Offroad_ExcessiveActuation and blocks engagement until reboot, and the device sits on a quick-release
mount. A false yaw rate from a loose mount alone must not trip; a yaw rate the steering agrees with must still trip at the
unchanged 2x ISO limit.
"""
from types import SimpleNamespace as NS

from openpilot.selfdrive.selfdrived.helpers import ExcessiveActuationCheck, ExcessiveActuationType

V = 20.0          # m/s
YAW_TRIP = 0.35   # rad/s -> V * yaw = 7.0 m/s^2, above the 2 x 3.0 trip limit
CURV_AGREE = 0.0175   # 1/m -> V^2 * k = 7.0 m/s^2, same sign
CURV_LOOSE = 0.001    # 1/m -> 0.4 m/s^2: the wheel is near straight, only the yaw sensor says "hard turn"


def _sm(lat=True, long=False, curvature=CURV_AGREE, lp_valid=True):
  return {
    'carControl': NS(latActive=lat, longActive=long),
    'liveParameters': NS(roll=0.0, valid=lp_valid),
    'controlsState': NS(curvature=curvature),
  }


def _pose(yaw=YAW_TRIP, ax=0.0):
  return NS(acceleration=NS(x=ax), angular_velocity=NS(yaw=yaw))


def _run(sm, pose, ticks=300, a_ego=0.0):
  chk = ExcessiveActuationCheck()
  cs = NS(vEgo=V, aEgo=a_ego, steeringPressed=False)
  out = [chk.update(sm, cs, pose) for _ in range(ticks)]
  return out


def test_agreeing_steering_still_trips_lateral():
  out = _run(_sm(), _pose())
  assert out[-1] == ExcessiveActuationType.LATERAL


def test_loose_mount_yaw_alone_does_not_trip():
  assert not any(_run(_sm(curvature=CURV_LOOSE), _pose()))


def test_steering_opposite_sign_does_not_trip():
  assert not any(_run(_sm(curvature=-CURV_AGREE), _pose()))


def test_invalid_paramsd_does_not_trip_lateral():
  assert not any(_run(_sm(lp_valid=False), _pose()))


def test_long_needs_one_second_of_long_active():
  # 1.5 s of an impossible accel right at engage: the first 1 s is ignored, then the 0.25 s count runs and it trips
  out = _run(_sm(lat=False, long=True), _pose(yaw=0.0, ax=9.0), ticks=150, a_ego=9.0)
  assert not any(out[:125])
  assert out[-1] == ExcessiveActuationType.LONGITUDINAL
