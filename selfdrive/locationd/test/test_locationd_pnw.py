import numpy as np

from cereal import messaging
from openpilot.selfdrive.locationd.locationd import LocationEstimator, HandleLogResult, CAM_ODO_POSE_DELAY, RESET_RECOVERY_CAMODO_OBS
from openpilot.selfdrive.locationd.models.pose_kf import PoseKalman


def cam_odo(eof_ns: int):
  msg = messaging.new_message('cameraOdometry')
  co = msg.cameraOdometry
  co.timestampEof = eof_ns
  co.rot, co.trans = [0.0, 0.0, 0.0], [10.0, 0.0, 0.0]
  co.rotStd, co.transStd = [0.01, 0.01, 0.01], [0.1, 0.1, 0.1]
  return co.as_reader()


def started_estimator(t: float) -> LocationEstimator:
  est = LocationEstimator(debug=False)
  est.reset(t)
  return est


class TestCamOdoTiming:
  # locodo2pnw: cameraOdometry is now timed from its payload (timestampEof), so a bad payload time must be rejected
  def test_good_timestamp_accepted(self):
    est = started_estimator(99.0)
    log_t = 100.05
    assert est.handle_log(log_t, "cameraOdometry", cam_odo(int((log_t - 0.05) * 1e9))) == HandleLogResult.SUCCESS
    np.testing.assert_allclose(est.kf.t, log_t - 0.05 - CAM_ODO_POSE_DELAY, atol=1e-6)

  def test_zero_timestamp_rejected(self):
    # before the first observation the filter time is NaN and the rewind check passes everything;
    # a zero time would start the filter at -0.1 s and the next IMU sample would predict across hours
    est = LocationEstimator(debug=False)
    est.reset(None)
    assert np.isnan(est.kf.t)
    assert est.handle_log(100.05, "cameraOdometry", cam_odo(0)) == HandleLogResult.TIMING_INVALID
    assert np.isnan(est.kf.t)

  def test_future_timestamp_rejected(self):
    # a forward glitch would move the filter clock 5 s ahead and make every later input "too old"
    est = started_estimator(100.0)
    assert est.handle_log(100.05, "cameraOdometry", cam_odo(int(105.0 * 1e9))) == HandleLogResult.TIMING_INVALID
    assert est.kf.t == 100.0

  def test_stale_timestamp_rejected(self):
    est = started_estimator(100.0)
    assert est.handle_log(102.0, "cameraOdometry", cam_odo(int(100.5 * 1e9))) == HandleLogResult.TIMING_INVALID
    assert est.kf.t == 100.0


class TestFiniteCheck:
  def test_non_finite_state_resets_filter(self):
    # locodo2pnw: the old guard read predict_and_observe's return value, which is always None, so it never ran
    est = started_estimator(100.0)
    x = PoseKalman.initial_x.copy()
    x[0] = np.nan
    est.kf.init_state(x, covs=PoseKalman.initial_P, filter_time=100.0)
    msg = messaging.new_message('carState')
    msg.carState.vEgo = 10.0
    # locreset2pnw: a reset is not a success; main() counts it as a bad input
    assert est.handle_log(100.01, "carState", msg.carState) == HandleLogResult.INPUT_INVALID
    assert np.isfinite(est.kf.x).all() and np.isfinite(est.kf.P).all()
    assert est.kf.t == 100.01


def poisoned_estimator(t: float) -> LocationEstimator:
  est = started_estimator(t)
  x = PoseKalman.initial_x.copy()
  x[0] = np.nan
  est.kf.init_state(x, covs=PoseKalman.initial_P, filter_time=t)
  return est


def imu(which: str, v, t: float):
  msg = messaging.new_message(which)
  ev = getattr(msg, which)
  ev.timestamp = int(t * 1e9)
  if which == 'accelerometer':
    ev.init('acceleration').v = v
  else:
    ev.init('gyroUncalibrated').v = v
  return ev.as_reader()


def assert_published_valid(est: LocationEstimator, expected: bool):
  lp_msg = est.get_msg(sensors_valid=True, inputs_valid=True, filter_initialized=True)
  lp = lp_msg.livePose
  assert lp_msg.valid == expected
  assert lp.inputsOK == expected
  assert lp.orientationNED.valid == expected and lp.angularVelocityDevice.valid == expected


class TestResetHoldsLivePoseInvalid:
  # locreset2pnw (Carbon review of merge2pnw): a reset filter is all zeros; publishing it as valid let paramsd learn
  # roll 0 / yaw rate 0 and selfdrived stay engaged on it
  def test_invalid_right_after_reset_until_recovered(self):
    est = poisoned_estimator(100.0)
    assert_published_valid(est, True)  # before the check runs nothing is known to be wrong
    t = 100.05
    assert est.handle_log(t, "cameraOdometry", cam_odo(int((t - 0.05) * 1e9))) == HandleLogResult.INPUT_INVALID
    assert_published_valid(est, False)
    for _ in range(RESET_RECOVERY_CAMODO_OBS):
      assert_published_valid(est, False)
      t += 0.05
      assert est.handle_log(t, "cameraOdometry", cam_odo(int((t - 0.05) * 1e9))) == HandleLogResult.SUCCESS
    assert_published_valid(est, True)

  def test_imu_successes_do_not_count_toward_recovery(self):
    est = poisoned_estimator(100.0)
    msg = messaging.new_message('carState')
    assert est.handle_log(100.01, "carState", msg.carState) == HandleLogResult.INPUT_INVALID
    t = 100.01
    for _ in range(RESET_RECOVERY_CAMODO_OBS + 5):
      t += 0.01
      est.handle_log(t, "accelerometer", imu('accelerometer', [0.0, 0.0, -9.81], t))
    assert_published_valid(est, False)

  def test_second_reset_restarts_the_hold(self):
    est = poisoned_estimator(100.0)
    msg = messaging.new_message('carState')
    est.handle_log(100.01, "carState", msg.carState)
    t = 100.01
    for _ in range(RESET_RECOVERY_CAMODO_OBS - 1):
      t += 0.05
      assert est.handle_log(t, "cameraOdometry", cam_odo(int((t - 0.05) * 1e9))) == HandleLogResult.SUCCESS
    x = est.kf.x.copy()
    x[0] = np.nan
    est.kf.init_state(x, covs=est.kf.P, filter_time=est.kf.t)
    t += 0.05
    assert est.handle_log(t, "cameraOdometry", cam_odo(int((t - 0.05) * 1e9))) == HandleLogResult.INPUT_INVALID
    t += 0.05
    assert est.handle_log(t, "cameraOdometry", cam_odo(int((t - 0.05) * 1e9))) == HandleLogResult.SUCCESS
    assert_published_valid(est, False)


class TestNonFiniteInputRejected:
  # locreset2pnw: NaN compares False against every sanity threshold, so it used to reach the filter
  def _check(self, est, which, msg, t):
    x_before = est.kf.x.copy()
    assert est.handle_log(t, which, msg) == HandleLogResult.INPUT_INVALID
    np.testing.assert_array_equal(est.kf.x, x_before)  # rejected before the filter, no reset
    assert est.reset_recovery_left == 0

  def test_nan_accel(self):
    est = started_estimator(100.0)
    self._check(est, "accelerometer", imu('accelerometer', [float('nan'), 0.0, -9.81], 100.01), 100.01)

  def test_nan_gyro(self):
    est = started_estimator(100.0)
    self._check(est, "gyroscope", imu('gyroscope', [0.0, float('nan'), 0.0], 100.01), 100.01)

  def test_nan_cam_odo(self):
    est = started_estimator(100.0)
    for field in ('rot', 'trans', 'rotStd', 'transStd'):
      msg = messaging.new_message('cameraOdometry')
      co = msg.cameraOdometry
      co.timestampEof = int(100.0 * 1e9)
      co.rot, co.trans = [0.0, 0.0, 0.0], [10.0, 0.0, 0.0]
      co.rotStd, co.transStd = [0.01, 0.01, 0.01], [0.1, 0.1, 0.1]
      vals = list(getattr(co, field))
      vals[1] = float('nan')
      setattr(co, field, vals)
      self._check(est, "cameraOdometry", co.as_reader(), 100.05)
