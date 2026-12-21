import numpy as np

from cereal import messaging
from openpilot.selfdrive.locationd.locationd import LocationEstimator, HandleLogResult, CAM_ODO_POSE_DELAY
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
    assert est.handle_log(100.01, "carState", msg.carState) == HandleLogResult.SUCCESS
    assert np.isfinite(est.kf.x).all() and np.isfinite(est.kf.P).all()
    assert est.kf.t == 100.01
