"""scarab2pnw: an invalid cameraOdometry (a default message has empty lists) must not crash calibrationd or reach
locationd's filter, also as the very first message after modeld starts. modeld sends nothing for a bad frame before
its first good one (invalid_copies({}) == {}); this tests the worst case, in case something does send one."""
import numpy as np
import pytest

import openpilot.cereal.messaging as messaging
from opendbc.car.structs import car
from openpilot.selfdrive.locationd import calibrationd, locationd
from openpilot.selfdrive.modeld.modeld import invalid_copies


class Stop(Exception):
  pass


class FakeSM:
  """SubMaster that plays a list of {service: message} frames, then stops the daemon's loop."""
  def __init__(self, frames, services):
    self.frames, self.frame = list(frames), -1
    self.data = {s: messaging.new_message(s) for s in services}
    for s in self.data:
      self.data[s] = getattr(self.data[s], s)
    self.updated, self.valid, self.logMonoTime = dict.fromkeys(services, False), dict.fromkeys(services, False), dict.fromkeys(services, 0)

  def update(self, timeout=None):
    if not self.frames:
      raise Stop
    self.frame += 1
    self.updated = dict.fromkeys(self.updated, False)
    for s, msg in self.frames.pop(0).items():
      self.updated[s], self.valid[s], self.logMonoTime[s] = True, msg.valid, msg.logMonoTime
      self.data[s] = getattr(msg, s)

  def __getitem__(self, s):
    return self.data[s]

  def all_checks(self):
    return all(self.valid.values())

  all_valid = all_checks


def _good_odom():
  msg = messaging.new_message('cameraOdometry', valid=True)
  o = msg.cameraOdometry
  o.trans, o.rot, o.transStd, o.rotStd = [20., 0., 0.], [0., 0., 0.], [1., 1., 1.], [.1, .1, .1]
  o.wideFromDeviceEuler, o.roadTransformTrans, o.roadTransformTransStd = [0., 0., 0.], [0., 0., 1.2], [.1, .1, .1]
  return msg


BAD_FIRST = messaging.new_message('cameraOdometry', valid=False)  # default: empty trans/rot/transStd


def test_modeld_sends_nothing_before_its_first_good_frame():
  assert invalid_copies({}) == {}


def test_calibrationd_skips_an_invalid_default_first_frame(mocker):
  car_state = messaging.new_message('carState', valid=True)
  car_state.carState.vEgo = 20.
  sm = FakeSM([{'cameraOdometry': BAD_FIRST, 'carState': car_state}, {'cameraOdometry': _good_odom()}],
              ['cameraOdometry', 'carState'])
  mocker.patch.object(calibrationd, "config_realtime_process")
  mocker.patch.object(calibrationd.messaging, "SubMaster", return_value=sm)
  pm = mocker.Mock()
  mocker.patch.object(calibrationd.messaging, "PubMaster", return_value=pm)
  mocker.patch.object(calibrationd, "Params").return_value.get.return_value = car.CarParams.new_message().to_bytes()
  handled = mocker.spy(calibrationd.Calibrator, "handle_cam_odom")
  with pytest.raises(Stop):
    calibrationd.main()
  assert handled.call_count == 1  # only the good frame
  assert list(handled.call_args.args[1]) == [20., 0., 0.]
  sent = [c.args[1] for c in pm.send.call_args_list if c.args[0] == 'extrinsicsCalibration']
  assert len(sent) == 1  # frame 0 (4 Hz) still publishes extrinsicsCalibration


def test_calibrator_would_crash_on_the_default_message():
  # why the gate is needed: calibrationd has no restart_if_crash
  o = BAD_FIRST.cameraOdometry
  with pytest.raises(IndexError):
    calibrationd.Calibrator().handle_cam_odom(o.trans, o.rot, o.wideFromDeviceEuler, o.transStd, o.roadTransformTrans,
                                              o.roadTransformTransStd)


def test_locationd_does_not_feed_an_invalid_default_first_frame(mocker):
  calib = messaging.new_message('extrinsicsCalibration', valid=True)
  calib.extrinsicsCalibration.rpyCalib = [0., 0., 0.]
  car_state = messaging.new_message('carState', valid=True)
  sm = FakeSM([{'cameraOdometry': BAD_FIRST, 'carState': car_state, 'extrinsicsCalibration': calib}] * 3,
              ['carState', 'extrinsicsCalibration', 'cameraOdometry'])
  mocker.patch.object(locationd, "config_realtime_process")
  mocker.patch.object(locationd.messaging, "SubMaster", return_value=sm)
  mocker.patch.object(locationd.messaging, "sub_sock")
  mocker.patch.object(locationd.messaging, "drain_sock", side_effect=lambda s: [])  # startup: no sensor data yet
  pm = mocker.Mock()
  mocker.patch.object(locationd.messaging, "PubMaster", return_value=pm)
  mocker.patch.object(locationd, "Params").return_value.get.return_value = None
  handled = mocker.spy(locationd.LocationEstimator, "handle_log")
  with pytest.raises(Stop):
    locationd.main()
  assert not [c for c in handled.call_args_list if c.args[2] == 'cameraOdometry']
  poses = [c.args[1] for c in pm.send.call_args_list if c.args[0] == 'deviceMotion']
  assert len(poses) == 3 and not any(p.deviceMotion.inputsOK for p in poses)
  assert all(np.isfinite(p.deviceMotion.orientationNED.x) for p in poses)
