import random
import numpy as np

from openpilot.common.test import OpenpilotTestCase
from openpilot.cereal import messaging
from openpilot.selfdrive.locationd.paramsd import retrieve_initial_vehicle_params, VehicleParamsLearner
from openpilot.selfdrive.locationd.models.car_kf import CarKalman
from openpilot.common.params import Params
from opendbc.car.structs import car


def get_random_vehicle_parameters(CP):
  msg = messaging.new_message("vehicleParameters")
  msg.vehicleParameters.steerRatio = (random.random() + 0.5) * CP.steerRatio
  msg.vehicleParameters.stiffnessFactor = random.random()
  msg.vehicleParameters.angleOffsetAverageDeg = random.random()
  msg.vehicleParameters.debugFilterState.std = [random.random() for _ in range(CarKalman.P_initial.shape[0])]
  return msg


class TestParamsd(OpenpilotTestCase):
  def test_read_saved_params(self):
    params = Params()

    CP = car.CarParams(carFingerprint="HONDA_CIVIC", steerRatio=15.38)

    msg = get_random_vehicle_parameters(CP)
    params.put("LiveParametersV2", msg.to_bytes(), block=True)
    params.put("CarParamsPrevRoute", CP.to_bytes(), block=True)

    sr, sf, offset, p_init = retrieve_initial_vehicle_params(params, CP, replay=True, debug=True)
    np.testing.assert_allclose(sr, msg.vehicleParameters.steerRatio)
    np.testing.assert_allclose(sf, msg.vehicleParameters.stiffnessFactor)
    np.testing.assert_allclose(offset, msg.vehicleParameters.angleOffsetAverageDeg)
    np.testing.assert_equal(p_init.shape, CarKalman.P_initial.shape)
    np.testing.assert_allclose(np.diagonal(p_init), msg.vehicleParameters.debugFilterState.std)

  def test_no_learning_in_reverse(self):
    # locodo2pnw: commaai 612d97cfd. Parking moves in reverse must not teach steer ratio / angle offset.
    CP = car.CarParams(rotationalInertiaPerMass=1.5, wheelbase=3.0, centerToFront=1.5,
                       tireStiffnessFrontPerMass=100., tireStiffnessRearPerMass=100., steerRatio=15.)
    learner = VehicleParamsLearner(CP, 15., 1., 0.)
    for gear, expected in ((car.CarState.GearShifter.drive, True), (car.CarState.GearShifter.reverse, False)):
      cs = messaging.new_message('carState')
      cs.carState.vEgo = 3.0
      cs.carState.steeringAngleDeg = 5.0
      cs.carState.gearShifter = gear
      learner.handle_log(1.0, 'carState', cs.carState)
      assert learner.active == expected, gear
