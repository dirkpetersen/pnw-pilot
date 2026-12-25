"""lanechgui2pnw end to end: the opt-out toggle DisableFordLaneChangeDisplay (default OFF = display on) -> opendbc
ford/interface.py sets Ford safety-param bit LANE_CHANGE_UI at car init -> the panda hands 0x4D6 to openpilot, and only then."""
import pytest

from opendbc.car.car_helpers import interfaces
from opendbc.car.ford.values import CAR as FORD
from opendbc.car.structs import CarParams
from opendbc.car.tesla.values import CAR as TESLA
from opendbc.safety.tests.libsafety import libsafety_py
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix

LANE_CHANGE_UI = 0x4000
LANE_CHANGE_DISP = 0x4D6
LIGHTNING = FORD.FORD_F_150_LIGHTNING_MK1


def _safety_params(platform, disabled):
  with OpenpilotPrefix():
    if disabled is not None:  # None = never written: the reader must see the registered default
      Params().put_bool("DisableFordLaneChangeDisplay", disabled)
    CP = interfaces[platform].get_params(platform, {b: {} for b in range(7)}, [], alpha_long=False, is_release=False, docs=False)
  return [c.safetyParam for c in CP.safetyConfigs]


@pytest.mark.parametrize("platform, disabled, on", [
  (LIGHTNING, None, True),
  (LIGHTNING, False, True),
  (LIGHTNING, True, False),
  (FORD.FORD_ESCAPE_MK4, False, False),  # CAN Ford: no such display
])
def test_toggle_reaches_the_panda(platform, disabled, on):
  param = _safety_params(platform, disabled)[-1]
  assert bool(param & LANE_CHANGE_UI) == on
  safety = libsafety_py.libsafety
  safety.set_safety_hooks(CarParams.SafetyModel.ford, param)
  safety.init_tests()
  # exactly one sender: openpilot's frame is accepted exactly when the camera's is blocked
  assert bool(safety.safety_tx_hook(libsafety_py.make_CANPacket(LANE_CHANGE_DISP, 0, bytes(8)))) == on
  assert (safety.safety_fwd_hook(2, LANE_CHANGE_DISP) == -1) == on


def test_tesla_is_unchanged():
  assert _safety_params(TESLA.TESLA_MODEL_S_HW3, False) == _safety_params(TESLA.TESLA_MODEL_S_HW3, True)
