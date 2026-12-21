"""lkafwd2pnw end to end: the toggle AllowFordLkaFallback (default OFF) -> opendbc ford/interface.py sets Ford
safety-param bit LKA_FALLBACK at car init -> the panda forwards the camera's Lane_Assist_Data1 (0x3CA) only with it.
Bit clear = the camera's 0x3CA is blocked, exactly as before."""
import pytest

from opendbc.car.car_helpers import interfaces
from opendbc.car.ford.values import CAR as FORD, FordSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix

CAM_BUS, LKA_ADDR, LC_STATUS_ADDR = 2, 0x3CA, 0x3CC


def _safety_param(platform, toggle):
  with OpenpilotPrefix():
    Params().put_bool("AllowFordLkaFallback", toggle)
    CI = interfaces[platform]
    CP = CI.get_params(platform, {b: {} for b in range(7)}, [], alpha_long=False, is_release=False, docs=False)
  return CP.safetyConfigs[-1].safetyParam


def _camera_lka_forwarded(safety_param):
  safety = libsafety_py.libsafety
  safety.set_safety_hooks(CarParams.SafetyModel.ford, safety_param)
  safety.init_tests()
  safety.set_timer(1000000)
  # a fresh idle PSCM status (LatCtlSte_D_Stat = 1, data[2] & 7), nothing held
  safety.safety_rx_hook(libsafety_py.make_CANPacket(LC_STATUS_ADDR, 0, bytes([0, 0, 1, 0, 0, 0, 0, 0])))
  return safety.safety_fwd_hook(CAM_BUS, LKA_ADDR) != -1


def test_param_is_registered_and_defaults_off():
  with OpenpilotPrefix():
    assert Params().get_bool("AllowFordLkaFallback") is False
    assert not _safety_param(FORD.FORD_F_150_LIGHTNING_MK1, False) & FordSafetyFlags.LKA_FALLBACK


@pytest.mark.parametrize("platform, toggle, forwarded", [
  (FORD.FORD_F_150_LIGHTNING_MK1, True, True),
  (FORD.FORD_F_150_LIGHTNING_MK1, False, False),
  (FORD.FORD_ESCAPE_MK4, True, False),  # CAN Ford: no bit, camera's frame blocked as before
])
def test_toggle_reaches_the_panda(platform, toggle, forwarded):
  param = _safety_param(platform, toggle)
  assert bool(param & FordSafetyFlags.LKA_FALLBACK) == forwarded
  assert _camera_lka_forwarded(param) == forwarded
