"""lanechgui2pnw end to end: the opt-out toggle DisableFordLaneChangeDisplay (default OFF = display on) -> opendbc
ford/interface.py sets Ford safety-param bit LANE_CHANGE_UI at car init -> the panda hands 0x4D6 to openpilot, and only then."""
import pytest

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.ford.values import CAR as FORD, FordSafetyFlags
from opendbc.car.pnw_vehicle import PnwVehicle as OpendbcPnwVehicle
from opendbc.car.structs import CarParams
from opendbc.car.tesla.values import CAR as TESLA
from opendbc.safety.tests.libsafety import libsafety_py
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.controls.lib.pnw_vehicle import PnwVehicle
from openpilot.selfdrive.ui.layouts.settings.toggles import FORD_SAFETY_LANE_CHANGE_UI

LANE_CHANGE_UI = 0x4000
LANE_CHANGE_DISP = 0x4D6
LIGHTNING = FORD.FORD_F_150_LIGHTNING_MK1


@pytest.fixture(autouse=True)
def own_params_and_msgq():
  with OpenpilotPrefix():  # around the car too: CarController opens modelV2 and params
    yield


def _car_params(platform, disabled):
  if disabled == "seeded":  # a fresh install: manager_init writes the compiled default
    disabled = Params().get_default_value("DisableFordLaneChangeDisplay")
    assert disabled is False  # put_bool(None) would write "0" too and hide a lost default
  if disabled is not None:  # None: no file at all
    Params().put_bool("DisableFordLaneChangeDisplay", disabled, block=True)
  return interfaces[platform].get_params(platform, {b: {} for b in range(7)}, [], alpha_long=False, is_release=False, docs=False)


def test_the_ui_reads_the_same_bit():
  assert FORD_SAFETY_LANE_CHANGE_UI == LANE_CHANGE_UI == FordSafetyFlags.LANE_CHANGE_UI


@pytest.mark.parametrize("platform, disabled, on", [
  (LIGHTNING, None, True),
  (LIGHTNING, "seeded", True),
  (LIGHTNING, False, True),
  (LIGHTNING, True, False),
  (FORD.FORD_F_150_MK14, False, False),  # CAN FD too, but bus 0 was never measured there
  (FORD.FORD_ESCAPE_MK4, False, False),  # CAN Ford: no such display
])
def test_toggle_reaches_the_panda_and_the_carcontroller(platform, disabled, on):
  CP = _car_params(platform, disabled)
  param = CP.safetyConfigs[-1].safetyParam
  assert bool(param & LANE_CHANGE_UI) == on
  safety = libsafety_py.libsafety
  assert safety.set_safety_hooks(CarParams.SafetyModel.ford, param) == 0
  safety.init_tests()
  # exactly one sender: openpilot's frame is accepted exactly when the camera's is blocked
  assert bool(safety.safety_tx_hook(libsafety_py.make_CANPacket(LANE_CHANGE_DISP, 0, bytes(8)))) == on
  assert (safety.safety_fwd_hook(2, LANE_CHANGE_DISP) == -1) == on
  # and the real CI.apply sends it only then, never a frame that the panda refuses
  CI, sent = interfaces[platform](CP), []
  for i in range(1, 251):
    now = i * 10_000_000
    CI.update([(now, [(LANE_CHANGE_DISP, bytes.fromhex("0000a60000400800"), 2)] if i % 100 == 1 else [])])
    sent += [m for m in CI.apply(structs.CarControl().as_reader(), now)[1] if m[0] == LANE_CHANGE_DISP]
  assert [(m[1].hex(), m[2]) for m in sent] == ([("0000a60000400800", 0)] * 3 if on else [])
  assert all(safety.safety_tx_hook(libsafety_py.make_CANPacket(m[0], m[2], m[1])) for m in sent)


def test_tesla_is_unchanged():
  on, off = (_car_params(TESLA.TESLA_MODEL_S_HW3, d) for d in (False, True))
  assert [c.safetyParam for c in on.safetyConfigs] == [c.safetyParam for c in off.safetyConfigs]


@pytest.mark.parametrize("platform", [LIGHTNING, FORD.FORD_F_150_MK14, FORD.FORD_ESCAPE_MK4, TESLA.TESLA_MODEL_S_HW3])
def test_both_capability_views_agree(platform):
  """The toggle is greyed by the pilot's PnwVehicle, the bit is set by opendbc's: they must name the same cars."""
  CP = _car_params(platform, False)
  assert PnwVehicle(CP).ford_lane_change_display == OpendbcPnwVehicle(CP).lane_change_display == (platform == LIGHTNING)
