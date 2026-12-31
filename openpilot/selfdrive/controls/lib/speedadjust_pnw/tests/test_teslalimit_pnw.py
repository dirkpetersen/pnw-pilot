"""teslalimit2pnw: the Tesla HW3's own speed limit, from its CAN frames through the real carstate and capability to the limit that speedadjust works
from. The rules themselves are tested in test_sign_limit.py, the decode in opendbc/car/tesla/tests/test_speed_limit_pnw.py."""
import pytest

from opendbc.car import gen_empty_fingerprint
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.pnw_vehicle import PnwVehicle as OpendbcPnwVehicle
from opendbc.car.tesla.values import CANBUS, CAR
from openpilot.selfdrive.controls.lib.pnw_vehicle import PnwVehicle
from openpilot.selfdrive.controls.lib.speedadjust_pnw.tests.test_sign_limit import Rig


@pytest.fixture(autouse=True)
def canbus(monkeypatch):
  for k in ("party", "vehicle", "radar", "autopilot_party", "powertrain", "chassis", "autopilot_powertrain"):
    monkeypatch.setattr(CANBUS, k, getattr(CANBUS, k))


class Tesla:
  def __init__(self, monkeypatch, **kw):
    CI = interfaces[CAR.TESLA_MODEL_S_HW3]
    self.CI = CI(CI.get_params(CAR.TESLA_MODEL_S_HW3, gen_empty_fingerprint(), [], False, False, False))
    self.r = Rig(monkeypatch, sign=PnwVehicle(self.CI.CP).camera_speed_limit, **kw)
    self.t = 10 ** 12

  def drive(self, seconds, map_mph, car_mph, kph=0):
    """car_mph: None = no message, 0 = unknown"""
    for i in range(seconds * 2):
      self.t += 500_000_000
      frames = [] if car_mph is None else [CanData(0x399, (car_mph // 5 << 8 | 31 << 16).to_bytes(8, "little"), 1)]
      self.CI.update([(self.t, frames + ([] if i % 2 else [CanData(0x2F8, (kph << 46).to_bytes(8, "little"), 1)]))])
      self.r.run(.5, map_mph=map_mph, cam=self.CI.CS.speed_limit_sign, cam_status=self.CI.CS.speed_limit_sign_status)
    return self.r.limit, self.r.c._sign.why


def test_both_capability_views_agree():
  for fp in (CAR.TESLA_MODEL_S_HW3, CAR.TESLA_MODEL_S_HW1, CAR.TESLA_MODEL_3, "FORD_F_150_LIGHTNING_MK1"):
    CP = interfaces[fp].get_params(fp, gen_empty_fingerprint(), [], False, False, False)
    assert PnwVehicle(CP).camera_speed_limit == OpendbcPnwVehicle(CP).camera_speed_limit == (fp in (CAR.TESLA_MODEL_S_HW3, "FORD_F_150_LIGHTNING_MK1"))


def test_the_rules_on_the_tesla(monkeypatch):
  car = Tesla(monkeypatch)
  assert car.drive(10, 45, 45) == (45, "agree")
  assert car.drive(2, 45, 25) == (45, "pending")
  assert car.drive(8, 45, 25) == (25, "cameraOverride")      # lower: used after 3 s, then the 2 s of speedadjust
  assert car.drive(10, 45, 45) == (45, "agree")
  assert car.drive(20, 45, 60) == (45, "heldHigher")         # higher: the map stays
  assert car.drive(10, 45, None) == (45, "stale")
  assert car.drive(10, 45, 25, kph=1) == (45, "stale")


@pytest.mark.parametrize("sign_on", [True, False])
def test_no_map_uses_the_car_whatever_the_toggle_says(monkeypatch, sign_on):
  car = Tesla(monkeypatch, sign_on=sign_on)
  assert car.drive(10, 0, 35) == (35, "noMap")
  assert car.drive(10, 45, 35) == ((35, "cameraOverride") if sign_on else (45, "toggleOff"))
