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
    veh = PnwVehicle(self.CI.CP)
    self.r = Rig(monkeypatch, sign=veh.camera_speed_limit, gaps_only=veh.speed_limit_gaps_only, **kw)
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
    assert PnwVehicle(CP).speed_limit_gaps_only == (fp == CAR.TESLA_MODEL_S_HW3)


def outs(r, since=0.):
  return {round(out) for t, _, _, out in r.trace if t > since}


@pytest.mark.parametrize("car_mph", [25, 60, 45, 0, None])
def test_a_limit_that_our_map_knows_is_never_changed(monkeypatch, car_mph):
  car = Tesla(monkeypatch)
  car.drive(10, 45, 45)
  car.drive(30, 45, car_mph)
  assert {round(lim) for _, lim, _, _ in car.r.trace[40:]} == {45} and outs(car.r) == {75}
  car.drive(10, 25, car_mph)                # a real drop of our map: no hold by the car's value
  assert car.r.limit == 25
  assert [round(lim) for _, lim, _, _ in car.r.trace].index(25) == pytest.approx(40 * 20 + 2 * 20, abs=30)


def test_the_map_counts_also_while_mapd_is_silent(monkeypatch):
  """mapd_configd clears the limit after about 5 s. Until then our map knows it."""
  car = Tesla(monkeypatch)
  car.drive(10, 45, 25)
  car.r.mem.mapd_alive = False
  assert car.drive(20, 45, 25) == (45, "mapKnown")


def test_the_lightning_keeps_its_rule_for_a_lower_sign(monkeypatch):
  r = Rig(monkeypatch)
  r.run(10., map_mph=45, cam=45)
  r.run(10., cam=25)
  assert (r.limit, r.c._sign.why) == (25, "cameraOverride")


def test_the_toggle(monkeypatch):
  """ON: the Tesla's limit is not used at all. The Lightning's sign still is where the map has no limit."""
  car = Tesla(monkeypatch)
  assert car.drive(10, 0, 35) == (35, "noMap")
  off = Tesla(monkeypatch, sign_on=False)
  assert off.drive(10, 45, 35) == (45, "toggleOff")
  assert off.drive(30, 0, 35) == (0, "toggleOff")
  r = Rig(monkeypatch, sign_on=False)
  r.run(10., map_mph=0, cam=35)
  assert (r.limit, r.c._sign.why) == (35, "noMap")


@pytest.mark.parametrize("gap", [1, 3, 8])
def test_a_short_dropout_of_the_map_brakes_nothing(monkeypatch, gap):
  """The car has said 55 all the time. Without the longer wait its 55 would count 2 s after our 65 went away."""
  car = Tesla(monkeypatch)
  car.drive(30, 65, 55)
  for _ in range(4):
    car.drive(gap, 0, 55)
    assert car.r.c._sign.why == "heldLower"
    car.drive(4, 65, 55)
  assert car.r.limit == 65 and outs(car.r) == {75}


def test_a_long_gap_is_filled_and_the_map_takes_over_again(monkeypatch):
  car = Tesla(monkeypatch)
  car.drive(10, 65, 55)
  assert car.drive(9, 0, 55) == (65, "heldLower")
  assert car.drive(6, 0, 55) == (55, "noMap")
  t = car.r.trace[-1][0]
  assert car.drive(6, 65, 55) == (65, "mapKnown")             # after the 3 s that speedadjust waits for a higher limit
  assert car.drive(10, 65, 55)[0] == 65 and outs(car.r, t + 10) == {75}


@pytest.mark.parametrize("before,car_mph", [(35, 35), (35, 60)])
def test_a_gap_with_the_same_or_a_higher_limit(monkeypatch, before, car_mph):
  car = Tesla(monkeypatch)
  car.drive(10, before, car_mph)
  assert car.drive(8, 0, car_mph)[0] == before
  assert car.drive(8, 0, car_mph) == (car_mph, "noMap")
  assert outs(car.r) == {75}


@pytest.mark.parametrize("car_mph,kph,why", [(10, 0, "lotSign"), (0, 0, "noSign"), (None, 0, "stale"), (35, 1, "stale")])
def test_what_is_not_a_limit_fills_no_gap(monkeypatch, car_mph, kph, why):
  car = Tesla(monkeypatch)
  assert car.drive(30, 0, car_mph, kph=kph) == (0, why)


def test_only_in_a_us_state(monkeypatch):
  car = Tesla(monkeypatch)
  car.r.mem.pos = (49.28, -123.12)
  assert car.drive(30, 0, 35) == (0, "region")


@pytest.mark.parametrize("blip", ["region", "stale", "noSign", "lotSign"])
@pytest.mark.parametrize("at", [0, 1, 6])
def test_an_unusable_read_in_a_gap_does_not_shorten_the_wait(monkeypatch, blip, at):
  car = Tesla(monkeypatch)
  car.drive(30, 65, 55)
  car.drive(at, 0, 55)
  pos = car.r.mem.pos
  if blip == "region":
    car.r.mem.pos = None
  car.drive(1, 0, 55)                         # a missing message is stale after 2 s
  car.drive({"stale": 3}.get(blip, 1), 0, {"stale": None, "noSign": 0, "lotSign": 10}.get(blip, 55))
  assert car.r.c._sign.why == blip
  car.r.mem.pos = pos
  t = car.r.trace[-1][0]
  car.drive(9, 0, 55)
  assert car.r.c._sign.why == "heldLower" and outs(car.r) == {75}
  assert {round(lim) for x, lim, _, _ in car.r.trace if x > t + 5} == {0}, "the old limit does not come back"
  assert car.drive(6, 0, 55) == (55, "noMap")


def test_an_old_limit_is_not_held_longer_when_the_car_has_no_value(monkeypatch):
  car = Tesla(monkeypatch)
  car.drive(30, 65, 55)
  car.drive(2, 0, 55)
  assert car.drive(4, 0, 0) == (65, "noSign")
  assert car.drive(3, 0, 0) == (0, "noSign")   # the 5 s of speedadjust
