"""teslagps2pnw: the Tesla HW3's own GPS through the REAL opendbc carstate and the REAL mapd_configd loop. All positions are synthetic."""
import json

import pytest
from opendbc.car import gen_empty_fingerprint
from opendbc.car.car_helpers import interfaces
from opendbc.car.pnw_vehicle import PnwVehicle as OpendbcPnwVehicle
from opendbc.car.tesla.values import CANBUS, CAR

from openpilot.selfdrive.controls.lib.pnw_vehicle import PnwVehicle
from openpilot.system.mapd.tests import configd_replay as R
from openpilot.system.mapd.tests.test_gps_source_select import DT, LIGHTNING_CP, TESLA_CP, TUNNEL_DEVICE, TUNNEL_TRUCK, _run, _source_events
from openpilot.system.mapd.tests.test_mapd_car_gps_ext import _ext

LAT, LON = 10.123456, -20.654321   # in the Atlantic


@pytest.fixture(autouse=True)
def canbus(monkeypatch):
  for k in ("party", "vehicle", "radar", "autopilot_party", "powertrain", "chassis", "autopilot_powertrain"):
    monkeypatch.setattr(CANBUS, k, getattr(CANBUS, k))


def _publishes(seconds, hdop=6, acc=5):
  """[(t, CarGps blob)] of the real carstate, driving north at 27.8 m/s"""
  CI = interfaces[CAR.TESLA_MODEL_S_HW3]
  ci = CI(CI.get_params(CAR.TESLA_MODEL_S_HW3, gen_empty_fingerprint(), [], False, False, False))
  out = []

  class Store:
    def put(self, key, val):
      out.append((t, {**val, "ts": 1.8e9 + t}))
  ci.CS._cargps_params = Store()
  for i in range(seconds):
    for t, address, dat in ((i + 0.2, 0x2F8, hdop | 0 << 8 | round(100 / 0.00390625) << 24),
                            (i + 0.8, 0x3D8, round(LAT * 1e6) + 250 * i | (round(LON * 1e6) & (1 << 29) - 1) << 28 | acc << 57)):
      ci.update([(int(t * 1e9), [(address, dat.to_bytes(8, "little"), 1)])])
  return out


def _drive(monkeypatch, blobs, device=(), t_end=20, disabled=False):
  steps = {round(k * DT, 3): [("mapdOut", {})] for k in range(int(t_end / DT) + 1)}
  for t, lat, lon, spd, brg, fix in device:
    steps[round(t, 3)].append(R.gps_msg(lat, lon, has_fix=fix, speed=spd, bearing=brg))
  return R.run(monkeypatch, sorted(steps.items()), persistent={"CarParams": TESLA_CP, "DisableMapdCarGps": disabled},
               mem_script={round(t, 3): {"CarGps": blob} for t, blob in blobs})


def test_the_tesla_fix_feeds_the_maps_while_the_comma_has_no_gps(monkeypatch):
  blobs = _publishes(20)
  assert len(blobs) == 20
  res = _drive(monkeypatch, blobs)
  pos = R.positions(res)
  assert len(pos) == 18 and {d["src"] for _, d in pos} == {"car"}, "from the third good fix on"
  _, d = pos[0]
  assert (d["latitude"], d["longitude"], d["bearing"]) == (pytest.approx(LAT + 500e-6), pytest.approx(LON), 0.)
  assert d["speed"] == pytest.approx(100 / 3.6, abs=0.05) and d["ts"] - d["fix_ts"] == pytest.approx(0., abs=0.01)
  assert len(_ext(res)) == 18, "mapd gets every one of them"


def test_the_opt_out_keeps_mapd_on_the_comma(monkeypatch):
  res = _drive(monkeypatch, _publishes(20), disabled=True)
  assert _ext(res) == [] and R.positions(res)


def test_a_bad_fix_leaves_the_comma_in_charge(monkeypatch):
  assert _publishes(20, acc=0) == []
  device = [(i + 0.5, LAT, LON, 27.8, 0., True) for i in range(20)]
  res = _drive(monkeypatch, [], device)
  assert {d["src"] for _, d in R.positions(res)} == {"device"} and len(R.positions(res)) == 20


def test_when_the_car_goes_silent_the_comma_takes_over(monkeypatch):
  device = [(i + 0.5, LAT, LON, 27.8, 0., True) for i in range(20)]
  res = _drive(monkeypatch, _publishes(10), device)
  assert {d["src"] for t, d in R.positions(res) if 4 < t < 11} == {"car"}
  assert {d["src"] for t, d in R.positions(res) if t > 13} == {"device"}
  assert _source_events(res)[-1]["car"] == "silent"


def test_without_sky_the_car_keeps_the_position_unless_the_comma_is_steady(monkeypatch):
  """HDOP 23.1: the car computes its position from its wheels. Same rule as the truck's tunnel."""
  blobs = _publishes(30, hdop=231)
  assert {d["src"] for _, d in R.positions(_drive(monkeypatch, blobs, t_end=30))} == {"car"}
  device = [(i + 0.5, LAT, LON, 27.8, 0., True) for i in range(30)]
  assert R.positions(_drive(monkeypatch, blobs, device, t_end=30))[-1][1]["src"] == "device"


def test_the_same_feed_gives_the_same_result_in_both_cars(monkeypatch):
  writes = [json.dumps(_run(monkeypatch, 31.0, TUNNEL_DEVICE, TUNNEL_TRUCK, cp=cp).mem.writes, default=str) for cp in (LIGHTNING_CP, TESLA_CP)]
  assert writes[0] == writes[1]


@pytest.mark.parametrize("fp,brand,has", [("FORD_F_150_LIGHTNING_MK1", "ford", True), ("TESLA_MODEL_S_HW3", "tesla", True),
                                          ("TESLA_MODEL_3", "tesla", False), ("FORD_F_150_MK14", "ford", False)])
def test_both_views_agree(fp, brand, has):
  from types import SimpleNamespace
  cp = SimpleNamespace(carFingerprint=fp, brand=brand, flags=0, openpilotLongitudinalControl=False, alphaLongitudinalAvailable=False)
  assert PnwVehicle(cp).car_gps == OpendbcPnwVehicle(cp).car_gps == has
