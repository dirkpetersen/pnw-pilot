"""brakelamp2pnw: the rule of the Ford carcontroller (opendbc) reaches ces_events. The rule itself: opendbc ford/tests/test_brakelamp_pnw.py."""
import time

import pytest

from opendbc.can import CANPacker
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.carlog import carlog
from opendbc.car.car_helpers import interfaces
from opendbc.car.ford.values import CAR as FORD
from opendbc.car.tesla.values import CAR as TESLA
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.ces_pnw import ces_pnw
from openpilot.selfdrive.controls.lib.ces_pnw.tests.test_ces_record_fields import _record
from openpilot.selfdrive.controls.lib.ces_pnw.tests.test_leadrate2pnw import _FakeLead, _run_steer_log_step
from openpilot.selfdrive.controls.lib.tests.test_coopsteer_pnw import _ces_cls, _MemParams, _stub_after_read_map

TELE = {"blOn": True, "blBit": False, "blCap": -3076, "blT": -0.43, "blWhy": "battery over 95 %"}


def _read(monkeypatch, status):
  monkeypatch.setattr(_MemParams, "get", lambda self, key, return_default=False: status if key == "FordLatStatus" else None)
  return _stub_after_read_map({})._brake_lamp_tele


def test_the_telemetry_reaches_ces_events(monkeypatch):
  none = dict.fromkeys(TELE)
  assert _read(monkeypatch, {"mode": "angle", "mono": time.monotonic(), **TELE}) == TELE
  assert _read(monkeypatch, {"mode": "angle", "mono": time.monotonic() - 5., **TELE}) == none, "old"
  assert _read(monkeypatch, None) == none, "another car"
  assert _read(monkeypatch, {"mode": "angle", "mono": None, **TELE}) == none and _read(monkeypatch, {"mono": time.monotonic() + 9., **TELE}) == none
  sm = {"radarState": type("RS", (), {"leadOne": _FakeLead(False)})()}
  for rec in (_record(_brake_lamp_tele=TELE), _run_steer_log_step(47.6, -122.3, 90.0, sm, _brake_lamp_tele=TELE).captured[0]):
    assert {k: rec[k] for k in TELE} == TELE


def test_a_failing_read_is_logged_again_after_a_minute(monkeypatch):
  now, lines = [1000.], []

  def get(self, key, return_default=False):
    if key == "FordLatStatus":
      raise OSError("x")
  g = _stub_after_read_map({})
  monkeypatch.setattr(_MemParams, "get", get)
  monkeypatch.setattr(ces_pnw.cloudlog, "exception", lambda m, *a, **k: lines.append(m))
  monkeypatch.setattr(ces_pnw.time, "monotonic", lambda: now[0])
  for t in (1000., 1001., 1062.):
    now[0] = t
    _ces_cls()._read_map.__get__(g)()
  assert g._brake_lamp_tele == {} and len([x for x in lines if "brakelamp2pnw" in x]) == 2


KEY = "DisableFordSmootherBrakeLights"


def _controller(car, alpha_long=True):
  CI = interfaces[car]
  ci = CI(CI.get_params(car, gen_empty_fingerprint(), [], alpha_long, False, False))
  battery = CANPacker("ford_lincoln_base_pt").make_can_msg("Battery_Traction_4_FD1", 0, {"BattTracSoc2_Pc_Actl": 58., "BattTrac_Te_Actl": 14.5})
  ci.update([(10_000_000, [CanData(*battery)])])   # no other car has a use for it
  cc = structs.CarControl(enabled=True, longActive=True, orientationNED=[0., 0., 0.])
  cc.actuators.accel = 0.5
  for i in range(110):
    ci.apply(cc.as_reader(), i * 10_000_000)
  return ci.CC


@pytest.mark.parametrize("stored,runs", [("default", True), (True, False), (False, True), (None, False), (b"", False), (b"x", False), (b"1\n", False)])
def test_the_real_param_runs_the_rule_by_default(monkeypatch, stored, runs):
  """default: what manager writes at every start. None: no file; bytes: a damaged file. All are an error and give the stock rule"""
  params = Params()
  assert params.get_default_value(KEY) is False
  params.remove(KEY)
  if isinstance(stored, bytes):
    with open(params.get_param_path(KEY), "wb") as f:
      f.write(stored)
  elif stored is not None:
    params.put(KEY, params.get_default_value(KEY) if stored == "default" else stored, block=True)
  errors = []
  monkeypatch.setattr(carlog, "exception", lambda m, *a: errors.append(m))
  assert _controller(FORD.FORD_F_150_LIGHTNING_MK1)._motor_first is runs
  assert len([e for e in errors if KEY in e]) == (stored is None or isinstance(stored, bytes))   # else it looks like a normal opt-out


@pytest.mark.parametrize("car,alpha_long", [(FORD.FORD_F_150_LIGHTNING_MK1, False), (FORD.FORD_MUSTANG_MACH_E_MK1, True), (FORD.FORD_F_150_MK14, True)])
def test_other_fords_and_stock_acc_never_run_it(car, alpha_long):
  Params().put(KEY, False, block=True)
  controller = _controller(car, alpha_long)
  assert not controller._motor_first_capable and not controller._motor_first and not controller._motor_first_wanted


def test_the_tesla_has_no_such_code():
  assert not [k for k in vars(_controller(TESLA.TESLA_MODEL_S_HW3)) if "motor_first" in k]


def test_the_old_opt_in_key_is_gone():
  assert b"FordSmootherBrakeLights" not in Params().all_keys()
