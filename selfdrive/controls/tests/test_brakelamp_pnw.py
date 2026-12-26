"""brakelamp2pnw: the rule of the Ford carcontroller (opendbc) reaches ces_events. The rule itself: opendbc ford/tests/test_brakelamp_pnw.py."""
import time

from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.ces_pnw import ces_pnw
from openpilot.selfdrive.controls.lib.ces_pnw.tests.test_ces_record_fields import _record
from openpilot.selfdrive.controls.lib.ces_pnw.tests.test_leadrate2pnw import _FakeLead, _run_steer_log_step
from openpilot.selfdrive.controls.lib.tests.test_coopsteer_pnw import _ces_cls, _MemParams, _stub_after_read_map

TELE = {"blOn": True, "blBit": False, "blCap": -3076, "blT": -0.43}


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


def test_the_toggle_is_registered_and_off():
  assert Params().get("FordSmootherBrakeLights", return_default=True) is False
