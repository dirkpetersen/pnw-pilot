"""brakelamp2pnw: the rule of the Ford carcontroller (opendbc) reaches ces_events. The rule itself: opendbc ford/tests/test_brakelamp_pnw.py."""
import inspect
import time

from openpilot.common.params import Params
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
  for record in (_ces_cls()._event_record, _ces_cls()._steer_log_step):
    assert '"_brake_lamp_tele"' in inspect.getsource(record)


def test_the_toggle_is_registered_and_off():
  assert Params().get("FordSmootherBrakeLights", return_default=True) is False
