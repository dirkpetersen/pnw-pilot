"""truckradar2pnw: every ces_events record says if the lead comes from Ford's lead object (tRad)."""
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.controls.lib.ces_pnw.ces_pnw import _truck_radar_tele
from openpilot.selfdrive.controls.lib.ces_pnw.tests.test_curvedbtel2pnw import LIGHTNING, _drive
from openpilot.selfdrive.controls.lib.ces_pnw.tests.test_leadrate2pnw import _run_steer_log_step


class SM(dict):
  alive = {"radarStatePnw": True}


def test_the_state_of_radard_is_logged():
  sm = SM(radarStatePnw=NS(truckRadar="notCamera"))
  assert _truck_radar_tele(NS(truck_radar=True), sm) == "notCamera"
  assert _truck_radar_tele(NS(truck_radar=False), sm) is None
  sm.alive = {"radarStatePnw": False}
  assert _truck_radar_tele(NS(truck_radar=True), sm) == "dead"


@pytest.mark.parametrize("fp, brand, op_long, want", [
  (LIGHTNING, "ford", True, "error"),   # this harness has no radarStatePnw: the record says so, the controller runs on
  (LIGHTNING, "ford", False, None), ("TESLA_MODEL_S_HW3", "tesla", True, None)])
def test_the_ces_tick_carries_it(monkeypatch, tmp_path, fp, brand, op_long, want):
  recs = _drive(monkeypatch, tmp_path, fp, brand, op_long, yaw_of=lambda i: 0.0, cmd_of=lambda i: 0.0)
  assert recs and all(r["tRad"] == want for r in recs)


def test_the_ces_off_record_carries_it():
  assert _run_steer_log_step(47.6, -122.3, 90.0, {}, _truck_radar="used").captured[0]["tRad"] == "used"
