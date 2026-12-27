"""stopgo2pnw -- the kill switch and the capability gate for the stop-go hand-off (stopgo_pnw).

PnwVehicle.stop_go_handoff: True on the Raven while curve.json's tesla.stop_go_handoff is not switched off (default ON, owner request
2026-10-03), and on the Lightning with openpilot longitudinal while lightning.stop_go_handoff is not (stopgotruck2pnw, 2026-12-26); False on
every other car; an unreadable/invalid file turns it OFF (today's e2e-authoritative stop) and says so (Rule 2); a mid-drive typo keeps the last
good config like every other tesla key.
"""
import json
import os

import pytest

from openpilot.selfdrive.controls.lib import pnw_vehicle as pv

TESLA = "TESLA_MODEL_S_HW3"
LIGHTNING = "FORD_F_150_LIGHTNING_MK1"


class CP:
  def __init__(self, fp, brand, op_long):
    self.carFingerprint, self.brand, self.openpilotLongitudinalControl, self.dashcamOnly = fp, brand, op_long, False


class _Log:
  def __init__(self):
    self.lines = []

  def __getattr__(self, level):
    if level in ("debug", "info", "warning", "error", "exception", "critical", "event"):
      return lambda msg, *a, **k: self.lines.append((level, msg))
    raise AttributeError(level)

  def at(self, level):
    return [m for lvl, m in self.lines if lvl == level]


@pytest.fixture
def log(monkeypatch):
  lg = _Log()
  monkeypatch.setattr(pv, "cloudlog", lg)
  return lg


@pytest.fixture(autouse=True)
def _overrides_valid(tmp_path, monkeypatch):
  from openpilot.selfdrive.controls.lib.ces_pnw import curve_brain as cb
  p = tmp_path / "curve_overrides.json"
  p.write_text('{"overrides": []}')
  monkeypatch.setattr(cb, "OVERRIDES_PATH", str(p))


@pytest.fixture
def cfg(tmp_path, monkeypatch):
  p = tmp_path / "curve.json"
  monkeypatch.setattr(pv, "CURVE_CONFIG_PATH", str(p))
  monkeypatch.setattr(pv, "RAIN_CONFIG_PATH", str(tmp_path / "absent-rain.json"))

  def write(doc):
    if doc is not None:
      p.write_text(doc if isinstance(doc, str) else json.dumps(doc))
    return str(p)
  return write


def tesla():
  return pv.PnwVehicle(CP(TESLA, "tesla", True))


def truck(op_long=True):
  return pv.PnwVehicle(CP(LIGHTNING, "ford", op_long))


def test_default_is_on_for_the_raven_and_the_truck_with_op_long(cfg):
  cfg(None)
  assert tesla().stop_go_handoff is True
  assert truck().stop_go_handoff is True and truck(op_long=False).stop_go_handoff is False
  assert pv.PnwVehicle(CP("FORD_F_150_MK14", "ford", True)).stop_go_handoff is False
  assert pv.PnwVehicle(CP("MOCK", "mock", False)).stop_go_handoff is False


@pytest.mark.parametrize("val,expect", [(True, True), (False, False), (1, True), (0, False)])
def test_the_kill_switch_key(cfg, log, val, expect):
  cfg({"tesla": {"stop_go_handoff": val}})
  t = tesla()
  assert t.stop_go_handoff is expect and t.curve_brain_why == "curve.json"
  assert log.at("error") == []


@pytest.mark.parametrize("val", ["no", 2, None, [False], 0.5])
def test_an_unusable_value_is_off_and_says_so(cfg, log, val):
  cfg({"tesla": {"stop_go_handoff": val}})
  t = tesla()
  assert t.stop_go_handoff is False
  assert any("stop_go_handoff" in e for e in log.at("error"))
  assert t.curve_brain_why.startswith("INVALID")


@pytest.mark.parametrize("doc", ["not json", '{"tesla": ', '{"tesla": [1]}'])
def test_a_corrupt_file_or_section_turns_it_off_and_says_so(cfg, log, doc):
  cfg(doc)
  assert tesla().stop_go_handoff is False
  assert log.at("error")


def test_a_directory_in_place_of_the_file_turns_it_off(cfg, tmp_path, monkeypatch, log):
  d = tmp_path / "dir.json"
  d.mkdir()
  monkeypatch.setattr(pv, "CURVE_CONFIG_PATH", str(d))
  assert tesla().stop_go_handoff is False
  assert log.at("error")


def test_each_car_reads_only_its_own_section(cfg, log):
  cfg({"tesla": {"stop_go_handoff": False}})
  assert truck().stop_go_handoff is True and tesla().stop_go_handoff is False
  cfg({"lightning": {"stop_go_handoff": False}})
  assert truck().stop_go_handoff is False and tesla().stop_go_handoff is True
  assert log.at("error") == []


@pytest.mark.parametrize("val,expect,errors", [(True, True, 0), (1, True, 0), (False, False, 0), (0, False, 0), ("no", False, 1), (2, False, 1),
                                               (None, False, 1), (0.5, False, 1)])
def test_the_kill_switch_of_the_truck(cfg, log, val, expect, errors):
  cfg({"lightning": {"stop_go_handoff": val, "launch_accel": .5}})
  t = truck()
  assert t.stop_go_handoff is expect and t.gentle_launch_accel(0.) == .5, "the rest of the section still counts"
  assert len([e for e in log.at("error") if "stop_go_handoff" in e]) == errors


@pytest.mark.parametrize("doc", ["not json", '{"lightning": [1]}', '{"lightning": {"launch_accel": "x"}}', "[]"])
def test_a_corrupt_file_turns_it_off_on_the_truck_too(cfg, log, doc):
  cfg(doc)
  assert truck().stop_go_handoff is False and log.at("error")


def test_a_directory_in_place_of_the_file_turns_it_off_on_the_truck_too(cfg, tmp_path, monkeypatch, log):
  monkeypatch.setattr(pv, "CURVE_CONFIG_PATH", str(tmp_path))
  assert truck().stop_go_handoff is False and log.at("error")


def _reload(t, cfg_writer, doc, now):
  path = cfg_writer(doc)
  st = os.stat(path)
  os.utime(path, ns=(st.st_atime_ns, st.st_mtime_ns + 5_000_000_000))
  return t.refresh_curve_brain_cfg(now)


def test_hot_reload_flips_it_within_the_poll_interval(cfg, log):
  cfg(None)
  t = tesla()
  assert t.stop_go_handoff is True
  assert _reload(t, cfg, {"tesla": {"stop_go_handoff": False}}, t._tesla_cfg_poll + 1.0) is True
  assert t.stop_go_handoff is False
  ev = [m for lvl, m in log.lines if lvl == "event"]
  assert "curve_brain_cfg_reload" in ev
  assert _reload(t, cfg, {"tesla": {"stop_go_handoff": True}}, t._tesla_cfg_poll + 1.0) is True
  assert t.stop_go_handoff is True


def test_a_typo_mid_drive_keeps_the_last_good_value(cfg, log):
  cfg({"tesla": {"stop_go_handoff": False}})
  t = tesla()
  assert _reload(t, cfg, {"tesla": {"stop_go_handoff": "flase"}}, t._tesla_cfg_poll + 1.0) is False
  assert t.stop_go_handoff is False                                                  # the last good value, not the default (True)
  assert any("NOT applied" in e for e in log.at("error"))


def test_a_rejected_reload_names_the_db_first_in_the_log(cfg, log):
  cfg({"tesla": {"stop_go_handoff": False}})
  t = tesla()
  _reload(t, cfg, {"tesla": {"stop_go_handoff": "flase"}}, t._tesla_cfg_poll + 1.0)
  assert any("stop_go=False" in e for e in log.at("error"))


def test_the_switch_is_independent_of_the_vtsc_switches(cfg):
  cfg({"tesla": {"stop_go_handoff": False}})
  t = tesla()
  assert t.stop_go_handoff is False and t.vtsc_db_first is True and t.vtsc_release_later is True and t.vtsc_hold_envelope is True
  cfg({"tesla": {"vtsc_release_later": False, "vtsc_notch_vego": False, "vtsc_hold_envelope": False, "vtsc_db_first": False}})
  assert tesla().stop_go_handoff is True


def test_the_planners_quiet_reload_applies_the_change_but_logs_no_event(cfg, log):
  """Review F6: the planner's own PnwVehicle re-reads the file VTSC's instance also reads (same process); only one of them logs the event."""
  cfg(None)
  t = tesla()
  assert _reload_quiet(t, cfg, {"tesla": {"stop_go_handoff": False}}, t._tesla_cfg_poll + 1.0) is True
  assert t.stop_go_handoff is False
  assert "curve_brain_cfg_reload" not in [m for lvl, m in log.lines if lvl == "event"]


def _reload_quiet(t, cfg_writer, doc, now):
  path = cfg_writer(doc)
  st = os.stat(path)
  os.utime(path, ns=(st.st_atime_ns, st.st_mtime_ns + 5_000_000_000))
  return t.refresh_curve_brain_cfg(now, log_event=False)


def test_a_quiet_reload_still_logs_a_rejected_config(cfg, log):
  cfg({"tesla": {"stop_go_handoff": False}})
  t = tesla()
  _reload_quiet(t, cfg, {"tesla": {"stop_go_handoff": "flase"}}, t._tesla_cfg_poll + 1.0)
  assert any("NOT applied" in e for e in log.at("error"))


def test_the_switch_of_the_truck_is_read_again_while_it_stays_on(cfg, log):
  """Parked and charging, openpilot never restarts."""
  cfg(None)
  t = truck()
  now = t._tesla_cfg_poll
  for n, (doc, on) in enumerate((({"lightning": {"stop_go_handoff": False}}, False), ({"lightning": {}}, True), ("not json", False),
                                 ({"lightning": {"stop_go_handoff": True, "launch_accel": .3}}, True)), 1):
    _reload(t, cfg, doc, now + 10. * n)
    assert t.stop_go_handoff is on, doc
  assert t.gentle_launch_accel(0.) == .6, "the rest of the section still waits for a start"
  stock = truck(op_long=False)
  _reload(stock, cfg, {"lightning": {"stop_go_handoff": True}}, stock._tesla_cfg_poll + 10.)
  assert stock.stop_go_handoff is False
