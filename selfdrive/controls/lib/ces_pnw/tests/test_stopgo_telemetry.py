"""stopgo2pnw: the planner's StopGoStatus fields (eng, lAct, e2eStop, mpcA, mpcStop, stopHand, stopHandWhy) must reach ces_events.

ces_pnw cherry-picks mem-param keys, so a field that is published but not read here evaporates (VTSCStatus / waysel2pnw lesson). Pinned at both
ends: _read_map ingests exactly STOPGO_TELE_KEYS, and the real _event_record carries them on the tick AND the CES-off steer record.
"""
import inspect
import json
import logging
from collections import deque

from openpilot.selfdrive.controls.lib.ces_pnw import ces_pnw as m
from openpilot.selfdrive.controls.lib.ces_pnw.tests.test_ces_record_fields import _record

BLOB = {"eng": True, "lAct": True, "e2eStop": True, "mpcA": 0.55, "mpcStop": False, "stopHand": True, "stopHandWhy": "handoff", "junk": 1,
        "ssa": {"lift": 0.3, "why": "", "ev": {"n": 2, "stopT": 4.5}},   # ssashadow2pnw: nested, must arrive whole
        "gapSet": 3, "gapOk": True, "gapT": 1.6}   # fordgap2pnw


class _Mem:
  def __init__(self, blob):
    self._d = {"StopGoStatus": blob}

  def get(self, key, return_default=False):
    return self._d.get(key)


def _read_map(blob):
  cls = next(o for o in vars(m).values() if inspect.isclass(o) and hasattr(o, "_read_map"))

  class Stub:
    def __getattr__(self, n):
      return None

  g = Stub()
  g.mem_params = _Mem(blob)
  g._toggles = {"curves": True}
  g._vtsc_tele = {}
  g._bearing_hist = deque(maxlen=8)
  cls._read_map.__get__(g)()
  return g


def test_read_map_ingests_exactly_the_listed_keys():
  g = _read_map(json.dumps(BLOB))
  assert set(g._stopgo_tele) == set(m.STOPGO_TELE_KEYS)
  assert g._stopgo_tele["ssa"] == BLOB["ssa"]
  assert g._stopgo_tele["mpcA"] == 0.55 and g._stopgo_tele["stopHand"] is True and g._stopgo_tele["stopHandWhy"] == "handoff"


def test_the_trucks_would_start_becomes_one_line():
  would = {"start": 1.5, "gap": 9.1, "gas": 0.8, "rolls": None}
  g = _read_map(json.dumps(BLOB | {"wouldStart": would}))
  assert not any("would" in k.lower() for k in g._stopgo_tele), "not in every tick record"
  lines = []
  g._would_start, g._append_event = None, lines.append
  read = next(o for o in vars(m).values() if inspect.isclass(o) and hasattr(o, "_read_map"))._read_map.__get__(g)
  g.mem_params = _Mem(BLOB | {"wouldStart": None})
  read()
  for start in (1.5, 1.5, 1.5, 99.0, 99.0):
    g.mem_params = _Mem(json.dumps(BLOB | {"wouldStart": would | {"start": start}}))
    read()
  lines = [x for x in lines if x["ev"] == "wouldStart"]
  assert [(x["ev"], x["start"], x["gap"], x["rolls"]) for x in lines] == [("wouldStart", 1.5, 9.1, None), ("wouldStart", 99.0, 9.1, None)]
  assert not {"lat", "lon"} & set(lines[0])


def test_absent_blob_is_null_telemetry_not_an_error(caplog):
  g = _read_map(None)
  assert g._stopgo_tele == {}


def test_an_unreadable_blob_is_logged():
  from openpilot.common.swaglog import cloudlog

  class H(logging.Handler):
    def __init__(self):
      super().__init__(level=logging.DEBUG)
      self.r = []

    def emit(self, rec):
      self.r.append(rec)
  h = H()
  cloudlog.addHandler(h)
  try:
    g = _read_map("{not json")
  finally:
    cloudlog.removeHandler(h)
  assert g._stopgo_tele == {}
  assert any("StopGoStatus read FAILED" in r.getMessage() for r in h.r)


def test_the_tick_record_carries_the_fields():
  rec = _record(_stopgo_tele={k: BLOB[k] for k in m.STOPGO_TELE_KEYS})
  for k in m.STOPGO_TELE_KEYS:
    assert rec[k] == BLOB[k], k


def test_the_steer_record_source_also_carries_them():
  src = inspect.getsource(m)
  assert src.count('**(getattr(self, "_stopgo_tele", None) or {})') == 2     # tick/adopt record + CES-off steer record
