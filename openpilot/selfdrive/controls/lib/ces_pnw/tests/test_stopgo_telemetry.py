"""stopgo2pnw: the planner's StopGoStatus fields (eng, lAct, e2eStop, mpcA, mpcStop, stopHand, stopHandWhy) must reach ces_events.

ces_pnw cherry-picks mem-param keys, so a field that is published but not read here evaporates (VTSCStatus / waysel2pnw lesson). Pinned at both
ends: _read_map ingests exactly STOPGO_TELE_KEYS, and the real _event_record carries them on the tick AND the CES-off steer record.
"""
import inspect
import json
import logging
import math
import time
from collections import deque

import pytest

from openpilot.selfdrive.controls.lib.ces_pnw import ces_pnw as m
from openpilot.selfdrive.controls.lib.ces_pnw.tests.test_ces_record_fields import _record
from openpilot.selfdrive.controls.lib.ces_pnw.tests.test_curvelead2pnw import FakeCP

BLOB = {"eng": True, "lAct": True, "e2eStop": True, "mpcA": 0.55, "mpcStop": False, "stopHand": True, "stopHandWhy": "handoff", "junk": 1,
        "ssa": {"lift": 0.3, "why": "", "ev": {"n": 2, "stopT": 4.5}},   # ssashadow2pnw: nested, must arrive whole
        "auto": {"go": "green", "ford": 9.1},   # autostart2pnw
        "gapSet": 3, "gapOk": True, "gapT": 1.6,   # fordgap2pnw
        "stopNear": {"on": True, "nearer": 3.5, "why": "", "stop": {"n": 1, "rest": 2.6, "why": {"wait": 0.5}}, "set": {"gap1_ft": 6.0}},   # stopnear2pnw
        "follow": {"on": True, "why": "", "a": -0.2, "need": 0.1},   # followgap2pnw
        "fullStop": {"on": True, "state": "stop", "n": 1, "end": ""},   # fullstop3pnw
        "sonar": {"d": 2.4, "hold": True, "block": True, "n": 1, "stuck": False}}   # usshold3pnw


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
  assert set(BLOB) - {"junk"} == set(m.STOPGO_TELE_KEYS), "a field of the planner would be lost in /dev/shm"
  assert g._stopgo_tele["ssa"] == BLOB["ssa"]
  assert g._stopgo_tele["mpcA"] == 0.55 and g._stopgo_tele["stopHand"] is True and g._stopgo_tele["stopHandWhy"] == "handoff"


def _would(*records, tele=True):
  """Each record read twice in a row. -> the wouldStart lines, the log. The tick fields must live on."""
  cls = next(o for o in vars(m).values() if inspect.isclass(o) and hasattr(o, "_read_map"))
  g, lines, errors = _read_map(None), [], []
  g._would_start, g._append_event, g._car = None, lines.append, "truck"
  g._would_start_after = time.monotonic() - 100.0
  g._would_start_line = cls._would_start_line.__get__(g)
  with pytest.MonkeyPatch.context() as mp:
    mp.setattr(m.cloudlog, "error", errors.append)
    mp.setattr(m.cloudlog, "warning", errors.append)
    for r in records:
      for _ in range(2):
        g.mem_params = _Mem(json.dumps(BLOB | {"wouldStart": r}))
        cls._read_map.__get__(g)()
        assert set(g._stopgo_tele) == set(m.STOPGO_TELE_KEYS) and g._stopgo_tele["mpcA"] == 0.55
  return [x for x in lines if x["ev"] == "wouldStart"], [e for e in errors if "wouldStart" in e]


NOW = time.time()  # noqa: TID251 -- a wall clock that is set


def _rec(start=NOW, age=1.0):
  return {"start": start, "s": [[0.0, 9.1, None, 1.0, 0.9, 0.0, 1, 0]], "mono": time.monotonic() - age}


def test_the_trucks_would_start_becomes_one_line():
  assert "wouldStart" not in m.STOPGO_TELE_KEYS, "not in every tick record"
  lines, errors = _would(None, _rec(), None, _rec(NOW + 60), None)
  assert [(x["start"], x["s"], x["car"]) for x in lines] == [(t, _rec()["s"], "truck") for t in (NOW, NOW + 60)]
  assert not {"lat", "lon", "clockBad"} & set(lines[0]) and not errors


def test_a_would_start_of_the_drive_before_is_refused_and_says_so():
  lines, log = _would(_rec(age=101.0), _rec() | {"mono": math.nan})
  assert lines == [] and len(log) == 2 and all("refused" in x for x in log)


def test_every_would_start_of_this_drive_is_written():
  """Round 5: mono was rounded up, so half of the records came from the future and were lost."""
  lines, log = _would(*(_rec(NOW + n, age=age) for n, age in enumerate((99.0, 31.0, 0.0, -0.01, -0.09))))
  assert len(lines) == 5 and log == []


def test_the_start_of_the_controller_is_the_limit():
  before = time.monotonic()
  assert before <= m.CESController(FakeCP("TOYOTA_COROLLA", "toyota", False))._would_start_after <= time.monotonic()


def test_a_would_start_before_the_clock_is_set_says_so():
  (line,), _ = _would(_rec(start=1000.0))
  assert line["clockBad"] is True


@pytest.mark.parametrize("bad", [5, "x", [1], {}, {"mono": "x"}])
def test_a_broken_would_start_is_logged_once_and_the_rest_lives_on(bad):
  lines, errors = _would(bad, _rec())
  assert len(lines) == 1 and len(errors) == 1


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
