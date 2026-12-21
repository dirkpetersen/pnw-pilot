"""sleep2pnw -- LOGGING ONLY: one {"ev":"dmSleep"} record per second in /data/pnw/ces_events.jsonl while the sleep counter runs.

WHY. The 0.5 sleepProb threshold is commaai's value for a newer DM model; on ours it is not validated. These records give
the data to tune it (and to see false sleep alerts before the 15-alert lockout strands the driver). dmonitoringd is a
separate process from the ces_pnw writer, and driverMonitoringState has no sleep fields (no log.capnp changes), so
dmonitoringd appends the record itself, like card's accdrop/epsref loggers.

FIELDS. spMax: max valid sleepProb in the second (null when no valid frame) · spN: valid frames · spBad: invalid
frames (NaN/inf/out of 0..1) · face: frames with a face and low pose std · aw: sleep counter (1 = fresh, <= 0 = red) ·
lvl: sleep alert level 0..3 · n1: sleep green alerts this ignition cycle (15 = lockout) · lock: DriverTooDistracted.

Only while DriverMonitoring.sleep_active (engaged, or always-on in a driving gear), so never in Park (Rule 3).
NOT A CONTROL INPUT. The write is on a daemon thread; a failure is logged loudly and counted (Rule 2).
"""
import json
import math
import threading
import time

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.accdrop_pnw import append_to_ces_log
from openpilot.selfdrive.monitoring.helpers import SleepEvidence

EV_NAME = "dmSleep"
PERIOD_S = 1.0


class SleepLogger:
  def __init__(self, write_fn=append_to_ces_log, threaded: bool = True, clock=time.monotonic):
    self._write_fn = write_fn
    self._threaded = threaded
    self._clock = clock
    self.write_errors = 0
    self._reset(None)

  def _reset(self, t0):
    self._t0 = t0
    self._sp_max = None
    self._sp_n = self._sp_bad = self._face = 0

  def step(self, dm, raw_sleep_prob: float) -> dict | None:
    """One dmonitoringd frame, after run_step. Returns the record when one is emitted (tests)."""
    if not dm.sleep_active:
      self._reset(None)
      return None
    now = self._clock()
    if self._t0 is None:
      self._t0 = now
    if math.isfinite(raw_sleep_prob) and 0. <= raw_sleep_prob <= 1.:
      self._sp_n += 1
      self._sp_max = raw_sleep_prob if self._sp_max is None else max(self._sp_max, raw_sleep_prob)
    else:
      self._sp_bad += 1
    if dm.sleep_evidence != SleepEvidence.UNKNOWN and dm.face_detected:
      self._face += 1
    if now - self._t0 < PERIOD_S:
      return None
    rec = {"t": round(time.time(), 1), "ev": EV_NAME, "v": 1,  # noqa: TID251 -- wall-clock log stamp
           "spMax": round(self._sp_max, 4) if self._sp_max is not None else None, "spN": self._sp_n, "spBad": self._sp_bad,
           "face": self._face, "aw": round(dm.awareness_sleep, 3), "lvl": dm.sleep_lvl, "n1": dm.sleep_alert_1_cnt,
           "lock": bool(dm.too_distracted)}
    self._reset(now)
    if self._threaded:
      threading.Thread(target=self._write, args=(rec,), daemon=True, name="dmsleeplog").start()
    else:
      self._write(rec)
    return rec

  def _write(self, rec: dict) -> None:
    try:
      self._write_fn(json.dumps(rec, separators=(",", ":")))
    except Exception:
      self.write_errors += 1
      cloudlog.exception(f"sleep2pnw: writing the dmSleep record FAILED ({self.write_errors}) -- sleep telemetry is NOT in ces_events")
