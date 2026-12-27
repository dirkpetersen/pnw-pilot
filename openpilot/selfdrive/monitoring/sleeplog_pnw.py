"""sleep2pnw -- LOGGING ONLY: one {"ev":"dmSleep"} record per second in /data/pnw/ces_events.jsonl while the sleep counter runs.

WHY. The 0.5 sleepProb threshold is commaai's value for a newer DM model; on ours it is not validated. These records give
the data to tune it (and to see false sleep alerts before the 15-alert lockout strands the driver). dmonitoringd is a
separate process from the ces_pnw writer, and driverMonitoringState does not have the raw sleepProb, so
dmonitoringd appends the record itself, like card's accdrop/epsref loggers.

FIELDS. spMax: max valid sleepProb in the second over frames with a face and low pose std, the only frames the
sleep counter uses (null when none) · spN: those frames · spBad: invalid frames (NaN/inf/out of 0..1) ·
asleepN: ASLEEP-evidence frames · drop: records dropped so far (writer still busy) ·
face: frames with a face and low pose std · aw: sleep counter (1 = fresh, <= 0 = red) ·
lvl: sleep alert level 0..3 · n1: sleep green alerts this ignition cycle (15 = lockout) · lock: driver monitoring lockout ·
off: DisableSleepDetection is ON (the counter does not run: aw 1, lvl 0, n1 frozen; spMax/spN/asleepN are the raw evidence).

Only in frames where run_step ran AND DriverMonitoring.sleep_active (engaged, or always-on in a driving gear), so never
in Park (Rule 3), and never from stale DM state.
NOT A CONTROL INPUT. ONE persistent daemon writer thread (not realtime, drop_realtime) reads a bounded queue; when the
queue is full (storage stall) the record is dropped, counted and logged (Rule 2). A write failure is logged and counted.
"""
import json
import math
import queue
import threading
import time

from openpilot.common.realtime import drop_realtime
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.accdrop_pnw import append_to_ces_log
from openpilot.selfdrive.monitoring.policy_pnw import SleepEvidence

EV_NAME = "dmSleep"
PERIOD_S = 1.0
QUEUE_MAX = 5  # records waiting for the writer; more than this (a long /data stall) are dropped and counted


class SleepLogger:
  def __init__(self, write_fn=append_to_ces_log, threaded: bool = True, clock=time.monotonic):
    self._write_fn = write_fn
    self._threaded = threaded
    self._clock = clock
    self.write_errors = 0
    self.dropped = 0
    self._q = queue.Queue(maxsize=QUEUE_MAX)
    self._writer = None
    self._reset(None)

  def _reset(self, t0):
    self._t0 = t0
    self._sp_max = None
    self._sp_n = self._sp_bad = self._face = self._asleep = 0

  def step(self, dm, raw_sleep_prob: float, active: bool = True) -> dict | None:
    """One dmonitoringd frame. `active` = run_step ran in this frame. Returns the record when one is emitted (tests)."""
    if not (active and dm.sleep_active):
      self._reset(None)
      return None
    now = self._clock()
    if self._t0 is None:
      self._t0 = now
    if not (math.isfinite(raw_sleep_prob) and 0. <= raw_sleep_prob <= 1.):
      self._sp_bad += 1
    elif dm.sleep_evidence != SleepEvidence.UNKNOWN:
      # Carbon 5: a no-face / high-std frame still has a sleepProb, but it is not conditioned on a face: not in spMax
      self._sp_n += 1
      self._sp_max = raw_sleep_prob if self._sp_max is None else max(self._sp_max, raw_sleep_prob)
    if dm.sleep_evidence != SleepEvidence.UNKNOWN and dm.face_detected:
      self._face += 1
    if dm.sleep_evidence == SleepEvidence.ASLEEP:
      self._asleep += 1
    if now - self._t0 < PERIOD_S:
      return None
    rec = {"t": round(time.time(), 1), "ev": EV_NAME, "v": 1,  # noqa: TID251 -- wall-clock log stamp
           "spMax": round(self._sp_max, 4) if self._sp_max is not None else None, "spN": self._sp_n, "spBad": self._sp_bad,
           "asleepN": self._asleep, "drop": self.dropped,
           "face": self._face, "aw": round(dm.sleep_counter.awareness, 3), "lvl": dm.sleep_lvl, "n1": dm.sleep_alert_1_cnt,
           "lock": bool(dm.lockout_active), "off": bool(dm.sleep_disabled)}
    self._reset(now)
    if self._threaded:
      if self._writer is None:
        self._writer = threading.Thread(target=self._run_writer, daemon=True, name="dmsleeplog")
        self._writer.start()
      try:
        self._q.put_nowait(rec)
      except queue.Full:
        self.dropped += 1
        if self.dropped == 1 or self.dropped % 60 == 0:
          cloudlog.error(f"sleep2pnw: dmSleep writer queue full, record dropped ({self.dropped} so far)")
        return None
    else:
      self._write(rec)
    return rec

  def _run_writer(self) -> None:
    drop_realtime()  # dmonitoringd is SCHED_FIFO; file writes must not run at its priority
    while True:
      self._write(self._q.get())
      self._q.task_done()

  def _write(self, rec: dict) -> None:
    try:
      self._write_fn(json.dumps(rec, separators=(",", ":")))
    except Exception:
      self.write_errors += 1
      cloudlog.exception(f"sleep2pnw: writing the dmSleep record FAILED ({self.write_errors}) -- sleep telemetry is NOT in ces_events")
