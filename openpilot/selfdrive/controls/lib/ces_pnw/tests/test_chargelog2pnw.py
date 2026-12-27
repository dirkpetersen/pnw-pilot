"""chargelog2pnw: the {"ev": "batt"} ces_events records (battlog.py + CESController._batt_step)."""
import threading
from types import SimpleNamespace

from opendbc.car.structs import car
from openpilot.selfdrive.controls.lib.ces_pnw import battlog as bl
from openpilot.selfdrive.controls.lib.ces_pnw import ces_pnw as m
from openpilot.selfdrive.controls.lib.ces_pnw.park_tick_gate import ParkTickGate

NOW = 1.8e9
TESLA = {"socPct": 45.5, "chgKwh": 32567.306, "dchgKwh": 31060.195, "remKwh": 41.6, "fullKwh": 91.3, "why": {}}


class Mem:
  def __init__(self, **store):
    self.store = store

  def get(self, key, return_default=False):
    return self.store.get(key)


class Broken:
  def get(self, key, return_default=False):
    raise RuntimeError("shm gone")


def gear(name):
  cs = car.CarState.new_message()
  cs.gearShifter = name
  return cs.gearShifter


class TestFields:
  def test_fresh_reading_passes_through_without_ts_and_why(self):
    f = bl.batt_fields(Mem(BattStatus={"ts": NOW - 1, **TESLA}), everdrive=False, now_wall=NOW)
    assert f == {"batt": {k: v for k, v in TESLA.items() if k != "why"}}

  def test_no_publisher_is_null_with_the_reason(self):
    assert bl.batt_fields(Mem(), everdrive=False, now_wall=NOW) == {"batt": None, "battWhy": "absent"}

  def test_stale_is_null_never_the_last_number(self):
    f = bl.batt_fields(Mem(BattStatus={"ts": NOW - 60, **TESLA}), everdrive=False, now_wall=NOW)
    assert f == {"batt": None, "battWhy": "stale60s"}

  def test_the_producers_field_reasons_reach_the_record(self):
    f = bl.batt_fields(Mem(BattStatus={"ts": NOW, "socPct": None, "why": {"socPct": "range"}}), False, now_wall=NOW)
    assert f == {"batt": {"socPct": None}, "battWhy": {"socPct": "range"}}

  def test_an_unreadable_store_says_so(self):
    f = bl.batt_fields(Broken(), everdrive=True, now_wall=NOW)
    assert f["battWhy"] == "unreadable:RuntimeError" and f["edWhy"] == "unreadable:RuntimeError"

  def test_everdrive_fields_only_with_the_capability(self):
    mem = Mem(BattStatus={"ts": NOW, "socPct": 53.46, "why": {}},
              EverDriveStatus={"ts": NOW, "acKw": 7.62, "acV": 240.1, "genState": "off", "rangeKm": 200.0})
    assert "ed" not in bl.batt_fields(mem, everdrive=False, now_wall=NOW)
    f = bl.batt_fields(mem, everdrive=True, now_wall=NOW)
    assert f == {"batt": {"socPct": 53.46}, "ed": {"acKw": 7.62, "acV": 240.1, "genState": "off"}}

  def test_a_quiet_everdrive_is_null_with_the_reason_and_the_soc_still_logs(self):
    f = bl.batt_fields(Mem(BattStatus={"ts": NOW, "socPct": 53.46, "why": {}}), everdrive=True, now_wall=NOW)
    assert f == {"batt": {"socPct": 53.46}, "ed": None, "edWhy": "absent"}


  def test_a_null_the_producer_did_not_explain_still_gets_a_reason(self):
    f = bl.batt_fields(Mem(BattStatus={"ts": NOW, "socPct": None, "chgKwh": 1.0}), False, now_wall=NOW)
    assert f == {"batt": {"socPct": None, "chgKwh": 1.0}, "battWhy": {"socPct": "nullNoReason"}}

  def test_a_null_everdrive_field_gets_a_reason(self):
    mem = Mem(BattStatus={"ts": NOW, "socPct": 53.46, "why": {}},
              EverDriveStatus={"ts": NOW, "acKw": None, "acV": 240.1, "genState": "off"})
    f = bl.batt_fields(mem, everdrive=True, now_wall=NOW)
    assert f["ed"] == {"acKw": None, "acV": 240.1, "genState": "off"} and f["edWhy"] == {"acKw": "nullNoReason"}

  def test_a_car_without_the_capability_says_unsupported_and_reads_nothing(self):
    f = bl.batt_fields(Broken(), everdrive=False, battery_status=False, now_wall=NOW)
    assert f == {"batt": None, "battWhy": "unsupported"}


class TestSchedule:
  def test_parked_writes_once_a_minute_from_the_first_tick(self):
    s = bl.BattSchedule()
    out = [s.step(True, False, 1000.0 + i) for i in range(181)]
    assert [i for i, w in enumerate(out) if w] == [0, 60, 120, 180]
    assert set(filter(None, out)) == {"park"}

  def test_a_drive_has_one_start_and_one_end(self):
    s = bl.BattSchedule()
    assert s.step(False, True, 0.0) is None and s.start_pending
    assert s.start_due(True, 1.0) and not s.start_pending
    assert all(s.step(False, True, t) is None for t in range(2, 100))
    assert s.step(True, False, 100.0) == "driveEnd"
    assert s.step(True, False, 101.0) is None
    assert s.step(True, False, 160.0) == "park"

  def test_the_start_record_waits_for_a_reading_then_goes_anyway(self):
    s = bl.BattSchedule()
    s.step(False, True, 0.0)
    assert not s.start_due(False, bl.START_WAIT_S - 1)
    assert s.start_due(False, bl.START_WAIT_S)

  def test_an_unknown_gear_is_not_a_drive(self):
    s = bl.BattSchedule()
    assert s.step(False, False, 0.0) is None and not s.start_pending and not s.driving


def make_controller(mem, everdrive=False):
  c = m.CESController.__new__(m.CESController)
  c._park_gate = ParkTickGate()
  c._park_gate_on = True
  c._park_err_t, c._park_err_n = None, 0
  c._batt_sched = bl.BattSchedule()
  c._batt_err_t, c._batt_err_n = None, 0
  c._car = "TESLA_MODEL_S_HW3"
  c._veh = SimpleNamespace(everdrive=everdrive, battery_status=True)
  c.mem_params = mem
  c.captured = []
  c._append_event = c.captured.append
  c._enqueue_event = lambda item: True
  return c


def run(c, g, v_ego, t0, secs, monkeypatch):
  for i in range(secs):
    monkeypatch.setattr(m.time, "time", lambda: NOW)
    c._gear, c._gear_name, c._v_ego_raw = gear(g), g, v_ego
    c._park_decision(t0 + i)
  return [r for r in c.captured if r["ev"] == "batt"]


class TestTheController:
  def test_a_charging_stop_between_two_drives(self, monkeypatch):
    mem = Mem(BattStatus={"ts": NOW, **TESLA})
    c = make_controller(mem)
    run(c, "drive", 20.0, 0, 600, monkeypatch)
    run(c, "park", 0.0, 600, 125, monkeypatch)
    recs = run(c, "drive", 5.0, 725, 10, monkeypatch)
    assert [r["why"] for r in recs] == ["driveStart", "driveEnd", "park", "park", "driveStart"]
    end = recs[1]
    assert end["car"] == "TESLA_MODEL_S_HW3" and end["gear"] == "park"
    assert end["batt"]["chgKwh"] == 32567.306 and end["batt"]["dchgKwh"] == 31060.195 and end["batt"]["socPct"] == 45.5
    assert "ed" not in end

  def test_no_reading_still_writes_the_start_record_with_the_reason(self, monkeypatch):
    c = make_controller(Mem())
    recs = run(c, "drive", 20.0, 0, int(bl.START_WAIT_S) + 2, monkeypatch)
    assert len(recs) == 1 and recs[0]["why"] == "driveStart"
    assert recs[0]["batt"] is None and recs[0]["battWhy"] == "absent"

  def test_a_failure_is_logged_and_never_reaches_the_gate(self, monkeypatch):
    c = make_controller(Mem())
    c._batt_sched = None                      # any defect inside the step
    logged = []
    monkeypatch.setattr(m.cloudlog, "exception", lambda msg: logged.append(msg))
    c._gear, c._gear_name, c._v_ego_raw = gear("park"), "park", 0.0
    assert c._park_decision(0.0) == "log"
    assert len(logged) == 1 and "battery record failed" in logged[0]

  def test_a_boot_with_the_gear_still_unknown_is_not_a_drive(self, monkeypatch):
    # The Lightning's gear decodes `unknown` until its frame arrives: a charging truck at boot is not a drive.
    c = make_controller(Mem(BattStatus={"ts": NOW, "socPct": 53.46, "why": {}}), everdrive=True)
    run(c, "unknown", 0.0, 0, 5, monkeypatch)
    recs = run(c, "park", 0.0, 5, 61, monkeypatch)
    assert [r["why"] for r in recs] == ["park", "park"]
    assert recs[0]["batt"] == {"socPct": 53.46} and recs[0]["edWhy"] == "absent"


class TestDurable:
  """The Tesla can lose power with no shutdown: each batt record is fsynced at once, on the writer thread."""

  def test_each_batt_record_is_fsynced_on_the_writer_thread_after_it_is_written(self, tmp_path, monkeypatch):
    log = tmp_path / "ces_events.jsonl"
    monkeypatch.setattr(m, "CES_EVENT_LOG", str(log))
    synced = []
    real_fsync = m.os.fsync

    def spy(fd):
      synced.append((threading.current_thread().name, log.read_text() if log.exists() else ""))
      real_fsync(fd)
    monkeypatch.setattr(m.os, "fsync", spy)
    c = make_controller(Mem(BattStatus={"ts": NOW, **TESLA}))
    del c._append_event, c._enqueue_event      # the real queue and writer thread
    c._event_log_ok, c._append_fail = True, 0
    try:
      run(c, "park", 0.0, 0, 1, monkeypatch)
      assert c.flush_events(5.0)
    finally:
      c.close_events(2.0)
    assert synced, "no fsync after the batt record"
    assert {t for t, _ in synced} == {"ces_events_writer"}
    assert '"why": "park"' in synced[0][1]      # the file already held the record when it was synced
    assert len(synced) == 2                     # the file and its directory

  def test_a_failing_sync_is_logged_not_raised(self, tmp_path, monkeypatch):
    errors = []
    monkeypatch.setattr(m.cloudlog, "error", lambda msg: errors.append(msg))
    assert m.fsync_event_log(str(tmp_path / "missing" / "ces_events.jsonl")) is False
    assert len(errors) == 1 and "fsync FAILED" in errors[0]


class TestNoSyncWithoutALine:
  """Review finding 2: an fsync is queued only behind a line that was actually queued."""

  def queued(self, monkeypatch, log_ok):
    c = make_controller(Mem(BattStatus={"ts": NOW, **TESLA}))
    del c._append_event                       # the real one: serialise + enqueue
    c._event_log_ok, c._ev_drops = log_ok, 0
    items = []
    c._enqueue_event = lambda item: items.append(item) or True
    run(c, "park", 0.0, 0, 1, monkeypatch)
    return items

  def test_a_written_record_is_followed_by_a_sync(self, monkeypatch):
    items = self.queued(monkeypatch, True)
    assert len(items) == 2 and '"ev": "batt"' in items[0] and items[1] is m._EV_FSYNC

  def test_no_line_no_sync(self, monkeypatch):
    assert self.queued(monkeypatch, False) == []
