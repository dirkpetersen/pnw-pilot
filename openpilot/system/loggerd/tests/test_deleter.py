import errno
import json
import os
import time
import threading
from collections import namedtuple
from pathlib import Path
from collections.abc import Sequence

import pytest

import openpilot.selfdrive.car.accdrop_pnw as accdrop_pnw
import openpilot.selfdrive.selfdrived.alertmanager as alertmanager
import openpilot.system.loggerd.deleter as deleter
import openpilot.system.loggerd.xattr_cache as xattr_cache
from openpilot.system.loggerd.uploader import UPLOAD_ATTR_NAME, UPLOAD_ATTR_VALUE
from openpilot.common.timeout import Timeout, TimeoutException
from openpilot.system.loggerd.tests.loggerd_tests_common import UploaderTestCase

Stats = namedtuple("Stats", ['f_bavail', 'f_blocks', 'f_frsize'])


class _Log:
  """cloudlog stand-in: records every message per level."""
  def __init__(self):
    self.calls: dict[str, list[str]] = {}

  def __getattr__(self, level):
    return lambda msg, *a, **k: self.calls.setdefault(level, []).append(str(msg))

  def of(self, level):
    return self.calls.get(level, [])


class TestDeleter(UploaderTestCase):
  def fake_statvfs(self, d):
    return self.fake_stats

  @pytest.fixture(autouse=True)
  def _ces_log(self, tmp_path, monkeypatch):
    # every test (not only the loss ones): a deleted un-uploaded segment appends a deleterLoss record, and the
    # real CES_EVENT_LOG is the live /data/pnw telemetry log. The offroad alert goes through Params, which the
    # root conftest already isolates under OPENPILOT_PREFIX.
    self.ces_log = tmp_path / "ces_events.jsonl"
    monkeypatch.setattr(accdrop_pnw, "CES_EVENT_LOG", str(self.ces_log))
    monkeypatch.setattr(deleter.os, "statvfs", self.fake_statvfs)

  def setup_method(self):
    self.f_type = "fcamera.hevc"
    super().setup_method()
    self.fake_stats = Stats(f_bavail=0, f_blocks=10, f_frsize=4096)

  def start_thread(self):
    self.end_event = threading.Event()
    self.del_thread = threading.Thread(target=deleter.deleter_thread, args=[self.end_event])
    self.del_thread.daemon = True
    self.del_thread.start()

  def join_thread(self):
    self.end_event.set()
    self.del_thread.join()

  def test_delete(self):
    f_path = self.make_file_with_data(self.seg_dir, self.f_type, 1)

    self.start_thread()

    try:
      with Timeout(2, "Timeout waiting for file to be deleted"):
        while f_path.exists():
          time.sleep(0.01)
    finally:
      self.join_thread()

  def assertDeleteOrder(self, f_paths: Sequence[Path], timeout: int = 5) -> None:
    deleted_order = []

    self.start_thread()
    try:
      with Timeout(timeout, "Timeout waiting for files to be deleted"):
        while True:
          for f in f_paths:
            if not f.exists() and f not in deleted_order:
              deleted_order.append(f)
          if len(deleted_order) == len(f_paths):
            break
          time.sleep(0.01)
    except TimeoutException:
      print("Not deleted:", [f for f in f_paths if f not in deleted_order])
      raise
    finally:
      self.join_thread()

    assert deleted_order == f_paths, "Files not deleted in expected order"

  def test_delete_order(self):
    self.assertDeleteOrder([
      self.make_file_with_data(self.seg_format.format(0), self.f_type),
      self.make_file_with_data(self.seg_format.format(1), self.f_type),
      self.make_file_with_data(self.seg_format2.format(0), self.f_type),
    ])

  def test_delete_many_preserved(self):
    self.assertDeleteOrder([
      self.make_file_with_data(self.seg_format.format(0), self.f_type),
      self.make_file_with_data(self.seg_format.format(1), self.f_type, preserve_xattr=deleter.PRESERVE_ATTR_VALUE),
      self.make_file_with_data(self.seg_format.format(2), self.f_type),
    ] + [
      self.make_file_with_data(self.seg_format2.format(i), self.f_type, preserve_xattr=deleter.PRESERVE_ATTR_VALUE)
      for i in range(5)
    ])

  def test_delete_last(self):
    self.assertDeleteOrder([
      self.make_file_with_data(self.seg_format.format(1), self.f_type),
      self.make_file_with_data(self.seg_format2.format(0), self.f_type),
      self.make_file_with_data(self.seg_format.format(0), self.f_type, preserve_xattr=deleter.PRESERVE_ATTR_VALUE),
      self.make_file_with_data("boot", self.seg_format[:-4]),
      self.make_file_with_data("crash", self.seg_format2[:-4]),
    ])

  def test_preserve_set_by_another_process_is_not_stale(self):
    """rule2fixes2pnw: loggerd sets user.preserve from ANOTHER process. A cached read memoised the first "not set"
    for the life of the deleter, so a segment preserved after that first sweep was deleted as an ordinary one."""
    seg = self.seg_format.format(0)
    older = self.make_file_with_data(seg, self.f_type)
    newer = self.make_file_with_data(self.seg_format.format(1), self.f_type)
    assert not deleter.has_preserve_xattr(seg)                              # first read: not set (a cache would memo it)
    assert xattr_cache.getxattr(str(older.parent), deleter.PRESERVE_ATTR_NAME) is None
    os.setxattr(str(older.parent), deleter.PRESERVE_ATTR_NAME, deleter.PRESERVE_ATTR_VALUE)  # raw: bypasses the cache
    assert deleter.has_preserve_xattr(seg), "stale cached preserve state"
    assert seg in deleter.get_preserved_segments([seg, self.seg_format.format(1)])
    self.assertDeleteOrder([newer, older])                                  # the preserved (older) segment goes LAST

  def test_no_delete_when_available_space(self):
    f_path = self.make_file_with_data(self.seg_dir, self.f_type)

    block_size = 4096
    available = (10 * 1024 * 1024 * 1024) / block_size  # 10GB free
    self.fake_stats = Stats(f_bavail=available, f_blocks=10, f_frsize=block_size)

    self.start_thread()
    start_time = time.monotonic()
    while f_path.exists() and time.monotonic() - start_time < 2:
      time.sleep(0.01)
    self.join_thread()

    assert f_path.exists(), "File deleted with available space"

  def test_no_delete_with_lock_file(self):
    f_path = self.make_file_with_data(self.seg_dir, self.f_type, lock=True)

    self.start_thread()
    start_time = time.monotonic()
    while f_path.exists() and time.monotonic() - start_time < 2:
      time.sleep(0.01)
    self.join_thread()

    assert f_path.exists(), "File deleted when locked"

  # deleterloss2pnw: upload state is read UNCACHED, and destroying un-uploaded data is VISIBLE
  # (offroad alert + ces_events record), never only a swaglog line.
  @pytest.fixture
  def loss(self, monkeypatch):
    self.log = _Log()
    monkeypatch.setattr(deleter, "cloudlog", self.log)

  def run_until_deleted(self, paths):
    self.start_thread()
    try:
      with Timeout(5, "Timeout waiting for files to be deleted"):
        while any(p.exists() for p in paths):
          time.sleep(0.01)
    finally:
      self.join_thread()

  def records(self):
    if not self.ces_log.exists():
      return []
    return [json.loads(line) for line in self.ces_log.read_text().splitlines()]

  def alert(self):
    return self.params.get(deleter.LOSS_ALERT)

  def test_uploaded_since_start_is_not_stale(self, loss):
    # The uploader sets user.upload in ANOTHER process: this process's xattr_cache never hears about it.
    f = self.make_file_with_data(self.seg_dir, self.f_type)
    assert deleter.has_unuploaded_firehose(self.seg_dir)
    assert xattr_cache.getxattr(str(f), UPLOAD_ATTR_NAME) is None   # the memo a cached read would keep
    os.setxattr(str(f), UPLOAD_ATTR_NAME, UPLOAD_ATTR_VALUE)       # raw: bypasses this process's cache
    assert not deleter.has_unuploaded_firehose(self.seg_dir), "stale cached upload state"

  def test_unuploaded_deletion_raises_alert_and_record(self, loss):
    f = self.make_file_with_data(self.seg_dir, self.f_type)
    size = f.stat().st_size
    self.run_until_deleted([f])
    a = self.alert()
    assert a is not None and a["extra"].startswith("0 segments' logs lost, 1 HD-stripped")
    recs = self.records()
    assert len(recs) == 1
    r = recs[0]
    assert (r["ev"], r["seg"], r["files"], r["bytes"], r["kind"], r["n_log"], r["n_hd"]) == \
        ("deleterLoss", self.seg_dir, [self.f_type], size, deleter.KIND_HD, 0, 1)
    assert any("UN-UPLOADED" in m for m in self.log.of("error"))

  def test_skip_listed_only_does_not_alert(self, loss):
    self.params.put_bool("SkipWideCameraUpload", True, block=True)
    up = self.make_file_with_data(self.seg_dir, "fcamera.hevc", upload_xattr=UPLOAD_ATTR_VALUE)
    wide = self.make_file_with_data(self.seg_dir, "ecamera.hevc")
    self.run_until_deleted([up, wide])
    assert self.alert() is None
    assert self.records() == []
    # the full-set swaglog alarm is unchanged: the wide video still never reached the backend
    assert any("UN-UPLOADED" in m for m in self.log.of("error"))

  def test_fully_uploaded_does_not_alert(self, loss):
    f = self.make_file_with_data(self.seg_dir, self.f_type, upload_xattr=UPLOAD_ATTR_VALUE)
    self.run_until_deleted([f])
    assert self.alert() is None
    assert self.records() == []

  def test_alert_and_record_failures_do_not_stop_deletion(self, monkeypatch, loss):
    def boom(*a, **k):
      raise RuntimeError("boom")
    monkeypatch.setattr(alertmanager, "set_offroad_alert", boom)
    monkeypatch.setattr(accdrop_pnw, "append_to_ces_log", boom)
    fs = [self.make_file_with_data(self.seg_format.format(i), self.f_type) for i in range(2)]
    self.run_until_deleted(fs)
    msgs = self.log.of("exception")
    assert sum("FAILED to raise" in m for m in msgs) == 2
    assert sum("deleterLoss record" in m for m in msgs) == 2

  def test_upload_read_error_is_logged_once_per_sweep(self, monkeypatch, loss):
    # rule2fixes2pnw: has_preserve_xattr now shares getxattr_uncached, so fail only the user.upload reads this
    # test is about (user.preserve read errors have their own test below).
    real = deleter.getxattr_uncached

    def eio(path, attr_name):
      if attr_name != UPLOAD_ATTR_NAME:
        return real(path, attr_name)
      raise OSError(errno.EIO, "io error")
    monkeypatch.setattr(deleter, "getxattr_uncached", eio)
    f = self.make_file_with_data(self.seg_dir, self.f_type)
    self.run_until_deleted([f])
    errs = [m for m in self.log.of("error") if "read error" in m]
    assert len(errs) == 1 and "counted as uploaded" in errs[0]
    assert self.records() == []   # a failed read counts as uploaded (never blocks freeing space)

  # deleterrain2pnw: the deleter process is NOT restarted on crash -- anything that escapes a
  # sweep used to end it for good, after which the disk fills and recording stops.
  def test_preserve_read_error_is_logged_and_does_not_block_deletion(self, monkeypatch, loss):
    real = deleter.getxattr_uncached

    def eio(path, attr_name):
      if attr_name == deleter.PRESERVE_ATTR_NAME:
        raise OSError(errno.EIO, "io error")
      return real(path, attr_name)
    monkeypatch.setattr(deleter, "getxattr_uncached", eio)
    f = self.make_file_with_data(self.seg_dir, self.f_type, preserve_xattr=deleter.PRESERVE_ATTR_VALUE)
    self.start_thread()
    try:
      with Timeout(5, "Timeout waiting for files to be deleted"):
        while f.exists():
          time.sleep(0.01)
      assert self.del_thread.is_alive(), "deleter thread died on a user.preserve read error"
    finally:
      self.join_thread()
    errs = [m for m in self.log.of("error") if "user.preserve read error" in m]
    assert errs and "NOT preserved" in errs[0] and self.seg_dir in errs[0] and "io error" in errs[0]
    assert all(m.startswith("deleterrain2pnw: 1 user.preserve") for m in errs)   # one line per sweep, not per read
    assert not any("sweep FAILED" in m for m in self.log.of("exception"))         # handled, not a failed sweep

  def test_sweep_exception_is_logged_and_the_loop_continues(self, monkeypatch, loss):
    monkeypatch.setattr(deleter, "SWEEP_ERR_RETRY_S", 0.01)
    real = deleter.listdir_by_creation
    calls = {"n": 0}

    def flaky(d):
      calls["n"] += 1
      if calls["n"] <= 3:
        raise RuntimeError("sweep boom")
      return real(d)
    monkeypatch.setattr(deleter, "listdir_by_creation", flaky)
    f = self.make_file_with_data(self.seg_dir, self.f_type)
    self.start_thread()
    try:
      with Timeout(5, "Timeout waiting for files to be deleted"):
        while f.exists():
          time.sleep(0.01)
      assert self.del_thread.is_alive(), "deleter thread died on a failed sweep"
    finally:
      self.join_thread()
    assert calls["n"] >= 4                                     # it kept sweeping after the failures
    fails = [m for m in self.log.of("exception") if "sweep FAILED" in m]
    assert len(fails) == 1 and "1 failure(s)" in fails[0]      # throttled: 3 failures inside SWEEP_ERR_LOG_S -> 1 line

  def test_unlistable_segment_is_skipped_not_fatal(self, loss):
    if os.geteuid() == 0:
      pytest.skip("root lists a 0o000 directory")
    bad = self.make_file_with_data(self.seg_format.format(0), self.f_type)
    good = self.make_file_with_data(self.seg_format.format(1), self.f_type)
    os.chmod(bad.parent, 0)
    try:
      self.start_thread()
      try:
        with Timeout(5, "Timeout waiting for files to be deleted"):
          while good.exists():
            time.sleep(0.01)
        assert self.del_thread.is_alive()
      finally:
        self.join_thread()
    finally:
      os.chmod(bad.parent, 0o755)
    assert any(str(bad.parent) in m for m in self.log.of("exception"))   # the per-directory "issue deleting" line

  # deleterhdfirst2pnw: under disk pressure the order is 1. uploaded segments, 2. un-uploaded HD video (logs kept),
  # 3. only then whole un-uploaded segments (rlog lost).
  def _seg(self, i, files, uploaded=()):
    return {n: self.make_file_with_data(self.seg_format.format(i), n, upload_xattr=UPLOAD_ATTR_VALUE if n in uploaded else None)
            for n in files}

  def run_until(self, cond, msg="condition"):
    self.start_thread()
    try:
      with Timeout(5, f"Timeout waiting for {msg}"):
        while not cond():
          time.sleep(0.01)
    finally:
      self.join_thread()

  def test_hd_goes_before_any_unuploaded_log(self, loss):
    old = self._seg(0, ["rlog.zst", "fcamera.hevc", "ecamera.hevc", "dcamera.hevc"])
    new = self._seg(1, ["rlog.zst", "fcamera.hevc", "ecamera.hevc", "dcamera.hevc"])
    hd = [p for s in (old, new) for n, p in s.items() if n.endswith(".hevc")]
    self.run_until(lambda: not any(p.exists() for p in hd), "all HD removed")
    # the deleter thread is joined right after the last HD file; the logs must still be there
    assert old["rlog.zst"].exists() and new["rlog.zst"].exists(), "rlog destroyed while HD video existed"
    recs = self.records()
    assert recs and all(r["kind"] == deleter.KIND_HD for r in recs)
    assert sorted(f for r in recs for f in r["files"]) == ["ecamera.hevc", "ecamera.hevc", "fcamera.hevc", "fcamera.hevc"]  # no dcamera

  def test_rlog_survives_while_hd_exists_anywhere(self, loss):
    # oldest segment has no HD left; a NEWER one does -> the newer HD goes, the older rlog stays
    old = self._seg(0, ["rlog.zst"])
    new = self._seg(1, ["rlog.zst", "fcamera.hevc"])
    self.run_until(lambda: not new["fcamera.hevc"].exists(), "newer HD removed")
    assert old["rlog.zst"].exists() and new["rlog.zst"].exists()

  def test_uploaded_segments_go_before_unuploaded_hd(self, loss):
    unup = self._seg(0, ["rlog.zst", "fcamera.hevc"])
    up = self._seg(1, ["rlog.zst", "fcamera.hevc"], uploaded={"rlog.zst", "fcamera.hevc"})
    self.run_until(lambda: not up["rlog.zst"].parent.exists(), "uploaded segment removed")
    assert unup["fcamera.hevc"].exists() and unup["rlog.zst"].exists()
    assert self.records() == []

  def test_whole_segment_lost_only_when_no_hd_left_with_kind_log(self, loss):
    a = self._seg(0, ["rlog.zst", "qlog.zst"])
    b = self._seg(1, ["rlog.zst", "fcamera.hevc"])
    self.run_until(lambda: not a["rlog.zst"].parent.exists(), "oldest segment destroyed")
    assert not b["fcamera.hevc"].exists(), "HD of the newer segment must be sacrificed before the old rlog is lost"
    kinds = [(r["seg"], r["kind"]) for r in self.records()]
    assert kinds == [(self.seg_format.format(1), deleter.KIND_HD), (self.seg_format.format(0), deleter.KIND_LOG)]

  def test_uploaded_hd_in_unuploaded_segment_is_stripped_without_loss_event(self, loss):
    s = self._seg(0, ["rlog.zst", "fcamera.hevc"], uploaded={"fcamera.hevc"})
    self.run_until(lambda: not s["fcamera.hevc"].exists(), "HD removed")
    assert s["rlog.zst"].exists()
    assert self.records() == []

  def test_step_says_what_it_did(self):
    s = self._seg(0, ["rlog.zst", "fcamera.hevc"])
    seg = str(s["rlog.zst"].parent)
    assert deleter.deleter_step() == (True, seg) and s["rlog.zst"].exists() and not s["fcamera.hevc"].exists()
    assert deleter.deleter_step() == (True, seg) and not s["rlog.zst"].exists()
    assert deleter.deleter_step() == (True, None)
    self.fake_stats = Stats(f_bavail=10 * 1024 * 1024, f_blocks=10, f_frsize=4096)
    assert deleter.deleter_step() == (False, None)

  def test_clips_go_after_uploaded_and_before_unuploaded(self, loss):
    """athenad's clips folder is a copy made on request: never a reason to lose a drive that did not reach the storage."""
    unup = self._seg(0, ["rlog.zst", "fcamera.hevc"])
    up = self._seg(1, ["rlog.zst"], uploaded={"rlog.zst"})
    clip = self.make_file_with_data("clips", "a.mp4")
    assert deleter.deleter_step() == (True, str(up["rlog.zst"].parent))
    assert deleter.deleter_step() == (True, str(clip.parent))
    assert all(p.exists() for p in unup.values()) and self.records() == []

  # deleterhdfirst2pnw review fixes: separate counters, small-file gap, once-per-boot HD removal failure
  def test_alert_counts_log_lost_and_hd_stripped_separately(self, loss):
    a = self._seg(0, ["rlog.zst", "fcamera.hevc"])
    self.run_until(lambda: not a["rlog.zst"].parent.exists(), "segment destroyed")
    assert self.alert()["extra"].startswith("1 segments' logs lost, 1 HD-stripped")   # one segment is NOT counted twice as "2 segments"
    r = self.records()[-1]
    assert (r["kind"], r["n_log"], r["n_hd"]) == (deleter.KIND_LOG, 1, 1)

  def test_unuploaded_small_files_ride_in_the_record_of_a_log_loss(self, loss):
    self._seg(0, ["rlog.zst", "qlog.zst", "qcamera.ts"])
    self.run_until(lambda: not (Path(deleter.Paths.log_root()) / self.seg_format.format(0)).exists(), "segment destroyed")
    r = self.records()[-1]
    assert r["kind"] == deleter.KIND_LOG
    assert sorted(r["files"]) == ["qcamera.ts", "qlog.zst", "rlog.zst"]

  def test_only_small_files_unuploaded_is_an_error_line_but_no_alert(self, loss):
    self._seg(0, ["rlog.zst", "qlog.zst", "qcamera.ts"], uploaded={"rlog.zst"})
    self.run_until(lambda: not (Path(deleter.Paths.log_root()) / self.seg_format.format(0)).exists(), "segment destroyed")
    assert self.alert() is None and self.records() == []
    msgs = [m for m in self.log.of("error") if "small log file" in m]
    assert msgs and "qlog.zst" in msgs[0] and "qcamera.ts" in msgs[0]

  def test_unremovable_hd_file_falls_through_and_logs_once(self, monkeypatch, loss):
    deleter._hd_remove_failed.clear()
    real_remove = os.remove

    def no_hd(path, *a, **k):
      if str(path).endswith(".hevc"):
        raise OSError(errno.EPERM, "nope")
      return real_remove(path, *a, **k)
    monkeypatch.setattr(deleter.os, "remove", no_hd)
    segs = [self._seg(i, ["rlog.zst", "fcamera.hevc"]) for i in range(2)]
    self.run_until(lambda: not any(s["rlog.zst"].parent.exists() for s in segs), "whole-segment fallthrough")
    fails = [m for m in self.log.of("exception") if "cannot remove" in m]
    assert len(fails) == 2, fails          # one per distinct path, not one per 0.1 s sweep
    assert {r["kind"] for r in self.records()} == {deleter.KIND_LOG}
