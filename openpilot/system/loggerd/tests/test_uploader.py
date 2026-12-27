import os
import time
import threading
import logging
import json
import pytest
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
from openpilot.common.hardware.hw import Paths

from openpilot.common.swaglog import cloudlog
from openpilot.system.loggerd.uploader import (main, effective_metered, PASS2_NETWORK_TYPES,
                                               upload_pause_reason, UploadLink, UploadLinkLost,
                                               UPLOAD_ATTR_NAME, UPLOAD_ATTR_VALUE, Uploader,
                                               uploadable_firehose_files, FIREHOSE_FILES)
from openpilot.cereal import log

from openpilot.system.loggerd.tests.loggerd_tests_common import UploaderTestCase

WIFI = next(iter(PASS2_NETWORK_TYPES))
CELL = int(log.DeviceState.NetworkType.cell4G)
NONE = int(log.DeviceState.NetworkType.none)
ETHERNET = int(log.DeviceState.NetworkType.ethernet)


class TestUploadGate:
  """uploadpref2pnw (owner, 2026-12-26) SUPERSEDES uploadanywifi2pnw (2026-09-05: "any unmetered Wi-Fi").

  Only a Wi-Fi network in the owner's list of preferred networks (OnPriorityNetwork, `at_home`) may carry drive files,
  whatever NM says about its cost, driving or parked. The expected values below are written out, not derived."""

  @pytest.mark.parametrize("network_type,at_home,reason", [
    (WIFI, True, None),
    (WIFI, False, "not_preferred_wifi"),   # any other Wi-Fi, metered or not, and a network that is not known yet
    (CELL, False, "not_wifi"),
    (CELL, True, "not_wifi"),              # preferred WLAN associated, but the modem carries the traffic
    (NONE, True, "not_wifi"),
    (ETHERNET, True, "not_wifi"),
  ])
  def test_the_rule(self, network_type, at_home, reason):
    assert upload_pause_reason(network_type, at_home) == reason

  def test_the_curve_table_download_keeps_its_own_rule(self):
    """effective_metered is the DOWNLOAD rule (curvedb_updated): an unmetered Wi-Fi that is not preferred may still be used."""
    assert effective_metered(WIFI, metered=False, at_home=False) is False
    assert effective_metered(WIFI, metered=True, at_home=False) is True
    assert effective_metered(WIFI, metered=True, at_home=True) is False
    assert effective_metered(CELL, metered=True, at_home=True) is True


class FakeLogHandler(logging.Handler):
  def __init__(self):
    logging.Handler.__init__(self)
    self.reset()

  def reset(self):
    self.upload_order = []
    self.upload_ignored = []

  def emit(self, record):
    try:
      j = json.loads(record.getMessage())
      if j["event"] == "upload_success":
        self.upload_order.append(j["key"])
      if j["event"] == "upload_ignored":
        self.upload_ignored.append(j["key"])
    except Exception:
      pass

log_handler = FakeLogHandler()
cloudlog.addHandler(log_handler)


class TestUploader(UploaderTestCase):
  def setup_method(self):
    super().setup_method()
    log_handler.reset()

  def start_thread(self):
    self.end_event = threading.Event()
    self.up_thread = threading.Thread(target=main, args=[self.end_event])
    self.up_thread.daemon = True
    self.up_thread.start()

  def join_thread(self):
    self.end_event.set()
    self.up_thread.join()

  def gen_files(self, lock=False, xattr: bytes | None = None, boot=True) -> list[Path]:
    f_paths = []
    for t in ["qlog", "rlog", "dcamera.hevc", "fcamera.hevc"]:
      f_paths.append(self.make_file_with_data(self.seg_dir, t, 1, lock=lock, upload_xattr=xattr))

    if boot:
      f_paths.append(self.make_file_with_data("boot", f"{self.seg_dir}", 1, lock=lock, upload_xattr=xattr))
    return f_paths

  # uploadanywifi2pnw made pass 2 run on any qualifying WiFi, so from 6ad65ca264 (2026-09-05) these
  # tests moved 4 files where stock moves 2, and `gen_order`'s stock boot+qlog expectation started
  # failing. It stayed red for two weeks. That matters more than it looks: this is the component
  # whose API_HOST fallback once marked files uploaded WITHOUT reaching S3 (see test_upload_ignored),
  # and a permanently-red file means a real regression here would have been invisible.
  #
  # Two things had to change to express the fork's contract instead of stock's.
  #
  # 1. WHICH files. The fork moves boot + qlog (pass 1), rlog (pass 2) and fcamera (pass 3), and
  #    NEVER dcamera.hevc -- the driver-facing camera. That exclusion is a privacy property, not an
  #    accident: list_upload_files yields dcamera and only the key-prefix tier in
  #    next_file_to_upload keeps it from being picked (see the Fable 2026-09-16 comment there).
  #    `dcamera_never_uploads` below asserts it here too, because a test that lists dcamera among its
  #    inputs and never checks it is the weakest possible witness.
  #
  # 2. IN WHAT ORDER. cesarchive2pnw (owner, 2026-09-23) replaced the HD-interleave with strict TIERS:
  #    every log before any video, smallest first -- boot, then every qlog, (every qcamera,) then
  #    pass 2: every rlog, then every fcamera. Each tier drains across ALL segments first.
  #
  #    Before that the passes INTERLEAVED (one pass-2 file after every PASS2_INTERLEAVE pass-1
  #    successes). An earlier version of this comment called that order a race; it was not (Fable
  #    2026-09-19): `main()` is single-threaded and the tests disable every sleep, so the global
  #    sequence is deterministic and `gen_sequence` below rebuilds and asserts it exactly. That check
  #    is what catches a tier swap (e.g. boot no longer first) or pass 2 starting before pass 1 is
  #    empty -- neither moves a file in or out of the set, so a set-plus-per-kind check cannot.
  #
  #    `assert_upload_contract` is kept as well, for its diagnostics: when something does move, its
  #    message names the missing/unexpected key, which a list-compare of 24 items does not.
  UPLOAD_KINDS = ("qlog.zst", "rlog.zst", "fcamera.hevc")
  NEVER_UPLOADED = ("dcamera.hevc",)

  def gen_order(self, seg1: list[int], seg2: list[int], boot=True) -> list[str]:
    """Every key the fork is expected to move, in per-kind creation order.

    NOT a global sequence -- see the note above. Use with `assert_upload_contract`, which compares
    it as a set plus a per-kind ordering, never as one ordered list."""
    keys = []
    if boot:
      keys += [f"boot/{self.seg_format.format(i)}.zst" for i in seg1]
      keys += [f"boot/{self.seg_format2.format(i)}.zst" for i in seg2]
    for kind in self.UPLOAD_KINDS:
      keys += [f"{self.seg_format.format(i)}/{kind}" for i in seg1]
      keys += [f"{self.seg_format2.format(i)}/{kind}" for i in seg2]
    return keys

  def gen_sequence(self, seg1: list[int], seg2: list[int], boot=True) -> list[str]:
    """The exact global order: the cesarchive2pnw tiers, derived here rather than observed and pasted.

    Tier by tier, each across ALL segments in creation order: boot logs, qlogs, rlogs, fcameras."""
    def seg_keys(kind: str) -> list[str]:
      return ([f"{self.seg_format.format(i)}/{kind}" for i in seg1] +
              [f"{self.seg_format2.format(i)}/{kind}" for i in seg2])

    out = []
    if boot:
      out += [f"boot/{self.seg_format.format(i)}.zst" for i in seg1]
      out += [f"boot/{self.seg_format2.format(i)}.zst" for i in seg2]
    for kind in ("qlog.zst", "rlog.zst", "fcamera.hevc"):
      out += seg_keys(kind)
    return out

  def wait_for(self, observed: list[str], n: int, timeout: float = 10.0) -> None:
    """Poll until `n` keys have been logged, or give up.

    Replaces a bare `time.sleep(1)`. A fixed sleep is racy in the direction that HIDES a defect on a
    slow machine (fewer files moved -> "failed to upload" -> looks like a real bug) and wastes a
    second on a fast one. Polling removes the false failure without weakening anything: the
    assertions still run on whatever was actually observed, and a genuine stall still fails on the
    count."""
    deadline = time.monotonic() + timeout
    while len(observed) < n and time.monotonic() < deadline:
      time.sleep(0.05)

  def assert_upload_contract(self, observed: list[str], expected: list[str], what: str = "uploaded") -> None:
    """The fork's contract: same SET, no duplicates, no dcamera, creation order within each kind."""
    assert len(observed) == len(set(observed)), \
      f"a file was {what} twice: {[k for k in observed if observed.count(k) > 1]}"
    # The dcamera check runs BEFORE the set comparison, deliberately. The set check would catch a
    # leak too -- dcamera is never in `expected` -- which would leave this assertion permanently
    # unreachable, i.e. a check that cannot fail. Verified by mutation: with the key-prefix tier in
    # next_file_to_upload removed, it is THIS assertion that fires, and it says why it matters
    # instead of printing an "unexpected" key the reader has to interpret.
    for never in self.NEVER_UPLOADED:
      leaked = [k for k in observed if k.endswith(never)]
      assert not leaked, f"{never} must never leave the device (driver-facing camera): {leaked}"
    missing, extra = sorted(set(expected) - set(observed)), sorted(set(observed) - set(expected))
    assert not missing and not extra, f"{what} set differs -- missing {missing}, unexpected {extra}"
    for kind in self.UPLOAD_KINDS:
      got = [k for k in observed if k.endswith(kind)]
      want = [k for k in expected if k.endswith(kind)]
      assert got == want, f"{kind} {what} out of creation order:\n  got  {got}\n  want {want}"

  @staticmethod
  def local_path(key: str) -> Path:
    """The on-disk file a published key came from.

    Stock derived this with `.with_suffix("")`, which is right for `qlog.zst` -> `qlog` and WRONG for
    `fcamera.hevc` -> `fcamera`: only the log files are zstd-compressed in flight, video is uploaded
    under its own name. Stock never hit it because stock only ever checked qlog keys."""
    return Path(Paths.log_root()) / (key[:-len(".zst")] if key.endswith(".zst") else key)

  def test_upload(self):
    self.gen_files(lock=False)

    exp_order = self.gen_order([self.seg_num], [])

    self.start_thread()
    # Poll rather than sleep(1), and keep a margin so a file uploaded TWICE is still caught: the
    # contract check below rejects duplicates, so the wait ending early would not mask one.
    self.wait_for(log_handler.upload_order, len(exp_order))
    time.sleep(0.2)
    self.join_thread()

    assert len(log_handler.upload_ignored) == 0, "Some files were ignored"
    self.assert_upload_contract(log_handler.upload_order, exp_order)
    # The exact global order, restored after it was wrongly dropped as "a race" -- see gen_sequence.
    assert log_handler.upload_order == self.gen_sequence([self.seg_num], []), "Files uploaded in wrong order"
    for f_path in exp_order:
      assert os.getxattr(self.local_path(f_path), UPLOAD_ATTR_NAME) == UPLOAD_ATTR_VALUE, f"not marked uploaded: {f_path}"

  def test_other_wifi_uploads_nothing_until_a_preferred_one(self):
    """uploadpref2pnw: the real main loop on an unmetered Wi-Fi that is not preferred, while driving."""
    self.params.put_bool("OnPriorityNetwork", False, block=True)
    self.params.put_bool("IsOffroad", False, block=True)
    gates = []

    class H(logging.Handler):
      def emit(self, r):
        try:
          j = json.loads(r.getMessage())
        except ValueError:
          return
        if j.get("event") == "upload_gate":
          gates.append((j["drive_files"], j["reason"]))
    h = H()
    cloudlog.addHandler(h)
    f_paths = self.gen_files(boot=False)
    try:
      self.start_thread()
      time.sleep(3)
      assert log_handler.upload_order == []
      assert all(UPLOAD_ATTR_NAME not in os.listxattr(p) for p in f_paths), "a waiting file must not be marked uploaded"
      assert gates == [("waiting for a preferred Wi-Fi", "not_preferred_wifi")], "said once per change, not each loop"

      self.params.put_bool("OnPriorityNetwork", True, block=True)
      deadline = time.monotonic() + 10
      while len(log_handler.upload_order) < 3 and time.monotonic() < deadline:
        time.sleep(0.1)
      self.join_thread()
    finally:
      cloudlog.removeHandler(h)
    assert sorted(k.split("/")[-1] for k in log_handler.upload_order) == ["fcamera.hevc", "qlog.zst", "rlog.zst"]
    assert gates[1:] == [("allowed", None)]

  @pytest.mark.parametrize("reasons,passes", [
    (["link_settling"], []),                            # perhaps home: nothing on the metered budget
    (["not_preferred_wifi", None], ["metered"]),        # allowed only after pass 1 was refused: pass 2 waits for the next loop
    ([None, "not_wifi"], ["pass1"]),                    # the link changed during pass 1
    ([None, None], ["pass1", "pass2"]),
  ])
  def test_pass2_needs_an_allowed_and_empty_pass1_and_a_fresh_link(self, monkeypatch, reasons, passes):
    import openpilot.system.loggerd.uploader as upl
    end_event = threading.Event()
    seq, ran = list(reasons), []

    def reason(link):
      r = seq.pop(0)
      if not seq:
        end_event.set()
      return r
    monkeypatch.setattr(upl.UploadLink, "pause_reason", reason)
    monkeypatch.setattr(upl.UploadLink, "lost", lambda link: None)
    monkeypatch.setattr(upl, "_firehose_network_guard", lambda *a: None)
    monkeypatch.setattr(upl.Uploader, "step", lambda s, n, m, pass2=False: ran.append("pass2" if pass2 else "pass1"))

    def metered(s, n):
      ran.append("metered")
      end_event.set()
    monkeypatch.setattr(upl.Uploader, "step_metered", metered)
    main(end_event)
    assert ran == passes

  def test_a_stopped_pass1_file_is_not_an_empty_pass1(self, monkeypatch):
    """The link was lost during a qlog and is back at once: no pass 2 before it, and no 60 s sleep."""
    import openpilot.system.loggerd.uploader as upl
    end_event, slept, ran = threading.Event(), [], []

    def step(self, network_type, metered, pass2=False):
      ran.append("pass2" if pass2 else "pass1")
      if len(ran) == 1:
        raise UploadLinkLost("not_wifi")
      if pass2:
        end_event.set()
    monkeypatch.setattr(upl, "allow_sleep", True)
    monkeypatch.setattr(upl.UploadLink, "pause_reason", lambda link: None)
    monkeypatch.setattr(upl, "_firehose_network_guard", lambda *a: None)
    monkeypatch.setattr(upl.Uploader, "step", step)
    monkeypatch.setattr(upl.time, "sleep", slept.append)
    main(end_event)
    assert ran == ["pass1", "pass1", "pass2"]
    assert slept[0] == 5

  @pytest.mark.parametrize("no_network", [False, True])   # lost during a file, or between two files
  def test_a_lost_link_clears_the_uploading_mark(self, monkeypatch, no_network):
    """The loop can wait on `none` for a long time and does not reach the pass-1 lines."""
    import openpilot.system.loggerd.uploader as upl
    end_event, mark, at_sleep = threading.Event(), [False], []

    def step(self, network_type, metered, pass2=False):
      if mark[0]:
        raise UploadLinkLost("not_wifi")
      if no_network:
        monkeypatch.setattr(upl, "force_wifi", False)   # deviceState has no publisher here, so networkType is none
      return True

    def sleep(s):
      if s == 5:
        at_sleep.append(mark[0])
        end_event.set()
    monkeypatch.setattr(upl, "allow_sleep", True)
    monkeypatch.setattr(upl.UploadLink, "pause_reason", lambda link: None)
    monkeypatch.setattr(upl, "_firehose_network_guard", lambda *a: None)
    monkeypatch.setattr(upl.Uploader, "step", step)
    monkeypatch.setattr(upl.Uploader, "set_pass1_active", lambda self, active: mark.__setitem__(0, active))
    monkeypatch.setattr(upl.time, "sleep", sleep)
    main(end_event)
    assert at_sleep == [False]

  # the third: good again only after the loop looked, so no pass ran
  @pytest.mark.parametrize("reason,lost,longest", [("not_preferred_wifi", "not_preferred_wifi", 10), ("link_settling", "link_settling", 10),
                                                   ("not_preferred_wifi", None, 10), (None, "not_wifi", 10), (None, None, 120)])
  def test_offroad_the_link_is_looked_at_again_soon(self, monkeypatch, reason, lost, longest):
    import openpilot.system.loggerd.uploader as upl
    end_event, slept = threading.Event(), []
    monkeypatch.setattr(upl, "allow_sleep", True)
    monkeypatch.setattr(upl.UploadLink, "pause_reason", lambda link: reason)
    monkeypatch.setattr(upl.UploadLink, "lost", lambda link: lost)
    monkeypatch.setattr(upl, "_firehose_network_guard", lambda *a: None)
    monkeypatch.setattr(upl.Uploader, "step", lambda *a, **kw: None)
    monkeypatch.setattr(upl.Uploader, "step_metered", lambda *a: None)
    monkeypatch.setattr(upl.random, "uniform", lambda a, b: b)
    monkeypatch.setattr(upl.time, "sleep", lambda s: (slept.append(s), end_event.set()))
    main(end_event)
    assert slept == [longest]

  def test_upload_with_wrong_xattr(self):
    self.gen_files(lock=False, xattr=b'0')

    exp_order = self.gen_order([self.seg_num], [])

    self.start_thread()
    # Poll rather than sleep(1), and keep a margin so a file uploaded TWICE is still caught: the
    # contract check below rejects duplicates, so the wait ending early would not mask one.
    self.wait_for(log_handler.upload_order, len(exp_order))
    time.sleep(0.2)
    self.join_thread()

    assert len(log_handler.upload_ignored) == 0, "Some files were ignored"
    self.assert_upload_contract(log_handler.upload_order, exp_order)
    # The exact global order, restored after it was wrongly dropped as "a race" -- see gen_sequence.
    assert log_handler.upload_order == self.gen_sequence([self.seg_num], []), "Files uploaded in wrong order"
    for f_path in exp_order:
      assert os.getxattr(self.local_path(f_path), UPLOAD_ATTR_NAME) == UPLOAD_ATTR_VALUE, f"not marked uploaded: {f_path}"

  def test_upload_ignored(self):
    self.set_ignore()
    self.gen_files(lock=False)

    exp_order = self.gen_order([self.seg_num], [])

    self.start_thread()
    self.wait_for(log_handler.upload_ignored, len(exp_order))
    time.sleep(0.2)
    self.join_thread()

    assert len(log_handler.upload_order) == 0, "Some files were not ignored"
    self.assert_upload_contract(log_handler.upload_ignored, exp_order, what="ignored")

    # testbaseline2pnw: this assertion is INVERTED from stock openpilot, deliberately. Upstream marks a
    # 412'd file uploaded (user.upload=1) and moves on. This fork does NOT -- uploadretry2pnw made "only
    # a real 2xx marks a file uploaded" after the API_HOST incident, where the host fell back to comma's
    # backend, every proactive upload 412'd, and files were stamped uploaded WITHOUT ever reaching S3:
    # silent data loss, with an idle uploader and a clean-looking device. So the contract here is that a
    # 412'd file keeps NO xattr and stays eligible for retry. The stock assertion (expecting the xattr to
    # be SET) had been failing on this branch ever since, which is exactly backwards -- it would now pass
    # only if the data-loss bug came back.
    for f_path in exp_order:
      fn = self.local_path(f_path)
      assert UPLOAD_ATTR_NAME not in os.listxattr(fn), \
        f"412'd file was marked uploaded without reaching S3 (silent data loss): {fn}"


  def test_upload_files_in_create_order(self):
    seg1_nums = [0, 1, 2, 10, 20]
    for i in seg1_nums:
      self.seg_dir = self.seg_format.format(i)
      self.gen_files(boot=False)
    seg2_nums = [5, 50, 51]
    for i in seg2_nums:
      self.seg_dir = self.seg_format2.format(i)
      self.gen_files(boot=False)

    exp_order = self.gen_order(seg1_nums, seg2_nums, boot=False)

    self.start_thread()
    self.wait_for(log_handler.upload_order, len(exp_order))
    time.sleep(0.2)
    self.join_thread()

    assert len(log_handler.upload_ignored) == 0, "Some files were ignored"
    self.assert_upload_contract(log_handler.upload_order, exp_order)
    # The exact global order, restored after it was wrongly dropped as "a race" -- see gen_sequence.
    assert log_handler.upload_order == self.gen_sequence(seg1_nums, seg2_nums, boot=False), "Files uploaded in wrong order"
    for f_path in exp_order:
      assert os.getxattr(self.local_path(f_path), UPLOAD_ATTR_NAME) == UPLOAD_ATTR_VALUE, f"not marked uploaded: {f_path}"

  def test_no_upload_with_lock_file(self):
    self.start_thread()

    time.sleep(0.25)
    f_paths = self.gen_files(lock=True, boot=False)

    # allow enough time that files should have been uploaded if they would be uploaded
    time.sleep(1)
    self.join_thread()

    for f_path in f_paths:
      fn = f_path.with_suffix(f_path.suffix.replace(".zst", ""))
      uploaded = UPLOAD_ATTR_NAME in os.listxattr(fn) and os.getxattr(fn, UPLOAD_ATTR_NAME) == UPLOAD_ATTR_VALUE
      assert not uploaded, "File upload when locked"

  def test_no_upload_with_xattr(self):
    self.gen_files(lock=False, xattr=UPLOAD_ATTR_VALUE)

    self.start_thread()
    # allow enough time that files could upload twice if there is a bug in the logic
    time.sleep(1)
    self.join_thread()

    assert len(log_handler.upload_order) == 0, "File uploaded again"

  def test_clear_locks_on_startup(self):
    f_paths = self.gen_files(lock=True, boot=False)
    self.start_thread()
    time.sleep(0.25)
    self.join_thread()

    for f_path in f_paths:
      lock_path = f_path.with_suffix(f_path.suffix + ".lock")
      assert not lock_path.is_file(), "File lock not cleared on startup"


class TestPass2Priority:
  """uploadprio2pnw: rlog is ~10% of the pass-2 bytes but carries the analysis value, and raw
  os.listdir order put it LAST inside every segment. These pin the selection contract."""

  class _FakeUploader:
    """Minimal stand-in exercising the real next_pass2_file_to_upload against a scripted listing."""
    def __init__(self, files):
      self._files = files

    def list_upload_files(self, metered, pass2=False):
      yield from self._files

    next_pass2_file_to_upload = Uploader.next_pass2_file_to_upload

  def test_rlog_wins_over_video_in_the_same_segment(self):
    u = self._FakeUploader([
      ("fcamera.hevc", "seg0/fcamera.hevc", "/d/seg0/fcamera.hevc"),
      ("ecamera.hevc", "seg0/ecamera.hevc", "/d/seg0/ecamera.hevc"),
      ("rlog.zst", "seg0/rlog.zst", "/d/seg0/rlog.zst"),
    ])
    assert u.next_pass2_file_to_upload(metered=False)[0] == "rlog.zst"

  def test_rlog_wins_across_segments_not_just_within_one(self):
    # the whole point: an rlog in a LATER segment still beats video in the oldest one
    u = self._FakeUploader([
      ("fcamera.hevc", "seg0/fcamera.hevc", "/d/seg0/fcamera.hevc"),
      ("ecamera.hevc", "seg0/ecamera.hevc", "/d/seg0/ecamera.hevc"),
      ("fcamera.hevc", "seg1/fcamera.hevc", "/d/seg1/fcamera.hevc"),
      ("rlog.zst", "seg9/rlog.zst", "/d/seg9/rlog.zst"),
    ])
    assert u.next_pass2_file_to_upload(metered=False)[2] == "/d/seg9/rlog.zst"

  def test_oldest_rlog_first_among_rlogs(self):
    u = self._FakeUploader([
      ("rlog.zst", "seg3/rlog.zst", "/d/seg3/rlog.zst"),
      ("rlog.zst", "seg7/rlog.zst", "/d/seg7/rlog.zst"),
    ])
    assert u.next_pass2_file_to_upload(metered=False)[2] == "/d/seg3/rlog.zst"

  def test_falls_back_to_oldest_video_when_no_rlog_left(self):
    # byte-identical to the old behaviour once the rlog backlog is drained
    u = self._FakeUploader([
      ("fcamera.hevc", "seg0/fcamera.hevc", "/d/seg0/fcamera.hevc"),
      ("ecamera.hevc", "seg0/ecamera.hevc", "/d/seg0/ecamera.hevc"),
      ("fcamera.hevc", "seg1/fcamera.hevc", "/d/seg1/fcamera.hevc"),
    ])
    assert u.next_pass2_file_to_upload(metered=False)[2] == "/d/seg0/fcamera.hevc"

  def test_empty_listing_returns_none(self):
    assert self._FakeUploader([]).next_pass2_file_to_upload(metered=False) is None

  def test_uncompressed_rlog_also_prioritised(self):
    u = self._FakeUploader([
      ("fcamera.hevc", "seg0/fcamera.hevc", "/d/seg0/fcamera.hevc"),
      ("rlog", "seg0/rlog", "/d/seg0/rlog"),
    ])
    assert u.next_pass2_file_to_upload(metered=False)[0] == "rlog"


class TestUploadableFirehoseFiles:
  """uploadprio2pnw: the deleter must not count a deliberately-skipped file as 'un-uploaded' --
  otherwise every segment is pinned and the keep-un-uploaded-last ordering flattens to oldest-first."""

  class _P:
    def __init__(self, **vals):
      self._vals = vals

    def get_bool(self, k):
      return self._vals.get(k, False)

  def test_default_is_the_full_set(self):
    assert uploadable_firehose_files(self._P()) == FIREHOSE_FILES

  def test_skip_wide_drops_only_ecamera(self):
    got = uploadable_firehose_files(self._P(SkipWideCameraUpload=True))
    assert "ecamera.hevc" not in got
    assert {"rlog", "rlog.zst", "fcamera.hevc"} <= got

  def test_defer_hd_is_deliberately_IGNORED(self):
    # Defer is a TEMPORARY hold ("skipped-but-KEPT"): its segments must keep sorting last and must
    # keep raising the loud "deleting UN-UPLOADED segment" error. Subtracting it here would turn
    # "hold the video until I'm home" into "silently discard the video under disk pressure".
    assert uploadable_firehose_files(self._P(DeferHDVideoUpload=True)) == FIREHOSE_FILES

  def test_defer_does_not_widen_the_skip_wide_reduction(self):
    got = uploadable_firehose_files(self._P(SkipWideCameraUpload=True, DeferHDVideoUpload=True))
    assert got == FIREHOSE_FILES - {"ecamera.hevc"}
    assert "fcamera.hevc" in got          # defer must NOT strip fcamera from the deleter's view

  def test_param_failure_falls_back_to_full_set(self):
    class Boom:
      def get_bool(self, k):
        raise RuntimeError("params down")
    assert uploadable_firehose_files(Boom()) == FIREHOSE_FILES

  def test_param_failure_is_logged_throttled_and_keeps_the_full_set(self, monkeypatch):
    """rule2fixes2pnw: the failure used to be `except Exception: pass`. The fallback (full set = skip treated
    as OFF, the safe direction for the deleter) is unchanged; it is now logged, throttled to FIREHOSE_ERR_LOG_S
    with a count, because the deleter calls this every 0.1 s while out of space."""
    import types
    from openpilot.system.loggerd import uploader as up
    lines = []
    monkeypatch.setattr(up, "cloudlog", types.SimpleNamespace(exception=lambda m, *a, **k: lines.append(m)))
    t = [1000.0]
    monkeypatch.setattr(up, "time", types.SimpleNamespace(monotonic=lambda: t[0]))
    monkeypatch.setattr(up, "_firehose_err_t", None)
    monkeypatch.setattr(up, "_firehose_err_n", 0)

    class Boom:
      def get_bool(self, k):
        raise OSError("params down")
    for i in range(601):                   # 60 s at 10 Hz, plus the call at exactly +60 s
      t[0] = 1000.0 + i / 10.0
      assert uploadable_firehose_files(Boom()) == FIREHOSE_FILES
      if i == 599:
        assert len(lines) == 1
    assert len(lines) == 2
    assert "SkipWideCameraUpload" in lines[0] and "(OSError)" in lines[0] and "(1 failure(s)" in lines[0]
    assert "(600 failure(s)" in lines[1]

  def test_param_success_logs_nothing(self, monkeypatch):
    import types
    from openpilot.system.loggerd import uploader as up
    lines = []
    monkeypatch.setattr(up, "cloudlog", types.SimpleNamespace(exception=lambda m, *a, **k: lines.append(m)))
    uploadable_firehose_files(self._P(SkipWideCameraUpload=True))
    assert lines == []


class TestSkipWideListing:
  """uploadprio2pnw: the _skip_wide branch inside list_upload_files is the ONE place that changes
  what really gets uploaded, so exercise it directly against a real on-disk segment."""

  def _uploader(self, root, skip_wide):
    u = Uploader.__new__(Uploader)
    u.root = str(root)
    u.params = self._Params(skip_wide)
    u.immediate_priority = {"qlog": 0, "qlog.zst": 0, "qcamera.ts": 1}
    u.immediate_folders = []
    u._retry_after = {}
    u._defer_hd = False
    u._skip_wide = False
    return u

  class _Params:
    def __init__(self, skip_wide):
      self._skip_wide = skip_wide

    def get(self, k):
      return None

    def get_bool(self, k):
      return self._skip_wide if k == "SkipWideCameraUpload" else False

  def _segment(self, tmp_path):
    seg = tmp_path / "00000001--abcdef0123--0"
    seg.mkdir(parents=True)
    for n in ("fcamera.hevc", "ecamera.hevc", "rlog.zst", "qlog.zst", "qcamera.ts"):
      (seg / n).write_bytes(b"x")
    return seg

  def test_ecamera_offered_when_toggle_off(self, tmp_path):
    self._segment(tmp_path)
    u = self._uploader(tmp_path, skip_wide=False)
    names = {n for n, _, _ in u.list_upload_files(metered=False, pass2=True)}
    assert names == {"fcamera.hevc", "ecamera.hevc", "rlog.zst"}

  def test_ecamera_withheld_when_toggle_on(self, tmp_path):
    self._segment(tmp_path)
    u = self._uploader(tmp_path, skip_wide=True)
    names = {n for n, _, _ in u.list_upload_files(metered=False, pass2=True)}
    assert "ecamera.hevc" not in names
    assert names == {"fcamera.hevc", "rlog.zst"}     # nothing else collaterally dropped

  def test_an_unreadable_toggle_is_logged_once_and_leaves_the_other_one_on(self, tmp_path, mocker):
    self._segment(tmp_path)
    u = self._uploader(tmp_path, skip_wide=True)
    u._toggle_errs = set()
    read = u.params.get_bool

    def get_bool(k):
      if k == "DeferHDVideoUpload":
        raise RuntimeError("unknown key")
      return read(k)
    u.params.get_bool = get_bool
    log_exc = mocker.patch.object(cloudlog, "exception")
    for _ in range(3):
      assert "ecamera.hevc" not in {n for n, _, _ in u.list_upload_files(metered=False, pass2=True)}
    assert log_exc.call_count == 1 and "DeferHDVideoUpload" in log_exc.call_args.args[0]

  def test_segment_with_logs_but_no_video_is_listed_cleanly(self, tmp_path):
    # deleterhdfirst2pnw: the deleter now strips fcamera/ecamera/dcamera and keeps the logs. The uploader lists by
    # os.listdir, so that segment must yield its logs, raise nothing, and never ask for the missing video.
    seg = self._segment(tmp_path)
    for n in ("fcamera.hevc", "ecamera.hevc"):
      (seg / n).unlink()
    u = self._uploader(tmp_path, skip_wide=False)
    assert {n for n, _, _ in u.list_upload_files(metered=False, pass2=True)} == {"rlog.zst"}

  # NOTE: there is deliberately no "skipped file is never xattr-marked" test here. setxattr runs only
  # on a 2xx inside upload(); a test that merely lists and then asserts the xattr is absent can never
  # fail, and a test that cannot fail is worse than no test. The real contract -- a skipped file is
  # never even a CANDIDATE, because the skip is a `continue` before the yield -- is what
  # test_ecamera_withheld_when_toggle_on above actually pins.


class TestSkipWideFullLoop(UploaderTestCase):
  """uploadprio2pnw: end-to-end guard for the skip contract, through the REAL main() loop.

  TestSkipWideListing (above) only proves the generator withholds ecamera. This proves the whole
  loop -- selection, upload, xattr marking -- never stamps a withheld file as uploaded. That is the
  API_HOST-412 family of bug: in that incident files were marked uploaded WITHOUT reaching S3, and
  the device looked clean while data was quietly lost. A future "mark skipped files so they stop
  being re-listed" optimisation would reintroduce exactly that, and this test is what catches it.
  """

  def setup_method(self):
    super().setup_method()
    log_handler.reset()
    # pass-2 gate (uploadgate2pnw): unmetered wifi (force_wifi) + priority network + parked/offroad
    self.params.put_bool("OnPriorityNetwork", True, block=True)
    self.params.put_bool("GearPark", True, block=True)
    self.params.put_bool("DeferHDVideoUpload", False, block=True)

  def teardown_method(self):
    self.params.put_bool("SkipWideCameraUpload", False, block=True)

  def _run(self, until=None, settle: float = 0.0, timeout: float = 20.0):
    """Run the REAL main() loop until `until()` holds, then keep it running for `settle` seconds.

    This replaces a flat `time.sleep(1.5)`, for the same reason `TestUploader.wait_for` above
    replaced one: a fixed sleep is racy in the direction that produces a FALSE FAILURE, and the
    assertion it produces ("ecamera did not upload with the skip toggle OFF") reads exactly like a
    real regression in the uploader. MEASURED 2026-09-20 on this dev host: the three pass-2 files are
    all xattr-marked 0.35 s after the thread starts on an idle box, but 1.114 s with four copies of
    this suite running -- 74% of the 1.5 s budget. The pre-ship gate is routinely run while another
    agent runs the same suite, so that budget was being spent, not banked.
    NOTHING IS WEAKENED: `until` is the test's OWN expectation, so a genuine stall still fails on the
    same assertion with the same message, just after a real timeout instead of an arbitrary 1.5 s.
    `settle` exists for the NEGATIVE assertions: main() has no sleeps here (allow_sleep is False), so
    a few hundred ms is thousands of further loop iterations in which a file that must never be
    picked could still be picked.
    """
    end_event = threading.Event()
    t = threading.Thread(target=main, args=[end_event])
    t.daemon = True
    t.start()
    if until is not None:
      deadline = time.monotonic() + timeout
      while not until() and time.monotonic() < deadline:
        time.sleep(0.02)
    if settle:
      time.sleep(settle)
    end_event.set()
    t.join()

  def _pass2_files(self):
    seg = Path(Paths.log_root()) / self.seg_dir
    return {n: seg / n for n in ("rlog", "fcamera.hevc", "ecamera.hevc")}

  def _marked(self, p: Path) -> bool:
    return UPLOAD_ATTR_NAME in os.listxattr(p)

  def test_skipped_ecamera_is_never_marked_uploaded(self):
    self.params.put_bool("SkipWideCameraUpload", True, block=True)
    for n in ("qlog", "rlog", "fcamera.hevc", "ecamera.hevc"):
      self.make_file_with_data(self.seg_dir, n, 1)

    f = self._pass2_files()
    # Wait for the two files that MUST go, then let the loop spin on: with the skip broken, ecamera
    # is the very next pass-2 candidate and would be picked within one iteration (sub-millisecond),
    # so the settle window is orders of magnitude more opportunity than the old flat 1.5 s gave it.
    self._run(until=lambda: self._marked(f["rlog"]) and self._marked(f["fcamera.hevc"]), settle=0.5)

    # the withheld file must be untouched: no xattr, and never even attempted
    assert not self._marked(f["ecamera.hevc"]), \
      "ecamera was marked uploaded while SkipWideCameraUpload was on -- silent data loss"
    assert not any(k.endswith("ecamera.hevc") for k in log_handler.upload_order), \
      "ecamera was uploaded despite the skip toggle"
    # (No "file still exists on disk" assertion: nothing in the uploader path ever deletes a segment
    # -- that is the deleter thread, which does not run here -- so such an assert could never fail.
    # The xattr and upload_order checks above are what actually carry the mutation coverage.)

    # the NON-skipped pass-2 files must still go, or the toggle is dropping too much
    assert self._marked(f["rlog"]), "rlog did not upload with the skip toggle on"
    assert self._marked(f["fcamera.hevc"]), "fcamera did not upload with the skip toggle on"

  def test_ecamera_uploads_normally_when_toggle_is_off(self):
    # the control case: same fixture, toggle off -> ecamera goes. Without this, the test above would
    # also pass if pass 2 were broken entirely.
    self.params.put_bool("SkipWideCameraUpload", False, block=True)
    for n in ("qlog", "rlog", "fcamera.hevc", "ecamera.hevc"):
      self.make_file_with_data(self.seg_dir, n, 1)

    f = self._pass2_files()
    self._run(until=lambda: self._marked(f["ecamera.hevc"]))
    assert self._marked(f["ecamera.hevc"]), "ecamera did not upload with the skip toggle OFF"

  def test_rlog_is_picked_before_video(self):
    # uploadprio2pnw ordering, end-to-end: rlog must be the first pass-2 key to succeed even though
    # os.listdir hands back fcamera/ecamera first.
    self.params.put_bool("SkipWideCameraUpload", False, block=True)
    for n in ("qlog", "rlog", "fcamera.hevc", "ecamera.hevc"):
      self.make_file_with_data(self.seg_dir, n, 1)

    def _pass2_keys():
      return [k for k in log_handler.upload_order
              if k.endswith(("rlog.zst", "rlog", "fcamera.hevc", "ecamera.hevc"))]

    # all three pass-2 files, so the ordering check below never runs on a half-drained queue. A
    # regression that picks fcamera first still satisfies this wait and still fails the assertion.
    self._run(until=lambda: len(_pass2_keys()) >= 3)
    pass2 = _pass2_keys()
    assert pass2, "no pass-2 uploads happened at all"
    assert pass2[0].endswith(("rlog.zst", "rlog")), \
      f"pass 2 did not start with rlog (got {pass2[0]}) -- priority ordering regressed"


class TestUploadLink(UploaderTestCase):
  """uploadpref2pnw: the link as it is now, with the wait after a change of network."""

  def setup_method(self):
    super().setup_method()
    self.now, self.ip, self.net = 1000.0, "192.168.1.5", WIFI

  @pytest.fixture(autouse=True)
  def _env(self, monkeypatch):
    import openpilot.system.loggerd.uploader as upl
    monkeypatch.setattr(upl, "force_wifi", False)
    monkeypatch.setattr(upl, "LINK_SETTLE_S", 90.0)
    monkeypatch.setattr(upl, "_get_local_ip", lambda: self.ip)
    monkeypatch.setattr(upl.HARDWARE, "get_network_type", lambda: self.net)
    monkeypatch.setattr(upl.time, "monotonic", lambda: self.now)

  def _settled(self):
    link = UploadLink()
    assert link.pause_reason() == "link_settling"
    self.now += 90
    assert link.pause_reason() is None
    return link

  def test_home_to_hotspot_with_a_stale_param_waits(self):
    link = self._settled()
    self.ip = "172.20.10.3"      # joined the phone; OnPriorityNetwork is still 1 until the arbiter's next poll
    self.now += 1
    assert link.lost(), "a running upload must stop"
    assert link.pause_reason() == "link_settling"
    self.now += 20
    self.params.put_bool("OnPriorityNetwork", False, block=True)
    assert link.pause_reason() == "not_preferred_wifi"

  def test_a_failed_address_read_is_not_another_network(self):
    link = self._settled()
    self.ip = ""
    assert link.pause_reason() is None
    self.ip = "192.168.1.5"
    assert link.pause_reason() is None

  def test_no_address_at_the_start_waits_and_says_so_once(self, monkeypatch):
    import openpilot.system.loggerd.uploader as upl
    said = []
    monkeypatch.setattr(upl.cloudlog, "event", lambda name, **kw: said.append((name, kw)))
    self.ip = ""
    link = UploadLink()
    for _ in range(3):
      assert link.pause_reason() == "link_settling"
      self.now += 90
    self.ip = "192.168.1.5"
    assert link.pause_reason() == "link_settling", "the 90 s start at the first address"
    self.now += 90
    assert link.pause_reason() is None
    assert said == [("upload_link_address", {"readable": False}), ("upload_link_address", {"readable": True})]

  @pytest.mark.parametrize("uploader_first", [True, False])   # or the arbiter's poll comes before this process looks
  def test_arriving_at_home_needs_no_wait(self, uploader_first):
    self.params.put_bool("OnPriorityNetwork", False, block=True)
    self.net, self.ip = CELL, "10.0.0.9"
    link = UploadLink()
    assert link.pause_reason() == "not_wifi"
    self.net, self.ip = WIFI, "192.168.1.5"
    if uploader_first:
      assert link.pause_reason() == "not_preferred_wifi"
    self.params.put_bool("OnPriorityNetwork", True, block=True)     # the arbiter's poll
    assert link.pause_reason() is None

  def test_a_blip_back_to_the_same_address_needs_no_wait(self):
    link = self._settled()
    self.net, self.ip = CELL, "10.0.0.9"
    assert link.pause_reason() == "not_wifi"
    self.net, self.ip = WIFI, "192.168.1.5"
    assert link.pause_reason() is None
    self.net, self.ip = CELL, "10.0.0.9"
    assert link.pause_reason() == "not_wifi"
    self.net, self.ip = WIFI, "172.20.10.3"             # another Wi-Fi after the blip, the param still 1
    assert link.pause_reason() == "link_settling"

  def test_threads_never_read_an_older_answer(self, monkeypatch):
    """athenad shares one object: a thread that read the good link first must not write its answer over a newer loss."""
    import openpilot.system.loggerd.uploader as upl
    link = self._settled()
    in_read, go = threading.Event(), threading.Event()

    def slow_rule(network_type, at_home):
      if threading.current_thread() is t:
        in_read.set()
        go.wait(5)
      return upload_pause_reason(network_type, at_home)
    monkeypatch.setattr(upl, "upload_pause_reason", slow_rule)
    t = threading.Thread(target=link.pause_reason)
    t.start()
    assert in_read.wait(5)
    self.net = CELL
    threading.Timer(0.3, go.set).start()
    assert link.pause_reason() == "not_wifi"
    t.join()
    assert link.lost() == "not_wifi"

  def test_lte_takes_over_while_the_wlan_stays_associated(self):
    link = self._settled()
    self.net = CELL
    self.now += 1
    assert link.lost() and link.pause_reason() == "not_wifi"

  def test_lost_reads_the_link_once_a_second_and_keeps_the_answer(self, monkeypatch):
    link = self._settled()
    reads = []
    real = link.pause_reason
    monkeypatch.setattr(link, "pause_reason", lambda: reads.append(1) or real())
    self.params.put_bool("OnPriorityNetwork", False, block=True)
    for _ in range(1000):
      assert not link.lost()
    assert not reads
    self.now += 1
    for _ in range(1000):        # every thread that shares the object sees the loss
      assert link.lost()
    assert len(reads) == 1


class _Sink(BaseHTTPRequestHandler):
  got: list = []

  def do_PUT(self):
    n, seen = int(self.headers["Content-Length"]), b""
    while len(seen) < n:
      chunk = self.rfile.read1(65536)
      if not chunk:
        break
      seen += chunk
    self.got.append((n, seen))
    if len(seen) == n:
      self.send_response(200)
      self.end_headers()

  def log_message(self, *a):
    pass


class TestRunningUpload(UploaderTestCase):
  """uploadpref2pnw: a drive file that is on its way stops when the link is lost; a small device log does not."""

  class _Link:
    def __init__(self, ok_checks):
      self.left = ok_checks

    def lost(self):
      self.left -= 1
      return "not_preferred_wifi" if self.left < 0 else None

  @pytest.fixture(autouse=True)
  def _server(self):
    _Sink.got = []
    self.srv = HTTPServer(("127.0.0.1", 0), _Sink)
    t = threading.Thread(target=self.srv.serve_forever, daemon=True)
    t.start()
    yield
    self.srv.shutdown()
    t.join()
    self.srv.server_close()

  def _uploader(self, monkeypatch, link):
    import openpilot.system.loggerd.uploader as upl
    monkeypatch.setattr(upl, "fake_upload", False)
    up = Uploader("0000000000000000", str(Path(Paths.log_root())))
    up.api = _StatusApi(200, json.dumps({"url": f"http://127.0.0.1:{self.srv.server_port}/x", "headers": {}}))
    up.link = link
    return up

  @pytest.mark.parametrize("name", ["fcamera.hevc", "rlog"])   # a plain file, and one that is compressed in memory
  def test_a_good_link_sends_the_whole_file(self, monkeypatch, name):
    fn = str(self.make_file_with_data(self.seg_dir, name, 1))
    key = f"{self.seg_dir}/{name}" + (".zst" if name == "rlog" else "")
    assert self._uploader(monkeypatch, self._Link(10**9)).upload(name, key, fn, WIFI, False)
    (n, seen), = _Sink.got
    assert n == len(seen) > 0
    if name == "fcamera.hevc":
      assert seen == Path(fn).read_bytes()

  def test_a_lost_link_stops_it_and_the_file_stays(self, monkeypatch):
    fn = str(self.make_file_with_data(self.seg_dir, "fcamera.hevc", 20))
    up = self._uploader(monkeypatch, self._Link(3))
    with pytest.raises(UploadLinkLost, match="not_preferred_wifi"):
      up.do_upload(f"{self.seg_dir}/fcamera.hevc", fn)
    up.link = self._Link(3)
    with pytest.raises(UploadLinkLost):      # main() must be able to tell it from a failure and from an empty queue
      up.upload("fcamera.hevc", f"{self.seg_dir}/fcamera.hevc", fn, WIFI, False)
    assert not up._retry_after, "it may go again as soon as the link is back"
    assert UPLOAD_ATTR_NAME not in os.listxattr(fn)
    assert all(len(seen) < 1e6 for _, seen in _Sink.got)

  @pytest.mark.parametrize("key", ["boot/x.zst", "pnwlogs/ces_events/x.zst"])
  def test_a_small_device_log_goes_on_every_link(self, monkeypatch, key):
    import openpilot.system.loggerd.uploader as upl
    if not key.startswith("boot/"):
      key = f"{upl.PNW_LOG_PREFIXES[0]}x.zst"
    fn = str(self.make_file_with_data(self.seg_dir, "x", 1))
    assert self._uploader(monkeypatch, self._Link(0)).upload("x", key, fn, CELL, True)


class _StatusApi:
  """upload_url answers with a fixed status and a non-JSON body, like the signature-checking gateway's 401."""
  def __init__(self, status, text="Unauthorized"):
    self.status, self.text, self.gets = status, text, 0

  def get(self, *args, **kwargs):
    from openpilot.system.loggerd.tests.loggerd_tests_common import MockResponse
    self.gets += 1
    r = MockResponse(self.text, self.status)
    r.reason = "Unauthorized"
    return r

  def get_token(self):
    return "SECRET-TOKEN"


class TestUploadAuthPnw(UploaderTestCase):
  """uploadauth2pnw: a non-200 upload_url must be a visible, retried error (F1), and nothing may go to the
  signature-checking gateway before the clock is real (F2)."""

  def _uploader(self, api):
    up = Uploader("0000000000000000", str(Path(Paths.log_root())))
    up.api = api
    return up

  def _one_file(self):
    return str(self.make_file_with_data(self.seg_dir, "qlog", 1))

  def _upload(self, up, fn):
    return up.upload("qlog", f"{self.seg_dir}/qlog.zst", fn, WIFI, False)

  def test_non_200_is_a_recorded_error_and_not_success(self):
    for status in (401, 403, 500, 502):
      self.params.remove("LastUploadError")
      up = self._uploader(_StatusApi(status))
      fn = self._one_file()
      assert self._upload(up, fn) is False
      assert UPLOAD_ATTR_NAME not in os.listxattr(fn), f"{status}: file marked uploaded without reaching S3"
      assert up._retry_after.get(fn, 0) > time.monotonic(), f"{status}: no retry cooldown applied"
      err = self.params.get("LastUploadError")
      err = err.decode() if isinstance(err, bytes) else err
      assert err == f"HTTP {status}", f"{status}: UP ERR not recorded (got {err!r})"

  def test_401_is_logged_with_status_but_never_the_token(self):
    records = []

    class H(logging.Handler):
      def emit(self, r):
        records.append(r)
    h = H()
    cloudlog.addHandler(h)
    try:
      up = self._uploader(_StatusApi(401))
      self._upload(up, self._one_file())
    finally:
      cloudlog.removeHandler(h)
    msgs = [r.getMessage() for r in records if r.levelno >= logging.ERROR]
    assert any("401" in m and "refused" in m for m in msgs), msgs
    assert not any("SECRET-TOKEN" in r.getMessage() for r in records)

  def test_412_path_unchanged(self):
    up = self._uploader(_StatusApi(412, ""))
    fn = self._one_file()
    assert self._upload(up, fn) is False
    assert UPLOAD_ATTR_NAME not in os.listxattr(fn)
    assert up._retry_after.get(fn, 0) > time.monotonic()
    assert not self.params.get("LastUploadError"), "a lone 412 must stay quiet (dedupe)"

  def test_invalid_clock_attempts_nothing_and_logs_once(self, monkeypatch):
    import openpilot.system.loggerd.uploader as upl
    monkeypatch.setattr(upl, "wall_time_valid", lambda t: False)
    api = _StatusApi(200)
    up = self._uploader(api)
    self._one_file()
    warned = []

    class H(logging.Handler):
      def emit(self, r):
        if "valid clock" in r.getMessage():
          warned.append(r)
    h = H()
    cloudlog.addHandler(h)
    try:
      for _ in range(5):
        assert up.step(WIFI, False) is None
        assert up.step(WIFI, False, pass2=True) is None
    finally:
      cloudlog.removeHandler(h)
    assert api.gets == 0, "upload_url was called with an invalid clock"
    assert len(warned) == 1, f"expected one 'waiting for a valid clock' line, got {len(warned)}"

  def test_locator_ping_proceeds_with_an_invalid_clock(self, monkeypatch):
    # the gateway logs CLIENT_IP before auth, so the locator must keep working even with an expired token
    import openpilot.system.loggerd.uploader as upl
    pings = []

    class PingApi:
      def __init__(self, dongle_id):
        pass

      def get(self, *a, **kw):
        if kw.get("path") == "locator/ping":
          pings.append(1)
        from openpilot.system.loggerd.tests.loggerd_tests_common import MockResponse
        return MockResponse('{"url": "http://localhost/x", "headers": {}}', 200)

      def get_token(self):
        return "t"

    monkeypatch.setattr(upl, "Api", PingApi)
    monkeypatch.setattr(upl, "LOCATOR_PING_S", 0.0)   # independent of host uptime
    monkeypatch.setattr(upl, "wall_time_valid", lambda t: False)
    end_event = threading.Event()
    t = threading.Thread(target=main, args=[end_event], daemon=True)
    t.start()
    deadline = time.monotonic() + 10.0
    while not pings and time.monotonic() < deadline:
      time.sleep(0.02)
    end_event.set()
    t.join()
    assert pings, "locator ping was gated on the clock"

  def test_2xx_other_than_200_is_not_short_circuited(self):
    # 201/204 must keep the old path (parse the body -> PUT), never be returned early: upload() would
    # read a returned 201 as success and mark the file uploaded without any S3 PUT.
    import openpilot.system.loggerd.uploader as upl
    for status in (201, 204):
      up = self._uploader(_StatusApi(status, '{"url": "http://localhost/x", "headers": {}}'))
      fn = self._one_file()
      assert isinstance(up.do_upload(f"{self.seg_dir}/qlog.zst", fn), upl.FakeResponse), f"{status} short-circuited"

  def test_3xx_is_an_error(self):
    up = self._uploader(_StatusApi(302, ""))
    fn = self._one_file()
    assert self._upload(up, fn) is False
    assert UPLOAD_ATTR_NAME not in os.listxattr(fn)

  def test_clock_stuck_10_min_sets_up_err_clock_then_clears(self, monkeypatch):
    import openpilot.system.loggerd.uploader as upl
    valid = [False]
    monkeypatch.setattr(upl, "wall_time_valid", lambda t: valid[0])
    now = [1000.0]
    monkeypatch.setattr(upl.time, "monotonic", lambda: now[0])
    self.params.remove("LastUploadError")
    up = self._uploader(_StatusApi(200))
    up.clock_valid()
    now[0] += 599
    up.clock_valid()
    assert not self.params.get("LastUploadError"), "UP ERR CLOCK raised before 10 minutes"
    now[0] += 2
    up.clock_valid()
    err = self.params.get("LastUploadError")
    assert (err.decode() if isinstance(err, bytes) else err) == "CLOCK"
    valid[0] = True
    assert up.clock_valid() is True
    assert not self.params.get("LastUploadError"), "UP ERR CLOCK not cleared when the clock became valid"
    assert up._clock_wait_start is None

  def test_valid_clock_uploads_proceed(self):
    up = self._uploader(_StatusApi(200, '{"url": "http://localhost/x", "headers": {}}'))
    fn = self._one_file()
    assert up.step(WIFI, False) is True
    assert UPLOAD_ATTR_NAME in os.listxattr(fn)
