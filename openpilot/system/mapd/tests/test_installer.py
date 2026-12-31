"""mapdlog2pnw: ensure_mapd() must surface an ignored pin bump through cloudlog, not just print().

ensure_mapd() runs in the "mapd" process and manager never reads its stdout, so a print() alone hides that the override
flag is masking an ignored pin bump.

This test drives ensure_mapd() directly against a fake persistent dir + release file and asserts
cloudlog.warning fires exactly when override_shadows_pin() is True (override active AND the
installed binary's sha256 does not match the pin), and does not fire otherwise.
"""
import hashlib
import io
import json
import math
import os
import re
import stat
import subprocess
import sys
from pathlib import Path

import pytest

import openpilot.system.mapd.installer as installer


OLD_MAPD = b"3devpnw's 15-reader mapd"
OLD_MAPD_SHA = hashlib.sha256(OLD_MAPD).hexdigest()


def _write_binary(path: str, content: bytes) -> str:
  with open(path, "wb") as f:
    f.write(content)
  st = os.stat(path)
  os.chmod(path, st.st_mode | stat.S_IEXEC | stat.S_IXGRP | stat.S_IXOTH)
  return hashlib.sha256(content).hexdigest()


def _setup(tmp_path, monkeypatch, *, installed: bytes, pinned: bytes, override: bool):
  """Point every installer module path at a scratch dir and write a fake installed binary +
  a fake mapd_release.json pin. Returns (installed_sha, pinned_sha)."""
  persist_dir = tmp_path / "mapd"
  persist_dir.mkdir()
  binary = persist_dir / "mapd"
  installed_sha = _write_binary(str(binary), installed)
  pinned_sha = hashlib.sha256(pinned).hexdigest()

  release = tmp_path / "mapd_release.json"
  release.write_text(json.dumps({
    "version": "v2.3.1",
    "url": "https://example.invalid/mapd",
    "sha256": pinned_sha,
    "msgq_readers": 25,
    "refused_sha256": [OLD_MAPD_SHA],
  }))

  monkeypatch.setattr(installer, "MAPD_PERSIST_DIR", str(persist_dir))
  monkeypatch.setattr(installer, "MAPD_BINARY", str(binary))
  monkeypatch.setattr(installer, "MAPD_OVERRIDE_FLAG", str(persist_dir / ".override"))
  monkeypatch.setattr(installer, "MAPD_RELEASE_CONFIG", str(release))

  if override:
    (persist_dir / ".override").touch()

  return installed_sha, pinned_sha


class TestOverrideShadowsPinCloudlogWarning:
  def test_warns_via_cloudlog_when_override_masks_a_pin_mismatch(self, tmp_path, monkeypatch, mocker):
    _setup(tmp_path, monkeypatch, installed=b"old-binary-bytes", pinned=b"new-pinned-bytes", override=True)

    mock_warning = mocker.patch.object(installer.cloudlog, "warning")
    mock_print = mocker.patch("builtins.print")

    dest = installer.ensure_mapd()

    assert dest == installer.MAPD_BINARY
    # The print() path must be preserved (the ask was to ADD cloudlog, not replace print) ...
    mock_print.assert_called_once()
    # ... AND the same information must now also reach cloudlog, since manager never reads the
    # installer subprocess's stdout.
    mock_warning.assert_called_once()
    (msg,), _kwargs = mock_warning.call_args
    assert "IGNORED" in msg
    assert "v2.3.1" in msg
    assert installer.MAPD_OVERRIDE_FLAG in msg

  def test_no_cloudlog_warning_when_override_active_and_pin_matches(self, tmp_path, monkeypatch, mocker):
    _setup(tmp_path, monkeypatch, installed=b"same-bytes", pinned=b"same-bytes", override=True)

    mock_warning = mocker.patch.object(installer.cloudlog, "warning")
    installer.ensure_mapd()

    mock_warning.assert_not_called()

  def test_no_cloudlog_warning_when_no_override_and_pin_matches(self, tmp_path, monkeypatch, mocker):
    _setup(tmp_path, monkeypatch, installed=b"same-bytes", pinned=b"same-bytes", override=False)

    mock_warning = mocker.patch.object(installer.cloudlog, "warning")
    installer.ensure_mapd()

    mock_warning.assert_not_called()


class TestPresentStatus:
  """mapdlogmgr2pnw: mapd_configd logs present_status(), because cloudlog lines from before logmessaged runs
  are lost (measured on the truck). These drive the real override/sha comparison."""

  def test_ignored_pin_is_named(self, tmp_path, monkeypatch):
    _setup(tmp_path, monkeypatch, installed=b"old-binary-bytes", pinned=b"new-pinned-bytes", override=True)
    msg = installer.present_status()
    assert "IGNORED" in msg and "v2.3.1" in msg and installer.MAPD_OVERRIDE_FLAG in msg

  def test_plain_when_pin_matches(self, tmp_path, monkeypatch):
    _setup(tmp_path, monkeypatch, installed=b"same-bytes", pinned=b"same-bytes", override=True)
    assert installer.present_status() == "mapd installer: binary present"

  def test_plain_when_no_override(self, tmp_path, monkeypatch):
    _setup(tmp_path, monkeypatch, installed=b"same-bytes", pinned=b"same-bytes", override=False)
    assert installer.present_status() == "mapd installer: binary present"

  def test_unreadable_release_is_said_not_swallowed(self, tmp_path, monkeypatch):
    _setup(tmp_path, monkeypatch, installed=b"old-binary-bytes", pinned=b"new-pinned-bytes", override=True)
    (tmp_path / "mapd_release.json").write_text("{not json")
    msg = installer.present_status()
    assert "could not be compared" in msg


class _Execed(Exception):
  pass


class _Waits(Exception):
  """The start was refused and nothing could be downloaded: run_mapd() waits for the next try."""


class TestStart:
  """port0113: mapd starts only through run_mapd(), and only with the right checksum. A mapd with another msgq reader
  count writes into live queues such as modelV2."""

  def _run(self, monkeypatch, mocker):
    """-> (exec calls, logged errors) of one start attempt without a network."""
    calls = []

    def execve(path, argv, env):
      calls.append((path, argv, env))
      raise _Execed   # a real exec never returns
    monkeypatch.setattr(installer.os, "execve", execve)
    monkeypatch.setattr(installer, "_stderr_to_log", lambda: None)   # not the stderr of pytest
    error = mocker.patch.object(installer.cloudlog, "error")
    mocker.patch.object(installer.urllib.request, "urlopen", side_effect=OSError("no network"))
    mocker.patch.object(installer.time, "sleep", side_effect=_Waits)
    with pytest.raises(_Execed if installer.is_installed() else _Waits):
      installer.run_mapd()
    return calls, [c.args[0] for c in error.call_args_list]

  def test_the_pinned_binary_starts_with_the_msgq_settings(self, tmp_path, monkeypatch, mocker):
    _setup(tmp_path, monkeypatch, installed=b"same", pinned=b"same", override=False)
    calls, errors = self._run(monkeypatch, mocker)
    (path, argv, env), = calls
    assert path == installer.MAPD_BINARY and argv == [path] and errors == []
    assert env["USE_MSGQ_PREFIX"] == "true" and env["MAPD_MSGQ_QUEUE_SIZE"] == "0"
    assert env["MAPD_MSGQ_HEADER"] == os.path.join(env["MAPD_OPENPILOT_DIR"], "msgq_repo", "msgq", "msgq.h")
    assert os.path.isfile(env["MAPD_MSGQ_HEADER"])
    assert os.path.isfile(os.path.join(env["MAPD_OPENPILOT_DIR"], "openpilot", "cereal", "services.py"))

  def test_a_changed_file_is_refused_at_every_start(self, tmp_path, monkeypatch, mocker):
    _setup(tmp_path, monkeypatch, installed=b"same", pinned=b"same", override=False)
    assert len(self._run(monkeypatch, mocker)[0]) == 1
    _write_binary(installer.MAPD_BINARY, b"SAME")   # same size: only the checksum can tell
    calls, errors = self._run(monkeypatch, mocker)
    assert calls == [] and "NOT started" in errors[0] and "NO MAP DATA" in errors[1]

  @pytest.mark.parametrize("override", [False, True])
  def test_the_15_reader_mapd_never_starts(self, tmp_path, monkeypatch, mocker, override):
    _setup(tmp_path, monkeypatch, installed=OLD_MAPD, pinned=b"new", override=override)
    calls, errors = self._run(monkeypatch, mocker)
    assert calls == [] and "15-reader" in errors[0]
    assert not installer.is_installed()   # so ensure_mapd() replaces it

  def test_a_test_build_starts_with_the_override(self, tmp_path, monkeypatch, mocker):
    _setup(tmp_path, monkeypatch, installed=b"test build", pinned=b"new", override=True)
    assert len(self._run(monkeypatch, mocker)[0]) == 1

  def test_missing_binary_or_broken_pin_is_refused(self, tmp_path, monkeypatch):
    _setup(tmp_path, monkeypatch, installed=b"same", pinned=b"same", override=False)
    os.remove(installer.MAPD_BINARY)
    assert "not installed" in installer.start_refusal()
    (tmp_path / "mapd_release.json").write_text('{"version": "v1"}')
    assert "cannot test" in installer.start_refusal()

  def test_a_new_pin_is_downloaded_and_then_starts(self, tmp_path, monkeypatch, mocker):
    # an update changed the pin and the old file is still there: manager starts this process only once
    _setup(tmp_path, monkeypatch, installed=b"old pin", pinned=b"new pin", override=False)
    get = mocker.patch.object(installer.urllib.request, "urlopen", side_effect=[OSError("no network")] * 3 + [io.BytesIO(b"new pin")])
    sleep = mocker.patch.object(installer.time, "sleep")
    started = []

    def execve(path, argv, env):
      started.append(Path(path).read_bytes())
      raise _Execed
    monkeypatch.setattr(installer.os, "execve", execve)
    monkeypatch.setattr(installer, "_stderr_to_log", lambda: None)
    with pytest.raises(_Execed):
      installer.run_mapd()
    assert started == [b"new pin"]
    assert get.call_count == 4 and [c.args[0] for c in sleep.call_args_list] == [10]

  def test_the_cores_are_set_before_mapd_starts(self, monkeypatch, mocker):
    monkeypatch.setattr(installer, "start_refusal", lambda: None)
    monkeypatch.setattr(installer, "_stderr_to_log", lambda: None)
    calls = mocker.Mock()
    monkeypatch.setattr(installer, "set_core_affinity", calls.cores)
    monkeypatch.setattr(installer.os, "execve", calls.execve)
    installer.run_mapd()
    assert [c[0] for c in calls.mock_calls] == ["cores", "execve"] and calls.cores.call_args.args == ([2, 3],)

  def test_the_command_reaches_run_mapd(self, monkeypatch, mocker):
    assert installer.MAPD_CMD[0] == sys.executable
    run = mocker.patch.object(installer, "run_mapd")
    monkeypatch.setattr(sys, "argv", ["installer.py", *installer.MAPD_CMD[3:]])
    installer.main()
    run.assert_called_once()

  def test_the_manager_starts_mapd_only_with_the_checksum_test(self):
    from openpilot.system.manager.process_config import managed_processes
    mapd = managed_processes["mapd"]
    assert mapd.cmdline == installer.MAPD_CMD
    assert mapd.should_run(False, None, None) and mapd.should_run(True, None, None)   # also without a binary: it downloads it


class TestReleaseFile:
  """The real mapd_release.json against this tree."""

  def test_reader_count_is_the_one_of_this_msgq(self):
    with open(os.path.join(installer.REPO_ROOT, "msgq_repo", "msgq", "msgq.h")) as f:
      readers = re.search(r"#define NUM_READERS (\d+)", f.read())
    assert readers and int(readers[1]) == installer.load_release()["msgq_readers"]

  def test_the_old_pins_are_refused_and_the_old_file_is_not_ours(self):
    rel = installer.load_release()
    assert "db99c010103da86db17dc7c196822e26c70be091066093629923c3b80d5648bc" in rel["refused_sha256"]   # v2.3.1
    assert rel["sha256"] not in rel["refused_sha256"]
    assert installer.MAPD_FILE != "mapd" and len(installer.MAPD_FILE) <= 15   # 15: /proc/<pid>/comm

  def test_the_way_back_to_v231_r25_stays_open(self):
    # 25 readers, so it is safe here: a revert of the pin must start it again
    assert "0922b60b49438ca9901bab6657c63ac0159896d70b2dbb4f3a93809e548165fc" not in installer.load_release()["refused_sha256"]

  def test_mapd_reads_the_size_of_every_service_it_opens(self):
    """mapd reads services.py as text and stops with 78 when a size is not the one of the live queue. If this fails, a service
    or the form of services.py changed: test the pinned mapd with it before a release."""
    from openpilot.cereal.services import SERVICE_LIST
    with open(os.path.join(installer.REPO_ROOT, "openpilot", "cereal", "services.py")) as f:
      text = f.read()
    sizes = dict(re.findall(r"^  (\w+) = (\d+(?: \* \d+)*)", text, re.M))
    for name in ("mapdOut", "mapdExtendedOut", "mapdIn", "carState", "modelV2", "selfdriveState", "gpsLocation", "gpsLocationExternal"):
      line = re.search(rf'^\s*"{name}": \((?:True|False), [\d.]+(?:, (?:\d+|None))?(?:, QueueSize\.(\w+))?\),', text, re.M)
      assert line, name
      assert math.prod(map(int, sizes[line[1] or "SMALL"].split("*"))) == SERVICE_LIST[name].queue_size, name


def test_no_url_yet_is_said_and_nothing_is_downloaded(monkeypatch, tmp_path, mocker):
  rel = {**installer.load_release(), "url": ""}
  monkeypatch.setattr(installer, "load_release", lambda: rel)
  monkeypatch.setattr(installer, "MAPD_BINARY", str(tmp_path / "mapd-r25"))
  get = mocker.patch.object(installer.urllib.request, "urlopen")
  err = mocker.patch.object(installer.cloudlog, "error")
  with pytest.raises(RuntimeError, match="no download url"):
    installer.ensure_mapd()
  assert err.call_count == 1 and not get.called


def test_the_reason_of_a_refusal_can_be_read_after_the_exit(tmp_path, monkeypatch):
  """A real exec: mapd's stderr goes to the log, from its first line, and trimming a log in use works."""
  mapd, log = tmp_path / "mapd", tmp_path / "mapd.log"
  mapd.write_text(f"#!/bin/sh\necho first >&2\n: > {log}\necho 'ERROR mapd stops, queue carState' >&2\nexit 78\n")
  mapd.chmod(0o755)
  log.write_text("of the mapd before")
  code = (f"import openpilot.system.mapd.installer as i; i.MAPD_BINARY, i.MAPD_LOG = {str(mapd)!r}, {str(log)!r}; "
          + "i.start_refusal = lambda: None; i.run_mapd()")
  done = subprocess.run([sys.executable, "-c", code], stderr=subprocess.DEVNULL, timeout=60, cwd=installer.REPO_ROOT)
  monkeypatch.setattr(installer, "MAPD_LOG", str(log))
  assert done.returncode == 78
  assert installer.last_log() == "ERROR mapd stops, queue carState"


def test_the_log_is_bounded(tmp_path, monkeypatch):
  monkeypatch.setattr(installer, "MAPD_LOG", str(tmp_path / "log"))
  installer.trim_log()
  assert "no mapd log" in installer.last_log()
  (tmp_path / "log").write_text("x" * installer.MAPD_LOG_MAX + "end")
  assert len(installer.last_log()) == 2000 and installer.last_log().endswith("end")
  installer.trim_log()
  assert os.path.getsize(tmp_path / "log") == 0
