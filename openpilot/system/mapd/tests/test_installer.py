"""mapdlog2pnw: ensure_mapd() must surface an ignored pin bump through cloudlog, not just print().

manager.py runs ensure_mapd() in a SEPARATE subprocess (system/manager/manager.py's _install_mapd)
and never reads that subprocess's stdout -- the only cloudlog line manager itself emits for this
case is the generic "mapd installer: binary present", which is true but silently hides that
the override flag is masking an ignored pin bump. Before this fix the only place the real warning
went was print(), which lands in the subprocess's stdout and nowhere else.

This test drives ensure_mapd() directly against a fake persistent dir + release file and asserts
cloudlog.warning fires exactly when override_shadows_pin() is True (override active AND the
installed binary's sha256 does not match the pin), and does not fire otherwise.
"""
import hashlib
import json
import os
import re
import stat
import subprocess
import sys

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
  """mapdlogmgr2pnw: manager logs present_status() itself, because the installer subprocess's cloudlog lines
  are dropped at boot (measured on the truck). These drive the real override/sha comparison."""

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


class TestStart:
  """port0113: mapd starts only through run_mapd(), and only with the right checksum. A mapd with another msgq reader
  count writes into live queues such as modelV2."""

  def _run(self, monkeypatch, mocker):
    """-> (exec calls, logged errors) of one start attempt."""
    calls = []

    def execve(path, argv, env):
      calls.append((path, argv, env))
      raise _Execed   # a real exec never returns
    monkeypatch.setattr(installer.os, "execve", execve)
    error = mocker.patch.object(installer.cloudlog, "error")
    with pytest.raises((_Execed, SystemExit)) as e:
      installer.run_mapd()
    if not calls:
      assert e.value.code == 1
    return calls, [c.args[0] for c in error.call_args_list]

  def test_the_pinned_binary_starts_with_the_msgq_settings(self, tmp_path, monkeypatch, mocker):
    _setup(tmp_path, monkeypatch, installed=b"same", pinned=b"same", override=False)
    calls, errors = self._run(monkeypatch, mocker)
    (path, argv, env), = calls
    assert path == installer.MAPD_BINARY and argv == [path] and errors == []
    assert env["USE_MSGQ_PREFIX"] == "true" and os.path.isfile(env["MAPD_MSGQ_HEADER"])

  def test_a_changed_file_is_refused_at_every_start(self, tmp_path, monkeypatch, mocker):
    _setup(tmp_path, monkeypatch, installed=b"same", pinned=b"same", override=False)
    assert len(self._run(monkeypatch, mocker)[0]) == 1
    _write_binary(installer.MAPD_BINARY, b"SAME")   # same size: only the checksum can tell
    calls, errors = self._run(monkeypatch, mocker)
    assert calls == [] and len(errors) == 1 and "NOT started" in errors[0]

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

  def test_the_command_reaches_run_mapd(self, monkeypatch, mocker):
    assert installer.MAPD_CMD[0] == sys.executable
    run = mocker.patch.object(installer, "run_mapd")
    monkeypatch.setattr(sys, "argv", ["installer.py", *installer.MAPD_CMD[3:]])
    installer.main()
    run.assert_called_once()

  def test_the_manager_starts_mapd_only_with_the_checksum_test(self):
    from openpilot.system.manager.process_config import managed_processes
    assert managed_processes["mapd"].cmdline == installer.MAPD_CMD

  def test_the_command_refuses_in_a_real_process(self):
    """Off-device there is no binary: the real command must exit with 1 and say why."""
    if os.path.exists(installer.MAPD_BINARY):
      pytest.skip("a mapd binary is installed here")
    r = subprocess.run(installer.MAPD_CMD, capture_output=True, text=True, timeout=60)
    assert r.returncode == 1 and "mapd NOT started" in r.stderr, r.stderr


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


def test_no_url_yet_is_said_and_nothing_is_downloaded(monkeypatch, tmp_path, mocker):
  rel = {**installer.load_release(), "url": ""}
  monkeypatch.setattr(installer, "load_release", lambda: rel)
  monkeypatch.setattr(installer, "MAPD_BINARY", str(tmp_path / "mapd-r25"))
  get = mocker.patch.object(installer.urllib.request, "urlopen")
  err = mocker.patch.object(installer.cloudlog, "error")
  with pytest.raises(RuntimeError, match="no download url"):
    installer.ensure_mapd()
  assert err.call_count == 1 and not get.called
