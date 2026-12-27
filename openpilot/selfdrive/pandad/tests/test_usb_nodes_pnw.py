"""agnos20pnw: pandad opens a panda's USB node itself when AGNOS 20's uevent helper has not run yet."""
import os
import subprocess

import pytest

from openpilot.selfdrive.pandad import pandad


@pytest.fixture
def usb(tmp_path, monkeypatch, mocker):
  """add(vid, devnum, mode) makes a fake device; run() returns the nodes that were opened."""
  opened, rc = [], {"rc": 0}

  def fake_run(cmd, check):
    assert cmd[:3] == ["sudo", "chmod", "664"]
    opened.append(os.path.relpath(cmd[3], tmp_path / "dev"))
    if rc["rc"] == 0:
      os.chmod(cmd[3], 0o664)
    return subprocess.CompletedProcess(cmd, rc["rc"])
  monkeypatch.setattr(pandad.subprocess, "run", fake_run)
  monkeypatch.setattr(pandad.os, "access", lambda p, mode: os.stat(p).st_mode & 0o600 == 0o600)  # also when run as root

  def add(vid, devnum, mode):
    d = tmp_path / "sys" / f"1-{devnum}"
    d.mkdir(parents=True)
    for k, v in (("idVendor", vid), ("busnum", "1"), ("devnum", str(devnum))):
      (d / k).write_text(v + "\n")
    node = tmp_path / "dev" / "001" / f"{devnum:03d}"
    node.parent.mkdir(parents=True, exist_ok=True)
    node.touch()
    node.chmod(mode)

  def run():
    pandad.open_panda_usb_nodes(str(tmp_path / "sys"), str(tmp_path / "dev"))
    return opened
  return add, run, rc, mocker.patch.object(pandad, "cloudlog")


@pytest.mark.parametrize("vid", ["3801", "bbaa", "0483"])
def test_closed_panda_node_is_opened_and_logged(usb, vid):
  add, run, _, log = usb
  add(vid, 12, 0o000)
  assert run() == ["001/012"]
  assert log.warning.call_count == 1 and log.error.call_count == 0


def test_open_node_and_other_devices_are_left_alone(usb):
  add, run, _, log = usb
  add("3801", 2, 0o664)
  add("2c7c", 3, 0o000)  # the modem
  assert run() == [] and log.mock_calls == []


def test_failed_chmod_is_an_error(usb):
  add, run, rc, log = usb
  add("3801", 2, 0o000)
  rc["rc"] = 1
  run()
  assert log.error.call_count == 1


def test_device_gone_while_reading_is_skipped(usb, tmp_path):
  add, run, _, _ = usb
  add("3801", 2, 0o000)
  add("3801", 3, 0o000)
  (tmp_path / "sys" / "1-2" / "devnum").unlink()
  (tmp_path / "sys" / "1-3" / "devnum").write_text("")
  assert run() == []


def test_the_background_loop_survives_an_error(monkeypatch, mocker):
  """A panda that was reset waits for this loop, so one error must not end it."""
  calls = mocker.patch.object(pandad, "open_panda_usb_nodes", side_effect=[OSError("sysfs"), None, KeyboardInterrupt])
  log = mocker.patch.object(pandad, "cloudlog")
  monkeypatch.setattr(pandad.time, "sleep", lambda s: None)
  with pytest.raises(KeyboardInterrupt):
    pandad.keep_panda_usb_nodes_open()
  assert calls.call_count == 3 and log.exception.call_count == 1
