"""agnos20pnw: Tici hardware setup that AGNOS 19.7 did and AGNOS 20 leaves to openpilot."""
import subprocess

import pytest

import openpilot.system.hardware.tici.hardware as hw
from openpilot.system.hardware.tici import iwlist

MAX_FREQ = "/sys/devices/system/cpu/cpufreq/policy{}/scaling_max_freq"


@pytest.fixture
def writes(monkeypatch):
  out: dict[str, str] = {}
  monkeypatch.setattr(hw, "sudo_write", lambda val, path: out.__setitem__(path, val))
  monkeypatch.setattr(hw, "affine_irq", lambda *a: None)
  monkeypatch.setattr(hw.Tici, "amplifier", None)
  return out


def test_onroad_caps_both_cpu_clusters(writes):
  hw.Tici().set_power_save(False)
  assert writes[MAX_FREQ.format(0)] == writes[MAX_FREQ.format(4)] == "1689600"


def test_power_save_does_not_write_the_offline_cluster(writes):
  hw.Tici().set_power_save(True)
  assert not [p for p in writes if "policy4" in p]


def test_no_spi_thread_does_not_kill_hardwared(writes, monkeypatch):
  def no_match(*a, **kw):
    raise subprocess.CalledProcessError(1, a[0])  # what pgrep without a match gives
  monkeypatch.setattr(hw.subprocess, "check_output", no_match)
  monkeypatch.setattr(hw.os, "system", lambda cmd: 0)
  monkeypatch.setattr(hw, "gpio_init", lambda *a: None)
  monkeypatch.setattr(hw, "gpio_set", lambda *a: None)
  hw.Tici().initialize_hardware()


def test_missing_iwlist_is_logged(monkeypatch, mocker):
  log = mocker.patch("openpilot.common.swaglog.cloudlog")

  def missing(*a, **kw):
    raise FileNotFoundError("iwlist")
  monkeypatch.setattr(iwlist.subprocess, "check_output", missing)
  assert iwlist.scan() is None
  assert log.warning.call_count == 1
