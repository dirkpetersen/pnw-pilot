"""agnos20pnw: hardware setup that AGNOS 19.7 did and AGNOS 20 leaves to openpilot."""
import subprocess

import pytest

import openpilot.common.hardware.comma.hardware as hw

MAX_FREQ = "/sys/devices/system/cpu/cpufreq/policy{}/scaling_max_freq"


@pytest.fixture
def writes(monkeypatch):
  out: dict[str, str] = {}
  monkeypatch.setattr(hw, "sudo_write", lambda val, path: out.__setitem__(path, val))
  monkeypatch.setattr(hw, "affine_irq", lambda *a: None)
  monkeypatch.setattr(hw.HardwareComma, "amplifier", None)
  return out


def test_onroad_caps_both_cpu_clusters(writes):
  hw.HardwareComma().set_power_save(False)
  assert writes[MAX_FREQ.format(0)] == writes[MAX_FREQ.format(4)] == "1689600"


def test_power_save_does_not_write_the_offline_cluster(writes):
  hw.HardwareComma().set_power_save(True)
  assert not [p for p in writes if "policy4" in p]


def test_no_spi_thread_does_not_kill_hardwared(writes, monkeypatch):
  def no_match(*a, **kw):
    raise subprocess.CalledProcessError(1, a[0])  # what pgrep without a match gives
  monkeypatch.setattr(hw.subprocess, "check_output", no_match)
  monkeypatch.setattr(hw.subprocess, "run", lambda *a, **kw: None)
  monkeypatch.setattr(hw, "gpio_init", lambda *a: None)
  monkeypatch.setattr(hw, "gpio_set", lambda *a: None)
  hw.HardwareComma().initialize_hardware()
