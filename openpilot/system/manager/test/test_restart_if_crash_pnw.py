"""port0113: upstream removed restart_if_crash from the manager. Without it a crash of card, ui or the LTE watchdog lasts for the drive."""
from types import SimpleNamespace

import pytest

import openpilot.system.manager.process as process
from openpilot.system.manager.process import PythonProcess, ensure_running
from openpilot.system.manager.process_config import managed_processes

RESTARTED = {"ui", "card", "network_arbiterd", "mapd_configd", "tailscale_pnw", "jetlinkd", "jetlink_shadowd", "curvedb_updated"}


def test_the_processes_that_are_restarted():
  assert {n for n, p in managed_processes.items() if p.restart_if_crash} == RESTARTED


@pytest.mark.parametrize("restart", [True, False])
def test_dead_process_is_started_again_only_with_the_flag(mocker, restart):
  log = mocker.patch.object(process, "cloudlog")
  p = PythonProcess("x", "openpilot.x", lambda *a: True, restart_if_crash=restart)
  p.proc = SimpleNamespace(is_alive=lambda: False, exitcode=1, pid=1, join=lambda t: None)
  started = mocker.patch.object(process, "Process")
  ensure_running([p], started=True, params=None, CP=None)
  assert started.call_count == int(restart)
  assert log.error.call_count == int(restart)


def test_living_process_is_left_alone(mocker):
  p = PythonProcess("x", "openpilot.x", lambda *a: True, restart_if_crash=True)
  p.proc = SimpleNamespace(is_alive=lambda: True, exitcode=None, pid=1)
  started = mocker.patch.object(process, "Process")
  ensure_running([p], started=True, params=None, CP=None)
  assert started.call_count == 0
