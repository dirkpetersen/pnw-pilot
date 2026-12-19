"""agnos20pnw: a D-Bus that is missing or too slow at UI start must not kill the UI process."""
import threading

import pytest

import openpilot.system.ui.lib.wifi_manager as wm_mod


@pytest.fixture
def started(monkeypatch):
  names = []
  monkeypatch.setattr(wm_mod, "Params", None)
  monkeypatch.setattr(threading.Thread, "start", lambda self: names.append(self.name))
  return names


@pytest.mark.parametrize("exc", [FileNotFoundError, TimeoutError, ConnectionRefusedError])
def test_no_dbus_at_start_is_logged_not_raised(monkeypatch, mocker, started, exc):
  def fail(bus):
    raise exc("system bus")
  monkeypatch.setattr(wm_mod, "open_dbus_connection_threading", fail)
  log = mocker.patch.object(wm_mod, "cloudlog")
  m = wm_mod.WifiManager()
  assert m._exit and m._router_main is None
  assert log.exception.call_count == 1
  assert started == [], "a worker without D-Bus only ends in an AttributeError"
