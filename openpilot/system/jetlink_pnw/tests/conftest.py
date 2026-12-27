import pytest

from openpilot.system.jetlink_pnw import shadowd
from openpilot.system.jetlink_pnw.tests.loopback import Server


@pytest.fixture(autouse=True)
def stay_on_these_cores(monkeypatch):
  """On the comma take_core() would move pytest, for all later tests too."""
  monkeypatch.setattr(shadowd, "PC", True)
  monkeypatch.setattr(shadowd, "slow", None)


@pytest.fixture(autouse=True)
def close_servers():
  """Also when a test fails: the garbage collector reports an open socket in the middle of a later test, which then fails too."""
  yield
  while Server.running:
    Server.running[-1].close()
