import pytest

from openpilot.system.jetlink_pnw.tests.loopback import Server


@pytest.fixture(autouse=True)
def close_servers():
  """Also when a test fails: the garbage collector reports an open socket in the middle of a later test, which then fails too."""
  yield
  while Server.running:
    Server.running[-1].close()
