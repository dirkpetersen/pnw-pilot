import pytest

from openpilot.selfdrive.monitoring.dm_config import load_dm_timeouts


@pytest.fixture(autouse=True)
def no_dm_json_of_this_host(tmp_path, monkeypatch):
  """The root conftest gives each test its own params; dm.json has a fixed path, so a test on the comma would read the owner's file."""
  monkeypatch.setattr(load_dm_timeouts, "__defaults__", (str(tmp_path / "no_dm.json"), None))
