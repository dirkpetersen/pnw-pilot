"""scarab2pnw: a dropped (non-finite) model frame is published valid=False; selfdrived must make that loud (commIssue)."""
import pytest

from openpilot.selfdrive.selfdrived.events import ET, EVENTS, EventName
from openpilot.selfdrive.selfdrived.tests.test_radar_vision_fallback_pnw import Chain


@pytest.mark.parametrize("service", ["modelV2", "driverMonitoringState"])
def test_invalid_model_output_raises_comm_issue(service):
  c = Chain()
  try:
    for _ in range(5):
      names = c.tick()  # the radar chain warms up in these ticks
    assert EventName.commIssue not in names
    assert EventName.commIssue in c.tick(invalid=(service,))
    assert c.sd.logged_comm_issue["invalid"] == [service]
  finally:
    c.close()
  assert {ET.SOFT_DISABLE, ET.NO_ENTRY} <= set(EVENTS[EventName.commIssue])
