"""A crash of a process that does not drive the car must not block engagement; a crash of any other one must."""
import pytest

from openpilot.cereal import log
from opendbc.car.structs import car
from openpilot.selfdrive.selfdrived.events import EventName


@pytest.mark.parametrize("name, blocks", [
  *((n, False) for n in ("mapd", "mapd_configd", "location_servicesd", "curvedb_updated", "tailscale_pnw", "jetlinkd", "jetlink_shadowd",
                            "updated", "network_arbiterd")),
  *((n, True) for n in ("card", "modeld", "dmonitoringd")),
])
def test_a_crashed_process(name, blocks):
  from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
  from openpilot.system.manager.process_config import managed_processes
  assert name in managed_processes, "a renamed process would block engagement again"
  sd = SelfdriveD(CP=car.CarParams.new_message(brand="ford", carFingerprint="FORD_F_150_LIGHTNING_MK1"))
  sd.initialized = True
  ms = log.ManagerState.new_message(processes=[{"name": name, "running": False, "shouldBeRunning": True}])
  sd.sm.data["managerState"], sd.sm.recv_frame["managerState"] = ms.as_reader(), 1
  sd.update_events(car.CarState.new_message(canValid=True))
  assert (EventName.processNotRunning in sd.events.names) is blocks
