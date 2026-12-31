"""A crash of a process that does not drive the car must not block engagement; a crash of any other one must."""
import pytest

from openpilot.cereal import log, messaging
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


def test_the_event_comes_and_goes_with_the_message():
  """The set of stopped processes is built only for a new managerState (2 Hz), so the event must be there in the same cycle and stay."""
  from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
  sd = SelfdriveD(CP=car.CarParams.new_message(brand="ford", carFingerprint="FORD_F_150_LIGHTNING_MK1"))
  sd.initialized = True

  def cycle(*running):
    msgs = []
    if running:
      msg = messaging.new_message("managerState")
      msg.managerState.processes = [{"name": n, "running": r, "shouldBeRunning": True} for n, r in zip(("card", "modeld"), running, strict=True)]
      msgs.append(msg.as_reader())
    sd.sm.update_msgs(0., msgs)
    sd.update_events(car.CarState.new_message(canValid=True))
    return EventName.processNotRunning in sd.events.names

  assert not cycle()                   # no message yet
  assert not cycle(True, True)
  assert not cycle()
  assert cycle(False, True)            # stopped: in this cycle
  assert cycle()                       # no new message: the event stays
  assert cycle(True, False) and sd.not_running == {"modeld"}
  assert not cycle(True, True)         # and is gone in this cycle
  assert not cycle()
