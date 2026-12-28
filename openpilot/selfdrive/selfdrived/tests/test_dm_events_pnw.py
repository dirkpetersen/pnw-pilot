"""port0113: selfdrived makes the driver monitoring events now (0.11.1: dmonitoringd did). Packet in, events out."""
import pytest

from openpilot.cereal import log
from opendbc.car.structs import car
from openpilot.selfdrive.selfdrived.events import AudibleAlert, ET, EVENTS, EventName, Priority

DM = log.DriverMonitoringState
DM_EVENTS = {getattr(EventName, n) for n in ("tooDistracted", "sleepWarning", "driverDistracted1", "driverDistracted2", "driverDistracted3",
                                             "driverUnresponsive1", "driverUnresponsive2", "driverUnresponsive3")}


@pytest.fixture
def sd():
  from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
  s = SelfdriveD(CP=car.CarParams.new_message(brand="ford", carFingerprint="FORD_F_150_LIGHTNING_MK1"))
  s.initialized = True
  return s


def dm_events(sd, asleep_warning=False, **fields):
  msg = DM.new_message(**fields)
  msg.visionPolicyState.alwaysOnSleep.warning = asleep_warning
  sd.sm.data["driverMonitoringState"], sd.sm.updated["driverMonitoringState"] = msg.as_reader(), True
  sd.update_events(car.CarState.new_message(canValid=True))
  return set(sd.events.names) & DM_EVENTS


@pytest.mark.parametrize("policy, kind", [("vision", "Distracted"), ("wheeltouch", "Unresponsive")])
@pytest.mark.parametrize("level", [1, 2, 3])
def test_each_alert_level_has_its_event_also_in_steering_only_mode(sd, policy, kind, level):
  assert not sd.enabled   # what selfdrived sees in steering only mode: the alert must not wait for "enabled"
  want = getattr(EventName, f"driver{kind}{level}")
  assert dm_events(sd, alertLevel=("none", "one", "two", "three")[level], activePolicy=policy) == {want}
  assert ET.PERMANENT in EVENTS[want], "a PERMANENT alert shows in every state"


def test_attentive_driver_has_no_event(sd):
  assert dm_events(sd, alertLevel="none", activePolicy="vision") == set()


@pytest.mark.parametrize("field", ["lockout", "alwaysOnLockout"])
def test_lockout_blocks_engagement(sd, field):
  assert dm_events(sd, **{field: True}) == {EventName.tooDistracted}
  assert ET.NO_ENTRY in EVENTS[EventName.tooDistracted]
  # as on 3devpnw: the param is cleared at ignition on, and selfdrived must not bring it back from a dmonitoringd that kept running
  assert not sd.params.get_bool("DriverTooDistracted")


def test_alerts_are_those_of_3devpnw():
  """Alert 1 is silent. The lockout has no minutes, and its priority is that of every other NO_ENTRY."""
  assert EVENTS[EventName.driverDistracted1][ET.PERMANENT].audible_alert == AudibleAlert.none
  no_entry = EVENTS[EventName.tooDistracted][ET.NO_ENTRY]
  assert (no_entry.alert_text_2, no_entry.priority) == ("Distraction Level Too High", Priority.LOW)


def test_sleep_warning_only_without_another_alert(sd):
  assert dm_events(sd, asleep_warning=True) == {EventName.sleepWarning}
  assert dm_events(sd, asleep_warning=True, alertLevel="three", activePolicy="vision") == {EventName.driverDistracted3}


@pytest.mark.parametrize("experimental", [True, False])
def test_experimental_mode_is_published_valid_in_every_frame(sd, experimental):
  """The planner reads an invalid or missing selfdriveStatePnw as "mode unknown"."""
  sent = []
  sd.pm = type("PM", (), {"send": staticmethod(lambda name, msg: sent.append((name, msg)))})()
  sd.experimental_mode = experimental
  for _ in range(3):
    sd.publish_selfdriveState(car.CarState.new_message())
  got = [m for n, m in sent if n == "selfdriveStatePnw"]
  assert [(m.valid, m.selfdriveStatePnw.experimentalMode) for m in got] == [(True, experimental)] * 3
