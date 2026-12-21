"""radarvision2pnw: radarFault / radarTempUnavailable no longer disengage or block engagement (radard follows vision-only
leads instead); canError keeps its hard behaviour. Real StateMachine + real alert texts; the ces_events edge record."""
import types

import pytest

from cereal import car
from openpilot.selfdrive.selfdrived.events import ET, EventName, Events
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
from openpilot.selfdrive.selfdrived.state import State, StateMachine

RADAR_EVENTS = [EventName.radarFault, EventName.radarTempUnavailable]


def events(*names):
  ev = Events()
  for n in names:
    ev.add(n)
  return ev


@pytest.mark.parametrize("radar_event", RADAR_EVENTS)
def test_engagement_is_allowed(radar_event):
  sm = StateMachine()
  sm.update(events(EventName.pcmEnable, radar_event))
  assert sm.state == State.enabled
  assert ET.NO_ENTRY not in sm.current_alert_types


@pytest.mark.parametrize("radar_event", RADAR_EVENTS)
def test_engaged_stays_engaged(radar_event):
  sm = StateMachine()
  sm.update(events(EventName.pcmEnable))
  for _ in range(500):   # 5 s of the radar fault
    sm.update(events(radar_event))
  assert sm.state == State.enabled
  assert ET.PERMANENT in sm.current_alert_types


@pytest.mark.parametrize("radar_event", RADAR_EVENTS)
def test_alert_is_quiet_information(radar_event):
  ev = events(radar_event)
  assert not ev.contains(ET.SOFT_DISABLE) and not ev.contains(ET.NO_ENTRY) and not ev.contains(ET.IMMEDIATE_DISABLE)
  (alert,) = ev.create_alerts([ET.PERMANENT], [None, car.CarState.new_message(), None, False, 0, None])
  assert "Vision-only Following" in alert.alert_text_1
  assert alert.audible_alert == car.CarControl.HUDControl.AudibleAlert.none


def test_can_error_still_disengages():
  sm = StateMachine()
  sm.update(events(EventName.pcmEnable))
  sm.update(events(EventName.canError))
  assert sm.state == State.disabled


class FakeCes:
  def __init__(self):
    self.recs = []

  def log_take_control_alert(self, payload):
    self.recs.append(payload)


class FakeSM(dict):
  alive = None


def edge_harness():
  d = object.__new__(SelfdriveD)
  rr = car.RadarData.new_message()   # stands in for radarState: same .radarErrors field
  d.sm = FakeSM(radarState=types.SimpleNamespace(radarErrors=rr.errors))
  d.sm.alive = {'radarState': True}
  d.ces_pnw, d.events, d.radar_fallback_prev = FakeCes(), Events(), []
  return d, rr.errors


def test_ces_events_record_on_each_edge_only():
  d, errs = edge_harness()
  cs = car.CarState.new_message(vEgo=25.0)
  d._radar_fallback_edge(cs)
  errs.radarFault = True
  for _ in range(3):
    d._radar_fallback_edge(cs)
  errs.radarFault = False
  d._radar_fallback_edge(cs)
  assert [(r["name"], r["phase"], r["radarErr"]) for r in d.ces_pnw.recs] == [
    ("radarVisionOnly", "start", ["radarFault"]), ("radarVisionOnly", "end", ["radarFault"])]


def test_dead_radar_state_is_not_read_as_healthy():
  d, errs = edge_harness()
  cs = car.CarState.new_message(vEgo=25.0)
  errs.radarFault = True
  d._radar_fallback_edge(cs)
  d.sm.alive['radarState'], errs.radarFault = False, False   # dead: its last (or default) message reads healthy
  d._radar_fallback_edge(cs)
  assert [r["phase"] for r in d.ces_pnw.recs] == ["start"]   # no "end" from a dead radarState
