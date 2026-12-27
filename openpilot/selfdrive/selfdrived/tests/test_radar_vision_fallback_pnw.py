"""radarvision2pnw: radarFault / radarTempUnavailable no longer disengage or block engagement (radard follows vision-only
leads instead); canError keeps its hard behaviour. Real StateMachine + real alert texts, and the whole chain:
liveTracks as card.py builds it -> the real RadarD with a real SubMaster -> radarState/radarStatePnw -> the real
SelfdriveD.update_events (real SubMaster validity checks, so a commIssue from an invalid radarState shows up).
Since 2026-12-20 (owner) selfdrived raises no radar alert at all: the lower-right box shows vision-only
(selfdrive/ui/onroad/tests/test_radar_vision_line_pnw.py); selfdrived keeps canError and the ces_events record."""
import pytest

from openpilot.cereal import log, messaging
from opendbc.car.structs import car
from opendbc.car import structs
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.radard import RADAR_RECOVER_S, RadarD
from openpilot.selfdrive.controls.tests.test_radar_vision_fallback_pnw import PM, Feed
from openpilot.selfdrive.selfdrived.events import ET, EVENTS, EventName, Events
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
  assert alert.audible_alert == log.SelfdriveState.AudibleAlert.none


def test_can_error_still_disengages():
  sm = StateMachine()
  sm.update(events(EventName.pcmEnable))
  sm.update(events(EventName.canError))
  assert sm.state == State.disabled


class Chain:
  """radard (real) -> selfdrived (real). Every other selfdrived input is a default message marked valid; the planner's
  longitudinalPlan.valid is radarState.valid, as longitudinal_planner.py computes it (all_checks incl. radarState).
  The selfdrived SubMaster runs in SIMULATION mode only to relax alive/frequency (one radard tick feeds 5 selfdrived
  ticks of identical messages); validity, which is what radarState carries, is checked for real."""
  def __init__(self):
    self.prefix = OpenpilotPrefix()
    self.prefix.__enter__()
    cp = structs.CarParams.new_message(brand="tesla", carFingerprint="TESLA_MODEL_S_HW3", openpilotLongitudinalControl=True)
    self.sd = SelfdriveD(CP=cp)
    self.sd.sm.simulation = True
    self.sd.initialized = True
    self.recs: list[dict] = []
    self.sd.ces_pnw.log_take_control_alert = self.recs.append   # the real ces_pnw otherwise; only the writer is captured
    self.rd, self.feed, self.t = RadarD(), Feed(), 1.0

  def close(self):
    self.prefix.__exit__(None, None, None)

  def tick(self, invalid=(), gear=car.CarState.GearShifter.drive, **errors):
    """One radard tick; returns the selfdrived event names of the last of its 5 selfdrived ticks. `invalid` = selfdrived
    inputs sent with valid=False, `gear` = carState gear (park = wrongGear, a disabling event)."""
    self.feed.tick(self.rd, **errors)
    pm = PM()
    self.rd.publish(pm)
    radar = {s: m.as_reader() for s, m in pm.sent.items()}
    for _ in range(5):
      msgs = []
      for s in self.sd.sm.services:
        if s in radar:
          msgs.append(radar[s])
          continue
        try:
          m = messaging.new_message(s, valid=True)
        except Exception:
          m = messaging.new_message(s, 0, valid=True)
        if s == 'longitudinalPlan':
          m.valid = radar['radarState'].valid
        if s in invalid:
          m.valid = False
        elif s == 'extrinsicsCalibration':
          m.extrinsicsCalibration.rpyCalib = [0.0, 0.0, 0.0]
          m.extrinsicsCalibration.calStatus = log.ExtrinsicsCalibration.Status.calibrated
          m.extrinsicsCalibration.calPerc = 100
        elif s == 'deviceMotion':
          m.deviceMotion.posenetOK, m.deviceMotion.inputsOK, m.deviceMotion.sensorsOK = True, True, True
        elif s == 'vehicleParameters':
          m.vehicleParameters.valid = True
        elif s == 'deviceState':
          m.deviceState.freeSpacePercent = 90
        msgs.append(m.as_reader())
      self.sd.sm.update_msgs(self.t, msgs)
      self.t += DT_MDL / 5
      self.sd.events.clear()
      self.sd.update_events(car.CarState.new_message(canValid=True, vEgo=20.0, gearShifter=gear,
                                                     cruiseState={'available': True}))
    return self.sd.events.names


@pytest.fixture
def chain():
  c = Chain()
  yield c
  c.close()


def test_healthy_radar_no_radar_or_comm_events(chain):
  for _ in range(5):
    names = chain.tick()
  assert not {EventName.commIssue, EventName.radarFault, EventName.radarTempUnavailable, EventName.canError} & set(names)


@pytest.mark.parametrize("flag,event", [("radarFault", EventName.radarFault), ("wrongConfig", EventName.radarFault),
                                        ("radarUnavailableTemporary", EventName.radarTempUnavailable)])
def test_vision_only_raises_no_event_and_no_comm_issue(chain, flag, event):
  for _ in range(5):
    healthy = set(chain.tick())   # the harness's own default-message events, the same with any radar state
  # no disabling event in the baseline: one would hide commIssue (selfdrived adds it only when no other system error)
  assert not any(ET.SOFT_DISABLE in EVENTS[e] or ET.IMMEDIATE_DISABLE in EVENTS[e] for e in healthy), healthy
  for _ in range(20):
    names = chain.tick(**{flag: True})
    assert set(names) == healthy, "a vision-only radar adds no event (the lower-right box shows it)"
    assert event not in names and EventName.commIssue not in names
  recs = [r for r in chain.recs if r.get("name") == "radarVisionOnly"]
  assert [(r["phase"], r["radarErr"]) for r in recs] == [("start", [flag])]


def test_can_error_still_invalidates_and_disables(chain):
  for _ in range(5):
    chain.tick()
  names = chain.tick(canError=True, radarFault=True)
  assert EventName.canError in names
  assert not chain.sd.sm.valid['radarState'] and not chain.sd.sm.all_checks()   # invalid exactly as before
  assert chain.sd.events.contains(ET.IMMEDIATE_DISABLE)


def test_record_covers_the_whole_debounced_episode_without_an_alert(chain):
  """A flapping radar: no radar alert at any time, and ces_events gets one start and one end."""
  for _ in range(5):
    chain.tick()
  hold = int(round(RADAR_RECOVER_S / DT_MDL))
  for _ in range(4):                       # pulses of 1 faulted tick every 1.5 s
    assert not set(RADAR_EVENTS) & set(chain.tick(radarFault=True))
    for _ in range(int(1.5 / DT_MDL)):
      assert not set(RADAR_EVENTS) & set(chain.tick())
  for _ in range(hold):
    names = chain.tick()
  assert not set(RADAR_EVENTS) & set(names)
  recs = [r for r in chain.recs if r.get("name") == "radarVisionOnly"]
  assert [(r["name"], r["phase"], r["radarErr"]) for r in recs] == [
    ("radarVisionOnly", "start", ["radarFault"]), ("radarVisionOnly", "end", ["radarFault"])]


@pytest.mark.parametrize("flag", ["radarFault", "radarUnavailableTemporary"])
def test_vision_only_does_not_hide_comm_issue_behind_another_disabling_event(flag):
  """Another disabling event (wrongGear) + an invalid stream (lateralDelay): commIssue and its log must be exactly what
  they are with a healthy radar, and no radar event is added."""
  got = {}
  for case in ("healthy", "vision"):
    c = Chain()
    try:
      for _ in range(5):
        c.tick()
      kw = {flag: True} if case == "vision" else {}
      names = c.tick(invalid=("lateralDelay",), gear=car.CarState.GearShifter.park, **kw)
      got[case] = (EventName.commIssue in names, c.sd.logged_comm_issue)
      assert EventName.wrongGear in names
      if case == "vision":
        assert not set(RADAR_EVENTS) & set(names)
    finally:
      c.close()
  assert got["healthy"][0] and got["healthy"][1]["invalid"] == ["lateralDelay"]
  assert got["vision"] == got["healthy"]
