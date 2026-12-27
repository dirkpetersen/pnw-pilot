"""fsdguard2pnw: on the Tesla Raven the comma engages only with stock Autosteer/FSD off (TACC only), unless the
TeslaCommaOverridesFsd toggle is ON. carStatePnw.teslaAutopilot (card, from the opendbc carstate) -> selfdrived.fsd_guard_events -> the real
StateMachine and the real alert texts."""
from types import SimpleNamespace

import pytest

from openpilot.cereal import custom
from opendbc.car.structs import car
from openpilot.selfdrive.selfdrived.events import ET, EventName, EventNamePnw, Events
from openpilot.selfdrive.selfdrived.mads_pnw import has_blocking_event
from openpilot.selfdrive.selfdrived.selfdrived import fsd_guard_events
from openpilot.selfdrive.selfdrived.state import State, StateMachine

TA = custom.CarStatePnw.TeslaAutopilot
BLOCKED = [TA.selected, TA.stockSteering, TA.missing]


def events_for(state, overrides=False, extra=()):
  ev = Events()
  for e in fsd_guard_events(state, overrides) + list(extra):
    ev.add(e)
  return ev


def try_engage(state, overrides=False):
  sm = StateMachine()
  sm.update(events_for(state, overrides, [EventName.pcmEnable]))
  return sm


class FakeSM(dict):
  def __init__(self, state, alive=True, valid=True):
    super().__init__(carStatePnw=SimpleNamespace(teslaAutopilot=state))
    self.alive, self.valid = {"carStatePnw": alive}, {"carStatePnw": valid}


def alert_texts(ev, types, state, **feed):
  return [(a.alert_text_1, a.alert_text_2) for a in ev.create_alerts(types, [None, car.CarState.new_message(), FakeSM(state, **feed), False, 0, None])]


def test_tacc_only_engages():
  assert try_engage(TA.taccOnly).state == State.enabled


@pytest.mark.parametrize("state", BLOCKED)
def test_anything_else_is_no_entry(state):
  sm = try_engage(state)
  assert sm.state == State.disabled
  assert ET.NO_ENTRY in sm.current_alert_types


@pytest.mark.parametrize("state", BLOCKED + [TA.taccOnly, TA.unavailable])
def test_toggle_on_is_the_old_behaviour(state):
  assert fsd_guard_events(state, True) == []
  assert try_engage(state, overrides=True).state == State.enabled


def test_other_cars_are_untouched():
  assert fsd_guard_events(TA.unavailable, False) == []


def test_owner_wording_and_missing_says_missing():
  ev = events_for(TA.selected)
  assert alert_texts(ev, [ET.NO_ENTRY], TA.selected) == [
    ("FSD/Autosteer selected", "Unplug comma to use FSD, or select TACC only for comma")]
  assert alert_texts(events_for(TA.missing), [ET.NO_ENTRY], TA.missing) == [
    ("Tesla Autopilot status missing", "Comma cannot check the FSD setting")]


def test_engaged_then_stock_starts_warns_and_keeps_steering():
  sm = try_engage(TA.taccOnly)
  ev = events_for(TA.stockSteering)
  for _ in range(500):                       # 5 s of stock steering while engaged: no disengage, no soft-disable
    enabled, active = sm.update(ev)
    assert (enabled, active) == (True, True) and sm.state == State.enabled
  assert ET.WARNING in sm.current_alert_types
  texts = alert_texts(ev, sm.current_alert_types, TA.stockSteering)
  assert ("The comma is steering, not FSD", "Stock Autopilot started; its steering is blocked") in texts
  assert not has_blocking_event(ev), "MADS lateral-only must not be dropped either"


def test_not_latched():
  sm = try_engage(TA.taccOnly)
  sm.update(events_for(TA.stockSteering))
  assert fsd_guard_events(TA.taccOnly, False) == []
  sm.state = State.disabled
  sm.update(events_for(TA.taccOnly, extra=[EventName.pcmEnable]))
  assert sm.state == State.enabled


def test_stock_warning_only_while_stock_steers():
  assert EventNamePnw.teslaStockSteering in fsd_guard_events(TA.stockSteering, False)
  for s in (TA.selected, TA.missing):
    assert fsd_guard_events(s, False) == [EventNamePnw.teslaFsdSelected]


def test_dead_feed_says_missing_not_fsd_selected():
  for feed in ({"alive": False}, {"valid": False}):
    assert alert_texts(events_for(TA.missing), [ET.NO_ENTRY], TA.taccOnly, **feed) == [
      ("Tesla Autopilot status missing", "Comma cannot check the FSD setting")]


@pytest.fixture
def make_sd():
  """The real SelfdriveD of a car, with a carStatePnw feed the test sets."""
  from opendbc.car import structs
  from openpilot.common.params import Params
  from openpilot.common.prefix import OpenpilotPrefix
  from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
  with OpenpilotPrefix():
    def make(brand="tesla", fp="TESLA_MODEL_S_HW3", overrides=False):
      Params().put_bool("TeslaCommaOverridesFsd", overrides, block=True)
      sd = SelfdriveD(CP=structs.CarParams.new_message(brand=brand, carFingerprint=fp))
      assert sd.comma_overrides_fsd is overrides
      sd.initialized = True
      return sd
    yield make


def feed(sd, state=None, alive=True, valid=True):
  sd.sm.alive["carStatePnw"], sd.sm.valid["carStatePnw"] = alive, valid
  if state is not None:
    sd.sm.data["carStatePnw"] = custom.CarStatePnw.new_message(teslaAutopilot=state).as_reader()
  sd.update_events(car.CarState.new_message(canValid=False))
  return EventNamePnw.teslaFsdSelected in sd.events.names


@pytest.mark.parametrize("overrides, expected", [(False, True), (True, False)])
def test_selfdrived_wiring(make_sd, overrides, expected):
  """The toggle is read at start and the guard event reaches self.events from update_events."""
  assert feed(make_sd(overrides=overrides), TA.selected) is expected


def test_selfdrived_dead_or_invalid_feed_blocks_on_the_tesla(make_sd, monkeypatch):
  from openpilot.selfdrive.selfdrived import steer_limit_pnw
  errors = []
  monkeypatch.setattr(steer_limit_pnw.cloudlog, "error", lambda m, *a: errors.append(m) if "FSD guard" in m else None)
  sd = make_sd()
  assert not feed(sd, TA.taccOnly)
  assert errors == []
  assert feed(sd, alive=False)
  assert len(errors) == 1 and "FSD guard" in errors[0], "a feed that was live is reported at once"
  assert feed(sd, alive=True, valid=False)
  assert not feed(sd, TA.taccOnly), "not latched"


def test_selfdrived_start_blocks_but_logs_only_after_a_second(make_sd, monkeypatch):
  from openpilot.selfdrive.selfdrived import steer_limit_pnw
  from openpilot.selfdrive.selfdrived.events import EVENTS
  errors = []
  monkeypatch.setattr(steer_limit_pnw.cloudlog, "error", lambda m, *a: errors.append(m) if "FSD guard" in m else None)
  assert set(EVENTS[EventNamePnw.teslaFsdSelected]) == {ET.NO_ENTRY}, "nothing on the screen until the driver tries to engage"
  sd = make_sd()
  for _ in range(99):
    assert feed(sd, alive=False)
  assert errors == []
  feed(sd, alive=False)
  assert len(errors) == 1


def test_selfdrived_lightning_ignores_the_feed(make_sd):
  sd = make_sd("ford", "FORD_F_150_LIGHTNING_MK1")
  assert not sd.fsd_guard
  assert not feed(sd, TA.unavailable)
  assert not feed(sd, alive=False)
  assert not feed(sd, valid=False)


def test_selfdrived_reads_the_cluster_unit_from_the_live_feed(make_sd):
  """units2pnw, telemetry only: a dead or invalid feed is unknown, not the last unit."""
  sd = make_sd("ford", "FORD_F_150_LIGHTNING_MK1")
  sd.sm.data["carStatePnw"] = custom.CarStatePnw.new_message(speedClusterUnit="kph").as_reader()
  for alive, valid, unit in ((True, True, "kph"), (False, True, "unknown"), (True, False, "unknown")):
    sd.sm.alive["carStatePnw"], sd.sm.valid["carStatePnw"] = alive, valid
    assert sd._set_speed_unit() == unit
