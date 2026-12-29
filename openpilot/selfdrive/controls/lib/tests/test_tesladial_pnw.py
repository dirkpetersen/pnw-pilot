"""tesladial2pnw: on the Tesla with openpilot longitudinal the distance dial of the stalk (1 to 7) is the time gap.

Chain under test: 0x45 frames -> real CarInterface (opendbc) -> card's real carStatePnw -> the real LongitudinalPlanner.
"""
import json

import numpy as np
import pytest

from openpilot.cereal import custom, log
from opendbc.car import structs
from opendbc.car.tesla.tests.test_tesladial_pnw import RECORDED, Car, canbus  # noqa: F401
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.card import Car as Card
from openpilot.selfdrive.controls.lib import longitudinal_planner as lp, tesladial_pnw as td
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import get_T_FOLLOW
from openpilot.selfdrive.controls.lib.pnw_vehicle import PnwVehicle
from openpilot.selfdrive.controls.lib.tests.stopgo_sim import make_cp as tesla_cp
from openpilot.selfdrive.controls.lib.tests.test_fordgap_pnw import (Mem, clock, drive as sd_drive, lightning_cp, sd as truck_sd,  # noqa: F401
                                                                      steering_only, texts)
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
from openpilot.selfdrive.test.longitudinal_maneuvers.plant import Plant

P = log.LongitudinalPersonality
DT = 0.05
T = {1: 1.25, 2: 1.45, 3: 1.65, 4: 1.85, 5: 2.05, 6: 2.25, 7: 2.45}


@pytest.fixture(autouse=True)
def tuning(monkeypatch, tmp_path):
  path = tmp_path / "tesladial.json"
  monkeypatch.setattr(td, "TUNING_PATH", str(path))
  return path


@pytest.fixture
def logs(monkeypatch):
  lines = []
  for level in ("error", "warning", "exception"):
    monkeypatch.setattr(cloudlog, level, lambda msg, *a, level=level, **k: lines.append((level, msg)) if "tesladial2pnw" in str(msg) else None)
  return lines


def test_the_table_and_its_ends():
  assert td.DIAL_T == T and td.T_MIN <= T[1] == get_T_FOLLOW(P.aggressive) and T[7] < td.T_MAX == 2.5


def steps(dial, pos, seconds, baseline=1.25, active=True):
  return [dial.step(pos, baseline, DT, active) for _ in range(round(seconds * 20))]


# ---------------------------------------------------------------- the T

@pytest.mark.parametrize("personality", [P.aggressive, P.standard, P.relaxed])
def test_each_position_with_every_personality(personality):
  for pos, t in T.items():
    assert steps(td.DialGap(), pos, 10, get_T_FOLLOW(personality))[-1] == t


@pytest.mark.parametrize("pos", [0, 8, 255])
def test_never_a_setting_is_the_personality(pos, logs):
  dial = td.DialGap()
  assert set(steps(dial, pos, 10, 1.75, active=False)) == {None} and logs == []
  assert set(steps(dial, pos, 10, 1.75)) == {None} and (dial.last, dial.ok) == (None, None)
  assert [lv for lv, _ in logs] == ["error"]
  assert dial.step(pos, 1.45, DT, True) is None      # a new personality counts at once, as before


def test_a_new_setting_comes_in_slowly_and_set_starts_at_the_new_one():
  dial = td.DialGap()
  t = [1.25] + steps(dial, 7, 7) + steps(dial, 1, 7)
  assert max(t) == 2.45 and t[-1] == 1.25 and np.abs(np.diff(t)).max() <= 0.2 * DT + 1e-9
  assert steps(dial, 5, 0.05, active=False) == [2.05] and steps(dial, 5, 0.05) == [2.05]


@pytest.mark.parametrize("personality", [P.aggressive, P.standard, P.relaxed])
@pytest.mark.parametrize("pos", list(T))
def test_a_loss_never_makes_the_gap_shorter(pos, personality):
  dial, base = td.DialGap(), get_T_FOLLOW(personality)
  steps(dial, pos, 10, base)
  t = [T[pos]] + steps(dial, 0, 10, base)
  assert t == sorted(t) and t[-1] == max(T[pos], base) and max(np.diff(t)) <= 0.2 * DT + 1e-9
  assert (dial.last, dial.ok) == (pos, False)
  assert steps(dial, 0, 1, base, active=False)[-1] == steps(dial, 0, 1, base)[0] == max(T[pos], base)   # also after a new SET
  assert steps(dial, 2, 10, base)[-1] == T[2] and dial.ok is True


def test_a_flapping_value_is_logged_at_most_once_per_10_s(clock, logs):  # noqa: F811
  dial = td.DialGap()

  def run(pos, seconds):
    for _ in range(round(seconds * 20)):
      dial.step(pos, 1.25, DT, True)
      clock.t += DT
  dial.step(7, 1.25, DT, False)
  assert logs == []                                      # only while engaged
  run(7, 1)
  assert [lv for lv, _ in logs] == ["warning"]
  for _ in range(300):
    run(0, 0.1)
    run(7, 0.1)
  assert [lv for lv, _ in logs] == ["warning", "error"] and "position 7 stays" in logs[1][1]
  run(7, 10.1)
  assert len(logs) == 3 and logs[2][0] == "warning"      # it is over
  for _ in range(6):                                     # each time long enough to be a new loss, or with a new position
    run(0, 1)
    run(3, 1)
    run(0, 1)
    run(4, 1)
  assert sum(lv == "error" for lv, _ in logs) <= 1 + 3


# ---------------------------------------------------------------- the live file

def test_the_file_is_live_and_a_broken_one_keeps_the_last_good_values(tuning, clock, logs, monkeypatch):  # noqa: F811
  dial = td.DialGap()

  def read(text):
    tuning.write_text(text) if text is not None else tuning.unlink()
    clock.t += 1.1
    dial.step(0, 1.25, DT, False)
    return dial.t
  good = T | {1: 1.2, 7: 2.5}
  assert read('{"1": 1.2, "7": 2.5}') == good
  for broken in ('{"1": 1.2, "7"', "", "[]", '{"1": 1.2, "7": 2.51}', '{"1": 0.99, "7": 2.5}', '{"1": 1.2, "7": NaN}', '{"1": 1.2, "7": true}',
                 '{"1": 1.2, "7": "2"}', '{"1": 1.2, "7": null}', '{"1": 1.2, "7": 2.5, "8": 2, "x": 1}', "[" * 50000, '{"1": 1.1}' + " " * 65536):
    logs.clear()
    assert read(broken) == good, broken
    assert [lv for lv, _ in logs] == ["error"], broken
    read(broken)
    assert len(logs) == 1                            # not again for the same fault
  tuning.write_bytes(b"\xff\xfe")
  clock.t += 1.1
  dial.step(0, 1.25, DT, False)
  assert dial.t == good
  monkeypatch.setattr(td, "TUNING_PATH", str(tuning.parent))       # a directory
  clock.t += 1.1
  dial.step(0, 1.25, DT, False)
  assert dial.t == good and "not a regular file" in logs[-1][1]
  monkeypatch.setattr(td, "TUNING_PATH", str(tuning))
  assert read(json.dumps({"3": 1.5})) == T | {3: 1.5}
  assert read(None) == T


# ---------------------------------------------------------------- the capability and card

def test_only_the_tesla_with_openpilot_longitudinal():
  cp = tesla_cp()
  assert PnwVehicle(cp).dial_gap and not PnwVehicle(cp).truck_gap and lp.LongitudinalPlanner(cp).dial is not None
  cp.openpilotLongitudinalControl = False
  assert not PnwVehicle(cp).dial_gap
  for other in (lightning_cp(), lightning_cp(alpha_long=False), None):
    assert not PnwVehicle(other).dial_gap
  assert lp.LongitudinalPlanner(lightning_cp()).dial is None


def carder(ci):
  """card with this interface, only the parts of the end of step()."""
  card = Card.__new__(Card)
  card.CI, card.CP, card._pscmlim, card._cspnw_err = ci, ci.CP, None, 0
  card._dial_gap = PnwVehicle(ci.CP).dial_gap
  card.sent = []
  card.pm = type("Pm", (), {"send": lambda self, name, msg: card.sent.append(msg.carStatePnw)})()
  return card


def test_the_recorded_dial_moves_reach_the_planner():
  car = Car()
  card, dial, seen = carder(car.CI), td.DialGap(), []
  for (t, dat, _), (end, _, _) in zip(RECORDED, RECORDED[1:] + [(70.0, "", 0)], strict=True):
    car.run(end - t, bytes.fromhex(dat))
    card._send_car_state_pnw(structs.CarState(canValid=True), False)
    dial.step(card.sent[-1].gapSetting, 1.25, DT, True)
    seen.append(dial.last)
  assert seen == [2, 1, 2, 3, 4, 3, 2, 1, 2, 1] and card._cspnw_err == 0
  assert card.sent[-1].pscmLatCtlLimSeen is False and np.isnan(card.sent[-1].fordLeadDist)
  car.run(2.0)
  card._send_car_state_pnw(structs.CarState(canValid=True), False)
  assert card.sent[-1].gapSetting == 0


# ---------------------------------------------------------------- the plan

class Dialed:
  """The real planner, with carStatePnw as card sends it. dial None = the message never comes."""
  def __init__(self, planner):
    self.planner, self.dial, self.ok = planner, 1, True

  def update(self, sm):
    sm["selfdriveState"].enabled = True
    if self.dial is not None:
      sm["carStatePnw"] = custom.CarStatePnw.new_message(gapSetting=self.dial)
    self.planner.update(sm)

  def __getattr__(self, name):
    return getattr(self.planner, name)


def drive(cp, dial, personality=P.aggressive, before=False, experimental=True, steps=400):
  """(acceleration, T) per tick: a steady lead, then a slower one, then one that brakes hard. before = the planner without the dial."""
  pl = Plant(lead_relevancy=True, speed=25.0, distance_lead=45.0, personality=personality, radar_track=True, e2e=experimental)
  pl.planner = Dialed(lp.LongitudinalPlanner(cp, init_v=25.0))
  planner = pl.planner.planner
  planner._stopgo_mem = mem = Mem(gap=2)
  if before:
    planner.dial = None
  pl.planner.dial = dial
  out = []
  for i in range(steps):
    a = pl.step(25.0 if i < 150 else 20.0 if i < 300 else max(0.0, 20.0 - 0.15 * (i - 300)))["acceleration"]
    out.append((a, planner.output_a_target, planner.t_follow, tuple(planner.a_desired_trajectory)))
  return out, planner, mem


@pytest.mark.parametrize("experimental", [False, True])
def test_position_1_with_aggressive_is_number_for_number_the_plan_of_before(experimental):
  now, before = (drive(tesla_cp(), 1, before=b, experimental=experimental)[0] for b in (False, True))
  assert now == before and min(a for a, *_ in now) < -0.5
  assert drive(tesla_cp(), 4, experimental=experimental)[0] != before      # the comparison can fail


@pytest.mark.parametrize("personality", [P.aggressive, P.standard, P.relaxed])
@pytest.mark.parametrize("dial", [None, 0])
def test_no_setting_is_number_for_number_the_plan_of_before(personality, dial):
  assert drive(tesla_cp(), dial, personality)[0] == drive(tesla_cp(), dial, personality, before=True)[0]


def test_a_failure_in_the_dial_is_logged_once_and_the_personality_sets_the_gap(logs, monkeypatch):
  def broken(self):
    raise MemoryError
  monkeypatch.setattr(td.DialGap, "_read_tuning", broken)
  assert drive(tesla_cp(), 7, steps=100)[0] == drive(tesla_cp(), 0, before=True, steps=100)[0]
  assert [lv for lv, _ in logs] == ["exception"]


def test_the_lightning_does_not_see_the_dial():
  assert drive(lightning_cp(), 7)[0] == drive(lightning_cp(), 0)[0]


@pytest.mark.parametrize("personality", [P.aggressive, P.standard, P.relaxed])
@pytest.mark.parametrize("pos", [1, 2, 3, 7])
def test_the_reaction_is_aggressive_with_1_and_the_personality_from_2_on(pos, personality, mocker):
  pl = Plant(lead_relevancy=True, speed=25.0, distance_lead=60.0, personality=personality, radar_track=True)
  pl.planner = Dialed(lp.LongitudinalPlanner(tesla_cp(), init_v=25.0))
  pl.planner.dial = pos
  spy = mocker.spy(pl.planner.planner.mpc, "set_weights")
  pl.step(25.0)
  given = spy.call_args.kwargs["personality"]
  assert getattr(given, "raw", given) == (P.aggressive if pos == 1 else personality)


def test_the_real_distance_grows_with_the_position():
  gaps = []
  for pos, t in T.items():
    pl = Plant(lead_relevancy=True, speed=28.0, distance_lead=t * 28.0 + 8, radar_track=True)
    pl.planner = Dialed(lp.LongitudinalPlanner(tesla_cp(), init_v=28.0))
    pl.planner.dial = pos
    for _ in range(800):
      out = pl.step(28.0)
    gaps.append((out["distance_lead"] - out["distance"] - 6) / 28.0)
    assert gaps[-1] == pytest.approx(t, abs=0.06)
  assert gaps == sorted(gaps)


@pytest.mark.parametrize("dial,expected", [(5, (5, True, 2.05)), (0, (None, None, 1.25)), (None, (None, None, 1.25))])
def test_ces_events_has_the_position_and_the_time_gap(dial, expected):
  _, planner, mem = drive(tesla_cp(), dial, steps=60)
  planner._stopgo_pub_t = -1e9
  sm = {"selfdriveState": log.SelfdriveState.new_message(), "carControl": type("CC", (), {"longActive": True})}
  planner._stopgo_publish(sm, 0.0, False, False)
  status = mem.sent[-1][1]
  assert (status["gapSet"], status["gapOk"], status["gapT"]) == expected


# ---------------------------------------------------------------- selfdrived: the text

class DialSm:
  """selfdrived's SubMaster with this carStatePnw."""
  def __init__(self, sm):
    self._sm, self.pos = sm, 0
    self.alive, self.valid = (dict(d) | {"carStatePnw": True} for d in (sm.alive, sm.valid))

  def __getitem__(self, name):
    return custom.CarStatePnw.new_message(gapSetting=self.pos) if name == "carStatePnw" else self._sm[name]

  def __getattr__(self, name):
    return getattr(self._sm, name)


@pytest.fixture
def sd(clock):  # noqa: F811
  with OpenpilotPrefix():
    sd = SelfdriveD(CP=tesla_cp())
    sd.sm = DialSm(sd.sm)
    sd.initialized = sd.enabled = sd.active = True
    yield sd


def turn(sd, clock, pos, seconds=3.0):  # noqa: F811
  """The texts that come up, with the time (s)."""
  sd.sm.pos = pos
  return sd_drive(sd, clock, seconds)


def test_a_new_position_is_shown_at_once_for_1_5_s(sd, clock):  # noqa: F811
  assert turn(sd, clock, 2) == []                                    # the position at the start
  for pos in (3, 7, 1, 2):
    assert turn(sd, clock, pos, 1.5) == [(0.0, f"Gap {pos} of 7")]
    assert sd.AM.current_alert.alert_text_1 == f"Gap {pos} of 7"
    turn(sd, clock, pos, 0.1)
    assert sd.AM.current_alert.alert_text_1 == ""
  assert sd.personality == P.standard


def test_after_a_quick_turn_the_last_position_is_on_the_screen_and_no_old_text_follows(sd, clock):  # noqa: F811
  turn(sd, clock, 1)
  assert [turn(sd, clock, pos, 0.1) for pos in (2, 3, 4, 5)] == [[(0.0, f"Gap {pos} of 7")] for pos in (2, 3, 4, 5)]
  assert turn(sd, clock, 6, 1.5) == [(0.0, "Gap 6 of 7")]
  assert sd.AM.current_alert.alert_text_1 == "Gap 6 of 7"            # 1.5 s from the last change
  assert turn(sd, clock, 6, 10) == [] and sd.AM.current_alert.alert_text_1 == ""


@pytest.mark.parametrize("lost", ["value", "alive", "valid"])
def test_no_text_at_the_start_on_a_loss_or_on_its_return(sd, clock, lost):  # noqa: F811
  feed = sd.sm.alive if lost != "valid" else sd.sm.valid

  def lose(on):
    feed["carStatePnw"] = not on or lost == "value"
    return turn(sd, clock, 0 if on and lost == "value" else 4)
  assert lose(True) == [] and lose(False) == []                      # never a value, then the first one
  assert lose(True) == [] and lose(False) == []
  lose(True)
  feed["carStatePnw"] = True
  assert texts(turn(sd, clock, 5)) == ["Gap 5 of 7"]                 # turned while it was lost


@pytest.mark.parametrize("lateral_only", [False, True])
def test_a_turn_while_not_engaged_has_no_text_also_not_later(sd, clock, lateral_only):  # noqa: F811
  turn(sd, clock, 2)
  sd.active, sd.test_lateral_only = False, lateral_only
  assert turn(sd, clock, 6) == []
  sd.active, sd.test_lateral_only = True, False
  assert turn(sd, clock, 6) == []


def test_a_turn_in_the_frame_of_set_has_no_text(sd, clock):  # noqa: F811
  turn(sd, clock, 2)
  sd.active, sd.test_active_after = False, True                      # the state machine runs after update_events
  assert turn(sd, clock, 6) == [] and sd.active


def test_an_old_text_does_not_come_back_after_set(sd, clock):  # noqa: F811
  turn(sd, clock, 2)
  assert texts(turn(sd, clock, 3, 0.1)) == ["Gap 3 of 7"]
  sd.sm.pos = 5
  steering_only(sd, clock, 0.35)
  assert turn(sd, clock, 5) == []


def test_the_dial_text_is_not_on_the_truck(truck_sd, clock):  # noqa: F811
  truck_sd.sm = DialSm(truck_sd.sm)
  assert turn(truck_sd, clock, 2) == turn(truck_sd, clock, 5) == []
  truck_sd.latstat_mem.gap = 4
  assert texts(turn(truck_sd, clock, 6)) == ["Gap 4 of 4"]
