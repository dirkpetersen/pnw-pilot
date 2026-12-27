"""stopgap2pnw: on the Lightning with Alpha Long the distance to a stopped lead follows the truck's gap setting (4 m at 1, 6 m at 4).

"today" is the same planner with truck_gap_stop_bonus forced to 0, the code of before.
"""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.selfdrive.controls.lib.ces_pnw.ces_pnw import STOPGO_TELE_KEYS
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE, LongitudinalMpc
from openpilot.selfdrive.controls.lib.pnw_vehicle import PnwVehicle
from openpilot.selfdrive.controls.lib.tests.stopgo_sim import make_cp as tesla_cp
from openpilot.selfdrive.controls.lib.tests.test_fordgap_pnw import DT, clock, lightning_cp, plant  # noqa: F401 (fixture)

STOP = {1: 4.0, 2: 4.0 + 2 / 3, 3: 4.0 + 4 / 3, 4: 6.0}
T = {1: 1.15, 2: 1.25, 3: 1.60, 4: 2.10}


def leads(d=30.0, v=0.0, status=True):
  return (SimpleNamespace(status=status, dRel=d, vLead=v),) * 2


def bonus(veh, gap, v, a=0.0, lead=None, ticks=100, active=True):
  return [veh.truck_gap_stop_bonus(gap, leads() if lead is None else lead, v, a, STOP_DISTANCE, DT, active) for _ in range(ticks)]


class Sm(dict):
  """The plant's messages with one of them changed: bad = (alive or valid, service)."""
  def __init__(self, sm, bad):
    super().__init__(sm)
    self.alive, self.valid = sm.alive, sm.valid
    getattr(self, bad[0])[bad[1]] = False
    self.freq_ok = self.seen = self.valid


def spoil(sm, how):
  """One way in which openpilot does not control the speed, or an input is not good."""
  if isinstance(how, tuple):
    return Sm(sm, how)
  if how == "gas":
    sm['carState'].gasPressed = True
  elif how == "off":            # enabled but not active: gas or brake override, preEnabled
    sm['controlsState'].longControlState = lp.LongCtrlState.off
  elif how == "forceDecel":
    sm['controlsState'].forceDecel = True
  else:
    assert how is None
  return sm


SPOIL = ["gas", "off", "forceDecel", *((m, s) for m in ("alive", "valid")
                                       for s in ("radarState", "carState", "modelV2", "controlsState", "selfdriveState"))]


def rolling(d=30.0, gap=1):
  """The whole bonus of this setting, behind a lead d metres ahead."""
  veh = PnwVehicle(lightning_cp())
  assert bonus(veh, gap, 1.0, lead=leads(d))[-1] == pytest.approx(STOP_DISTANCE - STOP[gap])
  return veh


class Drive:
  """The longitudinal plant with the real planner. v_lead per step; gap_at = {step: setting}; clock = the fake one, else a lost setting is
  never old; noise = seed for the lead's distance. spoil = see spoil()."""
  def __init__(self, gap, v, distance, today=False, cp=None, delay=0, noise=None):
    self.pl, self.planner = plant(cp or lightning_cp(), v, distance, gap, delay=delay)
    if today:
      self.planner.veh.truck_gap_stop_bonus = lambda *args: 0.0
    self.d, self.v, self.a, self.b, self.fcw = [], [], [], [], False
    self.spoil, real = None, self.pl.planner.update
    self.pl.planner.update = lambda sm: real(spoil(sm, self.spoil))
    if noise is not None:
      rng, update = np.random.default_rng(noise), self.pl.planner.update

      def noisy(sm):
        for lead in (sm["radarState"].leadOne, sm["radarState"].leadTwo):
          lead.dRel = max(0.0, lead.dRel + float(rng.normal(0.0, 0.3)))
        update(sm)
      self.pl.planner.update = noisy

  def run(self, v_lead, gap_at=None, clock=None, **step):  # noqa: F811
    for i, vl in enumerate(v_lead):
      if clock:
        clock.t += DT
      if gap_at and i in gap_at:
        self.planner._stopgo_mem.gap = gap_at[i]
      out = self.pl.step(float(vl), **step)
      self.d.append(out["distance_lead"] - out["distance"])
      self.v.append(out["speed"])
      self.a.append(out["acceleration"])
      self.b.append(self.planner.stop_bonus)
      self.fcw |= bool(out["fcw"])
    return self

  @property
  def trace(self):
    return self.d, self.v, self.a


def approach(gap, v, **kw):
  return Drive(gap, v, 3.0 * v + v * v / 3 + 10, **kw).run(np.zeros(900))


# ---------------------------------------------------------------- the bonus

@pytest.mark.parametrize("gap", [1, 2, 3, 4])
def test_each_setting_below_2_and_above_4_mps(gap):
  veh = PnwVehicle(lightning_cp())
  assert STOP_DISTANCE - bonus(veh, gap, 1.0)[-1] == pytest.approx(STOP[gap])
  assert bonus(veh, gap, 4.0)[-1] == 0.0


@pytest.mark.parametrize("bad", [None, 0, 5, -1, 1.5, "1", True, 1.0])
def test_an_unknown_setting_is_6_m(bad):
  veh = PnwVehicle(lightning_cp())
  assert bonus(veh, bad, 1.0)[-1] == 0.0
  bonus(veh, 1, 1.0)
  assert bonus(veh, bad, 1.0)[-1] == 0.0


def test_it_never_steps():
  veh, rng, b = PnwVehicle(lightning_cp()), np.random.default_rng(1), [0.0]
  for _ in range(300):
    b += bonus(veh, int(rng.integers(1, 5)), float(rng.uniform(0.3, 8.0)), ticks=int(rng.integers(1, 30)))
  assert np.abs(np.diff(b)).max() <= 1.0 * DT + 1e-9 and min(b) >= 0.0 and max(b) == pytest.approx(2.0)
  veh = PnwVehicle(lightning_cp())
  bonus(veh, 1, 1.0, ticks=11)
  assert STOP_DISTANCE - veh._stop_base == pytest.approx(5.5)      # the stop distance in force too


def test_a_lead_nearer_than_the_stop_distance_gets_the_room_of_today_at_once():
  veh = PnwVehicle(lightning_cp())
  assert bonus(veh, 1, 1.0, lead=leads(4.0))[-1] == 2.0
  assert bonus(veh, 1, 1.0, lead=leads(3.5), ticks=1) == [1.0]
  assert bonus(veh, 1, 1.0, lead=leads(3.0), ticks=1) == [0.0]


def test_it_does_not_grow_while_braking_hard():
  veh = PnwVehicle(lightning_cp())
  assert bonus(veh, 1, 1.0, a=-1.1)[-1] == 0.0
  assert bonus(veh, 1, 1.0, a=-0.9)[-1] == 2.0
  assert set(bonus(veh, 1, 1.0, a=-1.1)) == {2.0}                  # begun later: it holds
  assert bonus(veh, 4, 1.0, a=-1.1)[-1] == 0.0                     # and still falls


@pytest.mark.parametrize("v,a,lead", [(0.29, 0.0, leads(4.0)), (1.0, -1.01, leads(4.0)), (0.0, 0.0, leads(8.0, v=2.0)), (1.0, 0.0, leads(status=False))])
def test_what_the_near_lead_took_away_comes_back_only_when_it_may_grow(v, a, lead):
  """Neon 3 of 6dd4ca0b2: only the first of the two numbers was held."""
  veh = rolling(4.0)
  assert bonus(veh, 1, 1.0, lead=leads(3.2), ticks=1) == pytest.approx([0.4])
  assert max(bonus(veh, 1, v, a=a, lead=lead)) <= 0.4 + 1e-9
  assert veh._stop_bonus <= veh._stop_base + 1e-9


def test_the_following_gap_grows_with_speed_and_stays_above_fords_shortest():
  for gap in (1, 2, 3, 4):
    v = np.arange(0.5, 12.0, 0.1)
    d = np.array([T[gap] * x + STOP_DISTANCE - bonus(PnwVehicle(lightning_cp()), gap, x)[-1] for x in v])
    assert np.diff(d).min() > 0 and (d / v).min() > 1.28     # s, Ford setting 1 (docs/pnw/FORDGAP2PNW.md)


def test_standing_behind_a_stopped_lead_the_place_is_kept():
  veh = PnwVehicle(lightning_cp())
  assert bonus(veh, 1, 0.0)[-1] == 0.0                              # never grows at a standstill
  veh = rolling(4.5)
  assert bonus(veh, 1, 0.0, lead=leads(4.5))[-1] == pytest.approx(1.5)
  assert bonus(veh, 1, 0.0, lead=leads(4.0))[-1] == pytest.approx(0.5)              # nearer than it stopped: more room, not less
  assert bonus(veh, 1, 0.0, lead=leads(9.0, v=2.0))[-1] == pytest.approx(0.5)    # it drives away: no growth, start as today
  assert bonus(veh, 1, 0.0, lead=leads(9.0))[-1] == 0.0


def test_a_moving_car_beside_does_not_hide_the_stopped_lead():
  veh = rolling(5.0)
  both = (leads(5.0)[0], leads(4.5, v=1.5)[0])
  assert bonus(veh, 1, 0.0, lead=both)[-1] <= 1.0


@pytest.mark.parametrize("b,to", [(4, 0.0), (None, 0.0), (3, 0.0), (2, 4 / 3)])
@pytest.mark.parametrize("d", [4.7, 5.3, 5.9, 6.3])
def test_a_longer_setting_near_the_lead_is_no_step(d, b, to):
  """Neon 1: 1 to 4 at 5.3 m took all 2 m away in one tick."""
  veh = rolling(d)
  out = [2.0, *bonus(veh, b, 1.0, lead=leads(d))]
  assert min(np.diff(out)) >= -3.0 * DT - 1e-9 and max(np.diff(out)) <= 1e-9
  assert out[-1] == pytest.approx(max(0.0, (6 - STOP[b or 4]) - 2 * max(0.0, STOP[b or 4] - d)), abs=1e-6) and out[-1] <= max(to, 2 / 3) + 1e-6


@pytest.mark.parametrize("v", [1.0, 2.0, 3.0, 3.5])
@pytest.mark.parametrize("d", [3.0, 4.5, 6.0])
def test_a_cut_in_starts_with_the_plan_of_before(d, v):
  """Neon 2 A: at 3 m/s a car at 3.6 m took nothing away."""
  veh = PnwVehicle(lightning_cp())
  assert bonus(veh, 1, v, lead=leads(12.0))[-1] > 0.0
  out = bonus(veh, 1, v, lead=leads(d))
  assert out[0] <= DT + 1e-9 and max(np.diff(out)) <= DT + 1e-9
  assert bonus(PnwVehicle(lightning_cp()), 1, 3.0, lead=leads(12.0), ticks=100)[-1] == pytest.approx(1.0)


def test_a_lead_that_comes_near_slowly_is_trimmed_from_the_distance_in_force():
  veh = PnwVehicle(lightning_cp())
  for d in np.arange(12.0, 4.66, -0.15):
    out = bonus(veh, 1, 3.0, lead=leads(d), ticks=1)[0]
  assert 0.0 < out == pytest.approx(1.0 - 2 * (5.0 - d)) and out < 0.7


def test_a_free_road_gives_nothing_for_a_lead_that_appears():
  """Neon 2 B"""
  veh = PnwVehicle(lightning_cp())
  assert set(bonus(veh, 1, 2.0, lead=leads(status=False))) == {0.0}
  assert bonus(veh, 1, 2.0, lead=leads(4.5), ticks=1)[0] <= DT and bonus(veh, 1, 2.0, a=-1.5, lead=leads(4.5))[-1] <= DT


def test_a_lead_lost_for_a_moment_costs_little():
  veh = rolling(8.0)
  assert bonus(veh, 1, 1.0, lead=leads(status=False), ticks=4) == pytest.approx([1.95, 1.9, 1.85, 1.8])
  assert bonus(veh, 1, 1.0, lead=leads(7.8), ticks=5) == pytest.approx([1.8, 1.85, 1.9, 1.95, 2.0])    # not on the tick when it is back


def test_a_lead_that_flickers_never_lets_it_grow():
  veh = PnwVehicle(lightning_cp())
  assert {bonus(veh, 1, 1.0, lead=leads(status=i % 2 == 0), ticks=1)[0] for i in range(100)} == {0.0}


def test_another_car_after_a_dropout_gets_all_the_room():
  veh = rolling(9.0)
  bonus(veh, 1, 1.0, lead=leads(status=False), ticks=4)
  assert bonus(veh, 1, 1.0, lead=leads(5.0), ticks=1) == [0.0]


def test_openpilot_off_has_none_and_set_starts_with_none():
  """Neon 3"""
  veh = rolling()
  assert set(bonus(veh, 1, 1.0, active=False)) == {0.0}
  assert bonus(veh, 1, 1.0, ticks=1) == pytest.approx([DT])
  drive = Drive(1, 1.0, 7.0)
  drive.pl.planner.engaged = False
  assert set(drive.run(np.ones(40)).b) == {0.0}
  drive.pl.planner.engaged = True
  assert drive.run([1.0]).b[-1] == 0.0


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
@pytest.mark.parametrize("which", ["v", "a", "d", "v_lead", "second lead"])
def test_a_number_that_is_not_finite_gives_0_on_the_same_tick_and_does_not_stay(which, bad):
  veh = rolling(8.0)
  lead = (leads(8.0)[0], leads(bad)[0]) if which == "second lead" else leads(bad if which == "d" else 8.0, v=bad if which == "v_lead" else 0.0)
  assert set(bonus(veh, 1, bad if which == "v" else 1.0, a=bad if which == "a" else 0.0, lead=lead, ticks=5)) == {0.0}
  assert bonus(veh, 1, 1.0, lead=leads(8.0))[-1] == pytest.approx(2.0)


@pytest.mark.parametrize("how", SPOIL, ids=str)
def test_the_planner_gives_0_on_the_same_tick_when_it_may_not_exist(how):
  """Neon 1 and 2 of 6dd4ca0b2: a dead radard kept it for 2 s, and it grew during a gas override."""
  drive = Drive(1, 1.0, 9.0).run(np.ones(60))
  assert drive.b[-1] == pytest.approx(2.0)
  drive.spoil = how
  assert set(drive.run(np.ones(5)).b[60:]) == {0.0}
  drive.spoil = None
  again = drive.run(np.ones(20)).b[64:]
  assert max(np.diff(again)) <= DT + 1e-9 and again[-1] > 0.5


@pytest.mark.parametrize("cp", [tesla_cp(), lightning_cp(alpha_long=False), None])
def test_every_other_car_and_stock_acc_have_none(cp):
  assert set(bonus(PnwVehicle(cp), 1, 1.0)) == {0.0}


# ---------------------------------------------------------------- closed loop

@pytest.mark.parametrize("v", [5, 10, 15, 20])
@pytest.mark.parametrize("gap", [1, 2, 3])
def test_approach_to_a_stopped_lead(gap, v):
  now, today = approach(gap, v), approach(gap, v, today=True)
  end = np.array(now.v) < 2.5, np.array(today.v) < 2.5
  a_now, a_today = np.array(now.a), np.array(today.a)
  # not below 0.6 m/s: there the plant itself steps to -0.5
  jerk = [np.abs(np.diff(np.array(x.a)[(np.array(x.v) < 4) & (np.array(x.v) > 0.6)])).max() / DT for x in (now, today)]
  print(f"gap {gap} {v} m/s: stop {now.d[-1]:.2f} m (today {today.d[-1]:.2f}), brake {a_now.min():.2f} ({a_today.min():.2f}), " +
        f"below 2.5 m/s {a_now[end[0]].min():.2f} ({a_today[end[1]].min():.2f}), jerk {jerk[0]:.1f} ({jerk[1]:.1f})")
  assert now.v[-1] == today.v[-1] == 0.0
  assert STOP[gap] - 0.35 < now.d[-1] < STOP[gap] + 0.5 and now.d[-1] < today.d[-1] and jerk[0] < 0.5
  assert a_now.min() >= a_today.min() - 0.02                       # never harder than today
  assert a_now[end[0]].min() >= a_today[end[1]].min() - 0.05       # nor at the end
  assert min(now.d) == now.d[-1] and not now.fcw


@pytest.mark.parametrize("delay", [0, 8])
@pytest.mark.parametrize("v", [5, 10, 15, 20])
@pytest.mark.parametrize("gap", [1, 2, 3])
def test_a_hard_braking_lead(gap, v, delay):
  """-3.5 m/s2 to a stop. At most 0.5 m closer than today, and only where today has room."""
  lead = np.concatenate([np.full(100, v), np.arange(v, 0, -3.5 * DT), np.zeros(400)])
  now, today = (Drive(gap, v, T[gap] * v + 6, today=t, delay=delay).run(lead) for t in (False, True))
  print(f"gap {gap} {v} m/s delay {delay}: closest {min(now.d):.2f} m (today {min(today.d):.2f}), brake {min(now.a):.2f} ({min(today.a):.2f})")
  assert min(now.d) >= min(min(today.d), STOP[gap]) - 0.5
  assert min(now.a) >= min(today.a) - 0.05 and now.fcw == today.fcw


@pytest.mark.parametrize("gap", [1, 2, 3])
def test_stop_and_go(gap):
  one = np.concatenate([np.zeros(200), np.linspace(0, 5, 80), np.full(60, 5.0), np.linspace(5, 0, 70), np.zeros(200)])
  now, today = (Drive(gap, 0.0, STOP[gap], today=t).run(np.tile(one, 3)) for t in (False, True))
  print(f"gap {gap}: closest {min(now.d):.2f} m, brake {min(now.a):.2f} ({min(today.a):.2f}), throttle {max(now.a):.2f} ({max(today.a):.2f})")
  assert min(now.d) > STOP[gap] - 0.4 and now.v[-1] == 0.0
  assert min(now.a) >= min(today.a) - 0.1 and max(now.a) <= max(today.a) + 0.1


@pytest.mark.parametrize("d", [3.0, 4.5, 6.0])
def test_a_cut_in_at_low_speed(d):
  """At 3 m/s a car comes in d metres ahead, first at 2 m/s, then it stops."""
  out = []
  for today in (False, True):
    drive = Drive(1, 3.0, 12.0, today=today).run(np.full(60, 3.0))
    drive.pl.distance_lead = drive.pl.distance + d
    out.append(drive.run(np.concatenate([np.full(20, 2.0), np.zeros(300)])))
  now, today = out
  print(f"cut-in {d} m: closest {min(now.d[60:]):.2f} m (today {min(today.d[60:]):.2f}), brake {min(now.a):.2f} ({min(today.a):.2f})")
  assert min(now.d[60:]) > min(today.d[60:]) - 0.5 and now.v[-1] == 0.0 and min(now.a) > min(today.a) - 0.15


@pytest.mark.parametrize("seed", range(3))
def test_a_noisy_distance(seed):
  now, today = (Drive(1, 10.0, 60.0, today=t, noise=seed).run(np.zeros(1500)) for t in (False, True))
  stop = int(np.argmax(np.array(now.v) == 0.0))
  print(f"noise {seed}: stop {now.d[-1]:.2f} m (today {today.d[-1]:.2f}), moved after the stop {now.d[stop] - now.d[-1]:.2f} m")
  assert now.v[-1] == 0.0 and now.d[-1] > 3.3 and now.d[stop] - now.d[-1] < 0.3


@pytest.mark.parametrize("a,b", [(4, 1), (1, 4), (3, 2), (1, None)])
def test_a_gap_change_at_a_standstill_moves_nothing(a, b, clock):  # noqa: F811
  drive = approach(a, 10)
  at = drive.d[-1]
  drive.run(np.zeros(600), gap_at={0: b, 200: a, 400: b}, clock=clock)
  assert drive.planner.truck_gap_ok is (b is not None)
  assert drive.d[-1] == at and set(drive.v[-600:]) == {0.0}


@pytest.mark.parametrize("d", [6.0, 6.3])
def test_after_the_model_stopped_the_truck_at_6_m_it_stays_there(d):
  """Experimental ends the stop far out with the room already given, then Chill takes over at the standstill."""
  drives = [Drive(1, 0.0, d, today=t) for t in (False, True)]
  for x in drives:
    x.run([0.0])                   # SET: starts with nothing
  drives[0].planner.veh._stop_base = drives[0].planner.veh._stop_bonus = 2.0
  now, today = (x.run(np.zeros(400)) for x in drives)
  assert now.trace == today.trace


@pytest.mark.parametrize("ticks", [1, 1000])
@pytest.mark.parametrize("v", [2.0, 1.0, 0.5, 0.0])
def test_0_on_the_same_tick_near_a_stopped_car_is_no_brake_jolt(v, ticks):
  """Setting 1, the last metres of a stop: all of it goes away at once (radarState invalid), for one tick or for good."""
  whole = approach(1, 10)
  at = int(np.argmax(np.array(whole.v) <= v))
  now = Drive(1, 10, 3.0 * 10 + 100 / 3 + 10).run(np.zeros(at))
  now.spoil = ("valid", "radarState")
  now.run(np.zeros(ticks))
  now.spoil = None
  now.run(np.zeros(max(0, 900 - at - ticks)))
  a, before = np.array(now.a), np.array(whole.a)
  rolls = np.array(now.v[at:]) > 0.0
  step = -np.diff(a[at - 1:at + 20]).min()
  print(f"0 at {v} m/s, {now.d[at - 1]:.2f} m, {ticks} ticks: brake {before[at - 1]:.2f}, then {a[at:][rolls].min() if rolls.any() else 0:.2f} " +
        f"(without it {before[at:].min():.2f}), biggest step in a tick {step:.2f}, stop {now.d[-1]:.2f} m (without it {whole.d[-1]:.2f})")
  assert now.v[-1] == 0.0 and now.d[-1] <= now.d[at - 1]
  if v == 0.0:
    assert set(now.v[at:]) == {0.0} and now.d[-1] == whole.d[-1]
  else:
    assert a[at:].min() > -2.0


@pytest.mark.parametrize("ticks", [1, 400])
@pytest.mark.parametrize("v", [0.7, 1.0, 1.9, 3.0])
def test_0_on_the_same_tick_behind_a_slow_car(v, ticks):
  """The worst case for a jolt: steady behind a car at walking speed the truck is up to 2 m nearer than the plan of before wants."""
  drive = Drive(1, v, T[1] * v + 6).run(np.full(600, v))
  had, d = drive.b[-1], drive.d[-1]
  drive.spoil = ("valid", "radarState")
  drive.run(np.full(ticks, v))
  drive.spoil = None
  drive.run(np.full(400 - ticks, v))
  a = np.array(drive.a[599:])
  print(f"slow car {v} m/s, {ticks} ticks: change {had:.2f} m gone at {d:.2f} m: brake {a.min():.2f} after {int(a.argmin()) * DT:.2f} s, " +
        f"biggest step in a tick {-np.diff(a).min():.2f}, slowest {min(drive.v[600:]):.2f} m/s, nearest {min(drive.d[600:]):.2f} m")
  assert a.min() > -1.2 and min(drive.d[600:]) > d - 0.1 and not drive.fcw


@pytest.mark.parametrize("a,b", [(4, 1), (1, 4), (2, 4), (1, None)])
@pytest.mark.parametrize("v_change", [4.0, 2.0, 1.0])
def test_a_gap_change_while_stopping(a, b, v_change, clock):  # noqa: F811
  before = approach(a, 10)
  at = int(np.argmax(np.array(before.v) < v_change))
  now = Drive(a, 10, 3.0 * 10 + 100 / 3 + 10).run(np.zeros(900), gap_at={at - (100 if b is None else 0): b}, clock=clock)   # lost = unknown after 5 s
  assert now.planner.truck_gap_ok is (b is not None)
  v = np.array(now.v[:-1])
  steps, v = np.diff(now.b)[v >= 0.3], v[v >= 0.3]         # below it the place of the stop becomes the stop distance
  # 1 m/s of its own, and 2 m per metre that the distance in force grows and the truck rolls (its speed at the tick before)
  assert min(steps + (3.0 + 2.0 * (v + 0.1)) * DT) >= 0.0 and max(steps) <= DT + 1e-9
  print(f"{a}->{b} at {v_change} m/s: stop {now.d[-1]:.2f} m, brake after it {min(now.a[at:]):.2f} ({min(before.a[at:]):.2f})")
  assert now.v[-1] == 0.0 and max(now.a[at:]) < 0.1
  assert min(now.a[at:]) > -1.6 and STOP[min(a, b or 4)] - 0.4 < now.d[-1] < 6.4


@pytest.mark.parametrize("cp,gap", [(lightning_cp(), 4), (lightning_cp(), None), (tesla_cp(), 1)])
def test_gap_4_unknown_and_the_tesla_are_bit_identical(cp, gap):
  lead = np.concatenate([np.zeros(500), np.linspace(0, 12, 150), np.full(100, 12.0), np.linspace(12, 0, 90), np.zeros(300)])
  now, today = (Drive(gap, 12.0, 80.0, today=t, cp=cp).run(lead) for t in (False, True))
  assert now.trace == today.trace and set(now.b) == {0.0}


@pytest.mark.parametrize("gap", [1, 2, 3])
@pytest.mark.parametrize("v", [5, 7, 10, 20, 30])
def test_following_above_4_mps_is_bit_identical(gap, v):
  lead = v + 0.5 * np.sin(np.arange(600) * DT)
  now, today = (Drive(gap, v, T[gap] * v + 6, today=t).run(lead) for t in (False, True))
  assert min(now.v) > 4.0 and now.trace == today.trace


def test_without_a_lead_nothing_changes():
  now, today = (Drive(1, 0.0, 6.0, today=t) for t in (False, True))
  for x in (now, today):
    x.pl.speed = 1.0
    x.run(np.zeros(400), prob_lead=0.0, v_cruise=25.0)
  assert set(now.b) == {0.0} and now.trace == today.trace


def test_only_a_real_lead_is_moved():
  """Without a lead the MPC has a fake one, which can limit the plan at 35 m/s."""
  lead = SimpleNamespace(status=False, dRel=0.0, yRel=0.0, vRel=0.0, vLead=0.0, aLeadK=0.0, aLeadTau=1.5, modelProb=0.0, radarTrackId=-1)
  out = []
  for b in (0.0, 2.0):
    mpc = LongitudinalMpc()
    mpc.set_cur_state(35.0, 0.0)
    mpc.update(SimpleNamespace(leadOne=lead, leadTwo=lead), 60.0, t_follow_override=2.1, stop_bonus=b)
    out.append(mpc.params[:, 2].copy())
  assert np.array_equal(*out)


def test_fcw_sees_the_real_distance():
  lead = SimpleNamespace(status=True, dRel=8.0, yRel=0.0, vRel=-20.0, vLead=0.0, aLeadK=0.0, aLeadTau=1.5, modelProb=1.0, radarTrackId=1)
  mpc = LongitudinalMpc()
  for _ in range(5):
    mpc.set_cur_state(20.0, 0.0)
    mpc.update(SimpleNamespace(leadOne=lead, leadTwo=lead), 25.0, stop_bonus=50.0)
  assert mpc.crash_cnt == 5


# ---------------------------------------------------------------- the log

@pytest.mark.parametrize("cp,gap,expected", [(lightning_cp(), 1, 4.0), (lightning_cp(), 2, 4.67), (lightning_cp(), 4, 6.0),
                                             (lightning_cp(), None, 6.0), (tesla_cp(), 1, 6.0)])
def test_telemetry_carries_the_stop_distance(cp, gap, expected):
  drive = Drive(gap, 1.0, 7.0, cp=cp).run(np.full(60, 1.0))
  drive.planner._stopgo_pub_t = -1e9
  drive.run([1.0])
  assert [s for k, s in drive.planner._stopgo_mem.put if k == "StopGoStatus"][-1]["gapStop"] == expected
  assert "gapStop" in STOPGO_TELE_KEYS


def test_a_lost_setting_goes_back_to_6_m_and_is_logged_once(clock, mocker):  # noqa: F811
  error = mocker.patch.object(lp.cloudlog, "error")
  drive = Drive(1, 1.0, 5.5)

  def go(seconds):
    for _ in range(round(seconds / DT)):
      drive.run([1.0])
      clock.t += DT
  go(4)
  assert drive.b[-1] == pytest.approx(2.0)
  drive.planner._stopgo_mem.gap = 0
  go(20)
  assert drive.b[-1] == 0.0
  lines = [c.args[0] for c in error.call_args_list if "fordgap2pnw" in str(c.args[0])]
  assert len(lines) == 1 and "stop distance 6 m" in lines[0]
