"""fordgap2pnw: with Alpha Long the Lightning keeps the distance of the truck's own gap setting (1 to 4).

Chain under test: recorded button presses -> real CarInterface (opendbc) -> FordLatStatus -> real SelfdriveD and real
LongitudinalPlanner. The closed loop uses the longitudinal plant with a radard Track as lead and a brake delay.
"""
import collections
import math
import os
import sys
import time

import numpy as np
import pytest
from PIL import Image, ImageDraw, ImageFont

from opendbc.car.structs import car
from openpilot.cereal import log
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.ford.tests.test_fordgap_pnw import PRESSES, interface, replay
from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.selfdrive.controls.lib.ces_pnw.ces_pnw import STOPGO_TELE_KEYS
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import get_T_FOLLOW
from openpilot.selfdrive.controls.lib.pnw_vehicle import PnwVehicle, TruckGap
from openpilot.selfdrive.controls.lib.tests.stopgo_sim import make_cp as tesla_cp
from openpilot.selfdrive.selfdrived.events import ET, EventNamePnw
from openpilot.selfdrive.selfdrived import selfdrived as sdm
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
from openpilot.selfdrive.test.longitudinal_maneuvers.plant import Plant, _PlantSubMaster

EventName = log.OnroadEvent.EventName
LIGHTNING = "FORD_F_150_LIGHTNING_MK1"
P = log.LongitudinalPersonality
DT = 0.05
MPH = 0.44704


def lightning_cp(alpha_long=True):
  return interfaces[LIGHTNING].get_params(LIGHTNING, gen_empty_fingerprint(), [], alpha_long, False, False)


class Lead:
  present, dRel, vLeadK = True, 50.0, 28.0

  def __init__(self, a=0.0):
    self.aLeadK = a


class Mem:
  """FordLatStatus as the carcontroller writes it. gap "fail" = the read raises, "absent" = never published. frozen = the last
  publish stays: the carcontroller is dead."""
  def __init__(self, gap=None):
    self.gap, self.frozen, self.sent, self.gets = gap, None, [], 0

  def get(self, key, return_default=False):
    if key != "FordLatStatus":
      return None
    self.gets += 1
    if self.gap == "fail":
      raise OSError("shm gone")
    if self.gap == "absent":
      return None
    return self.frozen or {"mode": "angle", "ts": 0.0, "mono": time.monotonic(), "gap": self.gap}

  def freeze(self):
    self.frozen = self.get("FordLatStatus")

  def put(self, key, value, block=False):
    self.sent.append((key, value))


class Clock:
  def __init__(self):
    self.t = 1000.0

  def __call__(self):
    return self.t


@pytest.fixture
def clock(monkeypatch):
  c = Clock()
  monkeypatch.setattr(time, "monotonic", c)
  return c


# ---------------------------------------------------------------- the value

def status(gap, mono=100.0):
  return {"mode": "angle", "ts": 5.0, "mono": mono, "gap": gap}


@pytest.mark.parametrize("gap", [1, 2, 3, 4, 0, 5, 6, 7, -1, None, True, 1.0, 3.0, "3"])
def test_only_a_real_int_1_to_4_is_a_setting(gap):
  g = TruckGap(100.0)
  g.update(status(gap), 100.0, True)
  assert g.last == (gap if type(gap) is int and gap in (1, 2, 3, 4) else None)
  assert g.setting == (g.last or 3)


@pytest.mark.parametrize("bad", [None, "x", {}, {"ts": 100.0, "gap": 1}, status(1, None), status(1, "x"), status(1, True), status(1, math.nan),
                                 status(1, 100.001), status(1, 200.0), status(1, 98.0)])
def test_a_missing_or_future_stamp_or_one_from_before_the_start_is_no_setting(bad):
  g = TruckGap(99.0)
  g.update(bad, 100.0, True)
  assert g.last is None and g.setting == 3


def test_the_wall_clock_does_not_matter():
  g = TruckGap(100.0)
  g.update({"ts": -1e9, "mono": 100.0, "gap": 2}, 100.0, True)
  assert g.last == 2


@pytest.mark.parametrize("last,then", [(1, 3), (2, 3), (3, 3), (4, 4)])
@pytest.mark.parametrize("lost", ["stale", "invalid"])
def test_a_value_lost_for_5_s_is_the_larger_of_the_last_one_and_3(last, then, lost):
  g = TruckGap(100.0)
  g.update(status(last), 100.0, True)
  for now, setting, unknown in ((104.99, last, False), (105.0, then, True), (900.0, then, True)):
    g.update(status(last) if lost == "stale" else status(0, now), now, True)
    assert (g.setting, g.unknown, g.last) == (setting, unknown, last)
  g.update(status(1, 901.0), 901.0, True)
  assert (g.setting, g.unknown) == (1, False)


def test_never_a_value_is_unknown_only_5_s_after_the_car_controller_can_have_published():
  g = TruckGap(100.0)
  for now in (100.0, 130.0, 400.0):
    g.update(None, now, False)                   # selfdriveInitializing: nobody publishes yet
    assert (g.setting, g.unknown) == (3, False)
  g.update(status(None, 400.0), 400.0, False)    # the first publish, without a valid value
  g.update(status(None, 404.9), 404.9, False)
  assert not g.unknown
  g.update(status(None, 405.0), 405.0, False)
  assert (g.setting, g.unknown) == (3, True)


def test_a_car_controller_that_never_publishes_is_unknown_5_s_after_engaging():
  g = TruckGap(100.0)
  g.update(None, 100.0, False)
  g.update(None, 200.0, True)
  assert not g.unknown
  g.update(None, 205.0, True)
  assert g.unknown


def test_capability_is_the_lightning_with_openpilot_longitudinal():
  assert PnwVehicle(lightning_cp()).truck_gap
  assert not PnwVehicle(lightning_cp(alpha_long=False)).truck_gap
  assert not PnwVehicle(tesla_cp()).truck_gap
  assert not PnwVehicle(None).truck_gap
  other = interfaces["FORD_F_150_MK14"].get_params("FORD_F_150_MK14", gen_empty_fingerprint(), [], True, False, False)
  assert other.openpilotLongitudinalControl and not PnwVehicle(other).truck_gap


# ---------------------------------------------------------------- T_FOLLOW

def follow(veh, gap, lead, ticks, personality=P.aggressive, v_ego=28.0, active=True):
  return [veh.truck_gap_t_follow(gap, personality, lead, v_ego, get_T_FOLLOW(personality), DT, active) for _ in range(ticks)]


@pytest.mark.parametrize("personality", [P.aggressive, P.standard, P.relaxed])
@pytest.mark.parametrize("gap,calm,not_calm", [(1, 1.15, 1.25), (2, 1.25, 1.25), (3, 1.60, 1.60), (4, 2.10, 2.10)])
def test_each_setting_with_every_personality(gap, calm, not_calm, personality):
  veh = PnwVehicle(lightning_cp())
  assert follow(veh, gap, Lead(), 400, personality)[-1] == pytest.approx(calm)
  assert follow(veh, gap, Lead(a=-2.0), 400, personality)[-1] == pytest.approx(not_calm)


def random_leads(seed, n=6000):
  rng = np.random.default_rng(seed)
  while n > 0:
    k = int(rng.integers(1, 300))
    lead = None if rng.random() < 0.1 else Lead(a=0.0 if rng.random() < 0.6 else -2.0)
    yield from [lead] * min(k, n)
    n -= k


def test_setting_1_is_todays_aggressive_at_every_moment():
  today, now = PnwVehicle(lightning_cp()), PnwVehicle(lightning_cp())
  for lead in random_leads(1):
    a = today.aggressive_t_follow(P.aggressive, lead=lead, v_ego=28.0, baseline=get_T_FOLLOW(P.aggressive), dt=DT)
    b = now.truck_gap_t_follow(1, P.standard, lead, 28.0, get_T_FOLLOW(P.standard), DT, True)
    assert b == (get_T_FOLLOW(P.aggressive) if a is None else a)


@pytest.mark.parametrize("start", [None, 1, 2, 3, 4])
def test_order_1_2_3_4_at_every_moment(start):
  """Same leads, same start: also while the settings change, a higher setting is never shorter."""
  vehs = {g: PnwVehicle(lightning_cp()) for g in (1, 2, 3, 4)}
  if start is not None:
    for veh in vehs.values():
      follow(veh, start, Lead(), 400)
  for i, lead in enumerate(random_leads(2)):
    t = {g: veh.truck_gap_t_follow(g, P.aggressive, lead, 28.0, 1.25, DT, True) for g, veh in vehs.items()}
    assert t[1] <= t[2] <= t[3] <= t[4]
    if start is None or i > 100:   # the longest change, 2.10 to 1.15, takes 4.75 s
      assert t[1] <= t[2] < t[3] < t[4]


@pytest.mark.parametrize("a", [1, 2, 3, 4])
@pytest.mark.parametrize("b", [1, 2, 3, 4])
def test_a_new_setting_comes_in_slowly(a, b):
  veh = PnwVehicle(lightning_cp())
  before = follow(veh, a, Lead(), 400)[-1]
  t = [before] + follow(veh, b, Lead(), 400)
  assert np.abs(np.diff(t)).max() <= 0.2 * DT + 1e-9
  assert t[-1] == follow(PnwVehicle(lightning_cp()), b, Lead(), 400)[-1]


@pytest.mark.parametrize("a", [1, 2, 3, 4])
@pytest.mark.parametrize("b", [1, 2, 3, 4])
def test_while_openpilot_does_not_control_the_speed_the_t_is_there_at_once(a, b):
  veh = PnwVehicle(lightning_cp())
  target = {1: 1.15, 2: 1.25, 3: 1.60, 4: 2.10}
  assert follow(veh, a, Lead(), 400, active=False)[-1] == pytest.approx(target[a])
  assert follow(veh, b, Lead(), 1, active=False)[0] == pytest.approx(target[b])
  assert follow(veh, b, Lead(), 1)[0] == pytest.approx(target[b])     # SET: no slow change is left over


@pytest.mark.parametrize("bad", [0, 5, 6, 7, -1, None, True, "x"])
def test_nothing_falls_through_to_setting_1(bad):
  assert follow(PnwVehicle(lightning_cp()), bad, Lead(), 400)[-1] == pytest.approx(1.60)


def test_the_calm_lead_clock_of_setting_1_runs_with_every_setting():
  veh = PnwVehicle(lightning_cp())
  follow(veh, 4, Lead(), 400)
  t = follow(veh, 1, Lead(), 200)
  assert t[96] == pytest.approx(1.15) and max(np.diff(t[:96])) < 0     # 0.95 s of T in 4.75 s, no stop at 1.25


@pytest.mark.parametrize("cp", [tesla_cp(), lightning_cp(alpha_long=False), car.CarParams.new_message(brand="honda")])
def test_every_other_car_and_stock_acc_are_unchanged(cp):
  today, now = PnwVehicle(cp), PnwVehicle(cp)
  for i, lead in enumerate(random_leads(3)):
    pers = (P.aggressive, P.standard, P.relaxed)[i // 700 % 3]
    a = today.aggressive_t_follow(pers, lead=lead, v_ego=28.0, baseline=get_T_FOLLOW(pers), dt=DT)
    assert now.truck_gap_t_follow(4, pers, lead, 28.0, get_T_FOLLOW(pers), DT, True) == a


# ---------------------------------------------------------------- the planner's read

@pytest.fixture
def logs(mocker):
  """fordgap2pnw log lines per level, from both processes."""
  log = {lv: mocker.patch.object(lp.cloudlog, lv) for lv in ("exception", "error", "warning", "info")}
  return lambda level: [c.args[0] for c in log[level].call_args_list if "fordgap2pnw" in str(c.args[0])]


def reads(planner, clock, seconds, enabled=False, parked=False):
  for _ in range(round(seconds * 20)):
    setting = planner._read_truck_gap(enabled, parked, at_once=False)
    clock.t += DT
  return setting


def test_a_normal_start_has_no_error_line(clock, logs):
  planner = lp.LongitudinalPlanner(lightning_cp())
  planner._stopgo_mem = mem = Mem("absent")
  assert reads(planner, clock, 12) == 3 and planner.truck_gap_ok is None     # selfdriveInitializing
  mem.gap = 4
  assert reads(planner, clock, 60, enabled=True) == 4 and planner.truck_gap_ok is True
  assert logs("error") == logs("exception") == [] and len(logs("warning")) == 1


@pytest.mark.parametrize("bad", ["absent", None, 0, 5, 6, 7, "fail"])
def test_a_real_fault_has_one_error_line_at_the_start_and_one_per_loss(bad, clock, logs):
  planner = lp.LongitudinalPlanner(lightning_cp())
  planner._stopgo_mem = mem = Mem(bad)
  assert reads(planner, clock, 20, enabled=True) == 3 and planner.truck_gap_ok is False
  assert len(logs("error")) == 1 and "unknown" in logs("error")[0] and "setting 3" in logs("error")[0]
  mem.gap = 1
  assert reads(planner, clock, 1, enabled=True) == 1 and planner.truck_gap_ok is True
  mem.gap = bad
  assert reads(planner, clock, 4, enabled=True) == 1
  assert reads(planner, clock, 20, enabled=True) == 3 and planner.truck_gap_ok is False
  assert len(logs("error")) == 2
  mem.gap = 1
  assert reads(planner, clock, 1, enabled=True) == 1
  assert len(logs("warning")) == 2                       # the value, and the value again
  assert all("setting 1 (was unknown" in w for w in logs("warning"))
  assert len(logs("exception")) == (2 if bad == "fail" else 0)      # a failed read is said at once, once per failure


def test_a_dead_publisher_is_a_lost_value(clock, logs):
  planner = lp.LongitudinalPlanner(lightning_cp())
  planner._stopgo_mem = mem = Mem(gap=4)
  assert reads(planner, clock, 1) == 4
  mem.freeze()
  assert reads(planner, clock, 20) == 4 and planner.truck_gap_ok is False and "setting 4" in logs("error")[0]


def test_a_silent_camera_in_park_is_no_fault(clock, logs):
  """Parked and charging: the ignition is on and the car controller publishes, but the camera sleeps."""
  planner = lp.LongitudinalPlanner(lightning_cp())
  planner._stopgo_mem = mem = Mem(None)
  assert reads(planner, clock, 600, parked=True) == 3
  assert logs("error") == [] and len(logs("info")) == 1
  reads(planner, clock, 4)                               # out of Park: the camera gets 5 s to wake up
  mem.gap = 1
  assert reads(planner, clock, 60) == 1 and logs("error") == []
  mem.gap = None
  reads(planner, clock, 20)                              # a loss while driving
  assert len(logs("error")) == 1 and len(logs("info")) == 1
  reads(planner, clock, 60, parked=True)                 # the same loss: nothing new
  assert len(logs("error")) == 1 and len(logs("info")) == 1
  mem.gap = 2
  reads(planner, clock, 10)
  mem.gap = None
  reads(planner, clock, 20)                              # the next loss
  assert len(logs("error")) == 2 and len(logs("info")) == 1


def test_a_silent_camera_is_a_fault_5_s_after_park(clock, logs):
  planner = lp.LongitudinalPlanner(lightning_cp())
  planner._stopgo_mem = Mem(None)
  reads(planner, clock, 60, parked=True)
  reads(planner, clock, 4.7)
  assert logs("error") == []
  reads(planner, clock, 0.6)
  assert len(logs("error")) == 1
  reads(planner, clock, 60)
  assert len(logs("error")) == 1


def test_the_planner_takes_park_from_the_gear(clock, logs):
  pl, _ = plant(lightning_cp(), 0.0, 60.0, None)
  for gear, errors in (("park", 0), ("drive", 1)):
    pl.planner.gear = gear
    for _ in range(240):
      pl.step(0.0)
      clock.t += DT
    assert len(logs("error")) == errors


def test_a_car_state_that_stopped_in_park_does_not_hide_the_fault(clock, logs, monkeypatch):
  pl, _ = plant(lightning_cp(), 0.0, 60.0, None)
  pl.planner.gear = "park"
  monkeypatch.setattr(_PlantSubMaster, "alive", property(lambda sm: collections.defaultdict(bool, {k: k != "carState" for k in sm})))
  for _ in range(240):
    pl.step(0.0)
    clock.t += DT
  assert len(logs("error")) == 1


def test_other_cars_never_read_it(clock):
  planner = lp.LongitudinalPlanner(tesla_cp())
  planner._stopgo_mem = mem = Mem(gap="fail")
  assert reads(planner, clock, 10, enabled=True) is None and planner.truck_gap_ok is None and mem.gets == 0


def test_it_is_read_5_times_per_second(clock):
  planner = lp.LongitudinalPlanner(lightning_cp())
  planner._stopgo_mem = mem = Mem(gap=2)
  reads(planner, clock, 10)
  assert mem.gets == 50


def test_a_store_that_does_not_open_is_not_called_harmless(mocker, monkeypatch):
  def broken(path=""):      # only for the planner itself, not for the features it builds
    if path == "/dev/shm/params" and sys._getframe(1).f_globals["__name__"] == lp.__name__:
      raise OSError("no shm")
    return Params(path) if path else Params()
  monkeypatch.setattr("openpilot.common.params.Params", broken)
  log = mocker.patch.object(lp.cloudlog, "exception")
  assert lp.LongitudinalPlanner(lightning_cp())._stopgo_mem is None
  (text,) = [c.args[0] for c in log.call_args_list if "StopGoStatus" in c.args[0]]
  assert "gap setting" in text and "control unaffected" not in text


# ---------------------------------------------------------------- closed loop

class DelayedBrakes:
  """The real planner, but the car follows its acceleration `delay` planner ticks later. engaged = selfdriveState.enabled, which
  Plant does not set (its own `enabled` is longControlState: off while the driver presses the gas)."""
  def __init__(self, planner, delay):
    self.planner, self.queue, self.engaged = planner, collections.deque([0.0] * delay), True
    self.gear = "drive"

  def update(self, sm):
    sm["selfdriveState"].enabled = self.engaged
    sm["carState"].gearShifter = self.gear
    self.planner.update(sm)
    self.queue.append(self.planner.output_a_target)
    self.output_a_target = self.queue.popleft()
    self.output_should_stop, self.fcw = self.planner.output_should_stop, self.planner.fcw


def plant(cp, v, distance, gap=None, personality=P.aggressive, delay=0):
  pl = Plant(lead_relevancy=True, speed=v, distance_lead=distance, personality=personality, radar_track=True)
  planner = lp.LongitudinalPlanner(cp, init_v=v)
  planner._stopgo_mem = Mem(gap=gap)
  pl.planner = DelayedBrakes(planner, delay)
  return pl, planner


def distance_after(pl, v_lead, steps):
  for _ in range(steps):
    out = pl.step(v_lead)
  return out["distance_lead"] - out["distance"]


def test_auto_start_runs_in_the_plant():
  pl, planner = plant(lightning_cp(), 0., 8., 1)
  distance_after(pl, 0., 40)
  auto = planner.autostart.status()
  assert auto["cam"] == pytest.approx(8., abs=1.) and auto["why"] not in ("", "error") and auto["end"] != "error"


@pytest.mark.parametrize("mph", [45, 62, 74])
def test_steady_gap_of_each_setting(mph):
  v, gaps = mph * MPH, []
  for gap, t in ((1, 1.15), (2, 1.25), (3, 1.60), (4, 2.10)):
    pl, planner = plant(lightning_cp(), v, t * v + 10, gap)
    gaps.append(distance_after(pl, v, 1000) / v)
    assert planner.t_follow == pytest.approx(t)
    assert gaps[-1] == pytest.approx(t + 6 / v, abs=0.05)
  assert gaps[0] < gaps[1] < gaps[2] < gaps[3]
  assert gaps[0] > 1.03    # Ford's own shortest gap


def raw(personality):
  return getattr(personality, "raw", personality)


def closest(v, gap, personality, delay=0):
  """Smallest distance (m) while the lead brakes at 3.5 m/s2 to a stop. gap None = the code of before (aggressive_t_follow)."""
  t = {None: 1.15, 1: 1.15, 2: 1.25, 3: 1.60, 4: 2.10}[gap]
  pl, planner = plant(lightning_cp(), v, t * v + 6, gap, personality, delay)
  if gap is None:
    planner.veh.truck_gap_t_follow = lambda gap, pers, active, **kw: planner.veh.aggressive_t_follow(pers, **kw)
  distance_after(pl, v, 260)
  v_lead, low = v, np.inf
  for _ in range(400):
    v_lead = max(0.0, v_lead - 3.5 * DT)
    low = min(low, distance_after(pl, v_lead, 1))
  return low


@pytest.mark.parametrize("mph", [45, 62, 74])
def test_a_hard_braking_lead_is_not_touched(mph):
  """Relaxed is the slowest personality. With setting 1 it must be as safe as today's Aggressive."""
  v = mph * MPH
  low = [closest(v, gap, P.relaxed) for gap in (1, 2, 3, 4)]
  assert low[0] > 2.0 and low == sorted(low)
  assert low[0] == closest(v, None, P.aggressive)


def test_settings_3_and_4_also_hold_with_slow_brakes():
  """0.4 s until the brakes act, 74 mph. Settings 1 and 2 do not hold here, and today's gap does not either."""
  v = 74 * MPH
  assert closest(v, 3, P.relaxed, delay=8) > 1.0 and closest(v, 4, P.relaxed, delay=8) > 5.0


T = {1: 1.15, 2: 1.25, 3: 1.60, 4: 2.10}


def change(a, b, mph, personality=P.aggressive):
  """Engaged behind a steady lead with setting a, then setting b: (T, acceleration, jerk) per planner tick."""
  v = mph * MPH
  pl, planner = plant(lightning_cp(), v, T[a] * v + 6, a, personality)
  distance_after(pl, v, 300)
  planner._stopgo_mem.gap = b
  t, accel = [], [planner.output_a_target]
  for _ in range(500):
    pl.step(v)
    t.append(planner.t_follow)
    accel.append(planner.output_a_target)
  return np.array(t), np.array(accel[1:]), np.diff(accel) / DT


@pytest.mark.parametrize("mph", [45, 62, 74])
def test_from_setting_1_to_4_brakes_gently(mph):
  _, accel, jerk = change(1, 4, mph, P.relaxed)
  print(f"1->4 {mph} mph: accel {accel.min():.2f}..{accel.max():.2f} jerk {np.abs(jerk).max():.2f}")
  assert -0.6 < accel.min() < -0.1 and np.abs(jerk).max() < 0.5


@pytest.mark.parametrize("mph", [45, 62, 74])
@pytest.mark.parametrize("personality", [P.standard, P.relaxed])
@pytest.mark.parametrize("b", [1, 2])
def test_from_setting_4_to_a_short_one_makes_no_throttle_step(b, personality, mph):
  t, accel, jerk = change(4, b, mph, personality)
  at = int(np.argmax(t < 1.45))             # here the reaction changes to Aggressive's
  near = np.abs(jerk[at - 2:at + 10]).max()
  print(f"4->{b} {mph} mph: accel {accel.min():.2f}..{accel.max():.2f} jerk {np.abs(jerk).max():.2f}, at 1.45 s {near:.2f}")
  assert at > 20 and 0.05 < accel.max() < 0.7 and np.abs(jerk).max() < 0.7 and near < 0.5


@pytest.mark.parametrize("ticks", [1, 2, 3, 6])
@pytest.mark.parametrize("phase", range(4))
@pytest.mark.parametrize("gap", [4, 3])
def test_set_inside_the_gap_of_the_truck_gives_no_throttle(gap, phase, ticks):
  """Not engaged with setting 1, the driver changes to 4 and presses SET 50 to 300 ms later, 1.38 s + 6 m behind a steady lead."""
  v = 65 * MPH
  pl, planner = plant(lightning_cp(), v, 1.38 * v + 6, 1)
  pl.enabled = pl.planner.engaged = False
  distance_after(pl, v, 40 + phase)
  assert planner._stopgo_mem.gets <= 11   # 5 Hz while not engaged
  planner._stopgo_mem.gap = gap
  for _ in range(ticks - 1):
    pl.step(v)
  pl.enabled = pl.planner.engaged = True
  pl.distance_lead, pl.distance, pl.speed, pl.acceleration = 1.38 * v + 6, 0.0, v, 0.0
  accel = [pl.step(v)["acceleration"]]
  assert planner.t_follow == pytest.approx(T[gap])
  accel += [pl.step(v)["acceleration"] for _ in range(39)]
  assert max(accel) < 0.02 and planner.t_follow == pytest.approx(T[gap])
  planner._stopgo_mem.gap = 1            # from now on slowly
  distance_after(pl, v, 10)
  assert planner.t_follow > T[gap] - 0.2 * 10 * DT - 1e-6


@pytest.mark.parametrize("a,b", [(1, 4), (4, 1)])
def test_a_short_gas_press_while_engaged_keeps_the_slow_change(a, b):
  """gasPressedOverride switches longControlState off for a moment; openpilot stays enabled."""
  v = 65 * MPH
  pl, planner = plant(lightning_cp(), v, T[a] * v + 6, a)
  distance_after(pl, v, 300)
  planner._stopgo_mem.gap = b
  t, accel = [planner.t_follow], []
  for i in range(300):
    pl.enabled = i not in (10, 11)
    accel.append(pl.step(v)["acceleration"])
    t.append(planner.t_follow)
  assert np.abs(np.diff(t)).max() <= 0.2 * DT + 1e-9 and t[-1] == pytest.approx(T[b])
  assert min(accel[12:]) > -0.6 and max(accel[12:]) < 0.7


@pytest.mark.parametrize("personality", [P.standard, P.relaxed])
def test_the_reaction_changes_at_the_t_of_standard(personality):
  pl, planner = plant(lightning_cp(), 25.0, 2.1 * 25 + 6, 4, personality)
  distance_after(pl, 25.0, 100)
  given, set_weights = [], planner.mpc.set_weights
  planner.mpc.set_weights = lambda c, personality: (given.append(raw(personality)), set_weights(c, personality=personality))
  planner._stopgo_mem.gap = 1
  t = []
  for _ in range(120):
    pl.step(25.0)
    t.append(planner.t_follow)
  assert given == [P.aggressive if x < 1.45 else personality for x in t] and 1.44 < t[given.index(P.aggressive)] < 1.45


def test_the_planner_knows_from_selfdrived_that_the_car_controller_should_publish(clock, logs):
  """Nothing is ever published: unknown 5 s after engaging, and the telemetry says so."""
  pl, planner = plant(lightning_cp(), 25.0, 60.0, "absent")
  pl.planner.engaged = False
  for engaged, unknown in ((False, False), (True, True)):
    pl.planner.engaged = engaged
    for _ in range(140):
      pl.step(25.0)
      clock.t += DT
    assert planner.truck_gap.unknown is unknown and len(logs("error")) == unknown
  assert planner._stopgo_mem.sent[-1][1]["gapOk"] is False


def test_a_lost_value_at_setting_1_opens_the_gap_slowly(clock):
  v = 62 * MPH
  pl, planner = plant(lightning_cp(), v, 1.15 * v + 6, 1)
  t, accel = [], []
  for i in range(600):
    if i == 300:
      planner._stopgo_mem.gap = None
    clock.t += DT
    accel.append(pl.step(v)["acceleration"])
    t.append(planner.t_follow)
  assert t[390] == pytest.approx(1.15) and t[-1] == pytest.approx(1.60)
  assert np.abs(np.diff(t[300:])).max() <= 0.2 * DT + 1e-9 and min(accel[300:]) > -0.6


def test_a_dead_radar_ends_the_calm_lead_of_setting_1(mocker):
  """radarState keeps its last, calm lead: it must not hold the 1.15 s."""
  pl, planner = plant(lightning_cp(), 25.0, 1.15 * 25 + 6, 1)
  distance_after(pl, 25.0, 300)
  assert planner.t_follow == pytest.approx(1.15)
  update = planner.update

  class DeadRadar(dict):
    alive = collections.defaultdict(bool, dict.fromkeys(("carState", "modelV2"), True))
    valid = alive

  def dead(sm):
    update(DeadRadar(sm))
  planner.update = dead
  distance_after(pl, 25.0, 60)
  assert planner.t_follow == pytest.approx(1.25)


@pytest.mark.parametrize("personality", [P.aggressive, P.standard, P.relaxed])
def test_the_drive_of_the_tesla_is_identical(personality, mocker):
  """The Tesla's real planner against the code of before: the T of aggressive_t_follow and the weights of the personality."""
  def drive(old):
    pl, planner = plant(tesla_cp(), 25.0, 40.0, gap=4, personality=personality)
    set_weights, given = planner.mpc.set_weights, []

    def weights(constraint, personality):
      given.append(raw(personality))
      set_weights(constraint, personality=pl.personality if old else personality)
    planner.mpc.set_weights = weights
    if old:
      planner.veh.truck_gap_t_follow = lambda gap, pers, active, **kw: planner.veh.aggressive_t_follow(pers, **kw)
    out = [pl.step(25.0 if i < 200 else 18.0)["acceleration"] for i in range(400)]
    return out, set(given)
  (before, _), (now, given) = drive(True), drive(False)
  assert now == before and given == {personality}


@pytest.mark.parametrize("personality", [P.aggressive, P.standard, P.relaxed])
@pytest.mark.parametrize("gap", [1, 2, 3, 4])
def test_the_reaction_is_aggressive_with_1_and_2_and_the_personality_with_3_and_4(gap, personality, mocker):
  pl, planner = plant(lightning_cp(), 25.0, 60.0, gap=gap, personality=personality)
  spy = mocker.spy(planner.mpc, "set_weights")
  pl.step(25.0)
  assert raw(spy.call_args.kwargs["personality"]) == (P.aggressive if gap <= 2 else personality)


@pytest.mark.parametrize("cp,gap,expected", [
  (lightning_cp(), 1, (1, True, 1.25)), (lightning_cp(), 3, (3, True, 1.6)), (lightning_cp(), None, (None, None, 1.6)),
  (tesla_cp(), 3, (None, None, 1.25))])
def test_telemetry_carries_the_setting_and_the_t(cp, gap, expected):
  pl, planner = plant(cp, 25.0, 50.0, gap=gap)
  pl.step(25.0)
  (_, status), = [p for p in planner._stopgo_mem.sent if p[0] == "StopGoStatus"]
  assert (status["gapSet"], status["gapOk"], status["gapT"]) == expected
  assert {"gapSet", "gapOk", "gapT"} < set(STOPGO_TELE_KEYS)       # else ces_events drops them


# ---------------------------------------------------------------- the 26 recorded presses, through selfdrived

class SyncParams:
  """Params whose put is done at once: the replay runs faster than real time."""
  def __init__(self):
    self.params = Params("/dev/shm/params")

  def put(self, key, value, block=False):
    self.params.put(key, value, block=True)


def run_presses(cp, alpha_long, frozen=False):
  """Real carstate + carcontroller, then the real update_events of an engaged SelfdriveD with this CarParams."""
  ci = interface(alpha_long=alpha_long)
  ci.CC._latstat_params = SyncParams()
  ci.update([(0, [])])
  sd = SelfdriveD(CP=cp)
  sd.initialized = sd.enabled = sd.active = True
  start, texts, planner_saw = sd.personality, [], []
  planner = lp.LongitudinalPlanner(cp)
  for i, (t, can) in enumerate(replay()):
    cs = ci.update([(int((t + 1) * 1e9), can)])
    if frozen:
      ci.CS.gap_setting = 1
    ci.apply(structs.CarControl().as_reader(), int((t + 1) * 1e9))
    if i % 5 == 0:
      planner_saw.append(planner._read_truck_gap(True, False, at_once=False))
    text = shown_text(sd, i, [{"pressed": bool(be.pressed), "type": str(be.type)} for be in cs.buttonEvents])
    if text is not None:
      texts.append((t, text))
  return sd, start, texts, planner_saw


def sd_step(sd, frame, buttons=(), also=(), repeat=False):
  """One frame as in SelfdriveD.step: update_events, then the real alert manager. Only the gap events and `also` count, not the
  missing cameras of the test. repeat = no new carState came, selfdrived takes the last one again. Returns the alert on the screen."""
  sd.sm.frame = frame
  cs = sd.CS_prev if repeat else car.CarState.new_message(canValid=True, vEgo=0.0, buttonEvents=list(buttons))
  sd.events.clear()
  sd.update_events(cs)
  mine = EventName.personalityChanged in sd.events.names
  sd.events.clear()
  for e in [EventName.personalityChanged] * mine + list(also):
    sd.events.add(e)
  sd.active = getattr(sd, "test_active_after", sd.active)     # the state machine runs after update_events
  sd.state_machine.current_alert_types = [ET.PERMANENT] + [ET.WARNING] * (sd.active or getattr(sd, "test_lateral_only", False))
  sd.update_alerts(cs)
  sd.CS_prev = cs
  return sd.AM.current_alert


def shown_text(sd, *args, **kw):
  """The gap or personality text that this frame starts to show, else None."""
  alert = sd_step(sd, *args, **kw)
  text = alert.alert_text_1 if alert.alert_type.startswith("personalityChanged") else None
  before, sd.test_text = getattr(sd, "test_text", None), text
  if text is not None:
    assert alert.audible_alert == car.CarControl.HUDControl.AudibleAlert.none
    assert alert.duration == (300 if text in ("Gap Button: No Change",) or "Unknown" in text else 150)
  return text if text != before else None


def changes(values):
  return [v for i, v in enumerate(values) if i == 0 or v != values[i - 1]]


def test_26_presses_step_the_truck_and_not_the_personality(logs):
  with OpenpilotPrefix():
    sd, start, texts, planner_saw = run_presses(lightning_cp(), alpha_long=True)
    assert sd.personality == start and Params().get("LongitudinalPersonality", return_default=True) == start
    recorded = [p[3] for p in PRESSES]                     # the first press only shows the bars
    assert [x for _, x in texts] == [f"Gap {g} of 4" for g in recorded[1:]]      # and no "No Change"
    assert changes(planner_saw) == recorded
    assert logs("error") == []


def test_a_button_without_effect_is_shown_and_logged(logs):
  """The recorded presses, but the truck's setting stays at 1."""
  with OpenpilotPrefix():
    _, _, texts, _ = run_presses(lightning_cp(), alpha_long=True, frozen=True)
  assert {x for _, x in texts} == {"Gap Button: No Change"}
  assert PRESSES[1][0] + 1.0 <= texts[0][0] <= PRESSES[1][0] + 1.3       # 1 s after the second press
  assert len(logs("error")) >= len(texts) and "did not change" in logs("error")[0]


def test_26_presses_with_stock_acc_change_nothing_in_openpilot():
  with OpenpilotPrefix():
    sd, start, texts, planner_saw = run_presses(lightning_cp(alpha_long=False), alpha_long=False)
    assert sd.personality == start and texts == [] and set(planner_saw) == {None}


def test_26_presses_on_the_tesla_step_its_personality_as_before():
  with OpenpilotPrefix():
    sd, start, texts, _ = run_presses(tesla_cp(), alpha_long=True)
    assert len(texts) == 26 and all(x.startswith("Driving Personality: ") for _, x in texts)
    assert sd.personality == (start - 26) % 3


# ---------------------------------------------------------------- selfdrived: the texts

@pytest.fixture
def sd(clock):
  with OpenpilotPrefix():
    sd = SelfdriveD(CP=lightning_cp())
    sd.latstat_mem = Mem(gap=3)
    sd.initialized = sd.enabled = sd.active = True
    yield sd


PRESS, RELEASE = ({"pressed": p, "type": "gapAdjustCruise"} for p in (True, False))


def drive(sd, clock, seconds, presses=(), also=()):
  """100 Hz from the frame of the last call; presses at these times (s). [(time, text)]"""
  out, start = [], getattr(sd, "test_frame", 0)
  for i in range(round(seconds * 100)):
    buttons = [PRESS] * (i in [round(p * 100) for p in presses]) + [RELEASE] * (i in [round(p * 100) + 15 for p in presses])
    text = shown_text(sd, start + i, buttons, also)
    if text is not None:
      out.append((i / 100, text))
    clock.t += 0.01
  sd.test_frame = start + round(seconds * 100)
  return out


def texts(shown):
  return [x for _, x in shown]


@pytest.mark.parametrize("last,text", [(1, "Gap Setting Unknown, Using 3 of 4"), (3, "Gap Setting Unknown, Using 3 of 4"),
                                       (4, "Gap Setting Unknown, Using 4 of 4")])
def test_a_lost_value_is_shown_once_per_loss_and_its_return_too(sd, clock, last, text):
  sd.latstat_mem.gap = last
  assert drive(sd, clock, 2) == []
  for _ in range(2):
    sd.latstat_mem.gap = None
    (t, shown), = drive(sd, clock, 30)
    assert shown == text and 4.7 <= t <= 5.3
    sd.latstat_mem.gap = last
    assert texts(drive(sd, clock, 10)) == [f"Gap {last} of 4"]


UNKNOWN = "Gap Setting Unknown, Using 3 of 4"


def test_never_a_value_is_shown_and_only_while_openpilot_controls_the_speed(sd, clock):
  sd.latstat_mem.gap = "absent"
  sd.active = False
  assert drive(sd, clock, 20) == []
  sd.active = True
  (t, text), = drive(sd, clock, 20)
  assert text == UNKNOWN and t < 0.3               # the 5 s are over long ago
  sd.latstat_mem.gap = 1                           # the first value of the drive, after "Using 3 of 4"
  assert texts(drive(sd, clock, 5)) == ["Gap 1 of 4"]


def test_the_first_value_of_a_normal_start_has_no_text(sd, clock):
  sd.latstat_mem.gap = "absent"
  drive(sd, clock, 2)
  sd.latstat_mem.gap = 1
  assert drive(sd, clock, 10) == []


def test_a_return_while_not_engaged_is_shown_after_engaging(sd, clock):
  sd.latstat_mem.gap = None
  assert texts(drive(sd, clock, 10)) == [UNKNOWN]
  sd.active, sd.latstat_mem.gap = False, 1
  assert drive(sd, clock, 10) == []
  sd.latstat_mem.gap = 2
  assert drive(sd, clock, 10) == []
  sd.active = True
  assert texts(drive(sd, clock, 10)) == ["Gap 2 of 4"]


def test_a_change_while_not_engaged_is_not_shown_later(sd, clock):
  drive(sd, clock, 1)
  sd.active, sd.latstat_mem.gap = False, 1
  assert drive(sd, clock, 3) == []
  sd.active = True
  assert drive(sd, clock, 5) == []


def test_a_loss_in_the_frame_of_a_disengage_is_shown_after_the_next_engage(sd, clock):
  sd.latstat_mem.gap = "absent"
  while not sd.truck_gap.unknown:                  # until the frame that finds the loss: engaged before it, not after it
    before = dict(vars(sd))
    sd.test_active_after = (getattr(sd, "test_frame", 0) % 25 != 0) or clock.t - 1000.0 < 4.9
    assert drive(sd, clock, 0.01) == []
  assert before["active"] and not sd.active
  del sd.test_active_after
  sd.active = False
  assert drive(sd, clock, 5) == []
  sd.active = True
  assert texts(drive(sd, clock, 10)) == [UNKNOWN]


def test_a_text_behind_another_alert_is_shown_after_it(sd, clock):
  """"Take Control" is more important and stays on the screen; the gap text comes when it is gone."""
  sd.latstat_mem.gap = "absent"
  assert drive(sd, clock, 15, also=[EventName.steerSaturated]) == []
  assert sd.AM.current_alert.alert_text_1.lower() == "take control"
  assert texts(drive(sd, clock, 15)) == [UNKNOWN]
  sd.latstat_mem.gap = 3
  drive(sd, clock, 5)
  assert drive(sd, clock, 6, (1.0, 2.0), also=[EventName.steerSaturated]) == []
  assert texts(drive(sd, clock, 15)) == ["Gap Button: No Change"]


def test_a_text_that_is_covered_after_a_moment_comes_again(sd, clock):
  sd.latstat_mem.gap = "absent"
  while drive(sd, clock, 0.01) == []:
    pass
  drive(sd, clock, 0.3)
  drive(sd, clock, 5, also=[EventName.steerSaturated])
  assert texts(drive(sd, clock, 15)) == [UNKNOWN]


def run_until_unknown_is_shown_for(sd, clock, seconds):
  sd.latstat_mem.gap = 1
  drive(sd, clock, 1)
  sd.latstat_mem.gap = None
  while drive(sd, clock, 0.01) == []:
    pass
  drive(sd, clock, seconds - 0.01)


@pytest.mark.parametrize("seconds", [0.01, 0.8])
def test_a_short_look_at_unknown_is_enough_to_show_its_end(sd, clock, seconds):
  """Neon 2026-12-25, scenario A: covered by "Take Control" before 1 s, and the value returns behind it."""
  run_until_unknown_is_shown_for(sd, clock, seconds)
  sd.latstat_mem.gap = 1
  drive(sd, clock, 4, also=[EventName.steerSaturated])
  assert texts(drive(sd, clock, 10)) == ["Gap 1 of 4"]
  sd.latstat_mem.gap = 2                                  # told: a later change is an ordinary one again
  sd.active = False
  assert drive(sd, clock, 2) == []
  sd.active = True
  assert drive(sd, clock, 5) == []


def test_a_short_look_at_unknown_and_a_return_while_not_engaged(sd, clock):
  """Scenario B: the brake after 0.8 s, the value returns, SET."""
  run_until_unknown_is_shown_for(sd, clock, 0.8)
  sd.active, sd.latstat_mem.gap = False, 1
  assert drive(sd, clock, 1) == []
  sd.active = True
  assert texts(drive(sd, clock, 10)) == ["Gap 1 of 4"]


def test_the_end_of_unknown_comes_until_it_was_shown_for_1_s(sd, clock):
  run_until_unknown_is_shown_for(sd, clock, 2)
  sd.latstat_mem.gap = 1
  while drive(sd, clock, 0.01) == []:
    pass
  drive(sd, clock, 0.3)
  sd.active, sd.latstat_mem.gap = False, 2
  drive(sd, clock, 2)
  sd.active = True
  assert texts(drive(sd, clock, 10)) == ["Gap 2 of 4"]


def test_a_change_while_only_the_steering_is_on_is_not_shown(sd, clock):
  drive(sd, clock, 1)
  sd.active, sd.test_lateral_only, sd.latstat_mem.gap = False, True, 2
  assert drive(sd, clock, 5) == []


def steering_only(sd, clock, seconds):
  """The brake: MADS keeps steering, with its own alert on the screen; then SET."""
  sd.active, sd.test_lateral_only = False, True
  assert drive(sd, clock, seconds, also=[EventNamePnw.madsLateralOnly]) == []
  assert sd.AM.current_alert.alert_type == "madsLateralOnly/permanent"
  sd.active, sd.test_lateral_only = True, False


def until_a_text(sd, clock, presses=()):
  for _ in range(700):
    if shown := drive(sd, clock, 0.01, presses):
      return texts(shown)
    presses = ()
  raise AssertionError("no text")


@pytest.mark.parametrize("seconds", [0.27, 0.35, 0.49])
def test_an_old_number_does_not_come_back_after_set(sd, clock, seconds):
  """Neon 2026-12-26: 3 to 4 engaged, the brake 0.1 s later, 4 to 1 with the steering alone, SET: the screen said "Gap 4 of 4"."""
  drive(sd, clock, 1)
  sd.latstat_mem.gap = 4
  assert until_a_text(sd, clock) == ["Gap 4 of 4"]
  drive(sd, clock, 0.1)
  sd.latstat_mem.gap = 1
  steering_only(sd, clock, seconds)
  assert drive(sd, clock, 10) == []


def test_a_change_in_the_frame_of_the_brake_does_not_come_back_after_set(sd, clock):
  """update_events still sees active; the state machine then goes to steering only."""
  drive(sd, clock, 1)
  sd.latstat_mem.gap = 4
  assert sd.test_frame % 25 == 0 and sd.active
  sd.test_active_after, sd.test_lateral_only = False, True
  assert drive(sd, clock, 0.01) == []
  del sd.test_active_after
  steering_only(sd, clock, 0.3)
  assert drive(sd, clock, 10) == []


def test_no_change_does_not_come_back_after_set(sd, clock):
  drive(sd, clock, 1)
  drive(sd, clock, 0.5, (0.1,))
  assert until_a_text(sd, clock, (0.0,)) == ["Gap Button: No Change"]
  drive(sd, clock, 0.3)
  steering_only(sd, clock, 0.3)
  assert drive(sd, clock, 10) == []


@pytest.mark.parametrize("gap,after", [(1, "Gap 1 of 4"), (None, UNKNOWN)])
@pytest.mark.parametrize("seconds", [0.27, 0.35, 0.49])
def test_after_unknown_only_the_text_of_now_comes_after_set(sd, clock, gap, after, seconds):
  sd.latstat_mem.gap = 1
  drive(sd, clock, 1)
  sd.latstat_mem.gap = None
  assert until_a_text(sd, clock) == [UNKNOWN]
  drive(sd, clock, 0.3)
  sd.latstat_mem.gap = gap
  steering_only(sd, clock, seconds)
  assert texts(drive(sd, clock, 10)) == [after]


def test_another_car_keeps_the_personality_text_with_the_steering_alone(sd, clock):
  sd.truck_gap_owner = False
  assert texts(drive(sd, clock, 0.02, also=[EventName.personalityChanged])) != []
  sd.active, sd.test_lateral_only = False, True
  drive(sd, clock, 0.5)
  assert sd.AM.current_alert.alert_type == "personalityChanged/warning"


def test_no_change_does_not_make_the_next_setting_a_text_that_must_be_seen(sd, clock):
  drive(sd, clock, 1)
  assert texts(drive(sd, clock, 6, (1.0, 2.0))) == ["Gap Button: No Change"]
  sd.latstat_mem.gap = 4
  drive(sd, clock, 5, also=[EventName.steerSaturated])
  assert drive(sd, clock, 10) == []


def test_the_second_text_also_comes_again_when_it_is_covered(sd, clock):
  drive(sd, clock, 1)
  sd.latstat_mem.gap = None
  assert texts(drive(sd, clock, 10)) == [UNKNOWN]
  assert texts(drive(sd, clock, 3.3, (1.0, 2.0))) == ["Gap Button: No Change"]
  drive(sd, clock, 5, also=[EventName.steerSaturated])
  assert texts(drive(sd, clock, 10)) == ["Gap Button: No Change"]


def test_no_fault_text_while_only_the_steering_is_on(sd, clock):
  """MADS shows warnings while openpilot steers alone, but then the driver controls the speed."""
  sd.active, sd.test_lateral_only, sd.latstat_mem.gap = False, True, "absent"
  assert drive(sd, clock, 10) == []


@pytest.mark.parametrize("presses,shown", [
  ((1.0,), 0), ((1.0, 4.1), 0), ((1.0, 3.9), 1), ((1.0, 1.4), 1), ((1.0, 1.4, 1.8, 2.2), 1), ((1.0, 2.0, 10.0, 20.0, 21.0), 2)])
def test_two_presses_within_3_s_without_a_change(sd, clock, logs, presses, shown):
  assert texts(drive(sd, clock, 30, presses)) == ["Gap Button: No Change"] * shown
  assert len(logs("error")) == shown


def test_the_same_car_state_again_is_not_a_second_press(sd, clock, logs):
  shown_text(sd, 0)
  for i in range(1, 400):
    assert shown_text(sd, i, [PRESS] if i == 3 else (), repeat=4 <= i < 8) is None
    clock.t += 0.01
  assert logs("error") == []


def test_presses_are_forgotten_at_a_disengage(sd, clock, logs):
  assert drive(sd, clock, 2.3, (1.0, 2.0)) == []
  sd.active = False
  drive(sd, clock, 0.3)
  sd.active = True
  assert drive(sd, clock, 10) == [] and logs("error") == []


@pytest.mark.parametrize("text", ["Gap 4 of 4", "Gap Setting Unknown, Using 3 of 4", "Gap Button: No Change"])
def test_the_texts_fit_on_the_screen(text):
  """The rule of selfdrived/tests/test_alerts.py, which cannot see these texts."""
  font = ImageFont.truetype(os.path.join(BASEDIR, "openpilot/selfdrive/assets/fonts/Inter-SemiBold.ttf"), 74)
  left, _, right, _ = ImageDraw.Draw(Image.new("RGB", (0, 0))).textbbox((0, 0), text, font)
  assert right - left <= 2160 - 300


def test_presses_while_not_engaged_are_not_judged(sd, clock, logs):
  sd.active = False
  assert drive(sd, clock, 10, (1.0, 2.0, 3.0)) == [] and logs("error") == []


def test_selfdrived_reads_it_4_times_per_second_and_logs_a_failed_read_once(sd, clock, logs):
  sd.latstat_mem.gap = "fail"
  sd.steer_sat_mode = "angle"
  sd._refresh_steer_sat_mode = lambda: None      # the other reader of FordLatStatus
  drive(sd, clock, 3)
  assert sd.latstat_mem.gets == 12 and len(logs("exception")) == 1
  sd.latstat_mem.gap = 3
  drive(sd, clock, 1)
  sd.latstat_mem.gap = "fail"
  drive(sd, clock, 1)
  assert len(logs("exception")) == 2


def test_selfdrived_and_plannerd_agree_when_another_feature_fails_to_start(monkeypatch):
  """SharpTurnHands raising used to leave truck_gap_owner False: the button then stepped the personality too."""
  def broken():
    raise RuntimeError("boom")
  monkeypatch.setattr(sdm, "SharpTurnHands", broken)
  with OpenpilotPrefix():
    sd = SelfdriveD(CP=lightning_cp())
    assert sd.truck_gap_owner and sd.latstat_mem is not None


def test_selfdrived_without_the_store_says_so_and_lives(monkeypatch, clock, logs):
  def broken(path=""):
    if path == "/dev/shm/params":
      raise OSError("no shm")
    return Params(path) if path else Params()
  monkeypatch.setattr(sdm, "Params", broken)
  with OpenpilotPrefix():
    sd = SelfdriveD(CP=lightning_cp())
    assert sd.latstat_mem is None and sum("cannot open" in x for x in logs("exception")) == 1
    sd.initialized = sd.active = True
    assert texts(drive(sd, clock, 20)) == [UNKNOWN]
