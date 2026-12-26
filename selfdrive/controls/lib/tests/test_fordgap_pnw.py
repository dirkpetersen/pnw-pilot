"""fordgap2pnw: with Alpha Long the Lightning keeps the distance of the truck's own gap setting (1 to 4).

Chain under test: recorded button presses -> real CarInterface (opendbc) -> FordLatStatus -> real SelfdriveD and real
LongitudinalPlanner. The closed loop uses the longitudinal plant with a radard Track as lead and a brake delay.
"""
import collections
import time

import numpy as np
import pytest

from cereal import car, log
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.ford.tests.test_fordgap_pnw import PRESSES, interface, replay
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import get_T_FOLLOW
from openpilot.selfdrive.controls.lib.pnw_vehicle import PnwVehicle, truck_gap_from_status
from openpilot.selfdrive.controls.lib.tests.stopgo_sim import make_cp as tesla_cp
from openpilot.selfdrive.selfdrived.events import ET
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
from openpilot.selfdrive.test.longitudinal_maneuvers.plant import Plant

EventName = log.OnroadEvent.EventName
LIGHTNING = "FORD_F_150_LIGHTNING_MK1"
P = log.LongitudinalPersonality
DT = 0.05
MPH = 0.44704


def lightning_cp(alpha_long=True):
  return interfaces[LIGHTNING].get_params(LIGHTNING, gen_empty_fingerprint(), [], alpha_long, False, False)


class Lead:
  status, dRel, vLeadK = True, 50.0, 28.0

  def __init__(self, a=0.0):
    self.aLeadK = a


class Mem:
  """FordLatStatus as the carcontroller writes it. gap "fail" = the read raises."""
  def __init__(self, gap=None, age=0.0):
    self.gap, self.age, self.put = gap, age, []

  def get(self, key, return_default=False):
    if key != "FordLatStatus":
      return None
    if self.gap == "fail":
      raise OSError("shm gone")
    return {"mode": "angle", "ts": time.time() - self.age, "gap": self.gap}  # noqa: TID251 -- carcontroller stamps wall time

  def put_nonblocking(self, key, value):
    self.put.append((key, value))


# ---------------------------------------------------------------- the value

@pytest.mark.parametrize("gap,expected", [(1, 1), (2, 2), (3, 3), (4, 4), (0, None), (5, None), (7, None), (None, None), ("3", None)])
def test_only_1_to_4_is_a_setting(gap, expected):
  assert truck_gap_from_status({"ts": 100.0, "gap": gap}, 101.0) == expected


@pytest.mark.parametrize("status", [None, "x", {}, {"ts": 100.0, "mode": "angle"}, {"ts": 90.0, "gap": 3}, {"ts": 200.0, "gap": 3}])
def test_absent_old_or_future_is_no_setting(status):
  assert truck_gap_from_status(status, 101.0) is None


def test_a_time_stamp_rounded_up_is_not_lost():
  assert truck_gap_from_status({"ts": 100.01, "gap": 3}, 100.005) == 3


def test_capability_is_the_lightning_with_openpilot_longitudinal():
  assert PnwVehicle(lightning_cp()).truck_gap
  assert not PnwVehicle(lightning_cp(alpha_long=False)).truck_gap
  assert not PnwVehicle(tesla_cp()).truck_gap
  assert not PnwVehicle(None).truck_gap


# ---------------------------------------------------------------- T_FOLLOW

def follow(veh, gap, lead, ticks, personality=P.aggressive, v_ego=28.0):
  return [veh.truck_gap_t_follow(gap, personality, lead, v_ego, get_T_FOLLOW(personality), DT) for _ in range(ticks)]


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
    b = now.truck_gap_t_follow(1, P.standard, lead, 28.0, get_T_FOLLOW(P.standard), DT)
    assert b == (get_T_FOLLOW(P.aggressive) if a is None else a)


@pytest.mark.parametrize("start", [None, 1, 2, 3, 4])
def test_order_1_2_3_4_at_every_moment(start):
  """Same leads, same start: also while the settings change, a higher setting is never shorter."""
  vehs = {g: PnwVehicle(lightning_cp()) for g in (1, 2, 3, 4)}
  if start is not None:
    for veh in vehs.values():
      follow(veh, start, Lead(), 400)
  for i, lead in enumerate(random_leads(2)):
    t = {g: veh.truck_gap_t_follow(g, P.aggressive, lead, 28.0, 1.25, DT) for g, veh in vehs.items()}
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


def test_the_first_value_comes_in_slowly_from_the_gap_before_it():
  veh = PnwVehicle(lightning_cp())
  assert follow(veh, None, Lead(), 10, P.standard)[-1] is None      # today's gap of Standard, 1.45
  assert follow(veh, 4, Lead(), 1, P.standard)[0] == pytest.approx(1.46)


@pytest.mark.parametrize("cp", [tesla_cp(), lightning_cp(alpha_long=False), car.CarParams.new_message(brand="honda")])
def test_every_other_car_and_stock_acc_are_unchanged(cp):
  today, now = PnwVehicle(cp), PnwVehicle(cp)
  for i, lead in enumerate(random_leads(3)):
    pers = (P.aggressive, P.standard, P.relaxed)[i // 700 % 3]
    a = today.aggressive_t_follow(pers, lead=lead, v_ego=28.0, baseline=get_T_FOLLOW(pers), dt=DT)
    assert now.truck_gap_t_follow(4, pers, lead, 28.0, get_T_FOLLOW(pers), DT) == a


# ---------------------------------------------------------------- the planner's read

@pytest.fixture
def logs(mocker):
  return mocker.patch.object(lp.cloudlog, "error"), mocker.patch.object(lp.cloudlog, "warning")


def reads(planner, n=3):
  return [planner._read_truck_gap() for _ in range(n * lp.TRUCK_GAP_READ_TICKS)][-1]


@pytest.mark.parametrize("bad", [None, 0, 5, 7, "fail"])
def test_no_value_yet_then_a_value_then_lost(bad, logs):
  error, warning = logs
  planner = lp.LongitudinalPlanner(lightning_cp())
  planner._stopgo_mem = mem = Mem(gap=bad)
  assert reads(planner) is None and planner.truck_gap_ok is False
  assert error.call_count == 1 and "gap of the driving personality" in error.call_args.args[0]
  mem.gap = 3
  assert reads(planner) == 3 and planner.truck_gap_ok is True
  mem.gap = bad
  assert reads(planner) == 3 and planner.truck_gap_ok is False
  assert error.call_count == 2 and "keeping setting 3" in error.call_args.args[0]
  mem.gap = 3
  assert reads(planner) == 3
  assert sum("fordgap2pnw" in c.args[0] for c in warning.call_args_list) == 2   # the value, and the value again


def test_a_dead_publisher_is_a_lost_value(logs):
  planner = lp.LongitudinalPlanner(lightning_cp())
  planner._stopgo_mem = mem = Mem(gap=2)
  assert reads(planner) == 2
  mem.age = 10.0
  assert reads(planner) == 2 and planner.truck_gap_ok is False and logs[0].call_count == 1


def test_other_cars_never_read_it():
  planner = lp.LongitudinalPlanner(tesla_cp())
  planner._stopgo_mem = Mem(gap="fail")
  assert reads(planner) is None and planner.truck_gap_ok is None


# ---------------------------------------------------------------- closed loop

class DelayedBrakes:
  """The real planner, but the car follows its acceleration `delay` planner ticks later."""
  def __init__(self, planner, delay):
    self.planner, self.queue = planner, collections.deque([0.0] * delay)

  def update(self, sm):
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


def closest(v, gap, personality, delay=0):
  """Smallest distance (m) while the lead brakes at 3.5 m/s2 to a stop."""
  t = {None: 1.15, 1: 1.15, 2: 1.25, 3: 1.60, 4: 2.10}[gap]
  pl, _ = plant(lightning_cp(), v, t * v + 6, gap, personality, delay)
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


def test_from_setting_1_to_4_brakes_gently():
  v = 62 * MPH
  pl, planner = plant(lightning_cp(), v, 1.15 * v + 6, 1)
  distance_after(pl, v, 200)
  planner._stopgo_mem.gap = 4
  accel = [pl.step(v)["acceleration"] for _ in range(400)]
  assert -0.6 < min(accel) < -0.1


def test_the_drive_of_the_tesla_is_identical():
  """The Tesla's real planner, with and without the new step: the same outputs to the last bit."""
  def drive(old):
    pl, planner = plant(tesla_cp(), 25.0, 40.0, gap=4)
    if old:
      planner.veh.truck_gap_t_follow = lambda gap, pers, **kw: planner.veh.aggressive_t_follow(pers, **kw)
    return [pl.step(25.0 if i < 200 else 18.0)["acceleration"] for i in range(400)]
  assert drive(True) == drive(False)


def test_telemetry_carries_the_setting_and_the_t():
  pl, planner = plant(lightning_cp(), 25.0, 50.0, gap=3)
  pl.step(25.0)
  (_, status), = [p for p in planner._stopgo_mem.put if p[0] == "StopGoStatus"]
  assert (status["gapSet"], status["gapOk"], status["gapT"]) == (3, True, 1.6)


# ---------------------------------------------------------------- the 26 recorded presses, through selfdrived

class SyncParams:
  """Params whose put_nonblocking is done at once: the replay runs faster than real time."""
  def __init__(self):
    self.params = Params("/dev/shm/params")

  def put_nonblocking(self, key, value):
    self.params.put(key, value)


def run_presses(cp, alpha_long):
  """Real carstate + carcontroller, then the real update_events of a SelfdriveD with this CarParams."""
  ci = interface(alpha_long=alpha_long)
  ci.CC._latstat_params = SyncParams()
  ci.update([(0, [])])
  sd = SelfdriveD(CP=cp)
  sd.initialized = True
  start, texts, planner_saw = sd.personality, [], []
  planner = lp.LongitudinalPlanner(cp)
  for i, (t, can) in enumerate(replay()):
    cs = ci.update([(int((t + 1) * 1e9), can)])
    ci.apply(structs.CarControl().as_reader(), int((t + 1) * 1e9))
    if i % 5 == 0:
      planner_saw.append(planner._read_truck_gap())
    sd.sm.frame = i
    sd.events.clear()
    sd.update_events(car.CarState.new_message(canValid=True, vEgo=0.0, buttonEvents=[
      {"pressed": bool(be.pressed), "type": str(be.type)} for be in cs.buttonEvents]))
    if EventName.personalityChanged in sd.events.names:
      sd.state_machine.current_alert_types = [ET.WARNING]
      alert = mocked_alerts(sd)
      texts.append(alert.alert_text_1)
  return sd, start, texts, planner_saw


def mocked_alerts(sd):
  shown = []
  sd.AM.add_many = lambda frame, alerts: shown.extend(alerts)
  sd.AM.process_alerts = lambda *a: None
  sd.update_alerts(car.CarState.new_message())
  (alert,) = [a for a in shown if a.alert_type.startswith("personalityChanged")]
  return alert


def changes(values):
  return [v for i, v in enumerate(values) if i == 0 or v != values[i - 1]]


def test_26_presses_step_the_truck_and_not_the_personality():
  with OpenpilotPrefix():
    sd, start, texts, planner_saw = run_presses(lightning_cp(), alpha_long=True)
    assert sd.personality == start and Params().get("LongitudinalPersonality", return_default=True) == start
    recorded = [p[3] for p in PRESSES]                     # the first press only shows the bars
    assert texts == [f"Gap {g} of 4" for g in recorded[1:]]
    assert changes([g for g in planner_saw if g is not None]) == recorded


def test_26_presses_with_stock_acc_change_nothing_in_openpilot():
  with OpenpilotPrefix():
    sd, start, texts, planner_saw = run_presses(lightning_cp(alpha_long=False), alpha_long=False)
    assert sd.personality == start and texts == [] and set(planner_saw) == {None}


def test_26_presses_on_the_tesla_step_its_personality_as_before():
  with OpenpilotPrefix():
    sd, start, texts, _ = run_presses(tesla_cp(), alpha_long=True)
    assert len(texts) == 26 and all(t.startswith("Driving Personality: ") for t in texts)
    assert sd.personality == (start - 26) % 3
