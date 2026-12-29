"""stopgo2pnw closed-loop scenarios (REAL LongitudinalPlanner + MPC + the gate, Tesla LongControl (startingState False), a first-order actuator
with 0.15 s delay and the real CES v1 / a nochill-latch stand-in). Built for the Opus review of ccbac3ad98, which found that a lead moving away
while the e2e model is RIGHT to hold (a red light the lead runs, a pedestrian) was answered with a lunge every few seconds (7 launch/brake
cycles, 14.8 m in 30 s). The scenarios below are the review's; the e2e model is a scripted stub (shouldStop = v < 0.3 and acc < 0.1).
"""

import functools
import math
from types import SimpleNamespace

import numpy as np
import pytest

import openpilot.cereal.messaging as messaging
from openpilot.selfdrive.controls.lib import longitudinal_planner
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.lib.tests.stopgo_sim import lead_profile, make_cp, metrics, run
from openpilot.selfdrive.controls.lib.tests.test_fordgap_pnw import lightning_cp
from openpilot.selfdrive.controls.lib.tests.test_setspeed_shadow_pnw import DT, build_sm

TIMID = lambda t, v, d: 0.02  # noqa: E731  the stuck-stop e2e: "stay", desiredAcceleration ~0.02
BRAKE = lambda a: lambda t, v, d: 0.0 if v < 0.05 else a  # noqa: E731  the e2e model is right to hold: it brakes the moving car back down


def _lead(segments, d0):
  return lambda: lead_profile(segments, d0)


SCN = {
  "creep_restop": (dict(lead=_lead([(2, 0), (3.5, 1.0), (9, 0.0), (10.5, -1.0), (99, 0)], 5.8), e2e_acc=TIMID), "ces"),  # 07:54-like
  "crawl_1.0": (dict(lead=_lead([(2, 0), (3, 1.0), (99, 0.0)], 5.8), e2e_acc=TIMID), "ces"),
  "brisk": (dict(lead=_lead([(2, 0), (5, 1.5), (99, 0.0)], 6.0), e2e_acc=lambda t, v, d: 0.02 if t < 5 else 1.0), "ces"),
  "queue_then_leave": (dict(lead=_lead([(2, 0), (3.5, 1.0), (5, -1.0), (15, 0), (16.5, 1.0), (99, 0.0)], 5.8), e2e_acc=TIMID), "ces"),
  "e2e_brake_noisy": (dict(lead=_lead([(2, 0), (4, 1.2), (99, 0.0)], 6.0), e2e_acc=BRAKE(-1.5), d_noise=2.5), "real"),   # sd 2.5 m dRel noise
  "e2e_brake-1.5": (dict(lead=_lead([(2, 0), (4, 1.2), (99, 0.0)], 6.0), e2e_acc=BRAKE(-1.5)), "real"),
  "e2e_brake-0.5": (dict(lead=_lead([(2, 0), (4, 1.2), (99, 0.0)], 6.0), e2e_acc=BRAKE(-0.5)), "real"),
  "ghost_move": (dict(lead=lambda: lambda t, x: {"x": 9.0, "v": 0.0}, e2e_acc=TIMID, v_noise=0.4, v_bias=0.5, d_noise=0.3), "ces"),
}


@functools.cache
def sim(name, on, T=30.0):
  s, mode = SCN[name]
  sc = dict(s)
  sc["lead"] = s["lead"]()
  out, meta = run(sc, handoff_on=on, T=T, exp_mode=mode)
  return metrics(out, meta), out


def test_e2e_right_to_hold_gets_one_launch_then_a_hold_not_a_lunge_every_few_seconds():
  """Review F1. Old commit: 7 launch/brake cycles in 30 s, up to ~1.4 m/s each, 14.8 m forward (e2e braking -1.5)."""
  m, out = sim("e2e_brake-1.5", True)
  assert m["hand_edges"] == 1, m
  assert m["x_end"] <= 2.0 and m["vmax"] <= 1.0, m
  x_15 = next(o[2] for o in out if o[0] >= 15.0)
  assert m["x_end"] - x_15 < 0.05, "still creeping after the hold should have settled"


def test_a_milder_e2e_brake_is_one_creep_not_four_metres_per_cycle():
  """Old commit: ~4 m per cycle with e2e braking -0.5."""
  m, _ = sim("e2e_brake-0.5", True)
  assert m["hand_edges"] == 1 and m["x_end"] <= 3.0, m


def test_the_stuck_creeping_lead_launches_and_stays_behind_it():
  m_new, _ = sim("creep_restop", True)
  m_old, _ = sim("creep_restop", False)
  assert m_old["t_move"] is None  # control: stock never moves (the bug)
  assert m_new["t_move"] is not None and m_new["t_move"] <= 6.0, m_new
  assert m_new["min_gap"] >= 4.0 and m_new["final_gap"] >= 4.0, m_new


def test_a_queue_that_creeps_then_stops_then_leaves_ends_with_the_launch_after_the_leave():
  m_new, _ = sim("queue_then_leave", True)
  m_old, _ = sim("queue_then_leave", False)
  assert m_old["x_end"] == 0.0  # stock: held the whole 30 s
  assert m_new["x_end"] > 15.0 and m_new["min_gap"] >= 4.0, m_new


def test_a_crawling_lead_does_not_hold_the_handoff_past_the_cap():
  m, _ = sim("crawl_1.0", True)
  assert m["hand_edges"] == 1 and m["hand_s"] <= 5.5 and m["min_gap"] >= 4.0, m


def test_a_brisk_departure_is_not_slower_and_keeps_its_gap():
  m_new, _ = sim("brisk", True)
  m_old, _ = sim("brisk", False)
  assert m_new["t_move"] <= m_old["t_move"] + 0.1 and m_new["min_gap"] >= 4.0, (m_new, m_old)


def test_a_mistracked_parked_car_never_moves_the_ego():
  m, _ = sim("ghost_move", True)
  assert m["x_end"] == 0.0 and m["hand_edges"] == 0, m


def test_radar_noise_on_a_moving_lead_does_not_bring_the_lunges_back():
  """Review F1-noise: dRel noise (sd 2.5 m, so frequent > 3 m steps and the occasional 0 m reading) on the same moving lead, e2e right to hold."""
  m, _ = sim("e2e_brake_noisy", True)
  assert m["hand_edges"] <= 2 and m["x_end"] <= 3.5, m


# ---------------------------------------------------------------- the Lightning: log only

CLOCK = SimpleNamespace(now=0.0, monotonic=lambda: CLOCK.now, time=lambda: 1000.0 + CLOCK.now)   # the drive goes faster than the real time


def _truck_plans(on, accel, boom=None):
  """The real planner of the truck: 3 s behind a standing lead that then leaves, the driver's gas 3 s later. -> its outputs, the planner."""
  p = LongitudinalPlanner(lightning_cp())
  p._stopgo_mem = None
  p.veh._truck_stop_go, p.veh._tesla_cfg_poll = on, 1e18
  if boom:
    def bang(*a, **k):
      raise RuntimeError("gate exploded")
    setattr(getattr(p, boom[0]), boom[1], bang)
  out, d, v, active = [], 6.0, 0.0, False
  for i in range(round(14 / DT)):
    t = i * DT
    CLOCK.now = 100.0 + t
    vl = min(max(t - 3.0, 0.0) * 1.2, 6.0)
    v = min(max(t - 8.0, 0.0), 5.0)
    d += (vl - v) * DT
    a = accel(t)
    sm = build_sm(v_ego=v, lead=(d, vl - v), a_model=a, should_stop=v < 0.3 and not a >= 0.1, plan_v=v)
    sm["carState"].gasPressed = 8.0 < t < 8.5
    p.update(sm)
    active |= p.stopgo.active
    out.append([p.output_a_target, p.output_should_stop, *p.prev_accel_clip, *p.v_desired_trajectory, *p.a_desired_trajectory, str(p.mpc.source) == "e2e"])
  return np.array(out, dtype=float), p, active


@pytest.mark.parametrize("name,accel,boom", [
  ("normal", lambda t: -0.1, None), ("the model goes", lambda t: 0.5 if t > 7 else -0.1, None),
  ("no number from the start", lambda t: math.nan, None), ("no number for a moment", lambda t: math.nan if 6 < t < 6.2 else -0.1, None),
  ("the gate raises", lambda t: -0.1, ("stopgo", "update")), ("the log raises", lambda t: -0.1, ("would_start", "step"))])
def test_the_trucks_plan_is_the_same_with_and_without_the_gate(name, accel, boom, monkeypatch):
  monkeypatch.setattr(longitudinal_planner, "time", CLOCK)
  off, _, _ = _truck_plans(False, accel)
  on, p, active = _truck_plans(True, accel, boom)
  np.testing.assert_array_equal(on, off)
  assert len(on) == 280 and np.isfinite(on[:, 2:]).all()
  if boom is None and name != "no number from the start":
    assert active and p.would_start.last["s"][2][1] > 8, "the gate really ran"
  if boom:
    assert p._stopgo_err_t is not None and p.would_start.last is None


def test_a_go_reaches_the_plan_of_the_truck(monkeypatch):
  """autostart2pnw, the whole planner: the model says stop, a GO starts the truck, and without it nothing moves."""
  monkeypatch.setattr(longitudinal_planner, "time", CLOCK)
  for event in ("green", None):
    p = LongitudinalPlanner(lightning_cp())
    p._stopgo_mem = None
    p._auto_start_on = lambda: True
    for i in range(20):
      p.autostart.event = lambda *a, i=i, event=event, **k: event if i == 15 else None
      sm = build_sm(v_ego=0., a_model=-0.1, should_stop=True, plan_v=0.)
      sm["carStatePnw"] = messaging.new_message("carStatePnw").carStatePnw
      sm.alive = sm.alive | {"carStatePnw": True}
      sm.valid = sm.alive
      p.update(sm)
    assert p.output_should_stop is (event is None)
    assert p.output_a_target == pytest.approx(1.0 if event else -0.1, abs=.01)   # start_accel


@pytest.mark.parametrize("a_model,let_go,want", [(-0.1, 17, [0.6, 0.6, 0.7, 0.8, 0.9, 1.0, 1.0]), (0.8, 17, [0.8, 0.8, 0.9]), (-0.1, 0, [0.6, 0.7, 0.8])])
def test_a_go_reaches_the_plan_of_the_tesla(monkeypatch, a_model, let_go, want):
  """autostartall3pnw: no launch ceiling here, so the floor itself rises by 2 m/s^3 once the car is let go. It adds to what the model wants by itself."""
  monkeypatch.setattr(longitudinal_planner, "time", CLOCK)
  p = LongitudinalPlanner(make_cp())
  p._stopgo_mem = None
  p._auto_start_on = lambda: True
  out = []
  for i in range(22):
    p.autostart.event = lambda *a, i=i, **k: "green" if i == 15 else None
    sm = build_sm(v_ego=0., a_model=a_model if i >= 15 else -0.1, should_stop=True, plan_v=0.)
    sm["controlsState"].longControlState = "stopping" if i < let_go else "pid"
    p.update(sm)
    out.append(p.output_a_target)
    assert p.output_should_stop is (i < 16)   # the debounce of the release, 2 ticks
  assert out[14] == pytest.approx(-0.1) and out[15:15 + len(want)] == pytest.approx(want)


def test_a_go_of_the_rolling_truck_is_under_its_launch_ceiling_at_once(monkeypatch):
  """autostartall3pnw changes nothing for the truck: its ceiling rises with the speed, so a GO at 0.8 m/s does not begin at 0.6 m/s^2 like the Tesla's."""
  monkeypatch.setattr(longitudinal_planner, "time", CLOCK)
  p = LongitudinalPlanner(lightning_cp(), init_v=0.8)
  p._stopgo_mem = None
  for i in range(21):
    p._autostart_step = lambda *a, i=i: 0.6 if i == 20 else None
    sm = build_sm(v_ego=0.8, a_model=-0.1, should_stop=True, plan_v=0.8)
    sm["controlsState"].longControlState = "pid"
    p.update(sm)
  assert p.output_a_target == pytest.approx(p.veh.gentle_launch_accel(0.8)) and p.output_a_target > 0.7
