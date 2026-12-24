"""ssashadow2pnw: the log-only Set Speed Assist. The planner's output must be bit-identical with it, the formula must give zoompilot's
own test values (openpilot/sunnypilot/selfdrive/controls/lib/e2e_set_speed/tests, 2169d9bd2, MIT License, Copyright (c) 2026-, Zeph
Leggett), and any failure must be logged once and stay out of the planner."""
import json
import logging
import math
import tracemalloc

import numpy as np
import pytest

import cereal.messaging as messaging
from cereal import log
from openpilot.common.realtime import DT_MDL as DT
from openpilot.selfdrive.controls.lib import setspeed_shadow_pnw as c
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.setspeed_shadow_pnw import SetSpeedShadow
from openpilot.selfdrive.modeld.constants import ModelConstants

T_IDXS = np.asarray(ModelConstants.T_IDXS)
STANDARD = log.LongitudinalPersonality.standard
V_EGO = 20.
FLOOR = 0.5
SETTLE = round(2. / (c.RISE_JERK * DT)) + 10


class SM(dict):
  alive = dict.fromkeys(("radarState", "modelV2", "mapdOut"), True) | {"mapdOut": False}
  valid = dict.fromkeys(("radarState", "modelV2", "carState"), True)


def build_sm(v_ego=V_EGO, plan_v=None, yaw_rate=0., should_stop=False, lane_change=False, lead=None, brake=False, a_model=0., v_cruise=30.,
             experimental=True):
  """All the planner reads, with real messages. lead: (dRel, vRel)."""
  cs = messaging.new_message('carState').carState
  cs.vEgo, cs.brakePressed, cs.vCruise = v_ego, brake, v_cruise * 3.6
  md = messaging.new_message('modelV2').modelV2
  vel = np.broadcast_to(np.asarray(v_ego if plan_v is None else plan_v, dtype=float), T_IDXS.shape)
  md.velocity.x = vel.tolist()
  md.position.x = (vel * T_IDXS).tolist()
  md.acceleration.x = [0.] * len(T_IDXS)
  md.orientationRate.z = np.broadcast_to(np.asarray(yaw_rate, dtype=float), T_IDXS.shape).tolist()
  md.action.desiredAcceleration = a_model
  md.action.shouldStop = should_stop
  md.meta.laneChangeState = log.LaneChangeState.laneChangeStarting if lane_change else log.LaneChangeState.off
  md.meta.disengagePredictions.gasPressProbs = [1.] * 6
  rs = messaging.new_message('radarState').radarState
  if lead is not None:
    rs.leadOne = {'status': True, 'dRel': float(lead[0]), 'vRel': float(lead[1]), 'vLead': v_ego + lead[1], 'vLeadK': v_ego + lead[1],
                  'aLeadTau': 1.5, 'modelProb': 0.9}
  ctl = messaging.new_message('controlsState').controlsState
  ctl.longControlState = LongCtrlState.pid
  sds = messaging.new_message('selfdriveState').selfdriveState
  sds.experimentalMode, sds.enabled, sds.personality = experimental, True, STANDARD
  cc = messaging.new_message('carControl').carControl
  cc.orientationNED, cc.longActive = [0., 0., 0.], True
  return SM({'carState': cs, 'modelV2': md, 'radarState': rs, 'controlsState': ctl, 'selfdriveState': sds, 'carControl': cc,
             'liveParameters': messaging.new_message('liveParameters').liveParameters})


def run(s, n, sm, a_model=0., a_mpc=FLOOR, a_out=None, active=True, long_active=None, v_target=100., a_max=2.):
  """-> the lifted candidate. a_out: the plan sent, by default what the planner's own min() gives."""
  for _ in range(n):
    s.step(sm, active, active if long_active is None else long_active, v_target, a_model, a_mpc, min(a_model, a_mpc) if a_out is None else a_out, a_max)
  assert not s.err, s.err
  return a_model + s.lift


@pytest.fixture
def no_pace(monkeypatch):
  """The original's controller tests hand the floor in directly; here a_mpc is the floor once the approach pace is out of the way."""
  monkeypatch.setattr(c, "approach_accel", lambda *a: math.inf)


def settled(floor=FLOOR):
  s = SetSpeedShadow(DT)
  run(s, SETTLE, build_sm(), a_mpc=floor)
  assert s.lift == pytest.approx(floor)
  return s


def bend_ahead(lat):
  return np.where((T_IDXS >= 5.) & (T_IDXS <= 8.), lat / V_EGO, 0.)


def plan_ramp(drop):
  return V_EGO - drop * np.minimum(T_IDXS, 10.) / 10.


class _Records(logging.Handler):
  def __init__(self):
    super().__init__(level=logging.DEBUG)
    self.records = []

  def emit(self, record):
    self.records.append(record)


@pytest.fixture
def logs():
  from openpilot.common.swaglog import cloudlog
  h = _Records()
  cloudlog.addHandler(h)
  yield lambda: [r for r in h.records if "ssashadow2pnw" in r.getMessage()]
  cloudlog.removeHandler(h)


# ---------------------------------------------------------------- the formula, against zoompilot's own test values

@pytest.mark.parametrize("floor", [lambda t: 1.5, lambda t: min(t, 0.8)])
def test_lifted_candidate_rises_on_the_jerk(no_pace, floor):
  s = SetSpeedShadow(DT)
  out = [run(s, 1, build_sm(), a_mpc=floor(i * DT)) for i in range(SETTLE)]
  assert out[0] == 0. and max(np.diff(out)) <= c.RISE_JERK * DT + 1e-9
  assert out[20] == pytest.approx(0.2, abs=0.02)
  assert out[-1] == pytest.approx(floor(SETTLE * DT))


@pytest.mark.parametrize("a_model, lifted", [(0.2, 0.5), (0.7, 0.7), (-0.2, 0.15), (-0.3, -0.3)])
def test_floor_and_gain(no_pace, a_model, lifted):
  assert run(SetSpeedShadow(DT), SETTLE, build_sm(), a_model=a_model) == pytest.approx(lifted)


@pytest.mark.parametrize("v, gain", [(6.5, 0.5), (4., 0.), (8., 1.)])
def test_lift_fades_in_above_walking_pace(no_pace, v, gain):
  s = SetSpeedShadow(DT)
  run(s, 1, build_sm(v))
  assert s.gain == pytest.approx(gain)


def test_lets_go_of_the_models_braking_at_once(no_pace):
  s = settled(1.5)
  assert run(s, 1, build_sm(), a_model=-0.2, a_mpc=1.5) == pytest.approx(-0.2 + 0.5 * 1.7)
  assert run(s, 1, build_sm(), a_model=-0.5, a_mpc=1.5) == -0.5
  assert (s.lift, s.why) == (0., "model")


@pytest.mark.parametrize("drop, gain", [(0., 1.), (1., 1.), (2., 0.5), (3., 0.), (8., 0.)])
def test_plan_drop_fades_the_lift(no_pace, drop, gain):
  """A gentle coast toward a stop or a light: the plan drops, the model's acceleration alone does not show it."""
  s = SetSpeedShadow(DT)
  run(s, SETTLE, build_sm(plan_v=plan_ramp(drop)), a_model=-0.05)
  assert s.gain == pytest.approx(gain) and s.lift == pytest.approx(gain * 0.55)
  assert s.why == ("plan" if gain < 1. else "")


@pytest.mark.parametrize("lead, gain", [((60., 0.), 1.), ((60., -0.9), 1.), ((30., -3.), 0.), ((60., -3.), 0.75), ((150., -3.), 1.),
                                        ((20., -2.), 0.5), ((60., 2.), 1.)])
def test_closing_lead_fades_the_lift(no_pace, lead, gain):
  s = SetSpeedShadow(DT)
  run(s, SETTLE, build_sm(lead=lead))
  assert s.lift == pytest.approx(gain * FLOOR)
  assert s.why == ("lead" if gain < 1. else "")


@pytest.mark.parametrize("lat, fade", [(0.4, 1.), (0.8, 0.5), (1.2, 0.)])
def test_a_bend_ahead_fades_the_lift(no_pace, lat, fade):
  s = SetSpeedShadow(DT)
  run(s, SETTLE, build_sm(yaw_rate=bend_ahead(lat)))
  assert s.lift == pytest.approx(fade * FLOOR)
  assert s.why == ("bend" if fade < 1. else "")


def test_a_bend_now_from_the_steering_fades_the_lift(no_pace):
  s, sm = SetSpeedShadow(DT), build_sm()
  sm['controlsState'].curvature = -1.2 / V_EGO ** 2
  run(s, SETTLE, sm)
  assert (s.lift, s.why) == (0., "bend")


def test_bend_ahead_eases_the_lift_off_on_the_jerk_budget(no_pace):
  s = settled(1.5)
  lifts = [run(s, 1, build_sm(yaw_rate=bend_ahead(1.2)), a_mpc=1.5) for _ in range(SETTLE)]
  assert lifts[0] == pytest.approx(1.5 - c.FADE_JERK * DT) and lifts[-1] == 0.


def test_lane_change_drops_the_lift(no_pace):
  s = settled()
  run(s, 1, build_sm(lane_change=True))
  assert s.why == "laneChange" and s.lift == pytest.approx(FLOOR - c.LIFT_FALL * DT)


def test_approach_pace():
  for v, ceiling in zip(c.APPROACH_BP, c.APPROACH_V, strict=True):
    assert c.approach_accel(v, v + 80., STANDARD) == pytest.approx(ceiling)
    assert c.approach_accel(v, v + 80., log.LongitudinalPersonality.relaxed) == pytest.approx(ceiling - 0.15)
    assert c.approach_accel(v, v + 80., log.LongitudinalPersonality.aggressive) == pytest.approx(ceiling + 0.15)
    assert c.approach_accel(v - 0.05, v, STANDARD) == pytest.approx(0.05)
    assert c.approach_accel(v + 5., v, STANDARD) == pytest.approx(-5.)
  assert c.approach_accel(19.8, 20., STANDARD) == pytest.approx(math.sqrt(2 * 0.035 * 0.2))
  assert c.approach_accel(20., 25., STANDARD) < 0.6 < c.approach_accel(8., 13., STANDARD)


def test_the_real_floor_is_the_lower_of_mpc_and_pace():
  s = SetSpeedShadow(DT)
  run(s, SETTLE, build_sm(), a_mpc=1.9, v_target=V_EGO + 1.)
  assert s.floor == s.lift == pytest.approx(math.sqrt(2 * 0.035))
  run(s, SETTLE, build_sm(), a_mpc=0.1, v_target=V_EGO + 1.)
  assert s.lift == pytest.approx(0.1)
  run(s, SETTLE, build_sm(), a_mpc=1.9, v_target=V_EGO - 1.)
  assert (s.lift, s.why) == (0., "noGap")


# ---------------------------------------------------------------- what is really added, and why not

def test_add_is_bounded_by_the_planners_ceiling_and_mpc(no_pace):
  s = settled()
  run(s, 1, build_sm(), a_max=0.3)
  assert s.add == pytest.approx(0.3)
  run(s, 1, build_sm(), a_max=0.)            # coast limit or turn limit: the plan would not have moved
  assert s.lift > 0. and s.add == 0.
  s = settled()
  run(s, 1, build_sm(), a_mpc=0.2)           # the lead brakes: the MPC binds at once, though the lift itself falls slower
  assert s.lift > 0.2 and s.add == pytest.approx(0.2)


def test_a_stop_request_and_a_lead_are_named(no_pace):
  s = SetSpeedShadow(DT)
  run(s, 5, build_sm(should_stop=True), a_model=-1.)
  assert s.status()["stop"] is True and s.status()["why"] == "stop"


def test_the_lead_mpc_is_named():
  s = SetSpeedShadow(DT)
  run(s, 5, build_sm(lead=(30., 0.)), a_mpc=-0.2)
  assert s.why == "leadMpc"


def test_off_and_invalid():
  s = SetSpeedShadow(DT)
  run(s, 60, build_sm())
  assert s.lift > 0.
  run(s, 1, build_sm(), active=False)
  assert (s.lift, s.add, s.status()) == (0., 0., None)
  bad = build_sm()
  bad['modelV2'].velocity.x = [V_EGO] * 10
  for sm in (bad, build_sm(float('nan')), build_sm(plan_v=np.where(T_IDXS > 5., np.nan, V_EGO))):
    run(s, 1, sm)
    assert s.lift == 0. and s.status()["why"] == "invalid"
  json.dumps(s.status(), allow_nan=False)


# ---------------------------------------------------------------- events

def after_lift(sm, secs, lift_s=3., **kw):
  s = SetSpeedShadow(DT)
  run(s, round(lift_s / DT), build_sm())
  run(s, round(secs / DT), sm, **kw)
  return s


def test_a_lift_before_a_rolled_stop_is_counted():
  ev = after_lift(build_sm(1.5, should_stop=True), 11., a_model=-1.5, a_out=-1.5).last
  assert ev["v0"] == V_EGO and ev["vMin"] == 1.5 and ev["aMin"] == -1.5
  assert ev["stopT"] == ev["mStopT"] == ev["opT"] == pytest.approx(ev["endT"] + DT)
  assert 2. < ev["stopT"] < 3. and ev["drvT"] is None and ev["leadT"] is None and ev["disT"] is None
  assert 0.3 < ev["max"] < 0.6 and 0. < ev["dv"] < ev["max"] * ev["onS"]


def test_a_stop_after_a_long_lift_belongs_to_that_lift():
  """Review finding 1: a 30 s lift, then a stop 9 s after its end, is one event with both."""
  s = after_lift(build_sm(), 8., lift_s=30., a_model=-0.5)
  assert s.n == 1 and s.last is None
  run(s, round(1. / DT), build_sm(1.5), a_model=-0.5)
  run(s, round(1.2 / DT), build_sm(), a_model=-0.5)
  assert s.n == 1 and s.last["onS"] == pytest.approx(30., abs=0.4) and s.last["stopT"] - s.last["endT"] == pytest.approx(8., abs=0.1)


def test_a_flicker_does_not_end_the_watch():
  s = after_lift(build_sm(), 9., a_model=-0.5)
  run(s, round(0.5 / DT), build_sm())                                   # lifts again for a moment
  run(s, round(9. / DT), build_sm(), a_model=-0.5)
  assert s.n == 1 and s.last is None


def test_a_very_long_lift_is_cut_marked_and_goes_on():
  s = SetSpeedShadow(DT)
  run(s, round((c.EVENT_MAX_S + 1.) / DT), build_sm())
  first = s.last
  assert first["n"].endswith("-1+") and first["onS"] == pytest.approx(c.EVENT_MAX_S, abs=0.4) and s.ev["n"].endswith("-2")
  run(s, round(11. / DT), build_sm(1.5), a_model=-0.5)
  assert s.last["n"].endswith("-2") and s.last["stopT"] is not None


@pytest.mark.parametrize("lift_s", [50., 50.5, 55., 57., 59.9, 60., 65.])
def test_every_closed_event_stays_published_long_enough(lift_s):
  """Second review: a cut just before the watch ends let the next event replace this one before ces_events had read it."""
  s = SetSpeedShadow(DT)
  held = {}
  for i in range(round((lift_s + 25.) / DT)):
    run(s, 1, build_sm(), a_model=0. if i * DT < lift_s else -0.5)
    st = s.status()
    if "ev" in (st or {}):
      held[st["ev"]["n"]] = held.get(st["ev"]["n"], 0) + 1
  assert s.ev is None and len(held) == s.n == (1 if lift_s <= 55. else 2)
  assert all(n * DT >= c.EVENT_PUB_S - DT for n in held.values()), held


def test_a_cut_during_the_watch_hands_the_watch_over():
  s = after_lift(build_sm(), 5., lift_s=c.EVENT_MAX_S - 3., a_model=-0.5)
  assert s.last["n"].endswith("+") and s.last["stopT"] is None
  assert s.ev["onS"] == 0. and s.ev["endT"] == pytest.approx(-3., abs=0.4)
  run(s, round(1. / DT), build_sm(1.5), a_model=-0.5)
  assert s.ev["stopT"] is not None


def test_the_watch_goes_on_in_chill_and_after_a_disengage():
  """Review finding 2. A disengaged plan is not openpilot's braking; the model's stop request always counts."""
  chill = after_lift(build_sm(should_stop=True), 11., active=False, long_active=True, a_out=-2.).last
  assert chill["opT"] == chill["mStopT"] == pytest.approx(chill["endT"] + DT) and chill["aMin"] == -2. and chill["disT"] is None
  sm = build_sm(lead=(40., -5.), brake=True, should_stop=True)
  sm['selfdriveState'].enabled = False
  off = after_lift(sm, 11., active=False, a_out=-3.).last
  assert off["disT"] == off["drvT"] == off["leadT"] == off["mStopT"] == pytest.approx(off["endT"] + DT)
  assert off["opT"] is None and off["stopT"] is None and off["aMin"] == 0.
  gas = after_lift(build_sm(), 11., active=False).last                   # a gas press: not disengaged
  assert gas["disT"] is None


def test_event_numbers_differ_between_two_starts(monkeypatch):
  monkeypatch.setattr(c.time, "monotonic", lambda: 100.)
  a = SetSpeedShadow(DT)
  monkeypatch.setattr(c.time, "monotonic", lambda: 200.)
  b = SetSpeedShadow(DT)
  for s in (a, b):
    run(s, 20, build_sm())
  assert a.ev["n"] != b.ev["n"]


@pytest.mark.parametrize("bad", ["v_ego", "a_out", "a_max"])
@pytest.mark.parametrize("value", [math.nan, math.inf, -math.inf])
def test_non_finite_values_never_reach_an_event(bad, value):
  s = after_lift(build_sm(), 0.)
  before = dict(s.ev)
  sm = build_sm()
  if bad == "v_ego":
    sm['carState'].vEgo = value
  run(s, 1, sm, **({} if bad == "v_ego" else {bad: value}))
  assert s.ev == before and (s.why, s.lift, s.add) == ("invalid", 0., 0.)
  run(s, round(11. / DT), build_sm(), active=False)
  json.dumps(s.status(), allow_nan=False)


@pytest.mark.parametrize("lead", [(math.nan, -1.), (40., math.nan)])
def test_a_lead_with_nan_is_invalid_not_no_lead(lead):
  s = after_lift(build_sm(lead=lead), DT)
  assert (s.lift, s.why) == (0., "invalid")


def test_a_closed_event_is_published_for_a_few_seconds_only():
  s = SetSpeedShadow(DT)
  run(s, round(1. / DT), build_sm())
  seen = 0
  for _ in range(round(30. / DT)):
    run(s, 1, build_sm(), active=False)
    st = s.status()
    if st is not None:
      seen += 1
      assert set(st) == {"ev"} and "t0" not in st["ev"]
      json.dumps(st, allow_nan=False)
  assert seen * DT == pytest.approx(c.EVENT_PUB_S, abs=2 * DT)


# ---------------------------------------------------------------- failure, time, memory

def test_an_exception_is_logged_once_and_turns_the_shadow_off(logs):
  s = SetSpeedShadow(DT)
  for _ in range(50):
    s.step({}, True, True, 30., 0., 0.5, 0., 2.)
  assert len(logs()) == 1 and logs()[0].levelno >= logging.ERROR and logs()[0].exc_info
  s.step(build_sm(), True, True, 30., 0., 0.5, 0., 2.)
  assert s.lift == 0. and "err" in s.status()


def test_a_failing_log_call_does_not_reach_the_planner(monkeypatch):
  def boom(*a, **k):
    raise OSError("log socket gone")
  monkeypatch.setattr(c.cloudlog, "exception", boom)
  s = SetSpeedShadow(DT)
  for _ in range(3):
    s.step({}, True, True, 30., 0., 0.5, 0., 2.)
  assert s.status() == {"err": s.err} and "KeyError" in s.err and s.err.endswith("(log failed: OSError)")


def test_a_slow_shadow_turns_itself_off(logs, monkeypatch):
  s = SetSpeedShadow(DT)
  clock = [0.]

  def tick():
    clock[0] += slow[0]
    return clock[0]
  slow = [c.BUDGET_S * 1.1]
  monkeypatch.setattr(c.time, "thread_time", tick)
  for i in range(200):                              # single slow frames are fine
    slow[0] = c.BUDGET_S * (0.5 if i % c.BUDGET_FRAMES == 0 else 1.1)
    s.step(build_sm(), True, True, 30., 0., 0.5, 0., 2.)
  assert not s.err and not logs()
  for _ in range(c.BUDGET_FRAMES + 1):
    slow[0] = c.BUDGET_S * 1.1
    s.step(build_sm(), True, True, 30., 0., 0.5, 0., 2.)
  assert "TimeoutError" in s.status()["err"] and len(logs()) == 1


def test_no_memory_growth():
  s = SetSpeedShadow(DT)
  on, off = build_sm(), build_sm(1.5, should_stop=True)

  def lap():
    for sm, active in ((on, True), (off, True), (on, False)):
      for _ in range(300):
        s.step(sm, active, active, 30., 0., 0.5, 0., 2.)
        s.status()
  lap()
  tracemalloc.start()
  try:
    lap()
    before = tracemalloc.get_traced_memory()[0]
    for _ in range(5):
      lap()
    assert tracemalloc.get_traced_memory()[0] - before < 2000
  finally:
    tracemalloc.stop()


# ---------------------------------------------------------------- the real planner

def _scenes():
  """60 s of 20 Hz frames: open road under the set speed, a lead, a bend, a stop, Chill, a lane change."""
  rng = np.random.default_rng(1)
  for i in range(1200):
    k = i // 200
    kw = [{}, {"lead": (40. - 0.05 * (i % 200), -1.)}, {"yaw_rate": bend_ahead(1.5)}, {"should_stop": i % 200 > 100, "plan_v": 3.},
          {"experimental": False}, {"lane_change": i % 200 > 100}][k]
    v = 15. + 3. * math.sin(i / 90.)
    yield {**kw, "v_ego": v, "plan_v": kw.get("plan_v", v), "a_model": float(rng.normal(-0.3 if k == 3 else 0., 0.08))}


def _planner_trace(shadow):
  from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
  from openpilot.selfdrive.controls.lib.tests.stopgo_sim import make_cp
  p = LongitudinalPlanner(make_cp(), init_v=15.)
  p._stopgo_mem = None
  if shadow is not None:
    p.ssa = shadow
  out, lifts = [], []
  for kw in _scenes():
    p.update(build_sm(**kw))
    out.append((np.float64(p.output_a_target).tobytes(), p.output_should_stop, np.float64(p.a_desired).tobytes(),
                np.float64(p.v_desired_filter.x).tobytes(), p.v_desired_trajectory.tobytes(), p.a_desired_trajectory.tobytes(),
                p.j_desired_trajectory.tobytes(), np.asarray(p.prev_accel_clip, dtype=float).tobytes(), str(p.mpc.source), p.allow_throttle))
    lifts.append(p.ssa.add)
  return out, lifts, p


class _NoShadow:
  add = 0.

  def step(self, *a, **k):
    pass


class _BrokenShadow(SetSpeedShadow):
  def update(self, *a):
    raise RuntimeError("boom")


def test_planner_output_is_bit_identical_with_and_without_the_shadow(logs):
  without = _planner_trace(_NoShadow())[0]
  with_shadow, adds, p = _planner_trace(None)
  assert not p.ssa.err and max(adds) > 0.2 and p.ssa.n > 0, "the shadow never lifted: this test would prove nothing"
  assert with_shadow == without
  broken, _, p = _planner_trace(_BrokenShadow(DT))
  assert "boom" in p.ssa.err and len(logs()) == 1
  assert broken == without


def test_the_planner_hands_over_its_final_values():
  """The caps, the MPC and the sent plan, not some earlier value; Chill is off."""
  from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
  from openpilot.selfdrive.controls.lib.tests.stopgo_sim import make_cp
  p = LongitudinalPlanner(make_cp(), init_v=V_EGO)
  put = []
  p._stopgo_mem = type("Mem", (), {"put_nonblocking": lambda self, k, v: put.append(v)})()
  p.vtsc.cap = lambda sm, v_cruise, v_ego: 25.
  for _ in range(60):
    p.update(build_sm(a_model=0.05))
  assert p.ssa.set_gap == pytest.approx(5.) and p.ssa.a_model == pytest.approx(0.05)
  assert 0. < p.ssa.add == pytest.approx(p.ssa.lift) and p.output_a_target == pytest.approx(0.05)
  p._stopgo_pub_t = -1e9
  p.update(build_sm(a_model=0.05))
  from openpilot.selfdrive.controls.lib.ces_pnw.ces_pnw import STOPGO_TELE_KEYS
  assert set(put[-1]) == set(STOPGO_TELE_KEYS)
  assert put[-1]["ssa"]["lift"] > 0.3
  p.update(build_sm(a_model=0.05, experimental=False))
  assert p.ssa.lift == 0. and not p.ssa.active
  seen = {}
  p.ssa.step = lambda sm, **kw: seen.update(kw)
  p.update(build_sm(experimental=False))
  assert seen["long_active"] and not seen["active"]                    # Chill: openpilot still controls the speed
  off = build_sm()
  off['controlsState'].longControlState = LongCtrlState.off
  p.update(off)
  assert not seen["long_active"] and not seen["active"]
