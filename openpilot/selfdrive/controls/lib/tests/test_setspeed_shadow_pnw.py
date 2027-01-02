"""ssashadow2pnw: the log-only Set Speed Assist. The planner's output must be bit-identical with it, the formula must give zoompilot's
own test values (openpilot/sunnypilot/selfdrive/controls/lib/e2e_set_speed/tests, 2169d9bd2, MIT License, Copyright (c) 2026-, Zeph
Leggett), and any failure must be logged once and stay out of the planner."""
import json
import logging
import math
import tracemalloc

import numpy as np
import pytest

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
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
  alive = dict.fromkeys(("modelV2", "radarState", "carState", "controlsState", "selfdriveState", "selfdriveStatePnw"), True) | \
          {"mapdOut": False, "carStatePnw": False}
  valid = dict(alive)
  freq_ok = dict(alive)
  seen = alive | {c.SOURCE: False}


def build_sm(v_ego=V_EGO, plan_v=None, yaw_rate=0., should_stop=False, lane_change=False, lead=None, brake=False, a_model=0., v_cruise=30.,
             experimental=True, conf=1.):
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
  md.meta.disengagePredictions.brakeDisengageProbs = [1. - conf] * 5
  md.meta.disengagePredictions.steerOverrideProbs = [0.] * 5
  rs = messaging.new_message('radarState').radarState
  if lead is not None:
    rs.leadOne = {'present': True, 'dRel': float(lead[0]), 'vRel': float(lead[1]), 'vLead': v_ego + lead[1], 'vLeadK': v_ego + lead[1],
                  'aLeadTau': 1.5, 'modelProb': 0.9}
  ctl = messaging.new_message('controlsState').controlsState
  ctl.longControlState = LongCtrlState.pid
  sds = messaging.new_message('selfdriveState').selfdriveState
  sds.enabled, sds.personality = True, STANDARD
  sdp = messaging.new_message('selfdriveStatePnw').selfdriveStatePnw
  sdp.experimentalMode = experimental
  sds.active, sds.state = True, log.SelfdriveState.OpenpilotState.enabled
  cc = messaging.new_message('carControl').carControl
  cc.orientationNED, cc.longActive = [0., 0., 0.], True
  return SM({'carState': cs, 'modelV2': md, 'radarState': rs, 'controlsState': ctl, 'selfdriveState': sds, 'selfdriveStatePnw': sdp, 'carControl': cc,
             'vehicleParameters': messaging.new_message('vehicleParameters').vehicleParameters,
             'radarStatePnw': messaging.new_message('radarStatePnw').radarStatePnw})


def green(cls=SetSpeedShadow):
  """A new one whose confidence ball has already settled on green."""
  s = cls(DT)
  s.conf.x = 1.
  return s


def frame(s, sm, active=True, long_active=True, v_target=30., a_model=0., a_mpc=0.5, a_out=0., a_max=2., on=False):
  """One planner frame -> the lift handed to the planner."""
  lift = s.lift_step(sm, active, on, v_target, a_model, a_mpc)
  s.step(sm, long_active, a_mpc, a_out, a_max)
  return lift


def run(s, n, sm, a_model=0., a_mpc=FLOOR, a_out=None, active=True, long_active=None, v_target=100., a_max=2.):
  """-> the lifted candidate. a_out: the plan sent, by default what the planner's own min() gives."""
  for _ in range(n):
    frame(s, sm, active, active if long_active is None else long_active, v_target, a_model, a_mpc, min(a_model, a_mpc) if a_out is None else a_out, a_max)
  assert not s.err, s.err
  return a_model + s.lift


@pytest.fixture
def no_pace(monkeypatch):
  """The original's controller tests hand the floor in directly; here a_mpc is the floor once the approach pace is out of the way."""
  monkeypatch.setattr(c, "approach_accel", lambda *a: math.inf)


def settled(floor=FLOOR):
  s = green()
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
  s = green()
  out = [run(s, 1, build_sm(), a_mpc=floor(i * DT)) for i in range(SETTLE)]
  assert out[0] == 0. and max(np.diff(out)) <= c.RISE_JERK * DT + 1e-9
  assert out[20] == pytest.approx(0.2, abs=0.02)
  assert out[-1] == pytest.approx(floor(SETTLE * DT))


@pytest.mark.parametrize("a_model, lifted", [(0.2, 0.5), (0.7, 0.7), (-0.2, 0.15), (-0.3, -0.3)])
def test_floor_and_gain(no_pace, a_model, lifted):
  assert run(green(), SETTLE, build_sm(), a_model=a_model) == pytest.approx(lifted)


@pytest.mark.parametrize("v, gain", [(6.5, 0.5), (4., 0.), (8., 1.)])
def test_lift_fades_in_above_walking_pace(no_pace, v, gain):
  s = green()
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
  s = green()
  run(s, SETTLE, build_sm(plan_v=plan_ramp(drop)), a_model=-0.05)
  assert s.gain == pytest.approx(gain) and s.lift == pytest.approx(gain * 0.55)
  assert s.why == ("plan" if gain < 1. else "")


@pytest.mark.parametrize("lead, gain", [((60., 0.), 1.), ((60., -0.9), 1.), ((30., -3.), 0.), ((60., -3.), 0.75), ((150., -3.), 1.),
                                        ((20., -2.), 0.5), ((60., 2.), 1.)])
def test_closing_lead_fades_the_lift(no_pace, lead, gain):
  s = green()
  run(s, SETTLE, build_sm(lead=lead))
  assert s.lift == pytest.approx(gain * FLOOR)
  assert s.why == ("lead" if gain < 1. else "")


@pytest.mark.parametrize("lat, fade", [(0.4, 1.), (0.8, 0.5), (1.2, 0.)])
def test_a_bend_ahead_fades_the_lift(no_pace, lat, fade):
  s = green()
  run(s, SETTLE, build_sm(yaw_rate=bend_ahead(lat)))
  assert s.lift == pytest.approx(fade * FLOOR)
  assert s.why == ("bend" if fade < 1. else "")


def test_a_bend_now_from_the_steering_fades_the_lift(no_pace):
  s, sm = green(), build_sm()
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
  s = green()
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
  s = green()
  run(s, 5, build_sm(should_stop=True), a_model=-1.)
  assert s.status()["stop"] is True and s.status()["why"] == "stop"


def test_the_lead_mpc_is_named():
  s = green()
  run(s, 5, build_sm(lead=(30., 0.)), a_mpc=-0.2)
  assert s.why == "leadMpc"


def test_off_and_invalid():
  s = green()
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
  s = green()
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
  s = green()
  run(s, round((c.EVENT_MAX_S + 1.) / DT), build_sm())
  first = s.last
  assert first["n"].endswith("-1+") and first["onS"] == pytest.approx(c.EVENT_MAX_S, abs=0.4) and s.ev["n"].endswith("-2")
  run(s, round(11. / DT), build_sm(1.5), a_model=-0.5)
  assert s.last["n"].endswith("-2") and s.last["stopT"] is not None


@pytest.mark.parametrize("lift_s", [50., 50.5, 55., 57., 59.9, 60., 65.])
def test_every_closed_event_stays_published_long_enough(lift_s):
  """Second review: a cut just before the watch ends let the next event replace this one before ces_events had read it."""
  s = green()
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
  a = green()
  monkeypatch.setattr(c.time, "monotonic", lambda: 200.)
  b = green()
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
  s = green()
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
  s = green()
  for _ in range(50):
    frame(s, {})
  assert len(logs()) == 1 and logs()[0].levelno >= logging.ERROR and logs()[0].exc_info
  frame(s, build_sm())
  assert s.lift == 0. and "err" in s.status()


def test_a_failing_log_call_does_not_reach_the_planner(monkeypatch):
  def boom(*a, **k):
    raise OSError("log socket gone")
  monkeypatch.setattr(c.cloudlog, "exception", boom)
  s = green()
  for _ in range(3):
    frame(s, {})
  assert s.status() == {"err": s.err} and "KeyError" in s.err and s.err.endswith("(log failed: OSError)")


def test_a_slow_shadow_turns_itself_off(logs, monkeypatch):
  s = green()
  clock = [0.]

  def tick():
    clock[0] += slow[0]
    return clock[0]
  slow = [c.BUDGET_S * 1.1]
  monkeypatch.setattr(c.time, "thread_time", tick)
  for i in range(200):                              # not in a row is fine; a frame is its lift_step and the step before it
    slow[0] = c.BUDGET_S * (0.4 if i % c.BUDGET_FRAMES < 2 else 1.1)
    frame(s, build_sm())
  assert not s.err and not logs()
  for _ in range(c.BUDGET_FRAMES + 1):
    slow[0] = c.BUDGET_S * 1.1
    frame(s, build_sm())
  assert "TimeoutError" in s.status()["err"] and len(logs()) == 1


def test_no_memory_growth():
  s = green()
  on, off = build_sm(), build_sm(1.5, should_stop=True)

  def lap():
    for sm, active in ((on, True), (off, True), (on, False)):
      for _ in range(300):
        frame(s, sm, active, active)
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


def _planner_trace(shadow, on=False, CP=None):
  from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
  from openpilot.selfdrive.controls.lib.tests.stopgo_sim import make_cp
  p = LongitudinalPlanner(CP or make_cp(), init_v=15.)
  p._stopgo_mem, p.ssa.conf.x = None, 1.
  if on is not None:
    p._set_speed_assist_on = lambda: on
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

  def lift_step(self, *a, **k):
    return 0.

  def step(self, *a, **k):
    pass


class _BrokenShadow(SetSpeedShadow):
  def update(self, *a):
    raise RuntimeError("boom")


def test_planner_output_is_bit_identical_with_and_without_the_disabled_assist(logs):
  without = _planner_trace(_NoShadow())[0]
  with_shadow, adds, p = _planner_trace(None)
  assert not p.ssa.err and max(adds) > 0.2 and p.ssa.n > 0, "the shadow never lifted: this test would prove nothing"
  assert with_shadow == without
  broken, _, p = _planner_trace(green(_BrokenShadow), on=True)
  assert "boom" in p.ssa.err and len(logs()) == 1
  assert broken == without


def test_the_planner_hands_over_its_final_values():
  """The caps, the MPC and the sent plan, not some earlier value; Chill is off."""
  from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
  from openpilot.selfdrive.controls.lib.tests.stopgo_sim import make_cp
  p = LongitudinalPlanner(make_cp(), init_v=V_EGO)
  put = []
  p._stopgo_mem = type("Mem", (), {"put": lambda self, k, v: put.append(v)})()
  p.vtsc.cap = lambda sm, v_cruise, v_ego: 25.
  p.ssa.conf.x, p._set_speed_assist_on = 1., lambda: False
  for _ in range(60):
    p.update(build_sm(a_model=0.05))
  assert p.ssa.set_gap == pytest.approx(5.) and p.ssa.a_model == pytest.approx(0.05)
  assert 0. < p.ssa.add == pytest.approx(p.ssa.lift) and p.output_a_target == pytest.approx(0.05)
  p._stopgo_pub_t = -1e9
  p.update(build_sm(a_model=0.05))
  from openpilot.selfdrive.controls.lib.ces_pnw.ces_pnw import STOPGO_TELE_KEYS
  assert set(put[-1]) - {"wouldStart"} == set(STOPGO_TELE_KEYS)
  assert put[-1]["ssa"]["lift"] > 0.3
  p.update(build_sm(a_model=0.05, experimental=False))
  assert p.ssa.lift == 0. and not p.ssa.active
  seen = {}
  p.ssa.lift_step = lambda sm, **kw: seen.update(kw) or 0.
  p.ssa.step = lambda sm, **kw: seen.update(kw)
  p.update(build_sm(experimental=False))
  assert seen["long_active"] and not seen["active"]                    # Chill: openpilot still controls the speed
  off = build_sm()
  off['controlsState'].longControlState = LongCtrlState.off
  p.update(off)
  assert not seen["long_active"] and not seen["active"]


# ---------------------------------------------------------------- ssaactive2pnw: the lift that is really used

def drive(s, n, sm, on=True, **kw):
  """-> the lifts handed to the planner."""
  out = [frame(s, sm, on=on, **kw) for _ in range(n)]
  assert not s.err, s.err
  return np.array(out)


def test_the_lift_is_handed_over_only_when_on_and_the_log_says_so():
  s = green()
  assert not drive(s, 60, build_sm(), on=False).any()
  st = s.status()
  assert st["lift"] > 0.3 and st["add"] > 0.3 and (st["on"], st["app"]) == (False, 0.)
  got = drive(s, 60, build_sm())
  assert got[0] <= c.RISE_JERK * DT + 1e-9 and np.diff(got).max() <= c.RISE_JERK * DT + 1e-9   # not from the logged lift
  st = s.status()
  assert st["on"] and st["app"] == st["lift"] > 0.3 and st["add"] > 0.3
  assert s.ev["app"] and not drive(s, 60, build_sm(), active=False).any()


def test_switched_off_during_a_lift_it_goes_out_at_the_fall_rate_and_back_on_without_a_jump():
  s = green()
  top = drive(s, 200, build_sm())[-1]
  down = drive(s, 10, build_sm(), on=False)
  want = np.maximum(top - c.LIFT_FALL * DT * np.arange(1, 11), 0.)
  assert top > 0.4 and down == pytest.approx(want)
  s = green()
  drive(s, 200, build_sm())
  low = drive(s, 2, build_sm(), on=False)[-1]
  assert drive(s, 1, build_sm())[0] == pytest.approx(low + c.RISE_JERK * DT)


def test_a_stop_request_ends_the_lift_on_that_frame():
  s = green()
  assert drive(s, 200, build_sm())[-1] > 0.4
  assert drive(s, 1, build_sm(should_stop=True))[0] == 0. and s.why == "stop"


def test_an_error_after_the_lift_was_computed_still_gives_zero(monkeypatch):
  s = green()
  drive(s, 200, build_sm())
  clock = iter([0.])
  monkeypatch.setattr(c.time, "thread_time", lambda: next(clock))
  assert s.lift_step(build_sm(), True, True, 30., 0., 0.5) == 0. and "StopIteration" in s.err


def test_an_error_or_a_cpu_overrun_gives_zero_at_once_and_stays_off(monkeypatch, logs):
  s = green()
  drive(s, 200, build_sm())
  monkeypatch.setattr(s, "update", lambda *a: 1 / 0)
  assert frame(s, build_sm(), on=True) == 0. and "ZeroDivisionError" in s.err
  monkeypatch.undo()
  assert not any(frame(s, build_sm(), on=True) for _ in range(20)) and len(logs()) == 1
  s = green()
  drive(s, 200, build_sm())
  clock = iter(np.arange(1e6) * c.BUDGET_S)
  monkeypatch.setattr(c.time, "thread_time", lambda: next(clock))
  got = [frame(s, build_sm(), on=True) for _ in range(c.BUDGET_FRAMES + 5)]
  assert "TimeoutError" in s.err and min(got[:-6]) > 0. and got[-6:] == [0.] * 6


def _set(where, **fields):
  def f(sm, kw):
    obj = sm[where]
    for name, value in fields.items():
      *path, last = name.split("__")
      o = obj
      for p in path:
        o = getattr(o, p)
      setattr(o, last, value)
  return f


def _arg(**new):
  return lambda sm, kw: kw.update(new)


def _flag(what, service):
  def f(sm, kw):
    setattr(sm, what, {**getattr(SM, what), service: False})
  return f


BAD = [math.nan, math.inf, -math.inf]
SOFT = log.SelfdriveState.OpenpilotState
AT_ONCE = {
  **{f"{s_} {w}": (_flag(w, s_), "invalid") for s_ in ("modelV2", "radarState", "carState", "controlsState", "selfdriveState") for w in ("alive", "valid")},
  "model too slow": (_flag("freq_ok", "modelV2"), "invalid"),
  **{f"vEgo {b}": (_set("carState", vEgo=b), "invalid") for b in BAD},
  **{f"{a} {b}": (_arg(**{a: b}), "invalid") for a in ("v_target", "a_model", "a_mpc") for b in BAD},
  **{f"curvature {b}": (_set("controlsState", curvature=b), "invalid") for b in BAD},
  **{f"plan {n} {v}": (_set("modelV2", **{n: v}), "invalid") for n in ("velocity__x", "orientationRate__z") for v in ([], [20.] * 5, [20.] * 32 + [math.nan])},
  **{f"lead {n} {b}": (_set("radarState", leadOne={"present": True, "dRel": 60., "vRel": 0., n: b}), "invalid") for n in ("dRel", "vRel") for b in BAD},
  **{f"probs {n}": (_set("modelV2", **{f"meta__disengagePredictions__{n}": []}), "invalid") for n in ("brakeDisengageProbs", "steerOverrideProbs")},
  "stop request": (_set("modelV2", action__shouldStop=True), "stop"),
  "hard brake predicted": (_set("modelV2", meta__hardBrakePredicted=True), "off"),
  "model brakes": (_arg(a_model=-0.3), None),
  "model plans to slow down": (_set("modelV2", velocity__x=[V_EGO] * 10 + [V_EGO - 4.] * 23), None),
  "lead close and closing": (_set("radarState", leadOne={"present": True, "dRel": 20., "vRel": -6.}), None),
  "not enabled": (_set("selfdriveState", enabled=False), "off"), "not active": (_set("selfdriveState", active=False), "off"),
  "driver steers": (_set("selfdriveState", state=SOFT.overriding), "off"), "hard steering": (_set("carState", steeringDisengage=True), "off"),
  "stock AEB": (_set("carState", stockAeb=True), "off"), "stock FCW": (_set("carState", stockFcw=True), "off"),
  "soft disabling": (_set("selfdriveState", state=SOFT.softDisabling), "off"), "forced slowdown": (_set("controlsState", forceDecel=True), "off"),
  "brake": (_set("carState", brakePressed=True), "off"), "regen": (_set("carState", regenBraking=True), "off"),
  "gas": (_set("carState", gasPressed=True), "off"),
  "Chill, hand-off or longitudinal off": (_arg(active=False), "off"),
}
AT_THE_FALL_RATE = {
  "lane change": _set("modelV2", meta__laneChangeState=log.LaneChangeState.laneChangeStarting), "disabled by the toggle": _arg(on=False),
  "set speed or a cap under the speed": _arg(v_target=V_EGO - 1.), "MPC wants no more speed": _arg(a_mpc=0.),
}


@pytest.mark.parametrize("case", [*AT_ONCE, *AT_THE_FALL_RATE])
def test_whatever_goes_bad_or_changes_in_the_middle_of_a_lift(case):
  s = green()
  top = drive(s, 200, build_sm())[-1]
  sm, kw = build_sm(), {"on": True}
  sm.alive, sm.valid, sm.freq_ok = dict(SM.alive), dict(SM.valid), dict(SM.freq_ok)
  if case in AT_THE_FALL_RATE:
    AT_THE_FALL_RATE[case](sm, kw)
    assert frame(s, sm, **kw) == pytest.approx(max(0., top - c.LIFT_FALL * DT))
    assert not drive(s, 20, sm, **kw)[4:].any()
    return
  change, why = AT_ONCE[case]
  change(sm, kw)
  assert top > 0.4 and frame(s, sm, **kw) == 0. and not s.err, s.err
  assert why is None or s.why == why
  if why == "invalid":
    assert s.conf.x == 0. and s.red and not drive(s, 3, build_sm()).any()        # one bad frame: the ball has to leave red again first
  back = drive(s, 1, build_sm())[0]
  assert back <= c.RISE_JERK * DT + 1e-9, "after any cut it starts again from the model, slowly"


@pytest.mark.parametrize("model", [0.1, 0.3, 0.6, 1.])
def test_the_sum_stays_at_the_floor_when_the_model_speeds_up_itself(model):
  s = green()
  drive(s, 200, build_sm())
  assert s.e2e == pytest.approx(0.5) == s.floor
  for _ in range(5):
    lift = drive(s, 1, build_sm(), a_model=model)[0]
    assert model + lift <= max(0.5, model) + 1e-9


# ---------------------------------------------------------------- the confidence ball

def test_confidence_is_the_value_and_the_colour_of_the_ball_on_the_screen(monkeypatch):
  from openpilot.selfdrive.ui.onroad import confidence_ball as ball
  ui = type("Ui", (), {"status": ball.UIStatus.ENGAGED, "sm": None})()
  monkeypatch.setattr(ball, "ui_state", ui)
  b = ball.ConfidenceBallRenderer()
  b._filter = c.FirstOrderFilter(-0.5, 0.5, DT)   # the ball runs at the screen's rate, ours at the model's
  s = SetSpeedShadow(DT)
  rng = np.random.default_rng(3)
  for i in range(400):
    sm = build_sm(conf=float(rng.uniform(0., 1.)))
    sm['selfdriveState'].enabled = i % 100 > 5
    ui.sm, ui.status = sm, ball.UIStatus.ENGAGED if i % 100 > 5 else ball.UIStatus.DISENGAGED
    b._update_state()
    drive(s, 1, sm)
    assert s.conf.x == pytest.approx(b._filter.x)
  import inspect
  assert f"self._filter.x > {c.CONF_RED}:" in inspect.getsource(ball.ConfidenceBallRenderer._render)


@pytest.mark.parametrize("red_fall", [c.RED_FALL, 1.])
def test_amber_lifts_as_green_and_red_ends_it(monkeypatch, red_fall):
  """Owner 2026-12-26."""
  monkeypatch.setattr(c, "RED_FALL", red_fall)
  s = green()
  top = drive(s, 200, build_sm())[-1]
  s.conf.x = 0.21
  assert top > 0.4 and drive(s, 50, build_sm(conf=0.21)) == pytest.approx(top) and s.status()["why"] == ""
  s.conf.x = 0.2
  assert drive(s, 10, build_sm(conf=0.2)) == pytest.approx(np.maximum(top - red_fall * DT * np.arange(1, 11), 0.))
  assert s.status()["why"] == "confidence" and s.status()["conf"] == 0.2


@pytest.mark.parametrize("red_fall", [c.RED_FALL, 1.])
@pytest.mark.parametrize("models", [[.15] * 15, [.07 * i for i in range(1, 6)] + [.35] * 10])
def test_in_red_the_sum_falls_also_when_the_model_speeds_up(monkeypatch, red_fall, models):
  """Neon round 2: at the red rate from the last sum, and never under the model. Where the model itself is higher, the sum is the model's alone."""
  monkeypatch.setattr(c, "RED_FALL", red_fall)
  s = green()
  want = drive(s, 200, build_sm())[-1]
  s.conf.x = 0.1
  for a_model in models:
    want = max(a_model, want - red_fall * DT)
    lift = drive(s, 1, build_sm(conf=0.1), a_model=a_model)[0]
    assert a_model + lift == pytest.approx(want)
  assert lift == 0.


@pytest.mark.parametrize("red_fall", [c.RED_FALL, 1.])
def test_a_value_that_wanders_around_red_does_not_pump_the_lift(monkeypatch, red_fall):
  monkeypatch.setattr(c, "RED_FALL", red_fall)
  s = green()
  top = drive(s, 200, build_sm())[-1]
  got = []
  for i in range(400):   # 1 s under the limit, 1 s over it
    s.conf.x = conf = 0.19 if i // 20 % 2 == 0 else 0.245
    got += drive(s, 1, build_sm(conf=conf)).tolist()
  assert got[0] > 0. and not any(got[math.ceil(top / (red_fall * DT)):]), "it ends once and stays out"
  s.conf.x = 0.26
  assert drive(s, 5, build_sm(conf=0.26)) == pytest.approx(c.RISE_JERK * DT * np.arange(1, 6)), "still amber: it rises from the model, slowly"


def no_lift(s, way, n, conf, big=None):
  """n frames in which the assist rests for another reason, with the ball moving on."""
  for _ in range(n):
    sm, kw = build_sm(conf=conf) if big is None else big_sm(big, conf, conf), {}
    if way == "chill":
      kw["active"] = False
    elif way == "gas":
      sm['carState'].gasPressed = True
    elif way == "brake":
      sm['carState'].brakePressed = True
    elif way == "override":
      sm['selfdriveState'].state = log.SelfdriveState.OpenpilotState.overriding
    else:
      sm['selfdriveState'].enabled = False
    assert drive(s, 1, sm, **kw)[0] == 0.


WAYS = pytest.mark.parametrize("way", ["chill", "gas", "brake", "override"])


@WAYS
def test_red_goes_on_after_a_bad_frame_while_the_assist_rests(way):
  """Neon 1.1"""
  s = green()
  drive(s, 200, build_sm())
  assert drive(s, 1, build_sm(conf=math.nan))[0] == 0. and s.red
  no_lift(s, way, 3, 1.)
  assert not drive(s, 5, build_sm(conf=.24)).any() and c.CONF_RED < s.conf.x < c.CONF_RED_END and s.why == "confidence"


@WAYS
def test_a_disengagement_is_red_until_the_ball_is_out_of_it_again(way):
  """Neon 1.2"""
  s = green()
  drive(s, 200, build_sm())
  no_lift(s, "disengaged", 60, 1.)
  assert s.red
  no_lift(s, way, 22, .35)
  assert not drive(s, 5, build_sm(conf=.24)).any() and c.CONF_RED < s.conf.x < c.CONF_RED_END and s.why == "confidence"


@WAYS
@pytest.mark.parametrize("hand_over", [False, True])
def test_red_while_the_assist_rests_is_not_forgotten(way, hand_over):
  """Neon 1.3: from the ball alone, or because the other model takes over."""
  s = green()
  drive(s, 200, big_sm())
  no_lift(s, way, 1 if hand_over else 40, .05, big=not hand_over)
  s.conf.x = .22
  assert not drive(s, 5, big_sm(not hand_over, .22, .22)).any() and s.why == "confidence"


@WAYS
def test_green_while_the_assist_rests_ends_red(way):
  """Neon 1.4: the other way round."""
  s = SetSpeedShadow(DT)
  drive(s, 1, build_sm(conf=0.))
  assert s.red
  no_lift(s, way, 60, .95)
  s.conf.x = .24
  assert drive(s, 5, build_sm(conf=.24))[1:].all() and s.why == "", "the first frame after a rest is always the model's own"


@pytest.mark.parametrize("sm_kw, kw, step", [
  ({}, {"a_model": -0.3}, 1.), ({"plan_v": 15.}, {}, 1.), ({"lead": (20., -6.)}, {}, 1.), ({"should_stop": True}, {}, 1.),
  ({"lane_change": True}, {}, c.LIFT_FALL * DT), ({}, {"a_mpc": 0.}, c.LIFT_FALL * DT), ({}, {"on": False}, c.LIFT_FALL * DT)])
@pytest.mark.parametrize("conf", [0.3, 0.1])
def test_every_other_reason_keeps_its_fast_end_in_amber_and_red(monkeypatch, sm_kw, kw, step, conf):
  monkeypatch.setattr(c, "RED_FALL", 1.)   # slower than all of them
  s = green()
  top = drive(s, 200, build_sm())[-1]
  s.conf.x = conf
  assert drive(s, 1, build_sm(conf=conf, **sm_kw), **kw)[0] == pytest.approx(max(0., top - step))


@pytest.mark.parametrize("field", ["brakeDisengageProbs", "steerOverrideProbs"])
@pytest.mark.parametrize("probs", [[], [math.nan] * 5, [0., 0., math.nan, 0., 0.], [0., math.inf], [2.] * 5, [0., -5.]])
def test_unknown_confidence_is_an_invalid_input(probs, field):
  sm = build_sm()
  setattr(sm['modelV2'].meta.disengagePredictions, field, probs)
  assert c.model_confidence(sm['modelV2'].meta.disengagePredictions) is None
  s = green()
  assert drive(s, 200, build_sm())[-1] > 0.4
  assert drive(s, 1, sm)[0] == 0. and s.why == "invalid" and s.conf.x == 0. and s.red
  assert not drive(s, 3, build_sm()).any()                             # one bad frame: the ball has to leave red again first


# ---------------------------------------------------------------- jlball2pnw: the big model drives

def big_sm(big=True, big_conf=1., small_conf=1., frame_id=7, sent_for=7, valid=True, cut=math.nan, whole=None, **kw):
  """whole: modelV2 is the big model's (bigdrive3pnw), also in a start by the small one, where `big` is False."""
  whole = big if whole is None else whole
  known = big_conf is not None and 0. <= big_conf <= 1.   # else only the message says so
  sm = build_sm(conf=big_conf if whole and known else small_conf, **kw)
  sm['modelV2'].frameId, sm['modelV2'].big = frame_id, whole
  s = messaging.new_message(c.SOURCE).customReserved6
  s.frameId, s.big, s.cutSmall = sent_for, big, cut
  if big_conf is not None:
    s.confidence = big_conf
  if whole:
    s.smallConfidence = small_conf
  sm[c.SOURCE] = s
  sm.seen, sm.valid = SM.seen | {c.SOURCE: True}, SM.valid | {c.SOURCE: valid}
  return sm


def said(monkeypatch):
  lines = []
  monkeypatch.setattr(c.cloudlog, "warning", lines.append)
  return lines


@pytest.mark.parametrize("big, big_conf, small_conf, lifts", [(True, 1., 0., True), (True, 0., 1., False), (False, 1., 0., False), (False, 0., 1., True),
                                                              (True, .3, 0., True), (True, .2, 1., False), (False, 0., .3, True), (False, 1., .2, False)])
@pytest.mark.parametrize("start", [False, True])
def test_the_confidence_is_that_of_the_model_that_sets_the_speed(monkeypatch, big, big_conf, small_conf, lifts, start):
  """start: by the small model, in the big one's modelV2."""
  lines, s = said(monkeypatch), SetSpeedShadow(DT)
  got = drive(s, 200, big_sm(big, big_conf, small_conf, whole=big or start))
  assert bool(got[-1] > 0.4) is lifts and got.any() == lifts and s.status()["src"] == ("big" if big else "small") and lines == []


@pytest.mark.parametrize("cut, small_conf, a_model, lifts", [(.0, 1., .3, True), (-.35, 1., -.05, False), (.0, .1, .3, False), (math.nan, .1, -.05, True)])
def test_an_acceleration_cut_at_the_rail_gets_no_lift_that_the_small_model_would_not(cut, small_conf, a_model, lifts):
  """jlmerge2pnw. Neon, Carbon: the small one slows with -0.35, the big one is cut to -0.05, and the lift made +0.59 of it."""
  s = SetSpeedShadow(DT)
  assert bool(drive(s, 200, big_sm(True, 1., small_conf, cut=cut), a_model=a_model)[-1] > .1) is lifts
  if not lifts:
    s = SetSpeedShadow(DT)
    top = drive(s, 200, big_sm(), a_model=0.)[-1]
    assert top > .1 and not drive(s, 1 if cut < 0 else 10, big_sm(True, 1., small_conf, cut=cut), a_model=a_model)[-1], "one that is there ends"


@pytest.mark.parametrize("sent_for, cut", [(6, math.nan), (8, .4), (7, .4), (7, math.nan)])
@pytest.mark.parametrize("a_model", [-1., -.5])
def test_a_cut_value_never_hides_that_the_plan_brakes(sent_for, cut, a_model):
  """Neon jl3, 1: +0.4 of the frame before made +0.71 of -1.0 in a frame without its message."""
  s, kw = SetSpeedShadow(DT), {"a_mpc": 1.4, "v_target": 30.}
  drive(s, 100, big_sm(True, .9, .9, v_ego=20.), a_model=.4, **kw)
  assert s.e2e > .7
  drive(s, 1, big_sm(True, .9, .9, cut=.4, v_ego=20.), a_model=.7, **kw)
  assert not drive(s, 3, big_sm(True, .9, .9, sent_for=sent_for, cut=cut, v_ego=20.), a_model=a_model, **kw).any()


def test_the_cut_value_is_of_this_frame_and_of_the_big_model():
  s = SetSpeedShadow(DT)
  for sm, want in ((big_sm(cut=.4), .4), (big_sm(cut=.4, sent_for=6), math.nan), (big_sm(cut=.4), .4), (big_sm(False, cut=.4), math.nan),
                   (big_sm(cut=.4), .4), (big_sm(cut=.4, brake=True), math.nan)):
    drive(s, 1, sm)
    assert s.cut_small == pytest.approx(want, nan_ok=True)


def test_red_of_the_small_model_counts_at_once_when_a_cut_begins():
  """Neon jl3, 3: it took 17 frames through the filter."""
  s = SetSpeedShadow(DT)
  assert drive(s, 200, big_sm(True, 1., 0.))[-1] > .1 and not s.red
  drive(s, 1, big_sm(True, 1., 0., cut=0.), a_model=.3)
  assert s.red and s.conf.x == 0.


@pytest.mark.parametrize("bad", [{"big_conf": None}, {"big_conf": math.inf}, {"big_conf": 1.5}, {"big_conf": -.1}, {"valid": False}])
def test_no_known_confidence_of_the_big_model_is_no_lift_and_logged_once(monkeypatch, bad):
  lines, s = said(monkeypatch), green()
  top = drive(s, 200, big_sm())[-1]
  assert top > 0.4 and not drive(s, 50, big_sm(**bad)).any() and s.why == "invalid" and s.conf.x == 0. and s.red
  assert len(lines) == 1 and "unknown" in lines[0] and s.status()["src"] == "unknown"
  back = drive(s, 200, big_sm())
  assert not back[:3].any() and back[3] > 0. and back[-1] == pytest.approx(top) and len(lines) == 2, "the ball has to leave red again first"


@pytest.mark.parametrize("big", [True, False])
@pytest.mark.parametrize("missing", [1, 3, 4])
@pytest.mark.parametrize("sent_for", [6, 8])
def test_up_to_3_frames_without_the_message_do_not_end_a_lift(monkeypatch, big, missing, sent_for):
  lines, s, never = said(monkeypatch), green(), green()
  values = {"big": big, "big_conf": .9, "small_conf": .9}
  drive(s, 200, big_sm(**values))
  drive(never, 200, big_sm(**values))
  got, want = drive(s, missing, big_sm(sent_for=sent_for, **values)), drive(never, missing, big_sm(**values))
  assert got[:3].tolist() == want[:3].tolist() and got[0] > 0.4 and s.status()["miss"] == missing
  if missing <= 3:
    assert drive(s, 5, big_sm(**values)).tolist() == drive(never, 5, big_sm(**values)).tolist() and lines == []
    drive(s, 3, big_sm(sent_for=sent_for, **values))
    assert s.lift > 0.4, "in a row"
    return
  assert got[3] == 0. and s.why == "invalid" and s.status()["src"] == "unknown" and len(lines) == 1
  assert not drive(s, 50, big_sm(sent_for=sent_for, **values)).any() and len(lines) == 1


@pytest.mark.parametrize("was_big", [True, False])
@pytest.mark.parametrize("says_big", [True, False])
@pytest.mark.parametrize("sent_for", [6, 8])
@pytest.mark.parametrize("small, last, new", [(.1, .9, .9), (.9, .1, .9), (.9, .9, .1), (.9, .9, .9)])
def test_without_the_message_of_the_frame_the_lowest_value_counts(was_big, says_big, sent_for, small, last, new):
  """Neon 1 and Carbon 1: nobody knows then who drives. Both ways to be off, both models, before and in the message."""
  s = green()
  drive(s, 200, big_sm(was_big, last, small))
  s.conf.x = 1.   # what the other model left in the filter
  drive(s, 1, big_sm(says_big, new, small, sent_for=sent_for))
  assert s.conf.x == pytest.approx(min(small, last, new)) and s.source == ("big" if was_big else "small")


@pytest.mark.parametrize("was_big, last, says_big, new, lifts", [
  (True, .9, True, None, False), (True, .9, False, None, False), (True, .9, True, 1.5, False), (False, None, True, .9, False),
  (False, .9, True, None, False), (False, .9, False, 1.5, False),
  (False, None, False, None, True)])   # the big model has never answered: a missed frame is no reason to end the small model's lift
def test_without_the_message_of_the_frame_a_bad_value_is_no_lift(was_big, last, says_big, new, lifts):
  s = green()
  assert drive(s, 200, big_sm(was_big, last, .9))[-1] > 0.4
  assert bool(drive(s, 1, big_sm(says_big, new, .9, sent_for=8))[0] > 0.4) is lifts and (s.source == "unknown") is not lifts


@pytest.mark.parametrize("bad", c.INPUTS)
def test_a_bad_input_is_no_missed_message(monkeypatch, bad):
  """modeld sends its last modelV2 again, invalid and with the old number, while customReserved6 goes on."""
  lines, s = said(monkeypatch), green()
  drive(s, 200, big_sm())
  for i in range(20):
    sm = big_sm(big=False, sent_for=8 + i)
    sm.valid = sm.valid | {bad: False}
    assert drive(s, 1, sm)[0] == 0. and s.why == "invalid"
  assert s.status()["miss"] == 0 and lines == [] and s.conf.x == 0.


def test_not_known_never_lifts_the_filter():
  """Carbon 4: from its place while openpilot is off, -0.5, a bad frame made it 0, so the lift came sooner."""
  s = SetSpeedShadow(DT)
  drive(s, 1, big_sm(big_conf=None))
  assert s.conf.x == c.CONF_OFF
  s.conf.x = .9
  drive(s, 1, big_sm(big_conf=None))
  assert s.conf.x == 0.


@pytest.mark.parametrize("to_big", [True, False])
@pytest.mark.parametrize("before, after", [(1., .3), (.3, 1.), (1., 1.)])
def test_a_change_of_the_model_starts_from_the_lower_value(to_big, before, after):
  s = SetSpeedShadow(DT)
  one, two = {"big_conf": before, "small_conf": after}, {"big_conf": before, "small_conf": after}
  if to_big:
    one, two = ({"big_conf": after, "small_conf": before} for _ in range(2))
  drive(s, 400, big_sm(not to_big, **one))
  assert s.conf.x == pytest.approx(before, abs=1e-3)
  x = s.conf.x
  drive(s, 1, big_sm(to_big, **two))
  want = c.FirstOrderFilter(min(x, after), c.CONF_TAU, DT)
  assert s.conf.x == pytest.approx(want.update(after))


@pytest.mark.parametrize("change", [_set("modelV2", meta__hardBrakePredicted=True), _set("modelV2", action__shouldStop=True), _arg(a_model=-0.3),
                                    _set("modelV2", velocity__x=[V_EGO] * 10 + [V_EGO - 4.] * 23),
                                    _set("modelV2", meta__disengagePredictions__brakeDisengageProbs=[]),
                                    _set("radarState", leadOne={"present": True, "dRel": 20., "vRel": -6.})])
def test_the_other_brakes_also_the_small_models_still_hold_the_lift(change):
  s, kw = green(), {"on": True}
  assert drive(s, 200, big_sm())[-1] > 0.4
  sm = big_sm()
  change(sm, kw)
  assert frame(s, sm, **kw) == 0. and not s.err


def test_without_jetlink_every_number_is_as_before(monkeypatch):
  """Against the line that was there: conf = model_confidence(). A drive with everything that changes the lift, bit for bit."""
  class Before(SetSpeedShadow):
    def _confidence(self, sm, md):
      return c.model_confidence(md.meta.disengagePredictions)
  lines, now, before = said(monkeypatch), SetSpeedShadow(DT), Before(DT)
  before.salt = now.salt   # the clock at the start, it names the events
  rng, lifted = np.random.default_rng(5), 0
  v, conf = 20., .9
  for i in range(3000):
    v, conf = v + float(rng.normal(0, .02)), float(np.clip(conf + rng.normal(0, .05), 0, 1))
    sm = build_sm(v_ego=v, conf=math.nan if i % 700 == 699 else conf, lane_change=i % 900 > 850, brake=i % 1000 > 980,
                  lead=(60., -1.) if i % 400 > 300 else None)
    a = float(rng.normal(.05, .1))
    got = [frame(s, sm, a_model=a, on=True) for s in (now, before)]
    assert got[0] == got[1] and now.conf.x == before.conf.x and now.status() == before.status()
    lifted += got[0] > 0
  assert lifted > 500 and not now.err and lines == []


def test_plannerd_never_waits_for_the_source_nor_fails_without_it(monkeypatch):
  """The SubMaster as plannerd makes it: nothing of customReserved6 counts, and only modelV2 wakes it."""
  from openpilot.selfdrive.controls import plannerd
  made = []

  class Stop(Exception):
    pass

  def sub_master(*a, **kw):
    made.append(messaging.SubMaster(*a, **kw))
    raise Stop
  monkeypatch.setattr(plannerd, "messaging", type("M", (), {"SubMaster": staticmethod(sub_master), "PubMaster": lambda s: None,
                                                            "log_from_bytes": staticmethod(lambda *a: _truck())}))
  monkeypatch.setattr(plannerd, "config_realtime_process", lambda *a: None)
  monkeypatch.setattr(plannerd, "Params", lambda: type("P", (), {"get": lambda self, *a, **kw: b""})())
  with pytest.raises(Stop):
    plannerd.main()
  [sm] = made
  assert c.SOURCE in sm.services and c.SOURCE in sm.non_polled_services
  msgs = []
  for k in sm.services:
    if k != c.SOURCE:
      m = messaging.new_message(k)
      m.valid = True
      msgs.append(m.as_reader())
  sm.freq_ok = dict.fromkeys(sm.services, True)
  sm.update_msgs(100., msgs)
  assert not sm.alive[c.SOURCE] and not sm.valid[c.SOURCE] and not sm.seen[c.SOURCE] and sm.all_alive() and sm.all_valid()
  assert not sm._check_avg_freq(c.SOURCE)


def test_a_missing_source_leaves_the_plan_valid():
  p = _planner()
  p._params = _Params()
  for bad in ({}, {"sent_for": 6}, {"big_conf": None}):
    p.update(big_sm(**bad))
    assert not p.ssa.err


# ---------------------------------------------------------------- toggle and car

def _planner(CP=None):
  from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
  from openpilot.selfdrive.controls.lib.tests.stopgo_sim import make_cp
  p = LongitudinalPlanner(CP or make_cp(), init_v=V_EGO)
  p._stopgo_mem, p.ssa.conf.x = None, 1.
  return p


def _truck():
  from opendbc.car.ford.interface import CarInterface
  CP = CarInterface.get_non_essential_params("FORD_F_150_LIGHTNING_MK1")
  CP.openpilotLongitudinalControl = True
  return CP


class _Params:
  value: object = False

  def get(self, key):
    assert key == "DisableSetSpeedAssist"
    if isinstance(self.value, Exception):
      raise self.value
    return self.value


def test_toggle_is_read_live_and_unreadable_means_no_lift(logs, monkeypatch):
  import openpilot.selfdrive.controls.lib.longitudinal_planner as lp
  now = [100.]
  monkeypatch.setattr(lp.time, "monotonic", lambda: now[0])
  said = []
  monkeypatch.setattr(lp.cloudlog, "exception", lambda m, *a, **k: said.append(m))
  p = _planner()
  p._params = _Params()

  def read(v):
    p._params.value = v
    now[0] += 1.1
    return p._set_speed_assist_on()
  assert read(None) is False and read(OSError("x")) is False and len(said) == 1   # never read: no lift, logged
  assert read(False) is True and read(OSError("x")) is False and read(False) is True and read(None) is False           # default 0 = it runs; a failure keeps it
  assert read(True) is False and read(None) is False and read(False) is True
  assert read(False) is True
  now[0] += 60.
  assert read(OSError("x")) is False and len(said) == 2               # logged again after a minute, not every second


def test_default_param_value_means_on():
  from openpilot.common.params import Params
  assert Params().get("DisableSetSpeedAssist", return_default=True) is False


def test_stock_acc_changes_nothing_with_the_toggle_at_its_default():
  CP = _truck()
  CP.openpilotLongitudinalControl = False
  p = _planner(CP)
  p._params = _Params()
  assert p._set_speed_assist_on() is False
  without, with_it = _planner_trace(_NoShadow(), CP=CP)[0], _planner_trace(None, on=None, CP=CP)
  assert with_it[0] == without and not any(with_it[1])


@pytest.mark.parametrize("truck", [False, True])
def test_the_plan_is_lifted_but_never_over_the_mpc_or_the_ceiling(truck):
  p = _planner(_truck() if truck else None)
  p._params = _Params()
  for _ in range(150):
    p.update(build_sm(a_model=0.05))
  assert p.ssa.applied > 0.3 and p.output_a_target == pytest.approx(0.05 + p.ssa.applied)
  assert p.ssa.add == pytest.approx(p.ssa.applied)
  p.vtsc.cap = lambda sm, v_cruise, v_ego: 15.                          # a cap under the speed: the MPC brakes, the lift is gone
  for _ in range(100):
    p.update(build_sm(a_model=0.05))
  assert p.output_a_target < -0.2 and p.ssa.applied == 0.


def test_chill_to_experimental_never_steps_up():
  """The step down to the model is stock; the lift then starts at the model's value and rises slowly."""
  p = _planner()
  p._set_speed_assist_on = lambda: True
  for _ in range(100):
    p.update(build_sm(experimental=False))
  chill, plan = p.output_a_target, []
  for _ in range(40):
    p.update(build_sm())
    plan.append(p.output_a_target)
  assert chill > 0.4 and plan[0] <= 0.011 and np.diff(plan).max() <= c.RISE_JERK * DT + 1e-6
  p.update(build_sm(experimental=False))
  assert p.ssa.applied == 0. and p.output_a_target >= plan[-1]


# ---------------------------------------------------------------- closed loop

def test_closed_loop_clear_road_reaches_the_set_speed_gently():
  from openpilot.selfdrive.controls.lib.tests.setspeed_sim import simulate
  o, _ = simulate(True, 18., 21., T=30.)
  assert 20.9 < o[-1, 1] < 21.05 and o[:, 1].max() < 21.05 and o[:, 4].max() < 0.6
  assert abs(np.diff(o[:, 3])).max() <= c.LIFT_FALL * DT


def test_closed_loop_the_lift_does_not_delay_the_braking():
  """A stop 7 s away in the middle of a lift, against the same car at the same speed without the assist."""
  from openpilot.selfdrive.controls.lib.tests.setspeed_sim import simulate
  a, line = simulate(True, 18., 23., T=40., stop_t=5.)
  v = float(a[100, 1])
  b, line_b = simulate(False, v, v, T=40., stop_t=5.)
  to_brake = [np.where(o[100:, 3] <= -1.)[0][0] for o in (a, b)]
  assert v > 19. and to_brake[0] - to_brake[1] <= 1 and a[100:, 3].min() > b[100:, 3].min() - 0.15
  assert a[-1, 2] - line < 0.5 and b[-1, 2] - line_b < 0.5


def test_an_unreadable_param_file_is_not_the_default(tmp_path, monkeypatch):
  """The real binding: an empty or missing file gives None from get(), but False = "run it" from get_bool()."""
  from openpilot.common.params import Params
  real = Params(str(tmp_path))
  p = _planner()
  p._params = real
  assert real.get_bool("DisableSetSpeedAssist") is False and p._set_speed_assist_on() is False
  real.put_bool("DisableSetSpeedAssist", False, block=True)
  p._ssa_read_t = -1e9
  assert p._set_speed_assist_on() is True


def test_the_real_submaster_is_fine_at_20_hz_and_notices_a_slow_model():
  """freq_ok must not be False in normal driving, and must be there under that name."""
  s = green()
  sm = messaging.SubMaster(['carState', 'controlsState', 'radarState', 'modelV2', 'selfdriveState', c.SOURCE], poll='modelV2')
  t, lifts = 100., []

  def go(dt, n):
    nonlocal t
    for _ in range(n):
      t += dt
      src, msgs = build_sm(), []
      for k in sm.services:
        if k == c.SOURCE:   # never sent: Jetlink is off
          continue
        m = messaging.new_message(k)
        setattr(m, k, src[k])
        m.valid = True
        msgs.append(m.as_reader())
      sm.update_msgs(t, msgs)
      lifts.append(frame(s, sm, on=True))
      assert not s.err, s.err
  rng = np.random.default_rng(0)
  for _ in range(200):
    go(float(rng.uniform(0.035, 0.065)), 1)
  assert lifts[0] == 0. and min(lifts[30:]) > 0. and lifts[-1] > 0.4    # the first message has no rate yet
  go(0.3, 12)                                                          # its 10 s average needs ten slow frames to notice
  assert lifts[-1] == 0. and s.why == "invalid"
