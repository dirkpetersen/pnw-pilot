"""stopnear2pnw: the last metres behind a standing car. The numbers are written out here on purpose, not taken from the module."""
import collections
import json
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.cereal import custom, messaging
from opendbc.car.ford.carcontroller import apply_creep_compensation
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.controls.lib import longitudinal_planner as lp, stopnear_pnw as sn
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc
from openpilot.selfdrive.controls.lib.longitudinal_planner import START_RAMP
from openpilot.selfdrive.controls.lib.stopnear_pnw import NearCar, StopNear
from openpilot.selfdrive.controls.lib.tests.stopgo_sim import make_cp as tesla_cp
from openpilot.selfdrive.controls.lib.tests.test_fordgap_pnw import DT, Mem, lightning_cp
from openpilot.selfdrive.test.longitudinal_maneuvers.plant import Plant


def lead(d=8., v=0., y=0., p=1., present=True):
  return NS(present=present, dRel=d, vLead=v, yRel=y, modelProb=p)


NEARER = {1: 3.58, 2: 2.97, 3: 2.36, 4: 1.75}   # m
GOOD = dict(active=True, gap=1, v_ego=1.5, lead=lead(), lead2=lead(0., present=False), ford=8.8, danger=False, path_y=0., ends=[3.], a_model=-0.9)


def step(s, **k):
  return s.step(**(GOOD | k))


def on(**k):
  s = StopNear(DT)
  assert [step(s, **k) for _ in range(20)] == [False] * 9 + [True] * 11
  return s


# ---------------------------------------------------------------- when

BAD = [
  ("noLead", dict(lead=lead(present=False))), ("notSure", dict(lead=lead(p=.89))), ("notSure", dict(lead=lead(20.1), ford=21., ends=[15.])),
  ("notSure", dict(lead=lead(-1.), ford=1.)), ("leadMoves", dict(lead=lead(v=1.81))), ("leadMoves", dict(v_ego=.3, lead=lead(v=.61))),
  ("leadMoves", dict(lead=lead(v=-.31))),
  ("side", dict(lead=lead(y=.75))), ("side", dict(lead=lead(y=-.75))), ("side", dict(path_y=.75)), ("side", dict(lead=lead(y=.5), path_y=.5)),
  ("nearerCar", dict(ford=7.2)), ("nearerCar", dict(lead2=lead(7.6))), ("leadMoves", dict(lead2=lead(v=-.31))),
  ("notFinite", dict(ford=math.inf)), ("notFinite", dict(ford=-math.inf)), ("notFinite", dict(lead2=lead(v=math.nan))),
  ("near", dict(lead=lead(2.7), ford=2.1, ends=[1.])), ("near", dict(lead=lead(2.1), ford=2.9, ends=[.1])),
  ("noFordMsg", dict(ford=None)),
  ("path", dict(ends=[.9])), ("path", dict(ends=[8.6])), ("path", dict(ends=[3., .9])), ("path", dict(ends=[3., 8.6])),
  *(("notFinite", k) for x in (math.nan, math.inf) for k in (
    dict(ends=[x]), dict(ends=[3., x]), dict(path_y=x), dict(a_model=x), dict(lead=lead(x)), dict(lead=lead(v=x)), dict(lead=lead(y=x)), dict(lead2=lead(x)))),
  ("off", dict(active=False)), ("speed", dict(v_ego=4.51)), ("speed", dict(v_ego=.29)), ("speed", dict(v_ego=math.nan)),
  ("setting", dict(gap=5)), ("setting", dict(gap=None)), ("setting", dict(gap=True)), ("setting", dict(gap=1.)),
  ("danger", dict(danger=True)), ("modelBrakes", dict(a_model=-2.01))]


@pytest.mark.parametrize("why, k", BAD)
def test_all_of_this_must_be_true(why, k):
  s = StopNear(DT)
  assert not any(step(s, **k) for _ in range(40)) and s.why == why and s.nearer == 0. and s.sure_s == 0.   # nothing is charged
  if k not in (dict(ends=[.9]), dict(ends=[3., .9])):
    s = on()
    if why == "near":   # not at once: see test_too_near_has_no_step
      s.d, s.nearer = k["lead"].dRel, 0.   # else it is a jump
    if why == "path":   # not at once: see test_a_short_jump_of_the_path_end_ends_nothing
      assert all(step(s, **k) for _ in range(5))
    assert not step(s, **k) and s.why == why, "at once"


def test_the_recorded_wish_is_not_too_hard():
  assert step(on(a_model=-1.2), a_model=-1.24)


def test_while_it_runs_the_path_may_be_shorter_but_not_stay_at_a_line():
  s = on()
  assert step(s, ends=[.1]) and step(s, lead=lead(8.5), ford=9.3, ends=[.1])
  assert [step(s, lead=lead(9.), ford=9.8, ends=[.1]) for _ in range(6)] == [True] * 5 + [False]


def test_a_short_jump_of_the_path_end_ends_nothing():
  s = on()
  assert all(step(s, ends=[3. if i % 6 == 5 else 30.]) for i in range(60)) and not any(step(StopNear(DT), ends=[30.]) for _ in range(40))


def rolling(v_lead=1., v_ego=1.5, d=8., end=3., n=10, a_model=-.9):
  """on behind a car that rolls, n ticks of the two on the road. -> the near stop, and the plan without its limit of the change"""
  s = StopNear(DT)
  for i in range(9 + n):
    x = (v_ego - v_lead) * DT * i
    step(s, v_ego=v_ego, lead=lead(d - x, v_lead), ford=d + .8 - x, ends=[end - v_ego * DT * i if a_model < -.3 else end], a_model=a_model)
  assert s.on
  return s, settled(s, v_ego, lead(d - x, v_lead))


def settled(s, v_ego, car):
  a = -.5
  for _ in range(40):
    s.room, s.creep_i = math.nan, 0.
    a = s.accel(v_ego, car, 1, a)
  return a


def test_a_car_that_rolls_gets_the_room_it_needs_to_stop():
  s = on()   # 0.9 m to go, and 0.7 or 1.4 m more
  a, b, c = (settled(s, 1.5, lead(3.3, v)) for v in (.5, 1.2, 1.7))
  assert a < b - .3 and b < c - .1


def test_behind_a_car_that_rolls_on_the_truck_stops_where_the_model_wants_to():
  """it can roll over the line of a red light"""
  s, a = rolling(1., n=10, end=2.7)
  assert s.moved == pytest.approx(.9) and s.end == pytest.approx(2.7 - 1.5 * DT * 18)
  t, b = rolling(1., n=26, end=2.7)
  assert t.moved == pytest.approx(1.7) and t.end == pytest.approx(2.7 - 1.5 * DT * 34) and b < a - .3
  t, c = rolling(1., n=50, end=2.7)
  assert t.end < -1.5 and c == pytest.approx(b), "no jab when the place is already behind the truck"
  step(t, active=False)
  assert math.isnan(t.end) and t.moved == 0.


def test_the_end_of_the_path_that_counts():
  s = on(lead=lead(v=1.))
  end = s.end
  assert step(s, lead=lead(v=1.), ends=[6.]) and s.end == pytest.approx(end - .5 * DT), "no faster than the car ahead"
  assert step(s, lead=lead(v=1.), ends=[1.5]) and s.end == pytest.approx(end - 7. * DT), "no jump"
  s.end = end = 2.3
  assert step(s, lead=lead(v=1.), ends=[2.45]) and s.end == pytest.approx(end - 1.5 * DT), "2.45 m is only the roll"


def test_a_standing_car_that_is_read_as_rolling_is_no_light():
  s = on()   # recorded: 0.6 m/s
  s.end, s.moved = 0., .9
  assert settled(s, 1.5, lead(6., .6)) > -.2


def follows(v_lead, lag=0.):
  """a model that brakes softly, its path ends 5 m before the car, as recorded"""
  def spoil(sm, t):
    m, l = sm['modelV2'], sm['radarState'].leadOne
    m.position.x = np.linspace(0., max(l.dRel - 3.5, .5), 33).tolist()
    m.action.desiredAcceleration = -.7
    if lag:
      l.vLead = sm['radarState'].leadTwo.vLead = float(v_lead(t - lag))
    return sm
  return spoil


@pytest.mark.parametrize("v, brakes, at", [(2.2, .5, 1.), (1.2, 1., 2.5), (3., 6., 1.5)])
@pytest.mark.parametrize("lag", [0., .4])
def test_a_car_that_rolls_and_stops(v, brakes, at, lag):
  """the first is the stop of 2026-12-28 11:14 PT. lag: s, of the camera's speed of the car"""
  v_lead = lambda t: max(0., v - max(0., t - at) * brakes)  # noqa: E731
  o = drive(4., 14., secs=22., v_lead=v_lead, spoil=follows(v_lead, lag))
  k = int(np.argmax(o[:, 2] == 0.))
  assert o[k, 2] == 0. and 2.3 <= o[k, 1] <= 2.6 and o[:, 1].min() >= 2.3 and not o[:, 5].any() and o[:k, 4].min() > -1.6
  assert o[(o[:, 0] > .6) & (o[:, 2] > .35), 7].all(), "no hand-back to the model on the way"
  assert (o[:k, 2] < 1.2).sum() * DT <= 2. and (o[:k, 2] < 3.).sum() * DT <= 7.5, "no crawl"


@pytest.mark.parametrize("v, brakes, stands, goes", [(1.2, .6, 3.2, 1.2), (2.2, .5, 6., 1.2), (1.2, 1., 4., 2.)])
def test_a_car_that_stops_and_starts_again_gives_no_jab(v, brakes, stands, goes):
  v_lead = lambda t: max(0., v - max(0., t - 1.2) * brakes) if t < stands + 1.4 else goes * (t - stands - 1.4)  # noqa: E731
  o = drive(4., 14., secs=12., v_lead=v_lead, spoil=follows(v_lead))
  assert o[:, 3].min() > -1. and (o[10:, 3] - o[:-10, 3]).min() > -.6 and o[:, 1].min() > 2.3


@pytest.mark.parametrize("v, d, brakes", [(3., 8., 6.), (4., 6., 6.), (2., 7., 8.)])
def test_a_near_car_that_brakes_hard_is_not_hit_with_a_late_speed(v, d, brakes):
  v_lead = lambda t: max(0., v - max(0., t - 1.5) * brakes)  # noqa: E731
  new, base = (drive(4., d, secs=12., v_lead=v_lead, spoil=follows(v_lead, .5), old=old) for old in (False, True))
  assert new[:, 1].min() > min(2.2, base[:, 1].min()) and new[-1, 2] == 0.


@pytest.mark.parametrize("v", [.8, 1.5, 2.5, 4.])
@pytest.mark.parametrize("gap", [3., 6., 9.])
@pytest.mark.parametrize("beyond", [2., 6.])
@pytest.mark.parametrize("stands, noise", [(math.inf, 0.), (math.inf, .4), (3., 0.), (4.5, .4)])
def test_a_red_light_that_the_car_ahead_rolls_over(v, gap, beyond, stands, noise):
  """the model stops for the light at 24 m, its path ends so much after that. stands: s, then the car stands for 1.5 s and drives over the line.
  noise: m, of the path end, with some jumps of 5 m"""
  c, rng = NS(x=0., t=0., m=-.8), np.random.default_rng(0)

  def spoil(sm, t):
    u = sm['carState'].vEgo
    c.x, c.t = c.x + u * (t - c.t), t
    c.m += (-min(3.5, u * u / (2 * max(24. - c.x, .5))) - c.m) * .2
    sm['modelV2'].action.desiredAcceleration, sm['modelV2'].action.shouldStop = float(c.m), bool(u < .5)
    jump = noise and rng.normal(0., noise) + rng.choice([-5., 0., 5.], p=[.02, .96, .02])
    sm['modelV2'].position.x = np.linspace(0., max(24. - c.x + beyond + jump, .5 * u + .5), 33).tolist()
    return sm
  o = drive(8., 24. + gap - 3. * v, secs=20., v_lead=lambda t: v if t < stands else 0. if t < stands + 1.5 else 1.2 * (t - stands - 1.5), spoil=spoil)
  k = int(np.argmax(o[:, 2] == 0.))
  assert o[k, 2] == 0. and o[:k, 2].sum() * DT < 24. + 1.6


def test_another_car_must_be_seen_for_half_a_second():
  s = on()
  k = dict(lead=lead(6.4), ford=7.2, ends=[1.])
  assert [(step(s, **k), s.why) for _ in range(11)] == [(False, "notSure")] + [(False, "wait")] * 9 + [(True, "")]


def test_the_distance_comes_with_5_mps_and_goes_at_once():
  s, n = on(), []
  for i in range(100):
    step(s, gap=1 if i < 40 else 2)
    n.append(s.nearer)
  assert n[39] == pytest.approx(NEARER[1], abs=.01) and n[-1] == pytest.approx(NEARER[2], abs=.01) and np.abs(np.diff(n)).max() <= .25 + 1e-9
  for k in (dict(active=False), dict(gap=5), dict(lead=lead(4.)), dict(v_ego=.2), dict(ends=[math.nan]), dict(ford=None)):
    s = on()
    assert s.nearer > 1. and not step(s, **k) and s.nearer == 0. and not s.held


def test_too_near_has_no_step_and_lasts_until_the_car_ahead_moves_off():
  s, n = on(lead=lead(2.3), ford=2.3, ends=[1.]), []
  s.nearer = NEARER[1]
  k = dict(lead=lead(2.1), ford=2.1, ends=[1.])
  while len(n) < 40 and step(s, **k):
    n.append(s.nearer)
  assert 15 <= len(n) <= 19 and max(np.diff([NEARER[1]] + n)) < 0. and min(np.diff([NEARER[1]] + n)) >= -.25 - 1e-9 and s.why == "near" and s.nearer == 0.
  k["ford"] = k["lead"].dRel = 3.   # noise, or it rolls back a little
  assert not any(step(s, **k) for _ in range(40)) and s.why == "near"
  step(s, **(k | dict(lead=lead(3., v=.6))))
  assert s.why == "wait" and [step(s, **k) for _ in range(12)][-1], "a new stop"


@pytest.mark.parametrize("k", [dict(lead=lead(1.5), ford=2.9), dict(lead=lead(2.9), ford=2.2, gap=2)])
def test_a_jump_to_too_near_gives_the_model_the_brake_at_once(k):
  s = on(lead=lead(2.9), ford=3., gap=k.get("gap", 1), ends=[1.], v_ego=1.)
  assert s.nearer > 2. and not step(s, **(dict(v_ego=1., ends=[1.]) | k)) and s.nearer == 0. and s.why == "near"


@pytest.mark.parametrize("a, want", [(-1.2, -1.2), (.3, -.5), (math.nan, -.5), (-math.inf, -.5)])
def test_the_hold_brakes_as_the_plan_before_and_never_with_a_bad_value(a, want):
  q = behind()
  for i in range(3):   # only the plan just before the loss counts
    assert q.step(False, .3, GONE, NAN, 0., True, -2. if i else a) and q.accel(.3) == pytest.approx(want)


def test_the_aim_is_never_nearer_than_1_35_m(tuning):
  assert [tuning.t.aim_m(g) for g in (1, 2, 3, 4)] == pytest.approx([2.42, 3.03, 3.64, 4.25], abs=.01), "the setting"
  tuning(b'{"aim_ft": 3.5}')
  assert [tuning.t.aim_m(g) for g in (1, 2, 3, 4)] == pytest.approx([1.36, 1.97, 2.58, 3.19], abs=.01)
  tuning(b'{"aim_ft": 4, "gap1_ft": 4}')
  assert tuning.t.aim_m(1) == 1.35 and tuning.t.aim_m(2) == pytest.approx(1.81, abs=.01)
  tuning(b'{"aim_ft": 3, "gap4_ft": 20}')
  assert tuning.t.aim_m(4) == 6., "as without the near stop"


def test_a_wrong_name_gives_a_missing_key_the_safer_value(tuning):
  """the safer one of the last good and the built-in value"""
  aggressive = b'{"aim_ft": 4, "gap1_ft": 4, "camera_offset": 0.7, "lead_max_d": 24, "model_short": 9, "model_hard": -3, "model_fall": 1, ' + \
    b'"start_accel": 1.2, "end_decel": 1.2}'
  assert len(tuning(aggressive)[1]) == 9 and tuning(b'{"_comment": 1}')[1] == {}
  careful = {"aim_ft": 0., "gap1_ft": 6., "camera_offset": 1.1, "lead_max_d": 10., "model_short": 7., "model_hard": -1.5, "model_fall": .5,
             "start_accel": .8, "end_decel": .7}
  changed = {k: x for k, x in careful.items() if k != "aim_ft"}   # 0 is built in
  assert tuning(json.dumps(careful).encode())[1] == changed and tuning(b'{"_comment": 1}')[1] == changed


@pytest.mark.parametrize("early", [dict(active=False), dict(gap=5), dict(v_ego=.2), dict(v_ego=math.nan), dict(ends=[math.nan])])
@pytest.mark.parametrize("why, k", [("danger", dict(danger=True)), ("modelBrakes", dict(a_model=-3.))])
def test_a_danger_in_the_tick_of_a_bad_message_counts_too(early, why, k):
  s = on()
  assert not step(s, **(early | k)) and s.held == why
  step(s, v_ego=math.inf)
  assert not any(step(s) for _ in range(40)) and s.why == why


@pytest.mark.parametrize("why, k", [("modelBrakes", dict(a_model=-2.01)), ("modelFalls", dict(a_model=-1.11)), ("danger", dict(danger=True))])
def test_the_model_has_the_brake_until_the_truck_drives_again(why, k):
  s = on(a_model=-.5)
  assert s.nearer > 2. and not step(s, **k) and s.nearer == 0.
  for t in range(120):   # one bad message, a gas tap or a standstill does not give it back
    assert not step(s, a_model=-.5, active=t % 30 > 5, v_ego=0. if t > 90 else 1.5)
  step(s)
  assert s.why == why
  step(s, v_ego=4.4)
  assert s.why == why, "the stop goes on"
  step(s, v_ego=4.6)
  assert [step(s) for _ in range(30)][-1]


def test_a_slow_fall_counts_the_recorded_ones_and_old_ones_do_not():
  for fall, why in ((.7, "modelFalls"), (.36, "")):
    s = on(a_model=-.6)
    for i in range(20):
      step(s, a_model=-.6 - fall * (i + 1) / 20)
    assert s.why == why
  s = on(a_model=-.3)
  for _ in range(21):
    step(s, v_ego=0.)
  step(s, a_model=-.9)
  assert s.why == "wait"
  s = on(a_model=-.5)
  step(s, active=False)
  step(s, a_model=-1.2)
  assert s.why == "modelFalls", "one bad message does not blind it"


# ---------------------------------------------------------------- the MPC

def solve(nearer, v=1., d=9.):
  radar = messaging.new_message("radarState").radarState
  radar.leadOne = {"present": True, "dRel": d, "modelProb": 1.}
  m = LongitudinalMpc()
  for _ in range(5):
    m.set_weights(True)
    m.set_cur_state(v, 0.)
    m.update(radar, 10., **({} if nearer is None else {"nearer": nearer}))
  return m


def test_the_mpc_without_it_is_the_one_of_before_and_with_it_sees_the_car_farther():
  assert np.array_equal(solve(None).x_sol, solve(0.).x_sol)
  a, b = solve(3.5, d=9.), solve(None, d=12.5)
  assert np.array_equal(a.params, b.params) and np.array_equal(a.x_sol, b.x_sol)


def test_the_crash_count_sees_the_real_car():
  assert solve(3.5, v=3., d=3.).crash_cnt == solve(None, v=3., d=3.).crash_cnt == 5   # 0 with a car 3.5 m farther


# ---------------------------------------------------------------- closed loop: real planner and LongControl, creep braking, 0.15 s delay and 0.2 s lag

def follow(v, d, vl):
  return float(np.clip(.25 * (d + vl * vl / 5 - 7.5 - 1.3 * v - v * v / 5) + .5 * (vl - v), -3.5, 1.))


def wish(v, d, vl, big):
  """The driving model: it wants to stand 7.5 m behind the car, near it with the braking that the recordings show."""
  if vl > .5:
    return follow(v, d, vl)
  near = (1.2 if big else .95) * np.interp(d, [4, 8, 12], [1., .9, .5]) * np.interp(v, [0, 1], [.2, 1.])
  return -float(min(3.5, np.interp(v, [2.5, 4], [near, v * v / (2 * max(d - 7.5, .5))])))


def drive(v0=2.9, d0=13., gap=1, old=False, exp=True, big=False, secs=9., v_lead=lambda t: 0., err=lambda t: 0., seen=lambda t: True, person=99.,
          spoil=None, ford=.8, line=0., big_end=None, toggle=True, creep=True, blind=False, auto=False, look=None,
          stop_mode=0., grade=0.):
  """-> t, distance, speed, planned accel, real accel, FCW, LongControl is in pid, the rule is on. big: the big model drives, big_end: m, its path.
  blind: a model that does not see the car sees a free road. auto: with auto start. look(planner): called after every tick.
  stop_mode: s from our go until Ford's own stop mode ends (recorded 0.02 to 0.22).
  grade: m/s2 that a downhill adds, and that the truck does not take off."""
  cp = lightning_cp()
  pl = Plant(lead_relevancy=True, speed=v0, distance_lead=d0, e2e=exp, radar_track=True)
  q, lc = lp.LongitudinalPlanner(cp, init_v=v0), LongControl(cp)
  q._stopgo_mem = Mem(gap=gap)
  q._stop_closer_on = lambda: toggle
  q._auto_start_on = lambda: auto
  if old:
    q.stopnear = q.near_car = None
  c, sent, out = NS(v=v0, a=0., d=d0, t=0., go=0., m=wish(v0, d0, 0., big)), collections.deque([0.] * 15, maxlen=16), []
  prob = FirstOrderFilter(1., .2, DT)   # as radard

  class Hook:
    output_a_target, output_should_stop, fcw = 0., False, False

    def update(self, sm):
      p = prob.update(.99 if seen(c.t) else 0.)
      for x in (sm['radarState'].leadOne, sm['radarState'].leadTwo):
        x.present, x.modelProb, x.dRel = p > .5, float(p), float(max(0., c.d + err(c.t)))
      w = -3. if c.t > person else wish(c.v, c.d + err(c.t) - (line and line - 7.5), v_lead(c.t), big) if seen(c.t) else 1. if blind else -min(c.v, 1.)
      c.m += (w - c.m) * .2
      sm['modelV2'].action.desiredAcceleration, sm['modelV2'].action.shouldStop = float(c.m), bool(c.v < .5 and c.m < .1)
      # the end of the path as recorded: 5 m at 2.5 m/s, 2.5 at 1.5, 1.5 at 1
      end = float(40. if c.m > -.05 else c.v**2 / (2 * max(-c.m, .3)) + .8 * c.v)
      sm['modelV2'].position.x, sm['modelV2'].position.y = np.linspace(0., end, 33).tolist(), [0.] * 33
      if big:
        sm['customReserved6'] = custom.CustomReserved6.new_message(big=True, pathEnd=end if big_end is None else big_end)
      sm['carState'].aEgo, sm['selfdriveState'].enabled, sm['selfdriveState'].state = float(c.a), True, 'enabled'
      sm['carStatePnw'] = custom.CarStatePnw.new_message(fordLeadDist=float(c.d + ford))
      sm['controlsState'].longControlState = lc.long_control_state if c.t else LongCtrlState.pid
      q.update(spoil(sm, c.t) if spoil else sm)
      self.fcw = q.fcw
      if look:
        look(q)
  pl.planner = Hook()
  for _ in range(round(secs / DT)):
    pl.speed, pl.distance, pl.distance_lead = c.v, 0., c.d
    vl = float(v_lead(c.t))
    pl.step(vl, v_cruise=max(v0, 8.))
    for _ in range(5):
      c.go = 0. if q.output_should_stop else c.go + .01
      cs = NS(vEgo=c.v, aEgo=c.a, brakePressed=False, cruiseState=NS(standstill=c.v == 0. and c.go < stop_mode))
      u = float(lc.update(True, cs, q.output_a_target, q.output_should_stop, (-3.5, 2.)))
      sent.append(apply_creep_compensation(u, c.v) if creep else u)
      c.a = 0. if c.v <= 0. and sent[0] < .6 else c.a + (sent[0] + grade - c.a) * .05
      c.v = max(0., c.v + c.a * .01)
      c.d += (vl - c.v) * .01
      c.t += .01
    out.append((c.t, c.d, c.v, q.output_a_target, c.a, pl.planner.fcw, lc.long_control_state == LongCtrlState.pid, bool(q.stopnear and q.stopnear.on)))
  return np.array(out)


@pytest.mark.parametrize("creep", [True, False])   # without: the truck brakes only as hard as the plan wants
def test_the_stop_is_nearer_but_never_nearer_than_the_setting(creep):
  for gap, want in (1, 2.42), (2, 3.03), (3, 3.64), (4, 4.25):
    for k in (dict(v0=13.9, d0=116., secs=30), dict(secs=14.), dict(secs=14., big=True), dict(d0=11., secs=12.)):
      new, old = (drive(gap=gap, creep=creep, old=old, **k) for old in (False, True))
      assert new[-1, 2] == 0. and new[:, 1].min() == new[-1, 1] < old[-1, 1] - .1 and not new[:, 5].any(), (gap, k)
      assert new[-1, 1] == pytest.approx(want, abs=.06 if creep else .2), (gap, k)
  o = drive(13.9, 116., secs=30, creep=creep)
  roll = o[(o[:, 0] > 11.5) & (o[:, 2] > .3)]
  assert np.abs(np.diff(roll[:, 3])).max() < .12
  if creep:   # one steady braking: no crawl at 1 m/s (it was 7 s under 1.2 m/s, with plans of -0.1), and quick
    assert -.85 < roll[:, 4].min() and roll[:, 4].max() < -.4 and roll[:, 3].max() < -.25
    slow = o[(o[:, 2] > 0.) & (o[:, 2] < 3.)]
    assert len(slow) * DT < 5.5 and (slow[:, 2] < 1.2).sum() * DT < 2.


def test_the_braking_of_opendbc_and_of_the_speed_control_are_the_ones_that_accel_counts_with():
  for v in np.linspace(0., 5., 26):
    creep = np.interp(v, sn.CREEP_V, sn.CREEP_A)
    for u in (-1., -.01, .05, .1, .15, .2, .5):
      assert apply_creep_compensation(u, v) == pytest.approx(u - creep * np.interp(u, [0., sn.CREEP_OFF], [1., 0.])), (v, u)
  pid = LongControl(lightning_cp()).pid
  for pid.speed in (0., 1., 4.):
    assert (pid.k_p, pid.k_i) == pytest.approx((sn.KP, sn.KI))


def test_a_step_of_the_camera_comes_in_slowly_and_nothing_is_kept_for_the_next_stop():
  s = on()
  for i in range(21):
    s.accel(1.5, lead(8. - 1.5 * DT * i - (.4 if i == 20 else 0.)), 1, -.5)
  assert -.1 < s.room - (8. - 1.5 - 2.424) < -.02 and s.creep_i > .03
  step(s, active=False)
  assert math.isnan(s.room) and s.creep_i == 0.


def test_the_lead_plan_goes_on_from_the_motion_of_the_truck_when_it_takes_over():
  seen = []
  o = drive(13.9, 116., secs=24., look=lambda q: seen.append((q.stopnear.on, q.v_desired_filter.x, q.a_desired, q.output_a_target)))
  for (is_on, v, a, plan), v_ego in zip(seen[1:], o[:-1, 2], strict=True):
    assert not is_on or (v == pytest.approx(v_ego) and a == pytest.approx(plan))


@pytest.mark.parametrize("k", [dict(err=lambda t: .3), dict(grade=.39), dict(big=True), dict(gap=2)])
def test_no_second_start_and_no_swing_on_the_way(k):
  """vLead and dRel as noisy as on 2026-12-28"""
  rng, n = np.random.default_rng(0), [0., 0.]

  def noise(sm, t):
    n[0], n[1] = n[0] + (rng.normal(0, .3) - n[0]) * .1, n[1] + (rng.normal(0, .5) - n[1]) * .1
    for x in (sm['radarState'].leadOne, sm['radarState'].leadTwo):
      x.vLead, x.dRel = .15 + n[0], max(0., x.dRel + n[1])
    return sm
  o = drive(13.9, 116., secs=24., spoil=noise, **k)
  roll = o[(o[:, 7] > 0) & (o[:, 2] < 3.8)]
  assert len(roll) > 90 and np.diff(roll[:, 2]).max() <= 0. and -1.1 < roll[:, 4].min() and roll[:, 4].max() < -.3 and o[-1, 2] == 0.


def test_an_unknown_setting_chill_and_everything_above_4_5_mps_are_today_s():
  for k in (dict(gap=None), dict(exp=False)):
    new, old = drive(**k), drive(old=True, **k)
    assert np.array_equal(new, old), k
  new, old = drive(13.9, 116., secs=20), drive(13.9, 116., secs=20, old=True)
  fast = old[:, 2] > 4.6
  assert fast.sum() > 100 and np.array_equal(new[fast], old[fast]) and not np.array_equal(new, old)


class Sm(dict):
  """The plant's messages, one of them not alive or not valid."""
  def __init__(self, sm, kind, service):
    super().__init__(sm)
    self.alive, self.valid = sm.alive, sm.valid
    getattr(self, kind)[service] = False
    self.freq_ok = self.seen = self.updated = self.valid


def change(service, field, value):
  def f(sm, t):
    setattr(sm[service], field, value)
    return sm
  return f


def meta(field, value):
  def f(sm, t):
    setattr(sm['modelV2'].meta, field, value)
    return sm
  return f


def jetlink(**k):
  def f(sm, t):
    sm['customReserved6'] = custom.CustomReserved6.new_message(**k)
    return sm
  return f


def jetlink_not_valid(sm, t):
  sm = Sm(jetlink()(sm, t), "valid", "customReserved6")
  sm.seen = sm.valid | {"customReserved6": True}
  return sm


@pytest.mark.parametrize("spoil", [
  change('carState', 'gasPressed', True), change('carState', 'brakePressed', True), change('controlsState', 'forceDecel', True),
  change('carState', 'leftBlinker', True), change('carState', 'rightBlinker', True), change('carState', 'steeringAngleDeg', -46.),
  change('controlsState', 'longControlState', 'off'), change('selfdriveState', 'state', 'softDisabling'), meta('laneChangeState', 'preLaneChange'),
  change('carState', 'stockAeb', True), change('carState', 'stockFcw', True), meta('hardBrakePredicted', True), change('carStatePnw', 'fordObstacle', True),
  change('carStatePnw', 'fordLeadDist', 2.),
  jetlink(big=True), jetlink(big=True, pathEnd=.1), jetlink(frameId=7, pathEnd=3.),
  jetlink_not_valid,
  *(lambda sm, t, k=k, x=x: Sm(sm, k, x) for k in ("alive", "valid") for x in (
    "radarState", "carState", "modelV2", "controlsState", "selfdriveState", "selfdriveStatePnw", "carStatePnw"))])
def test_the_planner_asks_only_when_all_is_good(spoil):
  assert not drive(secs=2.5, spoil=spoil)[:, 7].any()


@pytest.mark.parametrize("ford", [math.nan, 40.])
def test_ford_s_object_is_not_needed(ford):
  assert drive(secs=2.5, spoil=change('carStatePnw', 'fordLeadDist', ford))[:, 7].any()   # 2026-12-27 19:36:23: missing


def test_the_path_beside_the_car_starts_at_the_camera(monkeypatch):
  got = []
  monkeypatch.setattr(StopNear, "step", lambda self, active, gap, v, lead, lead2, ford, danger, path_y, *a: got.append((lead.dRel, path_y)))

  def bent(sm, t):
    sm['modelV2'].position.x, sm['modelV2'].position.y = np.linspace(0., 40., 33).tolist(), np.linspace(0., 4., 33).tolist()
    return sm
  drive(secs=.2, spoil=bent)
  assert got and all(y == pytest.approx((d + 1.52) / 10, abs=1e-4) for d, y in got)


def test_with_jetlink_the_small_model_alone_is_enough_when_it_drives():
  assert drive(secs=2.5, spoil=jetlink())[:, 7].any()


def test_the_crash_count_of_the_lead_plan_ends_it():
  def crash(sm, t):
    q[0].mpc.crash_cnt = 1
    return sm
  q, init = [], lp.LongitudinalPlanner.__init__
  with pytest.MonkeyPatch.context() as m:
    m.setattr(lp.LongitudinalPlanner, "__init__", lambda s, *a, **k: (init(s, *a, **k), q.insert(0, s))[0])
    assert not drive(secs=2.5, spoil=crash)[:, 7].any()


def test_an_exception_and_a_dead_ford_message_are_logged_once(monkeypatch):
  logs = []
  monkeypatch.setattr(lp.cloudlog, "error", lambda x, *a, **k: logs.append(x))
  drive(secs=2., spoil=lambda sm, t: Sm(sm, "alive", "carStatePnw"))
  assert len([x for x in logs if "stopnear2pnw" in x]) == 1
  monkeypatch.setattr(lp.cloudlog, "exception", lambda x, *a, **k: logs.append(x))

  def broken(self, *a):
    self.on, self.nearer = True, 3.
    return 1 / 0
  monkeypatch.setattr(StopNear, "step", broken)
  assert np.array_equal(drive(secs=4.)[:, :7], drive(secs=4., old=True)[:, :7]) and len([x for x in logs if "stopnear2pnw" in x]) == 2


def test_a_stop_for_a_line_with_a_car_well_beyond_it_is_today_s():
  new, old = (drive(13.9, 116., line=11., secs=24, old=old) for old in (False, True))
  assert np.array_equal(new, old)


def test_the_toggle_off_is_today_s():
  assert np.array_equal(drive(toggle=False), drive(old=True))


def planner(tmp_path, toggle):
  q, f = lp.LongitudinalPlanner(lightning_cp()), tmp_path / "KeepSafeStopDistance"
  if toggle is not None:
    f.write_bytes(toggle)
  q._params = NS(get_param_path=lambda k: str(tmp_path / k))
  return q, f


@pytest.mark.parametrize("toggle, want", [(b"0", True), (b"1", False), (b"", None), (b"x", None), (b"1\n", None), (None, None)])
def test_the_toggle_is_opt_out_and_unreadable_is_off_and_logged(monkeypatch, tmp_path, toggle, want):
  logs, events = [], []
  monkeypatch.setattr(lp.cloudlog, "exception", lambda x, *a, **k: logs.append(x))
  monkeypatch.setattr(lp.cloudlog, "event", lambda x, *a, **k: events.append((x, k["on"], k["why"])))
  q, _ = planner(tmp_path, toggle)
  assert [q._stop_closer_on() for _ in range(3)] == [bool(want)] * 3 and q.stop_closer is want
  assert sum("KeepSafeStopDistance unreadable" in x for x in logs) == (want is None)
  if not want:
    q.stopnear.on, q.stopnear.nearer, q.stopnear.sure_s, q.stopnear.held = True, 2., 1., "danger"
    why = "toggleUnreadable" if want is None else "toggle"
    assert [q._stopnear_step({}, 1., True) for _ in range(3)] == [False] * 3   # no message is read
    assert events == [("stop_near", False, why)]   # it was on: one closing event
    s = q.stopnear
    assert (s.on, s.nearer, s.sure_s, s.held, s.why) == (False, 0., 0., "", why)
    s.why = "speed"
    assert q._stopnear_step({}, 1., True) is False and len(events) == 1   # it was not on: no event


def test_the_toggle_is_read_once_a_second(monkeypatch, tmp_path):
  q, f = planner(tmp_path, b"0")
  now = [100.]
  monkeypatch.setattr(lp.time, "monotonic", lambda: now[0])
  assert q._stop_closer_on()
  f.write_bytes(b"1")
  now[0] += .9
  assert q._stop_closer_on()
  now[0] += .2
  assert not q._stop_closer_on()


def test_a_toggle_that_breaks_in_the_drive_is_off_and_logged_once_a_minute(monkeypatch, tmp_path):
  q, f = planner(tmp_path, b"0")
  now, logs = [100.], []
  monkeypatch.setattr(lp.time, "monotonic", lambda: now[0])
  monkeypatch.setattr(lp.cloudlog, "exception", lambda x, *a, **k: logs.append(x))
  assert q._stop_closer_on()
  f.write_bytes(b"")
  for i in range(63):
    now[0] += 1.01
    assert not q._stop_closer_on() and len(logs) == 1 + (i >= 60)


def test_no_other_car_has_it():
  assert lp.LongitudinalPlanner(tesla_cp()).stopnear is None and lp.LongitudinalPlanner(lightning_cp()).stopnear is not None


def test_without_a_lead_nothing_changes():
  assert np.array_equal(*(drive(4., 20., seen=lambda t: False, old=old) for old in (False, True)))


@pytest.mark.parametrize("k, least", [
  (dict(err=lambda t: 2.), 5.), (dict(seen=lambda t: t < 1.5), 5.5), (dict(seen=lambda t: not 1.5 < t < 1.55), 2.4),
  (dict(spoil=lambda sm, t: Sm(sm, "valid", "modelV2") if 1.5 < t < 1.56 else sm), 2.4),
  (dict(spoil=lambda sm, t: change('carState', 'gasPressed', 1.5 < t < 1.8)(sm, t)), 2.4),
  (dict(v_lead=lambda t: -.5 if 1.5 < t < 2.5 else 0.), 3.)])
def test_what_ends_it_gives_the_stop_of_the_model_at_once(k, least):
  o = drive(**k)
  assert o[-1, 2] == 0. and o[:, 1].min() > least and not o[:, 5].any()
  assert not o[o[:, 0] > 1.7, 7][:7].any()   # after the bad message at 1.5 it may be on again 0.5 s later


@pytest.mark.parametrize("t, k", [(2.5, {}), (16.1, dict(v0=13.9, d0=116., secs=24))])   # at 2.1 and 1.3 m/s
def test_a_person_steps_in_between(t, k):
  o = drive(person=t, **k)
  before, after = o[o[:, 0] < t][-1], o[o[:, 0] > t]
  assert before[7] and before[2] > .6 and before[1] - o[-1, 1] < before[2]**2 / 4 + .5
  # the model's own braking of -3, not the slow ramp of LongControl's stopping state
  assert after[after[:, 2] > .5][:, 6].all() and after[:, 4].min() < -2.5 and o[-1, 2] == 0.


def test_it_starts_behind_a_leaving_car_not_earlier_than_today():
  go = lambda old: next(t for t, _, v, *_ in drive(secs=17., old=old, v_lead=lambda t: min(8., max(0., t - 11))) if t > 11 and v > .3)  # noqa: E731
  assert go(False) >= go(True)


# ---------------------------------------------------------------- a car that stood close is lost

GONE, NAN = lead(0., present=False), math.nan


def follow_it(seq, q=None, near=0., v=0.):
  """seq: (seconds, lead, Ford, the path beside it). near: s that the near stop is on at first. -> (NearCar, hold in every tick)."""
  q, out = q or NearCar(DT), []
  for secs, ld, f, *y in seq:
    for _ in range(round(secs / DT)):
      out.append(q.step(len(out) * DT < near, v, ld, f, *(y or [0.])))
  return q, out


def behind(d=3.):
  q, held = follow_it([(3., lead(d), d + .3)], near=.5)
  assert not any(held)
  return q


def away(d, v=1.5, secs=2., ford=None, y=0.):
  """It drives off, y: m/s to the side."""
  return [(DT, GONE if ford else lead(d + v * i * DT, v, y * i * DT), ford + v * i * DT if ford else NAN) for i in range(round(secs / DT))]


@pytest.mark.parametrize("name, then", [
  ("lost", [(60., GONE, NAN)]), ("Ford still has it", [(60., GONE, 3.3)]), ("Ford's object drifts", [(DT, GONE, 3.3 + .0029 * i) for i in range(480)]),
  ("Ford's value has one step up", [(1., GONE, 3.3), (DT, GONE, 4.5), (1., GONE, 3.3), (9., GONE, NAN)]),
  ("and one down", [(1., GONE, 3.3), (DT, GONE, 2.2), (9., GONE, 3.3)]), ("the camera's too", [(DT, lead(2.), NAN), (DT, lead(3., .6), NAN), (9., GONE, NAN)]),
  ("the next car", [(9., lead(7.5), NAN)]), ("it drives off", [(9., lead(7.5), NAN)] + away(7.5)), ("after a hole", [(1., GONE, NAN)] + away(6.2)),
  ("the camera glides to it", [(DT, lead(5.5), NAN), (3., lead(8.), NAN)] + away(8.)),
  ("slower", [(DT, lead(4.8), NAN), (DT, lead(6.6), NAN), (3., lead(8.), NAN)] + away(8.)),
  ("Ford jumps to it and it drives off", [(1., GONE, 3.3), (2., GONE, 8.)] + away(0., ford=8.)),
  ("a car beside us", away(3., secs=.05) + [(9., lead(4.5, 3., y=2.), NAN)]),
  ("not a number", [(1., lead(NAN), NAN), (1., lead(y=NAN), NAN)])])
def test_the_car_of_a_near_stop_that_is_lost_holds_the_truck(name, then):
  q, held = follow_it(then, behind())
  assert held[-1] and all(held[3:]), name
  q.end("gas")
  assert not any(follow_it([(1., lead(3.), 3.3)] + then, q)[1]), "only a near stop starts it"


@pytest.mark.parametrize("name, then", [
  ("the camera sees it leave", away(3.)), ("Ford too, the camera has lost it", [(1., GONE, 3.3)] + away(0., ford=3.3)),
  ("the camera has it back", [(1., GONE, NAN)] + away(4.2)), ("it turns off", away(3., v=.4, y=1.)),
  ("fast, and is out of sight at 1.5 m", [(DT, lead(3., y=.25 * i), NAN) for i in range(7)]),
  ("from one side to the other", [(DT, lead(3., y=.6 - .2 * i), NAN) for i in range(11)]),
  ("in a curve", [(DT, lead(3. + 1.5 * i * DT, 1.5, y=-.6), NAN, .6) for i in range(40)])])
def test_a_car_that_is_seen_to_leave_holds_nothing(name, then):
  q, _ = follow_it(then, behind())
  assert q.cam is None and not any(follow_it([(5., GONE, NAN)], q)[1]), name


def test_the_place_is_dead_reckoned_and_an_exception_is_a_lost_car():
  q, held = follow_it([(DT, lead(5.), NAN), (2., GONE, NAN)], near=DT, v=1.)
  assert q.d == pytest.approx(3.) and held[-1] and q.accel(2.) == pytest.approx(-2.) and q.accel(.3) == -.5
  assert behind().error() and not NearCar(DT).error()
  assert follow_it([(DT, lead(4.8), NAN), (1., GONE, NAN)], behind())[0].d == pytest.approx(3.1), "a glide of the camera does not move it away"
  for v in (3., math.inf, NAN):
    assert q.step(False, v, GONE, NAN, 0.) and q.accel(v) <= -.5


BESIDE = [(DT, lead(3.5 + .15 * i, 3., y=1.2), NAN) for i in range(40)]   # the next lane drives


@pytest.mark.parametrize("name, then", [
  ("one frame beside us", [(DT, lead(3., y=1.05), NAN)]), ("two", [(2 * DT, lead(3., y=1.05), NAN)]), ("it stands at the side", [(3., lead(3., y=1.2), NAN)]),
  ("slowly to 0.75 m", [(DT, lead(3., y=min(.75, .05 * i)), NAN) for i in range(40)]),
  ("two noisy frames", [(DT, lead(3., y=y), NAN) for y in (.3, .6, .9, .9, .5, .9, .5)]),
  ("a car beside us while it is seen", BESIDE), ("... and after it was lost", [(.4, GONE, NAN)] + BESIDE),
  ("one at 1 m after a short hole", [(.2, GONE, NAN), (2., lead(3., y=.95), NAN)]),
  ("something nearer", [(.4, GONE, NAN), (2., lead(1.3), NAN)]),
  ("lost on its way to the side", [(DT, lead(3., y=.3 * i), NAN) for i in range(5)] + [(2., GONE, NAN), (DT, lead(3., y=1.1), NAN)])])
def test_a_car_that_only_seems_to_leave_still_holds(name, then):
  q, _ = follow_it(then, behind())
  assert all(follow_it([(5., GONE, NAN)], q)[1]), name


def test_something_nearer_is_not_our_car():
  assert all(follow_it([(.4, GONE, NAN), (2., lead(1.3), NAN)], behind())[1][8:])


def test_a_path_that_gets_shorter_in_a_curve_is_no_car_that_turns_off():
  """Neon: 80 m, the path beside the car goes from 0.63 to 0.06 m while the truck slows."""
  q, held = follow_it([(DT, lead(12., y=-1.3), NAN, max(.05, 1.3 - .04 * i)) for i in range(60)], near=.2)
  assert not any(held) and all(follow_it([(5., GONE, NAN)], q)[1])


def rolls(q, secs, v, a, ford, ld=None):
  """The truck rolls, the car stands. ford: Ford's value at a time, ld: what the camera sees at a distance. -> hold in every tick."""
  out, d = [], q.d
  for i in range(round(secs / DT)):
    d -= v * DT
    out.append(q.step(False, v, ld(d) if ld else GONE, ford(i * DT, d), 0.))
    v = max(v + a * DT, 0.)
  return out


@pytest.mark.parametrize("ford", [lambda t, d: 4.5, lambda t, d: 4.5 - .1 * t, lambda t, d: 4.5 + .3 * t])
def test_ford_s_value_that_lags_while_the_truck_rolls_is_no_car_that_leaves(ford):
  """Neon A: the camera loses the car at 4 m and 1.5 m/s, and Ford's value does not come down with the truck."""
  q = NearCar(DT)
  for i in range(60):
    q.step(True, 5 / 3, lead(9. - i / 12), 9.5 - i / 12, 0.)
  assert q.ford_n == q.ford.n and all(rolls(q, 2., 1.5, -.6, ford)) and q.d < 2.6


def test_ford_ends_nothing_while_the_camera_sees_the_car():
  """Neon B: the near stop is over, the camera sees the car stand, Ford's value moves from 0 to 1 m too far, or says that it leaves."""
  for ford in (lambda t, d: d + min(t, 1.05), lambda t, d: 6.5 + 1.5 * t):
    q = NearCar(DT)
    for i in range(30):
      q.step(True, 1.5, lead(8. - .075 * i), 8. - .075 * i, 0.)
    assert q.ford.stood() and not any(rolls(q, 1.2, 1.5, -.5, ford, lead))
    assert q.cam is not None and all(rolls(q, 5., .5, -.5, lambda t, d: NAN))


@pytest.mark.parametrize("v", [0., 1.])
def test_a_car_that_ford_alone_sees_leave_ends_the_hold(v):
  q = behind(5.)
  held = rolls(q, 1., 0., 0., lambda t, d: 5.3) + rolls(q, 3., v, 0., lambda t, d: 5.3 + (2. - v) * t)
  assert all(held[:20]) and q.cam is None and not held[-1]


@pytest.mark.parametrize("lost", [6., 4., 3.5])   # m, dRel
def test_after_a_real_approach_ford_s_metre_is_enough_too(lost):
  """Neon: Ford's value was 10 m at first, and the hold stayed until the car was as far away again."""
  q, d = NearCar(DT), 10.
  while d > 3.5:
    d -= .05
    held = q.step(True, 1., lead(d) if d > lost else GONE, d + .5, 0.)
  assert held or lost == 3.5
  assert all(rolls(q, 5., 0., 0., lambda t, _: 4.)), "it stands"
  held = rolls(q, 2., 0., 0., lambda t, _: 4. + 2. * t)
  assert held.index(False) * DT * 2. <= 1.2 and q.cam is None


@pytest.mark.parametrize("creep", [True, False])
def test_the_truck_starts_again_when_only_ford_sees_the_lost_car_leave(creep):
  """Closed loop: a real near stop, the camera loses the car, it drives off 8 s later, and auto start follows. The camera sees it again after 3 s."""
  got = []
  o = drive(secs=30., creep=creep, seen=lambda t: t < 12. or t > 23., blind=True, auto=True, v_lead=lambda t: min(3., 1.5 * max(t - 20., 0.)),
            look=lambda q: got.append((q.stopnear.on, q.near_car.hold, q.autostart.last)))
  t, (near, hold, _) = o[:, 0], map(np.array, zip(*got, strict=True))
  assert near.any() and hold[(t > 13.) & (t < 20.)].all() and not hold[t > 22.5].any()
  assert (o[(t > 13.) & (t < 20.), 2] == 0.).all() and got[-1][2] is not None and o[t > 24., 2].min() > .3 and o[:, 1].min() > 1.8


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
@pytest.mark.parametrize("plans", [1, 10])
def test_a_bad_speed_does_not_end_the_hold_or_stay_in_the_plan(bad, plans):
  def spoil(sm, t):
    if 0 <= round((t - 15.) / DT) < plans:
      sm['carState'].vEgo = bad
    return sm
  got, k = [], dict(secs=20., seen=lambda t: t < 13., blind=True, auto=True, ford=math.nan)
  o = drive(**k, spoil=spoil, look=lambda q: got.append((q.near_car.hold, q.output_should_stop, *q.prev_accel_clip)))
  t, got = o[:, 0], np.array(got, dtype=float)
  assert np.isfinite(o[:, 3]).all() and np.isfinite(got).all()
  assert got[t > 14., :2].all() and (o[t > 14., 2] == 0.).all() and o[t > 14., 3].max() <= -.5
  assert np.array_equal(o[t > 16., 3], drive(**k)[t > 16., 3]), "as if it was never bad"


@pytest.mark.parametrize("exp", [True, False])
def test_a_bad_speed_while_it_speeds_up_never_accelerates_and_is_over_with_the_next_good_one(exp):
  def spoil(sm, t):
    if 0 <= round((t - 6.5) / DT) < 10:
      sm['carState'].vEgo = math.nan
    return sm
  k = dict(v0=0., d0=5., secs=12., exp=exp, v_lead=lambda t: min(12., 2.5 * max(t - 5., 0.)))
  was, o = drive(**k), drive(**k, spoil=spoil)
  bad = (o[:, 0] > 6.4) & (o[:, 0] < 7.2) & (o[:, 3] == 0.)
  assert was[bad, 3].min() > .5 and bad.sum() == 10 and np.isfinite(o).all()
  assert o[(o[:, 0] > 7.4) & (o[:, 0] < 8.), 3].min() > .5


def test_a_car_on_our_path_in_a_curve_does_not_turn_off():
  """Neon: the truck turns towards the car, it goes to the side of the truck, but stays on the path."""
  q, _ = follow_it([(DT, lead(12. - .1 * i, y=.03 * i), NAN, -.03 * i) for i in range(40)], near=.2, v=2.)
  assert q.y > 1.1 and q.cam is not None and all(follow_it([(5., GONE, NAN)], q)[1])


@pytest.mark.parametrize("since", [26, 15])   # 15: its speed was up for 0.3 s already
@pytest.mark.parametrize("new, ends", [(True, True), (False, False)])
def test_an_old_lead_message_again_is_no_car_that_leaves(new, ends, since):
  """The truck rolls at 3 m/s and radard hangs: the same distance again looks like a car that drives off."""
  q = NearCar(DT)
  for i in range(30):
    q.step(i < 5, 3., lead(12. - .14 * i, .5 if i > since else .2), NAN, 0.)
  for _ in range(10):
    q.step(False, 3., lead(7.94, .5), NAN, 0., new)
  assert (q.cam is None) is ends


@pytest.mark.parametrize("broken", [False, True])
def test_above_3_mps_it_ends_also_when_the_step_throws(monkeypatch, broken):
  p = lp.LongitudinalPlanner(lightning_cp())
  p.near_car = behind()
  if broken:
    monkeypatch.setattr(p, "_path_y", lambda *a: 1 / 0)
  msg = {'carState': NS(gasPressed=False), 'radarState': NS(leadOne=GONE), 'carStatePnw': NS(fordLeadDist=NAN),
         'modelV2': NS(position=NS(x=[0., 9.], y=[0., 0.]))}

  class Msgs(dict):
    alive = valid = updated = dict.fromkeys(msg, True)
  assert p._near_car_step(Msgs(msg), 3., True, False) and p._near_car_step(Msgs(msg), math.inf, True, False)
  assert not p._near_car_step(Msgs(msg), 3.01, True, False) and p.near_car.cam is None


def test_the_planner_says_if_the_lead_message_is_new(monkeypatch):
  seen = []
  monkeypatch.setattr(NearCar, "step", lambda self, near, v, ld, ford, path_y, new=True, a_last=0.: seen.append(new))

  def hangs(sm, t):
    sm = Sm(sm, "valid", "other")
    sm.updated = sm.valid | {"radarState": t < 1.}
    return sm
  drive(secs=2., spoil=hangs)
  assert seen[0] is True and seen[-1] is False


def test_it_starts_only_where_the_departure_can_be_seen():
  assert follow_it([(1., lead(14.1), NAN)], near=1.)[0].cam is None
  q, _ = follow_it([(1., lead(13.9), NAN)] + away(13.9, secs=3.), near=1.)
  assert q.cam is None


def test_the_log_has_pairs(monkeypatch):
  logs = []
  monkeypatch.setattr("openpilot.selfdrive.controls.lib.stopnear_pnw.cloudlog.event", lambda name, **k: logs.append(k["on"]))
  q, _ = follow_it([(1., GONE, NAN), (1., lead(3.), 3.3), (1., GONE, 3.3), *away(0., ford=3.3)], behind())
  assert logs == [True, False, True, False] and q.cam is None
  for i in range(40):   # also when the camera loses it in the tick in which Ford sees it leave
    logs.clear()
    leaves = [(DT, lead(3.) if k < i else GONE, 3.3 + 1.5 * k * DT) for k in range(40)]
    q, _ = follow_it(leaves, behind())
    assert q.cam is None and logs in ([], [True, False]), i


def test_a_car_in_a_curve_is_followed_beside_the_path():
  def curve(sm, t):
    sm['modelV2'].position.y = [1.6] * 33
    for x in (sm['radarState'].leadOne, sm['radarState'].leadTwo):
      x.yRel = -1.6
    return sm
  q = []
  drive(secs=8., spoil=curve, look=lambda p: q.append((p.near_car.cam is not None, p.near_car.hold)))
  assert q[-1] == (True, False) and not any(hold for _, hold in q)


# as it rolls at 0.4 m/s or stands. Without the hold: contact at each of them, and at each of the next test
@pytest.mark.parametrize("gap", [1, 4])
@pytest.mark.parametrize("lost", [4., 5., 6., 14.])
def test_a_close_car_lost_with_a_free_road_ahead_is_not_hit(gap, lost):
  holds = []
  o = drive(gap=gap, secs=lost + 14., seen=lambda t: t < lost, blind=True, auto=True, ford=math.nan,
            look=lambda q: holds.append((q.near_car.hold, q.autostart.path, q.output_should_stop)))
  at = o[o[:, 0] < lost][-1]
  assert at[1] < 8. and holds[-1] == (True, None, True) and not any(hold and path for hold, path, _ in holds)
  assert o[-1, 2] == 0. and o[:, 1].min() > 1.6 and (o[o[:, 0] > lost + 4., 2] == 0.).all()


@pytest.mark.parametrize("lost, v", [(13.6, 2.6), (14.3, 2.3), (15.3, 1.8), (16.3, 1.2), (17., .5)])   # 8.5 to 2.4 m ahead, no drag
def test_a_close_car_lost_while_the_truck_rolls_is_not_hit(lost, v):
  o = drive(13.9, 116., secs=lost + 8., creep=False, seen=lambda t: t < lost, blind=True, auto=True, ford=math.nan)
  assert o[o[:, 0] < lost][-1, 2] > v and o[-1, 2] == 0.
  assert o[:, 1].min() > 2.


def test_a_truck_that_is_faster_than_the_plan_brakes_harder():
  """from 2.9 m/s on 4 % down that it does not take off, without creep braking: with the plan's own speed it touched the car (0.9 m)"""
  o = drive(secs=16., creep=False, grade=.39)
  assert o[-1, 2] == 0. and o[:, 1].min() > 2.2


@pytest.mark.parametrize("aim", ["0", "1.5"])
@pytest.mark.parametrize("grade", [0., .39])   # 4 % down that the truck does not take off
def test_a_car_lost_in_the_last_metres_is_no_nearer_than_a_seen_one(tmp_path, monkeypatch, aim, grade):
  (tmp_path / "f").write_text(f'{{"aim_ft": {aim}}}')
  monkeypatch.setattr(sn, "TUNING_PATH", str(tmp_path / "f"))
  k = dict(v0=13.9, d0=116., creep=False, ford=math.nan, grade=grade)
  seen = drive(secs=30., **k)
  for d in (2.4, 2.6, 3.):
    i = int(np.argmax(seen[:, 1] < d))
    lost, holds = seen[i, 0], []
    o = drive(secs=lost + 6., seen=lambda t, lost=lost: t < lost, blind=True, auto=True, look=lambda q, holds=holds: holds.append(q.near_car.hold), **k)
    first = int(np.argmax(holds))
    assert seen[i, 2] > .15 and first >= i and holds[-1] and o[-1, 2] == 0. and o[:, 1].min() > seen[-1, 1] - .05, d
    assert o[first:][o[first:, 2] > .05][:, 3].max(initial=-9.) <= min(o[first - 1, 3], -.5) + 1e-6, "not less braking than just before"


def test_an_old_radar_state_is_no_lead():
  holds = []
  drive(secs=4., spoil=lambda sm, t: Sm(sm, "valid", "radarState") if t > 3 else sm, look=lambda q: holds.append(q.near_car.hold))
  assert holds[-1] and not any(holds[:59])


def test_the_gas_ends_the_hold_in_the_planner():
  tap = lambda sm, t: change('carState', 'gasPressed', 16. < t < 16.5)(sm, t)  # noqa: E731
  o = drive(secs=20., seen=lambda t: t < 14, blind=True, spoil=tap, ford=math.nan)
  assert o[(o[:, 0] > 14) & (o[:, 0] < 16), 2].max() == 0. and o[-1, 2] > .5


# ---------------------------------------------------------------- with auto start

def test_auto_start_works_from_the_short_distance():
  last = []
  o = drive(secs=20., v_lead=lambda t: min(3., max(0., t - 14)), auto=True, ford=math.nan, look=lambda q: last.append(q.autostart.last))
  assert o[o[:, 0] < 14][-1][1] < 5.5 and last[-1] == "cam" and o[-1, 2] > 1.


def test_auto_start_and_the_near_stop_never_run_together():
  seen = []

  def look(q):
    seen.append((q.stopnear.on, q.autostart.why))
  drive(secs=6., auto=True, look=look)
  assert sum(on for on, _ in seen) > 20 and {why for on, why in seen if on} == {"stale"} and "stale" not in {why for on, why in seen if not on}

  def go(q):
    q.autostart.path = "cam"
    seen.append(q.stopnear.on)
  seen.clear()
  with pytest.MonkeyPatch.context() as m:
    m.setattr(lp.LongitudinalPlanner, "_autostart_step", lambda *a: None)
    drive(secs=6., look=go)
  assert len(seen) > 100 and not any(seen)


def test_an_exception_of_the_hold_is_logged_and_holds(monkeypatch):
  logs, holds = [], []
  monkeypatch.setattr(lp.cloudlog, "exception", lambda x, *a, **k: logs.append(x))
  real = NearCar._left
  monkeypatch.setattr(NearCar, "_left", lambda self, *a: real(self, *a) if len(holds) < 60 else 1 / 0)
  drive(secs=5., look=lambda q: holds.append(q.near_car.hold))
  assert len([x for x in logs if "near car" in x]) == 1 and not any(holds[:60]) and all(holds[60:])
  holds.clear()
  drive(secs=5., look=lambda q: holds.append(q.near_car.hold), spoil=lambda sm, t: change('carState', 'gasPressed', t > 4.)(sm, t))
  assert any(holds) and not any(holds[-15:])


# ---------------------------------------------------------------- a whole drive on one planner: what was before must not count

def whole_drive(parts, **k):
  """parts: (seconds, lead(t), speed, model's end of path, field changes), t from the start of the part. The truck does what the part says.
  -> per part: (hold, near, plan, auto start's path) in every tick."""
  q = lp.LongitudinalPlanner(lightning_cp(), init_v=8.)
  q._stopgo_mem, q._stop_closer_on, q._auto_start_on = Mem(gap=1), lambda: k.get("toggle", True), lambda: True
  pl, out = Plant(lead_relevancy=True, speed=8., distance_lead=30., e2e=True, radar_track=True), []

  class Hook:
    output_a_target, output_should_stop, fcw = 0., False, False

    def update(self, sm):
      ld = part[1](t)
      for x in (sm['radarState'].leadOne, sm['radarState'].leadTwo):
        x.present, x.modelProb, x.dRel, x.vLead, x.yRel = ld.present, ld.modelProb, ld.dRel, ld.vLead, ld.yRel
      sm['carState'].vEgo, sm['carState'].standstill = part[2], part[2] == 0.
      sm['modelV2'].action.desiredAcceleration, sm['modelV2'].action.shouldStop = (1., False) if part[3] > 30. else (-.6, part[2] < .5)
      sm['modelV2'].position.x, sm['modelV2'].position.y = np.linspace(0., part[3], 33).tolist(), [0.] * 33
      sm['selfdriveState'].enabled, sm['selfdriveState'].state, sm['selfdriveStatePnw'].experimentalMode = True, 'enabled', k.get("exp", True)
      sm['carStatePnw'] = custom.CarStatePnw.new_message()
      for service, field, value in part[4:]:
        setattr(sm[service], field, value)
      q.update(sm)
      out[-1].append((q.near_car.hold, q.stopnear.on, q.output_a_target, q.autostart.path))
  pl.planner = Hook()
  for part in parts:
    out.append([])
    for i in range(round(part[0] / DT)):
      t = i * DT
      pl.speed, pl.distance, pl.distance_lead = part[2], 0., 30.
      pl.step(0., v_cruise=15.)
  return out


NO_CAR = lambda t: GONE  # noqa: E731
# it brakes to a standing car and rolls near
ROLL = [(8., lambda t: lead(40. - 4. * t), 4.6, 8.), (3., lambda t: lead(8. - 1.5 * t), 1.5, 3.)]
BUSY = [   # leads come, go and switch at speed and at a low speed, one stop behind a car that leaves
  (3., lambda t: lead(20., 9.), 10., 60.), (3., NO_CAR, 10., 60.), (2., lambda t: lead(20., 9.), 10., 60.), (3., lambda t: lead(28., 5.), 10., 60.),
  (.05, lambda t: lead(4., .2, .6, .52), 2.8, 60.), (2., NO_CAR, 2.8, 60.),   # a ghost for one frame
  *ROLL, (3., lambda t: lead(3.5), 0., .3), (3., lambda t: lead(3.5 + 1.5 * t, 1.5), 0., 60.), (3., NO_CAR, 2., 60.),
  (4., lambda t: lead(30., 8.), 10., 60.), (3., lambda t: lead(12., 8., 3.), 10., 60.), (5., NO_CAR, 13., 60.)]
STOP = [*ROLL, (4., lambda t: lead(3.5), 0., .3)]
OPEN = (9., NO_CAR, 0., 60.)   # lost, and the model sees a free road


def test_a_lost_car_holds_after_a_long_drive_with_many_leads():
  o = whole_drive(BUSY + STOP + [OPEN])
  assert any(near for _, near, *_ in o[7]) and any(near for _, near, *_ in o[15]) and not any(hold for p in o[:-1] for hold, *_ in p)
  assert all(hold and a <= -.5 and path is None for hold, _, a, path in o[-1])


@pytest.mark.parametrize("name, parts", [
  ("(a) it turns off while we roll", [*ROLL, (1.5, lambda t: lead(3.5 + .3 * t, .4, 1.2 * t), .4, 3.), (3., NO_CAR, .4, 60.)]),
  ("(a) it turns off at a red light", STOP + [(1.5, lambda t: lead(3.5 + .4 * t, .4, 1.2 * t), 0., .3), (3., NO_CAR, 0., .3)]),
  ("(c) one frame", [(3., NO_CAR, 2.8, 60.), (.05, lambda t: lead(4., .2, .6, .52), 2.8, 60.), (3., NO_CAR, 2.8, 60.)]),
  ("gas", STOP + [(.2, NO_CAR, 0., 60., ('carState', 'gasPressed', True)), (3., NO_CAR, 1., 60.)]),
  ("openpilot off", STOP + [(.2, NO_CAR, 0., 60., ('controlsState', 'longControlState', 'off')), (3., NO_CAR, 1., 60.)])])
def test_no_phantom_stop(name, parts):
  o = whole_drive(BUSY + parts)
  assert ("one frame" in name) != any(near for p in o[len(BUSY):] for _, near, *_ in p), "the near stop was on"
  assert not any(hold for p in o for hold, *_ in p) and (o[-1][-1][2] > 0. or "red light" in name), name


@pytest.mark.parametrize("k", [dict(exp=False), dict(toggle=False)])
def test_no_hold_in_chill_or_with_the_toggle(k):
  assert not any(hold for p in whole_drive(BUSY + STOP + [OPEN], **k) for hold, *_ in p)


@pytest.mark.parametrize("change", [('selfdriveStatePnw', 'experimentalMode', False), ('carState', 'leftBlinker', True), ('carState', 'steeringAngleDeg', 60.),
                                    ('modelV2', 'meta', {"laneChangeState": 'laneChangeStarting'})], ids=lambda c: c[1])
@pytest.mark.parametrize("v", [0., 1.9])
def test_chill_or_a_turn_does_not_free_the_road(change, v):
  """CES goes to Chill because the car is lost (Neon): the truck still rolls at it."""
  o = whole_drive([*(STOP if v == 0. else ROLL), (3., NO_CAR, v, 60., change)])
  assert all(hold and a <= -.4 for hold, _, a, _ in o[-1][5:])


def test_no_near_stop_behind_the_next_car_while_ours_is_lost():
  o = whole_drive([*ROLL, (3., lambda t: lead(8.), 1., 4.)])
  assert any(near for _, near, *_ in o[1]) and all(hold and not near for hold, near, *_ in o[2])


def test_from_steady_following_at_60_mph_to_the_hold_behind_that_car(monkeypatch):
  """followgap2pnw and this in one planner: it follows a car, stops near behind it, and the camera loses it."""
  monkeypatch.setattr(lp.FollowGap, "read", lambda self, params: setattr(self, "enabled", True))
  seen = []
  o = drive(26.8, 45., secs=60., v_lead=lambda t: max(0., 26.8 - 1.5 * max(t - 10., 0.)), seen=lambda t: t < 48., blind=True, auto=True, ford=math.nan,
            look=lambda q: seen.append((q.follow.on, q.stopnear.on, q.near_car.hold, q.autostart.path, q.output_should_stop, q.a_desired == q.follow.a)))
  t = o[:, 0]
  follow, near, hold, path, stop, wrote = map(np.array, zip(*seen, strict=True))
  assert follow[(t > 3.) & (t < 10.)].all() and near.any() and hold[t > 49.].all()
  assert not (follow & (near | hold)).any() and (o[follow, 2] >= 16.).all() and (wrote == follow).all(), "steady following writes the start of the MPC"
  assert (o[t > 49., 2] == 0.).all() and stop[t > 49.].all() and (o[hold, 3] <= -.5).all() and not (path[hold] != None).any()  # noqa: E711
  assert o[:, 1].min() > 1.6 and not o[:, 5].any()


# ---------------------------------------------------------------- the values in /data/pnw/stopnear.json, and the log of a stop

@pytest.fixture
def tuning(tmp_path, monkeypatch):
  """-> write(text) reads the file again and gives the values that are not built in, and what was logged as an error"""
  logs, now, x = [], [0.], sn.Tuning()
  monkeypatch.setattr(sn, "TUNING_PATH", str(tmp_path / "stopnear.json"))
  monkeypatch.setattr(sn.cloudlog, "error", logs.append)

  def write(text):
    (tmp_path / "stopnear.json").write_bytes(text)
    x.read(now[0] + .9)
    before = x.changed()
    now[0] += 1.
    x.read(now[0])
    return before, x.changed(), len(logs)
  x.read(0.)
  assert x.changed() == {} and logs == [], "no file"
  write.t, write.dir = x, tmp_path
  return write


def test_the_file_counts_within_a_second_without_a_restart(tuning):
  assert tuning(b'{"gap1_ft": 6, "camera_offset": 1.1}') == ({}, {"gap1_ft": 6., "camera_offset": 1.1}, 0)
  assert tuning.t.stop_m(1) == pytest.approx(6 * .3048 + 1.1)
  assert tuning(b'{"gap1_ft": 6}')[1:] == ({"gap1_ft": 6.}, 0), "a key that is taken out"
  (tuning.dir / "stopnear.json").unlink()
  tuning.t.read(99.)
  assert tuning.t.changed() == {}


@pytest.mark.parametrize("bad", [b'{"gap1_ft": 3.9', b'[1]', b'\xff\xfe', b'{"gap1_ft": 3.9}', b'{"gap1_ft": 21}', b'{"gap1_ft": NaN}', b'{"model_fall": true}',
                                 b'{"gap1_ft": "6"}', b'{"gap1": 6}', b'[' * 100000])
def test_a_bad_file_or_value_keeps_the_last_good_one_and_is_logged_once(tuning, bad):
  good = {"gap1_ft": 8., "model_fall": 1.}
  assert tuning(b'{"gap1_ft": 8, "model_fall": 1}')[1] == good
  one_key = bad.endswith(b'}')
  # a key that a good file does not have is the built-in one, but with an unknown name beside it the safer one of that and the last good one
  want = {k: x for k, x in good.items() if not one_key or f'"{k}"'.encode() in bad or b'"gap1"' in bad and k == "gap1_ft"}
  assert tuning(bad)[1:] == (want, 1) and tuning(bad)[1:] == (want, 1)
  if one_key:
    assert tuning(bad[:-1] + b', "gap2_ft": 8}')[1] == want | {"gap2_ft": 8.}, "the good key next to it counts"
  assert tuning(b'{"gap1_ft": 8}')[1] == {"gap1_ft": 8.}


def test_a_file_that_was_never_good_is_the_built_in_values(tuning):
  assert tuning(b'{"gap1_ft": 8')[1:] == ({}, 1)
  assert tuning(b'{"gap1_ft": 8}' + b' ' * 10000)[1:] == ({}, 2), "too large"


def test_a_file_that_cannot_be_read_keeps_the_last_good_values(tuning):
  tuning(b'{"gap1_ft": 8}')
  (tuning.dir / "stopnear.json").unlink()
  (tuning.dir / "stopnear.json").mkdir()
  tuning.t.read(99.)
  assert tuning.t.changed() == {"gap1_ft": 8.}


def test_values_that_are_good_alone_but_not_together(tuning):
  assert tuning(b'{"gap1_ft": 4, "camera_offset": 0.5}')[2] == 1 and tuning.t.stop_m(1) == 2.2 and tuning.t.stop_m(2) == pytest.approx(2.63, abs=.01)
  assert tuning(b'{"gap4_ft": 20}')[2] == 2 and tuning.t.stop_m(4) == sn.STOP_DISTANCE == 6.
  assert tuning(b'{"model_short": 12, "model_roll": 9}')[1:] == ({"model_short": 12., "model_roll": 12.}, 3)


def test_the_planner_stops_where_the_file_says(tmp_path, monkeypatch):
  (tmp_path / "f").write_text('{"gap1_ft": 9}')
  a = drive(secs=16., creep=False)[-1, 1]
  monkeypatch.setattr(sn, "TUNING_PATH", str(tmp_path / "f"))
  assert drive(secs=16., creep=False)[-1, 1] - a == pytest.approx(4 * .3048, abs=.4)


def test_each_stop_is_written_down():
  stops, sets = [], []
  drive(secs=16., look=lambda q: stops.append(q.stopnear.status()["stop"]))
  got = stops[-1]
  assert stops[0] is None and got["n"] == 1 and got["gap"] == 1 and got["onS"] > 1. and got["rest"] < 5. and "wait" in got["why"]
  drive(secs=16., person=1., look=lambda q: sets.append(q.stopnear.status()))
  assert sets[-1]["stop"]["onS"] < 1. and next(iter(sets[-1]["stop"]["why"])) in ("modelFalls", "modelBrakes") and sets[-1]["set"] == {}


def test_a_second_stop_has_its_own_entry():
  s = StopNear(DT)
  for v in (1., 0., 1., 5., 1., 0.):   # the third is a roll that ends without a stop
    for _ in range(30):
      step(s, v_ego=v)
  assert s.stop["n"] == 2 and s.stop["onS"] + sum(s.stop["why"].values()) == pytest.approx(1.5, abs=.15)


# ---------------------------------------------------------------- the start: start_accel

def start(tmp_path, monkeypatch, text, **k):
  """A car stands 5 m ahead, and drives off at 5 s. -> time, distance, speed, plan of the start"""
  (tmp_path / "f").write_text(text)
  monkeypatch.setattr(sn, "TUNING_PATH", str(tmp_path / "f"))
  o = drive(0., 5., secs=12., v_lead=lambda t: min(12., 2.5 * max(t - 5., 0.)), **k)
  return o[o[:, 0] > 5.]


@pytest.mark.parametrize("auto", [True, False])
def test_the_start_is_quicker_and_still_smooth(tmp_path, monkeypatch, auto):
  old, new = (start(tmp_path, monkeypatch, text, auto=auto) for text in ('{"start_accel": 0.6}', '{}'))
  assert (new[:, 3] >= old[:, 3] - .15).all() and new[:, 2].min() == 0.
  at = [o[np.argmax(o[:, 2] > 2.), 0] for o in (old, new)]
  assert at[0] - at[1] > .2, "s earlier at 2 m/s"
  up = np.diff(new[:, 3])[new[1:, 3] > .6]
  assert up.max() <= START_RAMP * DT + 1e-6 and new[new[:, 2] < .1, 3].max() <= 1.05 and new[:, 1].min() > 4.5


@pytest.mark.parametrize("auto", [True, False])
def test_the_ramp_begins_when_ford_lets_the_truck_go(tmp_path, monkeypatch, auto):
  o = start(tmp_path, monkeypatch, '{"start_accel": 1.2}', auto=auto, stop_mode=.5)
  let_go = np.argmax(o[:, 6] > 0)
  assert let_go > 0 and o[let_go, 2] == 0. and o[let_go, 3] <= .7 + 1e-6 and o[let_go - 5:let_go, 3].max() <= .6 + 1e-6
  assert o[let_go + 8, 3] > .9, "and then it rises"


def test_an_auto_start_has_it_whatever_the_model_wants(tmp_path, monkeypatch):
  def weak(sm, t):
    sm['modelV2'].action.desiredAcceleration = min(.1, sm['modelV2'].action.desiredAcceleration)
    return sm
  o = start(tmp_path, monkeypatch, '{}', auto=True, spoil=weak)
  assert o[(o[:, 2] > .1) & (o[:, 2] < 1.), 3].max() == pytest.approx(1., abs=.02)


@pytest.mark.parametrize("a", [.6, 1.])
def test_a_start_out_of_a_roll_has_the_ceiling_at_once(tmp_path, monkeypatch, a):
  """the lurch of July: the limits of the cruising speed were still in force at 1 to 2 mph"""
  (tmp_path / "f").write_text(f'{{"start_accel": {a}}}')
  monkeypatch.setattr(sn, "TUNING_PATH", str(tmp_path / "f"))
  monkeypatch.setattr(lp, "get_accel_from_plan", lambda *a, **k: 2.)   # the MPC wants all
  q = []
  o = drive(.8, 7., secs=2., exp=False, v_lead=lambda t: 8., look=q.append)
  ceiling = [q[0].veh.gentle_launch_accel(v, a) for v in o[:, 2]]
  assert (o[:, 3] <= np.array(ceiling) + .01).all() and o[:, 3].max() > .9, o[:, 3].max()
