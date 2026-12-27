"""stopnear2pnw: the last metres behind a standing car. The numbers are written out here on purpose, not taken from the module."""
import collections
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from cereal import custom
from opendbc.car.ford.carcontroller import apply_creep_compensation
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.controls.lib.stopnear_pnw import StopNear
from openpilot.selfdrive.controls.lib.tests.stopgo_sim import make_cp as tesla_cp
from openpilot.selfdrive.controls.lib.tests.test_fordgap_pnw import DT, Mem, lightning_cp
from openpilot.selfdrive.test.longitudinal_maneuvers.plant import Plant

PLAN = (-0.9, False, True)   # today's: the model wants to stand 8 m behind the car


def lead(d=8., v=0., y=0., p=1., status=True):
  return NS(status=status, dRel=d, vLead=v, yRel=y, modelProb=p)


def step(s, v=1., d=8., gap=1, active=True, model=-0.9, mpc=-0.3, plan=PLAN, one=None, two=None, ford=None, danger=False, path=2.5, exp=True):
  one = one or lead(d)
  return s.step(active, gap, v, one, two or lead(status=False), one.dRel + .8 if ford is None else ford, danger, path, model, exp, mpc, *plan)


def on(**k):
  s = StopNear(DT)
  for _ in range(40):
    out = step(s, **k)
  assert s.why == "" and out[0] > -0.6, (s.why, out)
  return s


# ---------------------------------------------------------------- when

def test_it_needs_the_same_standing_car_for_half_a_second_and_comes_without_a_step():
  s, a = StopNear(DT), [-0.9]
  for i in range(40):
    a.append(step(s)[0])
    assert (a[-1] == -0.9) == (i < 9), i
  assert max(np.diff(a)) <= 2.0 * DT + 1e-9 and a[-1] > -0.1


@pytest.mark.parametrize("why, k", [
  ("noLead", dict(one=lead(status=False))), ("far", dict(d=12.1, path=7.)), ("leadMoves", dict(one=lead(v=.51))), ("leadMoves", dict(one=lead(v=-.31))),
  ("notSure", dict(one=lead(p=.89))), ("side", dict(one=lead(y=.75))), ("side", dict(one=lead(y=-.75))),
  ("notFinite", dict(d=math.nan)), ("notFinite", dict(two=lead(math.nan))), ("noFord", dict(ford=math.nan)), ("fordNearer", dict(ford=6.9)),
  ("mpcBrakes", dict(mpc=-1.01)), ("mpcBrakes", dict(mpc=math.nan)),
  ("path", dict(path=1.5)), ("path", dict(path=8.6)), ("path", dict(path=math.nan)),   # 8 m: the model stops 8 m before the car; or not for it
  ("off", dict(active=False)), ("speed", dict(v=2.51)), ("speed", dict(v=.29)), ("speed", dict(v=math.nan)),
  ("setting", dict(gap=4)), ("setting", dict(gap=None)), ("setting", dict(gap=True)), ("setting", dict(gap=1.0)),
  ("danger", dict(danger=True)), ("modelBrakes", dict(model=-1.41)), ("modelBrakes", dict(model=math.nan))])
def test_else_the_plan_is_today_s(why, k):
  s = StopNear(DT)
  for _ in range(60):
    assert step(s, **k) == PLAN
  assert s.why == why and s.a is None


@pytest.mark.parametrize("why, k", [
  ("modelBrakes", dict(model=-1.41)), ("modelFalls", dict(model=-1.)), ("danger", dict(danger=True))])
def test_the_model_and_a_danger_have_the_brake_at_once_and_until_the_truck_drives_again(why, k):
  s = on(model=-0.5)
  assert step(s, **k) == PLAN
  for t in range(120):   # one bad message, a short gas tap, a standstill or the end of the danger do not give it back
    assert step(s, model=-0.5, active=t % 30 > 5, v=0. if t > 90 else 1.) == PLAN
  step(s)
  assert s.why == why
  step(s, v=2.6)
  for _ in range(40):
    step(s)
  assert s.why == ""


@pytest.mark.parametrize("k", [
  dict(ford=6.9), dict(ford=math.nan), dict(one=lead(v=.6)), dict(one=lead(v=-.4)), dict(one=lead(y=.8)), dict(mpc=-1.1), dict(active=False)])
def test_else_the_plan_has_the_brake_back_at_once(k):
  assert step(on(), **k) == PLAN


def test_a_slow_fall_of_the_model_ends_it_too():
  s = on(model=-0.9)
  for i in range(20):
    step(s, model=-0.9 - .028 * (i + 1))   # to -1.45 in 1 s: a small answer to a person
  assert s.why == "modelFalls"


def test_the_model_counts_in_chill_too_and_across_the_switch():
  s = on(model=-0.5, exp=False)
  step(s, model=-1.)
  assert s.why == "modelFalls"


def test_nan_does_not_blind_it():
  s = on(model=-0.5)
  for _ in range(3):
    step(s, active=False, model=math.nan)
  step(s, model=-1.)
  assert s.why == "modelFalls"
  s = StopNear(DT)
  step(s, v=3., model=math.nan)
  for _ in range(15):
    step(s, model=-0.5)
  step(s, model=-1.)
  assert s.why == "modelFalls"


def test_nothing_is_charged_while_not_active():
  s = StopNear(DT)
  for _ in range(60):
    step(s, active=False, exp=False, v=0.)
  assert (s.seen_s, s.sure_s, s.lost_s, len(s.wishes)) == (0., 0., 0., 0)
  go = (0.5, False, False)
  assert step(s, exp=False, v=0., one=lead(status=False), plan=go) == go, "no brake on an empty road"
  assert [step(s)[0] for _ in range(9)] == [-0.9] * 9


def test_the_lead_plan_bounds_it():
  assert step(on(mpc=-.99), mpc=-.99)[0] == pytest.approx(-.39)


def test_the_nearest_of_the_two_leads_and_ford_counts():
  for k in (dict(two=lead(3.9), d=5.), dict(one=lead(4.8), ford=3.9), dict(one=lead(3.9))):
    s = StopNear(DT)
    out = [step(s, v=.5, path=1., **k) for _ in range(40)][-1]
    assert s.why == "" and out[0] == pytest.approx(.8 * (math.sqrt(.24) - .5) - .4), k


def test_the_recorded_falls_of_the_model_do_not_end_it():
  s = on(model=-0.8)
  for i in range(20):
    step(s, model=-0.8 - .018 * (i + 1))
  assert s.why == ""


def radard(n, seen=lambda i: False):
  """The leads that radard makes when the model does not see the car: its own filter, no lead at 0.5 or less."""
  f = FirstOrderFilter(1., .2, DT)
  probs = [f.update(.99 if seen(i) else 0.) for i in range(n)]
  return [lead(4., p=p, status=p > .5) for p in probs]


@pytest.mark.parametrize("exp, v", [(True, .5), (False, .5), (False, 0.)])
@pytest.mark.parametrize("flicker", [False, True])
def test_a_lost_car_is_braked_for_and_the_truck_stays_for_3_s(exp, v, flicker):
  go = (0.5, False, False)
  s = on(d=4., path=1., v=.5, exp=exp)
  for _ in range(20):
    step(s, d=4., path=1., v=v, exp=exp)
  L = radard(70, seen=lambda i: flicker and i in (6, 30))
  assert 1 <= sum(x.status for x in L[:4]) <= 3
  if flicker:   # the raw lead is there for one tick, and radard shows it when its filter is high enough
    L[30] = lead(4.)
  bad = 12 if flicker else -1   # and one bad message, which costs 1 s of it
  a = [step(s, one=x, v=v, exp=exp, path=1., plan=go, active=i != bad) for i, x in enumerate(L)]
  end = 38 if flicker else 58
  assert all(x[0] <= -1. + 1e-9 for i, x in enumerate(a[:end]) if i > 10 and not 0 < bad <= i < bad + 7)
  assert all(x[1] for i, x in enumerate(a[:end]) if i != bad)
  assert a[-1] == go


def test_the_hold_ends_when_the_car_is_there_again_or_the_driver_acts():
  go = (0.5, False, False)
  s = on(exp=False)
  for i in range(30):
    a = step(s, exp=False, plan=go, v=.5, one=lead(status=False) if i < 10 else lead(v=1.))
    assert (a == go) == (i >= 19), i
  assert step(s, exp=False, plan=go, v=.5, one=lead(status=False)) == go, "it drove off and is gone"
  s = on(exp=False)
  step(s, exp=False, one=lead(status=False))
  for _ in range(4):
    step(s, exp=False, active=False, one=lead(status=False))
  assert step(s, exp=False, plan=go, one=lead(status=False)) == go


def test_at_rest_in_experimental_the_model_holds_as_today():
  go = (0.5, False, False)
  s = on()
  step(s, v=0.)
  assert step(s, v=0., plan=go, one=lead(status=False)) == go


def test_another_car_in_front_must_be_seen_for_half_a_second():
  s = on(d=8.5)
  why = [(step(s, d=6., path=1.), s.why)[1] for _ in range(11)]
  assert why == ["jump"] + ["wait"] * 9 + [""]


def test_nearer_than_the_target_it_brakes_and_stops():
  s = on(d=3.7, v=.5, path=1.)
  a, stop, _ = step(s, d=3.55, v=.5, path=1., plan=(-0.1, False, False))
  assert stop and a == pytest.approx(-0.8)
  assert step(s, d=3.55, v=.7, path=1.)[1] is False and step(s, d=3.55, v=.7, path=1., plan=(-.1, True, False))[1] is True
  assert not step(on(d=4.5, v=.5, path=1.), d=4.5, v=.5, path=1., plan=(-.9, True, True))[1]


def test_another_car():
  assert lp.LongitudinalPlanner(tesla_cp()).stopnear is None
  assert lp.LongitudinalPlanner(lightning_cp(alpha_long=False)).stopnear is None
  assert lp.LongitudinalPlanner(lightning_cp()).stopnear is not None


# ---------------------------------------------------------------- closed loop: real planner and LongControl, creep braking, 0.15 s delay and 0.2 s lag

def follow(v, d, vl):
  return float(np.clip(.25 * (d + vl * vl / 5 - 7.5 - 1.3 * v - v * v / 5) + .5 * (vl - v), -3.5, 1.))


def wish(v, d, vl, big):
  """The driving model: it wants to stand 7.5 m behind the car, near it with the braking that the recordings show."""
  if vl > .5:
    return follow(v, d, vl)
  near = (1.2 if big else .95) * np.interp(d, [4, 8, 12], [1., .9, .5]) * np.interp(v, [0, 1], [.2, 1.])
  return -float(min(3.5, np.interp(v, [2.5, 4], [near, v * v / (2 * max(d - 7.5, .5))])))


def drive(v0, d0, gap=1, old=False, exp=True, big=True, secs=30, v_lead=lambda t: 0., err=lambda t: 0., seen=lambda t: True, person=99., spoil=None, ford=.8,
          line=0.):
  cp = lightning_cp()
  pl = Plant(lead_relevancy=True, speed=v0, distance_lead=d0, e2e=exp, radar_track=True)
  q, lc = lp.LongitudinalPlanner(cp, init_v=v0), LongControl(cp)
  q._stopgo_mem = Mem(gap=gap)
  if old:
    q.stopnear = None
  c, sent, out = NS(v=v0, a=0., d=d0, t=0., m=wish(v0, d0, 0., big)), collections.deque([0.] * 15, maxlen=16), []
  prob = FirstOrderFilter(1., .2, DT)   # as radard

  class Hook:
    output_a_target, output_should_stop, fcw = 0., False, False

    def update(self, sm):
      p = prob.update(.99 if seen(c.t) else 0.)
      for x in (sm['radarState'].leadOne, sm['radarState'].leadTwo):
        x.status, x.modelProb, x.dRel = p > .5, float(p), float(max(0., c.d + err(c.t)))
      w = -2.5 if c.t > person else wish(c.v, c.d + err(c.t) - (line and line - 7.5), v_lead(c.t), big) if seen(c.t) else -min(c.v, 1.)
      c.m += (w - c.m) * .2
      sm['modelV2'].action.desiredAcceleration, sm['modelV2'].action.shouldStop = float(c.m), bool(c.v < .5 and c.m < .1)
      # the end of the path as recorded: 5 m at 2.5 m/s, 2.5 at 1.5, 1.5 at 1
      sm['modelV2'].position.x = [float(40. if c.m > -.05 else c.v**2 / (2 * max(-c.m, .3)) + .8 * c.v)]
      sm['carState'].aEgo, sm['selfdriveState'].enabled, sm['selfdriveState'].state = float(c.a), True, 'enabled'
      sm['carStatePnw'] = custom.CarStatePnw.new_message(fordLeadDist=float(c.d + ford))
      q.update(spoil(sm) if spoil else sm)
      self.fcw = q.fcw
  pl.planner = Hook()
  for _ in range(round(secs / DT)):
    pl.speed, pl.distance, pl.distance_lead = c.v, 0., c.d
    vl = float(v_lead(c.t))
    pl.step(vl, v_cruise=max(v0, 8.))
    for _ in range(5):
      cs = NS(vEgo=c.v, aEgo=c.a, brakePressed=False, cruiseState=NS(standstill=False))
      sent.append(apply_creep_compensation(float(lc.update(True, cs, q.output_a_target, q.output_should_stop, (-3.5, 2.))), c.v))
      c.a = 0. if c.v <= 0. and sent[0] < .6 else c.a + (sent[0] - c.a) * .05
      c.v = max(0., c.v + c.a * .01)
      c.d += (vl - c.v) * .01
      c.t += .01
    out.append((c.t, c.d, c.v, q.output_a_target, c.a, pl.planner.fcw))
  return np.array(out)


@pytest.mark.parametrize("gap, rest", [(1, 3.9), (2, 5.3), (3, 6.7)])
@pytest.mark.parametrize("exp, big", [(True, True), (True, False), (False, False)])
def test_the_stop_by_the_setting_is_the_same_for_both_models_and_chill(gap, rest, exp, big):
  o = drive(13.9, 116., gap=gap, exp=exp, big=big, secs=36)
  assert o[-1, 2] == 0. and o[:, 1].min() == pytest.approx(rest, abs=.25) and not o[:, 5].any()
  moves = o[:-1, 2] > .32   # slower: the controller holds the truck by itself (stopping)
  assert np.abs(np.diff(o[:, 3])[moves]).max() < .16


def test_setting_4_and_everything_above_2_5_mps_are_today_s():
  assert np.array_equal(drive(8.3, 45., gap=4, secs=20), drive(8.3, 45., gap=4, secs=20, old=True))
  new, old = drive(22.2, 241., secs=30), drive(22.2, 241., secs=30, old=True)
  fast = old[:, 2] > 2.6
  assert fast.sum() > 200 and np.array_equal(new[fast], old[fast])


class Sm(dict):
  """The plant's messages, one of them not alive or not valid."""
  def __init__(self, sm, kind, service):
    super().__init__(sm)
    self.alive, self.valid = sm.alive, sm.valid
    getattr(self, kind)[service] = False
    self.freq_ok = self.seen = self.updated = self.valid


def change(service, field, value):
  def f(sm):
    setattr(sm[service], field, value)
    return sm
  return f


@pytest.mark.parametrize("spoil", [
  change('carState', 'gasPressed', True), change('carState', 'brakePressed', True), change('controlsState', 'forceDecel', True),
  change('controlsState', 'longControlState', 'off'), change('selfdriveState', 'state', 'softDisabling'),
  change('carState', 'stockAeb', True), change('carState', 'stockFcw', True), change('carStatePnw', 'fordObstacle', True),
  lambda sm: [sm['modelV2'].meta.__setattr__('hardBrakePredicted', True), sm][1],
  *(lambda sm, k=k, x=x: Sm(sm, k, x) for k in ("alive", "valid") for x in ("radarState", "carState", "modelV2", "controlsState", "selfdriveState"))])
def test_the_planner_asks_only_while_openpilot_controls_the_speed_and_all_inputs_are_good(spoil):
  new, old = (drive(2.4, 10., secs=4, exp=False, spoil=spoil, old=old) for old in (False, True))
  assert np.array_equal(new, old)
  assert not np.array_equal(drive(2.4, 10., secs=4, exp=False), old)


@pytest.mark.parametrize("spoil", [
  change('carStatePnw', 'fordLeadDist', math.nan), lambda sm: Sm(sm, "valid", "carStatePnw"), lambda sm: Sm(sm, "alive", "carStatePnw")])
def test_without_ford_s_lead_object_nothing_changes(spoil):
  assert np.array_equal(*(drive(2.4, 10., secs=4, exp=False, spoil=spoil, old=old) for old in (False, True)))


def test_the_crash_count_of_the_lead_plan_ends_it():
  q = lp.LongitudinalPlanner(lightning_cp())
  asked = []
  q.stopnear.step = lambda *k: asked.append(k[6]) or k[-3:]
  sm = {}
  pl = Plant(lead_relevancy=True, speed=2., distance_lead=9.)
  pl.planner = NS(update=lambda m: sm.update(m=m), output_a_target=0., output_should_stop=False, fcw=False)
  pl.step(0.)
  for q.mpc.crash_cnt in (0, 1):
    q._stopnear_step(sm['m'], 2., True, True, 0., *PLAN)
  assert asked == [False, True]


def test_an_exception_is_logged_once_and_ends_the_rule_for_the_drive(monkeypatch):
  logs = []
  monkeypatch.setattr(lp.cloudlog, "exception", logs.append)
  monkeypatch.setattr(StopNear, "step", lambda *a: 1 / 0)
  new, old = (drive(2.4, 10., secs=4, exp=False, old=old) for old in (False, True))
  assert np.array_equal(new, old) and len([x for x in logs if "stopnear2pnw" in x]) == 1


@pytest.mark.parametrize("beyond", [10., 12.])
def test_a_stop_for_a_line_with_a_car_well_beyond_it_is_today_s(beyond):
  new, old = (drive(13.9, 116., line=beyond, secs=30, old=old) for old in (False, True))
  assert np.array_equal(new, old) and new[-1, 2] == 0.


def test_an_unknown_setting_is_today_s():
  assert np.array_equal(drive(2.4, 10., secs=4, gap=None), drive(2.4, 10., secs=4, gap=None, old=True))


def test_without_a_lead_nothing_changes():
  new, old = (drive(8.3, 45., secs=20, seen=lambda t: False, old=old) for old in (False, True))
  assert np.array_equal(new, old)


@pytest.mark.parametrize("k, least", [
  (dict(err=lambda t: 2.), 1.8), (dict(err=lambda t: 2. if t < 9 else 0.), 3.5),
  (dict(seen=lambda t: not 9.5 < t < 11, exp=False), 3.5), (dict(seen=lambda t: not 20 < t < 21.5, exp=False), 3.5),
  (dict(seen=lambda t: not 11.3 < t < 12.8), 3.5),
  (dict(v_lead=lambda t: max(0., 8.3 - 3.5 * max(0., t - 2))), 3.5)])
def test_a_wrong_lost_or_hard_braking_lead(k, least):
  o = drive(8.3, 16. if "v_lead" in k else 45., **k)
  assert o[:, 1].min() > least and not o[:, 5].any()


def test_a_person_steps_in_between():
  o = drive(8.3, 45., person=9.5, secs=15, big=False)
  before = o[o[:, 0] < 9.5][-1]
  assert before[2] > .7 and before[1] - o[-1, 1] < .8     # it rolled up, and stops within 0.8 m


def test_it_starts_behind_a_leaving_car_not_earlier_than_today():
  go = lambda old: next(t for t, _, v, *_ in drive(8.3, 45., secs=26, old=old, v_lead=lambda t: min(8., max(0., t - 20))) if t > 20 and v > .3)  # noqa: E731
  assert go(False) >= go(True)
