"""followgap2pnw: steady following behind a moving car. The numbers are written out here on purpose, not taken from the module."""
import json
import math
import os
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import custom, messaging
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib import followgap_pnw as fg
from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.selfdrive.controls.lib.followgap_pnw import FollowGap, need
from openpilot.selfdrive.controls.lib.pnw_vehicle import TRUCK_GAPS, gap_to_t
from openpilot.selfdrive.controls.lib.tests.stopgo_sim import make_cp as tesla_cp
from openpilot.selfdrive.controls.lib.tests.test_fordgap_pnw import DT, lightning_cp


def lead(d=43.5, v=30., a=0., y=0., p=1., present=True):
  return NS(present=present, dRel=d, vLead=v, aLeadK=a, yRel=y, modelProb=p)


NONE = lead(present=False)
GOOD = dict(enabled=True, active=True, danger=False, v_ego=30., v_cruise=33., capped=False, leads=(lead(), NONE), path_y=0.,
            t_follow=1.25, a_model=0., a_before=0., a_old=0.)


def step(f, **k):
  return f.step(**(GOOD | k))


def on(**k):
  f = FollowGap(DT)
  got = [step(f, **k) is not None for _ in range(12)]
  assert got == [False] * 9 + [True] * 3, "half a second first"
  return f


# ---------------------------------------------------------------- when

@pytest.mark.parametrize("why, k", [
  ("off", dict(active=False)), ("danger", dict(danger=True)),
  ("speed", dict(v_ego=15.9)), ("need", dict(leads=(lead(15.), NONE))), ("noLead", dict(leads=(NONE, NONE))),
  ("need", dict(leads=(lead(35., 24.), NONE))), ("need", dict(leads=(lead(), lead(35., 24.)))), ("need", dict(leads=(lead(9., 29.), NONE))),
  ("need", dict(leads=(lead(35., 30., a=-3.), NONE))), ("modelBrakes", dict(a_model=-.31)),
  ("cap", dict(v_cruise=29.4)), ("cap", dict(v_cruise=30.4, capped=True)),
  ("notSure", dict(leads=(lead(p=.89), NONE))), ("notSure", dict(leads=(lead(y=1.6), NONE))), ("notSure", dict(path_y=1.6)),
  ("far", dict(leads=(lead(106.), NONE))),
  *(("notFinite", k) for x in (math.nan, math.inf) for k in (
    dict(v_ego=x), dict(v_cruise=x), dict(t_follow=x), dict(a_model=x), dict(a_before=x), dict(path_y=x),
    dict(leads=(lead(x), NONE)), dict(leads=(lead(v=x), NONE)),
    dict(leads=(lead(a=x), NONE)), dict(leads=(lead(y=x), NONE)), dict(leads=(lead(p=x), NONE)), dict(leads=(lead(), lead(x)))))])
def test_when_the_old_plan_acts(why, k):
  f = FollowGap(DT)
  assert all(step(f, **k) is None for _ in range(40)) and f.why == why
  f = on()
  if why == "notSure":   # only to start: leaving here gave brake requests that nothing asked for
    assert step(f, **k) is not None and f.on
  else:
    assert step(f, **k) is None and f.why == why, "at once"


FLASH = dict(leads=(lead(d=43.5, v=30., a=-3.1), NONE))   # the camera reads hard braking for a moment: need 0.8


@pytest.mark.parametrize("between, seconds, back", [
  (FLASH, .05, True), (FLASH, .4, True), (FLASH, .55, False),
  (dict(leads=(lead(43.5, 22.), NONE)), .05, False),   # a real need
  (dict(leads=(NONE, NONE)), .05, False), (dict(danger=True), .05, False), (dict(active=False), .05, False), (dict(v_cruise=29.), .05, False),
  (dict(a_model=-.4), .05, False), (dict(enabled=False), .05, False)])
def test_a_short_harmless_drop_out(between, seconds, back):
  assert .45 < need(30., FLASH["leads"][0]) < .9
  f = on()
  assert all(step(f, **between) is None for _ in range(round(seconds / DT)))
  assert (step(f) is not None) is back
  f = on()
  step(f, **between)
  assert step(f, leads=(lead(33.), NONE)) is None, "another car"
  f = on()
  step(f, **between)
  assert (step(f, leads=(lead(p=.8, y=1.8), NONE)) is not None) is (back or seconds > .5), "not sure for a moment"


@pytest.mark.parametrize("also", [dict(a_model=-.4), dict(v_cruise=29.), dict(leads=(lead(d=106., a=-4.8), NONE))])
def test_no_quick_way_back_when_need_is_not_the_only_reason(also):
  f = on(leads=(lead(104.), NONE))
  assert step(f, **(dict(leads=(lead(104., a=-4.8), NONE)) | also)) is None and .45 < f.need < .9 and f.why not in ("", "need")
  assert step(f, leads=(lead(104.), NONE)) is None, "the wait"


def test_not_sure_does_not_count_at_the_end_of_the_quick_way_back():
  f = on()
  for _ in range(10):
    step(f, **FLASH)
  assert step(f, leads=(lead(p=.8, y=1.8), NONE)) is None and f.why == "notSure"


def ticks_to_old_plan(leads, **tune):
  f = on()
  f.tune |= tune
  return next((n for n in range(100) if step(f, leads=leads) is None), None)


@pytest.mark.parametrize("ld, tick", [
  (lead(34., 30., a=-2.2), 23),      # new braking: 0.5 s of it counts, and one step more with each step. need() passes 0.45 at 1.69 s
  (lead(34., 30., a=-1.0), None),    # 2 s of it asks for 0.12
  (lead(43.5, 30., a=-2.5), 0),      # hard
  (lead(29.9, 30., a=-2.), 0),       # near
  (lead(43.5, 22.7, a=-.6), 0)])     # contact in under 6 s
def test_new_braking_counts_more_the_longer_it_lasts(ld, tick):
  got = ticks_to_old_plan((ld, NONE))
  assert got == ticks_to_old_plan((lead(), ld)) == tick
  if tick:
    f = on()
    for _ in range(5):    # read for less than that and then not for as long, again and again: never
      assert all(step(f, leads=(ld, NONE)) is not None for _ in range(tick)) and all(step(f, leads=(lead(34.), NONE)) is not None for _ in range(tick))


def handoff(gap_every, lead_s, v=30., d=35., a=-1.6):
  """s until the plan of before acts, behind a car that really brakes, while one step of 0.05 s each gap_every reads no braking."""
  f = on(leads=(lead(d, v), NONE))
  f.tune["lead_s"] = lead_s
  v_ego, v_lead = v, v
  for n in range(100):
    v_lead += a * DT
    d += (v_lead - v_ego) * DT
    read = -.49 if gap_every and n % gap_every == gap_every - 1 else a
    plan = step(f, v_ego=v_ego, leads=(lead(d, v_lead, a=read), NONE))
    if plan is None:
      return n * DT
    v_ego += plan * DT
  raise AssertionError("never")


def test_one_step_without_braking_does_not_start_the_time_again():
  clean, gaps = handoff(0, .5), handoff(10, .5)
  assert clean <= gaps <= clean + .15


def test_the_rule_does_not_take_over_in_the_middle_of_a_real_braking():
  """The plan of before brakes with 1.5 m/s2 behind a car that brakes with 1.8, and one step reads no braking."""
  f, v_ego, v_lead, d = on(leads=(lead(44., 30.), NONE)), 30., 30., 44.
  a, plans = 0., []
  for n in range(60):
    v_lead -= 1.8 * DT
    d += (v_lead - v_ego) * DT
    plan = step(f, v_ego=v_ego, leads=(lead(d, v_lead, a=-.49 if n == 40 else -1.8), NONE), a_before=a)
    plans.append(plan)
    a = plan if plan is not None else max(a - 2. * DT, -1.5)
    v_ego += a * DT
  off = next(n for n, x in enumerate(plans) if x is None)
  assert off < 38 and [n for n, x in enumerate(plans) if x is not None and n > off] == []


def test_it_does_not_start_while_the_plan_of_before_brakes():
  f = FollowGap(DT)
  for k in (dict(a_before=-.51), dict(a_old=-.51), dict(a_old=math.nan)):   # the last step or this one
    for _ in range(3):
      assert all(step(f, **k) is None for _ in range(20)) and f.why == "braking"
      assert step(f, a_before=-.49, a_old=-.49) is None and f.why == "wait", "one step is not enough"
  assert [step(f, a_before=-.49, a_old=-.49) is not None for _ in range(9)] == [False] * 8 + [True], "and one before"
  assert step(f, a_before=-.8, a_old=-.8) is not None, "it stays by its own rules"
  for k in (dict(a_before=-.51), dict(a_old=-.51)):
    f = on()
    step(f, **FLASH)
    assert step(f, **k) is None and f.why == "braking", "also not the quick way back"
    assert step(f) is None and f.why == "wait"


def test_a_lead_that_is_not_sure_is_never_credited():
  unsure = dict(leads=(lead(p=.6, y=2.5), NONE))
  f = on()
  step(f, **FLASH)
  for _ in range(9):
    assert step(f, a_before=-.8, **unsure) is None and f.sure_s == 0.
  assert step(f) is None


def test_the_gaps_of_the_file_in_the_planner(tmp_path, monkeypatch):
  """Ford's gap 1, the line of FORDGAP2PNW.md: from the first step on, with the toggle on, and still read after an error of the rule."""
  path = tmp_path / "followgap.json"
  monkeypatch.setattr(fg, "TUNING_PATH", str(path))
  assert drive(monkeypatch, v=34., ld=(50., 34.))[0].t_follow == pytest.approx(1.30 - 6 / 34)
  path.write_text('{"gap1": [1.57, 1.45, 1.38, 1.28, 1.03]}')
  for off in (b"0", b"1"):
    p, _ = drive(monkeypatch, v=34., ld=(50., 34.), off=off, seconds=DT)
    assert p.t_follow == pytest.approx(1.03 - 6 / 34)
  p.follow.fail()
  path.unlink()
  p.follow._read_t -= 1.0
  for _ in range(40):
    p.update(p.test_sm)
  assert p.follow.why == "error" and p.t_follow == pytest.approx(1.30 - 6 / 34)


def test_the_planner_gives_the_plan_of_this_step(monkeypatch):
  given, plans = [], []
  real, combine = FollowGap.step, lp.combine_stop_plan
  monkeypatch.setattr(FollowGap, "step", lambda self, *a: (given.append(a[-1]), real(self, *a))[1])
  monkeypatch.setattr(lp, "combine_stop_plan", lambda *a: (plans.append(combine(*a)), plans[-1])[1])
  drive(monkeypatch, ld=(40., 24.), seconds=1.)
  assert given == [float(p[0]) for p in plans] and min(given) < -.5


def test_the_time_goes_with_the_car():
  a, b = lead(30.), lead(42., a=-2.2)
  for before, after in (((a, b), (b, NONE)), ((b, NONE), (a, b))):   # the car between us leaves, or one cuts in
    f = on()
    for _ in range(20):
      step(f, leads=before)
    step(f, leads=after)
    assert max(t for _, t in f.braking) == pytest.approx(21 * DT)
  for lost in ((NONE, NONE), (lead(60., a=-2.2), NONE)):
    step(f, leads=(b, NONE))
    step(f, leads=lost)
    assert max(t for _, t in f.braking) <= DT
  for _ in range(200):
    step(f, leads=(b, NONE))
  assert f.braking[0][1] == pytest.approx(1.5), "not without a limit: it would count long after the braking"


def test_lead_s_from_the_file():
  braking = (lead(34., 30., a=-2.2), NONE)
  assert ticks_to_old_plan(braking, lead_s=2.0) == 0, "as before: in full at once"
  assert ticks_to_old_plan(braking, lead_s=0.3) == 27


def test_toggle_and_speed_band():
  f = FollowGap(DT)
  assert step(f, enabled=False) is None and f.why == "toggleUnreadable"
  f.enabled = False
  assert step(f, enabled=False) is None and f.why == "toggle"
  f = FollowGap(DT)
  assert [step(f, v_ego=17.9, leads=(lead(28., 18.), NONE)) for _ in range(20)] == [None] * 20 and f.why == "speed"
  assert step(on(), v_ego=16.1, leads=(lead(26., 16.), NONE)) is not None


def test_need():
  assert need(30., lead(60., 30.)) == need(30., lead(60., 35.)) == 0.
  assert need(30., lead(60., 25.)) == pytest.approx(25. / (2 * 40.))    # 60 m - 15 m (0.5 s) - 1 s of closing
  assert need(30., lead(60., 30., a=-2.)) == pytest.approx(16. / (2 * 41.))   # its braking goes on for 2 s
  assert need(30., lead(60., 30., a=2.)) == 0. and need(30., lead(16., 23.)) == need(30., lead(15., 31.)) == need(18., lead(10., 19.)) == math.inf
  assert need(30., lead(15.1, 31.)) == 0.


# ---------------------------------------------------------------- how hard

def settled(f, **k):
  a = 0.
  for _ in range(400):
    a = step(f, **(k | dict(a_before=a)))
  return a


def test_the_rule():
  assert settled(on()) == pytest.approx(.25 * .35, abs=1e-3)                                     # right gap, right speed
  assert settled(on(), leads=(lead(48.5, 30.), NONE)) == pytest.approx(.02 * 5 + .0875, abs=1e-3)
  assert settled(on(), leads=(lead(100., 29.), NONE)) == pytest.approx(.02 * 20 + .25 * (-1 + .35), abs=1e-3)   # far: closes gently
  assert settled(on(), leads=(lead(31., 29.8), NONE)) == pytest.approx(-.02 * 8 + .25 * .15, abs=1e-3)   # a car cut in: only 8 m count
  assert settled(on(), leads=(lead(31., 32.), NONE)) == settled(on(), leads=(lead(40., 34.), NONE)) == pytest.approx(0., abs=1e-3)   # too near: never speeds up
  assert settled(on(), leads=(lead(26., 30.), NONE)) == pytest.approx(-.02 * (8 + 100 * (1 - 26 / 30)) + .0875, abs=1e-3)   # under 1 s: more
  assert settled(on(), leads=(lead(43.5, 30., a=-1.2), NONE)) == pytest.approx(.25 * (.35 - 1.2), abs=1e-3)   # it brakes a little: eases off early
  assert settled(on(), leads=(lead(90., 34.), NONE), v_cruise=36.) == pytest.approx(.5, abs=1e-3)
  assert settled(on(), leads=(lead(90., 34.), NONE), v_cruise=31.) == pytest.approx(.35, abs=1e-3)       # toward the set speed
  assert settled(on(), leads=(lead(90., 34.), lead(43.5, 30.))) == pytest.approx(.0875, abs=1e-3)          # the nearer need of the two
  assert settled(on(), leads=(lead(90., 34.), NONE), a_model=-.2) == pytest.approx(.3, abs=1e-3)      # the model holds back more and more


def test_never_the_brakes_and_never_a_jump():
  f = on()
  a = settled(f, leads=(lead(48., 27.5), NONE))
  assert a == pytest.approx(-.35, abs=1e-3), "above the level of the brake bit"
  assert step(on(), a_before=.5, leads=(lead(48., 28.), NONE)) == pytest.approx(.5 - .6 * DT)
  assert step(on(), a_before=-1.) == pytest.approx(-1. + .6 * DT)


# ---------------------------------------------------------------- smoothfollow3pnw: the calm speed of the car ahead

FORD_GAP1, BUILT_IN_GAP1 = [1.57, 1.45, 1.38, 1.28, 1.03], [1.57, 1.45, 1.40, 1.36, 1.30]


def follow_a_steady_car(gap1, **tune):
  """4 min behind a car with 32 m/s. The camera reads it 0.35 too slow, with 0.3 m/s of noise in waves of 7 s.
  Returns accelerations and gaps of the last 2 min."""
  f = FollowGap(DT)
  f.tune |= tune
  t_follow = gap_to_t(gap1, 32.)
  v, d, a, out = 32., 6. + t_follow * 32., 0., []
  for n in range(round(240 / DT)):
    w = 2 * math.pi * n * DT / 7.
    car = lead(d, 31.65 + .3 * math.sin(w), a=.3 * 2 * math.pi / 7. * math.cos(w))
    a = step(f, v_ego=v, v_cruise=36., t_follow=t_follow, leads=(car, NONE), a_before=a) or 0.
    v += a * DT
    d += (32. - v) * DT
    out.append((a, d))
  assert f.on
  return [x[0] for x in out[2400:]], [x[1] for x in out[2400:]]


@pytest.mark.parametrize("gap1", [FORD_GAP1, BUILT_IN_GAP1])
def test_the_noise_of_the_camera_does_not_make_the_truck_surge(gap1):
  (before, d_before), (now, d_now) = follow_a_steady_car(gap1, calm_s=0.), follow_a_steady_car(gap1)
  assert max(before) - min(before) > .12 and max(now) - min(now) < .6 * (max(before) - min(before))
  assert sum(d_now) / len(d_now) == pytest.approx(sum(d_before) / len(d_before), abs=.3), "the same gap"


def test_the_calm_speed_is_bound_to_the_camera():
  f = on()
  for v in (27., 33.):   # 3 m/s slower or faster: 0.5 m/s of it stay out, at once
    step(f, leads=(lead(v=v), NONE))
    assert abs(f.calm[0][1] - v) == pytest.approx(.5)
  f = on()
  for _ in range(60):   # 3 s: two thirds of a small change
    step(f, leads=(lead(v=29.7), NONE))
  assert f.calm[0][1] == pytest.approx(29.7 + .3 * math.exp(-1.), abs=.01)


@pytest.mark.parametrize("a, above", [(0., .5), (-.4, .3), (-1., 0.), (-2., 0.)])
def test_a_car_that_brakes_is_not_read_faster_than_the_camera_reads_it(a, above):
  f = on()
  step(f, leads=(lead(v=28., a=a), NONE))
  assert f.calm[0][1] - 28. == pytest.approx(above)


@pytest.mark.parametrize("a", [-.8, -1.5, -2.4, -3.])
def test_the_hand_over_to_the_brakes_comes_in_the_same_step(a):
  """need() gets the speed of the camera, not the calm one"""
  def ticks(calm_s):
    f, v = on(), 30.
    f.tune["calm_s"] = calm_s
    for n in range(200):
      v += a * DT
      if step(f, leads=(lead(35., v, a=a), NONE)) is None:
        return n, f.need
  assert ticks(3.) == ticks(0.) is not None
  f = on(leads=(lead(35.), NONE))
  assert need(30., lead(35., 26.1)) > .45 > need(30., lead(35., 26.6))
  assert step(f, leads=(lead(35., 26.1), NONE)) is None and f.why == "need" and f.calm[0][1] == pytest.approx(26.6), "no 0.5 m/s of patience here"


def test_the_calm_speed_belongs_to_one_car():
  f = on()
  for _ in range(20):
    step(f, leads=(lead(43.5, 30.), lead(60., 25.)))
  step(f, leads=(lead(60., 25.3), NONE))   # the first one left: the other moves up, with its own calm speed
  assert 25. < f.calm[0][1] < 25.05 and f.calm[1] == (math.inf, 0.)
  step(f, leads=(lead(30., 27.), NONE))    # a new car: at once
  assert f.calm[0] == (30., 27.)


@pytest.mark.parametrize("v", [27., 33.])
def test_a_cut_in_within_8_m_is_at_most_calm_v_wrong(v):
  """it looks like the same car, so it gets that one's calm speed"""
  f = on()
  step(f, leads=(lead(36., v), NONE))
  assert abs(f.calm[0][1] - v) == pytest.approx(.5)


def smallest_gap_s(gap1, brake, **tune):
  """The car ahead goes from 34 to 22 m/s. Without the rule: a simple plan that brakes what need() asks for"""
  f = FollowGap(DT)
  f.tune |= tune
  v = v_lead = 34.
  d, a, old, out = 6. + gap_to_t(gap1, v) * v, 0., 0., []
  for n in range(round((30. + 12. / brake) / DT)):
    slows = n * DT > 10. and v_lead > 22.
    v_lead -= brake * DT * slows
    car, t_follow = lead(d, v_lead - .35, a=-brake * slows), gap_to_t(gap1, v)
    asks = need(v, car)
    want = -min(asks + .3, 3.5) if asks > .2 else max(-.5, min(.5, .03 * (d - 6. - t_follow * v) + .4 * (v_lead - v)))
    old += max(-2. * DT, min(2. * DT, want - old))
    a = step(f, v_ego=v, v_cruise=40., t_follow=t_follow, leads=(car, NONE), a_model=.3, a_before=a, a_old=old)
    a = old if a is None else a
    v += a * DT
    d += (v_lead - v) * DT
    out.append(d / v)
  return min(out)


@pytest.mark.parametrize("gap1", [FORD_GAP1, BUILT_IN_GAP1])
@pytest.mark.parametrize("brake", [.2, .25, .3, .35, .4])
def test_a_long_gentle_braking_does_not_shorten_the_gap(gap1, brake):
  """need() stays small here, so the rule is alone. The calm speed is 0.35 to 0.4 m/s above the camera's all the time"""
  assert smallest_gap_s(gap1, brake) >= smallest_gap_s(gap1, brake, calm_s=0.) - .02


def test_the_log_shows_the_calm_speed():
  f = on()
  step(f, leads=(lead(v=27.), NONE))
  assert f.status()["calm"] == 27.5
  step(f, leads=(NONE, NONE))
  assert f.status()["calm"] is None


@pytest.mark.parametrize("bad", [lead(v=math.nan), lead(d=math.nan), lead(v=math.inf), NONE])
def test_a_bad_value_does_not_stay_in_the_calm_speed(bad):
  f = on()
  assert step(f, leads=(bad, NONE)) is None and f.calm[0] == (math.inf, 0.)
  step(f, leads=(lead(v=29.), NONE))
  assert f.calm[0] == (43.5, 29.)


def test_calm_s_0_is_the_camera_itself():
  f = on()
  f.tune["calm_s"] = 0.
  for v in (29., 31., 30.2):
    step(f, leads=(lead(v=v), NONE))
    assert f.calm[0][1] == pytest.approx(v, abs=1e-9)


# ---------------------------------------------------------------- toggle and values on disk

class P:
  def __init__(self, path):
    self.path = str(path)

  def get_param_path(self, key):
    assert key == "DisableSteadyFollowing"
    return self.path


@pytest.fixture
def logs(monkeypatch, tmp_path):
  out = []

  def add(*a, **k):
    out.append(str(a[0]))

  monkeypatch.setattr(fg, "cloudlog", NS(error=add, warning=add, exception=add, event=add, info=add))
  monkeypatch.setattr(fg, "TUNING_PATH", str(tmp_path / "followgap.json"))
  monkeypatch.setattr(fg.time, "monotonic", lambda: logs_t[0])
  logs_t = [100.]
  return NS(out=out, t=logs_t, tuning=tmp_path / "followgap.json", toggle=tmp_path / "toggle")


@pytest.mark.parametrize("raw, want", [(b"0", True), (b"1", False), (b"", None), (b"x", None), (b"00", None), (None, None)])
def test_toggle_is_read_at_1_hz(logs, raw, want):
  if raw is not None:
    logs.toggle.write_bytes(raw)
  f = FollowGap(DT)
  f.read(P(logs.toggle))
  assert f.enabled is want and len(logs.out) == 1
  logs.toggle.write_bytes(b"1" if want else b"0")
  logs.t[0] += .9
  f.read(P(logs.toggle))
  assert f.enabled is want
  logs.t[0] += .2
  f.read(P(logs.toggle))
  assert f.enabled is (not want)


def test_values_from_the_file(logs):
  logs.toggle.write_bytes(b"0")
  f = FollowGap(DT)
  f.read(P(logs.toggle))

  def read(text):
    logs.out.clear()
    logs.t[0] += 1.
    if text is None:
      logs.tuning.unlink()
    else:
      logs.tuning.write_text(text)
    f.read(P(logs.toggle))
    return f.tune
  built_in = dict(f.tune)
  assert read(json.dumps({"a_min": -.45, "kv": 1})) == built_in | {"a_min": -.45} and "kv=1" in logs.out[0] and len(logs.out) == 2
  assert read(json.dumps({"a_min": -.45, "kv": 1})) == built_in | {"a_min": -.45} and logs.out == []   # logged once
  assert read('{"kd": NaN, "tau": true, "near_m": "5", "x": 1, "a_max": 0.5}') == built_in | {"a_max": .5}
  assert all(k in logs.out[0] for k in ("kd", "tau", "near_m", "x"))
  assert read('{"kd": 0.01}') == built_in and "creep" in logs.out[0], "the truck would creep up to a car"
  assert read('{"kd": 0.01, "kv": 0.12}') == built_in | {"kd": .01, "kv": .12}
  assert read('{"near_m": 2}') == built_in and "creep" in logs.out[0]
  assert read('{"calm_s": 0, "calm_v": 0.8}') == built_in | {"calm_s": 0., "calm_v": .8}
  assert read('{"calm_s": 6.1, "calm_v": 0.05}') == built_in and "calm_s" in logs.out[0] and "calm_v" in logs.out[0]
  assert read('{"lead_s": 2.0}') == built_in | {"lead_s": 2.} and read('{"lead_s": 0.2}') == read('{"lead_s": 2.1}') == built_in
  assert f.gaps == TRUCK_GAPS and read('{"stop_m": 6}') == built_in and "stop_m" in logs.out[0]
  gap1 = [1.6, 1.5, 1.4, 1.3, 1.1]
  assert read(json.dumps({"gap1": gap1, "a_max": .6})) == built_in | {"a_max": .6} and f.gaps == TRUCK_GAPS | {1: gap1}
  for bad, why in (([1.6, 1.5, 1.4, 1.3], "5 numbers"), ([1.6, 1.5, 1.4, 1.3, "1"], "5 numbers"), ([1.6, 1.5, 1.4, 1.3, True], "5 numbers"), (1.5, "5 numbers"),
                   ([1.6, 1.5, 1.4, 1.3, .97], "too short"), ([4.1, 4., 4., 4., 4.], "too long"), ([1.6, 1.5, 1.1, 1.3, 1.1], "fewer metres"),
                   ([1.6, 1.5, 1.45, 1.3, 1.1], "higher gap")):
    f._bad = ""   # the same text is logged once
    assert read(json.dumps({"gap1": bad, "a_max": .6})) == built_in | {"a_max": .6} and f.gaps == TRUCK_GAPS and why in logs.out[0], bad
  assert read('{"a_min": -0.51}') == built_in and read(None) == built_in, "no more than the motor may do"
  assert all(lo <= v <= hi for v, lo, hi in fg.TUNING.values()) and fg.TUNING["a_min"][1] == -.5


def test_a_file_that_cannot_be_read_keeps_the_last_good_values(logs, monkeypatch):
  logs.toggle.write_bytes(b"0")
  f, gap1 = FollowGap(DT), [2.2] * 5
  tune, gaps = f.tune | {"lead_s": 2.}, TRUCK_GAPS | dict.fromkeys(TRUCK_GAPS, gap1)
  good = json.dumps({"lead_s": 2.0} | {f"gap{n}": gap1 for n in TRUCK_GAPS})

  def read():
    logs.t[0] += 1.
    f.read(P(logs.toggle))

  def fifo():
    logs.tuning.unlink()
    os.mkfifo(logs.tuning)   # open() would wait for ever

  for bad in ("", good[:-5], "[1]", "3", "[" * 9000, good + " " * fg.MAX_BYTES, fifo):
    logs.tuning.write_text(good)
    read()
    assert (f.tune, f.gaps) == (tune, gaps)
    logs.out.clear()
    bad() if callable(bad) else logs.tuning.write_text(bad)
    read()
    read()
    assert (f.tune, f.gaps) == (tune, gaps) and len(logs.out) == 1 and "values of before" in logs.out[0], bad
    logs.tuning.unlink()
  logs.tuning.write_text(good)
  read()
  with monkeypatch.context() as m:
    m.setattr(fg, "TUNING_PATH", f"{logs.tuning}/x")   # NotADirectoryError
    read()
  assert (f.tune, f.gaps) == (tune, gaps), "an error is not a deleted file"


# ---------------------------------------------------------------- in the planner

class SM(dict):
  def __init__(self, **k):
    super().__init__(k)
    self.valid, self.alive = dict.fromkeys(k, True), dict.fromkeys(k, True)
    self.logMonoTime = dict.fromkeys(k, 0)


def drive(monkeypatch, cp=None, experimental=True, off=b"0", seconds=3., v=30., ld=(60., 30.), a_model=0., change=None, frames_old=0):
  """The real planner behind a car. Returns the planner and its plans."""
  with open(Params().get_param_path("DisableSteadyFollowing"), "wb") as f:
    f.write(off)
  monkeypatch.setattr(lp.LongitudinalPlanner, "_read_truck_gap", lambda self, *a, **k: 1)
  p = lp.LongitudinalPlanner(cp or lightning_cp(), init_v=v)
  radar = messaging.new_message('radarState').radarState
  radar.leadOne = dict(present=True, dRel=ld[0], vLead=ld[1], vLeadK=ld[1], vRel=ld[1] - v, aLeadK=0., aLeadTau=1.5, modelProb=.99)
  cs = messaging.new_message('carState').carState
  cs.vEgo, cs.vCruise = v, 33. * 3.6
  ss = messaging.new_message('selfdriveState').selfdriveState
  ss.enabled, ss.active, ss.personality, ss.state = True, True, 'aggressive', 'enabled'
  sdp = messaging.new_message('selfdriveStatePnw').selfdriveStatePnw
  sdp.experimentalMode = experimental
  ctl = messaging.new_message('controlsState').controlsState
  ctl.longControlState = 'pid'
  cc = messaging.new_message('carControl').carControl
  cc.longActive, cc.orientationNED = True, [0., 0., 0.]
  md = messaging.new_message('modelV2').modelV2
  T = lp.ModelConstants.T_IDXS
  md.position.x, md.position.y, md.velocity.x, md.acceleration.x = [v * t for t in T], [0.] * 33, [v] * 33, [0.] * 33
  md.orientationRate.z = [0.] * 33
  md.action.desiredAcceleration = a_model
  md.meta.disengagePredictions = dict(gasPressProbs=[1.] * 6, brakeDisengageProbs=[0.] * 6, steerOverrideProbs=[0.] * 6)
  sm = SM(radarState=radar, carState=cs, selfdriveState=ss, selfdriveStatePnw=sdp, controlsState=ctl, carControl=cc, modelV2=md,
          vehicleParameters=messaging.new_message('vehicleParameters').vehicleParameters, carStatePnw=custom.CarStatePnw.new_message(fordLeadDist=math.nan),
          radarStatePnw=messaging.new_message('radarStatePnw').radarStatePnw,
          mapdOut=NS(suggestedSpeed=0.), customReserved6=messaging.new_message('customReserved6').customReserved6)
  sm.valid['mapdOut'] = sm.alive['mapdOut'] = False
  jl = sm['customReserved6']
  if change:
    change(sm)
  out = []
  for k in range(int(seconds / DT)):
    md.frameId, jl.frameId = k + 5, k + 5 - frames_old
    p.update(sm)
    out.append(p.output_a_target)
  p.test_sm = sm
  return p, out


def test_the_planner_follows_the_rule(monkeypatch):
  p, a = drive(monkeypatch, a_model=-.1)
  assert p.follow.on and p.follow.status()["why"] == "" and a[-1] == pytest.approx(p.follow.a) and a[-1] > .1, "the weak hold-back of the model is left out"
  p, a = drive(monkeypatch, a_model=-.1, off=b"1")
  assert not p.follow.on and p.follow.why == "toggle" and a[-1] <= -.09


@pytest.mark.parametrize("why, k", [
  ("off", dict(experimental=False)), ("modelBrakes", dict(a_model=-1.)), ("need", dict(ld=(30., 20.))), ("speed", dict(v=15., ld=(25., 15.)))])
def test_the_old_plan_number_for_number(monkeypatch, why, k):
  p, a = drive(monkeypatch, **k)
  q, b = drive(monkeypatch, off=b"1", **k)
  assert p.follow.why == why and q.follow.why == "toggle" and a == b


@pytest.mark.parametrize("why, change", [
  ("off", lambda sm: sm.valid.update(modelV2=False)), ("off", lambda sm: sm.valid.update(selfdriveStatePnw=False)),
  ("off", lambda sm: sm.alive.update(radarState=False)),
  ("off", lambda sm: setattr(sm['carState'], 'gasPressed', True)), ("danger", lambda sm: setattr(sm['carState'], 'stockFcw', True)),
  ("danger", lambda sm: setattr(sm['modelV2'].meta, 'hardBrakePredicted', True)), ("danger", lambda sm: setattr(sm['modelV2'].action, 'shouldStop', True)),
  ("notSure", lambda sm: setattr(sm['modelV2'].position, 'y', [2.] * 33)), ("notFinite", lambda sm: setattr(sm['modelV2'].position, 'x', []))])
def test_the_inputs(monkeypatch, why, change):
  assert drive(monkeypatch, change=change, seconds=1.)[0].follow.why == why


@pytest.mark.parametrize("cut, k", [
  (True, {}), (False, dict(frames_old=1)), (False, dict(gone="alive")), (False, dict(gone="valid")), (False, dict(small=math.nan)),
  (False, dict(small=-math.inf)), (False, dict(big=False)), (False, dict(gone="message"))])
def test_a_cut_big_model_counts_as_the_small_one(monkeypatch, cut, k):
  """Neon: the big model wants 0.20, the small one -0.45, so modelV2 has -0.15. That is not under model_brakes, but the small one is"""
  def change(sm):
    sm['customReserved6'].big, sm['customReserved6'].cutSmall = k.get("big", True), k.get("small", -.45)
    if k.get("gone") == "message":   # as in a test harness that does not have it
      del sm['customReserved6']
      sm.alive['customReserved6'] = False
    elif "gone" in k:
      getattr(sm, k["gone"])['customReserved6'] = False
  p, a = drive(monkeypatch, a_model=-.15, change=change, frames_old=k.get("frames_old", 0))
  old = drive(monkeypatch, a_model=-.15, off=b"1")[1]
  if cut:
    assert p.follow.why == "modelBrakes" and a == old
  else:   # old, missing or not known: as before
    assert p.follow.on and a[-1] > old[-1] + .1


def test_the_mpc_starts_from_what_the_truck_does(monkeypatch):
  """Its own plan is not driven here. Left alone it would believe in a lower speed: a late collision warning, and a jump when it takes over"""
  p, a = drive(monkeypatch, ld=(31., 30.), seconds=6.)
  assert p.follow.on and p.v_desired_filter.x == 30. and p.a_desired == pytest.approx(a[-1])
  p.follow.step = lambda *a: None   # it lets go
  before = p.output_a_target
  p.update(p.test_sm)
  assert abs(p.output_a_target - before) < .45


@pytest.mark.parametrize("v_lead", [16.5, 18., 20., 30., 35.])
@pytest.mark.parametrize("fast, tune", [(1.5, {}), (.8, {}), (0., {}), (1.5, dict(near_m=2., kd=.022)), (1.5, dict(near_m=3., kd=.022))])
def test_a_camera_that_reads_the_car_too_fast_cannot_let_the_truck_creep_up(v_lead, fast, tune):
  """The camera reads the car `fast` faster than it is. The truck starts at 1.05 s and 1 m/s faster"""
  f = FollowGap(DT)
  f.tune.update(tune)
  assert not fg.creeps(f.tune)
  f.on, d, v, a = True, 1.05 * (v_lead + 1.), v_lead + 1., 0.
  for _ in range(int(120 / DT)):
    a = f.step(**(GOOD | dict(v_ego=v, v_cruise=v_lead + 6., leads=(lead(d, v_lead + fast), NONE), a_before=a)))
    assert a is not None, (f.why, d)
    v += a * DT
    d += (v_lead - v) * DT
    assert d > .7 * v   # it swings a little below at first
  assert abs(v - v_lead) < .2 and d >= .8 * v


@pytest.mark.parametrize("near_m", [2., 3., 8.])
def test_too_near_never_speeds_up_with_any_near_m(near_m):
  f = on()
  f.tune["near_m"] = near_m
  assert settled(f, leads=(lead(40., 34.), NONE)) <= 0.


def test_a_cap_near_our_speed_is_for_the_old_plan(monkeypatch):
  def curve(sm):
    sm['mapdOut'].suggestedSpeed, sm.valid['mapdOut'], sm.alive['mapdOut'] = 30.3, True, True
  assert drive(monkeypatch, change=curve)[0].follow.why == "cap"


def cap(v):
  def change(sm):
    sm['mapdOut'].suggestedSpeed, sm.valid['mapdOut'], sm.alive['mapdOut'] = v, True, True
  return change


def test_the_small_cut_far_before_a_curve_is_no_hand_over(monkeypatch):
  """VTSC takes 0.5 m/s off the set speed (33 here) at once. Near the set speed that switched the rule off and on within seconds (2027-01-01)"""
  p, a = drive(monkeypatch, v=32.2, ld=(60., 32.), change=cap(32.5))
  assert p.follow.on and a[-1] <= .35 * .3 + 1e-3, "the cap itself holds"
  p, _ = drive(monkeypatch, v=32.2, ld=(60., 32.), change=cap(32.35))
  assert p.follow.why == "cap"
  p, _ = drive(monkeypatch, v=32.9, ld=(60., 32.), change=cap(32.3))
  assert p.follow.why == "cap"


def test_a_fault_is_logged_and_ends_it(monkeypatch):
  out = []
  monkeypatch.setattr(lp.cloudlog, "exception", lambda *a, **k: out.append(a[0]))
  monkeypatch.setattr(FollowGap, "step", lambda *a: 1 / 0)
  p, a = drive(monkeypatch, a_model=-.1)
  assert p.follow.why == "error" and [x for x in out if "followgap2pnw" in x] == ["followgap2pnw: step FAILED, no steady following until the next drive"]
  assert a == drive(monkeypatch, a_model=-.1, off=b"1")[1]


@pytest.mark.parametrize("cp", [tesla_cp, lambda: lightning_cp(alpha_long=False)])
def test_no_other_car(monkeypatch, cp):
  """the Tesla, and the Lightning with Ford's own cruise: no rule, and the size of the small cap changes no number"""
  p, a = drive(monkeypatch, cp=cp(), v=32.2, ld=(45., 31.), change=cap(32.5))
  monkeypatch.setattr(lp, "SMALL_CAP", .1)
  q, b = drive(monkeypatch, cp=cp(), v=32.2, ld=(45., 31.), change=cap(32.5))
  assert p.follow is None and q.follow is None and a == b


# ---------------------------------------------------------------- bigdrive3pnw: a car that only the small model sees

CAR = dict(present=True, dRel=45., vRel=-10., vLead=20., vLeadK=20., aLeadK=0., aLeadTau=1.5, modelProb=.99)
TESLA = lp.car.CarParams.new_message(carFingerprint="TESLA_MODEL_S_HW3", brand="tesla", openpilotLongitudinalControl=True, longitudinalActuatorDelay=.5)


def small_lead(one=CAR, big=None):
  def change(sm):
    sm['modelV2'].big = True
    if big is None:
      sm['radarState'].leadOne = dict(present=False)
    sm['radarStatePnw'].smallOne = one
  return change


@pytest.mark.parametrize("cp", [None, TESLA])
@pytest.mark.parametrize("experimental", [False, True])
def test_a_car_that_only_the_small_model_sees_brakes_as_hard_as_one_of_the_big_model(monkeypatch, cp, experimental):
  k = dict(cp=cp, experimental=experimental, seconds=1.5)
  free = drive(monkeypatch, change=small_lead(dict(present=False)), **k)[1]
  p, alone = drive(monkeypatch, change=small_lead(), **k)
  both = drive(monkeypatch, ld=(45., 20.), change=small_lead(big=True), **k)[1]
  only_big = drive(monkeypatch, ld=(45., 20.), **k)[1]
  assert free[-1] > -.1 and alone[-1] < -2. and alone == pytest.approx(only_big) and both == pytest.approx(only_big)


@pytest.mark.parametrize("prob, warns", [(.99, True), (.8, False)])
def test_it_raises_the_collision_warning(monkeypatch, prob, warns):
  p, _ = drive(monkeypatch, experimental=False, seconds=.5, change=small_lead(CAR | dict(dRel=12., vLead=5., vLeadK=5., modelProb=prob)))
  assert p.fcw is warns


def test_a_far_small_lead_lets_go_of_nothing(monkeypatch):
  """The nearer obstacle of the two counts at every time, so no change from one to the other is a step."""
  near = drive(monkeypatch, ld=(45., 20.), experimental=False)[1]
  assert drive(monkeypatch, ld=(45., 20.), experimental=False, change=small_lead(CAR | dict(dRel=90., vLead=30.), big=True))[1] == near
  flicker = iter(range(1000))

  class Sm(SM):
    def __getitem__(self, k):
      v = super().__getitem__(k)
      if k == 'radarStatePnw':
        v.smallOne.dRel = 45.3 if next(flicker) % 2 else 44.7
      return v
  monkeypatch.setitem(globals(), "SM", Sm)
  a = drive(monkeypatch, ld=(45., 20.), experimental=False, change=small_lead(big=True))[1]
  assert max(abs(x - y) for x, y in zip(a[1:], a, strict=False)) <= max(abs(x - y) for x, y in zip(near[1:], near, strict=False)) + .1


def test_steady_following_looks_at_it_too(monkeypatch):
  """That rule drives in place of the MPC's plan."""
  p, a = drive(monkeypatch, a_model=-.1, change=small_lead(dict(present=False), big=True))
  assert p.follow.on and a[-1] > 0.
  p, a = drive(monkeypatch, a_model=-.1, change=small_lead(big=True))
  assert not p.follow.on and p.follow.why == "need" and a[-1] < -1.
