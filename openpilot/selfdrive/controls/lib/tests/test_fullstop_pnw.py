"""fullstop3pnw: no rolling stop. The numbers of the rolls are from our logs (docs/pnw/FULLSTOP2PNW.md)."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib import fullstop_pnw as fs
from openpilot.selfdrive.controls.lib import longitudinal_planner
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.lib.tests.stopgo_sim import make_cp
from openpilot.selfdrive.controls.lib.tests.test_fordgap_pnw import lightning_cp
from openpilot.selfdrive.controls.lib.tests.test_setspeed_shadow_pnw import DT, build_sm
from openpilot.selfdrive.controls.lib.tests.test_stopgo_pnw import logs  # noqa: F401

CLOCK = SimpleNamespace(now=0.0, monotonic=lambda: CLOCK.now, time=lambda: 1000.0 + CLOCK.now)


@pytest.fixture(autouse=True)
def clock(monkeypatch):
  CLOCK.now = 100.
  monkeypatch.setattr(longitudinal_planner, "time", CLOCK)


def step(f, v, a=.5, path=60., stop=False, a_plan=None, a_mpc=1.5, driver=False, steer=0., lead=math.inf, a_last=-1.):
  return f.step(driver, v, steer, lead, a, stop, path, a if a_plan is None else a_plan, a_mpc, a_last, DT)


def run(f, secs, v, **k):
  return [step(f, v, **k) for _ in range(round(secs / DT))]


def drove():
  f = fs.FullStop()
  run(f, 2., 8., a=-1., path=25.)
  return f


def stands():
  f = drove()
  run(f, .5, 1.8)
  assert f.state == "stop"
  step(f, 0.)
  assert f.state == "hold"
  return f


def test_a_roll_becomes_a_stop_a_second_of_standing_and_a_slow_start():
  f = drove()
  out = run(f, .1, 1.9) + run(f, .5, 1.8)
  assert out[1] == (.5, False) and out[2][0] < 0. and out[-1] == (fs.STOP_A, False) and f.state == "stop" and f.n == 1
  assert step(f, .29) == (fs.STOP_A, True)
  assert set(run(f, 1., 0.)) == {(fs.STOP_A, True)}
  out = run(f, 1., 0., a=.15)
  assert out[1:] == [(fs.GO_A, False)] * (len(out) - 1), "0.15 does not move the Tesla"
  assert step(f, 1.9, a=1.5) == (fs.GO_A, False)
  assert step(f, 3., a=1.5)[0] == pytest.approx(1.2)
  assert step(f, 5.1, a=1.5) == (1.5, False) and f.state == ""


def test_the_brake_comes_as_a_ramp_and_is_never_weaker_than_the_plan():
  f = drove()
  out = [a for a, _ in run(f, 1., 1.8, a=.3, a_last=.3)][2:]
  assert out[0] == pytest.approx(.3 - fs.RAMP * DT) and np.diff(out).min() >= -fs.RAMP * DT - 1e-9 and out[-1] == fs.STOP_A
  assert step(f, 1.5, a=-1.4) == (-1.4, False)


@pytest.mark.parametrize("name,k", [
  ("a car ahead", dict(lead=19.)), ("a turn", dict(steer=-46.)), ("the model stops by itself", dict(a=-.8, path=12.)),
  ("path not known", dict(a=-.8, path=math.nan)), ("too fast", dict(v=2.1))])
def test_no_action(name, k):
  f = drove()
  k = dict(v=1.8) | k
  assert {a for a, _ in run(f, 2., **k)} == {k.get("a", .5)} and f.n == 0, name


def test_one_tick_of_an_open_path_or_a_car_that_just_left_is_not_enough():
  f = drove()
  step(f, 1.8, a=-1., path=60.)
  run(f, .1, 1.7, a=-1., path=10.)
  run(f, .1, 1.7, a=-1., path=60.)
  assert f.n == 0
  f = drove()
  step(f, 1.8, lead=10.)
  run(f, .9, 1.8)
  assert f.n == 0
  run(f, .2, 1.8)
  assert f.n == 1


def test_the_drivers_foot_wins_and_the_stop_does_not_come_again():
  for state in ("stop", "hold", "go"):
    f = stands()
    if state == "stop":
      f = drove()
      run(f, .5, 1.8)
    elif state == "go":
      run(f, 1.1, 0.)
    assert f.state == state
    assert step(f, 1., driver=True, a_plan=.9) == (.9, False) and f.state == ""
    assert {a for a, _ in run(f, 5., 1.8)} == {.5} and f.n == 1, "not again after he let go"
    run(f, 1., 5.1)
    run(f, .5, 1.8)
    assert f.n == 2, "the next stop"


def test_a_stop_that_was_the_drivers_or_the_models_own_is_not_done_again():
  f = drove()
  step(f, 4., driver=True)
  run(f, 2., 1.8)
  assert f.n == 0, "a tap on the gas before"
  f = drove()
  run(f, 1., 0., a=-.1, path=3., stop=True)
  run(f, 2., 1.)
  assert f.n == 0, "it creeps on after a full stop"


def test_a_late_wish_to_go_is_a_slow_start_at_once():
  f = stands()
  run(f, 2., 0., a=-.1, path=5., stop=True)
  assert {a for a, _ in run(f, 1., 0., a=1.5)} == {fs.GO_A}


def test_engaging_at_walking_pace_does_nothing():
  f = fs.FullStop()
  run(f, 5., 1.5)
  f.off(0., False, 8.)
  assert f.n == 0 and {a for a, _ in run(f, 2., 1.5)} == {.5}


@pytest.mark.parametrize("name,k", [
  ("shouldStop", dict(stop=True)), ("the path ends near", dict(path=12.)), ("path not known", dict(path=math.nan)),
  ("the model brakes", dict(a=-.31, a_plan=.5)), ("the plan does not go", dict(a_plan=-.01)), ("no number", dict(a=math.nan, a_plan=.05))])
def test_no_push_when_the_model_stays(name, k):
  f = stands()
  out = run(f, 6., 0., **k)
  assert max(a for a, _ in out) <= .5 and fs.GO_A not in {a for a, _ in out} and f.state == "", name
  if k.get("stop"):
    assert {s for _, s in out} == {True}, "exactly today's stop"
    assert fs.GO_A not in {a for a, _ in run(f, 2., 0., a=.15)}, "a later start is not ours"


def test_the_start_ends_when_the_model_says_stop_again():
  f = stands()
  run(f, 1.1, 0.)
  assert f.state == "go"
  assert step(f, 1., a=-1., path=8.) == (-1., False)
  assert step(f, 0., a=-.1, path=2., stop=True) == (-.1, True) and f.state == "" and f.end == "modelStops"


def test_the_mpc_is_the_ceiling_of_the_start():
  f = stands()
  run(f, 1.1, 0.)
  assert step(f, 1., a_plan=.2, a_mpc=.2) == (.2, False)


def test_a_car_that_does_not_stop_is_given_up_and_logged(logs):  # noqa: F811
  f = drove()
  run(f, fs.STOP_MAX_S + .5, 1.)
  assert f.state == "" and f.end == "time" and sum("still rolls" in r.getMessage() for r in logs.records) == 1


# ---------------------------------------------------------------- the whole planner, LongControl and a simple car

def drive(cp, script, toggle=b"0", secs=14., tmp=None, lead=None, gas=(99., 99.), hook=None):
  """script(t, v, x) -> (the model's accel, its path end). Starts at 6 m/s. -> [(t, v, accel sent, shouldStop)], the planner"""
  p, lc = LongitudinalPlanner(cp, init_v=6.), LongControl(cp)
  p._stopgo_mem = None
  f = tmp / "DisableFullStop"
  f.write_bytes(toggle)
  p._params = SimpleNamespace(get_param_path=lambda k: str(f if k == "DisableFullStop" else tmp / "none"), get_bool=lambda k: False, get=lambda *a, **k: None)
  v, a, x, t0, out = 6., 0., 0., CLOCK.now, []
  for i in range(round(secs / DT)):
    t = i * DT
    CLOCK.now = t0 + t
    am, path = script(t, v, x)
    sm = build_sm(v_ego=v, a_model=am, should_stop=v < .3 and am < .1, plan_v=path / 10., lead=lead and (lead(t, x), -v))
    sm["modelV2"].position.y = [0.] * len(sm["modelV2"].position.x)
    sm["carState"].aEgo, sm["carState"].standstill = a, v < .01
    sm["carState"].gasPressed = pressed = gas[0] <= t < gas[1]
    sm["controlsState"].longControlState = lc.long_control_state
    sm["carStatePnw"] = messaging.new_message("carStatePnw").carStatePnw
    sm.alive = sm.alive | {"carStatePnw": True}
    sm.valid = sm.alive
    if hook:
      hook(p, sm, t)
    p.update(sm)
    for _ in range(5):
      u = float(lc.update(not pressed, sm["carState"], p.output_a_target, p.output_should_stop, (-3.5, 2.)))
      a += (u - a) * .01 / .2
      v = max(0., v + a * .01)
      a = max(a, 0.) if v == 0. else a
      x += v * .01
    out.append((t, v, p.output_a_target, p.output_should_stop))
  return out, p


def roll(t, v, x):
  """The Lightning at a stop sign, 2026-12-24: never slower than 1.6 m/s, the path is never closed."""
  return (-1.3 if v > 2.5 else -.5) if t < 4.5 else 1.2, 60. if v < 3. else 33.


CARS = [make_cp, lightning_cp]


@pytest.mark.parametrize("cp", CARS)
def test_the_car_stops_stands_and_goes_slowly(cp, tmp_path):
  old, _ = drive(cp(), roll, toggle=b"1", tmp=tmp_path)
  new, p = drive(cp(), roll, tmp=tmp_path)
  assert min(v for _, v, *_ in old) > .5, "control: today it rolls"
  still = [t for t, v, *_ in new if v < .05]
  assert 1. <= len(still) * DT <= 2.5 and p.full_stop.n == 1
  assert min(a for _, v, a, _ in new if v < 2.) >= -1.31, "not harder than the model braked"
  after = [(v, a) for t, v, a, _ in new if t > still[-1]]
  assert max(a for v, a in after if v < 2.) <= fs.GO_A + .01 and after[-1][0] > 2.


@pytest.mark.parametrize("cp", CARS)
def test_a_red_light_is_not_changed(cp, tmp_path):
  red = lambda t, v, x: (-.9 if v > .3 else -.05, max(0., 1. + v * 2.))  # noqa: E731
  old, new = (drive(cp(), red, toggle=t, tmp=tmp_path)[0] for t in (b"1", b"0"))
  assert old == new and new[-1][1] == 0. and new[-1][3]


@pytest.mark.parametrize("cp", CARS)
def test_a_light_that_is_red_after_all_holds_the_car(cp, tmp_path):
  """The path opens for a moment while the car rolls, then the model sees the red light again."""
  script = lambda t, v, x: (.5, 60.) if 3.5 < t < 4.5 else (-1.3 if v > .3 else -.05, 5.)  # noqa: E731
  out, p = drive(cp(), script, tmp=tmp_path)
  assert p.full_stop.n == 1 and p.full_stop.end == "modelStays"
  t_stop = next(t for t, v, *_ in out if v == 0.)
  assert all(v == 0. and s for t, v, _, s in out if t > t_stop + .1)


@pytest.mark.parametrize("cp", CARS)
def test_behind_a_car_nothing_changes(cp, tmp_path):
  old, new = (drive(cp(), roll, toggle=t, tmp=tmp_path, lead=lambda t, x: 14.)[0] for t in (b"1", b"0"))
  assert old == new


def test_the_gas_ends_it(tmp_path):
  _, p = drive(make_cp(), roll, tmp=tmp_path, gas=(4.4, 4.6))
  assert p.full_stop.n == 1 and p.full_stop.end == "driver"


@pytest.mark.parametrize("fault", ["experimental", "dead", "raises", "go"])
def test_faults_and_an_automatic_start_leave_todays_plan(fault, tmp_path, logs):  # noqa: F811
  began = []
  def hook(p, sm, t):
    if p.full_stop.state == "stop":
      began.append(t)
    if not began:
      return
    if fault == "experimental":
      sm["selfdriveStatePnw"].experimentalMode = False
    elif fault == "dead":
      sm.valid = sm.valid | {"radarState": False}
    elif fault == "raises":
      p.full_stop.step = None
    else:
      p._autostart_step = lambda *a: .6
  out, p = drive(make_cp(), roll, tmp=tmp_path, hook=hook)
  assert len(began) == 1 and min(v for _, v, *_ in out) > .5
  assert p.full_stop.end == ("" if fault == "raises" else "off")
  assert sum("fullstop3pnw: step FAILED" in r.getMessage() for r in logs.records) == (fault == "raises")


@pytest.mark.parametrize("toggle,on", [(b"0", True), (b"1", False), (b"", None), (b"x", None)])
def test_a_damaged_toggle_is_off_and_logged(toggle, on, tmp_path, logs):  # noqa: F811
  _, p = drive(make_cp(), roll, toggle=toggle, tmp=tmp_path)
  assert p.full_stop_on is on and p.full_stop.n == (on is True)
  assert sum("DisableFullStop unreadable" in r.getMessage() for r in logs.records) == (on is None)


def test_default_and_a_car_with_its_own_cruise():
  assert Params().get("DisableFullStop", return_default=True) is False
  cp = make_cp()
  cp.openpilotLongitudinalControl = False
  assert LongitudinalPlanner(cp).full_stop is None
