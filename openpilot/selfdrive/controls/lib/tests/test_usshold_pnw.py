"""usshold3pnw: the front ultrasonic sensors of the Tesla hold a start (docs/pnw/USSHOLD2PNW.md)."""
import math
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.controls.lib import usshold_pnw as uh
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.lib.pnw_vehicle import PnwVehicle
from openpilot.selfdrive.controls.lib.tests.stopgo_sim import make_cp
from openpilot.selfdrive.controls.lib.tests.test_fordgap_pnw import lightning_cp
from openpilot.selfdrive.controls.lib.tests.test_fullstop_pnw import DT, clock, drive, roll  # noqa: F401
from openpilot.selfdrive.controls.lib.tests.test_stopgo_pnw import lead, logs  # noqa: F401

INF, NAN = math.inf, math.nan


def run(h, secs, d, ld=None, v=0., active=True):
  """-> the ticks in which it holds."""
  return [h.step(active, v, d, ld, DT) for _ in range(round(secs / DT))]


@pytest.mark.parametrize("d,holds", [(.01, True), (2., True), (4.49, True), (4.5, False), (INF, False), (NAN, False)])
def test_something_close_holds_for_as_long_as_it_is_there(d, holds):
  h = uh.SonarHold()
  assert set(run(h, 60., d)) == {holds} and h.plan(.8, False) == ((0., True) if holds else (.8, False))


def test_it_never_brakes_more_and_never_starts():
  h = uh.SonarHold()
  run(h, 1., 2.)
  assert h.plan(-.7, True) == (-.7, True) and h.plan(-.7, False) == (-.7, True)
  run(h, 1., INF)
  assert h.plan(-.7, True) == (-.7, True)


@pytest.mark.parametrize("v", [.11, 1., 6., NAN])
def test_nothing_on_a_moving_car(v):
  assert not any(run(uh.SonarHold(), 5., 1., v=v))


def test_a_short_hole_keeps_the_hold_and_the_accelerator_ends_it_at_once():
  h = uh.SonarHold()
  run(h, 1., 2.)
  assert all(run(h, .45, INF)) and all(run(h, 1., 2.)) and run(h, .6, INF).index(False) * DT == pytest.approx(uh.CLEAR_S - DT)
  run(h, 1., 2.)
  assert not any(run(h, 1., 2., active=False))


@pytest.mark.parametrize("prob", [0., .9])
def test_a_standing_car_holds(prob):
  assert all(run(uh.SonarHold(), 30., 2.4, lead(d=2.6, vl=.27, radar=True, mp=prob)))


def test_a_car_that_drives_off_holds_nothing_also_when_the_radar_loses_it():
  h = uh.SonarHold()
  stands, leaves = lead(d=2.6, vl=0., radar=True, mp=.9), lead(d=3.2, vl=.3, radar=True, mp=.9)
  assert all(run(h, 5., 2.4, stands)) and not any(run(h, DT, 2.4, leaves))
  assert not any(run(h, uh.LEAVE_S - DT, 3.)) and all(run(h, 1., 3.)[1:]), "it is still there after that"
  run(h, DT, 2.4, leaves)
  assert all(run(h, 1., 2.4, stands)), "it stands again"


@pytest.mark.parametrize("ld", [lead(d=9., vl=5., radar=True, mp=.9), lead(d=2.6, vl=2., radar=True, mp=.3), SimpleNamespace(present=False)])
def test_what_is_not_the_car_that_we_stand_behind_frees_nothing(ld):
  h = uh.SonarHold()
  assert all(run(h, 10., 2.4, ld))


def test_a_reading_that_never_ends_at_speed_is_no_thing(logs):  # noqa: F811
  h = uh.SonarHold()
  run(h, 25., 1.5, v=20.)          # spray
  run(h, DT, INF, v=20.)
  run(h, 25., 1.5, v=20.)
  assert all(run(h, 60., 1.5)) and not h.stuck
  run(h, 5.1, 1.5, v=20.)          # it goes on: the time of standing does not count
  assert h.stuck and not any(run(h, 60., 1.5)) and sum("all the time at speed" in r.getMessage() for r in logs.records) == 1
  run(h, DT, INF)
  assert not h.stuck and all(run(h, 1., 1.5)) and sum("work again" in r.getMessage() for r in logs.records) == 1


def test_status_and_log(logs):  # noqa: F811
  h = uh.SonarHold()
  for _ in range(2):
    run(h, 1., 2.)
    h.plan(.5, False)
    h.plan(.5, False)
    assert h.status() == {"d": 2., "hold": True, "block": True, "n": h.n, "stuck": False}
    run(h, 1., INF)
  assert h.n == 2 and h.status()["d"] == 99. and not h.status()["block"]
  run(h, DT, NAN)
  assert h.status()["d"] is None


# ---------------------------------------------------------------- the whole planner, LongControl and a simple car

def light(t, v, x):
  """Red, green at 10 s."""
  return (1., 60.) if t >= 10. else (-1.3 if v > .3 else -.05, 5.)


def go(tmp_path, sonar, script=light, secs=16., ld=None, cp=None, auto=True, hook=None, **k):
  """sonar(t) -> m. ld(t) -> (dRel, vLead) or None. -> (time of the first movement after the stop, None = none; rows; planner)"""
  (tmp_path / "auto").write_bytes(b"0" if auto else b"1")

  def each(p, sm, t):
    old = p._params.get_param_path
    p._params.get_param_path = lambda key: str(tmp_path / "auto") if key == "DisableAutoStart" else old(key)
    sm["carStatePnw"].frontSonar = sonar(t)
    if ld and ld(t):
      sm["radarState"].leadOne = {'present': True, 'dRel': ld(t)[0], 'vLead': ld(t)[1], 'vRel': ld(t)[1] - sm["carState"].vEgo, 'vLeadK': ld(t)[1],
                                  'aLeadTau': 1.5, 'modelProb': .9, 'radar': True}
    if hook:
      hook(p, sm, t)
  out, p = drive((cp or make_cp)(), script, secs=secs, tmp=tmp_path, hook=each, **k)
  t0 = next(t for t, v, *_ in out if v == 0.)
  return next((t for t, v, *_ in out if t > t0 and v > .05), None), out, p


@pytest.mark.parametrize("auto", [True, False])
def test_a_green_light_with_something_close(tmp_path, auto):
  free, out, _ = go(tmp_path, lambda t: INF, auto=auto)
  assert 10. < free < 11.2
  held, out, p = go(tmp_path, lambda t: 2., auto=auto)
  assert held is None and all(s and a <= 0. for t, v, a, s in out if t > 10.) and p.sonar.n == 1
  assert not auto or p.autostart.n == 0 and p.autostart.why == "sonar"
  late, _, p = go(tmp_path, lambda t: 2. if t < 13. else INF, auto=auto)
  assert 13.5 <= late < 15. and (not auto or p.autostart.last == "green"), "the alert waited"


def test_the_way_to_the_stop_is_not_changed(tmp_path):
  old, new = (go(tmp_path, lambda t, d=d: d, secs=9.9)[1] for d in (NAN, 1.))
  assert old == new


@pytest.mark.parametrize("lost_at", [6., 9.])
def test_a_close_car_that_radar_and_camera_lost(tmp_path, lost_at):
  """The model wants to go from 10 s on: with the car lost at 6 s, the 4 s of autostart are over."""
  ld = lambda t: (3.2 if t > 5. else 25., 0.) if t < lost_at else None  # noqa: E731
  assert go(tmp_path, lambda t: NAN, ld=ld)[0] is not None, "control: today"
  assert go(tmp_path, lambda t: 3., ld=ld)[0] is None


def test_a_car_that_pulls_away_costs_no_time(tmp_path):
  def ld(t):
    s = max(0., t - 10.)
    return (3.2 if t > 5. else 25.) + .75 * s * s, 1.5 * s
  def sees(t):
    d = ld(t)[0] - .2
    return d if d < 4.7 else INF
  old, new = (go(tmp_path, f, ld=ld)[0] for f in (lambda t: NAN, sees))
  assert old is not None and new - old <= .1


def test_the_start_after_a_full_stop(tmp_path):
  assert go(tmp_path, lambda t: INF, script=roll)[2].full_stop.n == 1
  t, out, p = go(tmp_path, lambda t: 2., script=roll)
  assert t is None and p.full_stop.n == 1 and out[-1][1] == 0.
  assert go(tmp_path, lambda t: 2. if t < 9. else INF, script=roll)[0] >= 9.5, "and then it goes"


def test_the_accelerator_wins(tmp_path):
  _, out, _ = go(tmp_path, lambda t: 2., gas=(11., 12.))
  _, free, _ = go(tmp_path, lambda t: NAN, gas=(11., 12.))
  assert next(a for t, v, a, s in out if t >= 11.) == pytest.approx(next(a for t, v, a, s in free if t >= 11.), abs=.1)
  assert not next(s for t, v, a, s in out if t >= 11.5)


@pytest.mark.parametrize("fault", ["none", "alive", "valid", "raises"])
def test_faults_leave_todays_plan(fault, tmp_path, logs):  # noqa: F811
  def hook(p, sm, t):
    if fault == "raises":
      p.sonar.step = None
    elif fault != "none":
      setattr(sm, fault, getattr(sm, fault) | {"carStatePnw": False})
  today = go(tmp_path, lambda t: NAN)[1]
  assert go(tmp_path, lambda t: NAN if fault == "none" else 2., hook=hook)[1] == today
  assert sum("usshold3pnw: step FAILED" in r.getMessage() for r in logs.records) == (fault == "raises")


def test_only_the_tesla_hw3_with_openpilot_longitudinal(tmp_path):
  assert LongitudinalPlanner(make_cp()).sonar is not None and not PnwVehicle(None).front_sonar
  cp = make_cp()
  cp.openpilotLongitudinalControl = False
  assert LongitudinalPlanner(cp).sonar is None and LongitudinalPlanner(lightning_cp()).sonar is None
  assert go(tmp_path, lambda t: 1., cp=lightning_cp)[1] == go(tmp_path, lambda t: NAN, cp=lightning_cp)[1]
