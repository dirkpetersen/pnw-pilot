"""port0113: what the planner does when one of our own services is missing, and where the mode and the stop speed come from."""
import numpy as np
import pytest

from openpilot.cereal import messaging
from openpilot.selfdrive.controls import plannerd
from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import N
from openpilot.selfdrive.controls.lib.tests.test_setspeed_shadow_pnw import _planner, _truck, build_sm
from openpilot.selfdrive.modeld.constants import ModelConstants

OURS = {'selfdriveStatePnw', 'mapdOut', 'carStatePnw', 'customReserved6', 'radarStatePnw'}


def test_a_missing_service_of_ours_never_makes_the_plan_invalid(monkeypatch):
  made, sub_master = [], messaging.SubMaster

  class Stop(Exception):
    pass

  def make(*a, **kw):
    made.append(sub_master(*a, **kw))
    raise Stop
  monkeypatch.setattr(plannerd, "messaging", type("M", (), {"SubMaster": staticmethod(make), "PubMaster": lambda s: None,
                                                            "log_from_bytes": staticmethod(lambda *a: _truck())}))
  monkeypatch.setattr(plannerd, "config_realtime_process", lambda *a: None)
  monkeypatch.setattr(plannerd, "Params", lambda: type("P", (), {"get": lambda self, *a, **kw: b""})())
  with pytest.raises(Stop):
    plannerd.main()
  [sm] = made
  assert set(sm.services) > OURS

  def checks(missing):
    sm.alive = {s: s not in missing for s in sm.services}
    sm.valid, sm.freq_ok = dict(sm.alive), dict(sm.alive)
    return sm.all_checks()
  assert checks(()) and checks(OURS)
  assert not any(checks({s}) for s in set(sm.services) - OURS)


def test_the_mode_comes_from_selfdrivestatepnw():
  for experimental in (True, False):
    p = _planner()
    p._set_speed_assist_on = lambda: False
    for _ in range(40):
      p.update(build_sm(a_model=-0.4, experimental=experimental))
    assert bool(p.output_a_target < -0.35) is experimental


def test_an_unknown_mode_keeps_the_brakes_of_the_model_and_nothing_that_speeds_up(monkeypatch):
  said = []
  monkeypatch.setattr(lp.cloudlog, "error", lambda m, *a, **k: said.append(m))
  p, active = _planner(), []
  step = p.ssa.lift_step
  p.ssa.lift_step = lambda sm, active, **kw: (seen.append(active), step(sm, active=active, **kw))[1]
  seen = active
  for i in range(80):
    sm = build_sm(a_model=-0.4, experimental=False)
    if i >= 40:
      sm.valid = sm.valid | {"selfdriveStatePnw": False}
    p.update(sm)
  assert p.output_a_target < -0.35 and not any(seen)
  assert len([m for m in said if "selfdriveStatePnw" in m]) == 1, "once, not in every frame"


@pytest.mark.parametrize("car,limit", [("lightning", 0.5), ("raven", 0.1), ("another", 0.3)])
def test_the_stop_speed_of_the_car(car, limit):
  """The MPC's stop: ours from the planned speed, upstream's from the actual speed."""
  got = []
  for v in (limit - 0.02, limit + 0.02):
    p = _planner(_truck() if car == "lightning" else None)
    if car == "another":
      p.veh.long_tuning = None
    p.mpc.update = lambda *a, **kw: None
    p.mpc.v_solution, p.mpc.a_solution, p.mpc.j_solution = np.full(N + 1, v), np.zeros(N + 1), np.zeros(N)
    p.update(build_sm(v_ego=v if car == "another" else 1., experimental=False))
    got.append(p.output_should_stop)
  assert got == [True, False]


@pytest.mark.parametrize("experimental", [True, False], ids=["experimental", "chill"])
@pytest.mark.parametrize("car", ["lightning", "raven", "another"])
def test_upstreams_curve_speed_does_not_brake_our_cars(car, experimental):
  """A curve of 3.2 m/s^2 at 20 m/s (over upstream's 2.8, under the 3.3 or more of the Raven). 3devpnw gives the model's own value."""
  p = _planner(_truck() if car == "lightning" else None)
  if car == "another":
    p.veh.own_curve_speed = False
  p._set_speed_assist_on = lambda: False
  out = []
  for yaw_rate in (0., 0.16):
    for _ in range(60):
      sm = build_sm(v_ego=20., yaw_rate=yaw_rate, a_model=-0.4, experimental=experimental)
      sm['modelV2'].position.t = [float(t) for t in ModelConstants.T_IDXS]
      p.update(sm)
    out.append(p.output_a_target)
  drop = out[0] - out[1]
  assert drop == pytest.approx(0.5 if car == "another" and experimental else 0., abs=0.02)


def _curve(k, angle):
  """30 m/s with the curvature of controlsState and the steering angle of carState."""
  sm = build_sm(v_ego=30.)
  sm['controlsState'].curvature, sm['carState'].steeringAngleDeg = k, angle
  return sm


def _ceiling(sm, p=None):
  p = p or _planner(_truck())
  for _ in range(60):   # the ceiling moves 0.05 per frame
    p.update(sm)
  return p.prev_accel_clip[1]


# 30 m/s: table 1.333, total 2.45 m/s^2. 11.5 deg on the truck is 2.9 m/s^2 without understeer
STRAIGHT, ANGLE = 4. / 3., 11.5


@pytest.mark.parametrize("sign", [1., -1.])
@pytest.mark.parametrize("a_y,limit", [(1.9, STRAIGHT), (2.3, (2.45 ** 2 - 2.3 ** 2) ** .5), (2.6, 0.)])
def test_the_turn_limit_uses_the_curvature_of_the_vehicle_model(a_y, limit, sign):
  assert _ceiling(_curve(sign * a_y / 30. ** 2, -sign * ANGLE)) == pytest.approx(limit, abs=1e-3)


@pytest.mark.parametrize("bad", ["alive", "valid", np.nan, np.inf])
def test_without_a_usable_curvature_the_turn_limit_is_the_strict_one_and_says_so_once(monkeypatch, bad):
  said = []
  for level in ("error", "warning"):
    monkeypatch.setattr(lp.cloudlog, level, lambda m, *a, **k: said.append(m))
  p, sm = _planner(_truck()), _curve(0., ANGLE)
  if isinstance(bad, str):
    setattr(sm, bad, getattr(sm, bad) | {"controlsState": False})
  else:
    sm['controlsState'].curvature = bad
  assert _ceiling(sm, p) == pytest.approx(0., abs=1e-3)
  assert _ceiling(_curve(0., ANGLE), p) == pytest.approx(STRAIGHT, abs=1e-3)
  assert ["usable again" in m for m in said if "turnlimit3pnw" in m] == [False, True]


def test_the_turn_limit_on_a_straight_road_is_the_table():
  assert _ceiling(_curve(0., 0.)) == pytest.approx(STRAIGHT, abs=1e-3)


def test_vtscstate_has_the_curve_speeds_of_both_models():
  """bigcurve3pnw. Every field that VTSC gives arrives, through the real message."""
  p, sent = _planner(), {}
  sm = build_sm()
  p.update(sm)
  values = {"visionActs": True, "visionSource": "hold", "visionWhy": "short", "capSmall": 21., "capBig": 20.}
  assert set(p.vtsc.vision) == set(values)
  p.vtsc.vision, sm.all_checks, sm.logMonoTime = values, lambda: True, {"modelV2": 0}
  p.publish(sm, type("Pm", (), {"send": lambda self, service, msg: sent.update({service: msg.as_reader()})})())
  got = sent["vtscState"].vtscState
  assert {k: getattr(got, k) for k in values} == values

  p.vtsc.vision = {"visionSource": 3.}   # only for the log: an error there may not end plannerd
  p.publish(sm, type("Pm", (), {"send": lambda self, service, msg: sent.update({service: msg.as_reader()})})())
  assert sent["vtscState"].vtscState.vCruise == pytest.approx(p.vtsc.msg["vCruise"])
