"""port0113: what the planner does when one of our own services is missing, and where the mode and the stop speed come from."""
import numpy as np
import pytest

from openpilot.cereal import messaging
from openpilot.selfdrive.controls import plannerd
from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import N
from openpilot.selfdrive.controls.lib.tests.test_setspeed_shadow_pnw import _planner, _truck, build_sm
from openpilot.selfdrive.modeld.constants import ModelConstants

OURS = {'selfdriveStatePnw', 'mapdOut', 'carStatePnw', 'customReserved6'}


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
