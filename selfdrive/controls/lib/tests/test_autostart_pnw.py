"""autostart2pnw: the Lightning starts by itself from a stop."""
import math
from types import SimpleNamespace

import pytest

from cereal import car
from openpilot.selfdrive.controls.lib import autostart_pnw as au
from openpilot.selfdrive.controls.lib import stopgo_pnw as sg
from openpilot.selfdrive.controls.lib.tests.test_stopgo_pnw import DT, STANDS, _sm, cam, lead, leaves, logs, lp  # noqa: F401

NO = SimpleNamespace(status=False)


def step(a, event=None, **o):
  k = dict(active=True, stale=False, v_ego=0., event=event, gate_on=False, ford_ok=False, brake=False, gas=False, force_decel=False,
           a_model=0., a_mpc=1., stop_mpc=False, dt=DT) | o
  return a.step(**k)


def events(a, seq):
  """seq: (seconds, model_stop, end_x, lead) -> the events."""
  return [e for secs, stop, x, ld in seq for _ in range(round(secs / DT)) if (e := a.event(DT, 0., False, stop, x, ld))]


def test_the_events_are_those_of_the_alert_and_a_held_back_ding_counts():
  a = au.AutoStart()
  behind, gone = lead(d=6., vl=0.), lead(d=16., vl=3.)
  assert events(a, [(3., True, 5., NO), (1., False, 60., NO)]) == ["green"]
  for _ in range(2):   # the second one is within the 20 s of the ding's cooldown
    a.event(DT, 1., False, False, 60., NO)
    assert events(a, [(3., True, 5., behind), (1., False, 60., gone)]) == ["lead"]
  a.event(DT, 1., False, False, 60., NO)
  assert events(a, [(9., True, 5., behind)]) == []


def test_a_start_holds_through_a_flicker_up_to_the_time_limit_once_per_stop():
  a = au.AutoStart()
  assert step(a) is None
  assert step(a, "green") == au.GO_ACCEL == 0.6
  on = [step(a) for _ in range(200)]   # the model's shouldStop is no input at all
  assert on.index(None) * DT == pytest.approx(au.GO_MAX_S, abs=.06) and set(on[on.index(None):]) == {None} and a.end == "time"
  assert step(a, "green") is None and a.why == "used"
  step(a, v_ego=sg.REARM_V + .1)
  assert step(a, "lead") == 0.6 and a.path == "lead" and a.n == 2


ABORTS = [("gas", dict(gas=True)), ("brake", dict(brake=True)), ("off", dict(active=False)), ("forceDecel", dict(force_decel=True)),
          ("stale", dict(stale=True)),
          ("mpc", dict(stop_mpc=True)), ("mpc", dict(a_mpc=-.01)), ("mpc", dict(a_mpc=math.nan)), ("modelBrakes", dict(a_model=-.31)),
          ("modelBrakes", dict(a_model=math.nan)), ("released", dict(v_ego=sg.RELEASE_V)), ("released", dict(v_ego=math.nan))]


@pytest.mark.parametrize("why,o", ABORTS)
def test_every_abort_ends_the_go_at_once_and_blocks_a_start(why, o):
  for path in ("green", "leadAgree"):
    a = au.AutoStart()
    go = dict(event="green") if path == "green" else dict(gate_on=True, ford_ok=True)
    assert step(a, **go) is not None and step(a, v_ego=1.2, a_model=-.29, a_mpc=0., gate_on=True) is not None and a.path == path
    assert step(a, **{"gate_on": True} | o) is None and a.end == why
    assert step(a) is None, "it stays ended"
    a = au.AutoStart()
    assert step(a, **go | o) is None and a.why == why and a.n == 0


def test_the_mpc_is_the_ceiling():
  assert au.go_plan(.6, 0., .2, False) == (.2, False, False)
  assert au.go_plan(.6, 0., 1.5, False) == (.6, False, False)
  assert au.go_plan(.6, .9, 1.5, False) == (.9, False, True), "the model may want more"
  assert au.go_plan(.6, .9, -1., True) == (-1., True, False)


def test_fords_object_must_leave_near_the_cameras_lead():
  def go(seq):
    a = au.AutoStart()
    return [a.ford_leaves(f, c, 0.) for f, c in seq][-1]
  assert go([(7., 6.), (7.4, 6.4), (7.6, 6.6)])
  assert not go([(7., 6.), (7.4, 6.4)]), "0.4 m"
  assert not go([(7., 6.), (7.6, 12.)]) and not go([(9., 6.), (9.6, 6.)]), "not the same car"
  assert not go([(7., 6.), (10., 9.)]), "a jump is another object"
  assert not go([(7., 6.), (math.nan, 6.4), (7.6, 6.6)]) and not go([(7., 6.), (7.6, math.nan)])


def test_the_agreed_start_is_earlier_and_ends_with_the_gate():
  seq = STANDS + leaves(7.5)
  slow = cam(sg.StopGoHandoff(), seq).index(True)
  quick = cam(sg.StopGoHandoff(), seq, quick=True).index(True)
  assert (slow - quick) * DT == pytest.approx(sg.OPEN_S - sg.QUICK_OPEN_S, abs=.11)
  a = au.AutoStart()
  assert step(a, gate_on=True) is None and a.why == "noFordObject"
  a.ford_leaves(9., 8., 0.)
  assert step(a, gate_on=True) is None and a.why == "fordNotLeaving"
  assert step(a, ford_ok=True) is None, "Ford's object alone is not enough"
  assert step(a, gate_on=True, ford_ok=True) == sg.ACCEL_CAP and a.path == "leadAgree"
  assert step(a, gate_on=True) == sg.ACCEL_CAP and step(a) is None and a.end == "leadGate"


# ---------------------------------------------------------------- planner wiring

def _planner(lp, monkeypatch, tmp_path, fp="FORD_F_150_LIGHTNING_MK1", toggle=b"0"):  # noqa: F811
  monkeypatch.setattr("openpilot.selfdrive.controls.lib.pnw_vehicle.CURVE_CONFIG_PATH", str(tmp_path / "absent.json"))
  p = lp.LongitudinalPlanner(car.CarParams.new_message(carFingerprint=fp, brand="x", openpilotLongitudinalControl=True, radarUnavailable=fp.startswith("FORD")))
  f = tmp_path / "toggle"
  if toggle is not None:
    f.write_bytes(toggle)
  p._params = SimpleNamespace(get_param_path=lambda k: str(f))
  return p


def _run(p, seq, ford=lambda d: d + 1.5, stop=True, x=5.):
  out = []
  for d, v in seq:
    s = _sm(lead(d=d, vl=v, radar=False))
    s["modelV2"] = SimpleNamespace(action=SimpleNamespace(shouldStop=stop), position=SimpleNamespace(x=[0., x]))
    s["carStatePnw"] = SimpleNamespace(fordLeadDist=ford(d))
    s.alive |= {"modelV2": True, "carStatePnw": True}
    s.valid["carStatePnw"] = True
    assert p._stopgo_step(s, 0., False, False) is False
    out.append(p._autostart_step(s, 0., True, False, 0., 1., False))
  return out


def test_the_planner_starts_behind_a_lead_that_both_see(lp, monkeypatch, tmp_path):  # noqa: F811
  p = _planner(lp, monkeypatch, tmp_path)
  assert any(_run(p, STANDS + leaves(7.5))) and p.autostart.last == "leadAgree"
  p = _planner(lp, monkeypatch, tmp_path)
  assert not any(_run(p, STANDS + leaves(7.5), ford=lambda d: math.nan)) and p.autostart.n == 0
  _run(p, STANDS)
  assert any(_run(p, leaves(16.), stop=False, x=60.)) and p.autostart.last == "lead", "the alert's path needs no Ford object"


@pytest.mark.parametrize("toggle,on", [(b"1", False), (b"", None), (b"x", None), (b"1\n", None), (None, None)])
def test_toggle_off_or_damaged_is_no_start(lp, logs, monkeypatch, tmp_path, toggle, on):  # noqa: F811
  p = _planner(lp, monkeypatch, tmp_path, toggle=toggle)
  assert not any(_run(p, STANDS + leaves(7.5))) and p.autostart_on is on
  assert sum("DisableAutoStart unreadable" in r.getMessage() for r in logs.records) == (on is None)


def test_an_exception_is_no_go_and_is_logged(lp, logs, monkeypatch, tmp_path):  # noqa: F811
  p = _planner(lp, monkeypatch, tmp_path)
  p.autostart.path = "green"
  p.autostart.event = None
  assert _run(p, [(6., 0.)] * 3) == [None] * 3 and p.autostart.path is None
  assert sum("auto start" in r.getMessage() and r.exc_info is not None for r in logs.records) == 1


def test_the_raven_has_none_of_it(lp, monkeypatch, tmp_path):  # noqa: F811
  p = _planner(lp, monkeypatch, tmp_path, fp="TESLA_MODEL_S_HW3")
  assert p.autostart is None
  assert p._stopgo_step(_sm(lead()), 0., False, False) is False and p._ford_ok is False, "reads no carStatePnw"
  assert p._autostart_step(None, 0., True, False, 0., 1., False) is None
