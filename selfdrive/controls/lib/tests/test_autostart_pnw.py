"""autostart2pnw: the Lightning starts by itself from a stop."""
import math
from types import SimpleNamespace

import pytest

from cereal import car
from openpilot.selfdrive.controls.lib import autostart_pnw as au
from openpilot.selfdrive.controls.lib import stopgo_pnw as sg
from openpilot.selfdrive.controls.lib.tests.test_stopgo_pnw import DT, STANDS, _sm, lead, leaves, logs, lp  # noqa: F401

NO = SimpleNamespace(status=False)


def step(a, event=None, **o):
  k = dict(active=True, stale=False, v_ego=0., event=event, ford=math.nan, brake=False, gas=False, force_decel=False,
           a_model=0., a_mpc=1., stop_mpc=False, dt=DT) | o
  return a.step(**k)


def events(a, seq):
  """seq: (seconds, model_stop, end_x, lead) -> the events of the alert's detector."""
  return [e for secs, stop, x, ld in seq for _ in range(round(secs / DT)) if (e := a.event(DT, 0., False, stop, x, ld)) not in (None, "greenPath")]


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
  for path in ("green", "ford"):
    a, go = ford(STOOD + off(secs=.65))[1], dict(ford=11.05)
    if path == "green":
      a, go = au.AutoStart(), dict(event="green")
    assert a.n == 0
    assert step(a, **go) is not None and step(a, v_ego=1.2, a_model=-.29, a_mpc=0.) is not None and a.path == path
    assert step(a, **o) is None and a.end == why
    assert step(a) is None, "it stays ended"
    a = ford(STOOD + off(secs=.65))[1] if path == "ford" else au.AutoStart()
    assert step(a, **go | o) is None and a.why == why and a.n == 0


def test_the_mpc_is_the_ceiling():
  assert au.go_plan(.6, 0., .2, False) == (.2, False, False)
  assert au.go_plan(.6, 0., 1.5, False) == (.6, False, False)
  assert au.go_plan(.6, .9, 1.5, False) == (.9, False, True), "the model may want more"
  assert au.go_plan(.6, .9, -1., True) == (-1., True, False)


FAR = math.nan
STOOD = [10.] * 40


def ford(seq, a=None, n0=0, **o):
  """seq: Ford's distances, one a tick. -> (ticks until the first GO, the AutoStart)."""
  a, first = a or au.AutoStart(), None
  for i, d in enumerate(seq):
    if step(a, ford=d, **o) is not None and first is None:
      first = i + 1
  return first, a


def off(d=10., v=1.5, secs=1.5):
  return [d + v * i * DT for i in range(1, round(secs / DT) + 1)]


def test_fords_object_alone_starts():
  t, a = ford(STOOD + off())
  assert (t - 40) * DT == pytest.approx(au.FORD_GAIN / 1.5, abs=.06) and a.path == "ford"
  assert step(a, ford=11.8) == sg.ACCEL_CAP
  assert ford([10. + .06 * i * DT for i in range(1200)])[0] is None, "a standing object drifts"
  assert ford(STOOD + [FAR] * 4 + off())[0] is not None, "a hole of 0.2 s"


@pytest.mark.parametrize("name,seq", [
  ("it only came by", off(secs=3.)), ("it stood too short", [10.] * 10 + off()), ("it stood too far away", [au.FORD_NEAR_M + .1] * 60 + off(14.1)),
  ("another object", STOOD + [12.2] * 15),
  ("one step of the value", STOOD + [11.5] * 60), ("0.9 m", STOOD + off(secs=.6) + [10.9] * 60), ("it was lost", STOOD + [FAR] * 8 + off()),
  ("a slow way to a new place is no departure", STOOD + [10. + .25 * i * DT for i in range(80)]), ("none", [FAR] * 100)])
def test_ford_no_start(name, seq):
  t, a = ford(seq)
  assert t is None and a.n == 0, name


def test_ford_needs_a_new_standing_object_after_driving():
  _, a = ford(STOOD)
  step(a, ford=10., v_ego=sg.START_V)
  assert ford(off(), a)[0] is None


def test_a_ford_start_ends_when_the_object_stops_or_comes_back_and_not_when_it_is_lost():
  go = STOOD + off()
  for more, end in (([12.25] * 60, "fordStopped"), ([12.25 - .3 * i for i in range(30)], "fordBack"), ([FAR] * 60, ""), ([30.] * 60, "")):
    _, a = ford(go)
    assert a.path == "ford"
    ford(more[:50], a)
    assert a.end == end and (a.path is None) is bool(end), end
  _, a = ford(go)
  for _ in range(40):   # the truck follows it at its speed: the distance does not change, the object still drives
    assert step(a, ford=12.25, v_ego=1.2) == sg.ACCEL_CAP


def test_a_car_that_only_ford_sees_stops_the_path_start():
  a = au.AutoStart()
  for i in range(200):
    step(a, ford=8., active=True) if i == 0 else a.ford.update(8., 0., DT)
    assert a.event(DT, 0., False, True, RED if i < 60 else GREEN, NO, None) is None


RED, GREEN = 6., 50.


def paths(seq, a=None, **o):
  """seq: (seconds, small end, Impala's end or None). -> (s of the first greenPath, the AutoStart). The models say "stop" all the time."""
  a, first, n = a or au.AutoStart(), None, 0
  k = dict(v_ego=0., gas=False, lead=NO) | o
  for secs, x, big in seq:
    for _ in range(round(secs / DT)):
      n += 1
      if a.event(DT, k["v_ego"], k["gas"], True, x, k["lead"], big) == "greenPath" and first is None:
        first = n * DT
  return first, a


def test_green_path_starts_half_a_second_after_the_path_opens():
  t, a = paths([(3., RED, RED), (3., GREEN, GREEN)])
  assert t == pytest.approx(3. + au.PATH_GO_S, abs=.06)
  assert step(a, "greenPath") == au.GO_ACCEL and step(a) == au.GO_ACCEL and step(a, brake=True) is None and a.end == "brake"
  assert step(a, "greenPath") is None and a.why == "used"
  assert step(au.AutoStart(), "greenPath", gas=True) is None


@pytest.mark.parametrize("name,seq,o", [
  ("it never ended near", [(9., GREEN, GREEN)], {}), ("20 m is no hold", [(3., 20., 20.), (9., GREEN, GREEN)], {}),
  ("0.0 is no data", [(3., 0., None), (9., GREEN, None)], {}), ("29 m is not open", [(3., RED, RED), (9., 29., 29.)], {}),
  ("flicker", [(3., RED, RED)] + [(.4, GREEN, GREEN), (.05, RED, RED)] * 20, {}), ("no number", [(3., RED, None), (9., math.nan, None)], {}),
  ("a lead", [(3., RED, RED), (9., GREEN, GREEN)], dict(lead=lead(d=6., vl=0.))), ("it moves", [(3., RED, RED), (9., GREEN, GREEN)], dict(v_ego=.2))])
def test_green_path_no_start(name, seq, o):
  assert paths(seq, **o)[0] is None, name


def test_green_path_after_a_lead_was_gone_for_a_second_and_after_two_seconds_of_standing():
  _, a = paths([(3., RED, RED)], lead=lead(d=6., vl=0.))
  assert paths([(3., GREEN, GREEN)], a)[0] == pytest.approx(1., abs=.06)
  assert paths([(.2, RED, RED), (3., GREEN, GREEN)])[0] == pytest.approx(2., abs=.06)


def test_a_path_that_opened_while_openpilot_was_off_starts_nothing():
  _, a = paths([(3., RED, RED), (1., GREEN, GREEN)])
  step(a, active=False)
  assert paths([(3., GREEN, GREEN)], a)[0] is None


def test_green_path_without_impala_and_with_a_short_loss(monkeypatch):
  assert paths([(3., RED, None), (3., GREEN, None)])[0] == pytest.approx(3.5, abs=.06), "the small model alone"
  monkeypatch.setattr(au, "PATH_RULE", "big")
  assert paths([(3., RED, RED), (9., GREEN, RED)])[0] is None, "16:11:05: only the small one opens"
  assert paths([(3., RED, RED), (1., GREEN, RED), (au.BIG_GONE_S - .1, GREEN, None), (3., GREEN, RED)])[0] is None, "a loss is not a yes"
  assert paths([(3., RED, RED), (9., GREEN, None)])[0] == pytest.approx(3. + au.BIG_GONE_S, abs=.06)


@pytest.mark.parametrize("small,big,either,both,big_rule", [
  (True, False, True, False, False), (False, True, True, False, True), (True, True, True, True, True), (False, False, False, False, False),
  (True, None, True, True, True), (False, None, False, False, False)])
def test_which_model_decides(small, big, either, both, big_rule):
  assert tuple(au.path_go(small, big, r) for r in ("either", "both", "big")) == (either, both, big_rule)


# ---------------------------------------------------------------- planner wiring

def _planner(lp, monkeypatch, tmp_path, fp="FORD_F_150_LIGHTNING_MK1", toggle=b"0"):  # noqa: F811
  monkeypatch.setattr("openpilot.selfdrive.controls.lib.pnw_vehicle.CURVE_CONFIG_PATH", str(tmp_path / "absent.json"))
  p = lp.LongitudinalPlanner(car.CarParams.new_message(carFingerprint=fp, brand="x", openpilotLongitudinalControl=True, radarUnavailable=fp.startswith("FORD")))
  f = tmp_path / "toggle"
  if toggle is not None:
    f.write_bytes(toggle)
  p._params = SimpleNamespace(get_param_path=lambda k: str(f))
  return p


def _run(p, seq, ford=lambda d: d, stop=True, x=5.):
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


def test_the_planner_starts_behind_fords_object(lp, monkeypatch, tmp_path):  # noqa: F811
  p = _planner(lp, monkeypatch, tmp_path)
  assert any(_run(p, STANDS + leaves(6.))) and p.autostart.last == "ford"
  p = _planner(lp, monkeypatch, tmp_path)
  assert not any(_run(p, STANDS + leaves(6.), ford=lambda d: math.nan)) and p.autostart.n == 0
  _run(p, STANDS)
  assert any(_run(p, leaves(16.), stop=False, x=60.)) and p.autostart.last == "lead", "the alert's path needs no Ford object"


def test_the_planner_takes_only_a_fresh_answer_of_impala(lp, monkeypatch, tmp_path):  # noqa: F811
  p, got = _planner(lp, monkeypatch, tmp_path), []
  p.autostart.event = lambda *a: got.append(a[-1])
  for number, end, seen, valid in ((100, 50., True, True), (100 - au.BIG_MAX_AGE, 50., True, True), (99 - au.BIG_MAX_AGE, 50., True, True),
                                   (101, 50., True, True),
                                   (100, math.nan, True, True), (100, 50., False, True), (100, 50., True, False)):
    s = _sm(NO)
    s["modelV2"] = SimpleNamespace(frameId=100, action=SimpleNamespace(shouldStop=True), position=SimpleNamespace(x=[0., 5.]))
    s["customReserved6"] = SimpleNamespace(pathFrameId=number, pathEnd=end)
    s.alive["modelV2"], s.seen["customReserved6"], s.valid["customReserved6"] = True, seen, valid
    p._autostart_step(s, 0., True, False, 0., 1., False)
  assert got == [50., 50., None, None, None, None, None]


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
  assert p._autostart_step(None, 0., True, False, 0., 1., False) is None
