"""autostart2pnw: the car starts by itself from a stop."""
import math
from types import SimpleNamespace

import pytest

from opendbc.car.structs import car
from openpilot.selfdrive.controls.lib import autostart_pnw as au
from openpilot.selfdrive.controls.lib import stopgo_pnw as sg
from openpilot.selfdrive.controls.lib.tests.test_stopgo_pnw import DT, STANDS, _sm, lead, leaves, logs, lp  # noqa: F401

NO = SimpleNamespace(present=False)


def new():
  a = au.AutoStart()
  a.clear_s = a.no_car_s = au.CLEAR_S   # nothing spoke against a start for long enough
  return a


def step(a, event=None, **o):
  k = dict(active=True, stale=False, v_ego=0., event=event, ford_msg=True, ford=math.nan, obstacle=False, cam=(math.nan, math.nan, math.nan, True),
           brake=False, gas=False, force_decel=False,
           a_model=0., a_mpc=1., stop_mpc=False, dt=DT) | o
  return a.step(**k)


def events(a, seq):
  """seq: (seconds, model_stop, end_x, lead) -> the events of the alert's detector."""
  return [e for secs, stop, x, ld in seq for _ in range(round(secs / DT)) if (e := a.event(DT, 0., False, stop, x, ld)) not in (None, "greenPath")]


def test_the_events_are_those_of_the_alert_and_a_held_back_ding_counts():
  a = new()
  behind, gone = lead(d=6., vl=0.), lead(d=16., vl=3.)
  assert events(a, [(3., True, 5., NO), (1., False, 60., NO)]) == ["green"]
  for _ in range(2):   # the second one is within the 20 s of the ding's cooldown
    a.event(DT, 1., False, False, 60., NO)
    assert events(a, [(3., True, 5., behind), (1., False, 60., gone)]) == ["lead"]
  a.event(DT, 1., False, False, 60., NO)
  assert events(a, [(9., True, 5., behind)]) == []


def test_a_start_holds_through_a_flicker_up_to_the_time_limit_once_per_stop():
  a = new()
  assert step(a) is None
  assert step(a, "green") == au.GO_ACCEL == 0.6
  on = [step(a) for _ in range(200)]   # the model's shouldStop is no input at all
  assert on.index(None) * DT == pytest.approx(au.GO_MAX_S, abs=.06) and set(on[on.index(None):]) == {None} and a.end == "time"
  assert step(a, "green") is None and a.why == "used"
  step(a, v_ego=sg.REARM_V + .1)
  assert step(a, "lead") == 0.6 and a.path == "lead" and a.n == 2


ABORTS = [("gas", dict(gas=True)), ("brake", dict(brake=True)), ("off", dict(active=False)), ("forceDecel", dict(force_decel=True)),
          ("stale", dict(stale=True)), ("fordObstacle", dict(obstacle=True)), ("noFordMsg", dict(ford_msg=False)),
          ("mpc", dict(stop_mpc=True)), ("mpc", dict(a_mpc=-.01)), ("mpc", dict(a_mpc=math.nan)), ("modelBrakes", dict(a_model=-.31)),
          ("modelBrakes", dict(a_model=math.nan)), ("released", dict(v_ego=sg.RELEASE_V)), ("stale", dict(v_ego=math.nan)), ("stale", dict(v_ego=-math.inf))]


@pytest.mark.parametrize("why,o", ABORTS)
def test_every_abort_ends_the_go_at_once_and_blocks_a_start(why, o):
  for path in ("green", "lead", "greenPath", "ford"):   # cam: the same code as ford
    a, go = ford(STOOD + off(secs=.65))[1], dict(ford=11.05)
    if path != "ford":
      a, go = new(), dict(event=path)
    assert a.n == 0
    assert step(a, **go) is not None and step(a, v_ego=1.2, a_model=-.29, a_mpc=0.) is not None and a.path == path
    assert step(a, **o) is None and a.end == why
    assert step(a) is None, "it stays ended"
    a = ford(STOOD + off(secs=.65))[1] if path == "ford" else new()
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
  a, first = a or new(), None
  for i, d in enumerate(seq):
    if step(a, ford=d, **o) is not None and first is None:
      first = i + 1
  return first, a


def off(d=10., v=1.5, secs=1.5):
  return [d + v * i * DT for i in range(1, round(secs / DT) + 1)]


def test_fords_object_alone_starts():
  t, a = ford(STOOD + off())
  assert (t - 40) * DT == pytest.approx(au.FORD_GAIN / 1.5, abs=.06) and a.path == "ford"
  assert step(a, ford=11.8) == au.GO_ACCEL
  assert ford([14.] * 40 + off(14.))[0] is not None
  assert ford([10. + .06 * i * DT for i in range(1200)])[0] is None, "a standing object drifts"
  assert ford(STOOD + [FAR] * 4 + off())[0] is not None, "a hole of 0.2 s"


@pytest.mark.parametrize("name,seq", [
  ("it only came by", off(secs=3.)), ("it stood too short", [10.] * 10 + off()), ("it stood too far away", [au.FORD_NEAR_M + .1] * 60 + off(14.1)),
  ("another object", STOOD + [12.2] * 15),
  ("one step of the value", STOOD + [11.5] * 60), ("0.9 m", STOOD + off(secs=.6) + [10.9] * 60), ("it was lost", STOOD + [FAR] * 8 + off()),
  ("a slow way to a new place is no departure", STOOD + [10. + .25 * i * DT for i in range(80)]), ("none", [FAR] * 100),
  ("it is lost while it stands: no value is not 'the car left'", STOOD + [FAR] * 100), ("and back after a hole", STOOD + [FAR] * 4 + [11.5] * 60)])
def test_ford_no_start(name, seq):
  t, a = ford(seq)
  assert t is None and a.n == 0, name


def test_ford_needs_a_new_standing_object_after_driving():
  _, a = ford(STOOD)
  step(a, ford=10., v_ego=sg.START_V)
  assert ford(off(), a)[0] is None


def test_a_ford_start_ends_when_the_object_stops_or_comes_back_and_not_when_it_is_lost():
  go = STOOD + off()
  for more, end in (([12.25] * 60, "fordStopped"), ([12.25 - .3 * i for i in range(30)], "fordBack"), ([FAR] * 60, ""),
                    ([5.] * 9, "fordOther"), ([FAR] * 7 + [11.] * 9, "fordOther"), ([FAR] * 20 + [11.] * 9, "fordOther"),
                    ([30.] * 60, "fordOther"), ([FAR] * 7 + [12.9] * 7, "fordOther"), (off(30.), ""), ([FAR] * 7 + off(12.5), ""),
                    ([d for i in range(10) for d in [12.25] + [FAR] * 4], "fordStopped")):
    _, a = ford(go)
    assert a.path == "ford"
    ford(more[:50], a)
    assert a.end == end and (a.path is None) is bool(end), end
  _, a = ford(go)
  for _ in range(40):   # the truck follows it at its speed: the distance does not change, the object still drives
    assert step(a, ford=12.25, v_ego=1.2) == au.GO_ACCEL


def paths(seq, a=None, **o):
  """seq: (seconds, end of the path). -> (s of the first greenPath, the AutoStart). The model says "stop" all the time."""
  a, first, n = a or new(), None, 0
  k = dict(v_ego=0., gas=False, lead=NO) | o
  for secs, x in seq:
    for _ in range(round(secs / DT)):
      n += 1
      if a.event(DT, k["v_ego"], k["gas"], True, x, k["lead"]) == "greenPath" and first is None:
        first = n * DT
  return first, a


@pytest.mark.parametrize("red", [2., 19.])   # 08:01: 12 to 19 m before the green
def test_green_path_starts_half_a_second_after_the_path_opens(red):
  t, a = paths([(3., red), (3., 56.)])
  assert t == pytest.approx(3. + au.PATH_GO_S, abs=.06)
  assert step(a, "greenPath") == au.GO_ACCEL and step(a) == au.GO_ACCEL and step(a, brake=True) is None and a.end == "brake"
  assert step(a, "greenPath") is None and a.why == "used"


@pytest.mark.parametrize("name,seq,o", [
  ("it never ended near", [(9., 56.)], {}), ("21 m is no hold", [(3., 21.), (9., 56.)], {}), ("near for 0.9 s only", [(3., 25.), (.9, 5.), (9., 56.)], {}),
  ("0.0 is no data", [(3., 0.), (9., 56.)], {}), ("29 m is not open", [(3., 5.), (9., 29.)], {}),
  ("flicker", [(3., 5.)] + [(.4, 56.), (.05, 5.)] * 20, {}), ("no number", [(3., 5.), (9., math.nan)], {}), ("infinite", [(3., 5.), (9., math.inf)], {}),
  ("a lead", [(3., 5.), (9., 56.)], dict(lead=lead(d=6., vl=0.))), ("it moves", [(3., 5.), (9., 56.)], dict(v_ego=.2))])
def test_green_path_no_start(name, seq, o):
  assert paths(seq, **o)[0] is None, name


def test_green_path_after_a_lead_was_gone_for_a_second_and_after_two_seconds_of_standing():
  _, a = paths([(3., 5.)], lead=lead(d=6., vl=0.))
  assert paths([(3., 56.)], a)[0] == pytest.approx(1., abs=.06)
  assert paths([(1., 5.), (3., 56.)])[0] == pytest.approx(2., abs=.06)


def test_a_path_that_opened_while_openpilot_was_off_starts_nothing():
  _, a = paths([(3., 5.), (1., 56.)])
  step(a, active=False)
  assert paths([(3., 56.)], a)[0] is None


def test_each_stop_needs_its_own_near_path():
  _, a = paths([(3., 5.)])
  paths([(1., 25.)], a, v_ego=2.)
  assert paths([(9., 56.)], a)[0] is None


def test_the_path_must_be_open_for_half_a_second_after_an_obstacle():
  _, a = paths([(3., 5.), (3., 56.)])
  assert step(a, "greenPath", obstacle=True) is None and a.why == "fordObstacle"
  assert paths([(3., 56.)], a)[0] == pytest.approx(au.PATH_GO_S, abs=.06)


@pytest.mark.parametrize("path,no", [("green", True), ("greenPath", True), ("lead", False)])
def test_a_car_that_only_ford_sees_blocks_and_ends_a_start_on_a_free_path_in_the_same_tick(path, no):
  a = new()
  assert (step(a, path, ford=5.) is None) is no and a.why == ("fordCar" if no else "")
  a = new()
  assert step(a, path) == au.GO_ACCEL
  assert (step(a, ford=5.) is None) is no and a.end == ("fordCar" if no else "")


@pytest.mark.parametrize("o", [dict(obstacle=True), dict(ford_msg=False), dict(stale=True), dict(force_decel=True), dict(brake=True),
                               dict(active=False), dict(gas=True)])
def test_a_flicker_or_the_first_ticks_after_a_reason_start_nothing(o):
  for path in ("green", "lead", "greenPath"):
    a = new()
    step(a, **o)
    got = [step(a, path) for _ in range(12)]
    assert got.index(au.GO_ACCEL) == 9 and got[:9] == [None] * 9, "the tenth tick is 0.5 s"
  _, a = ford(STOOD + off(secs=.6))
  step(a, **o)
  assert a.n == 0 and step(a, ford=11.05) is None and a.why == "justCleared"


def test_the_alert_that_filled_up_while_openpilot_was_off_starts_nothing():
  a = new()
  for t in range(200):   # the path opens at 5 s, openpilot comes on 0.25 s later
    e = a.event(DT, 0., False, t < 100, 5. if t < 100 else 56., NO)
    assert step(a, e, active=t >= 105) is None


def test_a_stop_from_before_openpilot_was_on_does_not_count_for_the_alert():
  a = new()
  for t in range(120):   # behind a car, openpilot comes on at 3 s, the car leaves at 4 s
    ld = lead(d=6., vl=0.) if t < 80 else lead(d=16., vl=3.)
    assert step(a, a.event(DT, 0., False, t < 80, 5. if t < 80 else 60., ld), active=t >= 60) is None


def test_an_obstacle_makes_fords_car_stand_anew():
  _, a = ford(STOOD)
  step(a, obstacle=True)
  assert ford(off(), a)[0] is None


@pytest.mark.parametrize("path", ["green", "greenPath"])
@pytest.mark.parametrize("name,seq", [("13.9 to 14.1 m", [13.9] * 20 + [14.1] * 40), ("lost for 0.35 s", [6.] * 20 + [FAR] * 7 + [6.] * 20)])
def test_a_flicker_of_fords_car_starts_nothing(path, name, seq):
  a = new()
  a.open_s = 1.
  assert [step(a, path, ford=d) for d in seq] == [None] * len(seq) and a.why == "fordCar" and a.open_s == 0.
  got = [step(a, path) for _ in range(20)]
  assert got.index(au.GO_ACCEL) == 15, "0.3 s until it counts as lost and 0.5 s without it"


@pytest.mark.parametrize("late", [0., .2, .5])   # s: the MPC lets go this long after the model
@pytest.mark.parametrize("path", ["lead", "green"])
def test_an_alert_that_the_gate_holds_back_starts_when_it_opens(path, late):
  a, first = new(), None
  ld = lead(d=5., vl=0.) if path == "lead" else NO
  for t in range(200):
    go = t >= 80
    ev = a.event(DT, 0., False, not go, 60. if go else 20., lead(d=14., vl=3.) if go and path == "lead" else ld)
    if step(a, ev, stop_mpc=t < 80 + round(late / DT)) and first is None:
      first = t
  assert a.n == 1 and a.last == path
  assert (first - 80) * DT == pytest.approx(late + au.CLEAR_S, abs=.06)


def _held_back(path, at=None, ev=None, st=None, late=.2, until=None):
  """The alert fires in tick 85, the gate opens in tick 93. From tick `at` to `until` (None = one tick) ev and st are different."""
  a = new()
  for t in range(180):
    go, bad = t >= 80, at is not None and at <= t < (until or at + 1)
    e = dict(v_ego=0., model_stop=not go, end_x=60. if go else 20., lead=NO if path == "green" else lead(d=9., vl=1.) if go else lead(d=5., vl=0.))
    s = dict(stop_mpc=t < 80 + round(late / DT))
    if bad:
      e, s = e | (ev or {}), s | (st or {})
    event = None if s.get("stale") else a.event(DT, e["v_ego"], False, e["model_stop"], e["end_x"], e["lead"])
    step(a, event, v_ego=e["v_ego"], **s)
    assert t != 87 or a.pending == path, "it waits"
  return a.n


@pytest.mark.parametrize("path", ["lead", "green"])
@pytest.mark.parametrize("ev,st", [
  (dict(end_x=7.5), {}), (dict(end_x=30.), {}), (dict(model_stop=True), {}), (dict(end_x=math.nan), {}), (dict(v_ego=.2), {}),
  (dict(lead=lead(d=8.5, vl=0.)), {}), (dict(lead=lead(d=math.nan, vl=1.)), {}), (dict(lead=lead(d=-1., vl=1.)), {}),
  (dict(lead=lead(d=20., vl=math.nan)), {}),
  ({}, dict(stale=True)), ({}, dict(brake=True)), ({}, dict(force_decel=True)), ({}, dict(obstacle=True)),
  ({}, dict(ford_msg=False)), ({}, dict(a_model=-.31)), ({}, dict(a_model=-.31, stop_mpc=True)), ({}, dict(active=False)), ({}, dict(gas=True))])
def test_one_tick_without_the_conditions_of_the_alert_drops_the_waiting_one(path, ev, st):
  assert _held_back(path) == 1
  assert _held_back(path, 88, ev, st) == 0


def test_a_waiting_green_is_dropped_by_any_lead_and_by_fords_car():
  for ev, st in ((dict(lead=lead(d=12., vl=1.)), {}), ({}, dict(ford=10.))):
    assert _held_back("green", 88, ev, st) == 0 and _held_back("lead", 88, ev, st) == 1


def test_the_lead_stops_again_or_the_path_closes_while_the_alert_waits():
  assert _held_back("lead", 88, dict(lead=lead(d=8.5, vl=0.), end_x=7.5), dict(ford=8.5, a_model=-.2), until=180) == 0
  assert _held_back("green", 88, dict(lead=lead(d=12., vl=1.), end_x=12.), dict(a_model=-.25), until=180) == 0


def test_a_waiting_alert_lives_for_a_second():
  assert _held_back("lead", late=.7) == 1 and _held_back("lead", late=1.) == 0


@pytest.mark.parametrize("path", ["lead", "green", "greenPath"])
def test_no_start_on_a_path_that_is_shut(path):
  a = new()
  a.shut_s = DT
  assert step(a, path) is None and a.why == "pathShut" and a.n == 0


def cam(seq, a=None, new_msg=True, **o):
  """seq: (dRel, vLead, yRel or none) of the camera, one a tick. -> (ticks until the first GO, the AutoStart)."""
  a, first = a or new(), None
  for i, c in enumerate(seq):
    if step(a, cam=(*(*c, 0.)[:3], new_msg), **o) is not None and first is None:
      first = i + 1
  return first, a


CAM_STOOD = [(8. + (.9 if i % 12 < 3 else 0.), .2) for i in range(80)]   # 07:50: the place jumps by up to 1 m, the speed stays small
CAM_OFF = [(8. + .1 * i, 2.) for i in range(1, 30)]


def test_the_camera_lead_starts():
  t, a = cam(CAM_STOOD + CAM_OFF)
  assert a.path == "cam" and a.last == "cam" and t - 80 == 10, "1 m further, and faster than 0.5 m/s for 0.3 s"
  assert a.status()["cam"] == 10.9


@pytest.mark.parametrize("name,seq", [
  ("it stands and jumps", CAM_STOOD * 8), ("1.8 m further without speed", CAM_STOOD + [(9.8, .3)] * 60),
  ("speed without a way", CAM_STOOD + [(8.5, 1.)] * 60),
  ("0.25 s of speed", CAM_STOOD + [(9.5, 1.)] * 5 + [(9.5, .3)] * 40), ("it stood too far away", [(14.1, 0.)] * 60 + [(14.1 + .1 * i, 2.) for i in range(40)]),
  ("it only drove by", [(8. + .1 * i, 2.) for i in range(60)]), ("another car", CAM_STOOD + [(12., 2.)] * 20),
  ("no number", CAM_STOOD + [(9.5, math.nan)] * 40),
  ("lost", CAM_STOOD + [(math.nan, math.nan)] * 60), ("infinite speed", CAM_STOOD + [(9.5, math.inf)] * 40),
  ("beside our lane", [(*c, 1.6) for c in CAM_STOOD + CAM_OFF]), ("no side", [(*c, math.nan) for c in CAM_STOOD + CAM_OFF]),
  ("a step to the side", CAM_STOOD + [(*c, 1.1) for c in CAM_OFF[:18]]),
  ("it glides to another car", CAM_STOOD + [(8.5, 1.), (10., 2.), (11.5, 2.), (13., 2.)] + [(13. + .1 * i, 2.) for i in range(15)]),
  ("speed before and after a hole", CAM_STOOD + [(8. + .1 * i, .6) for i in range(1, 6)] + [(math.nan, math.nan)] * 4 + [(9.3, .6), (9.3, .4)]),
  ("one step, then frozen", CAM_STOOD + [(9.6, .8)] * 40),
  ("it came back by 1.5 m", [(11.5, 0.)] * 5 + [(9.7 - .01 * i, 0.) for i in range(170)] + CAM_OFF[:18]),
  ("it comes back", CAM_STOOD + [(9.8, .8)] * 5 + [(9.8 - .1 * i, .8) for i in range(1, 9)])])
def test_the_camera_lead_no_start(name, seq):
  t, a = cam(seq)
  assert t is None and a.n == 0, name


def test_a_repeated_message_adds_no_time_of_speed():
  _, a = cam(CAM_STOOD)
  assert cam(CAM_OFF[:12], a, new_msg=False)[0] is None
  assert cam(CAM_OFF[12:], a)[0] == 6


def test_a_hole_of_0_2_s_keeps_the_camera_lead():
  assert cam(CAM_STOOD + [(math.nan, math.nan)] * 4 + CAM_OFF)[0] is not None
  assert step(a := new(), cam=(8., math.inf, 0., True)) is None and a.cam.dist is None, "no speed = no lead"
  assert cam(CAM_STOOD + CAM_OFF[:4] + [(math.nan, math.nan)] * 4 + CAM_OFF[8:])[0] is not None, "it drove on in the hole"


def test_why_names_the_state_of_the_lead_that_decides():
  a = new()
  for o, why in ((dict(cam=(8., 0., 0., True)), "camNotStood"), (dict(ford=9.), "fordNotStood"), ({}, "noLead")):
    for _ in range(8):   # longer than a hole
      step(a, **o)
    assert a.why == why
  assert cam(CAM_STOOD)[1].why == "camNotLeft" and ford(STOOD)[1].why == "fordNotLeft"


@pytest.mark.parametrize("d,v", [(math.nan, 2.), (math.inf, 2.), (-.1, 2.), (8., math.inf), (8., math.nan)])
def test_a_lead_without_a_number_is_no_departure_for_the_alert(d, v):
  a = new()
  assert events(a, [(3., True, 5., lead(d=6., vl=0.)), (2., False, 60., lead(d=d, vl=v))]) == []
  assert events(a, [(1., False, 60., lead(d=16., vl=3.))]) == ["lead"], "the alert is not used up"


def test_the_camera_does_not_start_while_fords_car_stands():
  _, a = cam(CAM_STOOD, ford=9.)
  t, a = cam(CAM_OFF, a, ford=9.)
  assert t is None and a.why == "fordStands"
  assert cam([(11., 2.)], a, ford=18.)[0] == 1, "Ford's car is far away: the camera decides"
  for before, after in ((9., 9.6), (16.5, 16.5), (math.nan, 12.)):   # it crept and stands, it is 14 to 17 m away, it is new
    _, a = cam(CAM_STOOD, ford=before)
    assert cam(CAM_OFF[:3], a, ford=after)[0] is None and cam(CAM_OFF[3:], a, ford=after)[0] is None and a.why == "fordStands"


def both(cams, fords, a):
  return [step(a, cam=(*c, 0., True), ford=f) for c, f in zip(cams, fords, strict=True)]


def test_the_camera_starts_when_fords_car_moves_too():
  _, a = cam(CAM_STOOD, ford=14.5)   # never near: `ford` itself cannot start
  assert both(CAM_OFF, off(14.5, 2., 1.45), a).index(au.GO_ACCEL) == 9 and a.path == "cam"
  _, a = cam(CAM_STOOD)
  assert cam([(8. + .25 * i, 5.) for i in range(1, 16)], a, stop_mpc=True)[0] is None
  assert cam([(8. + .25 * i, 5.) for i in range(16, 30)], a)[0] == 10, "a fast lead that the MPC held back is the same lead"


def test_fords_car_ends_a_camera_start():
  go = CAM_STOOD + CAM_OFF
  driving = [(11. + .1 * i, 2.) for i in range(60)]
  for fords, end, tick in (([12.] * 60, "fordOther", 6), ([6.] * 60, "fordOther", 0), (off(12., 2., 3.), "", None),
                           ([d if i % 7 == 0 else FAR for i, d in enumerate(off(12., 2., 2.4))] + [FAR] * 12, "", None),   # 09:35:42: it flickers
                           (off(12., 2., 1.) + [14.1 - .3 * i for i in range(40)], "fordOther", None)):
    _, a = cam(go)
    a.t = 0.
    got = both(driving, fords, a)
    assert a.end == end and (None in got) is bool(end) and (tick is None or got.index(None) == tick), (fords[:3], a.end)
  _, a = cam(CAM_STOOD + CAM_OFF[:10])
  assert a.path == "cam" and both(driving, [12.] * 60, a).index(None) == 6, "Ford's first object comes in the next tick"
  _, a = cam(CAM_STOOD, ford=14.5)
  both(CAM_OFF[:20], off(14.5, 2., 1.), a)
  assert a.path == "cam"
  got = both(driving, [16.5] * 60, a)
  assert a.end == "fordStopped" and got.index(None) * DT == pytest.approx(au.FORD_STOP_S, abs=.11), "the car that left has a second, as after `ford`"


def test_a_far_car_of_ford_is_no_judge():
  driving = [(11. + .1 * i, 2.) for i in range(40)]
  # it stands; then our lead; then one that stands
  for fords, end in (([25.] * 40, ""), ([25.] * 9 + off(11., 2., 1.55), ""), ([25.] * 9 + [11.] * 31, "fordOther")):
    _, a = cam(CAM_STOOD, ford=25.)
    assert a.why == "camNotLeft"
    cam(CAM_OFF[:12], a, ford=25.)
    assert a.path == "cam"
    both(driving, fords, a)
    assert a.end == end and (a.path is None) is bool(end), (fords[-1], a.end)


  _, a = cam(CAM_STOOD, ford=17.5)
  cam(CAM_OFF[:12], a, ford=17.5)
  both([(9.2 + .3 * i, 6.) for i in range(1, 36)], [17.5] * 35, a)
  assert a.path == "cam", "also when the camera's lead is even further away"


def test_a_hole_of_ford_does_not_change_which_car_is_nearer():
  _, a = cam(CAM_STOOD + CAM_OFF[:12])
  both([(9.2 + .3 * i, 6.) for i in range(1, 12)], [9.3 + .3 * i for i in range(1, 7)] + [FAR] * 5, a)
  assert a.path == "cam", "15:43:56: the camera's lead drives on in the hole"
  a = new()
  both(CAM_STOOD + CAM_OFF[:15], [FAR] * 80 + [4.5 + .04 * i for i in range(9)] + [FAR] * 6, a)
  assert a.n == 0 and a.why == "fordStands", "the nearer car is still there in the hole"


def test_a_car_of_ford_when_the_camera_has_lost_its_lead():
  lost, creeps = (math.nan, math.nan), [.02 * i for i in range(20)]
  _, a = cam(CAM_STOOD + CAM_OFF[:12])   # Ford sees the lead only beyond 17 m, then a car at 11 m
  both([lost] * 20, off(17.1, 2., .6) + [FAR] * 8, a)
  assert a.path == "cam"
  assert both([lost], [11.], a) == [None] and a.end == "fordOther"
  a = new()   # Ford sees nothing, the lead drives from 5 to 12 m, then a car at 6 m
  both([(5., 0.)] * 80 + [(5. + .2 * i, 4.) for i in range(1, 36)], [FAR] * 115, a)
  both([lost] * 8, [FAR] * 8, a)
  assert a.path == "cam", "a lost lead alone does not end it"
  assert both([lost], [6.], a) == [None] and a.end == "fordOther"
  _, a = cam(CAM_STOOD + CAM_OFF[:12])
  assert both([lost] * 20, [11. + d for d in creeps], a).index(None) == 6, "not in a hole of 0.3 s"
  a = new()   # the car that Ford had at the start
  both(CAM_STOOD + CAM_OFF[:12], [14.5] * 80 + off(14.5, 2., .6), a)
  both([lost] * 16, off(15.7, 1., .8), a)
  assert a.path == "cam"


def test_a_new_car_of_ford_nearer_than_its_last_one():
  _, a = cam(CAM_STOOD + CAM_OFF[:12])
  both([(9.3 + .1 * i, 2.) for i in range(28)], off(11., 2., 1.) + [FAR] * 8, a)
  assert a.path == "cam"
  both([(12.1, 2.)], [11.5], a)
  assert a.end == "fordOther"


def test_a_car_of_ford_that_came_back_does_not_use_up_the_start():
  back, stopped = [11.9] * 77 + [10.1 + .1 * i for i in range(8)], [10.] * 74 + [9.5] * 3 + [9.55 + .05 * i for i in range(8)]
  for fords, end in ((back, "fordBack"), (stopped, "fordStopped")):
    a = new()
    both(CAM_STOOD[:75] + CAM_OFF[:10], fords, a)
    assert a.ford.grows() and a.ford.ended(a.ford.n) == end and a.n == 0 and a.why == "fordStands"


def test_a_car_of_ford_nearer_than_the_cameras_lead_creeps():
  creeps = [4.5 + .025 * i for i in range(60)]
  stood, leaves = [(11., 0.)] * 80, [(11. + .11 * i, 2.2) for i in range(1, 40)]
  a = new()
  both(stood + leaves, [FAR] * 83 + creeps[:36], a)
  assert a.n == 0 and a.why == "fordStands", "it holds the start"
  a = new()
  both(stood + leaves[:12], [FAR] * 92, a)
  assert a.path == "cam" and both([leaves[12]], creeps[:1], a) == [None] and a.end == "fordOther", "it ends the start"
  a = new()
  step(a, "lead", cam=(11., 2., 0., True))
  both([(12., 2.)] * 3, creeps[:3], a)
  assert a.path == "lead", "only for a camera start"
  a = new()   # the same car of Ford goes with the lead, then only the lead goes on
  both(stood + leaves[:12], [15.] * 80 + off(15., 1., .6), a)
  assert a.path == "cam"
  both([(12.3 + .3 * i, 6.) for i in range(1, 19)], [15.6 + .025 * i for i in range(1, 19)], a)
  assert a.end == "fordOther" and a.t < au.FORD_STOP_S


def test_the_lead_passes_17_m_and_comes_back():
  a = new()
  both([(13., 0.)] * 80 + [(13. + .1 * i, 2.) for i in range(1, 21)], [15.] * 80 + off(15., 2., 1.), a)
  assert a.path == "cam"
  both([(15.1, 1.)] * 7, [17.1] * 7, a)
  assert a.status()["ford"] == 17.1
  both([(14.9, 1.)] * 3, [16.9] * 3, a)
  assert a.path == "cam"
  both([(15.1 + .05 * i, 1.) for i in range(11)], [17.3] * 2 + [FAR] * 8 + [16.5], a)
  assert a.path == "cam", "Ford lost it beyond 17 m and sees it again nearer"


def test_the_lead_hesitates_below_17_m_and_then_drives_on():
  a = new()
  both([(13.5, 0.)] * 80 + [(13.5 + .1 * i, 2.) for i in range(1, 11)], [15.95] * 80 + off(15.95, 2., .5), a)
  assert a.path == "cam"
  both([(14.5 + .02 * i, .6) for i in range(15)] + [(14.8 + .3 * i, 6.) for i in range(1, 6)],
       [16.95 + .05 * i / 14 for i in range(15)] + [17.15 + .3 * i for i in range(5)], a)
  assert a.path == "cam"


def test_a_ford_start_needs_an_object_that_did_not_come_back():
  _, a = ford([14.] * 5 + [12.5] * 5 + [11.] * 70)
  assert ford(off(11., 2., .9), a)[0] is None and a.ford.ended(a.ford.n) == "fordBack"
  assert ford(off(12.8, 2., .5), a)[0] is not None


def test_the_side_of_a_new_lead_is_kept():
  c = au.CamLead()
  for d in (10., 10., 10., 12.1):   # the last one is a new object by its distance, not by its speed
    c.update(d, 0., DT, 5., 0., True)
  n = c.n
  c.update(12.2, 0., DT, 5., 1.4, True)
  assert c.n == n + 1


@pytest.mark.parametrize("o", [dict(active=False), dict(gas=True), dict(obstacle=True)])
def test_the_camera_lead_must_stand_anew(o):
  _, a = cam(CAM_STOOD)
  step(a, cam=(8., 0., 0., True), **o)
  assert cam(CAM_OFF, a)[0] is None


def test_a_camera_start_ends_like_one_by_ford():
  for more, end in (([(10.9, 0.)] * 50, "camStopped"), ([(10.9 - .3 * i, 0.) for i in range(20)], "camBack"), ([(5., 0.)] * 3, "camOther"),
                    ([(math.nan, math.nan)] * 50, "")):
    _, a = cam(CAM_STOOD + CAM_OFF)
    assert a.path == "cam"
    cam(more, a)
    assert a.end == end and (a.path is None) is bool(end), end


def test_the_car_behind_the_one_that_left_ends_the_start_after_0_3_s():
  _, a = ford(STOOD + off(secs=.9))   # 11.35 m
  assert a.path == "ford"
  got = [step(a, ford=13.5) for _ in range(20)]
  assert got.index(None) * DT == pytest.approx(au.FORD_GROW_S, abs=.01) and a.end == "fordOther"


def test_a_speed_that_is_no_number_does_not_stay_in_fords_place():
  _, a = ford(STOOD)
  assert step(a, ford=10., v_ego=math.nan) is None and a.why == "stale"
  assert ford(STOOD + off(), a)[0] is not None


def test_a_pedestrian_while_it_turns_green_only_delays_the_start():
  a, first = new(), None
  for t in range(200):   # green at 3 s, somebody crosses from 3.2 to 6 s and Ford misses him once
    if step(a, a.event(DT, 0., False, True, 5. if t < 60 else 56., NO), obstacle=64 <= t < 120 and t != 90) and first is None:
      first = t
  assert first == pytest.approx(130, abs=1) and a.last == "greenPath"


@pytest.mark.parametrize("path,ends", [("green", True), ("greenPath", True), ("lead", False)])
def test_the_start_ends_when_the_path_is_shut_again_also_while_it_rolls(path, ends):
  for x, secs, end in ((9., .3, True), (0., .3, True), (9., .25, False), (11., 1., False)):
    _, a = paths([(3., 5.), (1., 56.)])
    assert step(a, path) == au.GO_ACCEL
    paths([(secs, x)], a, v_ego=.8)
    assert (step(a, v_ego=.8) is None) is (end and ends) and a.end == ("pathShut" if end and ends else "")


@pytest.mark.parametrize("o", [dict(active=False), dict(gas=True)])
def test_a_car_that_stood_there_before_openpilot_was_on_starts_nothing(o):
  _, a = ford(STOOD, **o)
  assert ford(off(), a)[0] is None and a.n == 0


def test_a_car_that_crept_far_away_starts_nothing():
  creep = [10. + .25 * i * DT for i in range(2000)]   # to 35 m, never fast enough to count as leaving
  t, a = ford(STOOD + creep + off(35.))
  assert t is None and a.n == 0


def test_a_slow_drift_with_holes_is_no_departure():
  assert ford(STOOD + [10. + .11 * i * DT if i % 6 == 0 else FAR for i in range(1200)])[0] is None


def rolling(kind, seq, d0=9., x=56., **o):
  """The truck stops behind a car that rolls: some ticks of driving, then seq, one distance a tick while the truck stands."""
  a, first = new(), None
  a.path_x = x
  last = d0
  for i, d in enumerate([d0] * 20 + seq):
    v = max((d - last) / DT, 0.) if math.isfinite(d) and math.isfinite(last) else 1.
    k = dict(v_ego=2. if i < 20 else 0.) | (dict(ford=d) if kind == "ford" else dict(cam=(d, 1. if i < 20 else v, 0., True)))
    if i == 20:
      k |= o
    if step(a, **k) is not None and first is None:
      first = i - 19
    last = d
  return first, a


@pytest.mark.parametrize("kind", ["ford", "cam"])
def test_a_car_that_never_stood_starts_us(logs, kind):  # noqa: F811
  t, a = rolling(kind, off(9., 2.))
  assert t * DT == pytest.approx(au.ROLL_GAIN / 2., abs=.06) and a.path == kind
  assert a.status()["go"] == a.status()["last"] == kind + "Roll"
  assert any(kind + "Roll" in str(r.msg) for r in logs.records), "the log names it"


R = off(9., 2.)


@pytest.mark.parametrize("kind", ["ford", "cam"])
@pytest.mark.parametrize("name,seq,o,why", [
  ("the path ends near", R, dict(x=29.), "RollsPathNear"), ("no path", R, dict(x=math.nan), "RollsPathNear"),
  ("it came while we stood", [FAR] * 8 + R, {}, "NotStood"), ("openpilot was off", R, dict(active=False), "NotStood"), ("gas", R, dict(gas=True), "NotStood"),
  ("an obstacle", R, dict(obstacle=True), "NotStood"), ("another car", [d + 2.5 for d in R], {}, "NotStood"),
  ("it was never near", off(14.1, 2., 1.4), dict(d0=14.1), "Rolls"), ("it creeps 1.4 m and stops", off(9., 2., .7) + [10.4] * 60, {}, None),
  ("too slow", off(9., .9, 5.), {}, None), ("lost for 0.35 s", R[:5] + [FAR] * 7 + R[12:], {}, "NotStood")])
def test_a_rolling_car_no_start(kind, name, seq, o, why):
  t, a = rolling(kind, seq, **o)
  assert t is None and a.n == 0, name
  assert why is None or a.why == kind + why


@pytest.mark.parametrize("kind", ["ford", "cam"])
def test_a_start_behind_a_rolling_car_ends(kind):
  def then(a, d, v=1., n=30):
    return [step(a, **(dict(ford=d + v * i * DT) if kind == "ford" else dict(cam=(d + v * i * DT, v, 0., True)))) for i in range(n)]
  a = rolling(kind, R[:20])[1]
  assert a.path == kind and None not in then(a, 11.1)
  a = rolling(kind, R[:20])[1]
  a.short_s = au.PATH_SHUT_S   # it turned off on red, or it closes up in a queue
  assert then(a, 11.1)[0] is None and a.end == "pathShut"
  a = rolling(kind, R[:20])[1]
  assert then(a, 11., 0.).index(None) * DT <= au.FORD_STOP_S and a.end == kind + "Stopped"
  a = (ford(STOOD + off()) if kind == "ford" else cam(CAM_STOOD + CAM_OFF))[1]
  a.short_s = a.shut_s = au.PATH_SHUT_S
  assert then(a, a.status()[kind] + .1)[0] == au.GO_ACCEL and a.last == kind, "behind a car that stood the path is no condition"


def _stops(kind, last=None, before=9., seq=None):
  """before: the distance while the truck still drives, last: what is different in its last driving tick."""
  a = new()
  a.path_x = 56.
  for i, d in enumerate([before] * 20 + (seq or R)):
    k = dict(v_ego=.55 if i < 20 else 0.) | (dict(ford=d) if kind == "ford" else dict(cam=(*((d,) if isinstance(d, float) else d), 2., 0.)[:3] + (True,)))
    step(a, **k | (last or {} if i == 19 else {}))
  return a


@pytest.mark.parametrize("kind", ["ford", "cam"])
@pytest.mark.parametrize("last", [dict(active=False), dict(gas=True), dict(stale=True), dict(obstacle=True), dict(v_ego=math.nan)])
def test_a_reason_in_the_last_driving_tick_is_no_stop_behind_a_car(kind, last):
  assert _stops(kind).path == kind
  a = _stops(kind, last)
  assert a.n == 0 and a.why == kind + "NotStood"


@pytest.mark.parametrize("kind", ["ford", "cam"])
@pytest.mark.parametrize("hole", range(6))
def test_a_lane_changer_after_an_empty_road_must_stand_first(kind, hole):
  a = _stops(kind, before=FAR, seq=[FAR] * hole + R)
  assert a.n == 0 and a.why == kind + "NotStood"
  if kind == "cam":   # it was beside our lane until we stopped
    assert _stops(kind, before=(9., 2., 2.5), seq=[(9., 2., 2.5)] * hole + R).n == 0


@pytest.mark.parametrize("kind", ["ford", "cam"])
@pytest.mark.parametrize("ticks", [1, 5, 6])
def test_the_path_must_be_far_for_0_3_s_behind_a_rolling_car(kind, ticks):
  for o in (None, dict(obstacle=True), dict(stale=True)):   # far_s starts anew after these
    a = new()
    for i, d in enumerate([9.] * 20 + R[:20]):
      a.path_x = 56. if o or i >= 40 - ticks else 19.
      k = dict(v_ego=.55 if i < 20 else 0.) | (dict(ford=d) if kind == "ford" else dict(cam=(d, 2., 0., True)))
      step(a, **k)
      if o and i == 39 - ticks:
        a.far_s = 9.
        step(a, **k | o)
        assert a.far_s == 0.
        break
    assert o or a.n == (ticks == 6)
  a.far_s = 9.
  step(a, gas=True)
  assert a.far_s == DT, "anew"


@pytest.mark.parametrize("x,secs,end", [(12., .3, True), (19., .3, True), (19., .25, False), (21., 1., False), (0., .3, True)])
def test_a_red_light_that_holds_the_path_ends_a_start_behind_a_rolling_car(x, secs, end):
  a = rolling("ford", R[:20])[1]
  assert a.path == "ford"
  paths([(secs, x)], a, v_ego=.8)
  assert (step(a, ford=11.1, v_ego=.8) is None) is end and a.end == ("pathShut" if end else "")
  _, a = ford(STOOD + off())
  paths([(secs, x)], a, v_ego=.8)
  assert step(a, ford=11.6, v_ego=.8) == au.GO_ACCEL


def test_a_car_far_ahead_in_the_last_driving_tick_is_not_the_one_we_stop_behind():
  for d in (17., 17.1):
    a = new()
    step(a, v_ego=.55, ford=d, cam=(d, 2., 0., True))
    assert a.ford.met is a.cam.met is (d <= au.FORD_FAR_M)


def test_ford_holds_a_camera_start_behind_a_rolling_car():
  a = new()
  a.path_x = 56.
  for i, d in enumerate([9.] * 20 + R):
    step(a, v_ego=2. if i < 20 else 0., cam=(d, 1. if i < 20 else 2., 0., True), ford=10.)
  assert a.n == 0 and a.why == "fordStands"


# ---------------------------------------------------------------- planner wiring

def _planner(lp, monkeypatch, tmp_path, fp="FORD_F_150_LIGHTNING_MK1", toggle=b"0"):  # noqa: F811
  monkeypatch.setattr("openpilot.selfdrive.controls.lib.pnw_vehicle.CURVE_CONFIG_PATH", str(tmp_path / "absent.json"))
  p = lp.LongitudinalPlanner(car.CarParams.new_message(carFingerprint=fp, brand="x", openpilotLongitudinalControl=True, radarUnavailable=fp.startswith("FORD")))
  f = tmp_path / "toggle"
  if toggle is not None:
    f.write_bytes(toggle)
  p._params = SimpleNamespace(get_param_path=lambda k: str(f))
  return p


LIVE = ("modelV2", "carStatePnw", "radarState", "carState", "controlsState", "selfdriveState")


def _run(p, seq, ford=lambda d: d, stop=True, x=5., active=True, dead=None, obstacle=False, v_ego=0., big=None, mp=.9, radar=None):
  out = []
  for d, v in seq:
    s = _sm(lead(d=d, vl=v, radar=not p.CP.radarUnavailable if radar is None else radar, mp=mp, status=d == d))
    # x: the end of the small model's path. big: Jetlink's message, and pathEnd in it the end of the big model's. bigdrive3pnw: modelV2 is that of the
    # big one while it drives, also in a start by the small model ("start"), and then the message has the small one's path
    jl = {"frameId": 7, "big": True, "pathEnd": 56., "start": False} | (big or {})
    whole = big is not None and (jl["big"] or jl.pop("start"))
    s["modelV2"] = SimpleNamespace(action=SimpleNamespace(shouldStop=stop), position=SimpleNamespace(x=[0., jl["pathEnd"] if whole else x]), frameId=7,
                                   big=whole)
    s["carStatePnw"] = SimpleNamespace(fordLeadDist=ford(d), fordObstacle=obstacle)
    s.alive |= dict.fromkeys(LIVE, True)
    s.valid |= dict.fromkeys(LIVE, True)
    s.updated = dict.fromkeys(LIVE, True)
    s.seen = {"customReserved6": big is not None}
    if big is not None:   # Jetlink's message
      s["customReserved6"] = SimpleNamespace(**jl, smallX=[0., x] if whole else [])
      s.valid["customReserved6"] = True
    if dead:
      getattr(s, dead[0])[dead[1]] = False
    assert p._stopgo_step(s, 0., False, False) is False or not p.CP.radarUnavailable
    out.append(p._autostart_step(s, v_ego, active, False, 0., 1., False))
  return out


def test_the_planner_starts_behind_fords_object(lp, monkeypatch, tmp_path):  # noqa: F811
  p = _planner(lp, monkeypatch, tmp_path)
  assert any(_run(p, STANDS + leaves(6.))) and p.autostart.last == "ford"
  p = _planner(lp, monkeypatch, tmp_path)
  assert any(_run(p, STANDS + leaves(6.), ford=lambda d: math.nan)) and p.autostart.last == "cam"
  p = _planner(lp, monkeypatch, tmp_path)
  assert not any(_run(p, STANDS + leaves(6.), ford=lambda d: 7.5)) and p.autostart.why == "fordStands"
  _run(p, STANDS[:1], dead=("valid", "radarState"))
  assert p.autostart.cam.dist is None, "old radarState is no lead"
  _run(p, STANDS)
  assert any(_run(p, leaves(16.), stop=False, x=60.)) and p.autostart.last == "lead", "the alert's path needs no Ford object"


def test_the_planner_starts_on_the_path_while_the_model_says_stop(lp, monkeypatch, tmp_path):  # noqa: F811
  p = _planner(lp, monkeypatch, tmp_path)
  monkeypatch.setitem(globals(), "lead", lambda **k: NO)
  assert not any(_run(p, STANDS, ford=lambda d: math.nan))
  assert any(_run(p, STANDS, ford=lambda d: math.nan, x=56.)) and p.autostart.last == "greenPath"


@pytest.mark.parametrize("big,dead,goes", [
  (None, None, True), ({}, None, True), ({"big": False, "pathEnd": 12.}, None, True), ({"big": False, "pathEnd": math.nan}, None, True),
  ({"pathEnd": 12.}, None, False), ({"pathEnd": math.nan}, None, False), ({"frameId": 6}, None, False), ({}, ("valid", "customReserved6"), False),
  ({"big": False, "frameId": 6}, None, True),   # bigdrive3pnw: modelV2 itself says that it is the small model's
  ({"big": False, "start": True, "pathEnd": 12.}, None, True), ({"big": False, "start": True, "frameId": 6}, None, False)])
def test_the_model_that_drives_must_see_the_way_too(lp, monkeypatch, tmp_path, big, dead, goes):  # noqa: F811
  """Either of the two may see the red light that the other one misses. A start by the small model is its own decision."""
  p = _planner(lp, monkeypatch, tmp_path)
  _run(p, [(9., 1.)] * 20, x=56., v_ego=2., big=big, dead=dead)
  assert any(_run(p, [(d, 2.) for d in R], x=56., big=big, dead=dead)) is goes and p.autostart.last == ("fordRoll" if goes else None)
  p = _planner(lp, monkeypatch, tmp_path)
  monkeypatch.setitem(globals(), "lead", lambda **k: NO)
  _run(p, STANDS, ford=lambda d: math.nan, big=big, dead=dead)
  assert any(_run(p, STANDS, ford=lambda d: math.nan, x=56., big=big, dead=dead)) is goes and p.autostart.last == ("greenPath" if goes else None)


RED, OPEN, OFF, LOST = {"pathEnd": 12.}, {"pathEnd": 56.}, {"big": False}, {"frameId": 6}
NO_CAR = dict(ford=lambda d: math.nan)


@pytest.mark.parametrize("before, x, after", [(RED, 56., OFF), (RED, 56., None), (OFF, 12., OPEN)])
@pytest.mark.parametrize("lost", [0, 1, 20])
@pytest.mark.parametrize("stop", [True, False])   # greenPath and green
def test_no_start_when_another_model_takes_over(lp, monkeypatch, tmp_path, before, x, after, lost, stop):  # noqa: F811
  """Neon: the driving model changes at a red light, a blinker is enough. Messages that are lost in between hide nothing."""
  p = _planner(lp, monkeypatch, tmp_path)
  monkeypatch.setitem(globals(), "lead", lambda **k: NO)
  assert not any(_run(p, STANDS * 2, x=x, big=before, **NO_CAR))
  assert not any(_run(p, STANDS[:1] * lost, x=56., big=LOST, stop=stop, **NO_CAR))
  assert not any(_run(p, STANDS * 2, x=56., big=after, stop=stop, **NO_CAR))
  assert not any(_run(p, STANDS * 2, x=12., big=after, **NO_CAR)) and any(_run(p, STANDS, x=56., big=after, stop=stop, **NO_CAR)), "closed, then open"


def test_a_stop_of_a_model_that_is_not_known_is_no_red_light(lp, monkeypatch, tmp_path):  # noqa: F811
  """Neon: the small model saw no red light, only the lost messages had a stop."""
  p = _planner(lp, monkeypatch, tmp_path)
  monkeypatch.setitem(globals(), "lead", lambda **k: NO)
  for big, stop in ((OFF, False), (LOST, True), (OFF, False)):
    assert not any(_run(p, STANDS * 3, x=56., big=big, stop=stop, **NO_CAR))


@pytest.mark.parametrize("red, green", [((56., RED), (56., OPEN)), ((12., OFF), (56., OFF))])   # (small model's path, Jetlink's message)
@pytest.mark.parametrize("lost", [1, 20])
@pytest.mark.parametrize("stop, wait", [(True, au.PATH_GO_S), (False, .3)])
def test_lost_messages_of_the_same_model_only_delay_the_start(lp, monkeypatch, tmp_path, red, green, lost, stop, wait):  # noqa: F811
  p = _planner(lp, monkeypatch, tmp_path)
  monkeypatch.setitem(globals(), "lead", lambda **k: NO)
  k = dict(stop=stop, **NO_CAR)
  _run(p, STANDS * 2, x=red[0], big=red[1], **NO_CAR)
  assert not any(_run(p, STANDS[:1] * 4, x=green[0], big=green[1], **k)) and not any(_run(p, STANDS[:1] * lost, x=56., big=LOST, **k))
  out = _run(p, STANDS, x=green[0], big=green[1], **k)
  assert out.index(au.GO_ACCEL) + 1 == round(wait / DT), "all of the open time counts after the lost ones"


@pytest.mark.parametrize("x, big", [(56., {"pathEnd": 15.}), (15., {})])
def test_a_red_light_that_only_one_of_the_models_sees_ends_a_roll_start(lp, monkeypatch, tmp_path, x, big):  # noqa: F811
  p = _planner(lp, monkeypatch, tmp_path)
  _run(p, [(9., 1.)] * 20, x=56., v_ego=2., big={})
  out = _run(p, [(d, 2.) for d in R[:20]], x=56., big={})
  assert out[-1] and not _run(p, [(d, 2.) for d in R[20:]], x=x, big=big)[-1] and p.autostart.end == "pathShut"


@pytest.mark.parametrize("toggle,on", [(b"1", False), (b"", None), (b"x", None), (b"1\n", None), (None, None)])
def test_toggle_off_or_damaged_is_no_start(lp, logs, monkeypatch, tmp_path, toggle, on):  # noqa: F811
  p = _planner(lp, monkeypatch, tmp_path, toggle=toggle)
  assert not any(_run(p, STANDS + leaves(7.5))) and p.autostart_on is on
  assert sum("DisableAutoStart unreadable" in r.getMessage() for r in logs.records) == (on is None)


@pytest.mark.parametrize("which", ["alive", "valid"])
@pytest.mark.parametrize("name", ["modelV2", "radarState", "carState", "controlsState", "selfdriveState"])
def test_a_dead_or_invalid_input_ends_the_go(lp, monkeypatch, tmp_path, name, which):  # noqa: F811
  p = _planner(lp, monkeypatch, tmp_path)
  p.autostart.path = "lead"
  assert _run(p, [(6., 0.)]) == [au.GO_ACCEL]
  assert _run(p, [(6., 0.)], dead=(which, name)) == [None] and p.autostart.end == "stale"


def test_fords_obstacle_or_a_dead_message_ends_the_go(lp, monkeypatch, tmp_path):  # noqa: F811
  p = _planner(lp, monkeypatch, tmp_path)
  p.autostart.path = "lead"
  assert _run(p, [(6., 0.)]) == [au.GO_ACCEL]
  assert _run(p, [(6., 0.)], obstacle=True) == [None] and p.autostart.end == "fordObstacle"
  for which in ("alive", "valid"):
    p.autostart.path = "lead"
    assert _run(p, [(6., 0.)], dead=(which, "carStatePnw")) == [None] and p.autostart.end == "noFordMsg"


@pytest.mark.parametrize("toggle,on", [(b"0", True), (b"1", False), (b"x", None)])
def test_the_toggle_is_read_while_parked(lp, logs, monkeypatch, tmp_path, toggle, on):  # noqa: F811
  p = _planner(lp, monkeypatch, tmp_path, toggle=toggle)
  assert _run(p, [(6., 0.)] * 3, active=False) == [None] * 3 and p.autostart_on is on
  assert sum("DisableAutoStart unreadable" in r.getMessage() for r in logs.records) == (on is None)


def test_an_exception_is_no_go_and_is_logged(lp, logs, monkeypatch, tmp_path):  # noqa: F811
  p = _planner(lp, monkeypatch, tmp_path)
  p.autostart.path = "green"
  p.autostart.open_s = p.autostart.held_s = p.autostart.no_car_s = p.autostart.ford.stood_s = 1.
  p.autostart.pending = "lead"
  p.autostart.path_x = p.autostart.ford.dist = p.autostart.cam.dist = 9.
  detector = p.autostart.detector
  p.autostart.event = None
  p._stopgo_err_t = lp.time.monotonic()   # another log line of the hand-off does not hide it
  assert _run(p, [(6., 0.)] * 3) == [None] * 3 and p.autostart.path is None
  a = p.autostart
  assert (a.clear_s, a.open_s, a.held_s, a.no_car_s, a.ford.stood_s, a.pending, a.why) == (0., 0., 0., 0., 0., None, "error")
  assert a.detector is not detector
  assert {a.status()[k] for k in ("ford", "cam", "pathX")} == {None}
  assert sum("autostart2pnw: step FAILED" in r.getMessage() and r.exc_info is not None for r in logs.records) == 1


def test_a_dead_ford_message_is_logged_once(lp, logs, monkeypatch, tmp_path):  # noqa: F811
  def said():
    return sum("carStatePnw alive=" in r.getMessage() for r in logs.records)
  p = _planner(lp, monkeypatch, tmp_path)
  _run(p, [(6., 0.)] * 98, dead=("alive", "carStatePnw"))
  assert said() == 0
  _run(p, [(6., 0.)] * 200, dead=("alive", "carStatePnw"))
  assert said() == 1


def test_a_dead_ford_message_in_park_is_not_logged(lp, logs, monkeypatch, tmp_path):  # noqa: F811
  p = _planner(lp, monkeypatch, tmp_path)
  _run(p, [(6., 0.)] * 300, dead=("valid", "carStatePnw"), active=False)
  assert not any("carStatePnw alive=" in r.getMessage() for r in logs.records)


# ---------------------------------------------------------------- autostartall3pnw: the cars without Ford's lead object

OTHERS = pytest.mark.parametrize("fp", ["TESLA_MODEL_S_HW3", "HYUNDAI_IONIQ_5", "FORD_F_150_MK14"])
# what card sends there is no reason for or against anything, whatever it says
BAD_FORD = pytest.mark.parametrize("o", [NO_CAR, dict(ford=lambda d: 5.), dict(obstacle=True),
                                         dict(dead=("alive", "carStatePnw")), dict(dead=("valid", "carStatePnw"))])


@OTHERS
@BAD_FORD
def test_a_start_behind_a_car_needs_nothing_of_fords(lp, logs, monkeypatch, tmp_path, fp, o):  # noqa: F811
  p = _planner(lp, monkeypatch, tmp_path, fp=fp)
  assert not any(_run(p, STANDS * 4, **o)) and p.autostart.why == "camNotLeft"
  assert any(_run(p, leaves(6.), **o)) and p.autostart.last == "cam" and p.autostart.status()["ford"] is None
  assert not any("carStatePnw" in r.getMessage() for r in logs.records)


@OTHERS
@BAD_FORD
@pytest.mark.parametrize("stop,last", [(True, "greenPath"), (False, "green")])
def test_a_start_on_a_free_path_needs_nothing_of_fords(lp, monkeypatch, tmp_path, fp, o, stop, last):  # noqa: F811
  p = _planner(lp, monkeypatch, tmp_path, fp=fp)
  monkeypatch.setitem(globals(), "lead", lambda **k: NO)
  assert not any(_run(p, STANDS * 2, **o))
  assert any(_run(p, STANDS, x=56., stop=stop, **o)) and p.autostart.last == last


def test_a_radar_point_that_the_camera_does_not_confirm_starts_nothing(lp, monkeypatch, tmp_path):  # noqa: F811
  for mp, radar, goes in ((0., True, False), (sg.MIN_MODEL_PROB, True, True), (.9, False, False)):
    p = _planner(lp, monkeypatch, tmp_path, fp="TESLA_MODEL_S_HW3")
    assert any(_run(p, STANDS + leaves(6.), mp=mp, radar=radar)) is goes


def test_one_tick_of_the_cameras_own_place_does_not_end_a_go_with_a_radar(lp, monkeypatch, tmp_path):  # noqa: F811
  """2026-12-21 08:24:40: the radar had the lead at 12.9 m, the camera alone at 8.1 m for one tick."""
  p = _planner(lp, monkeypatch, tmp_path, fp="TESLA_MODEL_S_HW3")
  assert _run(p, STANDS + leaves(6.)[:30])[-1] and p.autostart.last == "cam"
  d, v = leaves(6.)[30]
  assert _run(p, [(d - 4.8, v)], radar=False)[0] and all(_run(p, leaves(6.)[31:45]))


GONE = [(math.nan, math.nan)]
LOST_TICKS = round(au.LOST_S / DT)


def _close(p, seq, **o):
  """The planner behind these leads, nan = none. -> the first tick of a start, None = none."""
  out = _run(p, seq, **dict(x=56., stop=False) | o)
  return next((i for i, floor in enumerate(out) if floor is not None), None)


@OTHERS
@pytest.mark.parametrize("stop", [False, True])   # `lead`, or `greenPath` while the model says stop
def test_a_close_car_that_is_lost_while_it_stands_holds_the_start(lp, monkeypatch, tmp_path, fp, stop):  # noqa: F811
  for secs in (1.2, 2.05, 3.8):   # recorded: the camera's car 2.05 s, any radar point 3.8 s
    p = _planner(lp, monkeypatch, tmp_path, fp=fp)
    assert _close(p, STANDS * 2, stop=True, x=5.) is None
    assert _close(p, GONE * round(secs / DT), stop=stop) is None and p.autostart.why == "carLost"
    assert _close(p, [(6., 0.)] * 100, stop=stop) is None and p.autostart.n == 0, "it is back"
    assert _close(p, leaves(6.), stop=stop) is not None and p.autostart.last == "cam", "now it leaves"


@pytest.mark.parametrize("stop,last", [(False, "lead"), (True, "greenPath")])
def test_a_close_car_that_stays_away_only_delays_the_start(lp, monkeypatch, tmp_path, stop, last):  # noqa: F811
  """It turned off, and nobody saw it move."""
  p = _planner(lp, monkeypatch, tmp_path, fp="TESLA_MODEL_S_HW3")
  assert _close(p, STANDS * 2, stop=True, x=5.) is None
  assert _close(p, GONE * 200, stop=stop) == LOST_TICKS - 1 and p.autostart.last == last


def test_the_next_car_in_the_queue_does_not_stand_for_the_lost_one(lp, monkeypatch, tmp_path):  # noqa: F811
  p = _planner(lp, monkeypatch, tmp_path, fp="TESLA_MODEL_S_HW3")
  assert _close(p, STANDS * 2, stop=True, x=5.) is None
  assert _close(p, [(18., 0.)] * 200) == LOST_TICKS - 1


def test_the_car_counts_while_only_the_radar_still_has_it(lp, monkeypatch, tmp_path):  # noqa: F811
  p = _planner(lp, monkeypatch, tmp_path, fp="TESLA_MODEL_S_HW3")
  for mp in (.9, 0.):
    assert _close(p, [(6., 0.)] * 100, stop=True, x=5., mp=mp) is None
  assert _close(p, GONE * 200) == LOST_TICKS - 1


def test_a_close_car_that_was_seen_to_leave_holds_nothing(lp, monkeypatch, tmp_path):  # noqa: F811
  """With and without the hold the start is in the same tick, also when the camera or the radar loses the car on its way."""
  for more in (leaves(6.), leaves(6., 1.5, .5) + GONE * 40):
    for radar in (True, False):
      ticks = []
      for hold in (True, False):
        p = _planner(lp, monkeypatch, tmp_path, fp="TESLA_MODEL_S_HW3")
        assert p.autostart.close is not None
        if not hold:
          p.autostart.close = None
        assert _close(p, STANDS * 2, stop=True, x=5.) is None
        ticks.append(_close(p, more, radar=radar))
      assert ticks[0] == ticks[1] is not None


@pytest.mark.parametrize("v", [1.5, 4.])
@pytest.mark.parametrize("d", [1., 3.])
@pytest.mark.parametrize("at", [-10, -1, 0, 1, 2, 3, 5, 8, 12, 20])
def test_one_tick_of_the_cameras_own_place_costs_no_start(lp, monkeypatch, tmp_path, v, d, at):  # noqa: F811
  """The camera alone has the car nearer for one tick, before it leaves or on its way (at = tick of the departure)."""
  first = {}
  for hold in (True, False):
    p = _planner(lp, monkeypatch, tmp_path, fp="TESLA_MODEL_S_HW3")
    if not hold:
      p.autostart.close = None
    seq, k, out = STANDS * 2 + leaves(6., v, 3.), len(STANDS * 2), []
    for i, one in enumerate(seq):
      blip = i == k + at
      out += _run(p, [(d, one[1])] if blip else [one], x=56. if i >= k else 5., stop=i < k, radar=not blip)
    first[hold] = next(i for i, floor in enumerate(out) if floor is not None)
    assert all(floor is not None for floor in out[first[hold]:]) and p.autostart.n == 1, "and it goes on"
  assert 0 <= first[True] - first[False] <= 7, "at most 0.35 s later"


def test_the_next_car_that_drives_off_does_not_free_the_lost_one(lp, monkeypatch, tmp_path):  # noqa: F811
  p = _planner(lp, monkeypatch, tmp_path, fp="TESLA_MODEL_S_HW3")
  assert _close(p, STANDS * 2, stop=True, x=5.) is None
  assert _close(p, leaves(12., 1.5, 3.)) is None and p.autostart.why == "carLost"


def test_the_place_of_the_lost_car_stays_when_we_roll():
  a = au.AutoStart(lost_hold=True)
  for d, vl, v in [(6., 0., 0.)] * 40 + [(math.nan, 0., 2.)] * 30 + [(7.5 + 1.5 * i * DT, 1.5, 0.) for i in range(20)]:   # the next car was at 10.5 m
    a.event(DT, v, False, True, 5., lead(d=d, vl=vl, status=d == d))
  assert a.lost and a.lost_d == pytest.approx(3.)


def test_a_car_that_camera_and_radar_saw_leave_is_not_lost():
  a = au.AutoStart(lost_hold=True)
  a.clear_s = a.no_car_s = au.CLEAR_S
  cam(CAM_STOOD, a)
  a.lost_s = DT
  assert cam(CAM_OFF, a)[0] is not None and a.path == "cam" and not a.lost


def test_a_car_of_an_earlier_stop_does_not_count(lp, monkeypatch, tmp_path):  # noqa: F811
  """We follow the same car. At the next stop it stands for a moment, and it must stand for 1 s again."""
  p = _planner(lp, monkeypatch, tmp_path, fp="TESLA_MODEL_S_HW3")
  assert _close(p, STANDS * 2, stop=True, x=5.) is None and p.autostart.close.stood()
  _run(p, [(6., 2.)] * 100, x=5., v_ego=2.)
  assert not p.autostart.close.stood() and not p.autostart.close.met
  _run(p, [(6., 0.)] * 10, x=5.)
  assert not p.autostart.lost_s < au.LOST_S


@pytest.mark.parametrize("v", [0., .8])
def test_a_running_start_ends_when_the_car_stands_again_and_is_lost(lp, monkeypatch, tmp_path, v):  # noqa: F811
  p = _planner(lp, monkeypatch, tmp_path, fp="TESLA_MODEL_S_HW3")
  assert _close(p, STANDS * 2, stop=True, x=5.) is None
  assert _close(p, leaves(6., 1.5, .6), radar=False) is not None and p.autostart.path == "lead"
  _close(p, [(6.9 - v * i * DT, 0.) for i in range(5)], radar=False, v_ego=v)
  assert p.autostart.path == "lead"
  assert _run(p, GONE, x=56., stop=False, v_ego=v) == [None] and p.autostart.end == "carLost"
  assert _close(p, GONE * 200) is None, "one start per stop"


def test_radar_points_at_an_empty_red_light_hold_nothing(lp, monkeypatch, tmp_path):  # noqa: F811
  """2026-11-20 17:58: points at 3 to 14 m that the camera never saw came and went for a minute. Also not next to a car that it did see."""
  p = _planner(lp, monkeypatch, tmp_path, fp="TESLA_MODEL_S_HW3")
  assert _close(p, STANDS * 2, stop=True, x=5., mp=0.) is None
  assert _close(p, GONE * 60) < 10
  p = _planner(lp, monkeypatch, tmp_path, fp="TESLA_MODEL_S_HW3")
  for d, mp in ((6., .9), (13., 0.)):
    assert _close(p, [(d, 0.)] * 60, stop=True, x=5., mp=mp) is None
  assert _close(p, GONE * 200) == LOST_TICKS - 61, "since the car, not since the point"


def test_the_lightning_has_its_own_hold(lp, monkeypatch, tmp_path):  # noqa: F811
  p = _planner(lp, monkeypatch, tmp_path)
  assert p.near_car is not None and p.autostart.close is None
  assert _close(p, STANDS * 2, stop=True, x=5., ford=lambda d: math.nan) is None
  assert _close(p, GONE * 40, ford=lambda d: math.nan) < 10 and p.autostart.lost_s == math.inf


def test_only_with_openpilot_longitudinal(lp, monkeypatch, tmp_path):  # noqa: F811
  for fp in ("TESLA_MODEL_S_HW3", "FORD_F_150_LIGHTNING_MK1"):
    for on in (True, False):
      veh = lp.PnwVehicle(car.CarParams.new_message(carFingerprint=fp, brand="x", openpilotLongitudinalControl=on))
      assert veh.auto_start is on and veh.ford_lead_object is (on and fp.startswith("FORD"))
  p = lp.LongitudinalPlanner(car.CarParams.new_message(carFingerprint="TESLA_MODEL_S_HW3", brand="tesla"))
  assert p.autostart is None and p._autostart_step(None, 0., True, False, 0., 1., False) is None
