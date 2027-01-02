"""bigcurve3pnw: VTSC takes the curve from the big driving model's path while that model drives (curve.json vtsc_big_path), through the REAL
VTSCController.cap() and real messages. The default is shadow: both speeds are in the log, and the small model decides."""
import json
import math

import pytest

import openpilot.cereal.messaging as messaging
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib import pnw_vehicle as pv
from openpilot.selfdrive.controls.lib.vtsc_pnw import vtsc_controller as VC
from openpilot.selfdrive.controls.lib.vtsc_pnw import vtsc_pnw as P
from openpilot.selfdrive.controls.lib.vtsc_pnw.tests import release_later_harness as H
from openpilot.selfdrive.modeld.constants import ModelConstants

T = ModelConstants.T_IDXS
V = 30.
CARS = [dict(fp="TESLA_MODEL_S_HW3", brand="tesla"), dict(fp="FORD_F_150_LIGHTNING_MK1", brand="ford")]


def path(curve, v=V):
  """(rate, speed, x) at the 33 T_IDXS. curve = (first m, last m, 1/m, + = right); None = straight."""
  x = [t * v for t in T]
  return [0. if curve is None or not curve[0] <= d <= curve[1] else curve[2] * v for d in x], [v] * 33, x


class Bus(dict):
  """SubMaster's face, with real messages in it."""
  def __init__(self):
    super().__init__()
    self.seen, self.valid = {"customReserved6": False, "customReserved7": False}, {"customReserved6": False, "customReserved7": False}
    cc = H._NS()
    cc.enabled, cc.orientationNED = True, [0., 0., 0.]
    self["carControl"] = cc

  def put(self, service, valid=True):
    msg = messaging.new_message(service, valid=valid)
    self.seen[service], self.valid[service] = True, valid
    self[service] = getattr(msg, service)
    return self[service]


class Rig:
  def __init__(self, mp, tmp_path, mode=None, **car):
    self.file = tmp_path / "curve.json"
    self.file.unlink(missing_ok=True)
    mp.setattr(pv, "CURVE_CONFIG_PATH", str(self.file))
    if mode is not None:
      self.file.write_text(mode if mode[:1] == "{" else json.dumps({"vtsc_big_path": mode}))
    self.logs = []
    for name in ("info", "warning", "error", "exception"):
      for module in (VC, pv):
        mp.setattr(module.cloudlog, name, lambda text, *a, name=name, **kw: self.logs.append((name, text)))
    self.c, self.clock = H.make_controller(mp, **(car or CARS[0]))
    mp.setattr(VC, "apex_turn_direction", P.apex_turn_direction)   # the harness has a dummy
    self.c._read_map = lambda: None
    self.bus, self.frame = Bus(), 100

  def tick(self, small=None, big=None, late=0, source=None, answer=None, v=V, v_set=33.):
    """One 20 Hz frame. small, big: curves as in path(). big "off" = no message from the Jetlink side at all. late: frames. source, answer: fields."""
    self.frame += 1
    self.clock[0] += DT_MDL
    m = self.bus.put("modelV2")
    m.frameId = self.frame
    m.orientationRate.t = T
    m.orientationRate.z, m.velocity.x, m.position.x = path(small, v)
    if big != "off":
      s = self.bus.put("customReserved6")
      s.frameId, s.big = self.frame, True
      for key, value in (source or {}).items():
        setattr(s, key, value)
      a = self.bus.put("customReserved7")
      a.answer.frameId = self.frame - late
      a.rate, a.speed, a.x = path(big, v)
      for key, value in (answer or {}).items():
        setattr(a.answer if key == "dropReason" else a, key, value)
    self.c.cap(self.bus, v_set, v)
    return self.c.msg["vTarget"]

  def whole(self):
    """All that VTSC gives to the car and the log, but the fields of this feature."""
    return dict(self.c.msg), {k: v for k, v in self.c.overlay_payload().items() if not k.startswith(("big", "capSmall", "capBig"))}


@pytest.fixture
def rig(monkeypatch, tmp_path):
  return lambda mode=None, **car: Rig(monkeypatch, tmp_path, mode, **car)


def record(r, ticks):
  """The whole output after each tick. One rig after the other: they share the clock and the file."""
  out = []
  for kw in ticks:
    r.tick(**kw)
    out.append(r.whole())
  return out


SHARP = (150., 220., .01)     # safe at about 16 m/s, from 5 s ahead


# -- which path ------------------------------------------------------------------------------------

def nan_at(i):
  return [math.nan if j == i else 0. for j in range(33)]


@pytest.mark.parametrize("why, kw", [
  ("noJetlink", dict(big="off")), ("smallDrives", dict(source={"big": False})), ("sourceUnknown", dict(source={"frameId": 7})),
  ("dropped", dict(answer={"dropReason": "late"})), ("late", dict(late=5)), ("late", dict(late=-1)),
  ("short", dict(answer={"rate": [0.] * 32})), ("short", dict(answer={"x": []})),
  ("implausible", dict(answer={"rate": nan_at(20)})), ("implausible", dict(answer={"speed": nan_at(0)})), ("implausible", dict(answer={"x": nan_at(32)})),
  ("implausible", dict(answer={"rate": [3.] * 33})), ("implausible", dict(answer={"x": [1e4] * 33})), ("implausible", dict(answer={"speed": [-9.] * 33}))])
def test_each_reason_gives_the_small_models_curve(rig, why, kw):
  off = record(rig("off"), [dict(small=SHARP, big="off")] * 40)
  assert record(r := rig("act"), [{"small": SHARP, "big": None} | kw] * 40) == off and off[-1][0]["vTarget"] < 32.
  assert r.c.vision["visionWhy"] == why and r.c.vision["visionSource"] == "small"
  assert any(why in text for _, text in r.logs)


@pytest.mark.parametrize("service", ["customReserved6", "customReserved7"])
def test_a_message_that_is_not_valid_or_never_came(rig, service):
  r = rig("act")
  r.tick()
  r.bus.valid[service] = False
  assert P.big_path(r.bus, V)[:2] == (None, {"customReserved6": "sourceUnknown", "customReserved7": "noAnswer"}[service])
  r.bus.valid[service], r.bus.seen[service] = True, False
  assert P.big_path(r.bus, V)[:2] == (None, {"customReserved6": "noJetlink", "customReserved7": "noAnswer"}[service])


def test_the_age_moves_the_path_nearer(rig):
  r = rig("act")
  r.tick(big=SHARP, late=4)
  got, why, age = P.big_path(r.bus, V)
  assert why == "" and age == pytest.approx(.2)
  assert got.position.x == pytest.approx([t * V - 6. for t in T]) and got.orientationRate.t == pytest.approx([t - .2 for t in T])
  assert r.c.vision["bigAge"] == pytest.approx(.2)


@pytest.mark.parametrize("car", CARS)
def test_act_brakes_for_a_curve_that_only_the_big_model_sees(rig, car):
  assert record(rig("off", **car), [dict(big=SHARP)] * 40)[-1][0]["vTarget"] == 33.
  r = rig("act", **car)
  assert record(r, [dict(big=SHARP)] * 40)[-1][0]["vTarget"] < 32.
  assert r.c.vision["visionSource"] == "big" and r.c.vision["visionWhy"] == "" and r.c.vision["visionActs"]
  _, d, v_curve, _ = r.c._big_curve   # before the Lightning's own curve penalty
  assert math.isnan(r.c.vision["capSmall"]) and r.c.vision["capBig"] == pytest.approx(P.brake_cap_for_apex(v_curve, d, V, r.c.tune["A_DECEL"]))
  p = r.c.overlay_payload()
  assert (p["bigMode"], p["bigSrc"], p["bigWhy"]) == ("act", "big", "") and p["bigK"] == .01 and p["capSmall"] is None
  json.dumps(p, allow_nan=False)


def test_act_gives_what_the_small_path_gives_when_both_see_the_same(rig):
  """The big path goes through the same code: no other rule, no other look-ahead."""
  curves = [(200. - 1.5 * i, 260. - 1.5 * i, -.006) for i in range(150)]
  big = record(rig("act"), [dict(big=c) for c in curves])
  small = record(rig("off"), [dict(small=c) for c in curves])
  # the answer is a list of Float32 like modelV2's, and the time of a point is rounded in modelV2 alone
  assert big == small and min(m["vTarget"] for m, _ in big) < 25.


def test_the_turn_direction_is_the_big_models(rig, monkeypatch):
  r, got = rig("act"), []
  real = r.c._vision
  monkeypatch.setattr(r.c, "_vision", lambda *a: got.append(real(*a)) or got[-1])
  for k in (.01, -.01):
    r.tick(small=(150., 220., -k), big=(150., 220., k))
  assert [g[3] for g in got] == [-1, 1]   # z > 0 = right = -1, as apex_turn_direction
  assert P.apex_turn_direction(r.bus["modelV2"]) == -1


# -- shadow and off change nothing --------------------------------------------------------------------

@pytest.mark.parametrize("car", CARS)
@pytest.mark.parametrize("mode", [None, "shadow"])
def test_shadow_computes_both_and_changes_nothing(rig, mode, car):
  ticks = [dict(small=(200. - 1.5 * i, 280. - 1.5 * i, .004), big=SHARP if i < 120 else None, answer={"dropReason": "late"} if 60 < i < 90 else None)
           for i in range(200)]
  off = record(o := rig("off", **car), ticks)
  assert o.c.vision["visionSource"] == "" and math.isnan(o.c.vision["capBig"]) and o.c.overlay_payload()["bigMode"] == "off"
  r = rig(mode, **car)
  for i, kw in enumerate(ticks):
    r.tick(**kw)
    assert r.whole() == off[i]
    assert r.c.vision["visionSource"] == ("big" if not 60 < i < 90 else "hold") and not r.c.vision["visionActs"]
    if i < 120:
      assert r.c.vision["capBig"] < r.c.vision["capSmall"] and r.c.msg["apexCurvature"] == pytest.approx(.004, abs=1e-6)


def test_an_error_in_it_leaves_the_small_model_and_is_logged(rig, monkeypatch):
  ticks = [dict(small=SHARP)] * 40
  off = record(rig("off"), ticks)
  monkeypatch.setattr(pv, "_noted_fails", set())
  monkeypatch.setattr(VC, "big_path", lambda sm, v: 1 / 0)
  assert record(r := rig("act"), ticks) == off and r.c.vision["visionWhy"] == "error" and r.c.vision["visionSource"] == "small"
  assert sum(level == "exception" for level, _ in r.logs) == 1


# -- a change of the source in a curve ------------------------------------------------------------------

def drive(r, lost, frames=200, small=None, v=20., **kw):
  """20 m/s towards a curve at 150 to 200 m that only the big model sees; `lost(i)` = no answer in that frame."""
  out = []
  for i in range(frames):
    curve = (150. - v * DT_MDL * i, 200. - v * DT_MDL * i, .01)
    out.append(r.tick(small=small, big=curve, v=v, v_set=22., answer={"dropReason": "link lost"} if lost(i) else None, **kw))
  return out


def test_a_loss_in_a_curve_keeps_the_slower_speed(rig):
  kept, lost = drive(rig("act"), lambda i: False), drive(r := rig("act"), lambda i: i >= 90)
  apex = next(i for i in range(200) if 150. - i <= 0.)
  assert kept[89] < 20. and max(b - a for a, b in zip(kept[88:apex], lost[88:apex], strict=True)) < .5
  assert all(b <= a + 1e-6 for a, b in zip(lost[88:apex], lost[89:apex], strict=False)), "no step up before the curve"
  assert lost[-1] > lost[apex] + .5, "and it lets go after it"
  assert r.c.vision["visionSource"] == "small" and math.isnan(r.c.vision["capBig"]), "the curve is over"


def test_an_answer_that_flickers_gives_no_jumps(rig):
  kept, flicker = drive(rig("act"), lambda i: False), drive(r := rig("act"), lambda i: i % 3 == 0)
  def steps(x):
    return [abs(a - b) for a, b in zip(x, x[1:], strict=False)]
  assert max(steps(flicker)) <= max(steps(kept)) + 1e-6, "no larger step than without a loss"
  assert sorted(abs(a - b) for a, b in zip(kept[:150], flicker[:150], strict=True))[-3] < .15, "one frame apart at the first cut, else the same speed"
  assert sum("the camera curve is from" in text for _, text in r.logs) <= 2, "10 s: no flood of the log"


def test_after_a_loss_the_small_model_may_ask_for_less(rig):
  r = rig("act")
  for _ in range(20):
    r.tick(big=(200., 260., .004))
  r.tick(small=SHARP, big=None, answer={"dropReason": "late"})
  assert r.c.vision["visionSource"] == "small" and r.c.msg["apexCurvature"] == pytest.approx(.01, rel=.01) and r.c.vision["capBig"] > r.c.vision["capSmall"]


def test_a_held_curve_ends_with_cruise_and_when_the_answer_is_back(rig):
  r = rig("act")
  for _ in range(20):
    r.tick(big=SHARP)
  r.tick(big=None)
  assert r.c._big_held is None, "the big model sees no curve any more"
  r.tick(big=SHARP)
  r.bus["carControl"].enabled = False
  r.tick(answer={"dropReason": "late"})
  assert r.c._big_held is None, "nothing from before may act at the next start"


# -- the switch ------------------------------------------------------------------------------------------

@pytest.mark.parametrize("text, mode, logged", [
  ('{"vtsc_big_path": "act"}', "act", False), ('{"vtsc_big_path": "off"}', "off", False), ('{"lightning": {}}', "shadow", False),
  ('{"vtsc_big_path": "on"}', "shadow", True), ('{"vtsc_big_path": true}', "shadow", True), ('{"vtsc_big_path": ["act"]}', "shadow", True),
  ('{"vtsc_big_path": "act"', "shadow", True), ('{"x": "' + "y" * 70000 + '"}', "shadow", True)])
def test_the_switch(rig, text, mode, logged):
  r = rig(text)
  assert r.c._big_mode == mode and any("vtsc_big_path not readable" in t for level, t in r.logs if level == "error") == logged


def test_no_file_is_shadow_and_a_list_or_a_folder_too(rig, tmp_path):
  r = rig()
  assert r.c._big_mode == "shadow" and not any(level == "error" for level, _ in r.logs)
  r.file.write_text("[1]")
  assert pv.load_vtsc_big_path() == "shadow" and r.logs[-1][0] == "error"
  r.file.unlink()
  r.file.mkdir()
  n = len(r.logs)
  assert pv.load_vtsc_big_path() == "shadow" and len(r.logs) == n + 1
  r.file.rmdir()


def test_the_switch_works_without_a_restart(rig):
  r = rig()
  for mode in ("act", "off", "shadow"):
    r.file.write_text(json.dumps({"vtsc_big_path": mode, "n": mode * 3}))
    for _ in range(22):
      r.tick()
    assert r.c._big_mode == mode and any(f"-> {mode}" in text for _, text in r.logs)


def test_ces_off_has_no_source(rig):
  r = rig("act")
  r.tick(big=SHARP)
  r.c._read_enabled = lambda now: setattr(r.c, "_enabled", False)
  r.tick(big=SHARP)
  assert r.c.vision["visionSource"] == "" and math.isnan(r.c.vision["capBig"])
  assert r.c._big_held is None
