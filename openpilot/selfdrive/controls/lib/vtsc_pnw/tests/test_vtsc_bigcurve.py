"""bigdrive3pnw: the curve speed of two driving models, through the REAL VTSCController.cap() and real messages. While the big model drives, modelV2 is its
own and the small model's path comes in customReserved6: the lower speed of the two counts. A curve of a model that is out stays until it is over."""
import json
import math

import pytest

import openpilot.cereal.messaging as messaging
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib import pnw_vehicle as pv
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.vtsc_pnw import vtsc_constants as C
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
    self.seen, self.valid = {"customReserved6": False}, {"customReserved6": False}
    cc = H._NS()
    cc.enabled, cc.orientationNED = True, [0., 0., 0.]
    self["carControl"] = cc

  def put(self, service, valid=True):
    msg = messaging.new_message(service, valid=valid)
    self.seen[service], self.valid[service] = True, valid
    self[service] = getattr(msg, service)
    return self[service]


class Rig:
  def __init__(self, mp, tmp_path, **car):
    mp.setattr(pv, "CURVE_CONFIG_PATH", str(tmp_path / "curve.json"))
    self.logs = []
    for name in ("info", "warning", "error", "exception"):
      for module in (VC, pv):
        mp.setattr(module.cloudlog, name, lambda text, *a, name=name, **kw: self.logs.append((name, text)))
    self.c, self.clock = H.make_controller(mp, **(car or CARS[0]))
    mp.setattr(VC, "apex_turn_direction", P.apex_turn_direction)   # the harness has a dummy
    self.c._read_map = lambda: None
    self.bus, self.frame = Bus(), 100

  def tick(self, small=None, big="out", jetlink=True, source=None, valid=True, v=V, v_set=33.):
    """One 20 Hz frame. small, big: curves as in path(). big "out": the small model drives. jetlink False: no message from modeld beside modelV2.
    source: fields of that message."""
    self.frame += 1
    self.clock[0] += DT_MDL
    m = self.bus.put("modelV2")
    m.frameId, m.big = self.frame, big != "out"
    m.orientationRate.t = T
    m.orientationRate.z, m.velocity.x, m.position.x = path(big if m.big else small, v)
    if jetlink:
      s = self.bus.put("customReserved6", valid)
      s.frameId, s.big = self.frame, m.big
      if m.big:
        s.smallRate, s.smallSpeed, s.smallX = path(small, v)
      for key, value in (source or {}).items():
        setattr(s, key, value)
    self.c.cap(self.bus, v_set, v)
    return self.c.msg["vTarget"]

  def whole(self):
    """All that VTSC gives to the car and the log, but the fields of this feature."""
    return dict(self.c.msg), {k: v for k, v in self.c.overlay_payload().items() if not k.startswith(("big", "capSmall", "capBig"))}


@pytest.fixture
def rig(monkeypatch, tmp_path):
  return lambda **car: Rig(monkeypatch, tmp_path, **car)


def record(r, ticks):
  """The whole output after each tick. One rig after the other: they share the clock."""
  out = []
  for kw in ticks:
    r.tick(**kw)
    out.append(r.whole())
  return out


SHARP, MILD = (150., 220., .01), (150., 220., .004)     # safe at about 16 and 25 m/s, from 5 s ahead


# -- which curve -------------------------------------------------------------------------------------

@pytest.mark.parametrize("car", CARS)
@pytest.mark.parametrize("small, big, source", [(None, SHARP, "big"), (SHARP, None, "small"), (MILD, SHARP, "big"), (SHARP, MILD, "small")])
def test_the_lower_speed_of_the_two_counts(rig, car, small, big, source):
  """A curve that only one of them sees slows the car as much as when both see it."""
  both = record(rig(**car), [dict(small=SHARP, big=SHARP)] * 40)
  got = record(r := rig(**car), [dict(small=small, big=big)] * 40)
  assert [m for m, _ in got] == [pytest.approx(m) for m, _ in both] and got[-1][0]["vTarget"] < 32.
  assert r.c.vision["visionSource"] == source and r.c.vision["visionWhy"] == "" and r.c.vision["visionActs"]
  p = r.c.overlay_payload()
  low, high = ("capBig", "capSmall") if source == "big" else ("capSmall", "capBig")
  assert p["bigSrc"] == source and p["visK"] == .01 and (p[high] is None or p[low] < p[high]) and p["bigK"] == ({SHARP: .01, MILD: .004}.get(big))
  json.dumps(p, allow_nan=False)


@pytest.mark.parametrize("car", CARS)
def test_without_the_big_model_nothing_is_different(rig, car):
  ticks = [dict(small=(200. - 1.5 * i, 280. - 1.5 * i, .004)) for i in range(200)]
  never = record(rig(**car), [kw | {"jetlink": False} for kw in ticks])
  assert record(r := rig(**car), ticks) == never and r.c.vision["visionWhy"] == "smallDrives" and not r.c.vision["visionActs"]
  assert min(m["vTarget"] for m, _ in never) < 32.
  # and both models with the same path give what one gives
  assert record(rig(**car), [kw | {"big": kw["small"]} for kw in ticks]) == never


@pytest.mark.parametrize("why, kw", [("noSmall", dict(jetlink=False)), ("sourceUnknown", dict(source={"frameId": 7})), ("sourceUnknown", dict(valid=False)),
                                     ("short", dict(source={"smallRate": [0.] * 32})), ("short", dict(source={"smallX": []}))])
def test_each_reason_without_the_small_models_path_leaves_the_big_models_curve(rig, why, kw):
  want = record(rig(), [dict(small=None, big=MILD)] * 40)
  assert record(r := rig(), [dict(small=SHARP, big=MILD) | kw] * 40) == want
  assert r.c.vision["visionWhy"] == why and r.c.vision["visionSource"] == "big" and any(why in text for _, text in r.logs)


def test_the_turn_direction_is_that_of_the_curve_that_counts(rig):
  r = rig()
  for k, side in ((.01, "R"), (-.01, "L")):
    r.tick(small=(150., 220., k), big=(150., 220., -k / 4))
    assert r.c.vision["visionSource"] == "small" and r.c._tele_dir == side
    r.tick(small=(150., 220., -k / 4), big=(150., 220., k))
    assert r.c.vision["visionSource"] == "big" and r.c._tele_dir == side


# -- a change of the model in a curve ------------------------------------------------------------------

def drive(r, out, frames=200, small=None, v=20.):
  """20 m/s towards a curve at 150 to 200 m that only the big model sees; `out(i)` = the small one drives in that frame."""
  got = []
  for i in range(frames):
    curve = (150. - v * DT_MDL * i, 200. - v * DT_MDL * i, .01)
    got.append(r.tick(small=small, big="out" if out(i) else curve, v=v, v_set=22.))
  return got


def steps(x):
  return [b - a for a, b in zip(x, x[1:], strict=False)]


def test_a_loss_in_a_curve_keeps_the_slower_speed(rig):
  kept, lost = drive(rig(), lambda i: False), drive(r := rig(), lambda i: i >= 90)
  apex = next(i for i in range(200) if 150. - i <= 0.)
  assert kept[89] < 20. and max(b - a for a, b in zip(kept[88:apex], lost[88:apex], strict=True)) < .5
  assert all(step <= 1e-6 for step in steps(lost[88:apex])), "no step up before the curve"
  assert lost[-1] > lost[apex] + .5, "and it lets go after it"
  assert r.c.vision["visionSource"] == "small" and math.isnan(r.c.vision["capBig"]), "the curve is over"


def test_the_big_model_comes_in_a_curve_that_only_the_small_one_sees(rig):
  """Then its curve comes beside modelV2, and nothing is different."""
  curves = [(150. - i, 200. - i, .01) for i in range(150)]
  alone = [r.tick(small=c, v=20., v_set=22.) for r in (rig(),) for c in curves]
  joined = [r.tick(small=c, big=None if i >= 60 else "out", v=20., v_set=22.) for r in (rig(),) for i, c in enumerate(curves)]
  assert joined == pytest.approx(alone)


@pytest.mark.parametrize("small", [None, MILD])
def test_a_flicker_gives_no_jumps(rig, small):
  kept, flicker = drive(rig(), lambda i: False, small=small), drive(r := rig(), lambda i: i % 3 == 0, small=small)
  assert max(map(abs, steps(flicker))) <= max(map(abs, steps(kept))) + 1e-6, "no larger step than without a loss"
  assert sorted(abs(a - b) for a, b in zip(kept[:150], flicker[:150], strict=True))[-3] < .15, "one frame apart at the first cut, else the same speed"
  assert sum("the camera curve is from" in text for _, text in r.logs) <= 2, "10 s: no flood of the log"


def test_one_lost_message_does_not_lose_the_small_models_curve(rig):
  r = rig()
  for _ in range(20):
    r.tick(small=SHARP, big=None)
  before = r.c.msg["vTarget"]
  r.tick(small=SHARP, big=None, source={"frameId": 7})
  assert r.c.vision["visionSource"] == "hold" and r.c.vision["visionWhy"] == "sourceUnknown" and r.c.msg["vTarget"] <= before


def test_after_a_loss_the_small_model_may_ask_for_less(rig):
  r = rig()
  for _ in range(20):
    r.tick(big=(200., 260., .004))
  r.tick(small=SHARP)
  assert r.c.vision["visionSource"] == "small" and r.c.msg["apexCurvature"] == pytest.approx(.01, rel=.01) and r.c.vision["capBig"] > r.c.vision["capSmall"]


def test_a_held_curve_has_an_end(rig):
  """It is over when the model sees none any more, at its apex, after CURVE_HELD_S also when the car crawls, and with cruise."""
  r = rig()
  r.tick(big=SHARP)
  assert "big" in r.c._curves
  r.tick(big=None)
  assert r.c._curves == {}, "the big model sees no curve any more"
  r.tick(big=SHARP)
  n = 0
  while "big" in r.c._curves and n < 1000:
    r.tick(v=.5, v_set=33.)
    n += 1
  assert n == pytest.approx(C.CURVE_HELD_S / DT_MDL, abs=1) and r.c.vision["visionSource"] == "small"
  r.tick(big=SHARP)
  r.bus["carControl"].enabled = False
  r.tick()
  assert r.c._curves == {}, "nothing from before may act at the next start"


def test_an_error_keeps_what_was_seen_and_is_logged(rig, monkeypatch):
  monkeypatch.setattr(pv, "_noted_fails", set())
  r = rig()
  for _ in range(40):
    r.tick(big=SHARP)
  before, logs = r.c.msg["vTarget"], len(r.logs)
  monkeypatch.setattr(VC, "small_path", lambda sm: 1 / 0)
  r.tick()   # and the big model is out at the same time
  assert r.c.vision["visionSource"] == "hold" and r.c.vision["visionWhy"] == "error" and r.c.msg["vTarget"] <= before + 1e-6
  for _ in range(5):
    r.tick(small=SHARP)
  assert r.c.vision["visionSource"] in ("small", "hold") and sum(level == "exception" for level, _ in r.logs[logs:]) == 1


def test_ces_off_has_no_source(rig):
  r = rig()
  r.tick(big=SHARP)
  r.c._read_enabled = lambda now: setattr(r.c, "_enabled", False)
  r.tick(big=SHARP)
  assert r.c.vision["visionSource"] == "" and math.isnan(r.c.vision["capBig"]) and r.c._curves == {}


# -- the cars without VTSC's own curve speed ---------------------------------------------------------------

@pytest.mark.parametrize("small, big, slows", [(None, None, False), (SHARP, None, True), (None, SHARP, True), (SHARP, SHARP, True)])
def test_either_model_slows_the_cars_with_comma_s_curve_speed(rig, small, big, slows):
  r, curve_speed = rig(), CurveSpeed(DT_MDL)
  r.tick(small=small, big=big)
  m = r.bus["modelV2"]
  m.position.t = T
  for _ in range(40):
    offset = curve_speed.update(m, 0., P.small_path(r.bus)[0])
  assert offset == (-.5 if slows else 0.)
