"""gentlecurve3pnw (Lightning): a floored map point in a gentle freeway curve gets 1.10 x the posted limit instead of set - 4.5 m/s minus the
curve penalty. Pinned through the REAL VTSCController.cap(). `target` is vCurveSafe: the speed the state machine brakes to."""
import json

import pytest

from openpilot.selfdrive.controls.lib import pnw_vehicle as pv
from openpilot.selfdrive.controls.lib.vtsc_pnw import vtsc_constants as C
from openpilot.selfdrive.controls.lib.vtsc_pnw import vtsc_controller as VC
from openpilot.selfdrive.controls.lib.vtsc_pnw.tests import release_later_harness as H

MPH = H.MPH
NOTCH = C.MAP_MIN_SLOWDOWN
TRUCK = dict(fp="FORD_F_150_LIGHTNING_MK1", brand="ford")
EVENT = dict(v_set=75.0, v_ego=72.0, limit=65.0, raw=62.9)      # 2027-01-01, the first of the three


class Rig:
  def __init__(self, mp, tmp_path, cfg=None, **car):
    path = tmp_path / "curve.json"
    path.unlink(missing_ok=True)
    if cfg is not None:
      path.write_text(cfg if isinstance(cfg, str) else json.dumps(cfg))
    mp.setattr(pv, "CURVE_CONFIG_PATH", str(path))
    self.mem = {}
    self.ctrl, self.clock = H.make_controller(mp, **(car or TRUCK))
    self.ctrl.mem_params.get = lambda k, return_default=False: self.mem.get(k)
    self.ctrl._read_map = lambda: None
    self.vis = (0.0, -1.0, float('inf'))
    mp.setattr(VC, "model_curve_state", lambda model, v_cruise, a_lat: self.vis)
    cc = H._NS()
    cc.enabled, self.cc = True, cc

  def run(self, v_set=75.0, v_ego=72.0, limit=65.0, raw=62.9, d=180.0, road="freeway", pitch=-0.035, more=(), vis=None):
    """mph in; returns (target mph, mapSrc, cap mph) of one 20 Hz tick."""
    self.mem.update(MapSpeedLimit=str(limit * MPH), RoadContext=road)
    c = self.ctrl
    c._last_read = -1e9                   # read the limit and the road type again
    c._map_targets = [{"latitude": H.LAT0 + dd / H.M_PER_DEG, "longitude": H.LON0, "velocity": v * MPH} for dd, v in ((d, raw), *more)]
    c._cur_lat, c._cur_lon = H.LAT0, H.LON0
    self.cc.orientationNED = [0.0, pitch, 0.0]
    self.vis = (0.0, -1.0, float('inf')) if vis is None else (C.A_LAT_TARGET / (vis[0] * MPH) ** 2, vis[1], vis[0] * MPH)
    self.clock[0] += 0.05
    cap = c.cap({"modelV2": object(), "carControl": self.cc}, v_set * MPH, v_ego * MPH)
    return c.msg["vCurveSafe"] / MPH, c.overlay_payload()["mapSrc"], cap / MPH


@pytest.fixture
def rig(monkeypatch, tmp_path):
  return lambda cfg=None, **car: Rig(monkeypatch, tmp_path, cfg, **car)


def today(r, v_set, pitch=-0.035):
  n = v_set * MPH - NOTCH
  return (n - r.ctrl.veh.curve_speed_penalty_ms(n, pitch_rad=pitch)) / MPH


def test_the_recorded_event_gets_110_percent_of_the_limit_without_the_penalty(rig):
  r = rig()
  target, src, _ = r.run(**EVENT)
  assert target == pytest.approx(71.5) and src == "gentle" and r.ctrl._tele_pen == 0.0
  p = r.ctrl.overlay_payload()
  assert p["curveWin"] == "map" and p["mapFlr"] is True
  assert today(r, 75.0) < 60.0                                   # what it was


def test_the_cap_settles_at_the_mild_target(rig):
  """The state machine at the apex: the cap comes down to the target and not under it."""
  r = rig()
  caps = [r.run(**EVENT, d=d)[2] for d in range(260, 60, -2)]
  assert min(caps) == pytest.approx(71.5, abs=0.3)


@pytest.mark.parametrize("change", [dict(road="city"), dict(road=""), dict(limit=0.0), dict(limit=55.0), dict(raw=58.0)],
                         ids=["not freeway", "unknown road", "no limit", "limit under 60", "sharper raw"])
def test_each_condition_off_is_today(rig, change):
  target, src, _ = (r := rig()).run(**(EVENT | change))
  assert target == pytest.approx(today(r, 75.0)) and src == "" and r.ctrl._tele_pen > 0.0


def test_a_60_mph_limit_is_enough(rig):
  assert rig().run(**(EVENT | dict(limit=60.0, raw=57.1)))[0] == pytest.approx(66.0)


def test_the_raw_ratio_border_is_095_and_inclusive(rig):
  border = 0.95 * 65.0
  assert rig().run(**(EVENT | dict(raw=border - 0.01)))[1] == ""
  assert rig().run(**(EVENT | dict(raw=border + 0.01)))[1] == "gentle"
  r = rig()
  r.run(**EVENT)
  raw_min, v, net = r.ctrl._gentle_curve(75.0 * MPH, 0.0)
  assert raw_min == pytest.approx(border * MPH)
  pts, info = [{"latitude": H.LAT0 + 180.0 / H.M_PER_DEG, "longitude": H.LON0, "velocity": raw_min}], {}
  VC.most_binding_map_curve(pts, H.LAT0, H.LON0, 32.0, 500.0, speed_scale=C.MAP_SPEED_SCALE, v_cruise_cap=75.0 * MPH, info=info, gentle=(raw_min, v, net))
  assert info["src"] == "gentle"


def test_an_unfloored_point_is_untouched(rig):
  """raw 30 mph scales to ~41 mph: a real curve, with its penalty."""
  kw = EVENT | dict(raw=30.0)
  on, off = rig().run(**kw), rig({"lightning": {"vtsc_gentle_curve": False}}).run(**kw)
  assert on == off and on[0] < 45.0 and on[1] == ""
  r = rig()                                                      # raw 70, above the notch: no slowdown today, none now
  assert r.run(**(EVENT | dict(raw=70.0)))[1] == "" and r.ctrl._tele_curve_win == "none"


def test_near_the_set_speed_it_keeps_the_confidence_cut(rig):
  """Set 72.3 in a 65: 71.5 is closer to the set speed than the cut. The mild target still passes the meaningful-slowdown gate."""
  r = rig()
  target, src, _ = r.run(v_set=72.3, v_ego=72.3, limit=65.0, raw=61.9)
  assert target == pytest.approx(72.3 - C.CONFIDENCE_CUT / MPH) and src == "gentle" and r.ctrl._tele_curve_win == "map"


def test_never_slower_than_today(rig):
  for v_set in range(66, 100):
    for limit in (60.0, 65.0, 70.0, 75.0, 80.0):
      kw = dict(v_set=float(v_set), v_ego=float(v_set), limit=limit, raw=0.96 * limit)
      on, off = rig().run(**kw)[0], rig({"lightning": {"vtsc_gentle_curve": False}}).run(**kw)[0]
      assert on >= off - 1e-6, kw


def test_woodland_as_recorded_is_not_faster(rig):
  """2026-08-18: raw 60.4 mph, limit 70, set 90. The notch (80, minus penalty) is above 77, so nothing changes."""
  kw = dict(v_set=90.0, v_ego=90.0, limit=70.0, raw=60.4, d=250.0)
  r = rig()
  assert r.run(**kw)[:2] == (pytest.approx(today(r, 90.0)), "")


@pytest.mark.parametrize("limit", [65.0, 70.0])
@pytest.mark.parametrize("v_set", range(75, 91))
def test_woodland_is_todays_target_at_every_set_speed(rig, v_set, limit):
  kw = dict(v_set=float(v_set), v_ego=float(v_set), limit=limit, raw=60.0, d=250.0)
  on, off = (r := rig()).run(**kw), rig({"lightning": {"vtsc_gentle_curve": False}}).run(**kw)
  assert on == off and on[0] == pytest.approx(today(r, v_set)) and on[1] == "" and r.ctrl._tele_curve_win == "map"


def test_the_second_2026_08_18_event_is_not_faster(rig):
  """raw 51, limit 50, set 70."""
  r = rig()
  assert r.run(v_set=70.0, v_ego=63.0, limit=50.0, raw=51.0)[:2] == (pytest.approx(today(r, 70.0)), "")


@pytest.mark.parametrize("sharp_raw", [30.0, 50.0], ids=["scaled", "floored"])
def test_a_sharper_curve_behind_a_gentle_one_wins_with_its_penalty(rig, sharp_raw):
  r = rig()
  target, src, _ = r.run(**EVENT, d=170.0, more=((200.0, sharp_raw),))
  assert target < 61.0 and src == "" and r.ctrl._tele_pen > 0.0


def test_a_sharper_curve_is_compared_after_its_penalty(rig):
  """Near mild point, sharper one 140 m behind it: the sharper one is due first once its own penalty is counted."""
  r = rig()
  assert r.run(**EVENT, d=50.0, more=((190.0, 50.0),))[0] == pytest.approx(today(r, 75.0))


@pytest.mark.parametrize("pitch", [0.0, -0.06])
def test_plain_nodes_close_ahead_do_not_hide_it(rig, pitch):
  """mapd nearly always has a node a few metres ahead that asks for nothing. The cap must still be down at the mild target in time."""
  r = rig()
  caps = [r.run(**(EVENT | dict(v_ego=75.0)), d=d, pitch=pitch, more=((10.0, 90.0), (d / 2, 80.0)))[2] for d in [x / 10 for x in range(2600, 840, -17)]]
  assert min(caps) == pytest.approx(71.5, abs=0.5)


def test_a_vision_curve_keeps_its_penalty_and_is_not_hidden(rig):
  """Camera 73 mph, before its penalty, is above 71.5; after it, it is below. It must win, or the car would be faster than the camera allows."""
  r = rig()
  target, _, _ = r.run(**EVENT, vis=(73.0, 180.0))
  pen = r.ctrl.veh.curve_speed_penalty_ms(73.0 * MPH, pitch_rad=-0.035) / MPH
  assert r.ctrl._tele_curve_win == "vis" and target == pytest.approx(73.0 - pen) and target < 71.5


def test_the_no_penalty_flag_does_not_outlive_its_tick(rig):
  r = rig()
  assert r.run(**EVENT)[1] == "gentle"
  assert r.run(**(EVENT | dict(raw=90.0)), vis=(60.0, 180.0))[0] < 55.0
  r.ctrl._map_curves, r.ctrl._gentle_won = False, True
  r.run(**EVENT, vis=(60.0, 180.0))
  assert r.ctrl._tele_pen > 0.0


def test_rain_still_comes_off(rig):
  r = rig()
  r.ctrl.params.d = r.ctrl.params.d | {"RainMode": 1}
  assert r.run(**EVENT)[0] == pytest.approx(71.5 - r.ctrl.veh.rain_penalty_ms() / MPH)


def test_the_tesla_is_unchanged(rig):
  r = rig(fp="TESLA_MODEL_S_HW3", brand="tesla")
  assert r.ctrl.veh.vtsc_gentle_curve is False and r.ctrl._gentle_curve(75.0 * MPH, 0.0) is None
  target, src, _ = r.run(**EVENT)
  assert src == "" and target < 75.0 - NOTCH / MPH + 1e-6


@pytest.mark.parametrize("cfg, on, says", [
  (None, True, False), ({"lightning": {}}, True, False), ({"lightning": {"vtsc_gentle_curve": True}}, True, False),
  ({"lightning": {"vtsc_gentle_curve": 1}}, True, False), ({"lightning": {"vtsc_gentle_curve": False}}, False, False),
  ({"lightning": {"vtsc_gentle_curve": "yes"}}, False, True), ({"lightning": {"vtsc_gentle_curve": None}}, False, True),
  ({"lightning": {"vtsc_gentle_curve": 0.5}}, False, True), ({"lightning": []}, False, True), ("{broken", False, True)])
def test_the_switch(rig, monkeypatch, cfg, on, says):
  errors = []
  monkeypatch.setattr(pv.cloudlog, "error", lambda m, *a, **k: errors.append(m))
  r = rig(cfg)
  assert r.ctrl.veh.vtsc_gentle_curve is on and bool(errors) is says
  assert r.run(**EVENT)[0] == pytest.approx(71.5 if on else today(r, 75.0))
