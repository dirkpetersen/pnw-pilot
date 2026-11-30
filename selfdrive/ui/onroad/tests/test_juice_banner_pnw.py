"""juiceprice2pnw: the price on the EV line, the green "CHEAPER CHARGING AHEAD" banner text, its width on
the 3X screen, and its priority (the police banner and the red speed-limit warning win)."""
import json
import os
import types

import pytest

try:
  from openpilot.selfdrive.ui.onroad import location_services_status as lss
except Exception as _e:                                    # pragma: no cover - environment guard
  pytest.skip(f"raylib/params UI deps unavailable in this tree: {_e}", allow_module_level=True)

from openpilot.common.basedir import BASEDIR
from openpilot.system.location_services import charger_prices as cp

ARRIVAL = {"name": "Salem Target", "dist_mi": 14.4, "eta_min": 14, "now": 0.41, "arrival": 0.21, "price": 0.21,
           "wait_min": 0, "key": "salem_target@1"}
WAIT = {**ARRIVAL, "now": 0.39, "arrival": 0.39, "price": 0.21, "wait_min": 13}


def _widget(st):
  w = object.__new__(lss.LocationServicesStatusRenderer)
  w._st = st
  w._banner_active, w._banner_uuid, w._banner_start = False, None, 0.0
  w.speed_warning_active = False
  w._cached_layout = ([], 48, 60, 100, 100)
  w.font = w.font_bold = "font"
  return w


def test_banner_text_arrival_and_wait():
  assert lss.LocationServicesStatusRenderer.juice_lines(ARRIVAL) == [
    "CHEAPER CHARGING AHEAD", "Salem Target", "14 mi, ETA 14 min", "$0.21 on arrival (now $0.41)"]
  assert lss.LocationServicesStatusRenderer.juice_lines(WAIT)[2:] == [
    "14 mi, ETA 14 min, wait 13 min", "$0.21 after wait ($0.39 on arrival)"]


def test_ev_line_price_next_change_and_data_state():
  e = {"state": "ok", "dist_mi": 2.0, "network": "Tesla", "fast": True, "kw": 250, "town": "Salem", "compass": "S",
       "price": 0.41, "next_price": 0.21, "next_in_min": 25}
  w = _widget({"ev": e, "prices": {"src": "download", "age_h": 3.0}})
  assert w._ev_line()[0] == "EV fast  2.0 mi (S) - Tesla 250 kW $0.41 ($0.21 in 25m) (Salem)"
  w._st["prices"] = {"src": "cache", "age_h": 80.0}
  assert "(prices 3d old)" in w._ev_line()[0]
  w._st["prices"] = {"src": "bundled"}
  assert "(built-in prices)" in w._ev_line()[0]
  w._st["prices"] = {"src": "download"}
  assert "(price age unknown)" in w._ev_line()[0]
  w._st = {"ev": {**e, "price": None, "price_unknown": "no clock"}, "prices": {"err": "clock not set"}}
  assert w._ev_line()[0].endswith("250 kW $? (no clock) (Salem)")
  w._st = {"ev": {**e, "approx": True, "price": None}}
  assert w._ev_line()[0].startswith("EV fast  ~2.0 mi") and "$" not in w._ev_line()[0]


def _worst_cases():
  with open(cp.BUNDLED["tesla"], "rb") as f:
    sites = cp.parse("tesla", f.read())
  with open(cp.BUNDLED["extra"], "rb") as f:
    sites += cp.parse("extra", f.read())
  for s in sites:
    for o in (ARRIVAL, WAIT):
      # 60 min at 90 mph is the farthest an offer can be; 20 min the longest wait
      yield lss.LocationServicesStatusRenderer.juice_lines({**o, "name": s["short"], "dist_mi": 90.0, "eta_min": 60,
                                                             "wait_min": o["wait_min"] and 20})


def test_every_banner_fits_the_3x_screen_with_the_real_font():
  """Measured with the device's Inter-Bold through PIL at the size raylib really draws (size x FONT_SCALE,
  the larger BIG_UI factor 1.242). PIL's advance width is close to raylib's measure, not identical, so
  the check keeps a 5 % margin. Nominal sizes must fit for every bundled site; a future long name
  shrinks through _fit_size."""
  ImageFont = pytest.importorskip("PIL.ImageFont")
  path = os.path.join(BASEDIR, "selfdrive", "assets", "fonts", "Inter-Bold.ttf")
  fonts = {}

  def width(text, size):
    if size not in fonts:
      fonts[size] = ImageFont.truetype(path, size)
    return fonts[size].getlength(text)

  max_w = lss._JUICE_W - 2 * lss._JUICE_PAD
  for lines in _worst_cases():
    assert all(32 <= ord(c) <= 126 for t in lines for c in t), lines
    for text, (size, _) in zip(lines, lss._JUICE_LINES, strict=True):
      px = round(size * 1.242)
      assert width(text, px) <= 0.95 * max_w, (text, width(text, px), max_w)


def test_fit_size_shrinks_a_too_long_line():
  w = _widget({})
  lss.measure_text_cached, real = (lambda f, t, s: types.SimpleNamespace(x=len(t) * s * 0.6, y=s)), lss.measure_text_cached
  try:
    assert w._fit_size("f", "x" * 10, 84, 1320) == 84
    assert w._fit_size("f", "x" * 40, 84, 1320) == 52
  finally:
    lss.measure_text_cached = real


@pytest.fixture
def stub_draw(monkeypatch):
  monkeypatch.setattr(lss, "ui_state", types.SimpleNamespace(
    sm={"selfdriveState": types.SimpleNamespace(alertSize=lss.AlertSize.none)}))
  monkeypatch.setattr(lss, "rl", types.SimpleNamespace(
    Rectangle=lambda *a: a, Vector2=lambda *a: a, draw_rectangle_rounded=lambda *a: None,
    draw_rectangle_rounded_lines_ex=lambda *a: None, draw_text_ex=lambda *a: None))
  monkeypatch.setattr(lss, "time", types.SimpleNamespace(monotonic=lambda: 1000.1))


def _drawn(w):
  calls = []
  w._draw_police_banner = lambda rect, p: calls.append("police")
  w._draw_juice_banner = lambda rect, j: calls.append("juice")
  w._render(types.SimpleNamespace(x=0, y=0, width=2160, height=1080))
  return calls


def test_banner_priority(stub_draw):
  st = {"enabled": True, "juice": ARRIVAL}
  assert _drawn(_widget(st)) == ["juice"]
  police = {"state": "alert", "dist_mi": 0.3, "tier": "confirmed", "cap": {"dist_mi": 0.3, "uuid": "u"}}
  assert _drawn(_widget({**st, "police": police})) == ["police"]
  w = _widget(st)
  w.speed_warning_active = True
  assert _drawn(w) == []
  assert _drawn(_widget({"enabled": True})) == []


def test_daemon_payload_round_trips_json():
  # the mem param is JSON: an offer must serialize and render without the daemon's float noise
  o = json.loads(json.dumps({**ARRIVAL, "saving": 0.19999999999999998}))
  assert lss.LocationServicesStatusRenderer.juice_lines(o)[3] == "$0.21 on arrival (now $0.41)"
