"""juiceprice2pnw / juicebox2pnw: the price on the EV line, the steady green "CHEAPER CHARGING AHEAD" box (text,
rows, width on the 3X screen with the real font, 15 s from its first visible frame), and its priority (the police
banner and the red speed-limit warning win)."""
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

ROWS = [{"id": "woodburn_elmers", "name": "Woodburn Elmer's", "kw": 250, "dist_mi": 3.2, "price": 0.39},
        {"id": "cowlitz_crossing_evcs", "name": "EVCS Ridgefield", "kw": None, "dist_mi": 9.6, "price": 0.45}]
ARRIVAL = {"phase": "arrival", "name": "Salem Target", "kw": 250, "dist_mi": 14.4, "eta_min": 14, "old": 0.41,
           "price": 0.21, "wait_min": 0, "key": "salem_target@1", "rows": ROWS}
WAIT = {**ARRIVAL, "old": 0.39, "wait_min": 13}
NOW = {**ARRIVAL, "phase": "now", "key": "salem_target@1@now"}


def _widget(st):
  w = object.__new__(lss.LocationServicesStatusRenderer)
  w._st = st
  w._banner_active, w._banner_uuid, w._banner_start = False, None, 0.0
  w.speed_warning_active = False
  w._cached_layout = ([], 48, 60, 100, 100)
  w.font = w.font_bold = "font"
  w._juice_key, w._juice_t0, w._juice_cache = None, None, None
  return w


def _texts(j, inner_w=10_000):
  items, _ = lss.LocationServicesStatusRenderer.juice_layout(j, inner_w, lambda b, t, s: len(t) * s * 0.5)
  return [t for t, *_ in items]


def test_box_text_all_three_cases():
  assert _texts(ARRIVAL) == [
    "CHEAPER CHARGING AHEAD", "Salem Target  250 kW  14 mi", "$0.41 -> $0.21 on arrival (ETA 14 min)",
    "Cheapest on the way (price on arrival):",
    "Woodburn Elmer's", "250 kW   3.2 mi   $0.39", "EVCS Ridgefield", "? kW   9.6 mi   $0.45"]
  assert _texts(WAIT)[2] == "$0.39 -> $0.21 after 13 min wait (ETA 14 min)"
  assert _texts(NOW)[2:4] == ["$0.41 -> $0.21 now (ETA 14 min)", "Cheapest on the way (price now):"]


def test_target_is_larger_and_bold_and_no_empty_rows():
  items, h = lss.LocationServicesStatusRenderer.juice_layout(ARRIVAL, 10_000, lambda b, t, s: len(t) * s * 0.5)
  big = [(s, b) for t, s, b, *_ in items[1:3]]
  rows = [(s, b) for t, s, b, *_ in items[4:]]
  assert all(b for _, b in big) and not any(b for _, b in rows) and min(s for s, _ in big) > max(s for s, _ in rows)
  _, h0 = lss.LocationServicesStatusRenderer.juice_layout({**ARRIVAL, "rows": []}, 10_000, lambda b, t, s: len(t) * s)
  assert _texts({**ARRIVAL, "rows": []}) == _texts(ARRIVAL)[:3] and h0 < h   # no sub-header, shorter box


def test_long_name_is_ellipsized_prices_never():
  long = {**ARRIVAL, "name": "W" * 80, "rows": [{**ROWS[0], "name": "W" * 80}]}
  t = _texts(long, inner_w=1000)
  assert t[1].endswith("...  250 kW  14 mi") and t[4].endswith("...") and t[5] == "250 kW   3.2 mi   $0.39"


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


def _bundled_names():
  with open(cp.BUNDLED["tesla"], "rb") as f:
    sites = cp.parse("tesla", f.read())
  with open(cp.BUNDLED["extra"], "rb") as f:
    sites += cp.parse("extra", f.read())
  return [s["short"] for s in sites]


@pytest.mark.parametrize("rect_w", [2100, 1800])           # content rect width: sidebar closed / open
def test_every_box_fits_the_3x_screen_with_the_real_font(rect_w):
  """Measured with the device's Inter fonts through PIL at the size raylib really draws (size x FONT_SCALE,
  the larger BIG_UI factor 1.242). PIL's advance width is close to raylib's measure, not identical: the layout
  gets a 5 % narrower width than the box really has. Every bundled site as the box charger and as a row, with
  the widest prices, kW and distances; the box must also fit between the header row and the screen bottom."""
  ImageFont = pytest.importorskip("PIL.ImageFont")
  fonts = {}

  def width(bold, text, size):
    px = round(size * 1.242)
    if (bold, px) not in fonts:
      name = "Inter-Bold.ttf" if bold else "Inter-Medium.ttf"
      fonts[(bold, px)] = ImageFont.truetype(os.path.join(BASEDIR, "selfdrive", "assets", "fonts", name), px)
    return fonts[(bold, px)].getlength(text)

  inner = (min(lss._JUICE_W, rect_w - 40) - 2 * lss._JUICE_PAD) * 0.95
  names = _bundled_names()
  for name in names:
    rows = [{"id": n, "name": n, "kw": 500, "dist_mi": 88.8, "price": 1.99} for n in names[:3]]
    rows[0]["name"] = name
    for base in (ARRIVAL, WAIT, NOW):
      j = {**base, "name": name, "kw": 500, "dist_mi": 90.0, "eta_min": 60, "old": 1.99, "price": 1.88,
           "wait_min": base["wait_min"] and 20, "rows": rows}
      items, h = lss.LocationServicesStatusRenderer.juice_layout(j, inner, width)
      assert all(32 <= ord(c) <= 126 for t, *_ in items for c in t), items
      for cy in sorted({it[4] for it in items}):
        line = [it for it in items if it[4] == cy]
        used = sum(width(b, t, s) for t, s, b, *_ in line) + (width(False, "   ", lss._J_ROW) if len(line) > 1 else 0)
        assert used <= inner, (line, used, inner)
      assert name.startswith(_texts(j)[1].split("  ")[0].removesuffix("..."))
      top = 30 + lss.UI_CONFIG.header_height + 60                 # border + header row + gap
      assert top + h + 2 * lss._JUICE_TOP <= 1080 - 30, h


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


def test_box_is_steady_not_blinking(monkeypatch, stub_draw):
  drawn = []
  w = _widget({"enabled": True, "juice": ARRIVAL})
  monkeypatch.setattr(lss, "rl", types.SimpleNamespace(
    Rectangle=lambda *a: a, Vector2=lambda *a: a, draw_rectangle_rounded=lambda *a: drawn.append(a[-1]),
    draw_rectangle_rounded_lines_ex=lambda *a: None, draw_text_ex=lambda *a: None))
  monkeypatch.setattr(lss, "measure_text_cached", lambda f, t, s: types.SimpleNamespace(x=len(t) * s * 0.5, y=s))
  for t in (1000.0, 1000.1, 1000.35, 1000.45, 1000.6, 1000.69):  # both halves of the old 0.7 s blink
    monkeypatch.setattr(lss, "time", types.SimpleNamespace(monotonic=lambda t=t: t))
    w._render(types.SimpleNamespace(x=0, y=0, width=2100, height=1020))
  assert drawn.count(lss._C.GREEN_BG) == 6


def test_box_shows_15_s_from_its_first_visible_frame(monkeypatch, stub_draw):
  """Hidden by the police banner when it arrives, it shows once that clears, for the full 15 s, then stops."""
  w = _widget({"enabled": True, "juice": ARRIVAL})
  calls = []
  w._draw_juice_banner = lambda rect, j: calls.append(clock["t"])
  w._draw_police_banner = lambda rect, p: None
  clock = {"t": 1000.0}
  monkeypatch.setattr(lss, "time", types.SimpleNamespace(monotonic=lambda: clock["t"]))
  police = {"state": "alert", "dist_mi": 0.3, "tier": "confirmed", "cap": {"dist_mi": 0.3, "uuid": "u"}}
  for i in range(60):
    clock["t"] = 1000.0 + i * 0.5
    w._st["police"] = police if i < 10 else {}                 # police banner up for the first 5 s
    w._render(types.SimpleNamespace(x=0, y=0, width=2100, height=1020))
  assert calls[0] == 1005.0 and calls[-1] < 1020.0 and len(calls) == 30


def test_box_never_shown_is_logged(monkeypatch, stub_draw):
  logged = []
  monkeypatch.setattr(lss, "cloudlog", types.SimpleNamespace(info=logged.append, error=logged.append))
  w = _widget({"enabled": True, "juice": ARRIVAL})
  w.speed_warning_active = True
  _drawn(w)
  w._st = {"enabled": True}
  _drawn(w)
  assert len(logged) == 1 and "never shown" in logged[0]


def test_daemon_payload_round_trips_json():
  # the mem param is JSON: an offer must serialize and render without the daemon's float noise
  o = json.loads(json.dumps({**ARRIVAL, "saving": 0.19999999999999998, "old": 0.41000000000000003}))
  assert _texts(o)[2] == "$0.41 -> $0.21 on arrival (ETA 14 min)"
