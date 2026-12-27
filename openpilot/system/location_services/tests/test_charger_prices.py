"""juiceprice2pnw: charger prices (time-of-day bands), the strict validator, the refresh path, and the
"cheaper charging ahead" decision (arrival price, short wait, 60 min look-ahead, direction, once-only)."""
import io
import json
import os
import socket
import time
import urllib.error
from datetime import datetime
from types import SimpleNamespace

import pytest

from openpilot.system.location_services import charger_prices as cp
from openpilot.system.location_services import geo
from openpilot.system.location_services import location_servicesd as lsd

PT = cp.PT
MI = geo.M_PER_MILE


@pytest.fixture(autouse=True)
def no_network(monkeypatch):
  """Tests never reach the network (the police proxy is a paid call; the price site is real)."""
  def refuse(*a, **k):
    raise AssertionError("a test tried to open a network connection")
  monkeypatch.setattr(socket.socket, "connect", refuse)
  monkeypatch.setattr(socket, "create_connection", refuse)


def pt(y, mo, d, h, mi=0):
  return datetime(y, mo, d, h, mi, tzinfo=PT).timestamp()


def bundled(kind):
  with open(cp.BUNDLED[kind], "rb") as f:
    return f.read()


def site_of(sites, sid):
  return next(s for s in sites if s["id"] == sid)


def make_site(bands=None, flat=None, sid="s1"):
  raw = {"id": sid, "name": "Testtown, WA", "host": "Shop", "lat": 46.0, "lon": -122.9}
  if bands is not None:
    raw["bands"] = [{"from": f, "to": t, "usd_per_kwh": p} for f, t, p in bands]
  else:
    raw["flat_usd_per_kwh"] = flat
  return cp.validate("tesla", {"sites": [raw]})[0]


# 21:00-22:00 $0.39, 22:00-04:00 $0.21 (wraps midnight), 04:00-21:00 $0.39
NIGHT = make_site([(4, 22, 0.39), (22, 4, 0.21)])


# ----------------------------------------------------------------------------- bands
class TestBands:
  def test_bundled_files_validate_whole(self):
    tesla = cp.parse("tesla", bundled("tesla"))
    extra = cp.parse("extra", bundled("extra"))
    assert len(tesla) == len(json.loads(bundled("tesla"))["sites"]) == 21
    assert len(extra) == len(json.loads(bundled("extra"))["stations"]) == 3

  def test_band_edges_and_to_is_exclusive(self):
    lacey = site_of(cp.parse("tesla", bundled("tesla")), "lacey_target")   # 4-8 .20, 8-18 .49, 18-22 .45, 22-4 .20
    assert cp.price_at(lacey, pt(2026, 11, 30, 7, 59)) == 0.20
    assert cp.price_at(lacey, pt(2026, 11, 30, 8, 0)) == 0.49
    assert cp.price_at(lacey, pt(2026, 11, 30, 17, 59)) == 0.49
    assert cp.price_at(lacey, pt(2026, 11, 30, 18, 0)) == 0.45

  def test_midnight_wrap(self):
    assert cp.price_at(NIGHT, pt(2026, 11, 30, 21, 59)) == 0.39
    assert cp.price_at(NIGHT, pt(2026, 11, 30, 22, 0)) == 0.21
    assert cp.price_at(NIGHT, pt(2026, 12, 1, 0, 30)) == 0.21
    assert cp.price_at(NIGHT, pt(2026, 12, 1, 3, 59)) == 0.21
    assert cp.price_at(NIGHT, pt(2026, 12, 1, 4, 0)) == 0.39
    # a band whose `to` is 0 ends AT midnight (tacoma_elmers 20-0 .35, 0-4 .20)
    tac = site_of(cp.parse("tesla", bundled("tesla")), "tacoma_elmers_s_hosmer")
    assert cp.price_at(tac, pt(2026, 11, 30, 23, 59)) == 0.35
    assert cp.price_at(tac, pt(2026, 12, 1, 0, 0)) == 0.20

  def test_flat(self):
    s = make_site(flat=0.44)
    assert {cp.price_at(s, pt(2026, 11, 30, h)) for h in range(24)} == {0.44}
    assert cp.changes(s, pt(2026, 11, 30, 0), pt(2026, 12, 1, 0)) == []

  def test_dst_fall_back_day(self):
    # 2026-11-01: 01:00-02:00 happens twice. A band 1-2 must be priced for BOTH real hours, and a
    # wall time after the change must use the PST clock hour, never a fixed -8/-7 offset.
    s = make_site([(1, 2, 0.10), (2, 1, 0.40)])
    t0 = pt(2026, 11, 1, 0)                       # 00:00 PDT
    ch = cp.changes(s, t0, t0 + 4 * 3600)         # 4 real hours: 01 PDT, 01 PST, 02 PST, 03 PST
    assert [(int(t - t0) // 3600, p) for t, p in ch] == [(1, 0.10), (3, 0.40)]
    assert cp.price_at(s, t0 + 2 * 3600 + 60) == 0.10   # 01:01 PST, the second 1 o'clock
    assert datetime.fromtimestamp(pt(2026, 11, 1, 9), PT).utcoffset().total_seconds() == -8 * 3600

  def test_dst_spring_forward_day(self):
    # 2026-03-08: there is no 02:00 hour. A 2-3 band never applies that night.
    s = make_site([(2, 3, 0.10), (3, 2, 0.40)])
    t0 = pt(2026, 3, 8, 0)
    assert cp.changes(s, t0, t0 + 6 * 3600) == []
    t1 = pt(2026, 3, 9, 0)
    assert [p for _, p in cp.changes(s, t1, t1 + 6 * 3600)] == [0.10, 0.40]

  def test_line_price_next_change_only_within_the_hour(self):
    assert cp.line_price(NIGHT, pt(2026, 11, 30, 21, 35)) == {"price": 0.39, "next_price": 0.21, "next_in_min": 25}
    assert cp.line_price(NIGHT, pt(2026, 11, 30, 20, 30)) == {"price": 0.39}


# ----------------------------------------------------------------------------- validation
def _tesla_obj():
  return json.loads(bundled("tesla"))


@pytest.mark.parametrize("mutate,why", [
  (lambda o: o["sites"][0]["bands"].pop(), "an hour with no band"),
  (lambda o: o["sites"][0]["bands"].append({"from": 5, "to": 6, "usd_per_kwh": 0.3}), "an hour in two bands"),
  (lambda o: o["sites"][0]["bands"][0].update(usd_per_kwh=3.9), "price out of range"),
  (lambda o: o["sites"][0]["bands"][0].update(usd_per_kwh=True), "bool is not a price"),
  (lambda o: o["sites"][0]["bands"][0].update(usd_per_kwh=float("nan")), "NaN"),
  (lambda o: o["sites"][0]["bands"][0].update({"from": "4"}), "hour as a string"),
  (lambda o: o["sites"][0]["bands"][0].update({"from": 24}), "hour 24"),
  (lambda o: o["sites"][1].update(id=o["sites"][0]["id"]), "duplicate id"),
  (lambda o: o["sites"][0].update(id="Bad Id!"), "id charset"),
  (lambda o: o["sites"][0].update(lat=None), "missing lat"),
  (lambda o: o["sites"][0].update(lon=10.0), "lon out of range"),
  (lambda o: o["sites"][11].pop("flat_usd_per_kwh"), "flat site without a price"),
  (lambda o: o.update(sites=[]), "empty list"),
  (lambda o: o.update(sites={"a": 1}), "sites not a list"),
])
def test_bad_tesla_file_is_rejected_whole(mutate, why):
  o = _tesla_obj()
  mutate(o)
  with pytest.raises(ValueError):
    cp.validate("tesla", o)


def test_bad_root_size_and_json():
  with pytest.raises(ValueError):
    cp.validate("tesla", [1, 2])
  with pytest.raises(ValueError):
    cp.parse("tesla", b" " * (cp.MAX_BYTES + 1))
  with pytest.raises(ValueError):                       # json.JSONDecodeError is a ValueError
    cp.parse("tesla", b"<html>404</html>")


def test_extra_station_needs_its_price_and_network():
  o = json.loads(bundled("extra"))
  o["stations"][0]["usd_per_kwh"] = None
  with pytest.raises(ValueError):
    cp.validate("extra", o)
  o = json.loads(bundled("extra"))
  del o["stations"][0]["network"]
  with pytest.raises(ValueError):
    cp.validate("extra", o)


# ----------------------------------------------------------------------------- refresh / cache
class _Resp(io.BytesIO):
  def __init__(self, data, url):
    super().__init__(data)
    self._url = url

  def geturl(self):
    return self._url

  def __enter__(self):
    return self

  def __exit__(self, *a):
    return False


def _opener(files, final_url=None):
  def op(req):
    v = files[req.full_url]
    if isinstance(v, Exception):
      raise v
    return _Resp(v, final_url or req.full_url)
  return op


class TestRefresh:
  def test_start_without_cache_uses_bundled(self, tmp_path):
    u = cp.PriceUpdater(cache_dir=str(tmp_path))
    assert u.src == {"tesla": "bundled", "extra": "bundled"}
    assert u.fetched_at is None

  def test_fetch_failure_keeps_data_and_says_so(self, tmp_path):
    u = cp.PriceUpdater(cache_dir=str(tmp_path), opener=_opener({cp.URLS["tesla"]: urllib.error.URLError("dns")}))
    before = u.snapshot()[1]
    assert u.refresh() is False
    assert u.err == "URLError"
    assert u.snapshot()[1] == before
    assert not os.path.exists(os.path.join(tmp_path, "tesla.json"))

  def test_good_download_is_cached_and_used(self, tmp_path):
    files = {cp.URLS["tesla"]: bundled("tesla"), cp.URLS["extra"]: bundled("extra")}
    u = cp.PriceUpdater(cache_dir=str(tmp_path), opener=_opener(files))
    assert u.refresh() is True
    assert u.src == {"tesla": "download", "extra": "download"} and u.err == "" and u.fetched_at
    # next start reads the cache, with its age
    u2 = cp.PriceUpdater(cache_dir=str(tmp_path))
    assert u2.src == {"tesla": "cache", "extra": "cache"} and u2.fetched_at is not None

  def test_bad_download_never_replaces_the_good_cache(self, tmp_path):
    good = {cp.URLS["tesla"]: bundled("tesla"), cp.URLS["extra"]: bundled("extra")}
    assert cp.PriceUpdater(cache_dir=str(tmp_path), opener=_opener(good)).refresh()
    cached = (tmp_path / "tesla.json").read_bytes()
    o = _tesla_obj()
    o["sites"][0]["bands"][0]["usd_per_kwh"] = 9.0
    bad = {cp.URLS["tesla"]: json.dumps(o).encode(), cp.URLS["extra"]: bundled("extra")}
    u = cp.PriceUpdater(cache_dir=str(tmp_path), opener=_opener(bad))
    assert u.refresh() is False and u.err == "ValueError"
    assert (tmp_path / "tesla.json").read_bytes() == cached
    assert u.src["tesla"] == "cache"

  def test_redirect_off_https_is_rejected(self, tmp_path):
    files = {cp.URLS["tesla"]: bundled("tesla"), cp.URLS["extra"]: bundled("extra")}
    u = cp.PriceUpdater(cache_dir=str(tmp_path), opener=_opener(files, final_url="http://evil.example/x"))
    assert u.refresh() is False

  def test_non_https_url_is_refused(self, tmp_path):
    u = cp.PriceUpdater(cache_dir=str(tmp_path), urls={"tesla": "http://x/p.json", "extra": "http://x/e.json"},
                        opener=lambda req: pytest.fail("must not even open a non-https url"))
    assert u.refresh() is False

  def test_download_on_a_presync_clock_is_stamped_once_the_clock_is_valid(self, tmp_path):
    files = {cp.URLS["tesla"]: bundled("tesla"), cp.URLS["extra"]: bundled("extra")}
    valid = {"now": False}
    u = cp.PriceUpdater(cache_dir=str(tmp_path), opener=_opener(files), clock_valid=lambda t: valid["now"])
    assert u.refresh() is True
    assert u.fetched_at is None                          # never the pre-sync date
    u.restamp(1796000000.0)
    assert u.fetched_at is None                          # clock still invalid: nothing stamped
    valid["now"] = True
    u.restamp(1796000000.0)
    assert u.fetched_at == 1796000000.0
    assert os.path.getmtime(tmp_path / "tesla.json") == 1796000000.0
    u.restamp(1796009999.0)
    assert u.fetched_at == 1796000000.0                  # once only

  def test_cache_with_a_presync_mtime_has_unknown_age(self, tmp_path):
    files = {cp.URLS["tesla"]: bundled("tesla"), cp.URLS["extra"]: bundled("extra")}
    assert cp.PriceUpdater(cache_dir=str(tmp_path), opener=_opener(files)).refresh()
    for k in ("tesla", "extra"):
      os.utime(tmp_path / f"{k}.json", (1785250000.0, 1785250000.0))
    u = cp.PriceUpdater(cache_dir=str(tmp_path), clock_valid=lambda t: t > 1790000000.0)
    assert u.src == {"tesla": "cache", "extra": "cache"} and u.fetched_at is None

  def test_unexpected_error_does_not_kill_the_thread(self, tmp_path, monkeypatch):
    class Stop(Exception):
      pass

    def stop(sec):
      raise Stop

    def boom(req):
      raise RuntimeError("not a URLError")
    u = cp.PriceUpdater(cache_dir=str(tmp_path), opener=boom)
    u.enabled.set()
    # run() in this thread: a started one never ends and leaks into later tests. Reaching the sleep = it survived.
    monkeypatch.setattr(cp, "time", SimpleNamespace(monotonic=time.monotonic, sleep=stop))
    with pytest.raises(Stop):
      u.run()
    assert u.err == "RuntimeError"

  def test_corrupt_cache_falls_back_to_bundled(self, tmp_path):
    (tmp_path / "tesla.json").write_text("{garbage")
    u = cp.PriceUpdater(cache_dir=str(tmp_path))
    assert u.src["tesla"] == "bundled" and len(u.sites["tesla"]) == 21


# ----------------------------------------------------------------------------- the offer decision
SPEED = 30.0                       # m/s (67 mph): 30 mi takes 1609 s = 26.8 min


def offer(now, s_mi=30.0, site=NIGHT, direction=1, car_mi=0.0, speed=SPEED):
  return cp.best_offer([(site, s_mi * MI)], car_mi * MI, direction, speed, now)


class TestOffer:
  def test_cheaper_on_arrival(self):
    o = offer(pt(2026, 11, 30, 21, 40))                  # arrive 22:07 -> $0.21, now $0.39
    assert o["wait_min"] == 0 and o["price"] == 0.21 and o["now"] == 0.39 and o["eta_min"] == 27
    assert o["key"] == f"s1@{int(pt(2026, 11, 30, 22))}"

  def test_short_wait_pays_off(self):
    o = offer(pt(2026, 11, 30, 21, 20))                  # arrive 21:47, drop at 22:00 -> wait 13 min
    assert o["wait_min"] == 14 and o["price"] == 0.21 and o["arrival"] == 0.39   # 13.2 min, rounded UP

  def test_wait_longer_than_20_min_does_not_count(self):
    assert offer(pt(2026, 11, 30, 21, 6)) is None        # arrive 21:33, drop 27 min later
    assert offer(pt(2026, 11, 30, 21, 14))["wait_min"] == 20   # arrive 21:40:49 -> 19.2 min, rounded up

  def test_60_minute_look_ahead(self):
    now = pt(2026, 11, 30, 21, 30)
    assert offer(now, s_mi=66.0) is not None              # 59.0 min
    assert offer(now, s_mi=68.0) is None                  # 60.8 min

  def test_minimum_saving(self):
    s4 = make_site([(4, 22, 0.25), (22, 4, 0.21)])
    s5 = make_site([(4, 22, 0.26), (22, 4, 0.21)])
    assert offer(pt(2026, 11, 30, 21, 40), site=s4) is None
    assert offer(pt(2026, 11, 30, 21, 40), site=s5) is not None

  def test_charger_behind_never_offers(self):
    now = pt(2026, 11, 30, 21, 40)
    assert offer(now, direction=-1) is None
    assert offer(now, s_mi=10.0, car_mi=40.0, direction=1) is None
    assert offer(now, s_mi=10.0, car_mi=40.0, direction=-1) is not None   # northbound, 30 mi ahead

  def test_price_rise_or_no_change_never_offers(self):
    assert offer(pt(2026, 11, 30, 3, 40)) is None        # 0.21 -> 0.39 at 04:00
    assert offer(pt(2026, 11, 30, 12, 0)) is None

  def test_early_box_has_the_old_price(self):
    assert offer(pt(2026, 11, 30, 21, 40))["old"] == 0.39 and offer(pt(2026, 11, 30, 21, 20))["old"] == 0.39

  def test_biggest_saving_wins(self):
    small = make_site([(4, 22, 0.30), (22, 4, 0.21)], sid="small")
    o = cp.best_offer([(small, 20 * MI), (NIGHT, 30 * MI)], 0.0, 1, SPEED, pt(2026, 11, 30, 21, 50))
    assert o["id"] == "s1"


class TestGate:
  def _o(self, key="s1@1"):
    return {"key": key, "drop_t": 1.0, "name": "X", "dist_mi": 1.0, "eta_min": 1, "old": 0.4, "wait_min": 0,
            "price": 0.2, "phase": "now" if key.endswith("@now") else "arrival", "rows": []}

  def test_fires_after_5_ticks_once_for_15_s_plus_the_defer_window(self):
    g = cp.BannerGate()
    shown = [g.update(self._o(), float(t), 100.0) is not None for t in range(60)]
    assert shown.index(True) == cp.QUALIFY_TICKS - 1
    assert sum(shown) == cp.BANNER_S + cp.DEFER_S         # published 30 s (the UI shows 15 s), then never again

  def test_a_box_that_is_up_is_never_replaced(self):
    g = cp.BannerGate()
    out = [g.update(self._o("a@1") if t < 10 else self._o("b@2"), float(t), 100.0 + t) for t in range(60)]
    keys = [b["key"] if b else None for b in out]
    first_b = keys.index("b@2")
    assert set(keys[4:first_b]) == {"a@1"} and first_b == 4 + cp.BANNER_S + cp.DEFER_S   # b waits, then fires

  def test_just_dropped_box_merges_with_a_recent_early_box_for_the_same_drop(self):
    g = cp.BannerGate()
    for t in range(5):
      g.update(self._o("s1@1"), float(t), 100.0 + t)
    assert g.done(self._o("s1@1@now"), 104.0 + cp.MERGE_S - 1)
    assert not g.done(self._o("s1@1@now"), 104.0 + cp.MERGE_S + 1)   # early box long ago: show it again
    assert not g.done(self._o("s2@1@now"), 110.0)

  def test_flapping_offer_never_fires(self):
    g = cp.BannerGate()
    assert all(g.update(self._o() if t % 2 else None, float(t), 100.0) is None for t in range(60))

  def test_new_event_fires_again(self):
    g = cp.BannerGate()
    for t in range(25):
      g.update(self._o("s1@1"), float(t), 100.0)
    assert any(g.update(self._o("s1@2"), float(t), 100.0) for t in range(25, 40))

  def test_speed_hysteresis(self):
    g = cp.BannerGate()
    mph = 0.44704
    assert g.speed_ok(None) is False
    assert g.speed_ok(24 * mph) is False
    assert g.speed_ok(26 * mph) is True
    assert g.speed_ok(21 * mph) is True                   # still armed inside the band
    assert g.speed_ok(19 * mph) is False
    assert g.speed_ok(24 * mph) is False                  # needs 25 again


# ----------------------------------------------------------------------------- just dropped + the rows between
def now_offer(now, since=0.0, s_mi=30.0, site=NIGHT, direction=1, car_mi=0.0, speed=SPEED):
  return cp.change_offer([(site, s_mi * MI)], car_mi * MI, direction, speed, now, since)


class TestJustDropped:
  def test_fires_inside_the_window_after_the_hour_boundary(self):
    t22 = pt(2026, 11, 30, 22)
    assert now_offer(t22 - 1) is None
    o = now_offer(t22)
    assert o["phase"] == "now" and o["old"] == 0.39 and o["price"] == 0.21 and o["key"] == f"s1@{int(t22)}@now"
    assert now_offer(t22 + cp.CHANGE_WINDOW_S - 1) is not None and now_offer(t22 + cp.CHANGE_WINDOW_S) is None

  def test_midnight_and_a_flat_price_never(self):
    salem = make_site([(0, 4, 0.21), (4, 0, 0.41)])                 # 00:00 drop, band wraps the day
    t0 = pt(2026, 12, 1, 0)
    assert now_offer(t0 + 5, site=salem)["old"] == 0.41
    assert now_offer(pt(2026, 12, 1, 4) + 5, site=salem) is None  # a rise
    assert now_offer(t0 + 5, site=make_site(flat=0.30)) is None

  def test_dst_days(self):
    # fall back 2026-11-01: 01:00-02:00 happens twice; a drop at 02:00 PST must fire once, at 10:00 UTC
    s = make_site([(2, 1, 0.21), (1, 2, 0.45)])
    hits = [t for t in range(int(pt(2026, 11, 1, 0)), int(pt(2026, 11, 1, 4)), 30) if now_offer(float(t), site=s)]
    first = {now_offer(float(t), site=s)["drop_t"] for t in hits}
    assert len(first) == 1 and datetime.fromtimestamp(first.pop(), PT).hour == 2
    # spring forward 2026-03-08: 02:00 does not exist; the drop at 03:00 PDT fires once, and a band that is
    # only the missing hour never raises a box
    day = range(int(pt(2026, 3, 8, 0)), int(pt(2026, 3, 8, 5)), 30)
    s = make_site([(3, 1, 0.21), (1, 3, 0.45)])
    hits = {now_offer(float(t), site=s)["drop_t"] for t in day if now_offer(float(t), site=s)}
    assert len(hits) == 1 and datetime.fromtimestamp(hits.pop(), PT).hour == 3
    s = make_site([(3, 2, 0.21), (2, 3, 0.45)])
    assert not any(now_offer(float(t), site=s) for t in day)

  def test_never_for_a_change_before_since(self):
    t22 = pt(2026, 11, 30, 22)
    assert now_offer(t22 + 10, since=t22 + 5) is None              # booted / clock valid after the change
    assert now_offer(t22 + 10, since=t22 - 5) is not None

  def test_only_ahead_and_within_60_min(self):
    t22 = pt(2026, 11, 30, 22)
    assert now_offer(t22, direction=-1) is None
    assert now_offer(t22, s_mi=68.0) is None                        # 60.8 min at 30 m/s

  def test_several_drops_same_minute_biggest_then_nearest(self):
    a = make_site([(4, 22, 0.39), (22, 4, 0.21)], sid="a")
    b = make_site([(4, 22, 0.49), (22, 4, 0.21)], sid="b")
    c = make_site([(4, 22, 0.49), (22, 4, 0.21)], sid="c")
    t22 = pt(2026, 11, 30, 22)
    assert cp.change_offer([(a, 5 * MI), (c, 20 * MI), (b, 10 * MI)], 0.0, 1, SPEED, t22, 0.0)["id"] == "b"


class TestRows:
  def _sites(self):
    mk = lambda sid, p_day, p_night: make_site([(4, 22, p_day), (22, 4, p_night)], sid=sid)   # noqa: E731
    return [(mk("target", 0.49, 0.21), 40 * MI), (mk("cheap", 0.30, 0.30), 10 * MI), (mk("mid", 0.40, 0.40), 20 * MI),
            (mk("dear", 0.45, 0.45), 30 * MI), (mk("dearest", 0.48, 0.48), 35 * MI), (mk("behind", 0.10, 0.10), -5 * MI),
            (mk("past", 0.10, 0.10), 45 * MI), (mk("here", 0.10, 0.10), 0.1 * MI), (mk("night", 0.15, 0.11), 25 * MI)]

  def test_cheapest_three_strictly_between_sorted_by_price_now(self):
    o = cp.change_offer(self._sites(), 0.0, 1, SPEED, pt(2026, 11, 30, 22), 0.0)
    assert o["id"] == "target" and [r["id"] for r in o["rows"]] == ["night", "cheap", "mid"]
    assert [r["price"] for r in o["rows"]] == [0.11, 0.30, 0.40] and o["rows"][1]["dist_mi"] == 10.0

  def test_early_box_compares_at_each_ones_arrival(self):
    # 21:45: 'night' (25 mi, ETA 22.4 min -> 22:07) is $0.11 on arrival though $0.15 now
    o = cp.best_offer(self._sites(), 0.0, 1, SPEED, pt(2026, 11, 30, 21, 45))
    assert o["id"] == "target" and [(r["id"], r["price"]) for r in o["rows"]][:1] == [("night", 0.11)]
    o = cp.best_offer(self._sites(), 0.0, 1, SPEED, pt(2026, 11, 30, 21, 20))   # night arrives 21:42: $0.15
    assert [(r["id"], r["price"]) for r in o["rows"]] == [("night", 0.15), ("cheap", 0.30), ("mid", 0.40)]

  def test_northbound_uses_the_same_between_rule(self):
    sites = [(s, 50 * MI - m) for s, m in self._sites()]
    o = cp.change_offer(sites, 50 * MI, -1, SPEED, pt(2026, 11, 30, 22), 0.0)
    assert [r["id"] for r in o["rows"]] == ["night", "cheap", "mid"]

  def test_fewer_than_three_shows_what_exists(self):
    o = cp.change_offer(self._sites()[:2], 0.0, 1, SPEED, pt(2026, 11, 30, 22), 0.0)
    assert [r["id"] for r in o["rows"]] == ["cheap"]
    assert cp.change_offer(self._sites()[:1], 0.0, 1, SPEED, pt(2026, 11, 30, 22), 0.0)["rows"] == []


# ----------------------------------------------------------------------------- route + whole service
class TestRoute:
  route = cp.Route.load()

  def test_on_and_off_route(self):
    m, off, brg = self.route.project(46.9556, -122.9330)  # I-5 at Tumwater exit 101
    assert off < 300 and 60 * MI < m < 70 * MI and abs(geo.normalize180(brg - 180)) < 60
    assert self.route.project(47.6588, -117.4260)[1] > 100_000   # Spokane

  def test_travel_dir(self):
    assert cp.travel_dir(180.0, 190.0) == 1
    assert cp.travel_dir(180.0, 10.0) == -1
    assert cp.travel_dir(180.0, 90.0) is None
    assert cp.travel_dir(180.0, None) is None


class _FixedUpdater(cp.PriceUpdater):
  def __init__(self, tmp):
    super().__init__(cache_dir=str(tmp))


class TestService:
  @pytest.fixture
  def svc(self, tmp_path):
    s = cp.ChargerPriceService(updater=_FixedUpdater(tmp_path))
    self.ev = lsd.StaticData().ev
    self.all = s.chargers(self.ev)
    return s

  def test_merge_keeps_every_charger_and_maps_albany(self, svc):
    assert self.all[:len(self.ev)] == self.ev
    extra_ids = sorted(c["price_id"] for c in self.all[len(self.ev):])
    assert extra_ids == ["cowlitz_crossing_evcs", "vancouver_winco_hwy99"]
    albany = [c for c in self.ev if c.get("price_id") == "albany_winco"]
    assert [c["afdc_id"] for c in albany] == [472229]
    approx = {c["price_id"]: c["approx"] for c in self.all[len(self.ev):]}
    assert approx == {"cowlitz_crossing_evcs": False, "vancouver_winco_hwy99": True}

  def test_mapping_is_complete_and_points_at_real_db_rows(self, svc):
    ids = {c["afdc_id"] for c in self.ev}
    sites = svc.updater.snapshot()[1]
    assert {s["id"] for s in sites} == set(cp.SITE_AFDC)
    for sid, afdc in cp.SITE_AFDC.items():
      assert afdc is None or all(a in ids for a in afdc), sid

  def test_route_uses_the_db_position_not_the_approximate_file_one(self, svc):
    # vancouver_fred_meyer's file coordinates are a town geocode 10 km from the real site (Tenney Rd)
    miles = {s["id"]: m / MI for s, m in svc._on_route}
    assert abs(miles["vancouver_fred_meyer"] - 159.0) < 1.0
    assert abs(miles["vancouver_winco_hwy99"] - 163.5) < 1.0     # unmatched: file coordinates

  def test_line_fields_only_for_priced_chargers(self, svc):
    albany = next(c for c in self.ev if c.get("price_id") == "albany_winco")
    assert svc.line_fields(albany, pt(2026, 11, 30, 12), True) == {"price": 0.44}
    assert svc.line_fields(albany, pt(2026, 11, 30, 12), False) == {"price_unknown": "no clock"}
    other = next(c for c in self.ev if not c.get("price_id"))
    assert svc.line_fields(other, pt(2026, 11, 30, 12), True) == {}

  def test_salem_banner_southbound_at_night_not_northbound(self, svc):
    # I-5 southbound just south of Woodburn (route mile 205) at 65 mph, 23:50: Salem Target goes
    # 0.41 -> 0.21 at midnight, 14 mi ahead.
    lat, lon = 45.12514, -122.90734
    wall = pt(2026, 11, 30, 23, 50)
    shown = [svc.banner(lat, lon, 190.0, 29.0, float(t), wall + t, True) for t in range(8)]
    b = next(x for x in shown if x)
    assert b["id"] == "salem_target" and b["price"] == 0.21 and b["now"] == 0.41 and b["wait_min"] == 0
    svc2 = cp.ChargerPriceService(updater=svc.updater)
    svc2.chargers(self.ev)
    north = [svc2.banner(lat, lon, 10.0, 29.0, float(t), wall + t, True) for t in range(8)]
    assert all(x is None or x["id"] != "salem_target" for x in north)

  def test_salem_early_box_then_just_dropped_box_at_midnight(self, svc):
    lat, lon = 45.12514, -122.90734                      # I-5 southbound near Woodburn, 14 mi to Salem Target
    t0 = pt(2026, 11, 30, 23, 50)
    boxes = {}
    for t in range(15 * 60):
      b = svc.banner(lat, lon, 190.0, 29.0, float(t), t0 + t, True)   # (the car is held still: same distances)
      if b and b["key"] not in boxes:
        boxes[b["key"]] = (t, b)
    mid = int(pt(2026, 12, 1, 0))
    assert list(boxes) == [f"salem_target@{mid}", f"salem_target@{mid}@now"]
    t_now, b = boxes[f"salem_target@{mid}@now"]
    assert 600 <= t_now < 600 + cp.CHANGE_WINDOW_S and b["old"] == 0.41 and b["price"] == 0.21 and b["kw"] == 250
    assert all(r["kw"] for r in b["rows"]) and all(0 < r["dist_mi"] < b["dist_mi"] for r in b["rows"])

  def test_a_shown_early_box_never_hides_the_next_one(self, tmp_path):
    """Gemini 0b613a8d: the biggest saving stays the best offer after its box fired; the second charger must
    still qualify while that box is up and fire the tick it ends."""
    class Flat:
      def project(self, lat, lon):
        return 0.0, 0.0, 180.0
    svc = cp.ChargerPriceService(updater=_FixedUpdater(tmp_path), route=Flat())
    small = make_site([(4, 22, 0.30), (22, 4, 0.21)], sid="small")
    svc._on_route = [(NIGHT, 30 * MI), (small, 20 * MI)]
    t0 = pt(2026, 11, 30, 21, 50)
    out = [svc.banner(1.0, 1.0, 180.0, SPEED, float(t), t0 + t, True) for t in range(60)]
    keys = [b["key"].split("@")[0] if b else None for b in out]
    end = cp.QUALIFY_TICKS - 1 + int(cp.BANNER_S + cp.DEFER_S)
    assert keys[cp.QUALIFY_TICKS - 1:end] == ["s1"] * (end - cp.QUALIFY_TICKS + 1) and keys[end] == "small"

  def test_no_just_dropped_box_for_a_change_before_boot(self, svc):
    lat, lon = 45.12514, -122.90734
    t0 = pt(2026, 12, 1, 0, 0) + 20                       # booted 20 s after the midnight drop
    out = [svc.banner(lat, lon, 190.0, 29.0, float(t), t0 + t, True) for t in range(60)]
    assert all(b is None or b["phase"] != "now" for b in out)

  def test_no_banner_off_route_slow_or_without_clock(self, svc):
    wall = pt(2026, 11, 30, 23, 50)
    assert all(svc.banner(47.6588, -117.4260, 190.0, 29.0, float(t), wall, True) is None for t in range(8))
    assert all(svc.banner(45.12514, -122.90734, 190.0, 5.0, float(t), wall, True) is None for t in range(8))
    assert all(svc.banner(45.12514, -122.90734, 190.0, 29.0, float(t), wall, False) is None for t in range(8))



# ----------------------------------------------------------------------------- the daemon loop
def test_disable_location_services_stops_the_price_download(monkeypatch, tmp_path):
  """Turning ON Disable Location Services must clear the updater's enable flag (no more downloads)."""
  made = []

  class Svc(cp.ChargerPriceService):
    def __init__(self):
      super().__init__(updater=cp.PriceUpdater(cache_dir=str(tmp_path), opener=lambda r: pytest.fail("network")))
      self.updater.start = lambda: None                 # no thread in a test
      made.append(self)

  class NoNet:
    def __init__(self, *a):
      pass

    def start(self):
      pass

    def armed(self):
      return False

    def snapshot(self):
      return [], "nodata", ""

    def _cur_speed(self):
      return None

  ticks = {"n": 0}
  enabled_seen = []

  class Stop(Exception):
    pass

  class RK:
    def __init__(self, *a, **k):
      pass

    def keep_time(self):
      enabled_seen.append(made[0].updater.enabled.is_set())
      ticks["n"] += 1
      if ticks["n"] >= 4:
        raise Stop

  class P:
    def get_bool(self, k):
      return k == "DisableLocationServices" and ticks["n"] >= 2   # ON from the third tick

    def get(self, k):
      return None

  class Mem:
    def get(self, k, return_default=True):
      return None

    def put(self, k, v, block=False):
      pass

  monkeypatch.setattr(lsd, "ChargerPriceService", Svc)
  monkeypatch.setattr(lsd, "PoliceUpdater", NoNet)
  monkeypatch.setattr(lsd, "NetLogger", NoNet)
  monkeypatch.setattr(lsd, "Ratekeeper", RK)
  monkeypatch.setattr(lsd, "Params", lambda *a: Mem() if a else P())
  with pytest.raises(Stop):
    lsd.main()
  assert enabled_seen == [True, True, False, False]
