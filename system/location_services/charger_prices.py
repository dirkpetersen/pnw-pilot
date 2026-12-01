"""juiceprice2pnw: per-kWh charger prices (owner's juice-heist site) and the "cheaper charging ahead" banner.

Display and data only. Never touches control, panda or safety.

Data: two small JSON files the owner edits by hand on https://dirkpetersen.github.io/juice-heist/data/
  prices-tesla.json   Tesla Superchargers; time-of-day bands (Pacific clock hours, `to` exclusive, may wrap
                      midnight) or one flat price. Prices are the owner's member prices; used for both cars.
  extra-stations.json other stations the owner named; one flat price each.
The device refreshes them itself (PriceUpdater: at start, then daily; retry every 30 min after a failure),
validates them strictly, keeps the last good copy in /data/pnw/location/juice/, and falls back to the
snapshot bundled next to this file. A bad download never replaces good data.

Banner geometry: the 60-minute look-ahead is far past the overlay's 15-mile straight-line logic, so it runs
on the bundled Seattle-Corvallis route (i5_route.json): car and chargers are projected to a route mile, and
the direction of travel comes from the GPS heading vs the route. Off the route (or no heading) there is no
banner at all; the charger line still shows the price.
"""
import json
import math
import os
import re
import threading
import time
import urllib.error
import urllib.request
import zoneinfo
from datetime import UTC, datetime

from openpilot.common.swaglog import cloudlog
from openpilot.common.time_helpers import wall_time_valid
from openpilot.system.location_services import geo

PT = zoneinfo.ZoneInfo("America/Los_Angeles")

_DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data", "chargers")
BUNDLED = {"tesla": os.path.join(_DATA, "prices_tesla.json"), "extra": os.path.join(_DATA, "extra_stations.json")}
ROUTE_FILE = os.path.join(_DATA, "i5_route.json")
CACHE_DIR = "/data/pnw/location/juice"
BASE_URL = "https://dirkpetersen.github.io/juice-heist/data/"
URLS = {"tesla": BASE_URL + "prices-tesla.json", "extra": BASE_URL + "extra-stations.json"}
MAX_BYTES = 256 * 1024          # both files are ~2-17 KB; anything this big is not ours
FETCH_TIMEOUT_S = 30
REFRESH_S = 24 * 3600
RETRY_S = 30 * 60
STALE_S = 48 * 3600             # the UI says "prices Nd old" past this

PRICE_MIN, PRICE_MAX = 0.01, 2.0   # USD/kWh; outside this a value is a typo, and the whole file is rejected

# Banner rules (owner decisions 2026-11-29)
LOOKAHEAD_S = 60 * 60           # only chargers reachable within 60 min at the current speed
MIN_SAVING = 0.05               # USD/kWh
WAIT_MAX_S = 20 * 60            # a drop up to 20 min after arrival counts ("short wait pays off")
ARM_MS = 25 * 0.44704           # evaluate only at >= 25 mph (a stop light gives nonsense ETAs) ...
DISARM_MS = 20 * 0.44704        # ... and stop below 20 mph (hysteresis)
QUALIFY_TICKS = 5               # the same event must qualify on 5 consecutive 1 Hz ticks before it fires
BANNER_S = 15.0                 # like the police banner (the UI counts it from the first frame it is drawn)
DEFER_S = 15.0                  # juicebox2pnw: a box hidden by a higher-priority banner may still show this long
                                # after it fired; the daemon publishes it for BANNER_S + DEFER_S
CHANGE_WINDOW_S = 60.0          # the "price just dropped" box: the clock change must be at most this old
MERGE_S = 120.0                 # no "just dropped" box when the early box for the same drop fired this recently
BETWEEN_ROWS = 3                # cheapest other chargers between the car and the box's charger
ROUTE_MAX_OFF_M = 1000.0        # car farther than this from the route = off the route
SITE_MAX_OFF_M = 5000.0         # chargers farther than this from the route never banner
DIR_TOL_DEG = 60.0
MIN_AHEAD_MI = 0.3

# Reviewed site-id -> AFDC id mapping (juiceprice2pnw, 2026-11-29). 18 of 21 Tesla coordinates in the
# owner's file are town or street geocodes, up to ~5 km off, so a blind nearest-neighbour match would put
# some prices on the wrong Supercharger. Each row was checked by street, host business (OpenStreetMap)
# and stall kW against ev_dc_fast.geojson. None = no DB entry: the file's coordinates are used and the
# charger is marked approximate. Lake Oswego has two AFDC rows for the same site.
SITE_AFDC = {
  "tumwater_kingswood": (395417,),        # 1401 Kingswood Dr SW, 325 kW
  "lacey_target": (168277,),              # 665 Sleater Kinney Rd SE (shopping center), 250 kW
  "tacoma_elmers_s_hosmer": (333707,),    # 7427 S Hosmer St (restaurant), 325 kW; file coords 3 km off
  "ridgefield_junction": (262358,),       # 125 N 65th Ave, 250 kW
  "vancouver_fred_meyer": (102493,),      # 800 NE Tenney Rd, OSM Fred Meyer there, 150 kW; file coords 10 km off
  "vancouver_winco_hwy99": None,          # no 500 kW Vancouver site in AFDC, no WinCo in OSM near the file coords
  "tigard_fred_meyer": (470544,),         # 11565 SW Pacific Hwy, 500 kW
  "wilsonville_argyle": (321142,),        # 8315 SW Jack Burns Blvd, 325 kW
  "woodburn_elmers": (102384,),           # 255 N Arney Rd (only Woodburn site), 250 kW
  "keizer_target": (434870,),             # 6450 Keizer Station Blvd (only Keizer site), 325 kW
  "salem_target": (168279,),              # 3790 Center St NE, OSM Target there, 250 kW
  "albany_winco": (472229,),              # 3100 Pacific Blvd SE "WinCo Foods", 500 kW (new in the 2026-11 AFDC pull)
  "kelso_panera": (158651,),              # 207 Three Rivers Dr, 250 kW
  "chehalis_home_depot": (253282,),       # 700 NW Arkansas Way (only Chehalis site), 250 kW
  "centralia_outlets": (102486,),         # 1200 Lum Rd, 150 kW
  "rochester_station88": (322836,),       # 19615 Elderberry St SW (gas station), 250 kW; the 325 kW Sargent Rd site is the other one
  "tumwater_pilot": (154791,),            # 2430 93rd Ave SW (gas station), 250 kW
  "tacoma_mall_s_steele": (326167,),      # 4502 S Steele St, 250 kW
  "tacoma_rainer_place": (353794,),       # 2221 S 40th St, 325 kW
  "federal_way_center_plaza": (360295,),  # 2012 S 320th St, 325 kW
  "tukwila_park_place": (324019,),        # 17501 Southcenter Pkwy, 250 kW
  "lake_oswego_chargepoint": (374719, 374763),           # AAA, 6 Centerpointe Dr
  "first_alternative_corvallis_chargepoint": (367634,),  # 1007 SE 3rd St
  "cowlitz_crossing_evcs": None,          # new EVCS site, not in AFDC yet; file coords are an address geocode
}
# Sites whose file coordinates are an exact address, not a town geocode (used only when unmatched).
_EXACT_COORDS = {"cowlitz_crossing_evcs"}

_ID_RE = re.compile(r"^[a-z0-9_]{1,64}$")


# ----------------------------------------------------------------------------- validation
def _num(v, lo, hi, what):
  if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or not lo <= v <= hi:
    raise ValueError(f"{what}={v!r} not a number in [{lo}, {hi}]")
  return float(v)


def _str(v, what, max_len=160):
  if not isinstance(v, str) or not v or len(v) > max_len:
    raise ValueError(f"{what} is not a short non-empty string")
  return v


def _hour(v, what):
  if isinstance(v, bool) or not isinstance(v, int) or not 0 <= v <= 23:
    raise ValueError(f"{what}={v!r} not an hour 0..23")
  return v


def _bands(raw, sid):
  """-> 24-entry list price-per-hour. Every hour must be covered exactly once."""
  if not isinstance(raw, list) or not 1 <= len(raw) <= 24:
    raise ValueError(f"{sid}: bands is not a list of 1..24")
  hours = [None] * 24
  for b in raw:
    if not isinstance(b, dict):
      raise ValueError(f"{sid}: band is not an object")
    f, t = _hour(b.get("from"), f"{sid} from"), _hour(b.get("to"), f"{sid} to")
    if f == t:
      raise ValueError(f"{sid}: empty band {f}-{t}")
    p = _num(b.get("usd_per_kwh"), PRICE_MIN, PRICE_MAX, f"{sid} usd_per_kwh")
    h = f
    while h != t:
      if hours[h] is not None:
        raise ValueError(f"{sid}: hour {h} is in two bands")
      hours[h] = p
      h = (h + 1) % 24
  if None in hours:
    raise ValueError(f"{sid}: hour {hours.index(None)} has no band")
  return hours


def _site(raw, sid, network, flat_key):
  name = _str(raw.get("name"), f"{sid} name")
  if network == "Tesla":                     # "Albany, OR" + host "WinCo Foods" -> "Albany WinCo Foods"
    town = name.split(",")[0]
    host = raw.get("host")
    short = f"{town} {host}" if isinstance(host, str) and 0 < len(host) <= 40 else name.split(" - ")[0]
  else:                                      # "EVCS, Cowlitz Crossing Convenience, Ridgefield (...)" -> "EVCS Ridgefield"
    parts = [x.strip() for x in name.split(" (")[0].split(",")]
    town = parts[-1]
    short = f"{parts[0]} {town}" if len(parts) > 1 else parts[0]
  lat = _num(raw.get("lat"), 30.0, 62.0, f"{sid} lat")
  lon = _num(raw.get("lon"), -140.0, -100.0, f"{sid} lon")
  if "bands" in raw and raw.get("bands"):
    hours = _bands(raw["bands"], sid)
  else:
    hours = [_num(raw.get(flat_key), PRICE_MIN, PRICE_MAX, f"{sid} {flat_key}")] * 24
  return {"id": sid, "name": name, "short": short[:60], "town": town[:30], "lat": lat, "lon": lon,
          "network": network, "hours": hours}


def validate(kind, obj):
  """Strict: any bad field rejects the WHOLE file (ValueError). Returns a list of site dicts."""
  if not isinstance(obj, dict):
    raise ValueError("root is not an object")
  rows = obj.get("sites" if kind == "tesla" else "stations")
  if not isinstance(rows, list) or not 1 <= len(rows) <= 200:
    raise ValueError("site list missing or not 1..200 long")
  out, seen = [], set()
  for raw in rows:
    if not isinstance(raw, dict):
      raise ValueError("site is not an object")
    sid = raw.get("id")
    if not isinstance(sid, str) or not _ID_RE.match(sid) or sid in seen:
      raise ValueError(f"bad or duplicate id {sid!r}")
    seen.add(sid)
    if kind == "tesla":
      out.append(_site(raw, sid, "Tesla", "flat_usd_per_kwh"))
    else:
      out.append(_site(raw, sid, _str(raw.get("network"), f"{sid} network", 60), "usd_per_kwh"))
  return out


def parse(kind, data: bytes):
  if len(data) > MAX_BYTES:
    raise ValueError(f"{len(data)} bytes > cap {MAX_BYTES}")
  return validate(kind, json.loads(data))


# ----------------------------------------------------------------------------- price at a time
def price_at(site, epoch):
  return site["hours"][datetime.fromtimestamp(epoch, PT).hour]


def changes(site, start, end):
  """[(t, new_price)] for every price change in (start, end]. Pacific hours always start on a UTC whole
  hour (whole-hour offsets), so stepping UTC hours handles DST: the repeated / skipped local hour falls out
  of the conversion."""
  out = []
  t = math.floor(start / 3600.0) * 3600 + 3600
  prev = price_at(site, start)
  while t <= end:
    p = price_at(site, t)
    if p != prev:
      out.append((t, p))
      prev = p
    t += 3600
  return out


# ----------------------------------------------------------------------------- route geometry
class Route:
  """The bundled Seattle -> Corvallis route as cumulative miles. Mile increases southbound."""
  def __init__(self, pts):
    if not isinstance(pts, list) or len(pts) < 100:
      raise ValueError("route has fewer than 100 points")
    self.pts = [(_num(p[0], 30.0, 62.0, "route lat"), _num(p[1], -140.0, -100.0, "route lon")) for p in pts]
    self.lat0 = math.radians(sum(p[0] for p in self.pts) / len(self.pts))
    self.xy = [self._xy(la, lo) for la, lo in self.pts]
    self.cum = [0.0]
    for a, b in zip(self.xy, self.xy[1:], strict=False):
      self.cum.append(self.cum[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))

  @classmethod
  def load(cls, path=ROUTE_FILE):
    with open(path) as f:
      return cls(json.load(f)["points_lat_lon"])

  def _xy(self, lat, lon):
    r = 6371000.0
    return (math.radians(lon) * math.cos(self.lat0) * r, math.radians(lat) * r)

  def project(self, lat, lon):
    """-> (route_m, offset_m, segment bearing deg). Brute force over ~3,650 segments (about 2 ms)."""
    px, py = self._xy(lat, lon)
    best = (float("inf"), 0.0, 0)
    for i in range(len(self.xy) - 1):
      (ax, ay), (bx, by) = self.xy[i], self.xy[i + 1]
      dx, dy = bx - ax, by - ay
      seg2 = dx * dx + dy * dy
      u = 0.0 if seg2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / seg2))
      d = math.hypot(px - ax - u * dx, py - ay - u * dy)
      if d < best[0]:
        best = (d, self.cum[i] + u * math.sqrt(seg2), i)
    i = best[2]
    brg = geo.bearing_deg(self.pts[i][0], self.pts[i][1], self.pts[i + 1][0], self.pts[i + 1][1])
    return best[1], best[0], brg


def travel_dir(seg_brg, car_brg):
  """+1 = along the route (southbound), -1 = against it (northbound), None = across it / no heading."""
  if car_brg is None:
    return None
  d = abs(geo.normalize180(car_brg - seg_brg))
  if d <= DIR_TOL_DEG:
    return 1
  if d >= 180.0 - DIR_TOL_DEG:
    return -1
  return None


# ----------------------------------------------------------------------------- the banner decision
def best_offer(sites, car_m, direction, speed_ms, now, skip=None):
  """The best price drop ahead, or None. `sites`: [(site, route_m)]. Pure.
  Fires when, at the current speed, (a) the price on arrival is >= MIN_SAVING below the price now, or
  (b) it drops >= MIN_SAVING below the arrival price within WAIT_MAX_S after arrival. Only chargers ahead
  in the direction of travel and reachable within LOOKAHEAD_S. Biggest saving wins, then nearest. `skip(offer)`
  True = already shown: the next best competes instead, so a shown charger never hides the others."""
  best = None
  for site, s_m in sites:
    dist_m = (s_m - car_m) * direction
    if dist_m < MIN_AHEAD_MI * geo.M_PER_MILE:
      continue                                          # behind us, or right here
    # shortcut: ETA is route distance at the current speed, without the <= 5 km detour to the charger; add the
    # detour if banners prove a few minutes early.
    eta = dist_m / speed_ms
    if eta > LOOKAHEAD_S:
      continue
    arrive = now + eta
    p_now, p_arr = price_at(site, now), price_at(site, arrive)
    offer = None
    if p_now - p_arr >= MIN_SAVING - 1e-9:
      drop_t = [t for t, _ in changes(site, now, arrive)][-1]   # the change that set the arrival price
      offer = {"saving": p_now - p_arr, "wait_min": 0, "price": p_arr, "drop_t": drop_t}
    else:
      for t, p in changes(site, arrive, arrive + WAIT_MAX_S):
        if p_arr - p >= MIN_SAVING - 1e-9:
          offer = {"saving": p_arr - p, "wait_min": max(1, math.ceil((t - arrive) / 60.0)), "price": p, "drop_t": t}
          break
    if offer is None:
      continue
    offer.update({"id": site["id"], "name": site["short"], "network": site["network"], "now": p_now,
                  "arrival": p_arr, "dist_mi": round(dist_m / geo.M_PER_MILE, 1), "eta_min": round(eta / 60.0),
                  "key": f"{site['id']}@{int(offer['drop_t'])}", "phase": "arrival", "_m": dist_m,
                  "old": p_arr if offer["wait_min"] else p_now})
    if skip is not None and skip(offer):
      continue
    if best is None or (offer["saving"], -offer["dist_mi"]) > (best["saving"], -best["dist_mi"]):
      best = offer
  return _with_rows(best, sites, car_m, direction, speed_ms, now)


def change_offer(sites, car_m, direction, speed_ms, now, since):
  """juicebox2pnw: a charger ahead (reachable within LOOKAHEAD_S) whose clock price dropped >= MIN_SAVING in
  the last CHANGE_WINDOW_S, and not before `since` (first tick with a valid clock and prices). Biggest drop
  wins, then nearest. Pure. Deliberately no `skip`: one just-dropped box per clock change (owner: several
  chargers dropping in the same minute -> pick one), so a shown or merged winner leaves that minute silent."""
  best = None
  lo = max(now - CHANGE_WINDOW_S, since)
  for site, s_m in sites:
    dist_m = (s_m - car_m) * direction
    if dist_m < MIN_AHEAD_MI * geo.M_PER_MILE or dist_m / speed_ms > LOOKAHEAD_S:
      continue
    for t, p in changes(site, lo, now):
      old = price_at(site, t - 1)
      if old - p < MIN_SAVING - 1e-9:
        continue
      offer = {"phase": "now", "id": site["id"], "name": site["short"], "network": site["network"], "old": old,
               "price": p, "saving": old - p, "wait_min": 0, "drop_t": t, "dist_mi": round(dist_m / geo.M_PER_MILE, 1),
               "eta_min": round(dist_m / speed_ms / 60.0), "key": f"{site['id']}@{int(t)}@now", "_m": dist_m}
      if best is None or (offer["saving"], -offer["dist_mi"]) > (best["saving"], -best["dist_mi"]):
        best = offer
  return _with_rows(best, sites, car_m, direction, speed_ms, now)


def _with_rows(offer, sites, car_m, direction, speed_ms, now):
  """Add the up to BETWEEN_ROWS cheapest OTHER priced chargers strictly between the car and the offer's charger,
  priced like the offer: at each one's own arrival time (early box) or now (just-dropped box)."""
  if offer is None:
    return None
  target_m = offer.pop("_m")
  rows = []
  for site, s_m in sites:
    d = (s_m - car_m) * direction
    if site["id"] == offer["id"] or not MIN_AHEAD_MI * geo.M_PER_MILE <= d < target_m:
      continue
    p = price_at(site, now + d / speed_ms if offer["phase"] == "arrival" else now)
    rows.append({"id": site["id"], "name": site["short"], "dist_mi": round(d / geo.M_PER_MILE, 1), "price": p})
  rows.sort(key=lambda r: (r["price"], r["dist_mi"]))
  offer["rows"] = rows[:BETWEEN_ROWS]
  return offer


class BannerGate:
  """Once per charger per price-drop event per phase (key = site@drop time, + "@now" for the just-dropped box),
  after QUALIFY_TICKS consecutive qualifying ticks, published for BANNER_S + DEFER_S. A box that is up is never
  replaced: the next event keeps qualifying and fires when it ends. Speed hysteresis ARM_MS / DISARM_MS."""
  def __init__(self):
    self.armed = False
    self.streak_key, self.streak = None, 0
    self.fired: dict[str, tuple[float, float]] = {}   # key -> (drop time, wall time fired); pruned long after
    self.banner, self.until = None, 0.0

  def done(self, offer, wall_now):
    """Already shown, or a just-dropped box whose early box for the same drop fired < MERGE_S ago."""
    if offer["key"] in self.fired:
      return True
    early = self.fired.get(offer["key"].removesuffix("@now")) if offer.get("phase") == "now" else None
    return early is not None and wall_now - early[1] < MERGE_S

  def speed_ok(self, speed_ms):
    if speed_ms is None or speed_ms < DISARM_MS:
      self.armed = False
    elif speed_ms >= ARM_MS:
      self.armed = True
    return self.armed

  def update(self, offer, mono_now, wall_now):
    """offer = best_offer(...) or None (None also when disarmed / off the route). -> banner dict or None."""
    for k, (t, _) in list(self.fired.items()):
      if wall_now - t > 6 * 3600:
        del self.fired[k]
    if self.banner is not None and mono_now >= self.until:
      self.banner = None
    if offer is None or self.done(offer, wall_now):
      self.streak_key, self.streak = None, 0
    elif offer["key"] == self.streak_key:
      self.streak += 1
    else:
      self.streak_key, self.streak = offer["key"], 1
    if offer is not None and self.banner is None and self.streak >= QUALIFY_TICKS and not self.done(offer, wall_now):
      self.fired[offer["key"]] = (offer["drop_t"], wall_now)
      self.banner, self.until = dict(offer), mono_now + BANNER_S + DEFER_S
      self.streak_key, self.streak = None, 0
      cloudlog.info("charger_prices: BANNER %s %s %.1f mi eta %d min $%.2f -> $%.2f wait %d min, between: %s",
                    offer["key"], offer["name"], offer["dist_mi"], offer["eta_min"], offer["old"], offer["price"],
                    offer["wait_min"], [(r["id"], r["price"]) for r in offer.get("rows", [])])
    return self.banner


# ----------------------------------------------------------------------------- data store + refresh
def _load_file(kind, path):
  with open(path, "rb") as f:
    return parse(kind, f.read())


class PriceUpdater(threading.Thread):
  """Holds the current validated site lists and refreshes them in the background. Never raises out of
  run(); every failure is logged, and the last good data stays."""
  def __init__(self, cache_dir=CACHE_DIR, urls=None, opener=None, clock_valid=wall_time_valid):
    super().__init__(daemon=True, name="charger_prices")
    self.cache_dir = cache_dir
    self._clock_valid = clock_valid
    self.urls = urls or URLS
    self._open = opener or (lambda req: urllib.request.urlopen(req, timeout=FETCH_TIMEOUT_S))
    self._lock = threading.Lock()
    self.enabled = threading.Event()
    self.sites = {}           # kind -> [site]
    self.src = {}             # kind -> "download" | "cache" | "bundled"
    self.fetched_at = None    # wall epoch of the last successful download of BOTH files (or the cache's);
                              # None = age unknown (never on a pre-sync clock, see restamp)
    self._restamp = False     # downloaded on an untrusted clock: stamp it once the clock is valid
    self.err = ""             # last refresh failure, "" after a success
    self.version = 0
    self._load_initial()

  def _cache_path(self, kind):
    return os.path.join(self.cache_dir, f"{kind}.json")

  def _load_initial(self):
    for kind in ("tesla", "extra"):
      try:
        sites, src = _load_file(kind, self._cache_path(kind)), "cache"
      except FileNotFoundError:
        sites, src = None, None
      except (OSError, ValueError) as e:
        cloudlog.error("charger_prices: cached %s prices unusable (%s), using the bundled snapshot", kind, e)
        sites, src = None, None
      if sites is None:
        try:
          sites, src = _load_file(kind, BUNDLED[kind]), "bundled"
        except (OSError, ValueError) as e:
          cloudlog.error("charger_prices: BUNDLED %s prices unusable (%s): no %s prices at all", kind, e, kind)
          sites, src = [], "none"
      self.sites[kind], self.src[kind] = sites, src
    if all(s == "cache" for s in self.src.values()):
      try:
        t = min(os.path.getmtime(self._cache_path(k)) for k in self.src)
        if self._clock_valid(t):
          self.fetched_at = t
        else:                   # written before the clock synced (dead RTC): the mtime is not a real date
          cloudlog.warning("charger_prices: cache mtime %.0f is not a valid wall time: age unknown", t)
      except OSError as e:
        cloudlog.error("charger_prices: cannot read cache age (%s)", e)
    self.version += 1
    cloudlog.info("charger_prices: start with %s", {k: (self.src[k], len(self.sites[k])) for k in self.sites})

  def snapshot(self):
    with self._lock:
      return self.version, list(self.sites.get("tesla", [])) + list(self.sites.get("extra", [])), dict(self.src), \
        self.fetched_at, self.err

  def _download(self, kind):
    url = self.urls[kind]
    if not url.startswith("https://"):
      raise ValueError(f"refusing non-https url {url}")
    req = urllib.request.Request(url, headers={"User-Agent": "pnw-location/1.0", "Cache-Control": "no-cache"})
    with self._open(req) as resp:
      final = resp.geturl()
      if not final.startswith("https://"):
        raise ValueError(f"redirected to non-https {final}")
      data = resp.read(MAX_BYTES + 1)
    return data, parse(kind, data)

  def refresh(self):
    """One attempt at both files. All-or-nothing per file: a file is only replaced after it validated.
    Returns True when both downloaded and validated."""
    got = {}
    try:
      for kind in ("tesla", "extra"):
        got[kind] = self._download(kind)
    except (urllib.error.URLError, OSError, ValueError, TimeoutError) as e:   # HTTPError is a URLError
      with self._lock:
        self.err = f"{type(e).__name__}"
      cloudlog.warning("charger_prices: refresh FAILED (%s: %s); keeping %s data", type(e).__name__, e, self.src)
      return False
    try:
      os.makedirs(self.cache_dir, exist_ok=True)
      for kind, (data, _) in got.items():
        tmp = self._cache_path(kind) + ".tmp"
        with open(tmp, "wb") as f:
          f.write(data)
          f.flush()
          os.fsync(f.fileno())
        os.replace(tmp, self._cache_path(kind))
    except OSError as e:
      cloudlog.error("charger_prices: downloaded prices are valid but the cache write failed (%s); " +
                     "using them in memory only", e)
    with self._lock:
      for kind, (_, sites) in got.items():
        self.sites[kind], self.src[kind] = sites, "download"
      t = datetime.now(UTC).timestamp()
      self._restamp = not self._clock_valid(t)
      self.fetched_at = None if self._restamp else t
      self.err = ""
      self.version += 1
    cloudlog.info("charger_prices: refreshed %s%s", {k: len(v[1]) for k, v in got.items()},
                  " (clock not valid yet: age stamped once it is)" if self._restamp else "")
    return True

  def restamp(self, wall):
    """A download made before the clock synced gets its age (about 0) once the clock is valid, and the
    cache files get a real mtime, so a reboot does not read the pre-sync date as the age."""
    with self._lock:
      if not self._restamp or not self._clock_valid(wall):
        return
      self._restamp, self.fetched_at = False, wall
    for kind in ("tesla", "extra"):
      try:
        os.utime(self._cache_path(kind), (wall, wall))
      except OSError as e:
        cloudlog.error("charger_prices: cannot restamp %s cache (%s): next boot reads its age as unknown", kind, e)

  def run(self):
    next_t = 0.0
    while True:
      self.enabled.wait()
      try:
        if time.monotonic() >= next_t:
          next_t = time.monotonic() + (REFRESH_S if self.refresh() else RETRY_S)
      except Exception as e:                 # never let the thread die silently; keep the last good data
        with self._lock:
          self.err = type(e).__name__
        cloudlog.exception("charger_prices: refresh crashed; retry in %d s", RETRY_S)
        next_t = time.monotonic() + RETRY_S
      time.sleep(5.0)


# ----------------------------------------------------------------------------- merge into the charger list
def merge(ev, sites):
  """Attach `price_id` to the DB chargers that a site maps to; return (extra POIs for unmatched sites,
  {site_id: site}, [unmatched ids], {site_id: (lat, lon)} with the DB position where there is one).
  Never drops or moves an existing charger. Unknown site ids (the owner added one on the site) and mapped
  ids missing from the DB fall back to the file coordinates, approximate."""
  by_afdc = {}
  for c in ev:
    c.pop("price_id", None)
    if c.get("afdc_id") is not None:
      by_afdc.setdefault(c["afdc_id"], []).append(c)
  extra, unmatched, by_id, pos = [], [], {}, {}
  for s in sites:
    by_id[s["id"]] = s
    hits = [c for a in (SITE_AFDC.get(s["id"]) or ()) for c in by_afdc.get(a, ())]
    for c in hits:
      c["price_id"] = s["id"]
    pos[s["id"]] = (hits[0]["lat"], hits[0]["lon"]) if hits else (s["lat"], s["lon"])
    if s["id"] not in SITE_AFDC:
      cloudlog.warning("charger_prices: site %s is not in the reviewed mapping: file coordinates, approximate", s["id"])
    elif SITE_AFDC[s["id"]] and not hits:
      cloudlog.error("charger_prices: site %s maps to AFDC %s, which is not in the charger DB: file coordinates",
                     s["id"], SITE_AFDC[s["id"]])
    if not hits:
      unmatched.append(s["id"])
      extra.append({"lat": s["lat"], "lon": s["lon"], "network": s["network"], "kw": None,
                    "town": s["town"], "fast": True, "price_id": s["id"],
                    "approx": s["id"] not in _EXACT_COORDS})
  return extra, by_id, unmatched, pos


def line_price(site, now):
  """Price fields for the charger line: price now, and the next change if it is within 60 min."""
  out = {"price": price_at(site, now)}
  ch = changes(site, now, now + 3600)
  if ch:
    out["next_price"] = ch[0][1]
    out["next_in_min"] = max(1, math.ceil((ch[0][0] - now) / 60.0))
  return out


class ChargerPriceService:
  """What location_servicesd calls each tick. Owns the updater thread, the route and the banner gate."""
  def __init__(self, updater=None, route=None):
    self.updater = updater or PriceUpdater()
    if route is None:
      try:
        route = Route.load()
      except (OSError, ValueError, KeyError, TypeError) as e:
        cloudlog.error("charger_prices: route file unusable (%s): NO price-drop banner, prices still shown", e)
    self.route = route
    self.gate = BannerGate()
    self._merged_for = None
    self._extra, self._by_id, self._on_route = [], {}, []
    self._kw = {}             # site id -> max stall kW of its DB rows; absent = unknown ("? kW")
    self._since = None        # wall time from which a clock price change may raise the just-dropped box
    self._route_state = None
    self._clock_logged = False

  def set_enabled(self, on):
    (self.updater.enabled.set if on else self.updater.enabled.clear)()
    if not on:
      self.gate.banner = None

  def chargers(self, ev):
    """ev (the DB list) plus the priced sites that have no DB entry; re-merged when either changes."""
    ver, sites, *_ = self.updater.snapshot()
    if self._merged_for != (ver, id(ev)):
      self._merged_for = (ver, id(ev))
      self._extra, self._by_id, unmatched, pos = merge(ev, sites)
      self._kw = {}
      for c in ev:
        if c.get("price_id") and c.get("kw"):
          self._kw[c["price_id"]] = max(self._kw.get(c["price_id"], 0), c["kw"])
      self._on_route = []
      if self.route is not None:
        for s in sites:
          m, off, _ = self.route.project(*pos[s["id"]])
          if off <= SITE_MAX_OFF_M:
            self._on_route.append((s, m))
      cloudlog.info("charger_prices: %d priced sites, %d on the route, %d without a DB entry (file coords): %s",
                    len(sites), len(self._on_route), len(unmatched), unmatched)
    return ev + self._extra

  def clock_ok(self, valid):
    if not valid and not self._clock_logged:
      cloudlog.error("charger_prices: wall clock not valid yet: no prices and no banner until it is")
    self._clock_logged = not valid
    return valid

  def line_fields(self, poi, wall, clock_ok):
    site = self._by_id.get(poi.get("price_id"))
    if site is None:
      return {}
    if not clock_ok:
      return {"price_unknown": "no clock"}  # the line says why the price is missing
    out = line_price(site, wall)
    if poi.get("approx"):
      out["approx"] = True
    return out

  def banner(self, lat, lon, brg, speed_ms, mono, wall, clock_ok):
    offer = None
    if self._since is None and clock_ok and self._on_route:
      self._since = wall      # a price change before this (before boot, clock or prices) never raises a box
      cloudlog.info("charger_prices: clock and prices valid at %.0f: price changes after this can raise a box", wall)
    if self.gate.speed_ok(speed_ms) and clock_ok and self.route is not None and lat is not None:
      m, off, seg_brg = self.route.project(lat, lon)
      direction = travel_dir(seg_brg, brg) if off <= ROUTE_MAX_OFF_M else None
      state = "off" if off > ROUTE_MAX_OFF_M else ("on" if direction else "on-no-direction")
      if state != self._route_state:
        cloudlog.info("charger_prices: route state %s -> %s (offset %.0f m): banner only when 'on'",
                      self._route_state, state, off)
        self._route_state = state
      if direction:
        # the just-dropped box first (it is time-critical), then the early prediction; skip one already shown
        since = wall if self._since is None else self._since
        offers = (change_offer(self._on_route, m, direction, speed_ms, wall, since),
                  best_offer(self._on_route, m, direction, speed_ms, wall, skip=lambda o: self.gate.done(o, wall)))
        offer = next((o for o in offers if o is not None and not self.gate.done(o, wall)), None)
        if offer is not None:
          for x in (offer, *offer["rows"]):
            x["kw"] = self._kw.get(x["id"])
    return self.gate.update(offer, mono, wall)

  def status(self, wall, clock_ok=True):
    if clock_ok:
      self.updater.restamp(wall)
    _, _, src, fetched_at, err = self.updater.snapshot()
    st = {"src": "+".join(sorted(set(src.values())))}
    if fetched_at is not None:
      st["age_h"] = round(max(0.0, wall - fetched_at) / 3600.0, 1)
    if err:
      st["err"] = err
    return st
