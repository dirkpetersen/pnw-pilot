#!/usr/bin/env python3
"""
location2pnw: pnw_location_services — the "HAPPENING AHEAD" daemon (display-only, panda-safe).

Merges three "what's ahead on the highway" sources into one overlay payload:
  • police  — live Waze proxy (NETWORK, isolated thread)
  • rest    — static rest/service areas (local JSON)
  • EV fast — static DC-fast chargers within 1 mile of the highway (local GeoJSON)

HARD RULE (LOCATION_SERVICES_DESIGN.md §2): the network (police) path is isolated in its own thread, so
a hung/403'd/slow Waze poll can NEVER stall or blank the always-on static rest/EV lines. The main loop
does cheap local geometry every tick; the police thread only refreshes a *cache* of raw alerts.

Runs as a NON_ESSENTIAL PythonProcess (always_run) — never on the control/safety path, never blocks
engagement. Reads GPS/path/road from /dev/shm mem params (the mapd_configd bridge); writes a single
`LocationServices` JSON mem param for the lower-left UI overlay. Gated by `DisableLocationServices`
(toggles-invert2pnw: opt-out, default OFF = enabled) and, for the lookups, `roadContext == freeway`.

Police source (wazeproxy2pnw): by DEFAULT the device polls our KEYLESS caching edge proxy — no
API key ever ships to (or needs configuring on) a device; the one shared RapidAPI key lives only in
the proxy (comma-connect/WAZE-API.md). The legacy per-device direct RapidAPI mode still works: a
/data/pnw/location/police_proxy.json override file supplying key+url forces direct (existing installs
unchanged); {"source": "proxy"} forces proxy. A failed poll shows "—", never a false "Clear".
"""
import json
import math
import os
import stat
import time
import threading
import urllib.request
import urllib.parse
import urllib.error
from datetime import UTC, datetime

import openpilot.cereal.messaging as messaging

from opendbc.car.structs import car
from openpilot.common import pnw_log_archive
from openpilot.common.params import Params
from openpilot.common.realtime import Ratekeeper, set_core_affinity
from openpilot.common.swaglog import cloudlog
from openpilot.common.time_helpers import wall_time_valid
from openpilot.system.location_services import geo
from openpilot.system.location_services.charger_prices import ChargerPriceService

# POI data is bundled IN the distribution next to this daemon (small enough to vendor). The daemon
# reloads on file-mtime, so editing these on-device still works for quick testing.
_DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data")
EV_FILE = os.path.join(_DATA, "chargers", "ev_dc_fast.geojson")        # DC-fast: small (~800 KB), bundled
REST_DIR = os.path.join(_DATA, "rest_areas")
# The police proxy key is a runtime secret -> stays in persistent /data, NOT the repo.
PROXY_CFG = "/data/pnw/location/police_proxy.json"

# Slow Level-2 chargers (3 MB) are DELIBERATELY NOT in the deploy branch (they bloated every deploy). The
# file lives alone on the `l2-charger-data` branch and is DOWNLOADED ON DEMAND the first time the user
# enables EvIncludeLevel2 ("Display slow Level 2 chargers"), cached to /data, then read from there. Same
# pattern as mapd's OSM pull. Display-only -> a slow/failed download just means L2 isn't shown yet.
EV_OTHER_CACHE = "/data/pnw/location/ev_other_chargers.geojson"        # downloaded cache (NOT in the repo)
EV_OTHER_URL = "https://raw.githubusercontent.com/dirkpetersen/pnw-pilot/l2-charger-data/ev_other_chargers.geojson"
EV_OTHER_TIMEOUT_S = 120
EV_OTHER_RETRY_S = 300                                                 # min gap between download attempts (no spam on failure)

# wazeproxy2pnw: the DEFAULT police source is now our keyless caching edge proxy (WAZE-API.md in
# comma-connect). It holds the ONE shared RapidAPI key server-side and dedups the whole fleet onto one
# upstream Waze call per ~5.5 km cell per TTL window — no per-device key, nothing to configure. The
# legacy per-device direct RapidAPI mode is kept as an override: a PROXY_CFG file that supplies
# key+url forces direct (existing installs keep working unchanged); {"source": "proxy"} in the file
# forces proxy even when a key is present. With neither a proxy_url nor a key, polling stays
# 'nodata' (no false alerts).
DEFAULT_PROXY = {
  "source": "",                                     # "" = auto (key -> direct, else proxy) | "proxy" | "direct"
  "proxy_url": "https://jh69za4byd.execute-api.us-west-2.amazonaws.com/alerts",  # keyless AWS proxy
  "proxy_auth": "",                                 # rotatable x-pnw-auth gate value (guards OUR quota shield,
                                                    # not the RapidAPI key; fine to ship in-distribution)
  "url": "https://api.openwebninja.com/waze/alerts-and-jams",  # direct OpenWebNinja upstream, used only
                                                    # with a user-supplied key. NO budget/per-device
                                                    # tracking in direct mode -- that lives only in the
                                                    # AWS proxy; a direct-key user owns their own spend.
  "key": "",                                        # NOT shipped — supplied by the PROXY_CFG override file
}
POLICE_PROXY_MAX_AGE_S = 30 * 60                    # ignore a proxy body older than this -> empty (never stale alerts)

TICK_HZ = 1.0
EV_MAX_PERP_M = 1.0 * geo.M_PER_MILE      # chargers within 1 mi of the highway (driver rule, reaffirmed
                                          # 2026-06-28: a Renton charger 12 mi off-corridor leaked in at 3 mi).
EV_MAX_DIST_M = 6.0 * geo.M_PER_MILE      # cap EV ahead-range shorter than rest/police (15 mi): beyond the
                                          # short mapd path the "ahead" perp is measured off the extrapolated
                                          # HEADING LINE (not the real curvy road), so far off-corridor POIs
                                          # (Renton) leak through the 1-mi filter. A ~6 mi cap keeps the 1-mi
                                          # corridor meaningful. Trade-off: very-far on-corridor chargers
                                          # preview later (still appear by 6 mi, and on surface within 3 mi).
EV_FAST_SUPPRESS_L2_MI = 5.0                # driver rule 2026-07-09 (refined): a slow L2 charger is NEVER
                                           # shown if any DC-fast charger exists within this radius OF THE
                                           # SLOW CHARGER ITSELF ("why stop at the L2 when a fast one is just
                                           # up the road from it"). Static dataset property -> computed once
                                           # at load (bucketed), not per tick. Detour rule below unchanged.
EV_FAST_DETOUR_MI = 3.0                     # prefer a DC-fast charger over a CLOSER slow L2 unless the fast
                                           # one is MORE than this many mi FURTHER than the slow one (driver
                                           # rule 2026-06-28): only show the slow charger if the fast is >3 mi
                                           # further than it; otherwise the fast (quality) wins.
EV_NEARFIELD_MI = 2.5                       # ev2pnw 2026-07-09: freeway near-field bypass — a charger this
                                           # close (straight-line, not yet passed) shows regardless of the
                                           # ahead-cone (heading-line perp fails on curves right when you
                                           # are closest). Rochester SC incident.
SURFACE_RANGE_MI = 3.0                      # OFF-freeway: show nearest EV/rest within this straight-line radius (any direction)
POI_HOLD_S = 8.0                            # debounce: keep showing a POI for this long after the ahead-cone
                                            # momentarily drops it (curvy roads swing it in/out) — anti-flicker
POI_RECEDE_MI = 0.3                         # ...but if a held POI gets this much farther than its closest
                                            # approach, we've PASSED it -> drop immediately (distance-trend,
                                            # not bearing, so a sweeping curve doesn't false-drop a still-ahead POI)
# --- Tesla EV alternation + charger drop-when-receding (driver req 2026-07-01) --------------------
EV_ALT_S = 4.0                              # Tesla only: alternate the EV line Supercharger<->other every this many s
EV_RECEDE_MI = 1.0                          # drop a charger once you're >this far PAST your closest approach to it
                                           #   (left it behind) -> show the next-nearest; re-eligible if you re-approach
EV_TRACK_MI = 8.0                          # only recede-track chargers within this straight-line range (small state)
# location2pnw FIX: rest areas ALSO need a perpendicular filter. The design assumed the rest data was
# pre-scoped to the road being driven, but a rest area from another corridor (e.g. an I-5 entry while on
# I-90) projects "ahead" onto the path with a bogus along-track distance. Reject anything far off-road
# (the gatherer scoped rest areas within ~2 km of the mainline, so 1.5 mi comfortably keeps the real ones).
REST_MAX_PERP_M = 1.5 * geo.M_PER_MILE
DISPLAY_MAX_DIST_M = 15.0 * geo.M_PER_MILE   # all three (police/EV/rest) show a POI starting ~15 mi ahead (driver request)
DISPLAY_MAX_MI = DISPLAY_MAX_DIST_M / geo.M_PER_MILE   # same bound in miles, for straight-line (live_mi) comparisons
# restfar2pnw (owner 2026-10-01): REST AREAS ONLY (not police/EV) reach this far ahead along a TAGGED corridor
# (mapd WayRef matches a rest file), so "the NEXT rest area, even 50 mi away" shows. Must stay >= 50 (the owner's
# minimum; asserted in tests). Anywhere the corridor path cannot answer (no WayRef, no heading, untagged road) the
# old DISPLAY_MAX_MI (15 mi) geometry applies unchanged.
REST_MAX_AHEAD_MI = 50.0
POLICE_POLL_S = 60.0                       # ≤ 1/min (decision §7 / POLICE_WARNING_DESIGN §7)
POLICE_BBOX_DEG = 0.30                     # axis-aligned box (~±20 mi) around current GPS
# POLICE freshness (driver decision 2026-07-09, supersedes the 20-min fresher-only rule of 2026-07-01):
# ALIGN WITH THE WAZE APP — show a report for as long as Waze's own feed still returns it (Waze expires
# reports server-side; when it drops from the pull, we drop it). The AGE is surfaced instead of filtered:
# age_min rides in the payload and the UI renders "(NN min)" so the driver can judge staleness themselves.
POLICE_RECEDE_MI = 0.3                     # once we've receded this far past closest approach to a police report
                                           # we've PASSED it -> clear it (driver req 2026-07-06: "distance
                                           # increasing = moving away -> give it a clear"). Matches POI_RECEDE_MI.
POLICE_TIMEOUT_S = 20
POLICE_MAX_BACKOFF_S = 15 * 60
# policebackoff2pnw (2026-08-31): a cellular device on the move drops the odd poll for reasons that
# have nothing to do with the service being down -- a tunnel, a handover, a moment of no signal. The
# old rule doubled the interval on EVERY such blip, so three unlucky minutes of LTE could push the
# police feed from 1/min out to 8 min while the driver was on exactly the highway the feature exists
# for. Transient failures now have to happen CONSECUTIVELY before the interval grows; any success
# resets the streak. Policy denials (402/429) are NOT transient and still jump to max on the first.
POLICE_TRANSIENT_FAILS_BEFORE_BACKOFF = 3   # retry at the normal cadence for this many in a row first
# wazespeedgate2pnw: cost control — the Waze proxy poll is a PAID upstream call, so only run it while
# actually driving the highway. Hysteresis (arm at POLICE_GATE_MPH, disarm 2 mph below) avoids flapping
# right around a single threshold speed. Supersedes the earlier parked-gate approach (policeparkgate2pnw).
POLICE_GATE_MPH = 45                                       # arm the police poll at/above this speed --
                                                          # single tuning knob
POLICE_MIN_SPEED_MS = POLICE_GATE_MPH * 0.44704           # arm threshold (m/s)
POLICE_RESUME_SPEED_MS = (POLICE_GATE_MPH - 2) * 0.44704  # disarm 2 mph below (hysteresis, avoids flapping)
POLICE_SPEED_MAX_AGE_S = 10.0  # reject a LastGPSPositionPnw speed older than this (GPS dropout -> fail-closed)
# policemiss2pnw: while the gate is OFF, re-check it this often instead of once per POLICE_POLL_S. The gate
# check is a local mem-param read; only an ARMED check makes a network call. Measured 2026-09-07..13: 52
# highway entries (>=60 s below 45 mph, then above), first poll p50 38 s / p90 112 s after crossing. Polls
# stay >= POLICE_POLL_S apart by construction: every poll is followed by a wait of `backoff` >= POLICE_POLL_S,
# and the gated branch never polls.
POLICE_GATE_RECHECK_S = 5.0
# policenear2pnw (2026-08-18, driver report): with a real sighting <1 mi ahead AND another ~6 mi out,
# the overlay ALTERNATED between them. Cause: selection ranks by geo.nearest_ahead's along-track
# distance (projected onto the mapd path) while the driver sees live_mi (straight-line). Near an
# interchange the close report can project onto a far arm of the polyline, or fall outside the 60°
# cone for one tick, handing the pick to the distant report -- then flip back the next tick. The
# fix is the driver's own rule: once anything is inside POLICE_NEAR_MI, that set is the ONLY
# candidate set and the closest of it wins, by plain straight-line distance (which is stable at
# short range, unlike the path projection). A far report cannot interrupt a near one.
POLICE_NEAR_MI = 1.0
# policeretain2pnw (2026-09-04, driver report + forensics): a police report the driver's own Waze app
# was still showing at 0.1 mi was NOT in our overlay. The forensics log settled why, and it is not a
# filter bug -- every report that tick was verdict "kept" and the nearest was 6.6 mi. The report HAD
# been in our feed, first seen 24 mi out, and it AGED OUT of the aggregator before we arrived:
#   report A  first seen 19:35:54 @ 24.2 mi age 14m   last seen 19:51:12 @ 12.6 mi age 29m
#   report B  first seen 19:35:54 @ 24.1 mi age 21m   last seen 19:44:35 @ 19.6 mi age 29m
#   ...we then drove within 0.12 mi and 0.02 mi of them at ~20:04.
# Across 208 reports watched from young, 30% make their FINAL appearance in the 25-35 min band and
# only 4% survive past 40 min. At 60 mph a report 24 mi ahead takes ~24 min to reach -- comparable to
# its entire lifetime in the feed -- so the further ahead a report is when first seen, the more likely
# it expires before you get there. Waze itself does not have this problem because passing drivers keep
# re-confirming the sighting; our snapshot-only view simply loses it.
# Fix: once seen, KEEP a report locally until recede retires it (we physically drove past) or this TTL
# expires. A retained report is forced to the `unconfirmed` tier, which already means "displayed in
# amber, never allowed to command a slowdown" -- so the worst case is an amber banner for police that
# has moved on, and a retained report can never brake the car.
POLICE_RETAIN_S = 45 * 60          # drop a vanished report this long after its last feed appearance
POLICE_RETAIN_MAX = 200            # bound the cache; evict least-recently-seen first
# policetier2pnw (2026-08-18): grade each report "confirmed" vs "unconfirmed" instead of dropping old
# ones (driver: "I still do want to see it" when nothing fresher is in range). Waze does not publish a
# report lifetime -- their Help says only "reports appear on the map for a certain amount of time and
# this time changes according to the number of Wazers who react", and a Waze Team Admin stated
# "duration for any report depends on number of upvotes and 'Not there's -- the more upvoted the
# report is, the more time it lasts on the map". So we MODEL that rule with the same input the app
# uses (num_thumbs_up, carried through the proxy as `thumbs`):
#     effective_life_min = BASE + BONUS * thumbs
# BASE 10 min comes from the police baseline Waze users consistently report (the standing Suggestion
# Box request is literally "lengthen the duration of the police reports from 10 min"). A report inside
# its effective life is one the driver's own Waze app is likely still showing -> full alert. Past it,
# it is API-only -> still displayed (never dropped), but visually distinct and NOT allowed to command
# a slowdown (driver directive: "slow down only for the ones that show up on Waze").
POLICE_TIER_PATH = "/data/pnw/police_tiers.json"
POLICE_TIER_BASE_MIN = 10.0
POLICE_TIER_BONUS_MIN = 10.0
_POLICE_TIER_CLAMP = (0.0, 720.0)      # a typo in the on-road file must not make everything confirmed
_POLICE_TIER_MIN_BASE_MIN = 1.0        # ...nor everything UNCONFIRMED: base_min 0 would strip the
                                       # slowdown from every report, so the floor is the suppressive
                                       # direction's guard. bonus_min 0 is legitimate (age-only mode).
_POLICE_TIER_MAX_THUMBS = 20           # bound a garbage/huge upvote count before it scales BONUS
_POLICE_TIER_RELOAD_S = 10.0
_POLICE_TIER_MAX_B = 64 * 1024
POLICE_NEAR_CONE_DEG = 90.0   # ...still only forward-hemisphere: selection must not resurrect a
                              # report we are driving AWAY from before recede-tracking retires it.
# policenear2-2pnw (Fable review 2026-09-08): hysteresis on that hemisphere, for the report ALREADY
# being shown. A hard 90-deg edge makes a report sitting abeam toggle in and out every couple of
# seconds. MEASURED by replaying the new rule at 1 Hz against this drive's GPS (the police forensics
# log is change-triggered on `chosen`, so it structurally CANNOT show flicker of a rule that was not
# running -- my own replay could not have caught this):
#     strict 90 deg      : 37 pick changes, 11 flip-backs within 30 s, 9 displays under 5 s, median 20 s
#     with this 15-deg hold: 16 pick changes,  0 flip-backs,            0 short displays,   median 137 s
# Worst case seen: report 9caec1d4 (5.4 mi, rel 86-89.5 deg) toggling against a3dde329 (7.2 mi, 74 deg)
# every 2-3 s -- "Police 5.4 mi" / "Police 7.2 mi" four to five times in ten seconds.
# recede-tracking does NOT bound this, which is where I was wrong: it retires reports you drive PAST,
# and a report abeam on a parallel road never satisfies "receded past closest approach" while the road
# runs alongside it (9caec1d4 stayed `kept` for the whole window and only retired 26 mi later).
# Admission only -- RANKING is untouched, so a nearer report still wins immediately; this merely holds
# the outgoing one. Replay confirms 0 empties and 0 ticks where it picks farther than the strict rule.
POLICE_HOLD_CONE_EXTRA = 15.0   # the currently-shown report is admitted out to 90+15 = 105 deg


def _now_epoch() -> float:
  """Wall-clock epoch seconds — needed to age crowd reports against Waze's epoch-ms timestamps
  (time.monotonic is banned-for-good-reason for intervals but is NOT a wall clock; datetime is)."""
  return datetime.now(UTC).timestamp()


def _iso_to_epoch_ms(s):
  """Parse an OpenWebNinja UTC timestamp ('2026-08-13T14:49:09.000Z') to epoch MILLISECONDS -- what
  _age_min expects (Waze's own timestamps are epoch-ms). Tolerates fractional seconds / a trailing 'Z'
  or their absence; returns None on any parse failure (a bad ts -> skippable alert, never a crash)."""
  if not isinstance(s, str) or not s:                       # non-str (int/bool/null) -> None, don't .strip() it
    return None
  try:
    s = s.strip().replace("Z", "+00:00")
    dt = datetime.fromisoformat(s)
    if dt.tzinfo is None:
      dt = dt.replace(tzinfo=UTC)
    return int(dt.timestamp() * 1000)
  except (ValueError, TypeError):
    return None


def _is_supercharger(c):
  """A Tesla Supercharger row (NREL ev_network == 'Tesla' in ev_dc_fast.geojson)."""
  return "tesla" in (c.get("network") or "").lower()


_said: set[str] = set()


def _say_once(what: str) -> None:
  """Call it in an `except` block that carries on with a default: one log line per place and process, not per tick."""
  if what not in _said:
    _said.add(what)
    cloudlog.exception(f"location_services: {what} failed, going on without it (said once)")


def _read_is_tesla(params):
  """True if the current car is a Tesla (from CarParamsPersistent, same parse as ui_state.py). Any
  failure -> False (fall back to the normal fast/slow EV logic)."""
  try:
    b = params.get("CarParamsPersistent")
    if b:
      return messaging.log_from_bytes(b, car.CarParams).brand == "tesla"
  except Exception:
    _say_once("CarParamsPersistent read (car counts as not Tesla)")
  return False


class _RecedeFilter:
  """Drop-when-receding: once you've moved > recede_mi PAST your closest approach to a POI (you've left it
  behind), drop it so the NEXT-nearest shows instead; it's re-eligible if you approach it again. Only tracks
  POIs currently within track_mi so the min-distance table stays tiny. `keep()` returns the input list minus
  the receded POIs. Pure-ish (reads geo only)."""
  def __init__(self, recede_mi, track_mi):
    self.recede_mi = recede_mi
    self.track_mi = track_mi
    self.min_d = {}          # (rlat, rlon) -> closest-approach distance (mi) seen while in range

  def keep(self, items, lat, lon):
    if lat is None or lon is None:
      return items
    out, seen = [], set()
    for it in items:
      try:
        d = geo.haversine_m(lat, lon, float(it["lat"]), float(it["lon"])) / geo.M_PER_MILE
      except (KeyError, TypeError, ValueError):
        out.append(it)                       # can't measure -> never drop
        continue
      if d > self.track_mi:
        out.append(it)                       # too far to track -> pass through (not receding)
        continue
      k = (round(float(it["lat"]), 4), round(float(it["lon"]), 4))
      seen.add(k)
      m = min(self.min_d.get(k, d), d)
      self.min_d[k] = m
      if d <= m + self.recede_mi:            # not yet >recede_mi past closest -> keep; else drop (left behind)
        out.append(it)
    for k in list(self.min_d):               # forget POIs that left tracking range (re-eligible if re-approached)
      if k not in seen:
        del self.min_d[k]
    return out


# ----------------------------- static sources (no network) ------------------------------------------
class StaticData:
  """Loads the EV-DC-fast + rest-area files once, and reloads on a file-mtime change. Pure-local."""
  def __init__(self):
    self.ev: list = []
    self.rest: list = []
    self._ev_sig = None
    self._rest_sig = ()
    self.reload(False)

  def _mtime(self, path):
    try:
      return os.path.getmtime(path)
    except OSError:
      return 0.0

  def _load_ev(self, path, fast, del_on_error=False):
    """Load a charger geojson (FeatureCollection; coordinates=[lon,lat]) -> POI dicts tagged `fast`
    (True=DC-fast, False=slow L1/L2). town comes from the NREL `city` property. del_on_error: for the
    downloaded L2 cache, unlink a corrupt/truncated file so it gets re-downloaded (don't strand it)."""
    out = []
    try:
      with open(path) as f:
        gj = json.load(f)
    except OSError:
      return out
    except ValueError:                                     # corrupt/truncated JSON (e.g. half-written cache)
      if del_on_error:
        try:
          os.remove(path)
        except OSError:
          pass
      return out
    if not isinstance(gj, dict):                            # an array/garbage root would AttributeError below
      return out
    for feat in gj.get("features", []):
      try:
        lon, lat = feat["geometry"]["coordinates"][:2]
        p = feat.get("properties") or {}                   # properties may be null in external GIS data
        out.append({"lat": float(lat), "lon": float(lon), "network": p.get("ev_network") or "", "afdc_id": p.get("id"),
                    "kw": p.get("ev_max_power_kw"), "town": p.get("city") or "", "fast": fast})
      except (KeyError, TypeError, ValueError, IndexError, AttributeError):
        continue
    return out

  def reload(self, include_l2=False):
    # EV chargers: DC-fast always; slow L1/L2 (ev_other) only when opted in via EvIncludeLevel2. Reload on
    # a file-mtime change OR the include_l2 flag flipping.
    sig = (self._mtime(EV_FILE), self._mtime(EV_OTHER_CACHE) if include_l2 else 0.0, include_l2)
    if sig != self._ev_sig:
      self._ev_sig = sig
      ev = self._load_ev(EV_FILE, fast=True)
      if include_l2:                          # cache may not exist yet (download in flight) -> _load_ev returns []
        ev += self._load_ev(EV_OTHER_CACHE, fast=False, del_on_error=True)
      _annotate_near_fast(ev)                 # driver rule 2026-07-09: slow-with-fast-nearby -> suppressed
      self.ev = ev
      n_sup = sum(1 for c in ev if c.get("nearFast"))
      cloudlog.info("location_services: loaded %d chargers (include_l2=%s, %d L2 suppressed by nearby fast)",
                    len(ev), include_l2, n_sup)
    # rest areas: merge ALL *.json under REST_DIR, each a list of {name, lat, lon, ...}
    try:
      files = sorted(f for f in os.listdir(REST_DIR) if f.endswith(".json"))
    except OSError:
      files = []
    sig = tuple((f, self._mtime(os.path.join(REST_DIR, f))) for f in files)
    if sig != self._rest_sig:
      self._rest_sig = sig
      rest = []
      for f in files:
        # rest2pnw corridor tag (2026-07-09): the corridor lives only in the FILENAME (i5_rest_areas.json
        # -> refs {"I 5"}). Tag each item so selection can match the live mapd WayRef and skip the fragile
        # long-range heading-line geometry entirely (see _line_rest_corridor).
        refs = _REST_FILE_REFS.get(f.split("_rest_areas")[0], ())
        try:
          with open(os.path.join(REST_DIR, f)) as fh:
            items = json.load(fh)
          for it in (items if isinstance(items, list) else items.get("rest_areas", [])):
            try:
              rest.append({"lat": float(it["lat"]), "lon": float(it["lon"]),
                           "name": it.get("display") or it.get("name") or "Rest area",
                           "dir": it.get("dir") or "",
                           "refs": refs,
                           "town": it.get("town") or it.get("city") or ""})
            except (KeyError, TypeError, ValueError):
              continue
        except (OSError, ValueError):
          continue
      self.rest = rest
      cloudlog.info("location_services: loaded %d rest areas", len(rest))


# ----------------------------- police (network, isolated thread) ------------------------------------
class _ProxyUpstreamErr(Exception):
  """The edge proxy answered but reported an upstream Waze failure (its `error` tag, e.g.
  'upstream 429'). Carries the tag through to the UI err line instead of a generic 'bad resp'."""


class PoliceUpdater(threading.Thread):
  """Polls the Waze source ≤1/min in its OWN thread and caches raw POLICE alerts. Never does geometry
  (the main loop does that against fresh GPS). Defensive: any failure -> state 'nodata' + backoff."""
  def __init__(self):
    super().__init__(daemon=True)
    self._mem = Params("/dev/shm/params")     # mem store: LastGPSPositionPnw lives here
    self._params = Params()                   # persistent store: DisableLocationServices lives here (NOT mem!)
    self._lock = threading.Lock()
    self._alerts: list = []         # cached raw POLICE alerts (lat, lon, magvar, ts, uuid, street)
    self._state = "nodata"          # 'ok' (fresh poll, may be empty) | 'nodata' (no config/poll failed)
    self._retain = {}               # policeretain2pnw: uuid -> {"al":…, "seen":epoch} for reports
                                    #   that have left the feed but that we have not driven past yet
    self._err = ""                  # short last-error tag for the UI on non-ok (e.g. "daily limit", "HTTP 403", "no key")
    self._stop = threading.Event()
    self._speed_ok = False          # wazespeedgate2pnw: hysteresis state for the >=45mph poll gate (fail-closed)
    self._poll_state_logged = (None, None)   # policemiss2pnw: last logged (state, reason), change-only
    # wazespeedgate2pnw: stable per-device id sent to the proxy so IT can enforce a per-device daily
    # limit (750/day). Read ONCE at startup (not per-poll) -- HardwareSerial (the comma serial, e.g.
    # "eb1f2f7") first, DongleId as fallback, "noid" if neither is set.
    self._device_id = self._resolve_device_id(self._params.get)

  @staticmethod
  def _resolve_device_id(get_fn) -> str:
    """Pure id-resolution: HardwareSerial -> DongleId -> "noid", bytes decoded, whitespace-stripped,
    empty-after-strip also falls back to "noid". `get_fn` is a callable(key) -> value|None (normally
    Params().get); isolated as a static method so it's testable without a real Params store."""
    sid = get_fn("HardwareSerial") or get_fn("DongleId") or "noid"
    if isinstance(sid, bytes):
      sid = sid.decode("utf-8", "replace")
    return str(sid).strip() or "noid"

  def snapshot(self):
    with self._lock:
      return list(self._alerts), self._state, self._err

  def armed(self) -> bool:
    """policemiss2pnw: the speed gate's current verdict -- True while we are polling at highway speed."""
    return self._speed_ok

  def _hold(self, err):
    """policemiss2pnw: we are NOT polling (speed gate off) or the poll FAILED -- keep publishing what we
    already fetched instead of blanking the line. Measured 2026-09-07..13: 57 min on freeway-class roads
    below 43 mph (traffic) and every failed/backed-off poll blanked reports the device already held.
    Everything held is published `retained` -> unconfirmed tier (amber), no `cap`, so a report we are not
    re-verifying can display but can never command a slowdown. State "held", never "ok": an empty hold
    must not read as a false "Clear" (_line_police)."""
    held, self._retain = merge_retained_police(self._retain, [], _now_epoch())
    with self._lock:
      self._alerts, self._state, self._err = held, "held", err

  def _log_poll_state(self, state, reason, **kw):
    """Rule 2: every change of poll state (polling / gated / failing) is logged ONCE, with its reason.
    The gate used to switch polling off with no log line at all, so a week of gate-off minutes could only
    be reconstructed from the proxy's Lambda logs and the qlogs."""
    key = (state, reason)
    if key != self._poll_state_logged:
      cloudlog.event("location_services_police_poll_state", state=state, reason=reason,
                     prev_state=self._poll_state_logged[0], prev_reason=self._poll_state_logged[1], **kw)
      self._poll_state_logged = key

  def stop(self):
    self._stop.set()

  def _load_cfg(self):
    # Merge the override file (persistent /data) ONTO the defaults so a partial file works: a legacy
    # {key,url} file yields direct mode, {"source":"proxy"} forces proxy, and no/invalid file leaves
    # the shipped keyless-proxy defaults intact.
    cfg = dict(DEFAULT_PROXY)
    try:
      with open(PROXY_CFG) as f:
        c = json.load(f)
      if isinstance(c, dict):
        cfg.update({k: v for k, v in c.items() if v is not None})
    except (OSError, ValueError):
      pass
    return cfg

  @staticmethod
  def _use_proxy(cfg) -> bool:
    """Source selection: explicit 'source' wins; otherwise the keyless proxy is PRIMARY whenever a
    proxy_url is configured (rollout phase 1, owner decision 2026-07-12) — a configured key then
    serves as the automatic fallback (see _fallback_allowed), and phase 2 is deleting the key.
    Pure + static for scenario tests."""
    src = str(cfg.get("source") or "").strip().lower()   # defensive: a non-string in the JSON must not throw
    if src == "proxy":
      return bool(cfg.get("proxy_url"))
    if src == "direct":
      return False
    return bool(cfg.get("proxy_url"))

  @staticmethod
  def _fallback_allowed(cfg) -> bool:
    """Direct-RapidAPI fallback after a failed proxy poll: only in auto mode (an explicit
    'source' pin means the operator chose exactly one path) and only with a key to fall back on."""
    return not str(cfg.get("source") or "").strip().lower() and bool(cfg.get("key"))

  def _cur_gps(self):
    try:
      pos = self._mem.get("LastGPSPositionPnw", return_default=True)
      if isinstance(pos, (bytes, str)):
        pos = json.loads(pos)
      return float(pos["latitude"]), float(pos["longitude"])
    except (KeyError, TypeError, ValueError):
      return None

  @staticmethod
  def _speed_gate(speed_ms, prev_ok):
    """Hysteresis gate on GPS speed for the paid Waze poll: >=45mph -> True (arm); <43mph -> False
    (disarm); in the 43-45mph band -> keep prev_ok (avoids flapping right at one threshold). Unknown
    speed (None) -> False, fail-closed (never poll on missing data). Pure/static for unit tests."""
    if speed_ms is None:
      return False
    if speed_ms >= POLICE_MIN_SPEED_MS:
      return True
    if speed_ms < POLICE_RESUME_SPEED_MS:
      return False
    return prev_ok

  def _cur_speed(self):
    """GPS speed (m/s) from the mapd_configd LastGPSPositionPnw bridge, mirroring _cur_gps's JSON-parse
    pattern. HARD RULE: this daemon does NOT subscribe to carState via msgq (2026-07-13 commIssue
    cascade lesson) -- speed comes from this mem param only. Missing/unparseable "speed" -> None
    (fail-closed: _speed_gate then disarms polling rather than guessing)."""
    try:
      pos = self._mem.get("LastGPSPositionPnw", return_default=True)
      if isinstance(pos, (bytes, str)):
        pos = json.loads(pos)
      # LastGPSPositionPnw unset -> self._mem.get returns None (not bytes/str, so the json.loads above is
      # skipped and pos stays None); a bad blob can also json.loads() to a non-dict (e.g. a bare string
      # or a list). Guard BEFORE pos.get("ts") -- an AttributeError there used to escape the except
      # tuple below and abort the whole police-thread poll cycle every tick GPS was missing.
      if not isinstance(pos, dict):
        return None
      # freshness guard: mapd_configd stops rewriting LastGPSPositionPnw when GPS dies, so a stale blob
      # would keep a >=45mph reading armed. Reject speed older than POLICE_SPEED_MAX_AGE_S -> None
      # (fail-closed). "ts" is time.monotonic() (system-wide clock, comparable across processes);
      # tolerate its absence (pre-bridge blob) rather than reject on it.
      ts = pos.get("ts")
      if ts is not None and (time.monotonic() - float(ts)) > POLICE_SPEED_MAX_AGE_S:
        return None
      return float(pos["speed"])
    except (KeyError, TypeError, ValueError, AttributeError):
      return None

  def _poll(self, cfg, lat, lon):
    # Direct OpenWebNinja (a user managing their OWN key via police_proxy.json {"source":"direct",
    # "key":"ak_..."}). Same transform as the AWS proxy (data.alerts, magvar=None, ISO->epoch-ms), so
    # snapshot()/_line_police()/the UI are untouched. NOTE: direct mode has NO budget / per-device
    # tracking -- that exists only in the AWS proxy; a direct-key user owns their own OpenWebNinja spend.
    q = urllib.parse.urlencode({"bottom_left": f"{lat - POLICE_BBOX_DEG},{lon - POLICE_BBOX_DEG}",
                                "top_right": f"{lat + POLICE_BBOX_DEG},{lon + POLICE_BBOX_DEG}",
                                "alert_types": "POLICE", "max_jams": 0, "max_alerts": 20})
    req = urllib.request.Request(f"{cfg['url']}?{q}", headers={"x-api-key": cfg["key"]})
    with urllib.request.urlopen(req, timeout=POLICE_TIMEOUT_S) as resp:
      raw = resp.read()
    data = json.loads(raw)                                  # defensive: HTML-error-200 -> ValueError below
    alerts = (data.get("data") or {}).get("alerts", []) if isinstance(data, dict) else []  # data:null -> {}
    if not isinstance(alerts, list):
      raise ValueError("unexpected alerts payload")
    out = []
    for a in alerts:
      if not isinstance(a, dict) or a.get("type") != "POLICE":
        continue
      try:
        out.append({"lat": float(a["latitude"]), "lon": float(a["longitude"]),
                    "magvar": None, "ts": _iso_to_epoch_ms(a.get("publish_datetime_utc")),
                    "uuid": a.get("alert_id"), "street": a.get("street") or "",
                    "town": a.get("city") or "", "thumbs": a.get("num_thumbs_up")})
      except (KeyError, TypeError, ValueError):
        continue
    return out

  def _poll_proxy(self, cfg, lat, lon):
    # wazeproxy2pnw: keyless GET of the caching edge proxy for the CURRENT position. Returns the
    # SAME raw-alert shape _poll() returns, so snapshot()/_line_police()/the UI are untouched.
    q = urllib.parse.urlencode({"lat": f"{lat:.4f}", "lon": f"{lon:.4f}"})
    headers = {"User-Agent": "pnw-location/1.0", "x-device-id": self._device_id}   # wazespeedgate2pnw:
    # per-device daily limit (750/day) enforced BY THE PROXY, keyed on this id -- proxy-path only,
    # never sent on the legacy direct RapidAPI path below.
    if cfg.get("proxy_auth"):
      headers["x-pnw-auth"] = cfg["proxy_auth"]
    req = urllib.request.Request(f"{cfg['proxy_url']}?{q}", headers=headers)
    with urllib.request.urlopen(req, timeout=POLICE_TIMEOUT_S) as resp:
      raw = resp.read()
    return self._parse_proxy_body(raw)

  @staticmethod
  def _parse_proxy_body(raw):
    """Pure transform of a proxy response body -> raw-alert list (static for scenario tests).
    Proxy `error` tag -> _ProxyUpstreamErr (surfaced on the UI err line, state 'nodata').
    Stale body (generated_at too old) ALSO raises -> 'nodata', never a false 'Clear' from
    stale-but-parseable data (Gemini review finding #1)."""
    data = json.loads(raw)                                  # defensive: HTML-error-200 -> ValueError below
    if not isinstance(data, dict):
      raise ValueError("unexpected proxy payload")
    if data.get("error"):
      raise _ProxyUpstreamErr(str(data["error"])[:24])
    try:
      age_s = _now_epoch() - float(data.get("generated_at") or 0)   # `or 0`: null must not TypeError
    except (TypeError, ValueError):
      age_s = float("inf")
    if age_s > POLICE_PROXY_MAX_AGE_S:
      raise _ProxyUpstreamErr("stale proxy")
    alerts = data.get("alerts", [])
    if not isinstance(alerts, list):
      raise ValueError("unexpected alerts payload")
    out = []
    for a in alerts:
      if not isinstance(a, dict):
        continue
      try:
        # `thumbs` MUST be carried here: this rebuild is the PRODUCTION path (the keyless proxy is the
        # default source; the direct-key path is legacy), so dropping it silently ran the whole tier
        # model at thumbs=0 -- a flat 10 min lifetime that demoted heavily-upvoted, genuinely live
        # reports to display-only. Absent key -> None -> "unknown", which _police_tier grades
        # CONFIRMED (see there); an explicit 0 from upstream means a real zero upvotes.
        out.append({"lat": float(a["lat"]), "lon": float(a["lon"]),
                    "magvar": a.get("magvar"), "ts": a.get("ts"),
                    "uuid": a.get("uuid"), "street": a.get("street") or "",
                    "town": a.get("town") or "", "thumbs": a.get("thumbs")})
      except (KeyError, TypeError, ValueError):
        continue
    return out

  def run(self):
    backoff = POLICE_POLL_S
    consec_fails = 0        # policebackoff2pnw: CONSECUTIVE transient failures (any success resets)
    while not self._stop.is_set():
      try:
        cfg = self._load_cfg()                             # re-read EVERY cycle (tiny file, 1/min) so a key
                                                           # rotation/fix in the override file takes effect
                                                           # without a daemon restart (was cached forever)
        enabled = False
        try:
          # toggles-invert2pnw: DisableLocationServices is opt-out (ON == disabled); enabled by default.
          enabled = not self._params.get_bool("DisableLocationServices")   # PERSISTENT store (was wrongly read
                                                                            # from mem -> always False -> never polled)
        except Exception:
          _say_once("DisableLocationServices read (police poll off)")
        use_proxy = self._use_proxy(cfg)                       # keyless edge proxy (default) vs legacy direct
        nosrc = not (use_proxy or cfg.get("key"))              # neither a proxy_url nor a key -> nodata, don't poll
        if nosrc or not enabled:
          with self._lock:
            self._alerts, self._state = [], "nodata"
            self._err = "no source" if (nosrc and enabled) else ""   # surface the actionable case; disabled = plain "-"
          self._log_poll_state("off", "no source" if enabled else "disabled")
          self._stop.wait(POLICE_POLL_S)
          continue
        # wazespeedgate2pnw: gate the paid upstream poll on highway speed (cost control) -- only poll
        # while actually driving >=45 mph, with hysteresis down to <43 mph before disarming. Speed is
        # read from the LastGPSPositionPnw mem param (never carState msgq -- HARD RULE above); an unknown
        # speed fails CLOSED (no poll). Supersedes the earlier parked-gate approach.
        cur_speed = self._cur_speed()
        self._speed_ok = self._speed_gate(cur_speed, self._speed_ok)
        if not self._speed_ok:
          # _cur_speed() returns None for BOTH "no GPS fix yet" and "stale fix"; reporting either as
          # "speed <45mph" told the driver they were too slow while they were doing 70 (observed after
          # a mid-drive reboot, 2026-08-18). Name the real cause -- they diagnose from this string.
          reason = _gate_reason(cur_speed)
          self._hold(reason)                                 # policemiss2pnw: was a wipe (alerts = [])
          self._log_poll_state("gated", reason)
          self._stop.wait(POLICE_GATE_RECHECK_S)             # policemiss2pnw: was POLICE_POLL_S
          continue
        gps = self._cur_gps()
        if gps is None:
          self._stop.wait(POLICE_POLL_S)
          continue
        try:
          src_used = "proxy" if use_proxy else "direct"
          if use_proxy:
            try:
              alerts = self._poll_proxy(cfg, gps[0], gps[1])
            except (urllib.error.URLError, urllib.error.HTTPError, ValueError, TimeoutError, OSError,
                    _ProxyUpstreamErr) as pe:
              # A proxy 402 (monthly budget) / 429 (per-device daily) is a POLICY DENIAL, not an
              # outage -- never fall back to direct RapidAPI (that would bypass the cost caps and hit
              # the retired key). Re-raise to the outer except for the reason display + max backoff.
              if isinstance(pe, urllib.error.HTTPError) and pe.code in (402, 429):
                raise
              if not self._fallback_allowed(cfg):
                raise
              # phase-1 resilience: the proxy (website) being down must not lose the police feed
              # while a direct key is still configured. Phase 2 removes the key -> proxy-only.
              cloudlog.warning("location_services: police proxy failed (%s: %s); falling back to direct",
                               type(pe).__name__, pe)
              alerts = self._poll(cfg, gps[0], gps[1])
              src_used = "direct-fallback"
          else:
            alerts = self._poll(cfg, gps[0], gps[1])
          # policeretain2pnw: publish the union of this poll and reports that have aged out of the
          # feed but that we have not yet driven past. Retained ones are forced to `unconfirmed`
          # downstream, so they can display but never command a slowdown.
          alerts, self._retain = merge_retained_police(self._retain, alerts, _now_epoch())
          with self._lock:
            self._alerts, self._state, self._err = alerts, "ok", ""
          cloudlog.info("location_services: police poll ok (%d alerts, %s)", len(alerts),
                        src_used)   # heartbeat for diagnosis
          self._log_poll_state("polling", "")
          backoff = POLICE_POLL_S                            # success -> reset backoff
          consec_fails = 0                                   # ...and the transient-failure streak
        except (urllib.error.URLError, urllib.error.HTTPError, ValueError, TimeoutError, OSError,
                _ProxyUpstreamErr) as e:
          # Surface the real cause on-screen. HTTPError carries the status code; HTTPError subclasses
          # URLError so it must be checked first. Non-200 status -> "HTTP <code>".
          if isinstance(e, _ProxyUpstreamErr):
            emsg = str(e)                                    # the proxy's upstream tag, e.g. "upstream 429"
          elif isinstance(e, urllib.error.HTTPError):
            # wazespeedgate2pnw: with OpenWebNinja PAYG the old upstream-quota-429 no longer occurs --
            # 429 now means OUR proxy's per-device daily cap (750/day, keyed on x-device-id above); 402
            # is the proxy's monthly $25 budget exhausted. Both are distinct from a per-window rate
            # limit and both jump straight to the max backoff below -- a capped device/month must not
            # keep re-polling every minute.
            if e.code == 429:
              emsg = "daily limit"
            elif e.code == 402:
              emsg = "budget exceeded"
            else:
              emsg = f"HTTP {e.code}"
          elif isinstance(e, TimeoutError) or isinstance(getattr(e, "reason", None), TimeoutError):
            emsg = "timeout"                                # urlopen timeouts can arrive wrapped in URLError.reason
          elif isinstance(e, ValueError):
            emsg = "bad resp"
          else:                                              # URLError / OSError -> connectivity
            emsg = "net err"
          # NEVER a false 'clear' on failure (decision #4): "held" publishes only what we already fetched,
          # as retained/amber, and an empty hold is nodata + this reason (policemiss2pnw; was a blank).
          self._hold(emsg)
          denial = isinstance(e, urllib.error.HTTPError) and e.code in (402, 429)
          backoff, consec_fails = next_police_backoff(backoff, consec_fails, denial,
                                                      link_failure=emsg in ("net err", "timeout"))
          # Logged AFTER the decision so the interval printed is the one actually about to be waited,
          # and the streak explains WHY (a "consecutive 1/3" at 60s is a blip being tolerated, a
          # "consecutive 5/3" at 480s is a real outage).
          cloudlog.warning("location_services: police poll failed (%s: %s); next poll in %ds (consecutive %d/%d)",
                           type(e).__name__, emsg, int(backoff), consec_fails,
                           POLICE_TRANSIENT_FAILS_BEFORE_BACKOFF)
          self._log_poll_state("failing", emsg, next_poll_s=int(backoff), consecutive=consec_fails)
      except Exception:
        cloudlog.exception("location_services: police thread loop error (continuing)")  # HARD RULE: never die silently
      self._stop.wait(backoff)


# ----------------------------- helpers --------------------------------------------------------------
def _read_mem(mem):
  """Read GPS (lat/lon/bearing), the path-ahead, road class + enabled flag from the mapd bridge."""
  lat = lon = brg = None
  try:
    pos = mem.get("LastGPSPositionPnw", return_default=True)
    if isinstance(pos, (bytes, str)):
      pos = json.loads(pos)
    lat, lon = float(pos["latitude"]), float(pos["longitude"])
    b = pos.get("bearing")
    brg = float(b) if b is not None else None    # missing heading stays None (geo declines to answer);
                                                 # never fabricate "due north" for the cone/behind-gate
  except (KeyError, TypeError, ValueError):
    pass
  try:
    path = mem.get("MapTargetVelocities", return_default=True) or []
  except Exception:
    _say_once("MapTargetVelocities read")
    path = []
  try:
    ctx = mem.get("RoadContext", return_default=True)
    ctx = ctx.decode() if isinstance(ctx, bytes) else (ctx or "")
  except Exception:
    _say_once("RoadContext read")
    ctx = ""
  try:
    wayref = mem.get("WayRef", return_default=True)
    wayref = wayref.decode() if isinstance(wayref, bytes) else (wayref or "")
  except Exception:
    _say_once("WayRef read")
    wayref = ""
  return lat, lon, brg, path, ctx, wayref


class RoadCtxHold:
  """mapsl2pnw: mapd_configd clears the bridged RoadContext to "" when mapd dies (so driver monitoring falls strict). mapd
  itself only ever publishes freeway/city/unknown, never "", so "" means cleared-or-never-set. Police keeps running with
  mapd dead (its position comes from LastGPSPositionPnw, not mapd), so "" must NOT read as "left the freeway" -- that would
  drop the police `cap` (banner + speedadjust slowdown): a missed police report. Keep the last non-empty verdict, in memory
  only; with no history "" stays "" (the existing default). One log line per transition."""
  def __init__(self):
    self.last = ""
    self.holding = False

  def update(self, ctx: str) -> str:
    if ctx != "":
      if self.holding:
        cloudlog.info(f"location_services: RoadContext is live again ({ctx!r}); no longer holding {self.last!r}")
        self.holding = False
      self.last = ctx
      return ctx
    if self.last != "" and not self.holding:
      cloudlog.warning(f"location_services: RoadContext cleared (mapd silent) -- holding the last verdict {self.last!r} " +
                       "so police keeps its freeway behaviour")
      self.holding = True
    return self.last


def next_police_backoff(cur_backoff: float, consec_fails: int, policy_denial: bool,
                        link_failure: bool = False) -> tuple[float, int]:
  """policebackoff2pnw: pure escalation rule -> (next_backoff_s, next_consecutive_failure_count).

  Pure/static so it can be unit-tested without a daemon, matching _speed_gate's pattern.

  `policy_denial` is a proxy 402 (monthly budget) / 429 (per-device daily cap). Those are NOT
  transient -- the cap is already spent and polling sooner cannot help -- so they go straight to the
  max interval and park the streak at the threshold, leaving a later success as the only way back to
  the fast cadence.

  Everything else is treated as possibly-transient: the first
  POLICE_TRANSIENT_FAILS_BEFORE_BACKOFF - 1 failures in a row keep the NORMAL poll interval, and
  only a streak at/over the threshold starts doubling. `max(cur_backoff, POLICE_POLL_S)` keeps the
  doubling anchored even if the caller was sitting at a sub-normal interval."""
  if policy_denial:
    return float(POLICE_MAX_BACKOFF_S), POLICE_TRANSIENT_FAILS_BEFORE_BACKOFF
  if link_failure:
    # policemiss2pnw: our own link failed ("net err" / "timeout": no HTTP response at all). Backing off
    # cannot protect the proxy or the budget from a request that, almost always, never reached AWS, and
    # it delays the first poll after the link returns. Measured 2026-09-13 PT: hotspot lost at 12:08:30,
    # LTE back 12:13:34, but the 4th consecutive "net err" had pushed the next poll to 12:17:30 -- 3.9 min
    # of highway at 59 mph with no fetch. A link failure therefore never STARTS an escalation (and does
    # not count toward the streak); an escalation already earned by failures that reached the proxy, or a
    # 402/429 park, is left exactly as it was. Worst case if a timed-out request did reach AWS: 1 call per
    # POLICE_POLL_S, the same rate as a healthy drive.
    if consec_fails < POLICE_TRANSIENT_FAILS_BEFORE_BACKOFF:
      return float(POLICE_POLL_S), consec_fails
    return float(max(cur_backoff, POLICE_POLL_S)), consec_fails
  consec = consec_fails + 1
  if consec < POLICE_TRANSIENT_FAILS_BEFORE_BACKOFF:
    return float(POLICE_POLL_S), consec
  return float(min(max(cur_backoff, POLICE_POLL_S) * 2, POLICE_MAX_BACKOFF_S)), consec


def _police_dir(alert, cur_bearing):
  """§5: direction hint ONLY when Waze gives a real reporter-heading (magvar); else 'none' (silent)."""
  mv = alert.get("magvar")
  if mv is None or cur_bearing is None:
    return "none"
  try:
    d = abs(geo.normalize180(float(mv) - cur_bearing))
  except (TypeError, ValueError):
    return "none"
  if d < 45.0:
    return "same"
  if d > 135.0:
    return "opp"
  return "none"


_police_tier_cache = {"t": -1e9, "base": POLICE_TIER_BASE_MIN, "bonus": POLICE_TIER_BONUS_MIN, "id": None}


def _gate_reason(cur_speed):
  """Why the police poll is gated off. _cur_speed() returns None for BOTH "no GPS fix yet" and "stale
  fix"; reporting either as "speed <45mph" told a driver doing 70 that they were too slow (observed
  after a mid-drive reboot, 2026-08-18). Kept as a function so it is testable against production code
  rather than a string rebuilt in a test."""
  return f"speed <{POLICE_GATE_MPH}mph" if cur_speed is not None else "no GPS speed"


def _police_tier_knobs():
  """(base_min, bonus_min) from POLICE_TIER_PATH, hot-reloadable on the road. Mirrors the
  lataccel/lanecenter tuning convention: lives OUTSIDE the git tree so an auto-update's `git clean`
  cannot delete it, re-stat'd at most every _POLICE_TIER_RELOAD_S, single os.stat gate so only a
  regular file within the size cap is ever opened, and NEVER raises -- any problem falls back to the
  in-source defaults."""
  now = time.monotonic()
  if now - _police_tier_cache["t"] < _POLICE_TIER_RELOAD_S:
    return _police_tier_cache["base"], _police_tier_cache["bonus"]
  _police_tier_cache["t"] = now
  base, bonus = POLICE_TIER_BASE_MIN, POLICE_TIER_BONUS_MIN
  try:
    st = os.stat(POLICE_TIER_PATH)
    if stat.S_ISREG(st.st_mode) and st.st_size <= _POLICE_TIER_MAX_B:
      ident = (st.st_mtime_ns, st.st_size)
      if ident == _police_tier_cache["id"]:
        return _police_tier_cache["base"], _police_tier_cache["bonus"]   # unchanged -> keep parsed
      with open(POLICE_TIER_PATH) as f:
        d = json.load(f)
      if isinstance(d, dict):
        _, hi = _POLICE_TIER_CLAMP
        for key, lo in (("base_min", _POLICE_TIER_MIN_BASE_MIN), ("bonus_min", 0.0)):
          v = d.get(key)
          # `bool` is an int subclass: without this, {"base_min": true} would set a 1-minute lifetime
          # and mark almost everything unconfirmed -- the suppressive direction, from one typo.
          if isinstance(v, bool) or not isinstance(v, (int, float)):
            continue
          if math.isfinite(v) and lo <= float(v) <= hi:
            if key == "base_min":
              base = float(v)
            else:
              bonus = float(v)
        _police_tier_cache["id"] = ident
  except Exception:
    _say_once("police_tiers.json read (default tiers used)")
    base, bonus = POLICE_TIER_BASE_MIN, POLICE_TIER_BONUS_MIN      # unreadable/malformed -> defaults
    _police_tier_cache["id"] = None
  _police_tier_cache["base"], _police_tier_cache["bonus"] = base, bonus
  return base, bonus


def merge_retained_police(cache, alerts, now, retain_s=POLICE_RETAIN_S, cap=POLICE_RETAIN_MAX):
  """(published_alerts, new_cache) -- union of this poll with reports we have seen before.

  `cache` maps uuid -> {"al": alert, "seen": epoch}. Reports still in `alerts` refresh their entry
  and are published as-is. Reports that have LEFT the feed are re-published from cache, flagged
  `retained` (which forces the unconfirmed tier, see _tier_of), until `retain_s` since their last
  real appearance. Recede-tracking retires them the moment we actually drive past.

  Ordering matters: live alerts come first, so any downstream nearest-first selection prefers a
  report the feed still vouches for over a retained one at the same distance.

  The cache deliberately SURVIVES gated/failed periods (speed gate below 45 mph, no GPS, disabled,
  poll error) -- those wipe `_alerts` but not `_retain`. So leaving the freeway for 20 min and
  coming back republishes what we still hold, which is the point: the driver has not passed those
  reports yet. `seen` keeps ticking through the gap, so nothing outlives `retain_s`, and recede's
  passed-set survives too, so anything we DID drive past stays suppressed.
  """
  new_cache = dict(cache)
  live_ids = set()
  for al in alerts:
    u = al.get("uuid")
    if not u:
      continue                                   # no identity -> cannot retain it; publish live only
    live_ids.add(u)
    fresh_al = dict(al)
    # Defence in depth, NOT load-bearing, and it only cleans the CACHED copy: `out` below starts as
    # list(alerts), so a proxy that echoed `retained` back at us would still publish it on the live
    # alert. That direction is fail-safe (it forces unconfirmed and suppresses the siren -- it can
    # never promote anything), which is why this is left as a cheap guard rather than a filter over
    # `out`. Mutation testing confirms removing this line breaks nothing today; it exists so a future
    # change that DOES alias the cache cannot carry a stale flag forward across polls.
    fresh_al.pop("retained", None)
    new_cache[u] = {"al": fresh_al, "seen": now}

  # policelastseen2pnw (2026-09-08, driver): stamp WHEN we last had feed evidence for each report, so
  # the UI can say "last seen N min ago" instead of "first reported N min ago". A live alert's evidence
  # is this poll (`now`); a retained one's is the last poll that carried it (`ent["seen"]`). Shallow
  # copies are safe here: _PoliceRecede._key() keys on uuid (or quantized lat/lon), never on identity.
  out = [dict(al, last_seen=now) for al in alerts]
  for u, ent in list(new_cache.items()):
    if u in live_ids:
      continue
    if now - ent.get("seen", 0.0) > retain_s:
      del new_cache[u]                           # expired locally -> stop carrying it
      continue
    held = dict(ent["al"])
    held["retained"] = True
    held["last_seen"] = ent.get("seen")
    out.append(held)

  if len(new_cache) > cap:                       # bound the cache: drop least-recently-seen first
    for u, _ in sorted(new_cache.items(), key=lambda kv: kv[1].get("seen", 0.0))[:len(new_cache) - cap]:
      del new_cache[u]
    out = [al for al in out if not al.get("retained") or al.get("uuid") in new_cache]
  return out, new_cache


def _tier_of(al, now, base, bonus):
  """Tier for one report, forcing `unconfirmed` on anything we are retaining locally.

  policeretain2pnw: a retained report left the aggregator feed, so by definition the driver's Waze
  app is no longer being told about it either -- it must never be treated as confirmed. This is the
  single safety property of the retention feature: `confirmed` is what licenses a slowdown, and a
  retained report must never reach that list. Age alone is NOT enough to guarantee it (effective
  life is BASE + BONUS*thumbs, so a 6-thumb report grades confirmed for 70 minutes), which is why
  this is an explicit override rather than a consequence.
  """
  if al.get("retained"):
    return "unconfirmed"
  return _police_tier(_age_min(al.get("ts"), now), al.get("thumbs"), base, bonus)


def _police_tier(age_min, thumbs, base_min=None, bonus_min=None):
  """"confirmed" while the report is inside the lifetime the Waze app itself would give it, else
  "unconfirmed".

  UNKNOWN inputs grade CONFIRMED, in BOTH directions -- absence of a timestamp is not evidence of
  staleness, and absence of an upvote count is not evidence of no upvotes. A warning system must fail
  toward warning, never toward silently downgrading a real report. This matters concretely: `thumbs`
  is None whenever the proxy body predates the field (an older Lambda, or a cached response up to
  POLICE_PROXY_MAX_AGE_S old), and treating that as "0 upvotes" would collapse every report to a flat
  BASE-minute lifetime and strip the slowdown from live sightings. Upstream sends an explicit 0 for a
  genuine zero, so None is unambiguously "not carried"."""
  if age_min is None or thumbs is None:
    return "confirmed"
  if base_min is None or bonus_min is None:
    base_min, bonus_min = _police_tier_knobs()
  try:
    n = int(thumbs)
  except (TypeError, ValueError):
    n = 0
  n = max(0, min(n, _POLICE_TIER_MAX_THUMBS))
  try:
    return "confirmed" if float(age_min) <= base_min + bonus_min * n else "unconfirmed"
  except (TypeError, ValueError):
    return "confirmed"


def _age_min(ts, now):
  """Crowd-report age in minutes from a Waze epoch-ms timestamp; None if no/unparseable timestamp."""
  if not ts:
    return None
  try:
    return max(0, int((now - float(ts) / 1000.0) / 60.0))
  except (TypeError, ValueError):
    return None


_COMPASS8 = ("N", "NE", "E", "SE", "S", "SW", "W", "NW")


def _compass8(bearing):
  """8-point compass label (N/NE/E/SE/S/SW/W/NW) for a 0-360 geographic bearing; "" if None. Absolute
  direction TO a point from here (e.g. the charger is "NW" of me), not relative to heading."""
  if bearing is None:
    return ""
  return _COMPASS8[int(bearing % 360.0 / 45.0 + 0.5) % 8]


class _PoliceRecede:
  """Track closest approach to each shown police report so a PASSED report clears immediately and the
  displayed distance counts down LIVE (driver req 2026-07-06).

  Why it's needed: police reports sit beyond the ~500 m mapd path, so `nearest_ahead` uses the 60-deg
  forward-cone fallback whose along-track distance (d*cos(angle)) PLATEAUS near the perpendicular offset
  instead of counting to zero — a report you're passing froze at ~1.2 mi until it fell >60 deg behind (or
  aged out at 20 min). Fix: display the LIVE straight-line distance (recomputed every tick from GPS, no
  Waze re-query), and mark a report PASSED once we've both (a) receded POLICE_RECEDE_MI past its closest
  approach AND (b) it's genuinely BEHIND us (bearing > 90 deg off the nose). The behind-gate is what makes
  it robust on a winding road: straight-line distance to a still-AHEAD report can briefly grow mid-curve,
  but such a report isn't behind us, so it isn't false-dropped (Gemini). `observe()` runs for EVERY fresh
  report each tick (not just the shown one) so a report is marked passed even while a nearer one is on
  screen — otherwise it could reappear when a later curve swings it back into the ahead cone."""
  BEHIND_DEG = 90.0                                        # bearing-to-report vs heading beyond this = behind us
  def __init__(self, recede_mi):
    self.recede_mi = recede_mi
    self.min_d = {}       # key -> min straight-line miles seen while approaching
    self.passed = set()   # keys we've driven past -> suppressed (don't resurrect a report we passed)
    # policenear2-2pnw: uuid last selected, PER CHANNEL ("display" / "cap"), for the hemisphere
    # hysteresis in _line_police._select. Lives here because this object is the one piece of police
    # state that already persists across ticks; the two channels must not share a slot or the cap
    # pick would hold the display pick's report and vice versa.
    self.last_pick = {}

  @staticmethod
  def _key(al):
    u = al.get("uuid")
    if u:
      return u
    return (round(float(al["lat"]), 4), round(float(al["lon"]), 4))   # no uuid -> quantized position

  def is_passed(self, al):
    try:
      return self._key(al) in self.passed
    except (KeyError, TypeError, ValueError):
      return False

  def prune(self, alerts):
    """Bound state to the CURRENT Waze pull (a handful of reports in the ~±20 mi bbox). A report that ages
    out / drops from the pull has its tracking discarded — you're past it, and if it ever re-reports while
    you're still near, it's behind you so `nearest_ahead`'s cone won't resurface it. Prevents the passed/
    min_d sets from growing unbounded over the daemon's multi-drive lifetime (Gemini)."""
    keys = set()
    for al in alerts:
      try:
        keys.add(self._key(al))
      except (KeyError, TypeError, ValueError):
        pass
    self.min_d = {k: v for k, v in self.min_d.items() if k in keys}
    self.passed &= keys

  def observe(self, al, lat, lon, brg):
    """Update closest-approach tracking for one report and mark it PASSED when we've receded past it AND
    it's behind us. Call once per tick for every fresh report."""
    try:
      k = self._key(al)
      al_lat, al_lon = float(al["lat"]), float(al["lon"])
      d = geo.haversine_m(lat, lon, al_lat, al_lon) / geo.M_PER_MILE
    except (KeyError, TypeError, ValueError):
      return
    if k in self.passed:
      return
    m = self.min_d.get(k)
    if m is not None and d > m + self.recede_mi and brg is not None:
      rel = abs(geo.normalize180(geo.bearing_deg(lat, lon, al_lat, al_lon) - brg))
      if rel > self.BEHIND_DEG:                            # receded AND behind us -> we drove past it
        self.passed.add(k)
        self.min_d.pop(k, None)
        return
    self.min_d[k] = d if m is None else min(m, d)

  def live_mi(self, al, lat, lon):
    """Live straight-line distance to this report (mi) for display, recomputed each tick. None if unusable."""
    try:
      d = geo.haversine_m(lat, lon, float(al["lat"]), float(al["lon"])) / geo.M_PER_MILE
    except (KeyError, TypeError, ValueError):
      return None
    return round(d, 1)


_police_bad_coord_seen: set = set()


def _police_bad_coord(al, chan):
  """Rule 2: a report we cannot place is DROPPED, and a drop must never be silent.

  Fable review 2026-09-08: malformed/NaN coordinates were skipped by a bare `except: continue`, so a
  proxy emitting bad rows was invisible -- while the driver's rule is precisely that a report must
  never be missed. The forensics entry MAY be lost too, but only for a non-numeric coordinate, whose
  float() raises in the builder as well; a NaN one is still logged there (float("nan") does not
  raise -- that is the whole premise of the NaN finding). An earlier version of this docstring and
  the warning text claimed the entry was always lost, which was wrong (Fable round 2, F2). Logged ONCE per uuid per process: a broken upstream
  row repeats on every 1 Hz tick, and an unthrottled warning would flood the log it needs to be
  visible in."""
  try:
    key = (al.get("uuid") or "") + "|" + chan
    if key in _police_bad_coord_seen:
      return
    _police_bad_coord_seen.add(key)
    if len(_police_bad_coord_seen) > 500:       # bound it over a multi-drive daemon lifetime
      _police_bad_coord_seen.clear()
    cloudlog.warning("police: DROPPING an unplaceable report -- not shown, and it MAY be missing from the forensics log too (chan=%s uuid=%s lat=%r lon=%r)",
                     chan, al.get("uuid"), al.get("lat"), al.get("lon"))
  except Exception:
    cloudlog.exception("police: _police_bad_coord failed")


_POLICE_DEBUG_PATH = "/data/pnw/location/police_debug.jsonl"
_POLICE_DEBUG_MAX_B = 2_000_000   # ~2 MB cap; truncate-restart beyond (forensics, not an archive)
_police_dbg_last = {"sig": None}


def _police_debug_log(dbg, poi, lat, lon, brg, state="ok", err=""):
  """police2pnw forensics (2026-07-09): the driver saw our banner place a report ~0.5 mi beyond the
  Waze app's icon. The raw pull only ever lived in memory, so the discrepancy was undiagnosable after
  the fact. Persist one line per CHANGE (not per tick) with every report's coords/age/magvar and which
  filter dropped it (stale/opp/passed) + which one we chose — so the next mismatch is a one-minute
  lookup. Best-effort: any failure is swallowed; display path is unaffected.
  policemiss2pnw: also the poll state ("ok" / "held") and its reason, so a line shown from the hold is
  distinguishable from a live poll without the proxy's Lambda logs."""
  try:
    sig = (tuple((d["uuid"], d["v"]) for d in dbg), (poi or {}).get("uuid"), state, err)
    if sig == _police_dbg_last["sig"] or not dbg:
      return
    _police_dbg_last["sig"] = sig
    import os
    # /data/pnw/location/ is device-local and is NOT recreated by an openpilot reinstall/reflash, which
    # wiped it (2026-08-18) -- the append below then raised FileNotFoundError into the blanket except
    # and the forensics log was silently dead exactly when a mismatch needed diagnosing.
    os.makedirs(os.path.dirname(_POLICE_DEBUG_PATH), exist_ok=True)
    if os.path.exists(_POLICE_DEBUG_PATH) and os.path.getsize(_POLICE_DEBUG_PATH) > _POLICE_DEBUG_MAX_B:
      os.replace(_POLICE_DEBUG_PATH, _POLICE_DEBUG_PATH + ".1")   # keep one generation
    with open(_POLICE_DEBUG_PATH, "a") as f:
      f.write(json.dumps({"t": _now_epoch(), "gps": [round(lat, 5), round(lon, 5)], "brg": round(brg or 0, 1),
                          # policedbguuid2pnw: full uuid here too, so "which one did we choose" can
                          # actually be matched against the entries in `reports` (see the note there).
                          "chosen": (poi or {}).get("uuid", "") if poi else None, "poll": state, "err": err,
                          "reports": dbg}) + "\n")
  except Exception:
    _say_once("police debug log")


def _line_police(alerts, state, err, lat, lon, brg, path, recede):
  # policemiss2pnw: "held" = not polling (speed gate / failed poll); `alerts` is what we already fetched,
  # all flagged retained by PoliceUpdater._hold. Selected and displayed like "ok", but never "clear" and
  # never a `cap` (see below).
  if state not in ("ok", "held"):
    # policenear2-2pnw (Fable round 2, F1): this return bypasses _select, so the hemisphere hold
    # would survive the gap -- a poll failure, the 43 mph speed gate disarming, or an LTE dropout --
    # and then admit a stale report at up to 105 deg on the far side. `last_pick` is NOT covered by
    # recede.prune(), which only bounds min_d/passed to the current pull. Drop it with the feed.
    recede.last_pick.clear()
    return {"state": "nodata", "err": err} if err else {"state": "nodata"}
  now = _now_epoch()
  if state == "held":
    # policeship2pnw (Fable review of cfa47c85c9): _hold() expires the retained cache only when the poll
    # thread wakes, and after a failure it sleeps the whole backoff (15 min under a 402/429 park), so a
    # held report could outlive POLICE_RETAIN_S by that much. Re-check the TTL here, every 1 Hz tick.
    alerts = [al for al in alerts if al.get("last_seen") is None or now - float(al["last_seen"]) <= POLICE_RETAIN_S]
  recede.prune(alerts)                           # bound tracking state to the current Waze pull
  # NO staleness drop (2026-07-09, reaffirmed by the driver 2026-08-18): an old report is still worth
  # showing when nothing fresher is in range — age is surfaced to the UI (and will drive a confidence
  # TIER) rather than used as a filter. Our upstream (OpenWebNinja's resale of the Waze feed) does keep
  # reports past the point the Waze app displays them, which is a presentation problem, not a reason to
  # discard data the driver asked to see. Drop
  # OPPOSITE-direction reports ("other side" of the highway) so we don't alert for police on the other
  # carriageway (driver req 2026-07-01); unknown-direction reports (no magvar -> 'none') are KEPT, since
  # we can't tell they're across and dropping them would silently miss most reports (Waze often omits magvar).
  # Track closest-approach on EVERY surviving report so one is marked PASSED even while a nearer one shows,
  # then drop reports we've already driven past so they can't linger / reappear (2026-07-06).
  base, bonus = _police_tier_knobs()     # once per tick, not once per report
  fresh = []
  dbg = []          # police2pnw forensics (2026-07-09 "0.5 mi off vs the Waze app"): per-report verdicts
  for al in alerts:
    verdict = "kept"
    age = _age_min(al.get("ts"), now)
    if _police_dir(al, brg) == "opp":
      verdict = "opp"                             # other side of the road -> don't alert
    elif recede.is_passed(al):
      verdict = "passed"                          # already drove past this one -> don't resurrect it
    else:
      recede.observe(al, lat, lon, brg)           # update closest-approach; may mark it passed this tick
      if recede.is_passed(al):
        verdict = "passed_now"                    # just crossed behind us -> drop
    try:
      dbg.append({"lat": round(float(al.get("lat", 0)), 5), "lon": round(float(al.get("lon", 0)), 5),
                  "mi": recede.live_mi(al, lat, lon), "age_min": age, "v": verdict,
                  # policenear2-2pnw forensics: the 2026-09-08 root-cause needed the relative bearing
                  # of every report and it had to be recomputed offline from lat/lon/brg. Log it, so
                  # "was the pick even ahead of us?" is answerable from the file alone. Also
                  # `last_seen` age, so feed LATENCY (the larger miss mechanism: median 15 min old at
                  # first sighting) is measurable without diffing consecutive records.
                  # Fable round 2 (F5): al["lat"] would raise KeyError here, and the enclosing
                  # try catches only (TypeError, ValueError) -- so a report without coordinates would
                  # propagate out of _line_police, which main()'s loop does not guard. Unreachable
                  # today (both pollers float() lat/lon at parse), but a proxy change should not be
                  # able to kill the daemon. .get() keeps it a dropped row, not a crash.
                  "rel": (None if brg is None or al.get("lat") is None or al.get("lon") is None else
                          round(abs(geo.normalize180(geo.bearing_deg(lat, lon, float(al["lat"]),
                                                                     float(al["lon"])) - brg)), 1)),
                  "seen_min": (None if al.get("last_seen") is None
                               else round((now - float(al["last_seen"])) / 60.0, 1)),
                  "thumbs": al.get("thumbs"), "tier": _tier_of(al, now, base, bonus), "retained": bool(al.get("retained")),
                  # policedbguuid2pnw: log the FULL uuid. Waze ids look like
                  # "alert-34594548/83073a43-e136-4dc7-...", so the old [:8] slice collapsed every
                  # report to "alert-34"/"alert-35" — distinct sightings became indistinguishable,
                  # which defeats the entire purpose of this forensics log (and, because the
                  # change-detection `sig` below keys on this same field, also suppressed log lines
                  # for genuine report changes that happened to share a prefix). ~40 extra bytes per
                  # report per changed tick against a 2 MB rotating cap.
                  "magvar": al.get("magvar"), "uuid": al.get("uuid") or ""})
    except (TypeError, ValueError):
      pass
    if verdict == "kept":
      fresh.append(al)
  # policenear2-2pnw (2026-09-08): rank by straight-line distance over the WHOLE set, at EVERY range.
  #
  # This is what the comment below has always CLAIMED ("purely proximity-first over the whole set"),
  # but it was only true inside POLICE_NEAR_MI; beyond 1 mi selection fell through to
  # geo.nearest_ahead()'s along-track projection. Measured on the 2026-09-08 I-5 drive
  # (drives/2026-09-08/i5-evening-police-miss-and-onramp-steer/, 77 forensics ticks):
  #   - the displayed report was OUTSIDE a 60-deg forward cone in 30/77 ticks (39%; 42% time-weighted)
  #   - a NEARER in-hemisphere report existed and lost in 28/77 ticks (36%)
  #   - worst: 24.5 mi displayed while 4.1 mi was available
  #
  # WHY the projection is unusable here, and it is worse than "the path is short": `path` is the whole
  # current OSM way from its FIRST NODE onward (mapd extended_state.go CurrentWay.Way.Nodes, bridged by
  # mapd_configd.py), and geo.ahead()'s path branch measures `along` from path[0] -- NOT from the car.
  # path[0] can be kilometres BEHIND us. So `along_m` is not a distance from the car at all: a report
  # behind the car, or one that a bend (ahead or behind) projects onto the polyline interior, scores a
  # tiny `along` and wins. 8 of those 30 bad picks were at -127 to -157 deg, i.e. squarely BEHIND.
  #
  # WHY NOT bound the perpendicular offset instead (the obvious fix, and my first one): simulated at
  # 1.5 mi it returns NOTHING in 13/77 ticks that had a legitimate 3-6 mi report, and it cannot
  # separate the cases -- bad picks have perp ~= d, but a legitimate report 4 mi ahead at 50 deg on a
  # curving road has perp ~= 0.77d. No threshold exists. Under the driver's rule (2026-09-08: "if
  # there's a police report too many that's fine, I just don't want to miss any") a remedy that
  # manufactures false negatives is the wrong direction, so the projection is DELETED rather than bounded.
  #
  # Forward HEMISPHERE (POLICE_NEAR_CONE_DEG = 90), not the old 60-deg cone: 60 deg hid the closest
  # report in 20+ ticks where it sat at 61-88 deg. Reports behind us have no display value and
  # recede-tracking already retires them. brg unknown -> no bearing filter at all (fail OPEN: never
  # drop a report because we do not know our own heading).
  #
  # NOTE this deliberately does NOT touch geo.nearest_ahead itself -- the EV/rest-area POI picker
  # (~:1248) still uses it and is out of scope.
  def _select(cands, chan):
    # `chan` is "display" or "cap" -- the two channels keep SEPARATE hysteresis memory (see
    # _PoliceRecede.last_pick). Sharing one slot would let the cap pick hold the display pick.
    hold_uuid = recede.last_pick.get(chan)
    ranked = []
    for al in cands:
      # Rank on the UNROUNDED distance. recede.live_mi() rounds to 0.1 mi, which creates ties: two
      # reports at 4.04 and 3.96 mi both read 4.0, the tie-break picks one, and 0.02 mi later they
      # separate and it flips (Gemini review). live_mi stays the PUBLISHED value; ordering uses this.
      # NaN-safe by construction (Gemini review). NOT a regression -- the old near-lock had the
      # identical hole (`d > POLICE_NEAR_MI` is also False for NaN, and its min() would also return
      # the NaN entry when it sorted first); only the >1 mi branch was incidentally safe. An earlier
      # commit message called it a regression; that was an overclaim (Fable round 2, F3). json.loads
      # accepts a bare `NaN` literal and float("nan") does not raise, so a bad coordinate from the
      # proxy yields NaN here. Every NaN comparison is False, so `d > DISPLAY_MAX_MI` would NOT
      # reject it, and min() would then return it if it sorted first -- silently discarding every
      # valid report and publishing a NaN dist_mi that the UI's `bd <= _POLICE_NEAR_MI` test
      # suppresses. The old code survived this only incidentally (nearest_ahead's `NaN < best_along`
      # is also False, so it skipped instead of selecting). `d == d` is the NaN test.
      try:
        d = geo.haversine_m(lat, lon, float(al["lat"]), float(al["lon"])) / geo.M_PER_MILE
      except (KeyError, TypeError, ValueError):
        _police_bad_coord(al, chan)             # rule 2: a dropped report must not vanish silently
        continue
      if not (d == d):
        _police_bad_coord(al, chan)
        continue
      if d > DISPLAY_MAX_MI:
        continue
      if brg is not None:
        try:
          rel = abs(geo.normalize180(geo.bearing_deg(lat, lon, float(al["lat"]), float(al["lon"])) - brg))
        except (KeyError, TypeError, ValueError):
          continue
        # hysteresis: the report we are ALREADY showing is admitted 15 deg further out, so a report
        # sitting abeam cannot toggle in and out every couple of seconds. Admission only -- the
        # ranking below is unchanged, so any nearer report still takes the slot immediately.
        limit = POLICE_NEAR_CONE_DEG
        if hold_uuid is not None and al.get("uuid") == hold_uuid:
          limit += POLICE_HOLD_CONE_EXTRA
        if not (rel == rel) or rel > limit:
          continue                                # behind us (or unusable) — recede-tracking retires it
      ranked.append((d, al))
    if not ranked:
      recede.last_pick.pop(chan, None)          # nothing to hold next tick
      return None, None
    # tie-break on uuid so exactly-equal distances cannot flap (and so the key never compares dicts)
    pick = min(ranked, key=lambda t: (t[0], (t[1].get("uuid") or "")))[1]
    recede.last_pick[chan] = pick.get("uuid")
    return pick, None

  # policetier2pnw -- DISPLAY and CONTROL are separate channels (two Gemini review rounds).
  #
  #   Round 1 found: only ONE report was published and the controller acted on ITS tier, so a nearer
  #   UNCONFIRMED report masked a CONFIRMED one behind it, killing the banner AND the slowdown for a
  #   live sighting (amber at 0.4 mi hiding a 2-minute-old 5-upvote report at 0.8 mi).
  #   Round 2 found: fixing that by preferring the confirmed subset for the DISPLAY pick reintroduced
  #   the original flapping -- a confirmed report beyond POLICE_NEAR_MI goes through nearest_ahead's
  #   path projection, which is exactly the unstable thing the near-lock was built to avoid; when it
  #   intermittently fails to project, the line falls back to a near unconfirmed report and the two
  #   alternate tick to tick.
  #
  # So: the DISPLAY pick stays purely proximity-first over the whole set (stable near-lock, the
  # driver's "focus on the closest one" rule, and old reports still shown in amber), while the
  # CONTROL pick is published SEPARATELY as `cap` -- the nearest CONFIRMED report, which is the only
  # thing allowed to command a slowdown or raise the banner. Neither channel can suppress the other.
  poi, _a = _select(fresh, "display")
  # policemiss2pnw: a held report is not being re-verified, so it never reaches the CONTROL channel.
  # _hold() already flags everything retained (-> unconfirmed); this makes the property explicit rather
  # than a consequence of that flag.
  confirmed = [] if state == "held" else [al for al in fresh if _tier_of(al, now, base, bonus) == "confirmed"]
  cap_poi, _ca = _select(confirmed, "cap")
  _police_debug_log(dbg, poi, lat, lon, brg, state, err)
  if poi is None:
    if state == "held":                           # nothing we hold is ahead, and we are NOT polling: that
      return {"state": "nodata", "err": err} if err else {"state": "nodata"}   # is not "Clear"
    return {"state": "clear"}                     # nothing ahead
  live = recede.live_mi(poi, lat, lon)
  # policenear2-2pnw: _select now ALWAYS returns (poi, None) -- there is no along-track solve left on
  # the police path -- so `_a`/`_ca` are always None and these fallback_mi branches are dead. Kept as
  # written rather than restructured: live_mi is guaranteed non-None here (selection ranked on it),
  # and deleting the branch would touch the cap payload build for no behavioural gain.
  fallback_mi = round(_a["along_m"] / geo.M_PER_MILE, 1) if _a is not None else 0.0
  poi_age = _age_min(poi.get("ts"), now)
  out = {"state": "alert", "dist_mi": live if live is not None else fallback_mi,
         "dir": _police_dir(poi, brg), "age_min": poi_age,
         # policetier2pnw: "confirmed" = still inside the lifetime the Waze app would give it, so the
         # driver's own app is likely showing it too. "unconfirmed" = API-only -> shown in amber
         # (never dropped), but display-only. This tier describes the DISPLAYED report; what may act
         # on the car is the separate `cap` channel below.
         "tier": _tier_of(poi, now, base, bonus),
         # policelastseen2pnw (2026-09-08, driver: "it should be the number of minutes when the police
         # was LAST seen"): minutes since our last feed EVIDENCE for this report, not since Waze first
         # published it. `age_min` above is the report's own age (ts = Waze publication) and is what
         # _tier_of grades on -- it is kept unchanged for the tier, the forensics log and back-compat.
         # A live report resolves to the age of the poll that carried it (~0-4 min: 60 s poll + 180 s
         # proxy TTL); a retained one to when it dropped out of the feed. Missing `last_seen` (an alert
         # that never went through merge_retained_police) -> None, and the UI falls back to `age_min`.
         "last_seen_min": (None if poi.get("last_seen") is None
                           else max(0, int((now - float(poi["last_seen"])) // 60))),
         # policeretain2pnw: TRUE when this report has left the aggregator feed and we are only
         # showing it because we saw it earlier. The driver cannot otherwise tell a retained amber
         # from a merely-aged amber, and soundd uses this to NOT chirp the siren for one (a phantom
         # chirp at every spot we have ever passed police would train the driver to ignore it).
         "retained": bool(poi.get("retained")),
         "thumbs": poi.get("thumbs"),
         "uuid": poi.get("uuid"), "town": poi.get("town", "")}
  if state == "held" and err:
    # Rule 2 (Fable review of cfa47c85c9): a held report must not hide WHY we are not polling. Before the
    # hold, a 429 park or a dead link showed red "daily limit" / "net err" and the driver knew to use their
    # own Waze; with a held amber report on screen that reason had vanished for up to 45 min.
    out["err"] = err
  # CONTROL channel: the nearest CONFIRMED report, or absent when there is none. Its presence is what
  # licenses a slowdown/banner -- consumers must NOT act on the display fields above. Keyed off the
  # `tier` key so a pre-tier payload (no `tier`, no `cap`) keeps the old whole-line behaviour.
  if cap_poi is not None:
    cap_live = recede.live_mi(cap_poi, lat, lon)
    cap_mi = cap_live if cap_live is not None else (round(_ca["along_m"] / geo.M_PER_MILE, 1)
                                                    if _ca is not None else None)
    if cap_mi is not None:
      try:
        cap_key = cap_poi.get("uuid") or f"{float(cap_poi['lat']):.4f},{float(cap_poi['lon']):.4f}"
      except (KeyError, TypeError, ValueError):
        cap_key = None
      # dir/town belong to the CONFIRMED report: the banner renders from these, and reading them off
      # the (proximity-picked, possibly different) display line spliced two reports into one message.
      out["cap"] = {"dist_mi": cap_mi, "uuid": cap_poi.get("uuid"), "key": cap_key,
                    "age_min": _age_min(cap_poi.get("ts"), now),
                    # policelastseen2pnw: `last_seen_min` MUST be carried here too. The banner renders
                    # `{**p, **cap}` (location_services_status.py ~:288), so a field present on the
                    # display line but absent from `cap` is inherited from the OTHER report -- the
                    # exact splice a previous review round fixed for dir/town. It is not visible today
                    # (the banner draws only dist_mi), but leaving the hole re-arms that trap for
                    # whoever renders age next. Gemini review 2026-09-08.
                    "last_seen_min": (None if cap_poi.get("last_seen") is None
                                      else max(0, int((now - float(cap_poi["last_seen"])) // 60))),
                    "dir": _police_dir(cap_poi, brg), "town": cap_poi.get("town", "")}
  return out


def _police_payload(on_freeway, police, lat, lon, brg, path, recede):
  """The police overlay line for this tick.

  policemiss2pnw: shown on a mapd RoadContext=freeway road (as before) OR whenever the police poll is
  ARMED, i.e. we are at highway speed and paying for the poll anyway. mapd's classifier needs an
  Interstate name/ref or >= 4 lanes, so every 2-lane highway reads "unknown"/"city": measured 2026-09-07..13,
  209 of 460 min at >= 45 mph (46%) were off "freeway" -- US-97, OR-58, OR-138, OR-99 -- and 202 of the 434
  qlog-covered polls were paid for while the result could not be displayed. Selection is straight-line +
  forward hemisphere since policenear2-2pnw, so it no longer needs a freeway path.

  Off a freeway the line is DISPLAY-ONLY: `cap` is withheld, so no banner and no speedadjust slowdown --
  control behaviour off-freeway is exactly what it was (the line used to be nodata, which also released
  the latch). Whether police should slow the car on those roads is an owner decision."""
  if not (on_freeway or police.armed()):
    recede.last_pick.clear()   # same reason as _line_police's nodata return: no hemisphere hold across a gap
    return {"state": "nodata"}
  alerts, state, err = police.snapshot()
  line = _line_police(alerts, state, err, lat, lon, brg, path, recede)
  if not on_freeway:
    line.pop("cap", None)
  return line


class _Hold:
  """Anti-flicker debounce for one overlay line. On a curvy road the highway 'ahead' cone swings a POI in
  and out each second, so the line blinks. Keep the last good POI for POI_HOLD_S after it drops, re-emitting
  it with a refreshed straight-line distance — BUT only while we're still approaching it. Track the closest
  approach (min_d); once the held POI recedes past it by POI_RECEDE_MI we've PASSED it -> drop immediately
  (so passed chargers don't linger). Distance-trend, not bearing, so a sweeping curve that still has the POI
  ahead doesn't false-drop it."""
  def __init__(self, hold_s):
    self.hold_s = hold_s
    self.poi = None
    self.t = 0.0
    self.min_d = None

  def update(self, found, now, lat, lon):
    # found = (poi, along-track dist_mi) or None. Returns (poi, LIVE straight-line mi) or None.
    # The along-track distance is SELECTION-only: on a winding road it projects onto the mapd polyline
    # (which can even land on the far arm of a switchback — Indian John Hill read 2.2 mi vs the 1 mi
    # road sign), and the displayed metric silently FLIPPED to straight-line whenever the hold branch
    # kept the POI alive. Display + recede-tracking now use straight-line everywhere (2026-07-06).
    if found is not None:
      poi = found[0]
      try:
        d = geo.haversine_m(lat, lon, poi["lat"], poi["lon"]) / geo.M_PER_MILE
      except (KeyError, TypeError, ValueError):
        d = found[1]
      self.min_d = d if (self.poi is not poi or self.min_d is None) else min(self.min_d, d)
      self.poi, self.t = poi, now
      return (poi, round(d, 1))
    if self.poi is not None and (now - self.t) < self.hold_s:
      try:
        d = geo.haversine_m(lat, lon, self.poi["lat"], self.poi["lon"]) / geo.M_PER_MILE
      except (KeyError, TypeError, ValueError):
        self.poi = None
        return None
      if self.min_d is not None and d > self.min_d + POI_RECEDE_MI:   # receding past closest approach = passed
        self.poi = None
        return None
      self.min_d = d if self.min_d is None else min(self.min_d, d)
      return (self.poi, round(d, 1))
    self.poi = None
    return None


def _nearest_within(items, lat, lon, max_mi):
  """OFF-freeway proximity search: the nearest POI within max_mi straight-line, in ANY direction.
  On surface streets there is no highway 'path ahead' (you navigate a grid), so use a radius instead of
  along-track distance — you can detour to a charger/rest in range. Returns (poi, dist_mi) or None."""
  best, best_m = None, max_mi * geo.M_PER_MILE
  for it in items:
    try:
      d = geo.haversine_m(lat, lon, it["lat"], it["lon"])
    except (KeyError, TypeError, ValueError):
      continue
    if d <= best_m:
      best, best_m = it, d
  return (best, round(best_m / geo.M_PER_MILE, 1)) if best is not None else None


# rest2pnw: filename stem -> the mapd WayRef values that corridor's rest file covers.
_REST_FILE_REFS = {"i5": ("I 5",), "i90": ("I 90",), "i82": ("I 82",), "us12_us95": ("US 12", "US 95")}
_DIR_BEARING = {"N": 0.0, "E": 90.0, "S": 180.0, "W": 270.0}


def _wayref_parts(wayref):
  """mapd's WayRef is the raw OSM ref and may name several roads on a shared stretch ("I 5;US 12").
  Returns the set of normalised parts (stripped, single-spaced, upper-case); empty set when there is none."""
  return {" ".join(p.split()).upper() for p in (wayref or "").split(";") if p.strip()}


def _line_rest_corridor(items, lat, lon, brg, wayref, max_mi=DISPLAY_MAX_MI):
  """rest2pnw (2026-07-09): corridor-IDENTITY rest-area selection. The 10-mi rest preview flapped
  in/out on curving I-5 because beyond mapd's ~350 m path, 'ahead' projects onto the straight
  extrapolated heading line — a genuinely on-corridor rest area drifts past the 1.5 mi perpendicular
  filter on every bend. But corridor identity makes that geometry unnecessary: we KNOW the road we're
  on (mapd WayRef, e.g. 'I 5') and each rest item is tagged with its corridor refs + service direction
  (N/S/E/W). Selection: same corridor + direction within 90 deg of our heading + genuinely ahead
  (bearing-to-POI within 90 deg of heading; adequate for interstate curvature at <=15 mi) -> nearest
  straight-line. Cross-corridor leaks are impossible BY IDENTITY (the bug the perp filter was for).
  Returns (poi, dist_mi) or None. Falls back to None when off-corridor (caller uses the old geometry).
  restfar2pnw: `max_mi` is the reach (main passes REST_MAX_AHEAD_MI). Without a heading the direction and
  "behind" tests cannot run, so the reach is clamped back to DISPLAY_MAX_MI rather than showing a far
  facility that may be behind us or on the other carriageway."""
  parts = _wayref_parts(wayref)
  if not parts:
    return None
  if brg is None:
    max_mi = min(max_mi, DISPLAY_MAX_MI)
  best, best_mi = None, None
  for it in items:
    if not parts.intersection(it.get("refs", ())):
      continue
    db = _DIR_BEARING.get((it.get("dir") or "").upper())
    if db is not None and brg is not None and abs(geo.normalize180(db - brg)) > 90.0:
      continue                                    # serves the other direction of travel
    if brg is not None and abs(geo.normalize180(geo.bearing_deg(lat, lon, it["lat"], it["lon"]) - brg)) > 90.0:
      continue                                    # behind us
    d = geo.haversine_m(lat, lon, it["lat"], it["lon"]) / geo.M_PER_MILE
    if d > max_mi:
      continue
    if best_mi is None or d < best_mi:
      best, best_mi = it, d
  if best is None:
    return None
  return best, round(best_mi, 1)


class HeadingTrack:
  """restfar2pnw: long-baseline course for the REST corridor selection only. The instantaneous GPS heading
  points sideways on a bend (a N-S freeway running E-W through Tacoma/Olympia/Snoqualmie), so the 90-degree
  ahead/side tests pick wrong-side or behind rest areas. Keep breadcrumbs (a fix per CRUMB_MI moved) and use
  the bearing from the crumb >= BASE_MI back to now; with less history use the farthest crumb if it is at
  least MIN_BASE_MI back; otherwise the instantaneous heading; None stays None (caller clamps to 15 mi).
  A course more than REVERSAL_DEG from the instantaneous heading is a reversal (U-turn: the crumbs are the
  outbound leg), so the track restarts and the instantaneous heading is used. Every reset is logged once.
  `source` after update(): "track" | "inst" | "none"."""
  CRUMB_MI, BASE_MI, MIN_BASE_MI, MAX_CRUMBS, MAX_AGE_S, JUMP_MI, REVERSAL_DEG = 0.1, 5.0, 1.0, 100, 1200.0, 2.0, 150.0

  def __init__(self):
    self.crumbs = []          # (monotonic t, lat, lon), oldest first
    self.source = "none"

  def _reset(self, now, lat, lon, why):
    cloudlog.info("location_services: rest heading track reset (%s)", why)
    self.crumbs = [(now, lat, lon)]

  def update(self, now, lat, lon, inst_brg):
    mi = geo.M_PER_MILE
    if self.crumbs:
      last = self.crumbs[-1]
      d = geo.haversine_m(last[1], last[2], lat, lon) / mi
      if d > self.JUMP_MI:
        self._reset(now, lat, lon, f"jump {d:.1f} mi")
      elif now - last[0] > self.MAX_AGE_S:
        self._reset(now, lat, lon, f"gap {now - last[0]:.0f} s")
      elif d >= self.CRUMB_MI:
        self.crumbs.append((now, lat, lon))
    if not self.crumbs:
      self.crumbs.append((now, lat, lon))
    self.crumbs = self.crumbs[-self.MAX_CRUMBS:]
    pick = None
    for c in reversed(self.crumbs):                        # most recent crumb that is at least BASE_MI back
      if geo.haversine_m(c[1], c[2], lat, lon) / mi >= self.BASE_MI:
        pick = c
        break
    if pick is None:
      far = self.crumbs[0]                                 # oldest = farthest on a track that did not double back
      if geo.haversine_m(far[1], far[2], lat, lon) / mi >= self.MIN_BASE_MI:
        pick = far
    if pick is None:
      self.source = "inst" if inst_brg is not None else "none"
      return inst_brg
    course = geo.bearing_deg(pick[1], pick[2], lat, lon)
    if inst_brg is not None and abs(geo.normalize180(course - inst_brg)) > self.REVERSAL_DEG:
      self._reset(now, lat, lon, f"reversal course {course:.0f} vs heading {inst_brg:.0f}")
      self.source = "inst"
      return inst_brg
    self.source = "track"
    return course


def select_rest(items, lat, lon, brg, corridor_brg, path, wayref, on_freeway, max_mi):
  """The whole rest-area selection (restfar2pnw). Returns ((poi, dist_mi) or None, mode).
  Freeway: tagged corridor first, out to max_mi, using corridor_brg (the long-baseline course); else the
  old geometry, ALWAYS at DISPLAY_MAX_DIST_M (15 mi) with the REST_MAX_PERP_M rule. Off freeway: surface radius."""
  if not on_freeway:
    return _nearest_within(items, lat, lon, SURFACE_RANGE_MI), "surface"
  r = _line_rest_corridor(items, lat, lon, corridor_brg, wayref, max_mi=max_mi)
  if r is not None:
    return r, ("far" if r[1] > DISPLAY_MAX_MI else "corridor")
  mode = "15mi-no-wayref" if not _wayref_parts(wayref) else "15mi-no-corridor-hit"
  return _line_static(items, lat, lon, brg, path, max_perp_m=REST_MAX_PERP_M, max_dist_m=DISPLAY_MAX_DIST_M), mode


class RestModeLog:
  """Change-only log of the rest reach mode, so a silent drop to the 15 mi fallback is visible."""
  def __init__(self):
    self.mode = None

  def update(self, mode, wayref, heading_source):
    if mode != self.mode:
      cloudlog.info("location_services: rest reach mode %s -> %s (wayref=%r heading=%s)", self.mode, mode, wayref,
                    heading_source)
      self.mode = mode


def _line_static(items, lat, lon, brg, path, max_perp_m=None, max_dist_m=None):
  kw = {"max_perp_m": max_perp_m}
  if max_dist_m is not None:
    kw["max_fallback_m"] = max_dist_m          # how far ahead a POI may be and still show
  poi, a = geo.nearest_ahead(path, lat, lon, brg, items, **kw)
  if poi is None:
    return None
  return poi, round(a["along_m"] / geo.M_PER_MILE, 1)


# ----------------------------- L2 charger download (network, isolated thread) -----------------------
class L2Downloader:
  """Fetches the opt-in slow-Level-2 charger file (3 MB) on demand into a /data cache, in a BACKGROUND
  thread so the one-time 3 MB pull NEVER stalls the always-on main loop (same HARD RULE as the police
  thread). The file is EXCLUDED from the deploy branch; it lives alone on the `l2-charger-data` branch
  and is pulled once via raw.githubusercontent, then cached. Display-only: a failed/slow download just
  means L2 isn't shown yet — it retries on the next tick the cache is still missing."""
  def __init__(self):
    self._thread = None
    self._lock = threading.Lock()
    self._last_attempt = 0.0

  def ensure(self):
    # Non-blocking: if the cache is missing and no download is already in flight, kick one off. Returns
    # immediately every tick (cheap os.path.exists), so the main loop never waits on the network. A failed
    # download exits its thread; EV_OTHER_RETRY_S throttles re-attempts so we don't spam the net/log at 1 Hz.
    if os.path.exists(EV_OTHER_CACHE):
      return
    now = time.monotonic()
    with self._lock:
      if self._thread is not None and self._thread.is_alive():
        return
      if now - self._last_attempt < EV_OTHER_RETRY_S:
        return
      self._last_attempt = now
      self._thread = threading.Thread(target=self._fetch, daemon=True)
      self._thread.start()

  def _fetch(self):
    tmp = EV_OTHER_CACHE + ".tmp"
    try:
      os.makedirs(os.path.dirname(EV_OTHER_CACHE), exist_ok=True)
      cloudlog.info("location_services: downloading L2 charger file %s", EV_OTHER_URL)
      req = urllib.request.Request(EV_OTHER_URL, headers={"User-Agent": "pnw-location/1.0"})
      with urllib.request.urlopen(req, timeout=EV_OTHER_TIMEOUT_S) as resp:
        data = resp.read()
      if len(data) < 1024 or b'"features"' not in data:      # guard against caching an HTML error page
        raise ValueError("L2 download did not look like a charger geojson")
      with open(tmp, "wb") as f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())                                   # durable before the rename (survive power loss)
      os.replace(tmp, EV_OTHER_CACHE)                          # atomic -> reload's mtime-sig picks it up
      cloudlog.info("location_services: L2 charger file cached (%d bytes)", len(data))
    except (urllib.error.URLError, urllib.error.HTTPError, ValueError, TimeoutError, OSError) as e:
      cloudlog.warning("location_services: L2 download failed (%s)", type(e).__name__)
      try:
        os.remove(tmp)
      except OSError:
        pass


# ----------------------------- network (LTE) coverage logger ---------------------------------------
NET_EVENT_LOG = "/data/pnw/net_events.jsonl"
NET_EVENT_LOG_MAX_BYTES = 10 * 1024 * 1024   # rotate at 10 MB, one .1 generation (~20 MB cap)
NET_LOG_PERIOD_S = 15.0                       # one sample / 15 s (~240 points/hr of driving)
# cesarchive2pnw: every rotated generation is hardlinked in here, and the uploader takes it from here
# (PNW_LOG_SOURCES, prefix "net_events.jsonl."). Nothing else writes to this directory. The live file
# also rotates at each UTC day boundary, not only at 10 MB: at the measured ~0.4 MB/day, 10 MB alone
# would hold a generation back for ~25 days before it could be uploaded.
NET_ARCHIVE_DIR = "/data/pnw/net_archive"
# ~8 months at ~0.4 MB/day. Outside the log root, so every byte displaces a drive segment 1:1.
NET_ARCHIVE_MAX_BYTES = 100 * 1024 * 1024


def rotate_net_log(path: str, now: float, archive_dir: str | None = None, max_bytes: int | None = None) -> bool:
  """cesarchive2pnw: rotate `path` -> `path.1` when it is over NET_EVENT_LOG_MAX_BYTES or was last
  written on an earlier UTC day, and hardlink the new `.1` into the archive. A `.1` that was never
  archived (nlink 1 -- e.g. the pre-cesarchive2pnw generation on the device) is linked in first, before
  the rotation overwrites it. Returns True when it rotated. Never raises; failures are logged."""
  archive_dir = NET_ARCHIVE_DIR if archive_dir is None else archive_dir
  max_bytes = NET_ARCHIVE_MAX_BYTES if max_bytes is None else max_bytes
  base = os.path.basename(path)
  try:
    st = os.stat(path)
  except FileNotFoundError:
    return False
  except OSError as e:
    cloudlog.error(f"location_services: net log stat failed ({type(e).__name__}) -- not rotated")
    return False
  # clockvalid2pnw: both times must be real (time_helpers.wall_time_valid) -- a pre-sync mtime reads
  # systemd's build date, and comparing it with a synced "now" would call every first write a new day.
  new_day = (wall_time_valid(now) and wall_time_valid(st.st_mtime) and
             time.gmtime(now)[:3] != time.gmtime(st.st_mtime)[:3])
  if st.st_size <= NET_EVENT_LOG_MAX_BYTES and not new_day:
    return False
  gen1 = path + ".1"
  try:
    if os.stat(gen1).st_nlink == 1:
      pnw_log_archive.link_into_archive(gen1, archive_dir, base)
  except FileNotFoundError:
    pass
  except OSError as e:
    cloudlog.error(f"location_services: cannot stat {gen1} ({type(e).__name__}) -- it may be overwritten unarchived")
  try:
    os.replace(path, gen1)
  except OSError as e:
    cloudlog.error(f"location_services: net log rotation FAILED ({type(e).__name__}) -- still appending to {path}")
    return False
  pnw_log_archive.link_into_archive(gen1, archive_dir, base)
  pnw_log_archive.prune_archive(archive_dir, base + ".", max_bytes)
  return True


class NetLogger(threading.Thread):
  """Network signal-by-GPS breadcrumb (driver req 2026-07-06): map coverage holes along the route so
  weak-LTE locations are known by geolocation — groundwork for proactive failover later (e.g.
  Starlink). Every NET_LOG_PERIOD_S: read the latest `deviceState` msg (hardwared already publishes
  networkType/networkStrength — NO mmcli/DBus of our own: the first mmcli-based version contended
  with hardwared's ModemManager access and deviceState started failing its frequency check ->
  commIssue events, 2026-07-06 route 96), plus the default-route interface and current GPS; append
  one JSON line to NET_EVENT_LOG (size-rotated like the CES event log). Same HARD RULE as the police
  thread: logging only, never touches control, never dies silently."""

  def __init__(self, mem):
    super().__init__(daemon=True)
    self._mem = mem
    self._stop = threading.Event()
    self._last_net: dict = {}

  def stop(self):
    self._stop.set()

  @staticmethod
  def _default_iface():
    # default-route interface (ppp0=LTE on AGNOS 20, wwan0 before; wlan0=WiFi, ...) without spawning a process
    try:
      with open("/proc/net/route") as f:
        for line in f.readlines()[1:]:
          p = line.split()
          if len(p) > 1 and p[1] == "00000000":
            return p[0]
    except OSError:
      pass
    return ""

  def _net(self, sock):
    # latest deviceState (conflated -> newest only); keep the previous sample if none arrived
    try:
      msg = messaging.recv_one_or_none(sock) if sock is not None else None
      if msg is not None:
        ds = msg.deviceState
        self._last_net = {"net_type": str(ds.networkType), "strength": str(ds.networkStrength)}
    except Exception:
      _say_once("deviceState read for the net log")
    return self._last_net

  def _gps(self):
    try:
      pos = self._mem.get("LastGPSPositionPnw", return_default=True)
      if isinstance(pos, (bytes, str)):
        pos = json.loads(pos)
      return round(float(pos["latitude"]), 5), round(float(pos["longitude"]), 5)
    except (KeyError, TypeError, ValueError):
      return None, None

  def run(self):
    try:
      sock = messaging.sub_sock("deviceState", conflate=True)
    except Exception:
      _say_once("deviceState socket for the net log")
      sock = None
    try:
      os.makedirs(os.path.dirname(NET_EVENT_LOG), exist_ok=True)   # ensure /data/pnw exists (was /data/dirk)
    except OSError:
      pass
    while not self._stop.is_set():
      try:
        lat, lon = self._gps()
        rec = {"t": round(time.time(), 1), "lat": lat, "lon": lon,  # noqa: TID251 -- wall clock, route correlation
               "iface": self._default_iface(), **self._net(sock)}
        rotate_net_log(NET_EVENT_LOG, rec["t"])   # cesarchive2pnw: size OR day boundary, + archive
        with open(NET_EVENT_LOG, "a") as f:
          f.write(json.dumps(rec) + "\n")
      except Exception:
        cloudlog.exception("location_services: net logger tick failed (continuing)")
      self._stop.wait(NET_LOG_PERIOD_S)


def _fast_over_slow(e_fast, e_slow):
  """Fast-vs-slow preference (2026-06-28 detour rule): fast preferred unless a CLOSER slow one makes
  the fast a >EV_FAST_DETOUR_MI detour. (The 2026-07-09 near-fast suppression happens EARLIER, as a
  per-item nearFast flag set at load — slow items with a fast charger within EV_FAST_SUPPRESS_L2_MI of
  THEM never reach this chooser.)"""
  if e_fast and e_slow and e_slow[1] < e_fast[1] and (e_fast[1] - e_slow[1]) > EV_FAST_DETOUR_MI:
    return e_slow
  return e_fast or e_slow


def _annotate_near_fast(ev):
  """driver rule 2026-07-09: flag each SLOW charger that has a DC-fast charger within
  EV_FAST_SUPPRESS_L2_MI of the slow charger's own location (nearFast=True -> suppressed from display).
  Bucketed by 0.1 deg latitude so the one-time pass at data load stays cheap (no per-tick cost)."""
  lim_m = EV_FAST_SUPPRESS_L2_MI * geo.M_PER_MILE
  buckets = {}
  for c in ev:
    if c.get("fast"):
      buckets.setdefault(round(c["lat"], 1), []).append(c)
  dlat = 0.1
  for c in ev:
    if c.get("fast"):
      continue
    near = False
    b = round(c["lat"], 1)
    for bb in (b - dlat, b, b + dlat):
      for fc in buckets.get(round(bb, 1), ()):
        if abs(fc["lon"] - c["lon"]) > 0.15:     # ~7 mi lon prefilter at these latitudes
          continue
        if geo.haversine_m(c["lat"], c["lon"], fc["lat"], fc["lon"]) <= lim_m:
          near = True
          break
      if near:
        break
    c["nearFast"] = near


def _pick_ev(items, on_freeway, lat, lon, brg, path):
  """Nearest charger: AHEAD along the mapd path on a freeway, else nearest within the surface radius.

  ev2pnw near-field bypass (2026-07-09, Rochester WA Supercharger 0.8 mi away not shown): beyond
  mapd's ~350 m path the freeway 'ahead' filter projects onto the straight heading line, so on a
  curve a charger right beside the highway fails the 1 mi perpendicular test and never displays
  (same disease the rest line had). Any charger within EV_NEARFIELD_MI straight-line shows
  REGARDLESS of the cone — items are already recede-filtered upstream (ev_recede.keep), so a
  passed charger still drops. The cone stays in charge of the far preview."""
  if on_freeway:
    near = _nearest_within(items, lat, lon, EV_NEARFIELD_MI)
    far = _line_static(items, lat, lon, brg, path, max_perp_m=EV_MAX_PERP_M, max_dist_m=EV_MAX_DIST_M)
    if near and (far is None or near[1] < far[1]):
      return near
    return far
  return _nearest_within(items, lat, lon, SURFACE_RANGE_MI)


# ----------------------------- main -----------------------------------------------------------------
def main():
  set_core_affinity([2, 3])   # loccore3pnw: away from plannerd and radard on core 5; before the threads below, they inherit it
  params = Params()
  mem = Params("/dev/shm/params")
  static = StaticData()
  police = PoliceUpdater()
  police.start()
  netlog = NetLogger(mem)                    # LTE coverage-by-GPS breadcrumb (logging only)
  netlog.start()
  l2dl = L2Downloader()
  rest_hold = _Hold(POI_HOLD_S)              # anti-flicker debounce for the rest + EV lines
  ev_hold = _Hold(POI_HOLD_S)
  sc_hold = _Hold(POI_HOLD_S)                # Tesla: anti-flicker for the Supercharger side of the alternation
  other_hold = _Hold(POI_HOLD_S)             # Tesla: anti-flicker for the other-charger side
  ev_recede = _RecedeFilter(EV_RECEDE_MI, EV_TRACK_MI)   # drop chargers left >1 mi behind -> show the next-nearest
  police_recede = _PoliceRecede(POLICE_RECEDE_MI)        # live distance + clear-when-passed for police reports
  rk = Ratekeeper(TICK_HZ, print_delay_threshold=None)
  last_reload = 0.0
  last_l2 = None
  is_tesla = _read_is_tesla(params)          # Tesla -> alternate Supercharger<->other; refreshed periodically below
  last_car_check = 0.0
  road_hold = RoadCtxHold()
  heading_track = HeadingTrack()
  rest_log = RestModeLog()
  juice = ChargerPriceService()              # juiceprice2pnw: prices on the EV line + the price-drop banner
  juice.updater.start()

  while True:
    # toggles-invert2pnw: DisableLocationServices is opt-out (ON == disabled); enabled by default.
    enabled = not params.get_bool("DisableLocationServices")
    if not enabled:
      juice.set_enabled(False)               # juiceprice2pnw: no price download while Location Services is off
      mem.put("LocationServices", {"enabled": False, "ts": int(_now_epoch())})
      rk.keep_time()
      continue

    now = time.monotonic()
    include_l2 = params.get_bool("EvIncludeLevel2")
    if include_l2:
      l2dl.ensure()                                          # non-blocking: pull the 3 MB L2 file once, in the bg
    if include_l2 != last_l2 or now - last_reload > 30.0:   # reload on the L2 toggle flipping, or every 30s (data mtime)
      static.reload(include_l2)
      last_reload = now
      last_l2 = include_l2
    if now - last_car_check > 30.0:            # the one device moves between cars -> re-check the brand periodically
      is_tesla = _read_is_tesla(params)
      last_car_check = now

    # juiceprice2pnw: opt-out; off = no fetch, no price, no banner. DisableLocationServices (above) stops all of it.
    prices_on = not params.get_bool("DisableChargerPrices")
    juice.set_enabled(prices_on)
    wall = _now_epoch()
    clock_ok = juice.clock_ok(wall_time_valid(wall)) if prices_on else False

    lat, lon, brg, path, ctx, wayref = _read_mem(mem)
    ctx = road_hold.update(ctx)                # mapsl2pnw: a cleared "" keeps the last verdict (see RoadCtxHold)
    out = {"enabled": True, "ts": int(_now_epoch())}

    # Two rules (driver request 2026-06-28):
    #  • FREEWAY (RoadContext=="freeway"): show POIs directly ALONGSIDE the highway, AHEAD, in the agreed
    #    ranges (EV/rest perp-filtered + up to 15 mi ahead along the mapd path).
    #  • SURFACE street (any other road, with a GPS fix): no highway path -> show the nearest EV/rest within
    #    a SURFACE_RANGE_MI (3 mi) straight-line radius, any direction (you can detour).
    # Police: the banner + speedadjust cap stay freeway-only (the "ahead" concept is highway-specific); off a
    # freeway the line is DISPLAY-ONLY while the poll is armed at highway speed (policeoffway2pnw, _police_payload).
    on_freeway = (ctx == "freeway") and lat is not None and lon is not None
    have_gps = lat is not None and lon is not None
    out["freeway"] = on_freeway              # UI header: "HAPPENING AHEAD" (freeway) vs "NEARBY (3 MI)" (surface)
    if not have_gps:
      out["police"] = {"state": "nodata"}
      out["rest"] = {"state": "nodata"}
      out["ev"] = {"state": "nodata"}
      rest_hold.poi = ev_hold.poi = sc_hold.poi = other_hold.poi = None     # no fix -> drop any held POI
    else:
      out["police"] = _police_payload(on_freeway, police, lat, lon, brg, path, police_recede)

      # rest area (car-agnostic). rest2pnw (2026-07-09): corridor-identity selection FIRST — stable
      # 15 mi previews on a known corridor (no heading-line flapping on curves); geometric fallback
      # only when mapd has no WayRef / we're on an untagged corridor.
      rest_brg = heading_track.update(now, lat, lon, brg)     # long-baseline course, rest corridor only
      r, rest_mode = select_rest(static.rest, lat, lon, brg, rest_brg, path, wayref, on_freeway,
                                 max_mi=REST_MAX_AHEAD_MI)
      if on_freeway:
        rest_log.update(rest_mode, wayref, heading_track.source)
      r = rest_hold.update(r, now, lat, lon)   # debounce: anti-flicker on curves + drop-when-passed (distance-trend)

      # EV chargers: first DROP any charger we've left >EV_RECEDE_MI behind (so the next-nearest shows), then select.
      ev_items = ev_recede.keep(juice.chargers(static.ev) if prices_on else static.ev, lat, lon)
      if is_tesla:
        # Tesla: ALTERNATE the EV line between the nearest Tesla SUPERCHARGER and the nearest OTHER charger
        # (driver req 2026-07-01), Supercharger first, toggling every EV_ALT_S. Each side anti-flickered.
        sc = sc_hold.update(_pick_ev([c for c in ev_items if _is_supercharger(c)], on_freeway, lat, lon, brg, path), now, lat, lon)
        # driver rule 2026-07-09: within the OTHER (non-Supercharger) side, DC-fast within 5 mi
        # suppresses slow L2 — pick fast/slow separately and combine via _fast_over_slow.
        oth_f = _pick_ev([c for c in ev_items if not _is_supercharger(c) and c.get("fast")], on_freeway, lat, lon, brg, path)
        oth_s = _pick_ev([c for c in ev_items if not _is_supercharger(c) and not c.get("fast") and not c.get("nearFast")],
                         on_freeway, lat, lon, brg, path)
        oth = other_hold.update(_fast_over_slow(oth_f, oth_s), now, lat, lon)
        e = (sc if int(now / EV_ALT_S) % 2 == 0 else oth) or sc or oth   # only one in range -> just show it
      else:
        # non-Tesla (e.g. Lightning): prefer the DC-fast charger; only show a CLOSER slow L2 when the nearest
        # fast one is MORE than EV_FAST_DETOUR_MI further (driver 2026-06-28).
        e_fast = _pick_ev([c for c in ev_items if c.get("fast")], on_freeway, lat, lon, brg, path)
        e_slow = _pick_ev([c for c in ev_items if not c.get("fast") and not c.get("nearFast")], on_freeway, lat, lon, brg, path)
        e = ev_hold.update(_fast_over_slow(e_fast, e_slow), now, lat, lon)

      out["rest"] = ({"state": "ok", "dist_mi": r[1], "name": r[0].get("name"), "dir": r[0].get("dir", ""),
                      "town": r[0].get("town", "")} if r else {"state": "nodata"})
      if e:
        try:                                                # absolute compass direction TO the charger from here
          compass = _compass8(geo.bearing_deg(lat, lon, e[0]["lat"], e[0]["lon"]))
        except (KeyError, TypeError, ValueError):
          compass = ""
        ev = {"state": "ok", "dist_mi": e[1], "network": e[0].get("network") or "",
              "fast": e[0].get("fast", True), "town": e[0].get("town", ""), "compass": compass}
        if e[0].get("kw"):                                  # omit kW for the ~2% lacking it (decision #6)
          ev["kw"] = e[0]["kw"]
        if prices_on:
          ev.update(juice.line_fields(e[0], wall, clock_ok))
        out["ev"] = ev
      else:
        out["ev"] = {"state": "nodata"}

    # reason-everywhere (driver req 2026-08-13): the police-POLL state reason (speed <Nmph / budget
    # exceeded / daily limit / no source) is a diagnostic -- surface it on the police line even off a
    # freeway or without a POI. The "N mi ahead" ALERT stays freeway-only (set above); here we only
    # fill in a reason when the line would otherwise be a blank nodata.
    if out.get("police", {}).get("state") == "nodata" and not out["police"].get("err"):
      _, _pstate, _perr = police.snapshot()
      if _pstate != "ok" and _perr:
        out["police"] = {"state": "nodata", "err": _perr}

    if prices_on:
      out["prices"] = juice.status(wall, clock_ok) if clock_ok else {**juice.status(wall, False), "err": "clock not set"}
      # police._cur_speed: the same fresh-or-None GPS speed the police gate uses (no carState subscription here)
      banner = juice.banner(lat, lon, brg, police._cur_speed(), now, wall, clock_ok)
      if banner:
        out["juice"] = banner

    mem.put("LocationServices", out)
    rk.keep_time()


if __name__ == "__main__":
  main()
