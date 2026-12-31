#!/usr/bin/env python3
"""
mapdstate2pnw: GPS-driven, on-demand, whole-STATE map auto-download for the official pfeiferj mapd
binary, replacing the old fixed WA/OR/ID auto-download.

The mapd binary ships with every speed/curve CONTROL disabled (safe default) and downloads no map
data on its own. This daemon watches the current GPS fix each loop: whenever mapd has no tile loaded
for the car's position ("uncovered"), it asks mapd to download the WHOLE region the car is currently
in — the enclosing US state (never the whole US as a country), or the enclosing nation for a non-US
fix (e.g. a whole-Canada download for British Columbia, since mapd has no province granularity) — via
a `mapdIn` download message. It re-arms automatically every time the car enters a new uncovered
region (a fresh state/nation, or the same one again after "Refresh this location map" deleted its
tiles) and requests on ANY network, metered or not: the owner would rather burn cellular data on an
interstate than be stranded without maps in the back country. It never downloads a tiny per-tile
area (that leaves gaps between drives) and never a whole-country US download (states only, always).

Speed-limit DISPLAY works as soon as the region's maps are present; the user opts into speed/curve
CONTROL later via MapdSettings — this daemon never enables control.
"""
import json
import math
import os
import shutil
import subprocess
import time
import openpilot.cereal.messaging as messaging
from opendbc.car.structs import car
from openpilot.common.gps import get_gps_location_service
from openpilot.common.params import Params
from openpilot.common.realtime import set_core_affinity
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.pnw_vehicle import PnwVehicle   # gpssel2pnw: car_gps capability
from openpilot.selfdrive.controls.lib.speedadjust_pnw.sign_limit import SANE_MAX_SL
from openpilot.system.mapd import installer               # mapdheal2pnw: self-heal relaunch
from openpilot.system.mapd import coverage                # mapdstate2pnw: GPS -> region + download key

OSM_OFFLINE_DIR = "/data/media/0/osm/offline"   # where mapd stores downloaded region tiles
OVERRIDE_WARN_AFTER_S = 30.0   # logmessaged runs by then
MAPD_WATCHDOG_LOOPS = 45   # mapdheal2pnw: loops (~s) mapd may be silent before we self-heal relaunch it
# mapdstate2pnw: mapd's own download tile grid (mapd settings/const.go GROUP_AREA_BOX_DEGREES) — tiles
# land on disk as OSM_OFFLINE_DIR/<lat>/<lon>/... where lat/lon are floored to this grid. Mirrored here
# so "Refresh this location map" deletes exactly the directories mapd's own downloader would (re)create.
TILE_GRID_DEGREES = 2
# mapdstate2pnw: while still uncovered in the SAME region, don't resend a download request more often
# than this — only a region CHANGE re-triggers immediately. Bounds the retry-in-case-mapd's-socket-
# wasn't-up-yet resend (the old code's "resend every loop" behavior) to a sane cadence instead of 1 Hz.
REGION_RESEND_INTERVAL_S = 60.0
# mapdgate2pnw: bound that resend. A whole-STATE download is expensive and mapd has NO incremental
# fetch -- every retry refetches the entire region -- so a region that keeps coming back uncovered
# (tiles that never load, a genuine gap in mapd's coverage, a pull that failed) turns the 60 s resend
# above into an unbounded whole-state download loop for as long as the car sits there. That is the
# "maps downloading the whole drive" symptom. Escalate geometrically after each failed attempt and
# cap, so a stuck region degrades to an occasional retry instead of hammering. Deliberately still
# retries forever at the cap: the owner would rather burn cellular than be stranded without maps.
# A region CHANGE, coverage arriving, or "Refresh this location map" all reset the escalation.
REGION_MAX_RESEND_INTERVAL_S = 1800.0   # 30 min
# mapdgrace2pnw: how long a region's tile must read NOT loaded -- with a steady fix and mapdOut
# reporting -- before it counts as uncovered and may be requested. mapd loads a tile only while it
# processes a gpsLocation message, and this process reacts to that same message first. On 111 of 113
# observed boots 09-02..09-14 the tile loaded 0.1-1.9 s after the check (1 Hz qlogs; 0.075 / 0.119 s
# in the two full-rate rlogs), yet each boot sent a whole-state download for maps already on disk
# (drives/2026-09-14/map-redownload/DRIVE_REPORT.md). 10 s is >5x that worst case and leaves room for
# mapd missing a 1 Hz GPS message or a 1 s load retry (mapLoadRetryDelay) on a busy boot, while a
# genuinely uncovered region waits 10 s against a 2-3 min whole-state pull. The 09-03 corrupt-tile run
# (47-57 s unloaded per sampled minute) still requests.
COVERAGE_GRACE_S = 10.0
# gpsfix2pnw: no GPS message for this long = the receiver is SILENT (qcomgpsd not running, a tunnel).
# Only names the logged state; it gates nothing. gpsLocation is 1 Hz, so 3 s is two missed fixes.
GPS_SILENT_S = 3.0


def gps_fix_state(sm, service: str, now: float) -> str:
  """gpsfix2pnw: 'fix' | 'nofix' | 'silent' for the device receiver, from the LAST message received.

  'nofix' means messages are arriving but the receiver says it has no fix (`hasFix` False --
  qcomgpsd sets it from verticalAccuracy != 500, ubloxd from NAV-PVT flags bit 0). Such a message
  still carries a latitude/longitude: at the Sat 2026-09-12 06:28:57 PT cold start those were
  2.18-2.42 km from the truck, and the bridge used to write them as the position."""
  if not sm.seen[service] or now - sm.recv_time[service] > GPS_SILENT_S:
    return "silent"
  return "fix" if sm[service].hasFix else "nofix"


# gpssel2pnw: select the CAR's own CAN GPS fix for LastGPSPositionPnw while it is provably live
# (docs/pnw/GPSSEL2PNW.md s2). Measured on the 2026-09-11..13 weekend + the 2026-09-08 I-5 evening:
# the truck fix sat 1.6 m vs the device's 3.0 m median from the lane, was usable on 99.98% vs 98.6% of
# moving ticks, and kept reporting through both cold starts and the SR 99 tunnel.
MPH_TO_MS = 0.44704
# The CarGps publisher (opendbc ford/ or tesla/carstate.py _publish_car_gps) publishes ~1 Hz from card. Its
# `ts` changes on every publish; unchanged for this long = card or the publisher is gone.
CAR_GPS_SILENT_S = 2.5
# `age` = seconds since the CAN frame arrived, at publish. 0.00-1.03 s on every one of 68,175 weekend
# publishes (it is the decimation phase); larger = frames stopped (the 2026-09-05 wrong-bus class).
CAR_GPS_MAX_AGE_S = 2.0
# The frame keeps arriving but its CONTENT is frozen: lat, lon and heading all unchanged on this many
# consecutive publishes while moving. One repeat is normal (a decimated publish can land twice on one
# frame); three identical publishes is not.
CAR_GPS_FROZEN_PUBLISHES = 3
# Healthy consecutive publishes before the car is (re)selected, so a borderline feed cannot flap the
# position between two receivers ~6 m apart every second.
CAR_GPS_REACQUIRE_PUBLISHES = 3
# "Moving", for the freeze test. mapd_configd must not subscribe to carState (background-process
# rule), so vEgo is not available; motion comes from the truck's own GPS speed (integer MPH, so this
# is >= 3 mph) or from the DEVICE fix speed, whose threshold sits above its standstill noise: device
# speed exceeded 1 m/s on 3.6% of 8,313 standstill fixes this weekend, maximum 4.17 m/s.
CAR_GPS_MOVING_MS = 1.0
DEVICE_GPS_MOVING_MS = 5.0
# How often to re-read CarParams for the capability (it is rewritten once per drive by card).
CAR_CAPABILITY_RECHECK_S = 5.0
# gpsdr2pnw (owner 2026-09-13, "prefer the good comma fix"): the truck's fix is DEGRADED when its own
# HDOP reads >= 3.8 -- on the weekend + I-5 data that happened only in the SR 99 tunnel (3.8-4.2,
# presumably dead reckoning), at the Sat 06:24 cold start and for 6 min parked after the Sat 14:12
# boot. HDOP is the only quality signal CarGps carries: `sats` is the DBC's constant Invalid value,
# and the 0x463 fault/inferred-position flags are not decoded. HDOP's Unknown/Invalid sentinels
# (6.0/6.2) are >= 3.8 too, so an unknown quality counts as degraded. Degraded for more than
# CAR_GPS_DR_ENTER_S while the device has a fresh fix -> the device fix is used; the truck returns
# after CAR_GPS_DR_EXIT_S of good HDOP (hysteresis: one good or bad publish changes nothing).
CAR_GPS_DR_HDOP = 3.8
CAR_GPS_DR_ENTER_S = 10.0
CAR_GPS_DR_EXIT_S = 5.0
# gpsdrgate2pnw (Fable, gpsdr2pnw review): the device may take a degraded truck's blob only
#  - while MOVING (the owner's case is the tunnel). The one weekend firing was parked: Sat 14:12, HDOP 3.8
#    for 381 s with the truck's position exactly right, while the device jittered 3.7 m mean / 8.7 m max
#    with a wandering bearing. The preference is held CAR_GPS_DR_EXIT_S after the last moving publish, so
#    crawling around 3 mph cannot swap receivers (~6 m apart) on every publish;
#  - with a device fix that has been a steady `fix` for CAR_GPS_DR_ENTER_S. qcomgpsd publishes no accuracy
#    (hasFix is only verticalAccuracy != 500), and the first hasFix samples after the Sat 06:28 cold start
#    were 56-72 m off.
# truckdecode2pnw: the truck's OWN dead-reckoning flag (0x463 GPS_Actual_vs_Infer_pos, CarGps `dr`/`drAge`) is
# logged next to this inferred state and selects NOTHING. On the 24 local rlog segments it never read 0 while the
# inference said DR, but it has been seen in one cold start and one recovery, never entering DR and never in a
# tunnel -- not enough to take control from the inference (docs/pnw/GPSSEL2PNW.md s5).
# gpslag2pnw: `fix_ts` = the monotonic time a written fix was VALID, so a consumer can project it to the
# instant it decides on (ICBM, ces_pnw). Owner decision 2026-09-13: the device fix is its arrival here
# minus the MEASURED qcomgpsd latency (GNSS time is wrong until the clock syncs after boot); the truck fix
# is its CAN receipt (`ts` minus the publish-time `age`). The truck position is itself ~0.2 s older than
# its receipt (GPS_TRUCK_VS_COMMA.md s2, per boot -0.08..+0.62 s); no constant is applied for that.
DEVICE_GPS_FIX_LATENCY_S = 0.57   # fix epoch -> gpsLocation publish, p1/50/99 0.43/0.57/0.67 s, 23,410 fixes
# mapdcargps2pnw: once the relay has started, the ONE routine way it can stop is that neither receiver
# produced a fix. That has to be logged: a starved mapd does not go quiet, it keeps publishing mapdOut
# at 20 Hz with FROZEN speedLimit/highwayClass and tileLoaded=true, `sm.alive` stays True, and nothing
# downstream can tell. Both feeds run at ~1 Hz and the truck's own silence threshold is
# CAR_GPS_SILENT_S = 2.5 s, so 5 s cannot flap on ordinary decimation while still landing the line
# near the start of the outage.
EXT_STALL_S = 5.0


class CarGpsSource:
  """Freshness judgment for the CarGps mem-param, one read per loop.

  update() returns the fix to write when THIS read is a new, healthy publish and the car has been
  healthy for CAR_GPS_REACQUIRE_PUBLISHES publishes; otherwise None. `kind` names what the feed is
  doing (ok / dr / reacquiring / absent / unreadable / silent / invalid / stale_can / frozen) and
  `detail` the numbers behind it, for the change-only source log. `dr` = usable but degraded (see
  CAR_GPS_DR_HDOP); main() then prefers a fresh device fix.

  Freshness is judged on what THIS process observes (when a publish's `ts` first changed), never by
  comparing the publisher's wall-clock `ts` with ours: every boot runs on a bogus pre-sync wall clock
  for its first 7-68 s, and a sync jump would read as a dead feed.

  Residual, not detectable here: content frozen at 0 mph while the device has no fix either. Nothing
  in this process knows the truck is moving then (no carState, by rule)."""

  def __init__(self) -> None:
    self.kind = "absent"
    self.detail = "no CarGps read yet"
    self._ts = None        # CarGps `ts` of the last publish seen
    self._seen_at = 0.0    # monotonic time that publish was first seen
    self._key = None       # (lat, lon, hdg) of the last valid publish
    self._repeats = 0      # consecutive valid publishes, while moving, with an unchanged _key
    self._healthy = 0      # consecutive healthy publishes
    self.age = 0.0         # gpslag2pnw: CAN frame age of the last healthy publish (-> fix_ts)
    self.dr = False        # gpsdr2pnw: degraded (HDOP) long enough that a fresh device fix is preferred
    self._poor_since = None  # monotonic time of the first publish in the current HDOP >= DR run
    self._good_since = None  # while dr: monotonic time of the first publish in the current good run
    self._moving_at = None   # gpsdrgate2pnw: monotonic time of the last valid publish judged moving
    self.truck_dr = None     # truckdecode2pnw: the truck's own flag, 1 inferred / 0 actual / None unknown (telemetry)

  @property
  def usable(self) -> bool:
    return self._healthy >= CAR_GPS_REACQUIRE_PUBLISHES

  def dr_yields(self, now: float) -> bool:
    """gpsdrgate2pnw: degraded AND moving (or stopped less than CAR_GPS_DR_EXIT_S ago)."""
    return self.dr and self._moving_at is not None and now - self._moving_at <= CAR_GPS_DR_EXIT_S

  def _bad(self, kind: str, detail: str) -> None:
    self._healthy = 0
    self.kind, self.detail = kind, detail
    return None

  def update(self, cg, now: float, device_speed: float | None) -> dict | None:
    if cg is None:
      self.truck_dr = None
      return self._bad("absent", "no CarGps published")
    try:
      ts = float(cg["ts"])
      lat, lon, hdg = float(cg["lat"]), float(cg["lon"]), float(cg["hdg"])
      spd_mph, age, hdop = float(cg["spd"]), float(cg["age"]), float(cg["hdop"])
    except (TypeError, KeyError, ValueError) as e:
      self.truck_dr = None
      return self._bad("unreadable", f"CarGps unreadable: {type(e).__name__}")
    if ts != self._ts:
      self._ts, self._seen_at = ts, now
    else:
      if now - self._seen_at > CAR_GPS_SILENT_S:
        self.truck_dr = None
        return self._bad("silent", f"no new CarGps publish for {now - self._seen_at:.1f} s")
      return None   # the same publish read again: nothing new to judge or write
    # truckdecode2pnw: the truck's own flag, TELEMETRY ONLY. Optional keys (an older opendbc publishes neither), so
    # they are read apart from the fields above and can never make a publish unreadable. A flag whose own Nav_2
    # frame is older than CAR_GPS_MAX_AGE_S is unknown, never a stale "actual".
    dr, dr_age = cg.get("dr"), cg.get("drAge")
    self.truck_dr = (int(dr) if dr in (0, 1) and isinstance(dr_age, (int, float)) and 0.0 <= dr_age <= CAR_GPS_MAX_AGE_S
                     else None)
    # DBC sentinels decode to out-of-range numbers (lat raw 255 -> 166 deg, heading 65535 -> 655.35,
    # speed 254/255 = Unknown/Invalid). 360.0 itself is valid: round(359.96, 1) is logged as 360.0.
    if not all(map(math.isfinite, (lat, lon, hdg, spd_mph, age, hdop))) or abs(lat) > 90.0 or abs(lon) > 180.0 \
       or not 0.0 <= hdg <= 360.0 or not 0.0 <= spd_mph < 254.0:
      return self._bad("invalid", f"out of range lat={lat} lon={lon} hdg={hdg} spd={spd_mph}")
    if not 0.0 <= age <= CAR_GPS_MAX_AGE_S:
      return self._bad("stale_can", f"CAN frame age {age:.2f} s at publish")
    # gpsdr2pnw: degraded-quality state, judged on every valid publish, independent of the checks below
    if hdop >= CAR_GPS_DR_HDOP:
      self._good_since = None
      self._poor_since = now if self._poor_since is None else self._poor_since
      self.dr = self.dr or now - self._poor_since > CAR_GPS_DR_ENTER_S
    else:
      self._poor_since = None
      if self.dr:
        self._good_since = now if self._good_since is None else self._good_since
        self.dr = now - self._good_since < CAR_GPS_DR_EXIT_S
    spd_ms = spd_mph * MPH_TO_MS
    moving = spd_ms > CAR_GPS_MOVING_MS or (device_speed is not None and device_speed > DEVICE_GPS_MOVING_MS)
    self._moving_at = now if moving else self._moving_at
    key = (lat, lon, hdg)
    self._repeats = self._repeats + 1 if (moving and key == self._key) else 0
    self._key = key
    if self._repeats >= CAR_GPS_FROZEN_PUBLISHES - 1:
      detail = f"lat/lon/hdg unchanged on {self._repeats + 1} publishes while moving"
      return self._bad("frozen", detail + f" (car {spd_mph:.0f} mph, device {device_speed} m/s)")
    self._healthy += 1
    self.age = age
    if not self.usable:
      self.kind, self.detail = "reacquiring", f"{self._healthy}/{CAR_GPS_REACQUIRE_PUBLISHES} healthy publishes"
      return None
    if self.dr:
      phase = (f">= {CAR_GPS_DR_HDOP} for {now - self._poor_since:.0f} s" if self._poor_since is not None
               else f"good for {now - self._good_since:.0f} of {CAR_GPS_DR_EXIT_S:.0f} s")
      still = "moving" if moving else ("never moved" if self._moving_at is None else f"stopped {now - self._moving_at:.0f} s")
      self.kind, self.detail = "dr", f"HDOP {hdop} ({phase}), {still}, CAN frame age {age:.2f} s"
    else:
      self.kind, self.detail = "ok", f"CAN frame age {age:.2f} s, HDOP {hdop}"
    return {"latitude": lat, "longitude": lon, "bearing": hdg % 360.0, "speed": spd_ms}


def next_limit_payload(next_sl, next_dist, now: float) -> dict:
  """limitahead2pnw: the NextMapSpeedLimit mem-param -- mapd's UPCOMING limit (m/s) and the distance to where it
  starts (m), stamped with this loop's monotonic time so speedadjust can reject a stale value (a dead bridge must
  read as "no announcement", never as the last one). mapd publishes 0 for "none"; a non-finite or non-positive
  value is normalised to sl=0 / d=0, i.e. an explicit, fresh "none"."""
  sl, d = float(next_sl), float(next_dist)
  if not (math.isfinite(sl) and math.isfinite(d)) or sl <= 0.0 or d <= 0.0:
    sl, d = 0.0, 0.0
  return {"sl": round(sl, 3), "d": round(d, 1), "ts": now}


def device_gps_ext_msg(g):
  """mapdcargps2pnw: the DEVICE fix, copied VERBATIM onto `gpsLocationExternal` for mapd.

  Verbatim and not re-derived, because the point of the relay is that mapd navigates from EXACTLY the
  position the rest of this process just chose. Re-deriving even one field would put a number on the
  wire that no receiver produced -- and `horizontalAccuracy` in particular is mapd's way-matching
  tolerance (see car_gps_ext_msg), so a substituted value changes which road mapd thinks we are on."""
  # valid=True to match the real publishers (ubloxd.py:178, qcomgpsd.py:366). Nothing on the car
  # reads sm.valid for this service today -- a mutant proving that SURVIVED Fable's pass -- but a
  # relayed Event that claims to be invalid would mislead any future consumer or replay.
  msg = messaging.new_message('gpsLocationExternal', valid=True)
  msg.gpsLocationExternal = g
  return msg


def car_gps_ext_msg(cg: dict, fix: dict):
  """mapdcargps2pnw: the truck's CAN fix as a `gpsLocationExternal` message, for mapd.

  `fix` is what CarGpsSource.update() just returned, so its lat/lon/bearing are range-checked and its
  `speed` is ALREADY m/s -- CarGps `spd` is MPH per the DBC and MPH_TO_MS is applied there. Taking the
  speed from the raw blob instead would publish MPH into an m/s field. `cg` is that same raw blob, for
  the two timestamps the selection itself does not keep.

  Everything this feed does not carry (flags, altitude, vNED, the accuracies) is left at its capnp
  default: an invented value would make an absent measurement look taken. Two of those defaults are
  load-bearing rather than tidy, and BOTH were wrong in the first draft of this feature:

  * `horizontalAccuracy` must stay 0. mapd uses it as its WAY-MATCHING TOLERANCE --
    `max_dist := max(location.HorizontalAccuracy(), 5) + w.Width()` (pfeiferj mapd maps/way.go:361).
    Anything above 5 widens matching; a plausible-looking `hdop * 5` would widen it by 6-18 m at the
    HDOP 1.2-3.6 the truck reports entering a tunnel, making adjacent-ramp mis-matching MORE likely --
    the exact phantom-slowdown class this work exists to fight. qcomgpsd publishes 0 here too.
  * `satelliteCount` must stay 0. `GPS_Sat_num_in_view` is 5 bits, range [0|29], with
    `VAL_ 31 "Invalid" 30 "Unknown"` (ford_lincoln_base_pt.dbc VAL_ 1124), and across every ces_events
    log under drives/ the truck sent 31 on 83,084 publishes, 30 on 133, and a real count on none. The
    "31 satellites" that helped motivate this feature is a sentinel, not a measurement."""
  # valid=True to match the real publishers (ubloxd.py:178, qcomgpsd.py:366). Nothing on the car
  # reads sm.valid for this service today -- a mutant proving that SURVIVED Fable's pass -- but a
  # relayed Event that claims to be invalid would mislead any future consumer or replay.
  msg = messaging.new_message('gpsLocationExternal', valid=True)
  g = msg.gpsLocationExternal
  g.latitude, g.longitude = fix["latitude"], fix["longitude"]
  g.bearingDeg = fix["bearing"]
  g.speed = fix["speed"]          # m/s
  g.hasFix = True                 # only ever built at the car write site, i.e. the selection chose it
  g.source = 'car'
  # The FIX is `age` older than the publish: CarGps `ts` is the publisher's wall clock when it wrote
  # the blob, and `age` is how old the CAN frame already was by then (0.0-1.03 s measured). Stamping
  # `ts` would date the fix to when we heard about it. CarGpsSource compares `ts` for change but never
  # range-checks it, so a non-finite or absurd clock must not reach int() and raise in this daemon; the
  # wall clock is also bogus for the first 7-68 s of a boot, before it syncs (qcomgpsd has the same
  # caveat, and nothing in mapd reads this field).
  fix_epoch = float(cg["ts"]) - float(cg["age"])
  if math.isfinite(fix_epoch) and 0.0 <= fix_epoch < 4.1e9:   # epoch seconds, through 2099; inside Int64 ms
    g.unixTimestampMillis = int(fix_epoch * 1000.0)
  return msg


def car_gps_capability(params, prev_bytes, prev_capable: bool) -> tuple[bool, bytes | None]:
  """gpssel2pnw: PnwVehicle(CarParams).car_gps -> (capable, the CarParams bytes it was judged from).

  `CarParams` (not CarParamsPersistent): it is cleared at every onroad transition and rewritten by
  card for the car actually attached, so a device moved between the cars never inherits the other
  car's capability. Absent (offroad, before card fingerprints) = not capable. Parsed only when the
  bytes change; a parse failure is logged (once per distinct CarParams) and reads as not capable."""
  b = params.get("CarParams")
  if b is None:
    return False, None
  if b == prev_bytes:
    return prev_capable, b
  try:
    return bool(PnwVehicle(messaging.log_from_bytes(b, car.CarParams)).car_gps), b
  except Exception:
    cloudlog.exception("mapd_configd: CarParams unreadable; car GPS selection OFF for this CarParams")
    return False, b


def next_region_interval(attempts: int) -> float:
  """Seconds to wait before re-requesting the SAME still-uncovered region.

  `attempts` = how many requests we have already sent for this region. The first retry keeps the
  plain REGION_RESEND_INTERVAL_S, which covers the common benign case of mapd missing the message
  because its mapdIn socket wasn't up yet; every further failure doubles, capped.
  """
  if attempts <= 1:
    return REGION_RESEND_INTERVAL_S
  # Clamp the exponent before the pow: 2.0 ** 1024 raises OverflowError, and anything past ~5
  # already saturates the cap, so this only removes a crash, never changes a returned value.
  return min(REGION_RESEND_INTERVAL_S * (2.0 ** min(attempts - 1, 16)), REGION_MAX_RESEND_INTERVAL_S)


class RegionRetry:
  """Per-REGION retry bookkeeping for the whole-state download request.

  Keyed by region, and deliberately NOT cleared when the car regains coverage. mapd's `tileLoaded`
  is per 0.25-degree AREA, not per state, so coverage at one spot says nothing about the rest of the
  state. An episode-scoped counter therefore did nothing for a moving car: drive into a bad area ->
  uncovered -> whole-state pull; drive out -> covered -> counter wiped; next bad area -> immediate
  whole-state pull again. That is the reported symptom ("a lot of maps downloading while I'm
  driving"), so the state has to outlive the uncovered episode to bound anything.

  Keeping it per region (rather than one `last_requested_region` string) also bounds the border
  case: mapd's state bboxes are lat/lon rectangles whose edges cut across real roads -- WA's
  min_lat 45.5438 runs through NE Portland -- so a car on such a road alternates region A/B/A/B.
  With one string every flip looked "new" and re-requested immediately; with a dict each region
  keeps its own interval and the alternation is bounded.
  """

  def __init__(self) -> None:
    self._state: dict[str, list] = {}   # region -> [idle_since_ts, attempts]

  def attempts(self, region: str) -> int:
    st = self._state.get(region)
    return 0 if st is None else int(st[1])

  def forget(self, region: str) -> None:
    """Drop a region's history so the next uncovered loop requests it immediately. Used by
    "Refresh this location map", which deletes the tiles on purpose and must re-fetch now."""
    self._state.pop(region, None)

  def hold(self, region: str, now: float) -> None:
    """A pull for this region is RUNNING: push the clock forward so the interval measures idle time
    after the pull ENDS, not time since the request was sent.

    Without this the backoff barely engages: a whole-state pull takes minutes, requests are
    suppressed while it runs, and by the time it finishes the interval has already elapsed -- so the
    first several tiers fire back-to-back with no gap at all.
    """
    st = self._state.get(region)
    if st is not None:
      st[0] = now

  def due(self, region: str, now: float) -> bool:
    st = self._state.get(region)
    if st is None:
      return True   # never requested this region -> ask now
    return now - st[0] > next_region_interval(int(st[1]))

  def record(self, region: str, now: float) -> int:
    """Note that a request was just sent; returns the new attempt count for this region."""
    st = self._state.get(region)
    if st is None:
      self._state[region] = [now, 1]
      return 1
    st[0] = now
    st[1] = int(st[1]) + 1
    return int(st[1])


class CoverageGrace:
  """mapdgrace2pnw: "mapd has no tile loaded" is only "uncovered" once mapd has had a fair chance.

  An EPISODE is an unbroken run of loops with a steady GPS fix, mapdOut reporting, and the tile not
  loaded. A region may be requested once it has been the fix's region for COVERAGE_GRACE_S inside the
  episode. Anything else ends the episode, so the window starts again
  - at the first fix this process sees,
  - after a fix gap (mapd needs a GPS message to load anything),
  - after mapdOut goes silent (a restarted mapd has an empty state again; a dead one is not "uncovered"),
  and a region entered mid-episode gets its own window, because mapd loads the new square from the same
  GPS message that tells this process the region changed. The window is kept per region rather than one
  clock restarted on every change, so a fix jittering across a state bbox edge cannot hold a genuinely
  uncovered region off forever.

  Rule 2: the episode start, its end (resolved with the time the tile took, or reset and why) and each
  expiry are logged, change-only; so is a fix with mapdOut silent. `avoided_request` on the end line =
  the pre-grace code would have sent a request during this episode, which is what the report counts.
  """

  def __init__(self) -> None:
    self._start = None          # monotonic start of the current episode (None = no episode)
    self._since: dict = {}      # region -> monotonic time it first was the fix's region this episode
    self._expired: set = set()  # regions whose window has passed this episode
    self._avoided = False       # a request the pre-grace code would have sent was held back this episode
    self._episodes = 0          # episodes started by this process (1 = the first after start)
    self._silent_since = None   # monotonic start of "fix but mapdOut silent" (None = not in that state)

  def update(self, now: float, fix: bool, mapd_reporting: bool, tile_loaded: bool, region, request_due: bool) -> bool:
    """True when `region` has read unloaded for COVERAGE_GRACE_S. `request_due` = every other request
    condition holds this loop (what the pre-grace code requested on)."""
    silent = fix and not mapd_reporting
    if silent and self._silent_since is None:
      self._silent_since = now
      cloudlog.error("mapd_configd: coverage unknown: GPS fix but mapdOut silent -- no download request until mapd reports")
    elif not silent and self._silent_since is not None:
      state = f"mapdOut {'reporting' if mapd_reporting else 'still silent'}, fix {fix}"
      cloudlog.warning(f"mapd_configd: coverage mapdOut silence with a fix ended after {now - self._silent_since:.1f} s ({state})")
      self._silent_since = None

    if not (fix and mapd_reporting and not tile_loaded):
      if self._start is not None:
        took, detail = now - self._start, f"({sorted(map(str, self._since))}; avoided_request={self._avoided})"
        if not fix:
          cloudlog.warning(f"mapd_configd: coverage grace reset after {took:.2f} s: GPS fix lost {detail}")
        elif not mapd_reporting:
          cloudlog.warning(f"mapd_configd: coverage grace reset after {took:.2f} s: mapdOut silent {detail}")
        else:
          cloudlog.warning(f"mapd_configd: coverage grace resolved: tile loaded after {took:.2f} s {detail}")
        self._start, self._avoided = None, False
        self._since.clear()
        self._expired.clear()
      return False

    if self._start is None:
      self._start = now
      self._episodes += 1
    if region not in self._since:
      prev = f"region change from {sorted(map(str, self._since))}" if self._since else f"episode {self._episodes}"
      self._since[region] = now
      cloudlog.warning(f"mapd_configd: coverage grace start {region} ({prev}): tile not loaded, waiting {COVERAGE_GRACE_S:.0f} s")
    if region in self._expired:
      return True
    if now - self._since[region] >= COVERAGE_GRACE_S:
      self._expired.add(region)
      waited = now - self._since[region]
      cloudlog.warning(f"mapd_configd: coverage grace expired: {region} still not loaded after {waited:.2f} s -> uncovered (request_due={request_due})")
      return True
    self._avoided = self._avoided or request_due
    return False


def _grid_cells_for_bbox(bbox: list[float]) -> list[tuple[int, int]]:
  """The (lat, lon) tile-grid cell origins (TILE_GRID_DEGREES apart) covering a region's
  [min_lon, min_lat, max_lon, max_lat] bbox — mirrors mapd's settings/download.go adjustedBounds() +
  downloadBounds() loop in Python. Handles an antimeridian-crossing bbox (min_lon > max_lon, e.g.
  Alaska/Russia) by splitting into two longitude ranges."""
  min_lon, min_lat, max_lon, max_lat = bbox
  box = TILE_GRID_DEGREES

  def _adjusted(lo: float, hi: float) -> tuple[int, int]:
    a_lo = int(math.floor(lo / box)) * box
    a_hi = int(math.floor(hi / box)) * box
    if hi > a_hi:
      a_hi += box
    return a_lo, a_hi

  a_min_lat, a_max_lat = _adjusted(min_lat, max_lat)
  if min_lon <= max_lon:
    lon_ranges = [_adjusted(min_lon, max_lon)]
  else:
    lon_ranges = [_adjusted(min_lon, 180.0), _adjusted(-180.0, max_lon)]

  cells = []
  lat = a_min_lat
  while lat < a_max_lat:
    for a_min_lon, a_max_lon in lon_ranges:
      lon = a_min_lon
      while lon < a_max_lon:
        cells.append((lat, lon))
        lon += box
    lat += box
  return cells


def _delete_region_tiles(region: str, is_us_state: bool) -> int:
  """Delete for the "Refresh this location map" toggle: removes the offline tile directories mapd
  downloaded for `region`, so the uncovered-state auto-download logic below re-fetches it fresh next
  loop. Returns the number
  of directories actually removed (0 if the region is unknown or nothing was on disk).

  `is_us_state` MUST come from the same _locate()/region_and_key_for_gps() lookup that produced
  `region` — region_bbox() needs it to pick the right table for the 20 state/nation collision codes
  (e.g. "CA" = California the US state AND Canada the nation). Without it, a Whistler BC ("CA" =
  Canada) refresh would delete California's tiles instead (region_bbox()'s old states-first guess).

  Every delete target is re-derived from mapd_configd-computed integers (never user/param input) via
  _grid_cells_for_bbox, and is still re-checked against OSM_OFFLINE_DIR's realpath before rmtree —
  belt-and-suspenders so this can never remove anything outside the offline-tiles directory."""
  bbox = coverage.region_bbox(region, is_us_state)
  if bbox is None:
    return 0
  base = os.path.realpath(OSM_OFFLINE_DIR)
  removed = 0
  for lat, lon in _grid_cells_for_bbox(bbox):
    target = os.path.realpath(os.path.join(OSM_OFFLINE_DIR, str(lat), str(lon)))
    if target == base or os.path.dirname(target) == target or os.path.commonpath([base, target]) != base:
      continue  # never touch OSM_OFFLINE_DIR itself or anything resolving outside it
    if os.path.isdir(target):
      try:
        shutil.rmtree(target)
        removed += 1
      except OSError:
        cloudlog.exception(f"mapd_configd: RefreshLocationMap failed to remove {target}")
  return removed


def _mapd_process_alive() -> bool:
  """True if a process with mapd's file name exists — so the watchdog never double-launches one manager already
  has. Cheap /proc scan (only called when mapd has been silent a while). Never raises."""
  try:
    for pid in os.listdir("/proc"):
      if not pid.isdigit():
        continue
      try:
        with open(f"/proc/{pid}/comm") as f:
          if f.read().strip() == os.path.basename(installer.MAPD_BINARY)[:15]:   # comm is cut to 15 characters
            return True
        with open(f"/proc/{pid}/cmdline") as f:   # it still tests or downloads the binary, then it becomes mapd
          if f.read().split("\0")[1:-1] == installer.MAPD_CMD[1:]:
            return True
      except OSError:
        continue
  except OSError:
    pass
  return False


def _maps_on_disk() -> bool:
  """True if any OSM region tiles are present (i.e. maps have been downloaded at least once). Used to
  report a meaningful 'OK' after a reboot, when downloadProgress reflects no active/this-session pull."""
  try:
    with os.scandir(OSM_OFFLINE_DIR) as it:
      return any(True for _ in it)
  except OSError:
    return False


def main():
  set_core_affinity([2, 3])   # upcores3pnw: as mapd, away from plannerd on core 5
  params = Params()
  mem = Params("/dev/shm/params")   # CES + the on-road overlay read the legacy map params from here
  pm = messaging.PubMaster(['mapdIn'])
  gps_service = get_gps_location_service(params)
  sm = messaging.SubMaster(['mapdExtendedOut', 'mapdOut', gps_service])
  # mapdcargps2pnw: a u-blox device makes get_gps_location_service() return the VERY service the relay
  # publishes on, so this process would read its own writes back as the "device" fix and compare the
  # truck against itself. Not the case on the 3X (no /dev/ttyHS0, so UbloxAvailable is False and the
  # device fix is gpsLocation), but refuse loudly rather than close that loop silently if the hardware
  # ever changes.
  ext_self_feed = gps_service == 'gpsLocationExternal'
  if ext_self_feed:
    cloudlog.error("mapd_configd: the device GPS service IS gpsLocationExternal (u-blox present) -- the car-GPS " +
                   "relay is DISABLED, it would feed this process its own publishes")

  last_covered = None
  mapd_down = 0            # consecutive loops mapd (mapdExtendedOut) has been silent — debounces "down"
  mapd_out_down = 0        # nudgelesshighway2pnw: consecutive loops mapdOut has been silent — debounces
                            # the MapHighwayClass self-clear below the same way mapd_down debounces "down"
  waysel_warned = False          # waysel2pnw: one-shot guard so a broken bridge warns once, not at 20 Hz
  dl_status_warned = False
  mapd_refusal = None            # last LOGGED reason why mapd may not start
  mapd_child = None   # the mapd that this process started
  trim_warned = False
  started_at = now_fix = time.monotonic()
  override_checked = False
  last_requested_region = None   # region of the pull we last asked for (used to hold its retry clock)
  retry = RegionRetry()          # mapdgate2pnw: per-region escalating backoff, survives coverage
  grace = CoverageGrace()        # mapdgrace2pnw: "not loaded" must last COVERAGE_GRACE_S before a request
  fix_state = None               # gpsfix2pnw: last LOGGED device fix state (None = nothing logged yet)
  fix_state_since = 0.0          # gpsfix2pnw: monotonic time fix_state was entered
  nofix_dropped = 0              # gpsfix2pnw: no-fix samples NOT written since the last logged state
  car_gps = CarGpsSource()       # gpssel2pnw: freshness of the car's CAN GPS (CarGps mem-param)
  car_gps_capable = False        # gpssel2pnw: PnwVehicle(CarParams).car_gps, re-read every 5 s
  cp_bytes = None                # gpssel2pnw: the CarParams bytes car_gps_capable was judged from
  cp_checked_at = None           # gpssel2pnw: monotonic time of the last CarParams read
  gps_source = None              # gpssel2pnw: last LOGGED (src, car kind, truck DR flag)
  ext_pm = None                  # mapdcargps2pnw: gpsLocationExternal publisher, created on the FIRST relay
  ext_on = False
  ext_set_warned = False         # mapdcargpsdefault2pnw: one-shot "DisableMapdCarGps set while relaying" warning
  ext_param_warned = False                 # mapdcargps2pnw: the selected fix is currently being relayed to mapd
  ext_sent_at = 0.0              # mapdcargps2pnw: monotonic time of the last successful relay publish
  ext_send_failed = False        # mapdcargps2pnw: one-shot guard so a broken publish warns once, not at 1 Hz

  while True:
    sm.update(1000)  # paces the loop (blocks up to 1 s); no extra sleep

    # mapd2pnw bridge: the official pfeiferj mapd v2.0.6 publishes everything over CEREAL
    # (mapdOut / mapdExtendedOut), but CES (selfdrive/controls/lib/ces_pnw) and the on-road CES
    # overlay still read the legacy in-memory params the OLD mapd binary used to write directly
    # (MapTargetVelocities / LastGPSPositionPnw / MapSpeedLimit). Translate the cereal output into those
    # mem params so CES's map-curve trigger + the overlay "map" line come alive. Display/decision only;
    # actual map braking is the longitudinal_planner mapdOut.suggestedSpeed cap (separate, gated OFF).
    try:
      # gpsfix2pnw: write a position ONCE, when a message ARRIVES, and only if it has a fix.
      #  - hasFix: a no-fix message still carries lat/lon. Four of them, 2.18-2.42 km off, reached
      #    every consumer at the 2026-09-12 06:28:57 PT cold start (GPS_TRUCK_VS_COMMA.md s1).
      #  - on arrival, not while `alive`: this loop runs at mapdOut's 20 Hz, and `alive` stays True
      #    for 10 s after the last gpsLocation. The old code rewrote that last message with a FRESH
      #    `ts` for those 10 s, so `ts` said "now" about a fix up to 10 s old, and a no-fix sample
      #    could never expire. `ts` is now the time this fix was received, which is what every
      #    freshness check downstream (network_arbiterd, location_services) assumes it is.
      # Rule 2: fix loss and recovery are LOGGED, change-only, with how many no-fix samples were
      # withheld in the state being left. Without this a cold start or a tunnel is indistinguishable
      # from a healthy receiver in every log: the consumers just see an ageing `ts`. Logged BEFORE
      # this loop's sample is counted, so the count belongs to the state it describes.
      now_fix = time.monotonic()
      cur_fix_state = gps_fix_state(sm, gps_service, now_fix)
      if cur_fix_state != fix_state:
        cloudlog.event("mapd_configd_gps_fix", state=cur_fix_state, prev=fix_state, service=gps_service,
                       prev_duration_s=round(now_fix - fix_state_since, 1), nofix_dropped=nofix_dropped)
        fix_state, fix_state_since, nofix_dropped = cur_fix_state, now_fix, 0
      # gpssel2pnw: SELECT the car's own CAN GPS while it is provably live, else the device fix above.
      # Capability, never a fingerprint: PnwVehicle(CarParams).car_gps. Without it the
      # CarGps key is never even read, and every write below is the gpsfix2pnw device write, byte for
      # byte. The transport is the CarGps mem-param card ALREADY publishes at ~1 Hz -- no msgq
      # subscription (background-process rule) and no new writer.
      if cp_checked_at is None or now_fix - cp_checked_at >= CAR_CAPABILITY_RECHECK_S:
        cp_checked_at = now_fix
        capable, cp_bytes = car_gps_capability(params, cp_bytes, car_gps_capable)
        if capable != car_gps_capable:
          cloudlog.event("mapd_configd_car_gps_capability", capable=capable)
          # never carry feed state across cars; the next source state is logged afresh
          car_gps_capable, car_gps, gps_source = capable, CarGpsSource(), None
      car_fix = car_gps_blob = None
      if car_gps_capable:
        dev_speed = float(sm[gps_service].speed) if cur_fix_state == "fix" else None
        car_gps_blob = mem.get("CarGps", return_default=True)   # kept: mapdcargps2pnw re-reads `ts`/`age` off it
        car_fix = car_gps.update(car_gps_blob, now_fix, dev_speed)
      # gpsdr2pnw: a degraded truck fix yields to a FRESH device fix (and takes over again the moment
      # the device fix is not fresh: a dead-reckoned truck beats no position at all).
      # gpsdrgate2pnw: only while moving, and only to a device fix steady for CAR_GPS_DR_ENTER_S.
      device_steady = cur_fix_state == "fix" and now_fix - fix_state_since >= CAR_GPS_DR_ENTER_S
      use_car = car_gps_capable and car_gps.usable and not (car_gps.dr_yields(now_fix) and device_steady)
      ext_src = None   # mapdcargps2pnw: which of the two write sites below produced a fix, for the relay
      if sm.updated[gps_service]:
        g = sm[gps_service]
        if not g.hasFix:
          nofix_dropped += 1
        elif not use_car:
          t_arr = time.monotonic()
          mem.put("LastGPSPositionPnw", json.dumps({
            "latitude": float(g.latitude), "longitude": float(g.longitude),
            "bearing": float(getattr(g, "bearingDeg", 0.0)),
            "speed": float(getattr(g, "speed", 0.0)),  # m/s, for the location-services >45mph police gate
            # which receiver produced this fix: "device" here, "car" below
            "src": "device",
            "ts": t_arr,  # system-wide monotonic clock: lets the police gate reject stale speed
            "fix_ts": t_arr - DEVICE_GPS_FIX_LATENCY_S}))  # gpslag2pnw
          ext_src = "device"   # mapdcargps2pnw relay site 1 -- and it inherits the hasFix gate above
      if use_car and car_fix is not None:
        # One write per NEW healthy publish (~1 Hz), stamped when this process first saw it; the fix
        # itself is CAN-frame `age` older (0.0-1.03 s). bearing = the truck's heading, which held
        # within 2.6 deg at every stop where the device's wandered >10 deg at 22 of 46.
        mem.put("LastGPSPositionPnw", json.dumps({**car_fix, "src": "car", "ts": now_fix,
                                                           "fix_ts": now_fix - car_gps.age}))  # gpslag2pnw: CAN receipt
        ext_src = "car"   # mapdcargps2pnw relay site 2
      if car_gps_capable:
        # Rule 2: every source switch, and every change in WHY the car is not used, is logged once.
        src = "car" if use_car else ("device" if cur_fix_state == "fix" else "none")
        # truckdecode2pnw: the truck's own DR flag rides next to the inferred one (car == "dr"), and a change in it
        # alone is logged too, so every disagreement between the two is on record.
        if (src, car_gps.kind, car_gps.truck_dr) != gps_source:
          cloudlog.event("mapd_configd_gps_source", src=src, prev=gps_source[0] if gps_source else None,
                         car=car_gps.kind, car_detail=car_gps.detail, device=cur_fix_state,
                         device_fix_s=round(now_fix - fix_state_since, 1), truck_dr=car_gps.truck_dr)
          gps_source = (src, car_gps.kind, car_gps.truck_dr)
      # mapdcargps2pnw: RELAY the fix the two write sites above just selected onto gpsLocationExternal,
      # so MAPD navigates from exactly the position the rest of this process chose. No mapd patch is
      # needed and none is possible without a fork: pfeiferj's cereal/gps.go polls gpsLocationExternal
      # FIRST and LATCHES to it permanently on the first successful read. The service is otherwise
      # unused on this hardware -- 0 messages against gpsLocation's 60 in segment 0000018a--0740249822--8
      # (and on three further local rlogs), because ubloxd and pigeond are not running at all
      # (managerState 0/120 each against qcomgpsd's 120/120).
      #
      # WHY: the Chestnut GPU install is expected to interfere with the comma's own GPS, and mapd does
      # not check `hasFix` at all, so it would pick tiles, speed limits and curve candidates off a
      # degraded fix while the Python consumers above already fail over to the truck (gpssel2pnw) --
      # two halves navigating from different positions, with only one of them aware of it.
      #
      # WHY RELAY BOTH BRANCHES rather than only the car's (the v1 design):
      #  - mapd then stalls only when BOTH receivers are dead, which is exactly today's behaviour. A
      #    car-only publish stalled it on every ordinary truck-feed hiccup, and that stall is NOT
      #    benign: a starved mapd keeps publishing mapdOut at 20 Hz with frozen speedLimit/highwayClass
      #    and tileLoaded=true, so nothing downstream can tell -- including the MapHighwayClassTs the
      #    nudgeless-lane-change freeway gate reads, which would never expire.
      #  - it inherits gpsfix2pnw's `hasFix` gate for free (relay site 1 sits under it). mapd never
      #    checks hasFix itself; at the 2026-09-12 06:28:57 PT cold start it would have consumed four
      #    no-fix positions 2.18-2.42 km from the truck.
      #  - both halves stay in one coordinate frame at all times, which was the entire motivation.
      # Accepted trade-off: post-Chestnut, a tick where the truck feed is unhealthy hands mapd the
      # possibly-degraded device fix instead of stalling -- the same exposure the Python consumers
      # already accept whenever use_car is False, and a hasFix-gated degraded position beats a frozen
      # one. For the same reason the gate is the param and the capability ONLY: a liveness or
      # dead-reckoning gate the selection above does not have would make the two halves diverge again,
      # which is the problem this feature exists to remove. The selection already encodes liveness.
      #
      # The gate is read HERE, after the writes above, so that a raise out of it (UnknownKeyName: the key
      # is missing in params_keys.h) can only cost this loop its relay
      # and its mapd->CES bridge, never the LastGPSPositionPnw write every other consumer depends on.
      # Short-circuit order matters too: on a car without the capability the param is never even read.
      # mapdcargpsdefault2pnw: DisableMapdCarGps only gates the START of the relay. Once mapd has latched onto
      # gpsLocationExternal it can never fall back, so stopping the relay because a toggle was tapped would freeze
      # mapd on its last position (mapdOut keeps publishing, tileLoaded stays true) with nobody told. So: set while
      # relaying = keep relaying, warn ONCE, applies at the next start. (Residual, by design: if mapd_configd itself
      # restarts with the param set, ext_pm is None again and the relay does not resume.)
      try:
        ext_ok = False
        if car_gps_capable and not ext_self_feed:
          ext_disabled = params.get_bool("DisableMapdCarGps")
          ext_ok = ext_pm is not None or not ext_disabled
          if ext_disabled and ext_pm is not None:
            if not ext_set_warned:
              cloudlog.warning("mapd_configd: DisableMapdCarGps set while relaying -- applies after reboot " +
                               "(mapd cannot leave the external GPS mid-boot)")
              ext_set_warned = True
          else:
            ext_set_warned = False
      except Exception:
        # Fable 2026-09-16: the commit understated this. An UnknownKeyName here (the key is
        # missing in params_keys.h) does NOT cost "this loop" -- it fires EVERY loop at
        # 20 Hz and takes the whole mapd->CES bridge with it (MapSpeedLimit / MapHighwayClass /
        # MapTargetVelocities) until the rebuild. Only reachable by a hot-patch without a rebuild, which
        # the pre-drive sync rule already forbids, but the containment costs three lines: the relay turns
        # OFF and says why, once, and the bridge below keeps running. If the relay is ALREADY live, stopping it would
        # freeze mapd on its last position (it cannot leave the external GPS), so it is KEPT, loudly, once.
        if not ext_param_warned:
          if ext_pm is None:
            cloudlog.exception("mapd_configd: DisableMapdCarGps unreadable -- car-GPS relay OFF (fail safe); key missing in params_keys.h?")
          else:
            cloudlog.exception("mapd_configd: DisableMapdCarGps unreadable while relaying -- relay kept, applies after reboot")
          ext_param_warned = True
        ext_ok = ext_pm is not None
      if ext_src is not None and ext_ok:
        try:
          # Built here, inside the guard, so a malformed blob cannot escape into the outer bridge try
          # and cost this loop its MapSpeedLimit / RoadName / MapHighwayClass writes.
          msg = car_gps_ext_msg(car_gps_blob, car_fix) if ext_src == "car" else device_gps_ext_msg(sm[gps_service])
          if ext_pm is None:
            # Created on the FIRST relay, never at startup: a publisher in main()'s PubMaster would own
            # the gpsLocationExternal msgq queue from boot even with the param OFF, so "the default is
            # inert" would be true of the message count but not of the queue. Nothing contends for it
            # here (ubloxd/pigeond are not running) -- this just keeps OFF meaning OFF.
            ext_pm = messaging.PubMaster(['gpsLocationExternal'])
          ext_pm.send('gpsLocationExternal', msg)
          ext_sent_at, ext_send_failed = now_fix, False
          if not ext_on:
            cloudlog.event("mapd_cargps_ext_start", src=ext_src, car=car_gps.kind, car_detail=car_gps.detail,
                           device=cur_fix_state, truck_dr=car_gps.truck_dr)
            ext_on = True
        except Exception:
          # Rule 2: never silent, and never fatal to the bridge below. The realistic cause is
          # MultiplePublishersError -- ubloxd nominally owns this service and msgq gives the queue to
          # whichever process connected last. One line per failure RUN, not one per publish; ext_on
          # drops so a recovery logs a fresh start.
          if not ext_send_failed:
            cloudlog.exception("mapd_configd: gpsLocationExternal publish FAILED -- the selected fix is NOT " +
                               "reaching mapd, which keeps navigating from whatever it last latched onto")
            ext_send_failed = True
          ext_on = False
      elif ext_on and (not ext_ok or now_fix - ext_sent_at > EXT_STALL_S):
        cloudlog.event("mapd_cargps_ext_stop",
                       reason=("the car_gps capability is gone (CarParams cleared, or moved to the other car)"
                               if not car_gps_capable else
                               "the relay gate closed (self-feed refused)" if not ext_ok else
                               f"neither receiver produced a fix for {now_fix - ext_sent_at:.1f} s"),
                       car=car_gps.kind, car_detail=car_gps.detail, device=cur_fix_state,
                       note="mapd will NOT fall back to gpsLocation -- it is now stalled on its last position")
        ext_on = False
      if sm.alive['mapdOut']:
        mapd_out_down = 0
        mo = sm['mapdOut']
        # m/s; 0 = none. mapd v2.5.0 gives 145 km/h for a road without a limit: over SANE_MAX_SL it is no limit, for all readers.
        mem.put("MapSpeedLimit", str(float(mo.speedLimit) if mo.speedLimit <= SANE_MAX_SL else 0.0))
        # limitahead2pnw: the UPCOMING limit + distance, so speedadjust can slow down BEFORE a lower limit instead
        # of 3 s after it (drives/2026-09-24/limit-drop-1857). Written in the same loop as MapSpeedLimit so the two
        # describe the same mapdOut message.
        mem.put("NextMapSpeedLimit", next_limit_payload(mo.nextSpeedLimit, mo.nextSpeedLimitDistance,
                                                                    time.monotonic()))
        # location2pnw: bridge the road identity/class so pnw_location_services can name the road and
        # freeway-gate its "happening ahead" lookups. roadContext enum -> 'freeway'|'city'|'unknown'.
        mem.put("RoadName", mo.roadName or "")
        mem.put("WayRef", mo.wayRef or "")
        mem.put("RoadContext", str(mo.roadContext))
        # dmroad2pnw: bridge oneWay + lane count so driver monitoring (DmMode=Highway) can relax on a
        # divided multi-lane carriageway even where mapd doesn't class it 'freeway' (oneWay && lanes>=2).
        mem.put("MapOneWay", "1" if mo.oneWay else "0")
        mem.put("MapLanes", str(int(mo.lanes)))
        # mapd220-2pnw PHASE 1 (plumbing/telemetry only): bridge the three v2.2.0 mapdOut fields as
        # mem-params, mirroring the RoadContext/MapOneWay pattern above.
        # nudgelesshighway2pnw: MapHighwayClass now GATES the nudgeless auto-lane-change (desire_helper.py)
        # in addition to the ces_pnw telemetry read. A dead/stalled mapd must not latch a stale freeway
        # class forever, so bridge a monotonic write-timestamp alongside it (same pattern as the
        # LastGPSPositionPnw "ts" field above) — the reader rejects the class as unknown once this ages past
        # its freshness window, and the else-branch below explicitly self-clears it when mapdOut dies.
        mem.put("MapHighwayClass", str(mo.highwayClass))
        mem.put("MapHighwayClassTs", str(time.monotonic()))
        mem.put("MapWayId", str(int(mo.wayId)))
        mem.put("MapConditionalSpeedLimit", mo.conditionalSpeedLimit or "")
        # waysel2pnw (PURE OBSERVATION, never gates anything): mapd already publishes HOW CONFIDENT it
        # is about which OSM way we are on (waySelectionType: current/predicted/possible/extended/fail)
        # and how far off that way's centreline we are. Both have been in cereal since the v2.2.0
        # bridge and were forwarded NOWHERE, so every "the map said something implausible" question so
        # far has been unanswerable. Motivating case: I-5 NB at Tumwater 2026-09-03 19:01:44, mapd
        # reported hwyClass=motorway AND a 42 mph curve target on a 772 m-radius curve (true safe speed
        # ~98 mph) -- a ramp-shaped number on a mainline. If waySelectionType there is anything but
        # `current`, mapd was reading an adjacent way (the interchange ramp) and the velocity is
        # explained. Logged so the next occurrence answers itself.
        try:
          mem.put("MapWaySel", str(mo.waySelectionType))
          mem.put("MapWayOffset", str(round(float(mo.distanceFromWayCenter), 2)))
        except Exception as e:
          # NEVER swallow this silently: the first cut did, and an UnknownKeyName from the unregistered
          # params_keys.h entries then looked exactly like "this mapd is too old to have the field".
          # Log once so a dead bridge is visible instead of reading as legitimately-absent data.
          if not waysel_warned:
            cloudlog.warning(f"mapd_configd: way-selection bridge failed, telemetry will read null: {e!r}")
            waysel_warned = True
      else:
        # nudgelesshighway2pnw: mapdOut is not alive (mapd crashed / binary wiped / never started, or
        # simply not publishing this field yet on an old mapd version). Self-clear the bridged highway
        # class so desire_helper's freeway gate can't keep using the last value it saw before exiting the
        # freeway onto a city street. Debounced like the MapDownloadStatus "down" state below so one 1 Hz
        # gap doesn't flicker it — sustained silence clears it (and stamps a fresh ts so a reader checking
        # the ts alone still sees "" promptly rather than waiting out the staleness window too).
        mapd_out_down += 1
        if mapd_out_down == 5:
          # mapsl2pnw: the LAST posted limit must not outlive mapd either (mapd has restart_if_crash=False; the
          # mapdheal2pnw relaunch takes ~45 loops, and a frozen process / missing binary never recovers, so it would
          # otherwise stay and keep driving speedadjust rules 1/1b + police +5, the CES zone rules and the freeway
          # floor on a road that no longer has that limit). FIRST in this branch, so an exception in a later put
          # cannot skip it. "0.0" is exactly what mapd itself
          # publishes for "no limit" (m/s; 0 = none), which every reader already treats as unknown. Fires once per
          # silent episode (== 5 above, reset by the alive branch); a mapd that comes back re-publishes through the
          # normal path on its first message, so nothing stays cleared. NextMapSpeedLimit is NOT written: its ts goes
          # stale on its own (speedadjust LA_INPUT_STALE_S), and a fresh-stamped "none" would read as mapd alive.
          try:
            prev = mem.get("MapSpeedLimit", return_default=True)
            prev = prev.decode() if isinstance(prev, bytes) else prev
            ctx = mem.get("RoadContext", return_default=True)
            ctx = ctx.decode() if isinstance(ctx, bytes) else ctx
            had = prev not in (None, "", "0.0") or ctx not in (None, "", "unknown")
            mem.put("MapSpeedLimit", "0.0")
            mem.put("MapConditionalSpeedLimit", "")
            # mapsl2pnw: the road identity the driver-monitoring relaxation reads (selfdrive/monitoring/helpers.py:
            # RoadContext "freeway" / one-way + 2 lanes keep the relaxed Highway DM timeouts on) must not stay stuck
            # either. "" / "0" are what helpers.py reads as an unknown road: it holds the last verdict <= 90 s, then
            # falls STRICT -- the path that never fired while these stayed latched.
            mem.put("RoadContext", "")
            mem.put("MapOneWay", "0")
            mem.put("MapLanes", "0")
            if had:
              cloudlog.warning(f"mapd_configd: mapdOut silent for {mapd_out_down} loops -- MapSpeedLimit " +
                               f"{prev} m/s, RoadContext {ctx!r} cleared to unknown (0.0 / empty; MapOneWay/MapLanes too), so a dead " +
                               "mapd cannot keep a stale limit or a stale relaxed-DM road in force")
          except Exception:
            cloudlog.exception("mapd_configd: could not clear MapSpeedLimit with mapd silent -- the last posted " +
                               "limit STAYS in force for every consumer, and the RoadContext/MapOneWay/MapLanes/" +
                               "MapConditionalSpeedLimit clears after it were skipped too")
          mem.put("MapHighwayClass", "")
          mem.put("MapHighwayClassTs", str(time.monotonic()))
          # waysel2pnw: clear these too, so a dead mapd cannot leave a stale "current" in the log and
          # make a later bad target look well-sourced.
          mem.put("MapWaySel", "")
          mem.put("MapWayOffset", "")
      if sm.alive['mapdExtendedOut']:
        # mapdExtendedOut.path = List(MapdPathPoint{latitude, longitude, curvature, targetVelocity});
        # CES's upcoming_curve() wants a list of {latitude, longitude, velocity} (m/s). Drop any point
        # with a non-finite (NaN/inf) velocity or position: upstream mapd computes curvature via Heron's
        # formula (math/curvature.go), which returns NaN on near-collinear OSM nodes -> NaN targetVelocity.
        # Downstream VTSC/CES already ignore NaN (all IEEE comparisons are False), but filtering HERE keeps
        # MapTargetVelocities clean so mapPts — and any future consumer that isn't NaN-safe — only ever
        # see real targets. It also makes mapPts a truthful "live forward path present" readiness signal.
        pts = []
        for p in sm['mapdExtendedOut'].path:
          la, lo, tv = float(p.latitude), float(p.longitude), float(p.targetVelocity)
          if math.isfinite(la) and math.isfinite(lo) and math.isfinite(tv):
            pts.append({"latitude": la, "longitude": lo, "velocity": tv})
        mem.put("MapTargetVelocities", pts)
    except Exception:
      cloudlog.exception("mapd_configd: mapd->CES bridge write failed")

    # mapd2pnw/debug: publish a SEPARATE "is the OSM DB downloaded?" status, distinct from the live
    # "is there map data for my current spot" line (mapPts). States: "OK" = mapd ALIVE + tiles on disk +
    # no pull in flight; "downloading"/"incomplete" = a pull is active or stopped short; "down" = tiles
    # exist but mapd itself is NOT publishing (crashed / binary wiped / not started); "none" = nothing
    # downloaded. "OK" now strictly implies mapd is alive, so the overlay can tell a fresh-ignition WARMUP
    # (pts==0 while "OK") apart from a dead mapd (pts==0 while "down") — the former is ORANGE, the latter RED.
    try:
      mdl = "none"
      if sm.alive['mapdExtendedOut']:
        mapd_down = 0
        dp = sm['mapdExtendedOut'].downloadProgress
        if dp.active:
          mdl = f"downloading {dp.downloadedFiles}/{dp.totalFiles}"
        elif dp.totalFiles > 0 and dp.downloadedFiles < dp.totalFiles:
          mdl = f"incomplete {dp.downloadedFiles}/{dp.totalFiles}"
        elif _maps_on_disk():
          mdl = "OK"
      elif _maps_on_disk():
        # tiles present but mapd is silent. Debounce brief 1 Hz gaps (~5 loops) before declaring "down" so
        # a single late mapdExtendedOut doesn't flicker the health dot RED; sustained silence -> "down".
        mapd_down += 1
        mdl = "down" if mapd_down >= 5 else "OK"
      else:
        mapd_down += 1   # no tiles yet: without mapd there never will be, so the watchdog below must count here too
      mem.put("MapDownloadStatus", mdl)
    except Exception:
      if not dl_status_warned:
        cloudlog.exception("mapd_configd: MapDownloadStatus write failed, the map state on the screen is not live")
        dl_status_warned = True

    # mapdlogmgr2pnw: said here, once, because lines from manager start or from mapd's own start come before logmessaged runs
    if not override_checked and now_fix - started_at >= OVERRIDE_WARN_AFTER_S:
      override_checked = True
      if installer.override_active():
        cloudlog.warning(installer.present_status())

    # mapdheal2pnw: self-heal watchdog. The manager starts mapd once and never again after it exits, and mapd refuses
    # to start with a wrong checksum (installer.run_mapd). So if mapd is silent for ~45 loops (~1 Hz) and no mapd
    # process runs, start it here with the SAME command as the manager. One start per down-episode (the counter is
    # reset; it trips again in ~45 s if mapd is still down). The refusal is logged here because the lines of a process
    # that exits at once are dropped at boot (mapdlogmgr2pnw).
    # TRADEOFF: start_new_session detaches the child, so at car-off it does not get the manager's SIGTERM and stays
    # until the SOM sleeps. Accepted against "no map data for the rest of the drive".
    # poll() also reaps the child: a zombie keeps its name in /proc and would count as a live mapd for ever.
    if mapd_child is not None and mapd_child.poll() is not None:
      cloudlog.error(f"mapd_configd: NO MAP DATA, mapd ended with exit code {mapd_child.returncode} " +
                     f"(78: the msgq layout of openpilot is unknown or not the one of the live queues): {installer.last_log()}")
      mapd_child = None
    try:
      installer.trim_log()
    except OSError:
      if not trim_warned:
        cloudlog.exception("mapd_configd: cannot trim the mapd log, it grows in memory")
        trim_warned = True
    if mapd_down >= MAPD_WATCHDOG_LOOPS and not _mapd_process_alive():
      last_log = installer.last_log()   # before the start below, which empties it; also the end of the mapd that the manager started
      refusal = installer.start_refusal()
      if refusal is not None and refusal != mapd_refusal:
        cloudlog.error(f"mapd_configd: NO MAP DATA, mapd may not start: {refusal}")
      try:   # also after a refusal: this command downloads the right file, with its own wait between tries, and then becomes mapd
        mapd_child = subprocess.Popen(installer.MAPD_CMD, start_new_session=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        cloudlog.error(f"mapd_configd: mapd silent ~{mapd_down}s with no process -> self-heal relaunch. Its last lines: {last_log}")
      except Exception:
        cloudlog.exception("mapd_configd: self-heal relaunch failed")
      mapd_refusal = refusal
      mapd_down = 0

    # mapdstate2pnw: "map_here" drives the "Refresh this location map" grey-out (param
    # MapForLocationCovered — repurposed: this toggle is an ACTION button that only makes sense when
    # there IS a downloaded map here to refresh). It requires an actual fix: there is nothing to
    # refresh when we don't know where we are, so a missing fix greys the button out.
    #
    # mapdgate2pnw: there used to be a looser `covered = (not has_fix) or tile_here` here, whose only
    # job was to reset the download tracker. It is gone with that reset (see below) — RegionRetry is
    # keyed per region and needs no "am I still in an uncovered episode" notion. Losing the GPS fix
    # now simply skips the request path (`uncovered` requires has_fix), which is what the old
    # "no fix counts as covered" wording was reaching for, without also wiping the backoff.
    # gpsfix2pnw: `has_fix` used to be only `alive`, so a no-fix message's lat/lon could pick the
    # region to download or refresh. It now means what it says.
    has_fix = sm.alive[gps_service] and sm[gps_service].hasFix
    tile_here = sm.alive['mapdOut'] and sm['mapdOut'].tileLoaded
    map_here = has_fix and tile_here
    if map_here != last_covered:
      params.put_bool("MapForLocationCovered", map_here)
      last_covered = map_here
    # mapdgate2pnw: this used to clear last_requested_region here, so that leaving uncovered ground
    # made the next uncovered spot look "new" and re-request immediately. That is exactly what made
    # the retry unbounded for a MOVING car (see RegionRetry's docstring: tileLoaded is per 0.25-deg
    # area, so a commute crossing one bad area re-pulled the whole state every trip). The per-region
    # RegionRetry now decides, and "Refresh this location map" is the explicit way to force a
    # re-fetch. Worst case for a region whose tiles vanish by some other means is one cap interval.

    # mapdstate2pnw: "Refresh this location map" (param RefreshLocationMap) — user-triggered delete
    # of the CURRENT region's tiles, so the uncovered-state auto-download below re-fetches it fresh.
    # One-shot: consumed and cleared every loop it's seen set. No fix / unknown region -> no-op (still
    # clears the flag) rather than guessing at a region to delete.
    #
    # bug2: must resolve the region WITH its is-state/is-nation flag (region_and_key_for_gps(), not
    # the bare region_for_gps()) and pass it through to _delete_region_tiles() -> region_bbox() — for
    # the 20 state/nation collision codes (e.g. "CA" = California AND Canada), the bare code alone
    # can't say which table it came from, and region_bbox()'s old states-first guess deleted
    # California's tiles for a fix in Whistler BC (nation Canada, code "CA").
    #
    # bug3: mapd's tileLoaded is in-memory and only re-reads disk on a 0.25-degree area crossing or a
    # restart (mapd/main.go:95-103), so after deleting the tiles it stays True -> "covered"/"map_here"
    # stay True -> the uncovered-triggers-download block below never fires while parked, defeating the
    # button. Directly (re)send the download request for this region right here instead of waiting on
    # that path, gated on downloadProgress.active so this never stacks a pull on top of one already
    # running (also gates the delete itself -- no point deleting tiles for a region mid-download).
    if params.get_bool("RefreshLocationMap"):
      dl_active = sm.alive['mapdExtendedOut'] and sm['mapdExtendedOut'].downloadProgress.active
      if has_fix and not dl_active:
        g = sm[gps_service]
        region, key = coverage.region_and_key_for_gps(float(g.latitude), float(g.longitude))
        if region is not None and key is not None:
          is_us_state = key.startswith("us_state.")
          n = _delete_region_tiles(region, is_us_state)
          cloudlog.warning(f"mapd_configd: RefreshLocationMap deleted {n} tile dir(s) for {region}")
          msg = messaging.new_message('mapdIn')
          msg.mapdIn.type = 'download'
          msg.mapdIn.str = key
          pm.send('mapdIn', msg)
          last_requested_region = region
          # mapdgate2pnw: the user deliberately deleted these tiles, so drop any accumulated
          # backoff; this send then counts as the region's first attempt.
          retry.forget(region)
          retry.record(region, time.monotonic())
          cloudlog.warning(f"mapd_configd: RefreshLocationMap re-requested download {key}")
        else:
          cloudlog.warning("mapd_configd: RefreshLocationMap: no region under current GPS fix; no-op")
      elif dl_active:
        cloudlog.warning("mapd_configd: RefreshLocationMap: download already in progress; no-op")
      else:
        cloudlog.warning("mapd_configd: RefreshLocationMap: no GPS fix; no-op")
      params.put_bool("RefreshLocationMap", False, block=True)   # on disk before the next loop, or it runs twice

    # mapdstate2pnw: GPS-driven, on-demand, whole-STATE download. Uncovered = we have a fix but mapd
    # has no tile loaded here. Requests on ANY network (not gated to unmetered Wi-Fi like the old
    # fixed WA/OR/ID download) — the owner is fine burning cellular data for this on an interstate;
    # the alternative is being stranded without maps in the back country. Always the enclosing US
    # STATE, or the enclosing NATION for a non-US fix (never the whole US as a country — see
    # coverage.region_and_key_for_gps / region_for_gps's docstrings for why that's structural, not a
    # runtime check here).
    #
    # Re-arm rule (avoids spamming mapdIn / restarting a state mid-download):
    #   - never while mapdExtendedOut.downloadProgress.active (a pull is already running)
    #   - only send when the region CHANGED since our last request, OR REGION_RESEND_INTERVAL_S has
    #     elapsed (covers a request mapd missed because its mapdIn socket wasn't up yet — the same
    #     reason the old one-shot code resent every loop, just capped instead of literally 1 Hz)
    # GPS jitter across a state line is not expected to thrash this: consumer-GPS noise is tens of
    # meters, negligible against a state bbox, and region_for_gps() picks the tightest enclosing
    # box, so the region code itself doesn't flicker at typical highway speeds. A genuine border
    # crossing (e.g. dipping across I-5's WA/OR line) IS meant to re-trigger — that's the feature.
    uncovered = has_fix and not tile_here
    now = time.monotonic()
    dl_active = sm.alive['mapdExtendedOut'] and sm['mapdExtendedOut'].downloadProgress.active
    # mapdgate2pnw: while a pull runs, hold its region's clock so the interval below measures IDLE
    # time after the pull ENDS. Stamping it at send time meant a multi-minute pull had already
    # outlasted the interval by the time it finished -> gapless back-to-back whole-state pulls.
    if dl_active and last_requested_region is not None:
      retry.hold(last_requested_region, now)
    region = key = None
    if uncovered:
      g = sm[gps_service]
      region, key = coverage.region_and_key_for_gps(float(g.latitude), float(g.longitude))
    due = (uncovered and sm.alive['mapdExtendedOut'] and not dl_active and region is not None and key is not None
           and retry.due(region, now))
    # mapdgrace2pnw: `due` is what used to send. It now also needs the region to have read unloaded for
    # COVERAGE_GRACE_S with a steady fix and mapdOut reporting (CoverageGrace). RefreshLocationMap above
    # is not delayed: it sends on its own.
    steady_fix = has_fix and gps_fix_state(sm, gps_service, now) == "fix"
    if grace.update(now, steady_fix, sm.alive['mapdOut'], tile_here, region, due) and due:
      msg = messaging.new_message('mapdIn')
      msg.mapdIn.type = 'download'
      msg.mapdIn.str = key
      pm.send('mapdIn', msg)
      last_requested_region = region
      n = retry.record(region, now)
      cloudlog.warning(f"mapd_configd: uncovered {region}; req {key} (try {n}, next {next_region_interval(n):.0f}s)")


if __name__ == "__main__":
  main()
