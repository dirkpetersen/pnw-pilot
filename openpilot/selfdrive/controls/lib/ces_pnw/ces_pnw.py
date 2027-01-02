"""
CES — Conditional Experimental Switching (xnor)  ⚠️ NOT WIRED / NOT DEPLOYED

Decides per-cycle whether the longitudinal planner should run Chill (ACC/MPC) or Experimental
(blended e2e), keeping the car in Chill for steady cruising and flipping to Experimental only for
curves, stop lights/signs, low-speed/complex (incl. city), and closing on a slow/stopped lead.

Design + decisions: see /home/dp/gh/comma/CES.md. Key properties:
  - Default Chill; ANY condition -> Experimental; return to Chill only when ALL clear + sustained +
    min-dwell (hysteresis on every threshold).
  - Per-condition FirstOrderFilter debounce (THRESHOLD ~ 1 s) — no flapping.
  - Tesla-only, longitudinal-only (Experimental does NOT change steering), default OFF.
  - 3-state top-right button override: CES / forced-Chill / forced-Experimental.

SAFETY: this module is PURE DECISION LOGIC. It does not command the car. It must be wired into the
effective-experimental computation (selfdrived) only after review + on-road verification. It never
touches panda safety. The decision core (`decide_active`) takes primitives and is unit-tested.
"""
import collections
import json
import math
import atexit
import os
import queue
import threading
import time
import weakref
from collections import deque

from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_CTRL
from openpilot.common.swaglog import cloudlog
from openpilot.common.time_helpers import wall_time_valid
from openpilot.selfdrive.controls.lib.ces_pnw import ces_pnw_constants as C
# greenlight2pnw/greenlead2pnw: pure standstill->release detector + release-cause classifier
# (sunnypilot mechanics + FrogPilot arming/lead rules — attribution in green_light.py).
# Display/sound only; never gates control.
from openpilot.selfdrive.controls.lib.ces_pnw.green_light import GreenLightDetector, GL_EV_GREEN, GL_EV_LEAD
# ces2core2pnw: the CES2 decision core (CES2-STUDY.md adoptions) — runs SHADOW every tick, decides
# live only when the Ces2Core param is set (default OFF => v1 path below is byte-identical).
from openpilot.selfdrive.controls.lib.ces_pnw.ces2_core import Ces2Core, DivergenceCounter
# parkgate2pnw: the ~1 Hz breadcrumb's GEAR gate (not speed, not IsOnroad — CLAUDE.md Rule 3).
# 93.7% of the archived ces_events corpus was a PARKED truck; see park_tick_gate.py for the measurement.
from openpilot.selfdrive.controls.lib.ces_pnw.park_tick_gate import (ParkTickGate, SUPPRESS as PARK_SUPPRESS,
                                                                      LOG as PARK_LOG, GearShifter)
# chargelog2pnw: battery SoC / energy counters, once a minute in Park and at each drive's start and end.
from openpilot.selfdrive.controls.lib.ces_pnw.battlog import BattSchedule, batt_fields, has_reading
# curvedbshadow2pnw: CURVEDB2PNW.md Phase 2, SHADOW ONLY. The learned curve database predicts and
# logs what it WOULD have done; no control path reads its answer, and that is enforced by
# tests/test_curvedb_read_boundary.py rather than by this comment.
from openpilot.selfdrive.controls.lib.ces_pnw.curvedb_shadow import CurveDBShadow, curvedb_tele
from openpilot.selfdrive.controls.lib.ces_pnw.curvedb_live import CurveDbLive, TELE_KEYS as ROADDB_TELE_KEYS
from openpilot.selfdrive.controls.lib.ces_pnw.icbm_shape import ShapeStage, TELE_KEYS as SHAPE_TELE_KEYS
# curvebrain2b2pnw: the Tesla's need layer (curve DB -> the CurveBrain mem-param VTSC reads). No ces_pnw import inside it.
from openpilot.selfdrive.controls.lib.ces_pnw.curve_brain import (CurveBrain, Overrides, PUBLISH_S as CURVE_BRAIN_PUBLISH_S,
                                                                  TELE_KEYS as CURVE_BRAIN_TELE_KEYS)
from openpilot.selfdrive.controls.lib.vtsc_pnw import vtsc_constants as VTSC_C
from openpilot.selfdrive.controls.lib import pnw_vehicle as pnw_vehicle_module
from openpilot.selfdrive.controls.lib.pnw_vehicle import PnwVehicle, note_fail
from openpilot.selfdrive.controls.lib.ww_price_pnw import raven_clamp_vm   # wheelweight2pnw stage 2
from openpilot.selfdrive.controls.lib.wheel_buttons_pnw import WHEEL_ROCKER_PARAM, WheelButtons   # wheelbtnlog2pnw
# curveslow-lightning: ICBM's vision apex uses the SAME lateral-accel target as the VTSC vision path
# (v_safe = v_ego*sqrt(A_LAT/|lat|)) so the two subsystems agree on what a camera-seen curve "means".
# descentcurve2pnw: MAP_SOURCE_HORIZON_M is mapd's hard 500 m path cap — ICBM's full-horizon map scan
# uses the same constant family as VTSC/MTSC so both scan exactly what mapd publishes.
# icbmcurv2pnw: the SAME pure measurement VTSC uses, run on the ICBM path too (see below).
from openpilot.selfdrive.controls.lib.vtsc_pnw.vtsc_pnw import polyline_curvature, polyline_curvature_at, small_path
from openpilot.selfdrive.controls.lib.vtsc_pnw.vtsc_constants import (A_LAT_TARGET as VTSC_A_LAT,
                                                                      MAP_SOURCE_HORIZON_M,
                                                                      MAP_SCALE_MIN)

# Persistent, append-only "each adoption" trail. Lives OUTSIDE /data/openpilot so it survives the
# boot overlay-swap AND swaglog rotation (a long drive rotates swaglog and would lose early events).
# One JSON line per CES mode transition, with GPS so we can map where each adoption happened.
# waysel2pnw: the VTSCStatus keys this module lifts off /dev/shm into every ces_events record.
# Module-level so vtsc_pnw's tests can assert the publisher actually emits all of them -- see
# VTSCController.overlay_payload(). Adding a key here without adding it there (or vice versa) silently
# produces a null column that reads as "the feature did not trigger"; that has happened three times.
VTSC_TELE_KEYS = ("mapRaw", "mapEff", "mapD", "mapFlr", "mapRef", "visK", "visD", "visV",
                  "mapK", "mapKD", "mapKV", "mapKN", "mapKAhead",
                  "apexCurvature", "apexDist", "vCurveSafe", "curveWin", "rsnMap", "rsnVis",
                  "timeToApex",
                  "mapErr",   # foldlog2pnw: VTSC's map-curve fold failed this tick ("" = it did not)
                  "gpsAge",   # vtscgpsage2pnw: age (s) of the fix VTSC's map fold used; null = none (NOT icbmGpsAge)
                  # curvebrain2b2pnw: the Tesla VTSC's consumption of the shared curve brain. cbUse = none / off /
                  # shadow / lower / stale / bad / absent; cbAge = age (s) of the entry it read; cbWould = the brain's
                  # cap is below VTSC's own (would bind / did bind); cbWouldV = that cap (m/s); vtscPre = VTSC's cap
                  # BEFORE the brain (m/s); cbCap = the cap the brain term applied (m/s, null = not acting);
                  # cbStaleN / cbBadN = entries ignored since start (cumulative); cbMode = VTSC's own live mode.
                  "cbUse", "cbAge", "cbWould", "cbWouldV", "vtscPre", "cbCap", "cbStaleN", "cbBadN", "cbMode",
                  # wheelweight2pnw stage 2: the mapd curve's wheel-weight offset price (m/s) / its side / did it lower VTSC's cap
                  "wwMapPrice", "wwMapDir", "wwMapUse",
                  # vtscfloor2pnw release-later: why the cap is frozen in release instead of climbing this tick ("" = not): falling/switch/fast
                  "vtscRelDefer",
                  # vtschold2pnw: how the apex hold lowered its frozen cap this tick ("" = frozen as before): env / speed
                  "vtscHoldEnv",
                  # dbfirst2pnw: which rule decided the map curve (mapSrc db/cap15/mild/notch/osm/gentle, "" = none), whether the curve DB covered it
                  # (mapCov 1/0/?) and the posted-limit cap speed in m/s (mapCap15, null = no limit known)
                  "mapSrc", "mapCov", "mapCap15",
                  # noaccelcurve2pnw: the no-acceleration-toward-a-curve hold (ncOn = state off/noInput/clear/hold/err, ncHold = its cap m/s)
                  "ncOn", "ncHold",
                  # bigcurve3pnw: the curve speed of the two driving models, the lower one counts. bigSrc = whose curve that is (visK / visD / visV):
                  # small / big / hold (the last one of a model that is out); bigWhy = why the small model's path does not stand beside the big one's ("" = it
                  # does, smallDrives = the big one is out); capSmall / capBig = m/s, null = no curve; bigK / bigD / bigV = the big model's curve (1/m, m, m/s).
                  # Until 2027-01-01 there were bigMode and bigAge too, and the small model decided
                  "bigSrc", "bigWhy", "capSmall", "capBig", "bigK", "bigD", "bigV")

CES_EVENT_LOG = "/data/pnw/ces_events.jsonl"
CES_EVENT_LOG_MAX_BYTES = 20 * 1024 * 1024   # rotate at 20 MB per generation
# cesretain2pnw: keep N rotated generations (.1 .. .N), not one. A single .1 gave a ~1-day window:
# the 2026-08-26 Olympic Peninsula trip (261 mi, two cars) had ALREADY rotated past by the time it
# was analysed — .1 started AFTER the driving ended, and the whole trip had to be reconstructed from
# S3 qlogs instead. Heavy driving writes ~21 MB/day (measured on that trip), so a full week needs
# >=147 MB of ROTATED history: 8 generations x 20 MB = 160 MB clears it, 7 would NOT (140 MB).
# Worst case 180 MB including the live file — 0.2% of the 89 GB /data.
CES_EVENT_LOG_GENERATIONS = 8

# cesasyncwrite2pnw: bounded hand-off to the ces_events writer thread (see CESController._append_event).
CES_EVENT_QUEUE_MAX = 2000           # ~1-2 records/s normally: >15 min of a fully stalled disk before anything drops
CES_EVENT_DROP_LOG_S = 30.0          # rate limit for the "queue full / writer dead" error lines
CES_EVENT_SLOW_WRITE_S = 0.05        # the writer warns when one append (or park rotate) takes longer
CES_EVENT_WRITER_MAX_RESTARTS = 5
# Bound at import: tests swap this module's `time` for a fake clock, and flush_events must really wait.
_REAL_MONOTONIC, _REAL_SLEEP = time.monotonic, time.sleep
_EV_STOP = object()
_EV_PARK_ROTATE = object()
_EV_FSYNC = object()   # chargelog2pnw: make the appended lines durable (writer thread only)
_EV_CONTROLLERS = weakref.WeakSet()


def _flush_all_event_writers() -> None:
  for c in list(_EV_CONTROLLERS):
    c.flush_events()


atexit.register(_flush_all_event_writers)
# curvedbtel2pnw (docs/CURVEDB2PNW.md section 3.8): WITHOUT THIS DIRECTORY PHASE 1 IS POINTLESS.
# The rotation above retains 8 x 20 MB = 160 MB, i.e. ~17.6 driving hours at the measured 9.1 MB/h.
# The Phase-1 exit criteria (section 3.9 item 3) need 6-8 WEEKS of corridor driving RETAINED, so as
# shipped the log would generate exactly the dataset the go/no-go decision needs and then delete it
# weeks before that decision could be taken. Nothing on 3devpnw archives ces_events off-device.
#
# The fix is the cheapest of the two options section 3.8 offers, implemented as a MOVE rather than a
# copy: the generation the rotation is about to DESTROY (path.N) is os.replace()d into this directory
# instead. Same filesystem (/data), so it is a rename -- O(1), atomic, no extra bytes, and no CPU.
# That matters: rotate_event_log() runs synchronously inside _append_event(), which runs inside
# selfdrived's 100 Hz loop. A shutil.copy of 20 MB (~100-200 ms on this eMMC) or a gzip (seconds)
# would stall the control loop for tens of frames, so neither is acceptable here -- compress on the
# dev host after pulling, not on the car.
CES_ARCHIVE_DIR = "/data/pnw/ces_archive"
# 2 GB. Heavy driving writes ~21 MB/day (measured, 2026-08-26 Olympic Peninsula trip), so this is a
# ~95-day window -- comfortably past the 6-8 weeks section 3.9 asks for.
#
# CORRECTED 2026-09-19 (parkgate2pnw) -- the "~95 days" above is a count of CALENDAR BYTES, not of
# anything useful, and the sentence as written reads as an answer to "how much DRIVING is retained".
# It is not. 21 MB/day was measured on a driving DAY; the archive's steady-state content, measured
# over six generations pulled from S3 (42,918 records / ~120 MB), is 93.7% a STATIONARY truck --
# IsOnroad follows ignition, and parked + charging on the Lightning is ignition-on indefinitely.
# Only 6.3% of the archive is driving, so 2 GB retained about 12.9 DRIVING HOURS, not 95 days of
# anything. With the park gate below thinning the parked breadcrumb to ~1 record/min that becomes
# ~140-150 driving hours, and -- the part that matters more -- parked content is now CAPPED however
# long the truck sits, so retention stops depending on how much the truck is parked.
# Full arithmetic: docs/pnw/PARKGATE2PNW.md. The same "~95 days" claim is still uncorrected in
# system/loggerd/uploader.py, ~/gh/comma/docs/CURVEDB2PNW.md and ~/gh/comma/docs/DEVICE-STATE.md.
#
# WHAT IT COSTS, stated plainly (Fable 2026-09-16 -- an earlier version of this comment justified the
# size "against the 8.9 GB free on /data", which MISREAD that number). The free space on /data is not
# headroom: deleterd pins it at max(5 GB, 10% of /data) by evicting the oldest DRIVE SEGMENTS, so it
# reads ~8.9 GB no matter what else is stored. This archive lives outside Paths.log_root(), so the
# deleter cannot reclaim it -- it can only reclaim segments instead. Every byte here therefore
# displaces a drive segment 1:1, and 2 GB is roughly 150 segments (~2.5 h of driving) evicted
# EARLIER than they otherwise would have been. That is the trade, and it is deliberate: a segment is
# already uploaded by the time it is old enough to evict, whereas this corpus had no other copy.
#
# Eviction is LOUD (cloudlog.error, see prune_ces_archive): silently dropping the oldest data
# is the exact failure this constant exists to prevent, so it must never happen unnoticed.
CES_ARCHIVE_MAX_BYTES = 2 * 1024 * 1024 * 1024
# stophold2pnw (D): the comma 3X RTC battery is dead (RTC reads 1970) — every cold boot writes
# event records with a garbage wall clock until NTP/GPS sync (a 2025-11-25-stamped record polluted
# the 2026-07-12 gap analysis). Records written before the clock is plausibly valid are MARKED
# (never dropped — the data is still real, only the timestamp is not).
# clockvalid2pnw: "plausibly valid" was "after 2020", but before sync the clock reads systemd's build date
# (2026-07-28 on AGNOS 19.7), not 1970, so those records went out unmarked. It is now the shared
# time_helpers.wall_time_valid (systemd's mtime + 1 day, as upstream's system_time_valid()).


def clock_bad(t_wall: float) -> bool:
  """True when the wall clock is pre-sync (dead-RTC boot) or not a number. Never raises."""
  return not wall_time_valid(t_wall)


def prune_ces_archive(archive_dir: str | None = None, max_bytes: int | None = None) -> int:
  """curvedbtel2pnw (section 3.8): keep the archive under `max_bytes` by deleting the OLDEST files
  first. Returns how many were deleted (0 = under budget, nothing to do).

  Rule 2: an eviction is DATA LOSS against the Phase-1 retention window, so it logs at error level
  rather than silently making room. Every failure path logs its own specific errno too -- a
  permission problem or a vanished directory must not read as "the archive is fine, 0 evicted".
  Never raises: this runs on the rotation path inside selfdrived's 100 Hz loop."""
  # Resolved here, not as default arguments: a default is bound at def time, so the module constants
  # could not be overridden (by a test, or by a future param) without editing this signature.
  archive_dir = CES_ARCHIVE_DIR if archive_dir is None else archive_dir
  max_bytes = CES_ARCHIVE_MAX_BYTES if max_bytes is None else max_bytes
  entries = []
  try:
    for name in os.listdir(archive_dir):
      fp = os.path.join(archive_dir, name)
      try:
        if not os.path.isfile(fp):
          continue
        st = os.stat(fp)
      except OSError as e:
        cloudlog.error(f"ces_pnw: ces_archive stat failed for {fp} ({type(e).__name__}) -- it is not counted " +
                       f"against the {max_bytes} byte budget, so the archive may overshoot")
        continue
      entries.append((st.st_mtime, st.st_size, fp))
  except OSError as e:
    cloudlog.error(f"ces_pnw: ces_archive listdir FAILED ({type(e).__name__}) at {archive_dir} -- the budget is " +
                   "NOT being enforced; /data can fill up")
    return 0
  total = sum(sz for _, sz, _ in entries)
  if total <= max_bytes:
    return 0
  entries.sort()                       # oldest mtime first
  removed, freed = 0, 0
  for _, size, fp in entries:
    if total <= max_bytes:
      break
    try:
      os.remove(fp)
    except OSError as e:
      cloudlog.error(f"ces_pnw: ces_archive could not delete {fp} ({type(e).__name__}) -- still over budget")
      continue
    total -= size
    freed += size
    removed += 1
  if removed:
    cloudlog.error(f"ces_pnw: ces_archive OVER BUDGET -- deleted the {removed} oldest generation(s) ({freed} bytes). " +
                   f"The curvedb Phase-1 retention window has been TRUNCATED at the old end; pull {archive_dir} " +
                   "to the dev host before the next eviction.")
  return removed


def _archive_dest(archive_dir: str, base: str, mtime: float) -> str:
  """cesarchive2pnw: the ONE place an archive name is chosen, shared by the hardlink made at rotation
  (link_rotated_generation) and the legacy move at eviction (archive_rotated_generation) so the two
  can never drift. Returns a path in `archive_dir` that does not exist yet."""
  # Name by the file's own mtime (when it last rotated out of live), not by "now": the archive is
  # then sorted by content time, which is what prune_ces_archive's oldest-first eviction needs.
  stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime(mtime))
  if clock_bad(mtime):
    # clockvalid2pnw: "pre-sync" = time_helpers.wall_time_valid; a plain pre-2020 check let the pre-sync
    # 2026-07-28 through, so those generations were named by a date that never happened.
    # ceslogup2pnw (Fable 2026-09-16): the 3X's RTC battery is dead, so every cold boot stamps
    # pre-NTP files 1970. The `.N` collision loop below only disambiguates while the EARLIER file
    # still exists -- and prune_ces_archive sorts by mtime, so 1970 files are always the first
    # evicted, which frees the name again. Once these generations are uploaded (ceslogup2pnw) a
    # reused name is an S3 key collision, and the failure is silent twice over: the Lambda presigns
    # a plain put_object, so the earlier object is simply overwritten; and xattr_cache keys its
    # "already uploaded" memo on the PATH, so within one uploader process the new file inherits the
    # old one's b'1' and is never sent at all.
    # Random, not a counter or a clock: there is no trustworthy clock here by definition, and a
    # counter would have to persist across the reboot that caused the problem.
    stamp = f"{stamp}.b{os.urandom(4).hex()}"
  dest = os.path.join(archive_dir, f"{base}.{stamp}")
  n = 1
  while os.path.exists(dest):          # two rotations inside one second (or a re-run) must not collide
    dest = os.path.join(archive_dir, f"{base}.{stamp}.{n}")
    n += 1
  return dest


def link_rotated_generation(gen1: str, base: str, archive_dir: str | None = None, max_bytes: int | None = None):
  """cesarchive2pnw: hardlink the generation that was JUST rotated out of live (`gen1`, i.e. path.1)
  into the archive, so it reaches S3 the same day instead of when it falls off the end of the ring.

  Why: since parkgate2pnw stopped logging a parked truck, 8 x 20 MB covers ~4 days of driving, and a
  generation used to reach the archive only when archive_rotated_generation evicted it -- telemetry
  arrived on S3 ~4 days late (measured on the device 2026-09-23). A hardlink costs no bytes (same
  filesystem as the ring, see CES_ARCHIVE_DIR) and one link() syscall -- this runs inside
  selfdrived's loop. The ring keeps its own link; eviction then only drops that link (see
  archive_rotated_generation), so nothing is archived twice.

  Returns the archive path, or None on failure. Never raises; a failure is LOUD and degrades to the
  pre-cesarchive2pnw behaviour (archived at eviction, days late)."""
  archive_dir = CES_ARCHIVE_DIR if archive_dir is None else archive_dir   # see prune_ces_archive
  dest = None
  try:
    st = os.stat(gen1)
    os.makedirs(archive_dir, exist_ok=True)
    dest = _archive_dest(archive_dir, base, st.st_mtime)
    os.link(gen1, dest)
  except OSError as e:
    cloudlog.error(f"ces_pnw: ces_archive hardlink FAILED ({type(e).__name__}: {e}) {gen1} -> {dest} -- this " +
                   "generation will only be archived at EVICTION from the ring, i.e. reach S3 days late")
    return None
  prune_ces_archive(archive_dir, max_bytes)
  return dest


def _archive_link_of(st: os.stat_result, archive_dir: str, base: str):
  """cesarchive2pnw: the path of an UPLOADABLE archive entry that is the same inode as `st`, or None
  when there is none. Raises OSError when the archive cannot be scanned -- the caller must then NOT
  assume the data is safe. scandir's inode() is d_ino from the directory read itself, so this is one
  listing and no per-file stat."""
  if os.stat(archive_dir).st_dev != st.st_dev:
    return None                        # a different filesystem cannot hold a hardlink to it
  with os.scandir(archive_dir) as it:
    for e in it:
      # The prefix is the uploader's own gate (PNW_LOG_SOURCES): a link under any other name would
      # keep the bytes on disk but never reach S3, so it does not count as "archived".
      if e.inode() == st.st_ino and e.name.startswith(base + ".") and e.is_file(follow_symlinks=False):
        return e.path
  return None


def archive_rotated_generation(path: str, generations: int, archive_dir: str | None = None,
                               max_bytes: int | None = None):
  """curvedbtel2pnw (section 3.8): rescue the generation rotate_event_log is about to destroy.

  rotate_event_log shifts .1->.2 ... .(N-1)->.N, which OVERWRITES the pre-existing .N. That file is
  the oldest driving history the device holds, and at 8 generations it is only ~17.6 driving hours
  old -- far short of the 6-8 weeks the Phase-1 gate needs. Move it into `archive_dir` first.

  os.replace, not copy: /data/pnw and /data/pnw/ces_archive are the same filesystem, so this is a
  rename -- constant time, atomic, and it does not double the bytes on a /data that is at 90 %.
  A cross-device archive_dir would raise EXDEV, which is logged (loudly) rather than swallowed.

  Returns the destination path, or None when there was nothing to archive / the archive failed.
  Never raises -- the live log must keep rotating even if archiving is broken."""
  archive_dir = CES_ARCHIVE_DIR if archive_dir is None else archive_dir   # see prune_ces_archive
  oldest = f"{path}.{max(int(generations), 1)}"
  try:
    st = os.stat(oldest)
  except FileNotFoundError:
    return None                        # fewer than N rotations so far -- nothing is being destroyed yet
  except OSError as e:
    cloudlog.error(f"ces_pnw: ces_archive could not stat {oldest} ({type(e).__name__}) -- that generation is " +
                   "about to be DESTROYED by the rotation and is NOT archived")
    return None
  try:
    os.makedirs(archive_dir, exist_ok=True)
  except OSError as e:
    cloudlog.error(f"ces_pnw: ces_archive mkdir FAILED ({type(e).__name__}) at {archive_dir} -- ces_events history " +
                   "is being DESTROYED on every rotation; the curvedb Phase-1 corpus is not accumulating")
    return None
  base = os.path.basename(path)
  if st.st_nlink > 1:
    # cesarchive2pnw: it was hardlinked into the archive at rotation (link_rotated_generation), or
    # by hand (the owner's 2026-09-23 one-off). Moving it in again would archive -- and upload -- the
    # same bytes twice under a second name. But unlink only once the other link is PROVEN to be an
    # uploadable archive entry: nlink alone does not say where that link lives.
    try:
      linked = _archive_link_of(st, archive_dir, base)
      if linked is None:
        cloudlog.warning(f"ces_pnw: {oldest} has nlink {st.st_nlink} but no uploadable link in {archive_dir} " +
                         "-- moving it in as before")
    except OSError as e:
      linked = None
      cloudlog.error(f"ces_pnw: ces_archive scan FAILED ({type(e).__name__}) checking {oldest} (nlink " +
                     f"{st.st_nlink}) -- cannot prove it is already archived, so it is MOVED in as before " +
                     "(worst case: archived and uploaded twice, never lost)")
    if linked is not None:
      try:
        os.unlink(oldest)
      except OSError as e:
        cloudlog.error(f"ces_pnw: ces_archive could not unlink ring copy {oldest} ({type(e).__name__}) -- " +
                       f"harmless: its data is safe in {linked} and the rotation overwrites this link")
      return linked
  dest = _archive_dest(archive_dir, base, st.st_mtime)
  try:
    os.replace(oldest, dest)
  except OSError as e:
    cloudlog.error(f"ces_pnw: ces_archive move FAILED ({type(e).__name__}) {oldest} -> {dest} -- that generation " +
                   "is about to be DESTROYED by the rotation; the curvedb Phase-1 corpus is NOT accumulating")
    return None
  prune_ces_archive(archive_dir, max_bytes)
  return dest


def rotate_event_log(path: str, generations: int) -> None:
  """cesretain2pnw: shift path.1..path.(N-1) down one and move path -> path.1, keeping `generations`
  rotated files. Oldest (path.N) is dropped. Each step is an atomic os.replace, so a crash mid-rotate
  loses at most one generation and never the live file. Caller has already checked the size.

  curvedbtel2pnw (section 3.8): "dropped" now means "moved to CES_ARCHIVE_DIR" -- see
  archive_rotated_generation. It runs FIRST, before the shift that would overwrite path.N, and it
  never raises, so a broken archive degrades to exactly the pre-curvedbtel2pnw behaviour (the
  generation is lost) with a loud swaglog line instead of silence.

  cesarchive2pnw: the new .1 is also hardlinked into the archive right away (link_rotated_generation),
  so the data reaches S3 the same day; eviction of an already-linked file then just drops the ring's
  link. The final os.replace still raises if `path` is missing -- callers already handle that."""
  archive_rotated_generation(path, generations)
  for i in range(max(int(generations), 1) - 1, 0, -1):
    try:
      os.replace(f"{path}.{i}", f"{path}.{i + 1}")
    except OSError:
      pass          # that generation doesn't exist yet -> nothing to shift
  os.replace(path, f"{path}.1")
  # cesarchive2pnw: archive the new .1 NOW (hardlink), not ~8 rotations from now. Never raises.
  link_rotated_generation(f"{path}.1", os.path.basename(path))


# cesarchive2pnw: the live file is rotated (and so archived + uploaded) when the truck goes into Park
# after driving, if it holds at least this much. 64 KB is ~25 s of driving at the measured 9.1 MB/h:
# enough that a park/unpark shuffle cannot spray the ring with tiny generations, small enough that
# every real drive's tail qualifies.
def fsync_event_log(path: str) -> bool:
  """chargelog2pnw: fsync the event log and its directory (a line may have just created the file after a rotation).
  Every line is written with open/close, so there is no user-space buffer left to flush. Writer thread only.
  Never raises; a failure is logged, because it means the last records may not survive a power cut."""
  try:
    for p, flags in ((path, os.O_RDONLY), (os.path.dirname(path) or ".", os.O_RDONLY | os.O_DIRECTORY)):
      fd = os.open(p, flags)
      try:
        os.fsync(fd)
      finally:
        os.close(fd)
    return True
  except OSError as e:
    cloudlog.error(f"ces_pnw: ces_events fsync FAILED for {path} ({type(e).__name__}: {e}) -- the last battery " +
                   "record may not survive a power cut")
    return False


CES_PARK_ROTATE_MIN_BYTES = 64 * 1024


def rotate_at_park(path: str, generations: int, min_bytes: int | None = None) -> bool:
  """cesarchive2pnw: rotate `path` at the end of a drive so its tail reaches the archive (and S3) the
  same night instead of whenever 20 MB accumulates -- which since parkgate2pnw can be days.

  Called on ParkTickGate.park_edge: the first tick the gear reads Park after a known non-Park gear.
  NOT debounced by the gate's 30 s hold: a driver who parks and switches off inside 30 s stops
  selfdrived before the hold would fire, and the tail would wait for the next drive's end.

  Returns True when it rotated. Never raises: this runs inside selfdrived's loop, via _park_decision,
  whose caller forces CES to Chill on an exception -- a logging housekeeping step must not do that."""
  min_bytes = CES_PARK_ROTATE_MIN_BYTES if min_bytes is None else min_bytes
  try:
    size = os.path.getsize(path)
  except FileNotFoundError:
    return False                       # nothing written since the last rotation -- nothing to archive
  except OSError as e:
    cloudlog.error(f"ces_pnw: park rotation could not stat {path} ({type(e).__name__}) -- this drive's tail " +
                   "is NOT archived tonight; it rotates at 20 MB or at the next park instead")
    return False
  if size < min_bytes:
    return False
  try:
    rotate_event_log(path, generations)
  except Exception as e:
    cloudlog.exception(f"ces_pnw: park rotation FAILED ({type(e).__name__}) for {path} ({size} bytes) -- this " +
                       "drive's tail is NOT archived tonight")
    return False
  cloudlog.event("ces_park_rotate", size=size, path=path)
  return True


# steerpower2pnw: LOGGING ONLY -- measure the truck's true hands-off steering capability by direction.
# achLat = achieved curvature (kActl, yaw-rate-derived, already logged as slKActl/kActl elsewhere) *
# vEgo^2, signed -- the delivered lateral accel this tick. Grouping the steerEvent peakAchLat by the
# compass heading below (offline) yields max(peakAchLat) per direction -> a capability map ->
# slowdown target v=sqrt(cap*R). Both helpers are PURE, no I/O, never raise -- controlsd.py carries an
# independent copy of _ach_lat (as `_ach_lat_ms2`) since the two processes don't share code, only the
# formula (see that function's docstring for why it's duplicated, not imported).
def _ach_lat(k_actl, v_ego):
  """Delivered lateral accel this tick = k_actl * v_ego**2 (signed, m/s^2). None/non-finite k_actl or
  v_ego degrades to None, never raises."""
  try:
    if k_actl is None or v_ego is None:
      return None
    ach = float(k_actl) * float(v_ego) ** 2
    return ach if math.isfinite(ach) else None
  except (TypeError, ValueError):
    return None


# =================================================================================================
# curvedbtel2pnw -- CURVEDB2PNW.md PHASE 1 (sections 3.1-3.7). TELEMETRY ONLY.
#
# NOTHING BELOW IS READ BY ANY CONTROL PATH. Phase 1 exists so that in 6-8 weeks there is data good
# enough to decide whether a learned curve database (Phase 2) is worth building at all, and it pays
# for itself meanwhile on the open ICBM phantom-slowdown items (2026-09-05, 2026-09-08).
#
# The four measured facts that motivate each helper -- re-measured on this workbench's own corpora
# before writing any of it, because Phase 2's whole premise rests on them:
#
#   D1  achieved curvature is DEAD ON THE TESLA. On 2026-09-03 (hotspot-drive-tesla, 7,221 ticks
#       above 5 m/s) `slKActl` is exactly 0.0 on 7,218 and null on 3 -- non-zero ZERO times. The
#       same field on the Lightning (2026-09-08 phantom corpus, 1,136 moving ticks) is non-zero on
#       1,097. Root cause (Fable): controlsd computes kActl = CS.yawRate / vEgo, and
#       opendbc/car/tesla/carstate.py never sets ret.yawRate -- and the Raven party DBC carries no
#       yaw-rate signal at all, so there is nothing to fix in the car interface. A field that reads
#       0.0 curvature is not "no data", it reads as PERFECTLY STRAIGHT ROAD, which is the most
#       dangerous possible default for anything that would later cancel a slowdown. -> _pose_curvature
#       derives it from deviceMotion instead (section 3.1); no opendbc change, no submodule pin bump,
#       which is what keeps Phase 1 behaviour-neutral.
#   D1b a real zero and a dead sensor must never be indistinguishable. -> _zero_is_null (section 3.2),
#       the same discipline gassettel2pnw applied to vLift/vGasMax.
#   D5  the record samples INSTANTANEOUSLY at ~1 Hz while control runs at 100 Hz, so 99 of every 100
#       readings are thrown away. -> CurvePeak (section 3.3). `max`, not mean: Fable's 10 Hz qlog
#       test (75 segments, 1,584 s) found the straight-road per-second max is p99 0.31 / max 0.53
#       m/s^2 with overrides and lane changes excluded, while on curves the within-second max/mean
#       ratio is only 1.06 -- so the peak is not noise-dominated and averaging would erase the curve.
#   D3  the record says where the TRUCK is and how far the candidate is, but never where the
#       candidate IS. -> map_candidate_point (section 3.4). Map/far ticks sit median 49 m, p75 91 m,
#       p90 129 m before the candidate, so clustering truck positions smears one episode across
#       several "sites", mostly covering the straight approach.
# =================================================================================================

# The yaw-rate -> curvature divide's speed floor. DELIBERATELY the same value controlsd uses
# (drive_helpers.MIN_SPEED == 1.0, controlsd.py:446/531) and NOT the 0.1 the design text names:
# kPeak's achieved half has to stay numerically comparable to the slKActl/achLat pair it is checked
# against (section 3.7's cross-consistency invariant), and a 0.1 floor would amplify crawl-speed yaw
# noise by 10x and let every stop-and-go second dominate the per-second max. Duplicated rather than
# imported for the same reason _ach_lat is duplicated in controlsd: keeping selfdrived's import graph
# unchanged. test_curvedbtel2pnw.py pins it equal to drive_helpers.MIN_SPEED so a drift fails loudly.
CURVE_MIN_SPEED = 1.0

# map_candidate_point's match tolerance. mapDist is itself a haversine to a point in the SAME list,
# so a correct match is exact; 30 m is section 3.7's own invariant bound, and anything worse means
# the point list changed underneath us -> log null rather than a coordinate that is quietly wrong.
CURVE_CAND_TOL_M = 30.0

# section 3.5 disqualifier bits. One OR'd field per record, so a whole second can be admitted or
# rejected without re-deriving it from sampled flags that may have been between events at the sample
# instant. Kept as a bitmask internally (one `|=` per tick) and rendered to names only at record time.
DQ_SAT = 1        # steering saturation -- the pass under-reports the road (defect D2)
DQ_DRIVER = 2     # driver steering override
DQ_LANECHG = 4    # lane change in progress
DQ_BLINKER = 8    # turn signal on (signalled turn / exit, not the through road)
_DQ_NAMES = ((DQ_SAT, "sat"), (DQ_DRIVER, "drv"), (DQ_LANECHG, "lc"), (DQ_BLINKER, "blnk"))


def _dq_names(bits: int) -> str:
  """Render a disqualifier bitmask to a stable, comma-joined name list ("" when clean). Pure."""
  try:
    return ",".join(n for b, n in _DQ_NAMES if int(bits) & b)
  except (TypeError, ValueError):
    return ""


def _zero_is_null(x):
  """curvedbtel2pnw section 3.2 (P1-B): an exactly-zero curvature/lateral reading logs as null.

  WHY: see D1 in the block above -- on the Tesla `slKActl` reads 0.0 on 7,218 of 7,221 moving ticks,
  which is a dead signal wearing the costume of a measurement. Downstream, "null" is a question and
  "0.0" is an answer; only one of those is honest here. Section 3.2's companion rule lives offline:
  a pass is admissible only if that sensor produced a non-zero reading somewhere else on the SAME
  drive, which is a count of non-nulls (tools/curvedb_telemetry_check.py reports exactly that).

  Applied to the value AS LOGGED, i.e. after rounding. A reading that rounds to zero at the field's
  own precision (1e-6 1/m, 1e-3 m/s^2) is below any physical meaning on a road, so collapsing it
  into the same "prove the sensor was alive elsewhere" bucket is correct and keeps the rule simple:
  a 0.0 never appears in these fields at all. Pure."""
  if x is None:
    return None
  return None if x == 0.0 else x


def _curvature_from_yaw(yaw_rate, v_ego):
  """Signed path curvature (1/m) from a yaw rate (rad/s) and speed (m/s): k = yaw / max(v, floor).
  None (never 0.0, never an exception) on missing or non-finite input -- see _zero_is_null. Pure."""
  try:
    if yaw_rate is None or v_ego is None:
      return None
    k = float(yaw_rate) / max(float(v_ego), CURVE_MIN_SPEED)
    return k if math.isfinite(k) else None
  except (TypeError, ValueError):
    return None


def _pose_curvature(live_pose, v_ego):
  """curvedbtel2pnw section 3.1 (P1-A): achieved curvature for BOTH cars, from the localizer instead
  of from CAN.

  `deviceMotion.angularVelocityDevice.z` IS the yaw rate -- locationd publishes it
  (locationd.py:221) and openpilot's own tests name it as such
  (locationd/test/test_locationd_scenarios.py: 'yaw_rate': ['angularVelocityDevice', 'z']). It is
  present on every car because it comes from the device's own IMU + vision, which is exactly why it
  fixes D1 without touching a car interface: no opendbc change, no submodule pin bump, no
  both-car regression surface. deviceMotion is ALREADY in selfdrived's SubMaster (selfdrived.py:117), so
  this adds no subscription either.

  ⚠️ THE `.z` IS NEGATED, AND THAT IS NOT A FUDGE. The device frame's z is the opposite sign to the
  vehicle convention `carState.yawRate` uses (positive = left), so the raw reading describes every
  bend as the mirror of the one the truck actually drove. openpilot itself does the same negation on
  the same quantity: `paramsd.py:98` feeds the Kalman filter `np.array([[-self.observed_yaw_rate]])`.

  MEASURED ON THE TRUCK 2026-09-17, first real corpus, 46 min of Lightning driving -- this shipped
  WRONG and the section 3.7 cross-check is what caught it, exactly as designed:
    * 285 of 292 real bends (|k| > 0.0008 on BOTH sources) had OPPOSITE signs -- 97.6 %.
    * |kPose / slKActl| median 0.992, so the magnitude was always right. Calibration was never the
      problem; the paragraph that used to live here guessed at the calibrated pose and guessed wrong.
    * Ground truth from a THIRD, independent witness -- the steering wheel. On 213 records with
      |strAng| > 8 deg: slKActl agreed with the wheel 95.3 %, achLat 95.3 %, kPose 0.5 %.
  Why it mattered: kPose is the ONLY achieved curvature the Tesla has (D1), and CURVEDB2PNW keys its
  rows on (site, HEADING). Every Tesla curve would have been stored bending the wrong way, and on the
  Lightning the defect is invisible because slKActl is there and correct -- so it would have surfaced
  months later as the two cars inexplicably disagreeing, inside a database already feeding control.

  STILL a device-frame approximation, not the calibrated frame: paramsd and torqued run
  Pose.from_live_pose() through the calibrator first, which is not reachable from here without
  plumbing selfdrived state into CES. The residual is mount misalignment -- a ~0.1 % scale term plus
  cross-axis coupling -- and the 0.992 measured ratio is the evidence that it is immaterial.
  tools/curvedb_telemetry_check.py's I2 keeps reporting the ratio on every corpus; it is SIGNED for
  precisely this reason, because "is it non-zero" could not have seen any of the above.

  Gated on `.valid`, the same first test paramsd applies (paramsd.py:73). An invalid pose logs null,
  not 0.0 -- an uninitialised localizer must not read as a straight road. Pure, never raises."""
  try:
    av = live_pose.angularVelocityDevice
    if not av.valid:
      return None
    return _curvature_from_yaw(-av.z, v_ego)
  except (AttributeError, KeyError, TypeError, ValueError):
    return None


def map_candidate_point(points, cur_lat, cur_lon, target_dist, tol_m: float = CURVE_CAND_TOL_M):
  """curvedbtel2pnw section 3.4 (P1-D): the (lat, lon) of the mapd path point a candidate DISTANCE
  refers to -- where the curve is, as opposed to where the truck is.

  Matched the same way map_turn_direction already matches (same haversine, nearest |d - target_dist|
  over the same cached point list). The match is EXACT **only when `cur_lat`/`cur_lon` is the very
  origin `target_dist` was measured from**, on the same tick -- then `tol_m` fires only if the list
  changed underneath us, and the answer is (None, None), a null rather than a coordinate that is
  silently 300 m wrong.

  ⚠️ That precondition is easy to violate and the violation is SILENT (Fable 2026-09-16). CES's
  `map_target_dist` is measured from the raw fix; ICBM's candidates are measured from its PROJECTED
  position (`icbm_project_position`, order tens of metres). Feed one source's distance with the other
  source's origin and this returns the NEIGHBOURING node -- inside `tol_m`, so nothing complains. If
  you have a distance whose origin is not the fix you are passing, resolve it where it was measured
  and carry the POINT; `_icbm_step` latches `_icbm_cand_pt` for exactly this reason.

  target_dist of 0.0 / None / inf means "no candidate this tick" (decision_telemetry renders an
  infinite mapDist as 0.0), and returns (None, None). Pure, never raises."""
  try:
    td = float(target_dist) if target_dist is not None else 0.0
  except (TypeError, ValueError):
    return None, None
  if not points or cur_lat is None or cur_lon is None or td <= 0.0 or not math.isfinite(td):
    return None, None
  best, best_err = None, float('inf')
  for p in points:
    try:
      la, lo = float(p["latitude"]), float(p["longitude"])
    except (KeyError, TypeError, ValueError):
      continue
    if la != la or lo != lo:                          # NaN guard, as every other scanner here does
      continue
    err = abs(_haversine_m(cur_lat, cur_lon, la, lo) - td)
    if err < best_err:
      best, best_err = (la, lo), err
  if best is None or best_err > tol_m:
    return None, None
  return best


# --- mapdpathlog2pnw (owner 2026-09-24, CURVE-MEASURED-SHAPE-DESIGN.md s8 item 0) ------------------------------------
# mapd's PATH (the MapTargetVelocities point list every ICBM/VTSC map decision is made on) was logged NOWHERE: ces_events
# carried only its length (mapPts) and the rlog has mapdOut, not mapdExtendedOut. So no curve decision could ever be
# re-derived from the geometry mapd actually published, and a smoothed-curvature estimator (the design's v2) could not
# be validated. This writes one {"ev":"mapdPath"} record per path GEOMETRY change, on every car (it is telemetry, and
# the Tesla's VTSC uses the same path). DEVICE TELEMETRY ONLY -- location data, like the lat/lon already on every tick:
# it goes to /data/pnw/ces_events.jsonl and never into this repo (tests use synthetic points).
#
# mapd's path is the WHOLE current OSM way plus the next ways (mapd math.go GetStateCurvatures), so it changes when the
# way under the truck or the predicted next way changes -- not every tick. The change key is the geometry only (every
# valid point at 1e-6 deg): mapd re-smooths velocities against its previous targets, and a velocity-only change would
# re-log an identical path.
MAPD_PATH_MAX_PTS = 256        # a record never carries more points than this (the size bound)
MAPD_PATH_ALIGN = 128          # a longer path is logged as a window starting at a multiple of this ...
MAPD_PATH_BACK_PTS = 8         # ... at or before this many points behind the point nearest the truck
MAPD_PATH_LOG_S = 30.0         # Rule 2: throttle for the failure log (runs at ~1 Hz)


def mapd_path_encode(points, cur_lat, cur_lon, max_pts: int = MAPD_PATH_MAX_PTS):
  """mapdpathlog2pnw (PURE): (key, fragment) for mapd's point list. `key` changes exactly when the logged content would
  (the geometry of every valid point, plus the window start when the path is longer than `max_pts`); `fragment` is the
  record body. Positions are integer micro-degrees: the first logged point absolute (lat0/lon0), every next one a
  delta from the previous (dla/dlo); `v` is mapd's target velocity in 0.1 m/s (null where it is not finite).
  n = valid points, bad = points dropped as malformed / non-finite, i0 = index of the first logged point, k = count
  logged. A path longer than max_pts is logged as the max_pts-point window starting at the MAPD_PATH_ALIGN multiple at
  or before MAPD_PATH_BACK_PTS behind the point nearest the truck (index 0 without a fix), so the window only moves --
  and re-logs -- when the truck crosses an alignment boundary. Never raises on bad points; they are counted."""
  pts, bad = [], 0
  for p in points or ():
    try:
      la, lo = float(p["latitude"]), float(p["longitude"])
    except (KeyError, TypeError, ValueError):
      bad += 1
      continue
    if not (math.isfinite(la) and math.isfinite(lo)):
      bad += 1
      continue
    try:
      v = float(p.get("velocity"))
    except (TypeError, ValueError):
      v = float("nan")
    pts.append((int(round(la * 1e6)), int(round(lo * 1e6)), int(round(v * 10.0)) if math.isfinite(v) else None))
  n = len(pts)
  i0 = 0
  if n > max_pts:
    if cur_lat is not None and cur_lon is not None:
      near = min(range(n), key=lambda i: _haversine_m(cur_lat, cur_lon, pts[i][0] / 1e6, pts[i][1] / 1e6))
      i0 = (max(near - MAPD_PATH_BACK_PTS, 0) // MAPD_PATH_ALIGN) * MAPD_PATH_ALIGN
    i0 = min(i0, n - max_pts)
  win = pts[i0:i0 + max_pts]
  key = (tuple((a, b) for a, b, _ in pts), i0)
  frag = {"n": n, "bad": bad, "i0": i0, "k": len(win),
          "lat0": win[0][0] if win else None, "lon0": win[0][1] if win else None,
          "dla": [win[i][0] - win[i - 1][0] for i in range(1, len(win))],
          "dlo": [win[i][1] - win[i - 1][1] for i in range(1, len(win))],
          "v": [w[2] for w in win]}
  return key, frag


def mapd_path_decode(frag):
  """mapdpathlog2pnw: the logged window back as [(lat, lon, velocity m/s or None)] -- the inverse the analysis side
  uses, pinned here by the tests so the two cannot drift."""
  if not frag.get("k"):
    return []
  la, lo = frag["lat0"], frag["lon0"]
  out = [(la, lo)]
  for a, b in zip(frag["dla"], frag["dlo"], strict=True):
    la, lo = la + a, lo + b
    out.append((la, lo))
  return [(a / 1e6, b / 1e6, None if v is None else v / 10.0) for (a, b), v in zip(out, frag["v"], strict=True)]


def _mapd_path_log(ctl) -> None:
  """mapdpathlog2pnw: append one {"ev":"mapdPath"} record to ces_events when mapd's path geometry changed since the
  last one written (see mapd_path_encode). Change-only, so a static path costs one record, not one per second. Runs
  wherever _read_map runs (CES on, and the CES-off steer breadcrumb), on every car. TELEMETRY ONLY: nothing reads it.
  A failure is logged (throttled, with a count) and the next refresh retries -- a broken path log must never cost the
  map read it rides on. A module function taking the controller, like _curvelead_clear: the telemetry tests drive
  _read_map on permissive stubs."""
  try:
    key, frag = mapd_path_encode(ctl._map_targets, ctl._cur_lat, ctl._cur_lon)
    if key == getattr(ctl, "_mapd_path_key", None):
      return
    seq = (getattr(ctl, "_mapd_path_seq", None) or 0) + 1
    now_wall = time.time()  # noqa: TID251 -- wall clock, for route/time correlation like every record
    rec = {"t": round(now_wall, 1), "ev": "mapdPath", "car": getattr(ctl, "_car", ""), "seq": seq,
           "lat": ctl._cur_lat, "lon": ctl._cur_lon, "bearing": ctl._cur_bearing, **frag}
    if clock_bad(now_wall):
      rec["clockBad"] = True
    ctl._append_event(rec)
    ctl._mapd_path_key, ctl._mapd_path_seq = key, seq
  except Exception as e:
    n = (getattr(ctl, "_mapd_path_err_n", None) or 0) + 1
    now = time.monotonic()
    if now - (getattr(ctl, "_mapd_path_err_t", None) or -1e9) > MAPD_PATH_LOG_S:
      n_log, ctl._mapd_path_err_t, ctl._mapd_path_err_n = n, now, 0
      cloudlog.exception(f"mapdpathlog2pnw: mapd path record FAILED ({type(e).__name__}) -- the path is not being " +
                         f"logged ({n_log} failure(s) since the last log)")
    else:
      ctl._mapd_path_err_n = n


class CurvePeak:
  """curvedbtel2pnw section 3.3 (P1-C) + 3.1 + 3.5: the 100 Hz accumulator each ces_events record
  drains. Pure arithmetic on primitives -- no I/O, no clock, no messaging, no exceptions.

  WHY IT LIVES HERE AND NOT IN A DAEMON, which is the single most important structural fact about
  this feature: `slKCmd`/`slKActl` are NOT available at control rate outside controlsd. controlsd
  publishes SteerLimitStatus behind a `% 20 == 0` gate (5 Hz) and ces_pnw reads it in _read_map() at
  ~1 Hz, so a "per-second max" over that feed is a max of at most 5 samples, not 100. And a
  background process polling faster would need carState/controlsState msgq subscriptions -- the
  exact pattern behind the 2026-07-13 uploader commIssue cascade
  ([[feedback-no-carstate-sub-in-background-procs]]). So: the daemon compacts, ces_pnw measures.

  WHY max(commanded, achieved) AND NOT ACHIEVED ALONE (defect D2): achieved curvature is bounded by
  steering authority. 30 % of hands-off curve ticks carry a saturation flag, and on the 2026-09-08
  19:44 PSCM LimitReached event the request went 0.1225 -> 0.162 rad with the wheel flat. Where the
  truck cannot follow, achieved UNDER-reads the road -- precisely on the curves that matter. The
  commanded half is what the planner believed the road was; the achieved half is what happened.

  COST: three abs + three compares per tick. Proven affordable -- controlsd already runs an
  identical 100 Hz peak accumulator (_flight_peak_achlat_acc, controlsd.py:445-449) in a process
  with the same real-time budget.

  WINDOW SEMANTICS: take() drains and restarts, so a record's kPeak covers exactly the ticks since
  the PREVIOUS record -- normally ~100 (the ~1 Hz tick cadence), fewer around an adopt record.
  `n` is reported as kPeakN so "nothing was measured" (the visK failure mode: a field that is logged
  but never computed) is never confusable with "the road was straight"."""
  __slots__ = ("k_peak", "k_pose_peak", "n", "dq_bits")

  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.k_peak = 0.0
    self.k_pose_peak = 0.0
    self.n = 0
    self.dq_bits = 0

  def step(self, k_actl, k_cmd, k_pose, dq_bits: int = 0) -> None:
    """One control tick. Any of the three curvatures may be None (missing / non-finite / dead
    sensor) and simply does not contribute; `n` still counts the tick, so a window that ran but saw
    nothing is distinguishable from a window that never ran."""
    self.n += 1
    if k_actl is not None:
      a = abs(k_actl)
      if a > self.k_peak:
        self.k_peak = a
    if k_cmd is not None:
      a = abs(k_cmd)
      if a > self.k_peak:
        self.k_peak = a
    if k_pose is not None:
      a = abs(k_pose)
      if a > self.k_pose_peak:
        self.k_pose_peak = a
    if dq_bits:
      self.dq_bits |= int(dq_bits)

  def take(self) -> tuple:
    """Drain this window and start the next: (k_peak, k_pose_peak, n, dq_bits)."""
    out = (self.k_peak, self.k_pose_peak, self.n, self.dq_bits)
    self.reset()
    return out


# Every key _curve_tele() emits, pinned by test_curvedbtel2pnw.py. Same contract as
# CURVELEAD_TELE_KEYS/VTSC_TELE_KEYS: adding a field here without emitting it (or vice versa)
# silently produces a null column that reads as "the feature did not trigger" -- that has now
# happened four times in this file's history (visK, icbmKVis, waysel2pnw's eight, lcSpdA).
CURVE_TELE_KEYS = ("kPeak", "kPeakN", "kPoseP", "kPose", "achLatPose", "dq", "dqWhy", "strTq",
                   "mapLat", "mapLon", "mapCandD")


def _curve_tele(ctl, raw_vego, map_dist, cand_pt=None) -> dict:
  """curvedbtel2pnw: the telemetry fragment for BOTH ces_events record families (the tick/adopt
  record and the CES-off "steer" breadcrumb), so the two cannot drift -- the one-builder contract
  _curvelead_tele already carries.

  SIDE EFFECT, and it is deliberate: this DRAINS the accumulator (CurvePeak.take), exactly like
  _event_record consuming _gl_ev_pending. It must therefore be called at most once per record, and
  the two callers are mutually exclusive per tick (_steer_log_step returns immediately once
  _enabled is True, and _publish_status builds either an adopt OR a tick record, never both).

  TWO WAYS TO NAME THE CANDIDATE, and which one the caller uses matters (Fable 2026-09-16):

  * `cand_pt` -- an ALREADY-RESOLVED (lat, lon), used whenever ICBM's source is a map point. ICBM
    measures its candidate distance from its PROJECTED position (plat/plon), so only ICBM can match
    it; re-matching that number here, against this record's raw fix, picks the neighbouring node.
    mapCandD is then recomputed as the honest thing: the distance from THIS record's fix to THAT
    point, which is what a consumer checking "are the coordinates mapCandD away from the truck"
    needs it to mean.
  * `map_dist` -- CES's own `mapDist`, matched here against the raw fix, which is the origin CES
    measured it from. The fallback for every non-map source, and the only mode the CES-off
    breadcrumb uses (it passes None: no map candidate at all, so mapLat/mapLon are null and the
    section 3.7 check reports that as an expected-null population rather than a defect).

  Fable I1 (2026-09-16): this used to be handed the record's `mapDist` unconditionally. That is CES's
  10 s candidate (`map_target_dist`, horizon ~308 m at 90 mph) while ICBM's FAR source reaches
  MAP_SOURCE_HORIZON_M (500 m), so on a far-candidate record mapDist was 0.0/null or named a
  DIFFERENT, nearer curve -- i.e. mapLat/mapLon were wrong or absent on exactly the far-map
  phantoms section 3.4 was added to locate.

  Never raises: a missing/absent accumulator (the permissive test stub, or a controller built before
  this feature) yields an all-null fragment with kPeakN 0, which is the honest reading."""
  peak = getattr(ctl, "_curve_peak", None)
  if peak is not None:
    k_peak, k_pose_peak, n, dq_bits = peak.take()
  else:
    k_peak, k_pose_peak, n, dq_bits = 0.0, 0.0, 0, 0
  pose_k = getattr(ctl, "_pose_k", None)
  la, lo = getattr(ctl, "_cur_lat", None), getattr(ctl, "_cur_lon", None)
  if cand_pt is not None:
    map_lat, map_lon = cand_pt
    if None in (map_lat, map_lon, la, lo):
      # No fix on THIS record (ICBM latched a point up to 250 ms ago and _read_map has since nulled
      # the position), or no point. Null BOTH, exactly as map_candidate_point does with no fix.
      # Emitting coordinates with a null mapCandD would be an I3c orphan -- this feature's own
      # acceptance check FAILING on a legitimate GPS blip, on the first drive it is used for.
      map_lat, map_lon, cand_d = None, None, 0.0
    else:
      # ICBM already resolved it, from the origin it measured the distance at. Re-derive the distance
      # from THIS record's fix so mapCandD and mapLat/mapLon are the same claim.
      cand_d = _haversine_m(la, lo, map_lat, map_lon)
  else:
    map_lat, map_lon = map_candidate_point(getattr(ctl, "_map_targets", None), la, lo, map_dist)
    # Same acceptance map_candidate_point applies (None / non-numeric / <=0 / inf all mean "no
    # candidate this tick"), so mapCandD is null exactly when mapLat/mapLon are null for that reason.
    try:
      cand_d = float(map_dist) if map_dist is not None else 0.0
    except (TypeError, ValueError):
      cand_d = 0.0
  return {
    # section 3.3: the per-second PEAK of max(|achieved|, |commanded|). Null when the window
    # measured nothing at all -- read kPeakN first, never kPeak alone.
    "kPeak": _zero_is_null(round(k_peak, 6)) if n else None,
    "kPeakN": n,
    # section 3.1 at peak resolution: the deviceMotion-derived achieved half on its own. This is the
    # ONLY achieved curvature the Tesla has (D1), and section 3.9's exit criterion 1 ("alive on both
    # cars") cannot be met from a 1 Hz sample of a quantity section 3.3 itself argues must be peaked.
    "kPoseP": _zero_is_null(round(k_pose_peak, 6)) if n else None,
    # section 3.1 instantaneous, sampled exactly the way slKActl/achLat are sampled so the
    # cross-check between the two sources is apples-to-apples. Signed (direction is information).
    "kPose": _zero_is_null(round(pose_k, 6)) if pose_k is not None else None,
    "achLatPose": _zero_is_null(_round_or_none(_ach_lat(pose_k, raw_vego), 3)),
    # section 3.5: one OR over the window. None (not False) when the window never ran -- "no ticks"
    # is not "clean".
    "dq": bool(dq_bits) if n else None,
    "dqWhy": _dq_names(dq_bits) if dq_bits else None,
    # section 3.6: driver steering torque -- SEVERITY, where strPrs is only presence. Ford
    # SteeringColumnTorque is +-8 Nm and Tesla EPAS_torsionBarTorque +-20.5 Nm: same unit, different
    # scale, so it is per-car and must never be thresholded car-agnostically.
    # Known limitation, stated rather than hidden: this is the 1 Hz SAMPLE the design asks for, not
    # a peak, so a short override can be sampled at zero. `dq`/`dqWhy` still flag that second.
    "strTq": _zero_is_null(getattr(ctl, "_str_tq", None)),
    # section 3.4: where the CURVE is, not where the truck is. mapCandD is the distance mapLat/mapLon
    # were resolved AT -- without it, a null pair cannot be told apart from a pair matched against
    # the wrong candidate, and checker I3 has nothing sound to measure the coordinates against.
    "mapLat": map_lat, "mapLon": map_lon,
    "mapCandD": round(cand_d, 0) if cand_d > 0.0 and math.isfinite(cand_d) else None,
  }


_COMPASS_PTS = ("N", "NE", "E", "SE", "S", "SW", "W", "NW")


def _compass(bearing):
  """8-point compass heading from a GPS bearing (deg, 0=N, clockwise). None/non-finite bearing (no
  GPS fix yet) degrades to None, never raises."""
  try:
    if bearing is None:
      return None
    b = float(bearing)
    if not math.isfinite(b):
      return None
    return _COMPASS_PTS[int((b + 22.5) // 45) % 8]
  except (TypeError, ValueError):
    return None


# steerpower2pnw I4 review fix: a GPS fix that has lat/lon but no computed course (standstill, or the
# capnp bearingDeg field simply defaulting to 0.0 before the GPS stack has ever computed one) is
# indistinguishable from a genuine true-north 0.0 reading once it reaches _compass() -- silently
# biasing the "N" bucket with what are actually no-course-yet samples. Gate at the LOGGING site (not
# in _read_map -- other consumers of self._cur_bearing still want its 0.0 default) on the record's own
# `gps` boolean (lat AND lon both present -- the same test every record already uses to populate its
# "gps" field). A frozen/stale bearing while gps_valid is True is accepted (still logged, not nulled)
# -- only a genuinely absent fix degrades to None.
def _heading_if_fixed(bearing, gps_valid: bool):
  """8-pt compass heading, or None if `gps_valid` is False (no current lat/lon fix). Pure."""
  return _compass(bearing) if gps_valid else None


# steerpower2pnw I3 review fix: a steerEvent is emitted 0.75-5 s AFTER the saturation onset (the
# post-hold debounce in controlsd's flight-recorder state machine -- see FLIGHT_POST_HOLD_S /
# FLIGHT_MAX_EVENT_S), but heading was being stamped from self._cur_bearing, the ~1 Hz-refreshed
# value AT EMIT TIME. Through a curve, heading rotates ~15-20 deg/s, so the peak's true direction can
# be 45-90 deg off from the emit-time heading -- mis-filing peakAchLat under the wrong compass
# direction, defeating the by-direction capability map this whole feature exists to build. Fix: keep a
# small bounded ring of (wall_time, bearing, gps_valid) samples -- appended once per _read_map()
# refresh (~1 Hz, see its tail) -- and look up the sample NEAREST the episode's actual onset time
# (controlsd's "onsetT", see the _flight_start_wall comment there) instead of using the live value.
_BEARING_HIST_MAXLEN = 30   # ~30 s of ~1 Hz samples -- comfortably covers the 0.75-5 s emit lag


def _nearest_bearing(hist, t_wall):
  """Return (bearing, gps_valid) from the (wall_time, bearing, gps_valid) tuple in `hist` whose
  wall_time is closest to `t_wall`. (None, False) if `hist` is empty or `t_wall` isn't a real number.
  Pure; never raises."""
  if not hist:
    return None, False
  try:
    t_wall = float(t_wall)
  except (TypeError, ValueError):
    return None, False
  best = min(hist, key=lambda s: abs(s[0] - t_wall))
  return best[1], best[2]


# icbmonset: mapd's curvature calc (Heron's formula on near-collinear OSM nodes, see
# system/mapd/mapd_configd.py) occasionally emits a FINITE but physically-implausible high target
# velocity instead of NaN -- the existing NaN guards below don't catch it. Field-observed live
# 2026-07-18 (Ballard/Shilshole tight city curves, drive_report `drives/2026-07-18/
# lightning-icbm-curve/`): raw reads of 46.5-128.6 m/s (104-288 mph) at curve entry, settling to the
# real target (e.g. 14.6 m/s) 3-4 s later. The ceiling below is set ABOVE the highest RAW target ever
# exercised in this file's own test suite (110 mph / 49.2 m/s, `test_far_map_dec_only_above_ceiling_
# ignored` -- a genuine generous-sweeper reading, not noise) so it can never reclassify a previously
# real value as noise.
#
# SCOPE (Fable review, 2026-07-18): `_map_v_sane` is wired ONLY into `upcoming_curve` and
# `icbm_far_map_candidate` -- the two CANDIDATE scanners, where a rejected point can only ever REMOVE
# a value that would already have failed the reduce-only/binding test on its own (provably a no-op
# for every existing decision downstream: v_ego - tv is always very negative, tv*scale is always far
# above any sharp-curve/binding threshold). It is deliberately NOT wired into `icbm_map_reach`
# (reverted -- see that function's own docstring): pfeiferj's targetVelocity is a `sqrt(2/kappa)`-
# style function of curve RADIUS, so a wide/near-straight node (radius > ~1.7 km) legitimately
# reports tv > this ceiling, and a straight/unmatched node legitimately carries the capnp default
# 0.0 -- both are genuine "no slowdown needed" map verdicts on ordinary straight road, not noise.
# Gating REACH (map "coverage") on tv would have zeroed out coverage on straights and wrongly opened
# the MAP-FIRST gate (icbm_vision_may_start) for vision there -- the exact vision-over-slow class the
# 2026-07-12 driver rule ("vis=60 dec ticks") exists to suppress. `tv` alone can't distinguish "Heron
# glitch at a curve entry" from "legitimate gentle/straight road" -- reach stays position-based only.
#
# KNOWN PARTIAL COVERAGE (LOW, Fable finding 2): the ceiling can't be set below the legitimate 49.2
# m/s (110 mph) sweeper reading above without reclassifying real data as noise, so the observed
# 46.5-58 m/s slice of the garbage band (below this ceiling) still passes `_map_v_sane` and can still
# mask a real curve candidate in `upcoming_curve`/`icbm_far_map_candidate` the same way the >=60 m/s
# spikes used to. This is a PARTIAL fix for the primary late-onset stall, not a complete one -- if the
# stall recurs with an observed garbage read in the 46.5-58 m/s range, that is this known gap, not a
# new regression.
MAP_CURVE_V_SANITY_MAX_MS = 58.0   # m/s (~130 mph)


def _map_v_sane(tv) -> bool:
  """icbmonset: True when a raw mapd curve-target velocity (m/s) is finite, positive, and under the
  implausibility ceiling above. Wired into the two candidate scanners (upcoming_curve,
  icbm_far_map_candidate) so a curvature-noise spike is rejected the same way NaN already is, instead
  of being treated as a legitimate candidate. Deliberately NOT used by icbm_map_reach -- see the
  SCOPE note above. Pure; never raises."""
  try:
    tv = float(tv)
  except (TypeError, ValueError):
    return False
  return tv == tv and 0.0 < tv <= MAP_CURVE_V_SANITY_MAX_MS   # tv==tv rejects NaN


def vision_curve_lat_accel(orientation_rate_z, velocity_x, timebase, v_ego):
  """FrogPilot-style vision curve detector: predicted lateral accel + time-to-curve over the model
  horizon. Returns (predicted_lat_accel m/s^2, time_to_curve s). Pure; lists must be equal length."""
  if not orientation_rate_z or not velocity_x or not timebase:
    return 0.0, 1.0
  n = min(len(orientation_rate_z), len(velocity_x), len(timebase))
  best_acc, best_t, best_abs = 0.0, 1.0, -1.0
  for i in range(n):
    lat = orientation_rate_z[i] * velocity_x[i]   # yaw_rate * speed = lateral accel
    if abs(lat) > best_abs:
      best_abs, best_acc, best_t = abs(lat), lat, timebase[i]
  return best_acc, max(best_t, 1.0)


# icbm2pnw: comfort decel used to decide WHEN a curve starts binding the stock-ACC set speed. The
# stock ACC does the actual braking to the new set point; this only times the hand-off (gentle,
# truck-profile). Reduce-only: targets never exceed the driver's own latched set speed.
ICBM_A_DECEL = 0.8          # m/s^2 comfort approach decel
ICBM_MARGIN_M = 30.0        # start a little early — button steps + ACC response add latency
ICBM_MIN_DROP_MS = 1.0      # ignore caps within ~2 mph of the set speed (not worth taps)
# curveslow-lightning: floor on |predicted lateral accel| before a vision curve is even a candidate
# (div-by-zero guard + straightaway rejector). Reuses the CES vision-enter threshold so a curve the
# camera calls "not a curve" for the CES trip is also not one for ICBM.
ICBM_VISION_ENTER = C.CURVE_LAT_ACCEL_ENTER   # m/s^2 (1.9)
ICBM_VISION_EPS = 0.05                          # m/s^2 floor inside the sqrt (never divide by ~0)
# descentcurve2pnw: at 90 mph the drive's map candidate came from a 10 s time window (~400 m) while
# shedding 25 mph at the 0.8 comfort decel needs ~510 m — the curve became visible already-late.
# The full-horizon scan (ICBM_MAP_HORIZON_M = mapd's 500 m cap) closes that gap. For very LARGE
# drops the assumed approach decel firms from ICBM_A_DECEL toward the Lightning's tunable
# icbm_firm_decel (~1.4; stock ACC does the actual braking — this only shapes the tap-start
# envelope, and the ramp starts at 30 mph of drop so the field case, a 25 mph drop, still uses the
# full comfort envelope and binds at first sight).
ICBM_MAP_HORIZON_M = MAP_SOURCE_HORIZON_M   # m; scan the FULL published map path
ICBM_FIRM_DROP_LO = 13.4    # m/s (~30 mph) required drop where the approach decel starts firming
ICBM_FIRM_DROP_HI = 26.8    # m/s (~60 mph) required drop where it reaches the firm ceiling
# icbmlatestart2pnw (owner 2026-10-15, roundabout "crawl"): a LARGE-drop curve on an open road may START its slowdown only
# by the 0.8 m/s^2 + 30 m envelope, not by the tracking window (which fired ~50-60 m early; the executor then jumped the
# set to the apex). "Open road" = no lead seen for this long AND the truck is at its set speed (not lead-bound).
ICBM_LATE_LEAD_WAIT_S = 5.0
ICBM_LATE_HOLD_TOL_M = 40.0    # a held candidate must sit within this of the spot that started the cap (GPS / path-sampling slack)
ICBM_LATE_REANCHOR_SLACK_M = 5.0   # the tracked distance may be re-anchored UP by at most this per tick (unsigned node distances)
ICBM_LATE_REANCHOR_STOP_M = 5.0    # no re-anchoring once the tracked distance is this close to the node
ICBM_LATE_HOLD_PASS_M = 25.0   # the truck has passed that spot once its distance to it grows this far above the minimum seen
ICBM_LATE_BOUND_MS = 1.5 * 0.44704   # v_ego below ref by more than this (1.5 mph) = lead/traffic-bound: today's tracking start


ICBM_ERR_LOG_S = 30.0   # rule-2: throttle the _icbm_step failure log (it runs at ~4 Hz)
# silentexc2pnw (Rule 2): the lead-pacing failure log (_curvelead_failed) -- the first failure at once, then at most one
# line per this many seconds, naming the exception type and counting the failures since the previous line (the
# twistyr2pnw / foldlog2pnw pattern). Its own interval: ICBM_ERR_LOG_S above keeps throttling _icbm_step's own log.
CURVELEAD_ERR_LOG_S = 60.0
# gpslag2pnw (owner 2026-09-13: "build it, keep curve timing"). ICBM re-derives its own ego position on
# every ~4 Hz tick from the LastGPSPositionPnw fix and its `fix_ts` (mapd_configd), instead of holding the
# 1 Hz read. The position is projected along the bearing to (now - ICBM_GPS_LAG_KEEP_S), NOT to now:
# every ICBM start rule is a distance threshold, and the weekend's ICBM starts were decided on an ego
# that lagged by a median 1.79 s (p5/95 1.09/2.31, drives/2026-09-12/central-oregon-weekend/gps/
# q1_results.txt). Projecting to now would start every slowdown ~v*1.8 s earlier. The keep is centred on
# the TRUCK fix, the Lightning's primary source (owner 2026-09-13): its fix_ts is the CAN receipt, and the
# truck position is itself ~0.20 s older than that (GPS_TRUCK_VS_COMMA.md s2), so 1.79 - 0.20 = 1.59 s
# reproduces the weekend's average start on the truck fix. Device-fix starts (the fallback) sit ~0.2 s
# earlier by design. Either way the spread goes (fix age, 1 Hz read phase, receiver switches).
ICBM_GPS_LAG_KEEP_S = 1.59
# A fix older than this is not projected: ICBM's map-curve lookups see NO GPS (no map/far candidate,
# map reach 0 so vision may start). 126 s of frozen device GPS in the SR 99 tunnel is the case.
ICBM_GPS_MAX_AGE_S = 5.0
# gpsdrgate2pnw (Fable, gpslag2pnw review): if the fix goes stale while a MAP/FAR cap episode is running, the
# episode would read the vanished candidates as "curve cleared" -> 3 s silent -> RESTORE toward the pre-curve
# set while still approaching the curve the map had rated (Fable's probe: publish emptied 137 m before it).
# Unknown is not clear, and a held lower set is the DEC-only direction, so the running cap is HELD until
# the truck has driven past where its binding candidate was (+ ICBM_MARGIN_M, integrated from v_ego), then
# the normal clear/apex-passed/restore path (with its in-curve pause) takes over. Bounded in time for a
# stopped truck; the value is a judgement (a held low set costs speed, not safety), not a measurement.
ICBM_GPS_STALE_HOLD_MAX_S = 60.0


def icbm_project_position(lat, lon, bearing, fix_ts, v_ego, now,
                          keep_s=ICBM_GPS_LAG_KEEP_S, max_age_s=ICBM_GPS_MAX_AGE_S):
  """gpslag2pnw: ICBM's ego position for THIS tick -> (lat, lon, age, state).

  state: "proj" projected by v_ego*(age - keep_s) along `bearing`; "stale" age outside [0, max_age_s]
  (lat/lon None: no GPS for the map lookups; a negative age is a `fix_ts` from a previous boot);
  "raw" no fix time or no usable bearing/speed (position used unprojected, as before gpslag2pnw);
  "none" no position. Pure; never raises."""
  if lat is None or lon is None:
    return None, None, None, "none"
  try:
    age = float(now) - float(fix_ts)
  except (TypeError, ValueError):
    return lat, lon, None, "raw"
  if not 0.0 <= age <= max_age_s:
    return None, None, age, "stale"
  try:
    d = float(v_ego) * (age - keep_s)
    brg = math.radians(float(bearing))
    la, lo = float(lat), float(lon)
    if not (math.isfinite(d) and math.isfinite(brg)):
      raise ValueError("non-finite projection")
  except (TypeError, ValueError):
    return lat, lon, age, "raw"
  return (la + d * math.cos(brg) / 111320.0,
          lo + d * math.sin(brg) / (111320.0 * max(math.cos(math.radians(la)), 1e-6)), age, "proj")


def icbm_approach_decel(v_ego, apex, firm_decel=0.0, a_base=ICBM_A_DECEL,
                        drop_lo=ICBM_FIRM_DROP_LO, drop_hi=ICBM_FIRM_DROP_HI):
  """descentcurve2pnw: assumed approach decel for the binding envelope — the base comfort decel for
  normal drops, ramping linearly toward `firm_decel` for very large (v_ego - apex) drops.
  firm_decel 0 / None / <= a_base (the non-Lightning default) -> a_base exactly (byte-identical to
  the pre-descentcurve behavior). Monotonic non-decreasing in the drop; always within
  [a_base, firm_decel]. Pure."""
  if not firm_decel or firm_decel <= a_base:
    return a_base
  drop = max(float(v_ego) - float(apex), 0.0)
  if drop <= drop_lo:
    return a_base
  if drop >= drop_hi:
    return firm_decel
  return a_base + (firm_decel - a_base) * (drop - drop_lo) / (drop_hi - drop_lo)


def icbm_vision_apex(v_ego, curve_lat_accel_vision, time_to_curve, a_lat=VTSC_A_LAT):
  """curveslow-lightning: turn the model's predicted lateral accel into a vision curve candidate for
  ICBM, mirroring the VTSC vision path. From lat_accel = v^2 * kappa the safe speed holding a_lat is
  vis_apex = v_ego*sqrt(a_lat/|lat|); distance = time_to_curve*v_ego. Returns (apex_v m/s, dist m), or
  (0.0, inf) when it is NOT a candidate (too straight / no speed). Pure; never raises."""
  try:
    lat = abs(float(curve_lat_accel_vision))
    v = float(v_ego)
    if v <= 0.0 or lat <= ICBM_VISION_ENTER:
      return 0.0, float('inf')
    apex = v * math.sqrt(a_lat / max(lat, ICBM_VISION_EPS))
    dist = max(float(time_to_curve) * v, 0.0)
    return max(apex, 0.0), dist
  except (TypeError, ValueError):
    return 0.0, float('inf')


def _icbm_binding_apex(v_ego, ref, apex, dist, a_decel=ICBM_A_DECEL):
  """One curve candidate -> the apex speed it commands IF it both (a) is reduce-only (apex sits
  ICBM_MIN_DROP_MS below the ceiling `ref`) and (b) has entered the brake envelope at `a_decel`
  (default = the comfort decel; descentcurve2pnw passes the drop-scaled icbm_approach_decel).
  Else None. Identical envelope math to the original map-only path. Pure."""
  if apex is None or dist == float('inf') or apex >= ref - ICBM_MIN_DROP_MS:
    return None
  brake_dist = max(v_ego * v_ego - apex * apex, 0.0) / (2.0 * a_decel) + ICBM_MARGIN_M
  if dist <= brake_dist:
    return max(apex, 0.0)
  return None


def icbm_far_map_candidate(points, cur_lat, cur_lon, v_ego, ref, scale_fn, map_scale=1.0,
                           firm_decel=0.0, horizon_m=ICBM_MAP_HORIZON_M, eff_fn=None, skip_late=None, min_d=0.0):
  """descentcurve2pnw: FULL-horizon map candidate for ICBM. Scans every mapd path point out to
  `horizon_m` (mapd's 500 m publish cap — vs the old 10 s time window, ~400 m at 90 mph) and
  returns (apex_eff m/s, dist m, apex_RAW m/s) of the MOST-BINDING candidate — the one whose decel-limited brake
  cap is lowest right now (same selection idea as VTSC's most_binding_map_curve, so a far sharp
  curve can't shadow a nearer curve that needs action first). Candidates apply the shared tiered
  scale (scale_fn) AND the Lightning map-speed discount `map_scale` (<= 1.0, from PnwVehicle — OSM
  curve speeds are calibrated for stronger-steering cars) BEFORE the reduce-only test, so selection
  and use can't disagree. The per-point envelope uses the same drop-scaled icbm_approach_decel the
  downstream binding test uses. Returns (0.0, inf, 0.0) if none. The actual DEC-only binding decision
  stays in icbm_curve_target/_icbm_binding_apex. NaN- and curvature-noise-guarded like upcoming_curve
  (icbmonset: `_map_v_sane` rejects implausible finite reads, not just NaN). Pure.

  icbmslow2pnw: the third element is the winning point's UNSCALED mapd velocity. The floor that
  bounds the Lightning curve penalty needs the candidate's own rating, and this is the only place
  that number is known for certain — re-deriving it later by matching on `best_d` would re-open the
  neighbouring-node trap map_candidate_point's docstring warns about, and inverting the scale would
  silently rot the day icbm_map_eff_scale changes again (it already has, 2026-08-11).

  curveshape2pnw: eff_fn(tv, dist), when given, prices each point instead of scale_fn(tv) * tv * map_scale (the
  measured-shape stage's ShapePricer, live mode only). None (the default) is the exact old expression.

  icbmlatestart2pnw: skip_late=(late_drop, late_apex_max), when given, leaves out every point the late-start rule applies to
  (drop ref - eff >= late_drop and eff <= late_apex_max), so the result is the most-binding point that would still start by
  the tracking window -- the "shallow curve that starts the episode first" probe. None = every point (the old behaviour)."""
  if not points or cur_lat is None or cur_lon is None or ref <= 0.0:
    return 0.0, float('inf'), 0.0
  best_cap = float('inf')
  best_v, best_d, best_raw = 0.0, float('inf'), 0.0
  for p in points:
    try:
      d = _haversine_m(cur_lat, cur_lon, p["latitude"], p["longitude"])
      tv = float(p["velocity"])
    except (KeyError, TypeError, ValueError):
      continue
    if not _map_v_sane(tv) or d != d:    # icbmonset: NaN + curvature-noise guard (mapd emits both live)
      continue
    if not (max(min_d, 0.0) < d <= horizon_m):   # icbmvisraise2pnw: min_d > 0 = only the points beyond the camera
      continue
    eff = scale_fn(tv) * tv * map_scale if eff_fn is None else eff_fn(tv, d)
    if eff >= ref - ICBM_MIN_DROP_MS:
      continue                                  # reduce-only: not meaningfully below the ceiling
    if skip_late is not None and skip_late[0] > 0 and ref - eff >= skip_late[0] and eff <= skip_late[1]:
      continue
    a = icbm_approach_decel(v_ego, eff, firm_decel)
    cap = math.sqrt(eff * eff + 2.0 * a * max(d - ICBM_MARGIN_M, 0.0))   # decel envelope from here
    if cap < best_cap:
      best_cap, best_v, best_d, best_raw = cap, eff, d, tv
  return best_v, best_d, best_raw


def icbm_map_reach(points, cur_lat, cur_lon, horizon_m=ICBM_MAP_HORIZON_M) -> float:
  """icbmmapfirst2pnw: how far ahead the published mapd path COVERS the road (m) — the farthest
  valid path point within mapd's horizon. 0.0 = no usable coverage (mapd down / no data / GPS lost /
  a stale path we have driven > horizon_m away from). Used by the MAP-FIRST start gate: a vision
  candidate INSIDE this reach is on a stretch the map has judged, so the map verdict (including "no
  slowdown needed") wins for STARTING episodes. Distances are recomputed from the CURRENT position
  every call, so a dead mapd's last path decays out of coverage as we drive on (mapd-liveness
  fallback: vision regains the right to initiate). NaN-guarded like the other scanners.

  icbmonset (POSITION-based only, deliberately NOT `_map_v_sane`-gated — see the reversion note at
  MAP_CURVE_V_SANITY_MAX_MS): reach means "mapd published a point here", independent of what its
  velocity says. pfeiferj's targetVelocity is `sqrt(2/kappa)`-derived: a wide/near-straight node
  (radius > ~1.7 km) legitimately reports a HIGH target velocity, and a straight/unmatched node
  legitimately carries the capnp default 0.0 — both are genuine "no slowdown needed here" verdicts,
  not noise, and gating reach on velocity would silently zero out coverage on ordinary straight
  road, wrongly opening icbm_vision_may_start there (the exact vision-over-slow class the
  2026-07-12 driver rule exists to suppress). Pure."""
  if not points or cur_lat is None or cur_lon is None:
    return 0.0
  reach = 0.0
  for p in points:
    try:
      d = _haversine_m(cur_lat, cur_lon, p["latitude"], p["longitude"])
    except (KeyError, TypeError, ValueError):
      continue
    if d != d:                                    # NaN guard
      continue
    if reach < d <= horizon_m:
      reach = d
  return reach


def icbm_in_curve(lat_accel_now, curve_lat_accel_vision, time_to_curve) -> bool:
  """icbmmapfirst2pnw (driver rule 2): True when the vehicle is ALREADY loaded in a curve — either
  the measured-now lateral accel (model yaw_rate*speed at t~0) is above the CES curve-exit
  hysteresis, or the camera's binding curve is effectively under us (a real vision curve with less
  than the act-window left). While True, no NEW dec episode may start (hold the current set), a
  restore may not BEGIN, and a running restore PAUSES. Defensive: bad input -> False (never blocks
  on garbage — the pre-mapfirst behavior). Pure."""
  try:
    if abs(float(lat_accel_now)) >= ICBM_IN_CURVE_LAT:
      return True
    return (abs(float(curve_lat_accel_vision)) > ICBM_VISION_ENTER
            and float(time_to_curve) < ICBM_VIS_MIN_TTC_S)
  except (TypeError, ValueError):
    return False


def icbm_vision_may_start(vis_dist, time_to_curve, map_reach) -> bool:
  """icbmmapfirst2pnw (driver rule 1): vision may INITIATE a new slow-down episode only when
  (a) the map does NOT cover that stretch (candidate beyond the map's coverage reach — includes
  mapd dead/blind, reach 0.0) AND (b) there is still time to act BEFORE the curve. Running
  episodes are not gated by this (callers apply it only when starting). Pure."""
  try:
    return float(vis_dist) > float(map_reach) and float(time_to_curve) >= ICBM_VIS_MIN_TTC_S
  except (TypeError, ValueError):
    return False


def icbm_curve_target(v_ego, v_set, map_v, map_dist, ceiling, scale_fn,
                      vis_v=0.0, vis_dist=float('inf'),
                      map_scale=1.0, firm_decel=0.0,
                      far_v=0.0, far_dist=float('inf'),
                      track=False, eff_fn=None, late_drop=0.0, late_apex_max=float('inf'), late_hold=None):
  """Pure ICBM brain step (unit-tested). Returns (target_ms or None, new_ceiling or None, src or None)
  where src is "map" / "vis" / "far". Considers a MAP candidate (pfeiferj target, tiered-scaled like
  VTSC/MTSC), a VISION candidate (from icbm_vision_apex), and descentcurve2pnw's FAR-MAP candidate
  (full-horizon scan, already effective/scaled — from icbm_far_map_candidate) and returns the BINDING
  one with the LOWEST target (most slowing). Same DEC-ONLY, reduce-only, ceiling-latch semantics as
  before — with the descentcurve defaults (map_scale=1.0, firm_decel=0.0, no far candidate) this is
  byte-equivalent to the original.

  descentcurve2pnw knobs (all neutral by default, Lightning-supplied via PnwVehicle):
    map_scale  <= 1.0 discount on the map candidate's suggested speed (OSM speeds too generous for
               the Lightning's weak EPS) — applied BEFORE the reduce-only/binding tests;
    firm_decel assumed approach decel for very LARGE drops (icbm_approach_decel ramp; stock ACC does
               the actual braking — this only shapes the tap-start envelope).

  icbmtrack2pnw: track=True additionally lets MAP/FAR candidates START via the tracking window
  (_icbm_track_apex — set walks down early, e.g. while lead-bound) instead of only the v_ego decel
  envelope. VISION candidates are never tracked. track=False (default) is byte-identical to before.

  icbmlatestart2pnw: late_drop (m/s, default 0 = byte-identical to before) > 0 withholds the tracking-window start from
  every MAP/FAR candidate whose drop (ref - effective apex) is >= late_drop: such a candidate may start only through the
  v_ego decel envelope. The caller passes it on a START tick only -- a running cap episode keeps the tracking window.
  late_hold: None, or on a RUNNING late-started cap the distance (m) from the truck to the spot of the candidate that STARTED the cap.
  A covered candidate (same drop / apex test) within ICBM_LATE_HOLD_TOL_M of that spot stays bound for as long as it is ahead --
  the 350 m tracking cap and the (shrinking, if the truck slows faster than 0.8) v_ego envelope must not un-bind a cap that our own
  faster slowing helped along. Any OTHER candidate (the next node down the road) gets the normal start logic.
  late_apex_max (m/s): the rule applies only to candidates whose effective apex is at or below this (the Lightning's low_v:
  tight nodes and roundabouts, where the curve penalty is ~1 mph; a faster apex is lowered further by the penalties AFTER
  this envelope was sized, so it keeps the tracking start).

  ceiling = the driver's own set speed latched when a cap first engages (None when uncapped); while
  capped, v_set follows the button-lowered stock set, so the latched ceiling is the only memory of
  what to restore to. Reduce-only: target is never above the ceiling.

  curveshape2pnw: eff_fn(map_v, map_dist), when given, prices the MAP candidate instead of scale_fn * map_v *
  map_scale (the far candidate arrives already priced). None (the default) is the exact old expression."""
  if v_set <= 0:
    return None, None, None                # no valid set speed -> hands off
  ref = ceiling if ceiling is not None else v_set
  best_apex, best_src = None, None
  # MAP candidate — same tiered scaling as VTSC/MTSC, plus the Lightning map-speed discount.
  # Deliberately KEEPS the base comfort-decel envelope (NOT the drop-scaled firm decel): a firmer
  # assumed decel SHRINKS the envelope, i.e. starts taps LATER — inside the near window that would
  # be an under-brake regression vs pre-descentcurve behavior (Gemini review catch 2026-07-11).
  # The firm decel applies only to the FAR candidate below, where pre-diff there was NO braking at
  # all, so it can only ever ADD slowing.
  if map_v and map_v > 0 and map_dist != float('inf'):
    eff = scale_fn(map_v) * map_v * map_scale if eff_fn is None else eff_fn(map_v, map_dist)
    a = _icbm_binding_apex(v_ego, ref, eff, map_dist)
    cov = late_drop > 0 and ref - eff >= late_drop and eff <= late_apex_max
    if a is None and track and late_hold is not None and cov and eff is not None and abs(map_dist - late_hold) <= ICBM_LATE_HOLD_TOL_M:
      a = max(eff, 0.0)
    elif a is None and track and not cov:
      # icbmtrack2pnw: continuous set-tracking — a binding-RATED map curve within the tracking
      # window starts the walk-down even before the v_ego decel envelope binds (lead-bound case).
      a = _icbm_track_apex(v_ego, ref, eff, map_dist)
    if a is not None:
      best_apex, best_src = a, "map"
  # VISION candidate — already a safe speed (icbm_vision_apex). Lowest binding target wins (most slowing).
  if vis_v and vis_v > 0 and vis_dist != float('inf'):
    a = _icbm_binding_apex(v_ego, ref, vis_v, vis_dist)
    if a is not None and (best_apex is None or a < best_apex):
      best_apex, best_src = a, "vis"
  # FAR-MAP candidate — full-horizon scan (already effective: tiered scale + map_scale applied inside
  # icbm_far_map_candidate). Same binding envelope; catches curves beyond the 10 s window at speed.
  if far_v and far_v > 0 and far_dist != float('inf'):
    a = _icbm_binding_apex(v_ego, ref, far_v, far_dist, icbm_approach_decel(v_ego, far_v, firm_decel))
    cov = late_drop > 0 and ref - far_v >= late_drop and far_v <= late_apex_max
    if a is None and track and late_hold is not None and cov and abs(far_dist - late_hold) <= ICBM_LATE_HOLD_TOL_M:
      a = max(far_v, 0.0)
    elif a is None and track and not cov:
      a = _icbm_track_apex(v_ego, ref, far_v, far_dist)   # icbmtrack2pnw (far_v already effective)
    if a is not None and (best_apex is None or a < best_apex):
      best_apex, best_src = a, "far"
  if best_apex is not None:
    new_ceiling = ceiling if ceiling is not None else v_set
    return best_apex, new_ceiling, best_src
  # curve cleared (or none): go silent and unlatch immediately. Caps remain DEC-ONLY
  # (Gemini-hardened 2026-07-11); icbmrestore2pnw layers the GUARDED restore as a separate
  # episode phase in IcbmEpisode below — this function itself never commands an increase.
  return None, None, None


def icbm_late_start_gate(starting, lead_age_s, v_ego, ref):
  """icbmlatestart2pnw: may THIS tick's new slowdown be forced to start late (envelope only, no tracking window)?
  Returns (ok, why_not): why_not is None when ok, else "running" (an episode already caps -- keeps the window, which is
  what stops a faster-decelerating truck from un-binding its own cap), "lead" (a lead was seen within
  ICBM_LATE_LEAD_WAIT_S) or "bound" (v_ego more than 1.5 mph under the ceiling: lead/traffic-bound). lead_age_s None =
  never seen. Unreadable inputs -> not ok ("bound"): never late on a guess. Pure."""
  try:
    if not starting:
      return False, "running"
    if lead_age_s is not None and float(lead_age_s) < ICBM_LATE_LEAD_WAIT_S:
      return False, "lead"
    if not float(v_ego) >= float(ref) - ICBM_LATE_BOUND_MS:
      return False, "bound"
    return True, None
  except (TypeError, ValueError):
    return False, "bound"


def _icbm_tick_params(ctl, veh):
  """icbmlatestart2pnw: (firm_decel, late_drop, late_apex_max, late_hold) for THIS tick, as _icbm_step set them, so every icbm_curve_target /
  icbm_far_map_candidate call of the tick (step, passed-point gate, shape stage, curve DB) decides on the same
  inputs. Falls back to today's values (veh.icbm_firm_decel, 0.0) where _icbm_step has not set them (bare test stubs)."""
  firm = getattr(ctl, "_icbm_firm_t", None)
  vmax = getattr(ctl, "_icbm_late_vmax_t", None)
  return ((veh.icbm_firm_decel if firm is None else firm), (getattr(ctl, "_icbm_late_t", None) or 0.0),
          float("inf") if vmax is None else vmax, getattr(ctl, "_icbm_late_hold_t", None))


# ---------------------------------------------------------------------------
# icbmrestore2pnw — guarded restore episode (driver-requested 2026-07-12)
# ---------------------------------------------------------------------------
ICBM_RESTORE_WINDOW_S = 45.0            # restore may run at most this long after the curve clears
ICBM_EXEC_STEP_MS = 1.0 * 0.44704       # one executor tap = 1 mph (mirror of ford icbm_pnw.STEP_MS)
ICBM_RESTORE_DONE_TOL = 0.6 * ICBM_EXEC_STEP_MS   # within this of the ceiling = restored (matches DEADBAND)
ICBM_DRIVER_LOWER_TOL = 1.7 * ICBM_EXEC_STEP_MS   # stock set below our lowest commanded target by more
                                                  # than this = the DRIVER lowered it -> never restore.
                                                  # icbmmapfirst2pnw: WIDENED 0.6 -> 1.7 steps on field
                                                  # forensics (2026-07-12 18:08:26Z, Snoqualmie->Ellensburg):
                                                  # the truck REPORTS the set speed with ~1 s of lag, so
                                                  # while chasing a falling vision target the executor lands
                                                  # one EXTRA tap after the reported set already met the
                                                  # target (min_target 77.3 mph, own floor 76.0 = 1.3 steps
                                                  # below). The old 0.6 tol misread our OWN late tap as a
                                                  # driver SET- and silently killed the restore — the
                                                  # driver's "no re-acceleration on a straight" complaint
                                                  # (stuck at 76 vs ceiling 85 for 33 s, manual gas+SET+).
                                                  # Worst legit self-overshoot = executor DEADBAND (0.6
                                                  # steps) + ONE report-latency tap (1.0) = 1.6 steps; 1.7
                                                  # covers it with margin. Residual (documented, mirrors
                                                  # RestoreGuard's SET+ residual): ONE driver SET- tap
                                                  # landing inside that band is indistinguishable from our
                                                  # own latency tap and now restores — still bounded by the
                                                  # driver's OWN ceiling, and every abort guard (incl. any
                                                  # set decrease DURING the restore) stays live. Two taps
                                                  # (>= 2 steps) still abort.
ICBM_TAP_PERIOD_S = 0.4                 # executor completes at most one tap per this (PRESS+GAP frames)
ICBM_RESTORE_DELAY_S = 3.0              # the curve must stay CLEAR this long before restore begins —
                                        # flicker-proofing: a 1-tick detection dropout must not start
                                        # pressing SET+ and then re-latch a lower ceiling when the
                                        # curve re-binds (S-curve gaps keep the ORIGINAL ceiling)

# --- icbmmapfirst2pnw (driver-directed rework, drive 2026-07-12 Snoqualmie->Ellensburg) -------------
# Field verdict: vision initiated 60/72 dec ticks (map 9, far 3), slowed too much and INSIDE curves,
# and the map's 500 m anticipatory horizon was under-used. New start policy (mirrors the VTSC
# sharpcurve2pnw shape): MAP-FIRST — with live map coverage over a stretch, the map verdict
# (including "no slowdown needed") is authoritative for STARTING slow-down episodes; vision may only
# INITIATE where the map is blind (beyond its coverage reach, or mapd down — the reach is computed
# from the CURRENT gps distance to the published path points, so a stale path left behind decays out
# of coverage and vision automatically takes back over) AND while there is still time to act. No new
# episode may START while the vehicle is already lateral-loaded in a curve — hold the current set. A
# RUNNING episode is untouched by all of this (it may continue steering the set, any source).
ICBM_VIS_MIN_TTC_S = 2.75        # s; vision may only START an episode with >= this much time to the
                                 #    curve (driver spec: 2.5-3.0 s) — never begin taps at/inside it
ICBM_IN_CURVE_LAT = C.CURVE_LAT_ACCEL_EXIT   # m/s^2 (1.3); measured-now |lat accel| above the CES
                                             #    curve-exit hysteresis = still loaded in a curve
ICBM_APEX_PASS_TTA_S = 1.0       # s; the binding candidate cleared within MARGIN + v*this of us =>
                                 #    we PASSED it (apex behind) — not a detection dropout
ICBM_RESTORE_DELAY_FAST_S = 1.0  # s; early-restore debounce when the curve is provably behind us
                                 #    (drive-out promptly instead of the full 3 s silent hold)
ICBM_HOLD_MAX_S = 10.0           # s; still lateral-loaded this long after the cap cleared with no
                                 #    re-bind -> give up the restore silently (no stale ceiling latch)
ICBM_LATE_TAP_GRACE_S = 1.5      # s after going silent in which the executor's final in-flight tap
                                 #    may still land on the reported set (~1 s report lag + margin)
ICBM_LATE_TAP_TOL = 1.6 * ICBM_EXEC_STEP_MS  # one full late tap + the executor deadband

# --- restorehold2pnw (owner's top safety item; drive 2026-09-21 21:21 PT, I-5 S, Tumwater S-bend) -------------------
# The restore out of the S-bend's right half walked the set 64 -> 75 and the truck accelerated 64 -> 73 mph INTO the
# left half; openpilot's steering saturated (demand 3.47 vs its own 3.21 ceiling) before the driver took over. The
# restore's only curve guard was icbm_in_curve -- "loaded NOW, or a vision curve < 2.75 s away" -- and the only
# look-ahead was a NEW cap, which must bind against the CURRENT (tapped-down) set, not against the speed the restore
# is heading to. mapd's 59.9 mph rating was inflated to 74.3 and rejected, so nothing bound. Yet at the restore's
# first tick the map polyline already measured the left curve (k 0.00256 at 393 m: 2.87 m/s^2 at 75 mph).
#
# The fix only WITHHOLDS acceleration (owner, 2026-09-23: "I do not want any more slowdowns"). Revised 2026-09-24 (owner:
# "I don't want to delay the speed restore if it's not necessary ... resuming speed as fast as possible"): while the
# curve ahead is too sharp for the restore's target speed, the restore still rises -- up to the curve's safe speed
# v_safe = sqrt(A / k) -- and holds only ABOVE it, never below the truck's CURRENT speed (max(set, vEgo)), so it can
# never be the reason the truck slows. It resumes toward the ceiling once the curve is clear. It never taps SET-, never
# lowers a target, and never changes whether or how a cap binds. Bounded by the existing ICBM_RESTORE_WINDOW_S.
ICBM_RESTORE_HOLD_CLEAR_S = ICBM_RESTORE_DELAY_FAST_S   # s the curve must stay clear before a held restore resumes
                                                        #    (the same 1 s "curve provably behind" debounce)
# F1 (Fable 2026-09-24): a hold that begins MID-climb goes silent while SET+ taps are still in flight -- the truck reports
# its set ~1.25 s late -- so up to this many of OUR taps land after the at-cap snapshot. Absorbed for
# ICBM_LATE_TAP_GRACE_S, then the snapshot is re-anchored once (the cap phase's late-tap pattern); without it the
# driver-SET+ guard read our own taps as the driver's and killed the restore above the latch (reproduced at +7.75 s).
ICBM_HOLD_LATE_TAPS = math.ceil(ICBM_LATE_TAP_GRACE_S / ICBM_TAP_PERIOD_S)   # 4


def icbm_restore_ahead_hold(v_target, k_poly, k_poly_n, k_poly_ahead, k_vis, a_poly, a_vis, a_safe) -> tuple:
  """restorehold2pnw: should a restore toward `v_target` (m/s) be held for the curve ahead, and up to what speed?

  Returns (hold, a_pred, src, v_safe).
    k_poly  the map polyline's horizon-max curvature (icbmK). Used only when measurable (k_poly_n > 0) and when
            that maximum lies AHEAD of the truck: the polyline includes nodes behind the car, and a curve just exited
            must not hold the restore that follows it. (A max that lies behind masks any smaller curve ahead; vision
            still covers that case.)
    k_vis   the model's tightest predicted curvature (vis_k_max; None = unavailable).
  TRIGGER, per source: the polyline holds when k_poly * v_target^2 >= a_poly, vision when k_vis * v_target^2 >= a_vis.
  The polyline gets the higher bar because it is the noisier witness (2026-09-24 calibration: 31 % of its fires at 2.8
  land on roads the truck measured below 2.0 m/s^2, vs 0 % of vision's at 2.5). A source whose bar is <= 0 is off.
  SAFE SPEED, only when held: v_safe = sqrt(a_safe / k) with k the TIGHTER usable curvature, whichever source fired --
  the speed the restore may still rise to. a_safe is the owner's curve target, deliberately NOT the trigger bar: a
  v_safe computed at the polyline's 2.8 bar gives back 74 of Tumwater's 75 mph, i.e. no hold at all. None when a_safe
  is unusable -> the caller holds at the current speed (the conservative fallback).
  a_pred = the larger of the two predicted loads at v_target; src = "poly"/"vis"/"poly+vis" (the source(s) that fired,
  or the one with the larger load when neither did). A missing, non-finite or non-positive input contributes nothing,
  which is the pre-restorehold behavior (no hold). When nothing can be evaluated the result is
  (False, None, reason, None), reason "off" (both bars <= 0), "badInput" (no valid target speed) or "noGeom" (neither
  curvature usable), so telemetry can tell "clear" from "could not look". Pure; never raises."""
  def _num(x):
    if x is None or isinstance(x, bool):
      return None
    try:
      x = float(x)
    except (TypeError, ValueError):
      return None
    return x if math.isfinite(x) else None
  a_poly, a_vis, a_safe, v = _num(a_poly), _num(a_vis), _num(a_safe), _num(v_target)
  poly_on, vis_on = a_poly is not None and a_poly > 0.0, a_vis is not None and a_vis > 0.0
  if not (poly_on or vis_on):
    return False, None, "off", None
  if v is None or v <= 0.0:
    return False, None, "badInput", None
  kp, kn, kv = _num(k_poly), _num(k_poly_n), _num(k_vis)
  kp = kp if (poly_on and kp is not None and kp > 0.0 and kn is not None and kn > 0 and k_poly_ahead is True) else None
  kv = kv if (vis_on and kv is not None and kv > 0.0) else None
  if kp is None and kv is None:
    return False, None, "noGeom", None
  ap = kp * v * v if kp is not None else None
  av = kv * v * v if kv is not None else None
  fired = [n for n, a, bar in (("poly", ap, a_poly), ("vis", av, a_vis)) if a is not None and a >= bar]
  a_pred = max(a for a in (ap, av) if a is not None)
  if not fired:
    return False, a_pred, ("poly" if ap is not None and (av is None or ap >= av) else "vis"), None
  k = max(x for x in (kp, kv) if x is not None)
  v_safe = math.sqrt(a_safe / k) if a_safe is not None and a_safe > 0.0 else None
  return True, a_pred, "+".join(fired), v_safe

# --- icbmtrack2pnw (driver-approved follow-up; field event 2026-07-12 19:58:31-59Z) -----------------
# Continuous curve-profile SET-TRACKING for MAP candidates. Driver design, verbatim intent: "adjust
# the target even when I'm behind a slow car; if I'm slower anyway it has no impact; if I go faster
# it slows me; and it gives great debugging in traffic." The field event: following a lead at ~70
# with set 90, a rated map curve 300 m ahead; driver changed lanes, the lead vanished and the stock
# ACC accelerated 72->89 INTO the curve — by then the start was correctly in-curve-suppressed and
# the driver tapped down manually. With tracking, the set would already have been walked down to the
# curve apex while still lead-bound, so losing the lead could only accelerate TO THE APEX.
#   - MAP/FAR candidates: a binding-RATED curve (effective apex < ref - MIN_DROP) starts the cap
#     episode when within the TRACKING WINDOW even if the v_ego decel envelope does not bind yet
#     (drop the v_ego brake-distance precondition; the window is sized so the executor can walk the
#     set down at tap cadence before the curve, computed at the WORST-CASE travel speed = ref, i.e.
#     the speed the ACC would reach if the lead vanished — exactly the protection case).
#   - VISION candidates keep ALL existing stricter gates (short horizon; in-curve / too-late / map-
#     first suppression unchanged). Restore machinery and episode/ceiling semantics unchanged —
#     this only changes WHEN a map cap may start, not what it does. Cap phases have NO expiry (only
#     the RESTORE phase carries the 45 s window), so long lead-bound tracking episodes are safe by
#     construction; the executor governor/stale-stop cadence is episode-length-agnostic.
ICBM_TRACK_MARGIN_S = 4.0     # s of slack beyond the pure tap-walk time (publish latency + set-report lag)
ICBM_TRACK_MAX_M = 350.0      # m hard cap on the tracking window — bounds exit/route-divergence
                              #   tracking (mapd re-matches the path after a divergence and the
                              #   candidates are re-derived from CURRENT GPS every tick, so a wrong
                              #   walk-down self-heals: curve clears -> guarded restore to ceiling)
# 19:58:37Z ROOT CAUSE (the "missing bind"): ICBM map candidates used the raw tiered_map_scale, whose
# SWEEPER end (raw >= 29 m/s -> x1.8, calibrated for VTSC/MTSC where binding causes real braking)
# inflated the event's raw 64.9 mph curve to an effective 107 mph — "not binding vs set 90" was
# computed CORRECTLY on an absurd target, so no cap and no gate ever showed. For ICBM (reduce-only
# SET-walking, no braking below the walked set) cap the scale at the tiered ramp's TIGHT end
# (MAP_SCALE_MIN, 1.35): field-calibrated against BOTH 2026-07-12 legs — 19:58 curve raw 64.9 ->
# eff 80.6 mph (driver manually chose 80-82 there) => binds at set 90; morning sweepers raw 70.9 at
# set 85 -> eff 88 => still silent (the morning over-slow complaint stays fixed). VTSC/MTSC/CES
# classification keep the full tiered scale — this cap is ICBM-only.
#
# icbmcurve2pnw (2026-08-11, docs/ICBM-CURVE-LATE.md Root Cause A / "first cut"): the flat 1.35 cap
# above was itself too COARSE — it applied the SAME ~35% inflation to every map curve, tight or
# moderate, not just sweepers. Field replay of a 2026-08-10 drive found a genuine ~50 mph-rated curve
# (131 m out, 55 mph cruise) that the flat cap inflated to an effective ~62 mph (50 * 1.35 * 0.92
# Lightning map_scale discount = 1.242 net) — ABOVE the 55 mph cruise, so the reduce-only candidacy
# test (icbm_curve_target/_icbm_binding_apex: "eff >= ref - ICBM_MIN_DROP_MS -> reject") discarded the
# candidate outright, before distance/window logic ever ran. All 131 m of published map lead time went
# unused — not a late trigger, a non-trigger. Driver direction (2026-08-10 follow-up): the curve
# TARGET should approximate the real physics limit v = sqrt(a_lat_limit / kappa), not a padded number
# — no separate safety-margin term on top. The fix below restores a genuine TWO-POINT ramp (same
# tight->sweeper SHAPE as the shared tiered_map_scale, per ICBM-CURVE-LATE.md Sec 7.A/7.E) instead of
# a flat cap, but stays ICBM-ONLY — it does NOT modify vtsc_pnw.MAP_SCALE_MIN/MAP_SPEED_SCALE/
# tiered_map_scale, so VTSC/MTSC/Tesla are byte-unchanged by this function:
#   - raw <= ICBM_MAP_SCALE_LO_MPH (50 mph): ICBM_MAP_SCALE_MIN (1.10) — NEAR-RAW. A small, documented
#     correction for mapd/GPS curvature-estimate noise (within the doc's Option-1-recommended
#     1.05-1.1x range), not a padding margin. This is what lets a genuine moderate-cut curve (the
#     50 mph / 55 mph field event) qualify as a candidate AND be tracked/targeted close to its real
#     rating instead of being inflated past the driver's cruise speed.
#   - raw >= ICBM_MAP_SCALE_HI_MPH (60 mph): ICBM_MAP_EFF_SCALE_CAP, still == MAP_SCALE_MIN (1.35),
#     UNCHANGED from the flat cap this replaces. The breakpoint is deliberately kept BELOW both
#     2026-07-12 field-calibrated events so their outcomes stay byte-identical: 64.9 mph raw
#     (29.02 m/s) and 70.9 mph raw (31.7 m/s) both sit above 60 mph -> flat 1.35, exactly as before
#     (64.9 -> eff 80.6 mph, binds at set 90; 70.9 -> eff 88 mph, stays silent at set 85).
#   - linear between 50-60 mph raw.
# Net effect vs. the flat cap: tight/moderate curves (<=50 mph raw) now track close to raw (both
# candidacy AND the published target use this SAME eff value — there is no separate candidacy-only
# scale in this first cut, per ICBM-CURVE-LATE.md Sec 7.A Option 1's "smallest diff, easiest to
# review" recommendation); both field-calibrated sweeper/binding events are unchanged; nothing at or
# above 60 mph raw changes at all. CONSERVATIVE FIRST CUT — pending on-road validation against the new
# steerlimit-log2pnw telemetry (docs/STEERING-LIMITS.md); iterate the two MPH breakpoints and
# ICBM_MAP_SCALE_MIN from there, not by guessing further from a desk analysis.
ICBM_MAP_EFF_SCALE_CAP = MAP_SCALE_MIN            # 1.35 — UNCHANGED, still the sweeper-end ceiling
ICBM_MAP_SCALE_MIN = 1.10                         # near-raw floor for tight/moderate curves (<= LO)
ICBM_MAP_SCALE_LO_MPH = 50.0 * CV.MPH_TO_MS       # ~22.35 m/s — ramp start (near-raw at/below this)
ICBM_MAP_SCALE_HI_MPH = 60.0 * CV.MPH_TO_MS       # ~26.82 m/s — ramp end (flat 1.35 at/above this;
                                                   #   below both 64.9/70.9 mph field-calibrated events)


def icbm_map_eff_scale(tv_raw: float) -> float:
  """icbmtrack2pnw + icbmcurve2pnw: the ICBM-only effective scale for a RAW map target speed (m/s).
  NOT the shared vtsc_pnw.tiered_map_scale (VTSC/MTSC/Tesla are untouched by this function) — a
  two-point linear ramp from ICBM_MAP_SCALE_MIN (near-raw, tight/moderate curves) up to
  ICBM_MAP_EFF_SCALE_CAP (1.35, unchanged sweeper-end cap) between ICBM_MAP_SCALE_LO_MPH and
  ICBM_MAP_SCALE_HI_MPH. See the icbmcurve2pnw root-cause note above. Pure."""
  if tv_raw <= ICBM_MAP_SCALE_LO_MPH:
    return ICBM_MAP_SCALE_MIN
  if tv_raw >= ICBM_MAP_SCALE_HI_MPH:
    return ICBM_MAP_EFF_SCALE_CAP
  frac = (tv_raw - ICBM_MAP_SCALE_LO_MPH) / (ICBM_MAP_SCALE_HI_MPH - ICBM_MAP_SCALE_LO_MPH)
  return ICBM_MAP_SCALE_MIN + (ICBM_MAP_EFF_SCALE_CAP - ICBM_MAP_SCALE_MIN) * frac


def icbm_track_window_m(v_ego, ref, apex_eff) -> float:
  """icbmtrack2pnw: how far ahead a binding-RATED map curve may START the set walk-down. Sized from
  what the executor physically needs: one tap per ICBM_TAP_PERIOD_S walks the set (ref - apex_eff)
  down in steps, plus margin — converted to distance at the WORST-CASE travel speed max(ref, v_ego)
  (after a lead vanishes the ACC accelerates toward ref). Capped at ICBM_TRACK_MAX_M. The window
  self-scales: small set-to-apex drops or low set speeds give short windows (no premature city
  tracking); big highway drops use the full cap. Pure; never negative."""
  try:
    steps = max((float(ref) - float(apex_eff)) / ICBM_EXEC_STEP_MS, 0.0)
    t = steps * ICBM_TAP_PERIOD_S + ICBM_TRACK_MARGIN_S
    return min(max(float(ref), float(v_ego), 0.0) * t, ICBM_TRACK_MAX_M)
  except (TypeError, ValueError):
    return 0.0


def _icbm_track_apex(v_ego, ref, eff, dist):
  """icbmtrack2pnw: TRACKING qualification for a MAP candidate that the v_ego decel envelope does
  not (yet) bind: reduce-only rated (eff meaningfully below ref) AND within the tracking window ->
  the apex speed to walk the set toward. Else None. Same reduce-only/apex semantics as
  _icbm_binding_apex — only the start precondition differs. Pure."""
  if eff is None or dist == float('inf') or eff >= ref - ICBM_MIN_DROP_MS:
    return None
  if dist <= icbm_track_window_m(v_ego, ref, eff):
    return max(eff, 0.0)
  return None


# --- curvelead2pnw (driver request #5, drives/2026-09-12/central-oregon-weekend/DRIVE_REPORT.md) -----
# A. LEAD-PACED RELAXATION. "If there's a lead car that takes a curve at a certain speed, why don't you
#    just follow that instead of making up your own mind." Stock ACC already follows the lead; what ICBM
#    must stop doing is tapping the SET below the lead's speed. So ICBM's cap may rise toward the lead's
#    speed -- never above what the truck can take on the TIGHTER of map geometry and vision, never above
#    the driver's set -- and falls back to ICBM's own target the tick the lead is not tracked.
#
#    The safety argument is NOT "the lead is not suicidal". It is: the relaxed set is min(lead speed,
#    truck bound), so if the lead vanishes mid-curve the stock ACC resumes at about the lead's last speed,
#    and that speed was already checked against this truck's bound on measured curvature.
#
#    THE CASE THE GATES EXIST FOR -- Sun 2026-09-13 13:57:00-09 PT, stock ACC on: a lead tracked for 24+ s
#    toward an R~36 m ramp ICBM had correctly rated 18-24 mph; the polyline read that ramp as R 1-10 km
#    (point-match 56-125 m off mapd's point) and the model still predicted a straight road at 165 m; the
#    lead vanished at 13:57:09 as the ramp began. Replay (drives/.../curvelead_replay.py): each of the
#    three gates ICBM_LEAD_MIN_OWN_MS, ICBM_KAT_GAP_MAX_M and ICBM_VIS_TRUST_S refuses it ON ITS OWN;
#    with all three removed, lead pacing raises 13:57:00/01/03 to 39/36/34 mph, which the truck measured at
#    5.7-6.5 m/s^2 on that ramp. With them, 0 of the 14 raised ticks exceed 3.0 m/s^2.
#
# B. MAP-CLAIM SANITY. TELEMETRY ONLY -- see icbm_map_sanity / icbm_path_behind for why neither is wired.
ICBM_LEAD_CONT_S = 3.0      # s of UNINTERRUPTED tracking before a lead may pace ICBM. Weekend corpus:
                            #   57 of 118 lead runs lasted <= 2 s (flicker / brief acquisitions) but they
                            #   hold only 72 of 2,586 lead ticks (2.8%) -- 3 s drops half the runs for <3%
                            #   of real tracking time.
ICBM_LEAD_MAX_GAP_S = 1.0   # s between brain ticks (~0.25 s nominal) beyond which nobody was watching
ICBM_LEAD_JUMP_M = 8.0      # m of dRel change per brain tick that the lead's own relative speed cannot
                            #   explain = a different car (cut-in, or re-acquisition after a loss in a curve).
                            #   PnwVehicle's tight-follow gate calls a raw 8 m dRel step at the planner rate
                            #   a different car; this one is prediction-compensated over the ~0.25 s tick.
ICBM_LEAD_MIN_OWN_MS = 25.0 * CV.MPH_TO_MS   # never relax a curve ICBM itself rates below 25 mph. Tight,
                            #   slow curves are where the lead gets lost (tracked through 1 of 4 close-lead
                            #   tight curves in the weekend corpus) and where a raised set cannot be walked
                            #   back down in time (13:57, above).
ICBM_KAT_GAP_MAX_M = 30.0   # map geometry counts as MEASURED at the candidate only if the nearest
                            #   spacing-gated triplet sits within this of mapd's point (13:57: 56-125 m).
ICBM_VIS_TRUST_S = 8.0      # s of model horizon inside which vision counts as having MEASURED the curve --
                            #   the horizon VTSC already trusts the model path to (vtsc_constants
                            #   LOOKAHEAD_MAX_S), kept as its own constant so a VTSC retune cannot move an
                            #   ICBM safety gate. Model reach alone is not enough: at 13:57:00 it reached
                            #   166 m, covered the 165 m candidate (10 s out), and predicted a straight road.
ICBM_VIS_VX_MIN = 1.0       # m/s floor under the model's planned speed in |yaw rate| / speed
ICBM_LEAD_LOG_S = 5.0       # rule-2: throttle refusal-reason logs; engage/disengage edges always log
ICBM_SANE_DROP_MS = 10.0 * CV.MPH_TO_MS   # B: "a large map-driven drop"
ICBM_SANE_RATIO = 1.5       # B: geometry+vision allow >= 1.5x ICBM's speed = "much gentler"
ICBM_PATH_MAX_PERP_M = 40.0  # B-behind: farther than this from mapd's path -> the path is not our road
ICBM_PATH_AMBIG_M = 10.0     # B-behind: segments within this of the nearest are equally plausible positions
ICBM_PATH_BEHIND_TOL_M = 15.0  # B-behind: a point counts as behind only this far back along the path
ICBM_PATH_MATCH_TOL_M = 0.5    # B-behind: candidate distances are the same haversine on the same points
_ICBM_PATH_MAX_POINTS = 256    # B-behind: bound the scan; the polyline is untrusted input (as in vtsc_pnw)


def _round_or_none(x, nd):
  """Telemetry: round a number, pass None/garbage through as None (never raises)."""
  try:
    return None if x is None else round(float(x), nd)
  except (TypeError, ValueError):
    return None


class IcbmLeadTrack:
  """curvelead2pnw: is ONE lead car being tracked without interruption? Fed once per ICBM brain tick.
  The clock restarts on: no lead; a gap between ticks longer than ICBM_LEAD_MAX_GAP_S (ICBM was silent,
  so nobody was watching); or a dRel jump the lead's own relative speed cannot explain (a different car).
  Pure; never raises."""

  def __init__(self):
    self._t0 = None
    self._prev = None

  def reset(self) -> None:
    self._t0 = None
    self._prev = None

  def update(self, now, has_lead, d_rel, v_lead, v_ego) -> tuple:
    """Returns (seconds tracked continuously, why): why is "ok", or the reason the clock just restarted
    ("noLead" / "gap" / "jump")."""
    try:
      now, d, vl, ve = float(now), float(d_rel), float(v_lead), float(v_ego)
    except (TypeError, ValueError):
      self.reset()
      return 0.0, "noLead"
    if not has_lead or not all(math.isfinite(x) for x in (now, d, vl, ve)) or d <= 0.0:
      self.reset()
      return 0.0, "noLead"
    why = "ok"
    if self._prev is not None:
      t_p, d_p, vl_p, ve_p = self._prev
      dt = now - t_p
      if dt <= 0.0 or dt > ICBM_LEAD_MAX_GAP_S:
        self._t0, why = None, "gap"
      elif abs(d - (d_p + (vl_p - ve_p) * dt)) > ICBM_LEAD_JUMP_M:
        self._t0, why = None, "jump"
    if self._t0 is None:
      self._t0 = now
    self._prev = (now, d, vl, ve)
    return now - self._t0, why


def icbm_vision_curvature(orientation_rate_z, velocity_x, position_x):
  """curvelead2pnw: the TIGHTEST curvature the driving model predicts anywhere on its horizon, and how far
  that horizon reaches. curvature_i = |yaw rate_i| / planned speed_i, the per-point measure
  vtsc_pnw.curvatures_from_model uses -- NOT predicted lateral accel / v_ego^2: the model slows for the
  curve it sees, so dividing by the CURRENT speed under-reads exactly the curves that matter.
  Returns (k 1/m, reach m), or (None, 0.0) when unusable. None means NO relaxation, never "straight".
  Pure; never raises."""
  try:
    n = min(len(orientation_rate_z), len(velocity_x), len(position_x))
    if n < 2:
      return None, 0.0
    k = 0.0
    for i in range(n):
      z, v = float(orientation_rate_z[i]), float(velocity_x[i])
      if not (math.isfinite(z) and math.isfinite(v)):
        return None, 0.0
      k = max(k, abs(z) / max(v, ICBM_VIS_VX_MIN))
    reach = float(position_x[n - 1])
    if not math.isfinite(reach) or reach <= 0.0:
      return None, 0.0
    return k, reach
  except (TypeError, ValueError):
    return None, 0.0


def icbm_lead_pace(own, ref, v_ego, src, cand_dist, lead_v, lead_cont_s, lead_why,
                   k_max, k_max_n, k_at, k_at_n, k_at_gap, vis_k, vis_reach, a_lat, rain_ms=0.0):
  """curvelead2pnw (A): the cap ICBM may raise its own curve target `own` to because a tracked lead is
  taking the curve. Returns (target or None, why, k_tight). target is always > own and <= ref; None keeps
  ICBM's own target. why names the gate that decided ("ok" when relaxed).

    pace = min(lead speed, sqrt(a_lat / k_tight) - rain, ref)
    k_tight = max(map polyline horizon max, point-matched map curvature, vision curvature)

  Every input that is missing, unmeasurable or implausible REFUSES (None) -- the conservative direction
  is ICBM's own target. Gates, in order: a_lat > 0 (capability) / lead tracked >= ICBM_LEAD_CONT_S /
  own >= ICBM_LEAD_MIN_OWN_MS / polyline measurable / map candidates point-matched within
  ICBM_KAT_GAP_MAX_M / vision present and the candidate inside ICBM_VIS_TRUST_S of model horizon / the
  pace actually above own. Pure; never raises."""
  if own is None:
    return None, "noTarget", None
  # No `x or 0.0` defaults anywhere below: a missing curvature is not a straight road and a missing gap is not
  # a perfect match. Each missing input refuses under its own name (the first version read k_max=None as 0).
  try:
    own, ref, v_ego, a_lat = float(own), float(ref), float(v_ego), float(a_lat)
    lead_v, lead_cont_s, cand_dist, rain_ms = float(lead_v), float(lead_cont_s), float(cand_dist), float(rain_ms)
  except (TypeError, ValueError):
    return None, "badInput", None
  if not all(math.isfinite(x) for x in (own, ref, v_ego, a_lat, lead_v, lead_cont_s, cand_dist, rain_ms)):
    return None, "badInput", None
  if not (a_lat > 0.0):
    return None, "off", None
  if lead_cont_s < ICBM_LEAD_CONT_S:
    return None, (lead_why if lead_why in ("noLead", "gap", "jump") else "cont"), None
  if own < ICBM_LEAD_MIN_OWN_MS:
    return None, "tight", None
  try:
    k_map, k_max_n = float(k_max), int(k_max_n)
  except (TypeError, ValueError):
    return None, "noGeom", None
  if k_max_n <= 0 or not math.isfinite(k_map):
    return None, "noGeom", None
  if src in ("map", "far"):
    try:
      k_at, k_at_n, k_at_gap = float(k_at), int(k_at_n), float(k_at_gap)
    except (TypeError, ValueError):
      return None, "gap", None
    if k_at_n <= 0 or not (k_at_gap <= ICBM_KAT_GAP_MAX_M) or not math.isfinite(k_at):
      return None, "gap", None
    k_map = max(k_map, k_at)
  try:
    vis_k, vis_reach = float(vis_k), float(vis_reach)
  except (TypeError, ValueError):
    return None, "noVis", None
  if not (math.isfinite(vis_k) and math.isfinite(vis_reach)):
    return None, "noVis", None
  if cand_dist > min(vis_reach, v_ego * ICBM_VIS_TRUST_S):
    return None, "visReach", None
  k_tight = max(k_map, vis_k)                    # the TIGHTER reading -- never the looser
  v_bound = math.sqrt(a_lat / k_tight) if k_tight > 1e-9 else float("inf")
  pace = min(lead_v, v_bound - rain_ms, ref)
  if not (pace > own + 1e-3):
    return None, "slower", k_tight
  return pace, "ok", k_tight


def icbm_map_sanity(own, ref, v_ego, src, cand_dist, k_at, k_at_n, k_at_gap, vis_k, vis_reach, a_lat):
  """curvelead2pnw (B) -- TELEMETRY ONLY; nothing publishes this. The requested rule: stop mapd's velocity
  alone from driving a LARGE drop when mapd's own point-matched geometry AND vision both say the curve is
  much gentler. Returns (the target it would publish or None, why).

  WHY IT IS NOT WIRED (drives/2026-09-12/central-oregon-weekend/curvelead_replay.py: every map/far ICBM tick
  of the weekend, the raised target judged against the curvature the truck itself measured when it got
  there): the rule raises 86 ticks. On seven the truck measured more than 3.0 m/s^2 at the raised speed on
  real curves -- Sat 15:00:15-16 (29 -> 56/50 mph, 4.1/4.0), 15:01:06 (26 -> 59, 4.4), 15:01:31-32 (39 -> 59,
  3.4/4.5), 15:04:13-14 (37 -> 59, 5.2/5.3) -- plus three at Sat 14:51:44-46 that are a low-speed turn
  artifact of the method. Adding the polyline horizon maximum to the tighter-of still leaves Sat 15:00:15-16,
  where point-matched geometry, horizon max and vision ALL under-read the same curve ~1.6x. And the two
  cases the rule was required never to suppress are not defended by it: 12:43:54 reads gentle on both
  inputs and is spared only because mapd's point sat beyond the vision-trust horizon; 2026-09-08 19:37:47
  predates the point-matched telemetry, so there is nothing to evaluate. (Both carry the behind-the-truck
  signature of icbm_path_behind, i.e. they may not be curves ahead at all -- unproven.)
  Geometry + vision is not a safe veto on this truck. Pure; never raises."""
  if own is None or src not in ("map", "far"):
    return None, None
  try:
    own, ref, v_ego, a_lat, cand_dist = float(own), float(ref), float(v_ego), float(a_lat), float(cand_dist)
  except (TypeError, ValueError):
    return None, "badInput"
  if not all(math.isfinite(x) for x in (own, ref, v_ego, a_lat, cand_dist)):
    return None, "badInput"
  if not (a_lat > 0.0):
    return None, "off"
  if ref - own < ICBM_SANE_DROP_MS:
    return None, "small"
  try:
    k_at, k_at_n, k_at_gap = float(k_at), int(k_at_n), float(k_at_gap)
  except (TypeError, ValueError):
    return None, "gap"
  if k_at_n <= 0 or not (k_at_gap <= ICBM_KAT_GAP_MAX_M) or not math.isfinite(k_at):
    return None, "gap"
  try:
    vis_k, vis_reach = float(vis_k), float(vis_reach)
  except (TypeError, ValueError):
    return None, "noVis"
  if not (math.isfinite(vis_k) and math.isfinite(vis_reach)):
    return None, "noVis"
  if cand_dist > min(vis_reach, v_ego * ICBM_VIS_TRUST_S):
    return None, "visReach"
  k = max(k_at, vis_k)
  v_geo = math.sqrt(a_lat / k) if k > 1e-9 else float("inf")
  if v_geo < ICBM_SANE_RATIO * own:
    return None, "consistent"
  return min(ref, v_geo), "gentler"


# icbmvisraise2pnw (drive 2026-10-21 PT, I-5 northbound Portland, posted 50): mapd's curve speed (43-45 mph) capped the stock
# set while the camera measured k 0.0047-0.0051 1/m (~50 mph at 2.5 m/s^2); the truck held 42-43 in a 50 for the whole stretch.
# Owner rule (feedback-repeat-roads-first): the mapd rating is not a hard ceiling, confident vision may override it.
ICBM_VIS_RAISE_GAIN_MS = 5.0 * CV.MPH_TO_MS   # vision must beat mapd's target by MORE than this (design 2026-10-21) to raise
ICBM_VIS_RAISE_CONFIRM_S = 1.0                # s the raise must read stable before the first SET+ (design 2026-10-21)
ICBM_VIS_RAISE_K_RISE = 0.10                  # vis_k this fraction above the lowest k of the window = the curve tightens: drop.
                                              #   Not measured -- a guess at the model's tick-to-tick noise on vis_k_max.


def icbm_vis_raise(capping, src, own, cand_dist, v_ego, vis_k, vis_reach, a_lat, k_ref, limit, pen_fn, unseen_fn):
  """icbmvisraise2pnw: the speed (m/s) vision says a RUNNING map/far ICBM cap may be lifted to, or None. Returns (v_vis, why);
  why is "ok" when v_vis is returned, else the gate that refused (icbmVisRaise):
    off      a_lat <= 0: the car has no capability (Tesla: icbm_restore_hold_lat_accel 0)
    noCap    no running cap (a new episode is never raised by vision)
    notMap   the cap is not mapd's own number (vision / DB / gpsHold / no target)
    lowConf  no usable vision curvature or horizon (model hiccup: vis_k None, reach 0)
    noReach  mapd's apex is beyond what vision has MEASURED: min(model reach, v_ego * ICBM_VIS_TRUST_S) (13:57 lesson)
    kRise    vis_k rose more than ICBM_VIS_RAISE_K_RISE over the window's lowest: the curve is tightening
    noLimit  posted limit unknown (`limit` m/s <= 0)
    noCurve  vision's own curve speed is above the posted limit + 5 mph: the camera does not SEE the curve mapd rates (a
             straight reading). A phantom and a vision miss (2026-09-12 13:57) look the same here, so no raise.
    beyondReach  a mapd curve BEYOND the trust horizon (not only the winning apex) cannot be braked for from v_vis:
             unseen_fn(trust) (m/s, the decel envelope of the most-binding mapd point past `trust`) < v_vis (Gemini review)
    noGain   v_vis does not beat `own` by more than ICBM_VIS_RAISE_GAIN_MS (incl. vision sharper than the map)
  v_vis = pen_fn(sqrt(a_lat / vis_k)), vis_k = the tightest curvature on the model's horizon (vis_k_max, not the instant one);
  pen_fn = the vision candidate's own penalties (icbm_penalise: descent, left curve, rain; Gemini review). noCurve reads the
  raw speed. Every further bound (pre-cap set, posted limit + 5 mph, restore cap, 1 s confirm) is IcbmEpisode._db_raise's.
  Pure apart from the two callables (the caller catches what they raise).
  KNOWN RISK (icbm_map_sanity, 2026-09-12 weekend): vision under-read some real curves ~1.6x; the limit + 5 bound and the
  layer-2 lat-accel cap (lataccel2pnw) are the backstop, not this function."""
  try:
    a_lat = float(a_lat)
  except (TypeError, ValueError):
    return None, "off"
  if not (a_lat > 0.0):
    return None, "off"
  if not capping:
    return None, "noCap"
  if own is None or src not in ("map", "far"):
    return None, "notMap"
  try:
    own, v_ego, cand_dist = float(own), float(v_ego), float(cand_dist)
    vis_k, vis_reach, limit = float(vis_k), float(vis_reach), float(limit or 0.0)
  except (TypeError, ValueError):
    return None, "lowConf"
  if not (math.isfinite(vis_k) and math.isfinite(vis_reach) and vis_reach > 0.0 and vis_k >= 0.0):
    return None, "lowConf"
  trust = min(vis_reach, v_ego * ICBM_VIS_TRUST_S)
  if not (cand_dist <= trust):   # also refuses an inf / nan apex distance
    return None, "noReach"
  if k_ref is not None and vis_k > k_ref * (1.0 + ICBM_VIS_RAISE_K_RISE):
    return None, "kRise"
  v_raw = math.sqrt(a_lat / max(vis_k, 1e-9))
  if not (limit > 0.0):
    return None, "noLimit"
  if v_raw > limit + ICBM_DB_RAISE_OVER_MS:
    return None, "noCurve"
  v_vis = float(pen_fn(v_raw))
  if not (float(unseen_fn(trust)) >= v_vis):        # nan refuses too
    return None, "beyondReach"
  if not (v_vis > own + ICBM_VIS_RAISE_GAIN_MS):
    return None, "noGain"
  return v_vis, "ok"


def icbm_path_behind(points, cur_lat, cur_lon, cand_dist):
  """curvelead2pnw (B-behind) -- TELEMETRY ONLY. Is the map candidate at `cand_dist` BEHIND the truck along
  mapd's own path? True / False / None (cannot tell).

  WHY THIS EXISTS -- found while replaying B, and it may be the larger defect. mapd publishes its CURRENT
  WAY from the way's first node (pfeiferj/mapd extended_state.go setPath: every node of the current way,
  then the next ways), so points the truck has already passed stay in MapTargetVelocities, and every
  candidate distance here is an unsigned haversine. upcoming_curve and icbm_far_map_candidate can therefore
  keep offering a curve the truck has just driven. The signature is in the log: mapDist GROWING at v_ego
  while mapd's velocity stays put. Weekend corpus, map-sourced ICBM ticks: 428 receding vs 411 approaching;
  with stock ACC on, 34 receding vs 57 -- and three real tap-downs were for a curve already behind the truck (Sat 12:47:22-27 set 40 -> 28, Sun
  12:05:28-31 59 -> 52, Sun 13:55:51-52 64 -> 62). The report's 12:43:54 and 13:18:37 ramp targets, and
  the 2026-09-08 19:37:47 one, carry the same signature: mapDist rose 24 -> 135 m, 5 -> 44 m, 4 -> 22 m.

  Measured ALONG the path (projection onto the polyline, in the path's own order), not by bearing: a
  bearing test calls the far side of a loop ramp or hairpin "behind" when it is ahead. Ambiguity resolves
  toward AHEAD (the smallest plausible along-track position of the truck), and a point must sit
  ICBM_PATH_BEHIND_TOL_M back to count. Not wired: the corpus has no polylines to validate this on, so it
  ships beside mapDist, whose growth rate is the independent check. Pure. Bad points are skipped; anything
  else unexpected raises into _icbm_step's curvelead guard, which logs it and keeps ICBM's own target."""
  if not points or cur_lat is None or cur_lon is None:
    return None
  lat0, lon0, cd = float(cur_lat), float(cur_lon), float(cand_dist)
  if not all(math.isfinite(x) for x in (lat0, lon0, cd)):
    return None
  coslat = math.cos(math.radians(lat0))
  pts = []                                   # (x east m, y north m, haversine m), path order kept
  for p in points[:_ICBM_PATH_MAX_POINTS]:
    try:
      la, lo = float(p["latitude"]), float(p["longitude"])
    except (KeyError, TypeError, ValueError):
      continue
    if not (math.isfinite(la) and math.isfinite(lo)):
      continue
    pts.append(((lo - lon0) * 111320.0 * coslat, (la - lat0) * 111320.0, _haversine_m(lat0, lon0, la, lo)))
  if len(pts) < 2:
    return None
  along = [0.0]
  for i in range(1, len(pts)):
    along.append(along[-1] + math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]))
  proj = []                                  # (perpendicular m, along-track m) of the truck per segment
  for i in range(len(pts) - 1):
    ax, ay = pts[i][0], pts[i][1]
    dx, dy = pts[i + 1][0] - ax, pts[i + 1][1] - ay
    seg2 = dx * dx + dy * dy
    if seg2 <= 1e-9:
      continue
    t = min(max((-ax * dx - ay * dy) / seg2, 0.0), 1.0)
    proj.append((math.hypot(ax + t * dx, ay + t * dy), along[i] + t * math.sqrt(seg2)))
  if not proj:
    return None
  min_perp = min(pp for pp, _ in proj)
  if min_perp > ICBM_PATH_MAX_PERP_M:
    return None                              # the path does not describe the road we are on
  s_truck = min(s for pp, s in proj if pp <= min_perp + ICBM_PATH_AMBIG_M)
  matched = [along[i] for i, q in enumerate(pts) if abs(q[2] - cd) <= ICBM_PATH_MATCH_TOL_M]
  if not matched:
    return None
  return all(s < s_truck - ICBM_PATH_BEHIND_TOL_M for s in matched)


# --- behindgate2pnw ------------------------------------------------------------------------------------------
# ICBM may not START a curve slowdown for a map point the truck has already driven past. mapd publishes its current
# way from the way's first node, so a curve just driven stays in the path, and ICBM's candidate distances are
# unsigned. Weekend + 09-08 I-5 map/far starts located on OSM (the nodes mapd's path is built from): 25 were for a
# point already passed. Sun 12:05:28 (set 60 -> 51 mph) and 13:55:51 are the curve-exit shape: in-curve holds every
# start through the curve, and the moment it releases, the curve just driven starts a new episode.
#
# THE RULE: a point is passed only when two independent readings agree -- it lies more than ICBM_PASSED_TOL_M BEFORE
# the truck ALONG mapd's path (the path is in travel order), AND it lies behind the truck's heading.
# Measured on every moving 1 Hz tick, every path point within 500 m, against when the truck actually passed it
# (drives/2026-09-12/central-oregon-weekend/behindgate, truck fix, 214,877 points still ahead):
#   * heading alone called 3,879 of them passed (2,147 tight-curve points): switchbacks and loop ramps, where the road
#     turns > 90 deg before reaching the point. Distance growing faster than 0.5 v -- the same test at 120 deg: 1,204.
#   * this rule: 0 (device fix: 2, both 17-21 m BESIDE the truck at 8-11 m/s, 1.4-1.6 s before it passed them -- less
#     than ICBM's own ~1.6 s position lag). With 10 % of paths reversed, along-path alone called 840 passed and
#     along + heading 22; the reversed guard in icbm_passed_points makes it 0.
ICBM_PASSED_TOL_M = 5.0        # m along the path. ICBM's position lags the truck by ~1.6-1.8 s (gpslag2pnw keep), so a
                               # point read 5 m back is >= v*1.6 + 5 m (>= 13 m at the 5 m/s floor) physically behind.
                               # The telemetry icbm_path_behind's 15 m missed Sat 12:47:21 (43 -> 28 mph): a way switch
                               # put the curve 7.8 m back, with the truck 10 m off the way's centreline.
ICBM_PASSED_MIN_V = 5.0        # m/s: slower, the GPS heading and that lag margin are not trusted -> cannot tell
ICBM_PASSED_MAX_POINTS = 1024  # the polyline is untrusted input; the weekend's longest path had 643 points


def icbm_passed_points(points, cur_lat, cur_lon, bearing, v_ego):
  """behindgate2pnw: which of mapd's path points has the truck already driven past? -> (mask, why).

  mask is a list of bools aligned with `points` (True = passed), or None when it cannot tell, and why names the reason:
  "ok", "noPath", "slow", "noHeading", "tooMany", "offPath" (nearest segment > ICBM_PATH_MAX_PERP_M away), "reversed"
  (the path runs against the heading where the truck is: mapd's order cannot be trusted here). None never gates.

  The truck's position along the path is its projection onto the nearest segment. Another segment within
  ICBM_PATH_AMBIG_M of that as close is a DIFFERENT part of the path (a loop, an overpass) only when the path between
  the two projections is longer than the straight line through the truck allows; then the smaller along-path position
  wins (toward ahead). icbm_path_behind resolves every such segment toward ahead, which also pulls the truck back to
  the corner it has just passed when it drives beside the centreline -- the Sat 12:47:21 miss. Pure; never raises
  on bad points (skipped, never passed)."""
  if not points or cur_lat is None or cur_lon is None:
    return None, "noPath"
  if len(points) > ICBM_PASSED_MAX_POINTS:
    return None, "tooMany"
  try:
    lat0, lon0, brg, v = float(cur_lat), float(cur_lon), float(bearing), float(v_ego)
  except (TypeError, ValueError):
    return None, "noHeading"
  if not all(math.isfinite(x) for x in (lat0, lon0, brg, v)):
    return None, "noHeading"
  if v < ICBM_PASSED_MIN_V:
    return None, "slow"
  coslat = math.cos(math.radians(lat0))
  valid = []                                 # (index, x east m, y north m), path order kept
  for i, p in enumerate(points):
    try:
      la, lo = float(p["latitude"]), float(p["longitude"])
    except (KeyError, TypeError, ValueError):
      continue
    if math.isfinite(la) and math.isfinite(lo):
      valid.append((i, (lo - lon0) * 111320.0 * coslat, (la - lat0) * 111320.0))
  along, segs = {}, []                       # segs: (perpendicular m, along m of the projection, unit dx, unit dy)
  prev = None
  for i, x, y in valid:
    if prev is None:
      along[i] = 0.0
    else:
      s_prev, px, py = prev
      dx, dy = x - px, y - py
      seg = math.hypot(dx, dy)
      if seg > 1e-6:
        t = min(max((-px * dx - py * dy) / (seg * seg), 0.0), 1.0)
        segs.append((math.hypot(px + t * dx, py + t * dy), s_prev + t * seg, dx / seg, dy / seg))
      along[i] = s_prev + seg
    prev = (along[i], x, y)
  if not segs:
    return None, "noPath"
  p0, s0, ux, uy = min(segs, key=lambda q: q[0])
  if p0 > ICBM_PATH_MAX_PERP_M:
    return None, "offPath"
  hx, hy = math.sin(math.radians(brg)), math.cos(math.radians(brg))
  if ux * hx + uy * hy < 0.0:
    return None, "reversed"
  s_truck = s0
  for pp, ss, _, _ in segs:
    if pp <= p0 + ICBM_PATH_AMBIG_M and abs(ss - s0) > p0 + pp + ICBM_PATH_AMBIG_M:
      s_truck = min(s_truck, ss)
  mask = [False] * len(points)
  for i, x, y in valid:
    mask[i] = along[i] < s_truck - ICBM_PASSED_TOL_M and x * hx + y * hy < 0.0
  return mask, "ok"


def _icbm_passed_log(ctl, state, **kw) -> None:
  """behindgate2pnw (Rule 2): the gate's verdict on a binding map/far candidate, logged when it CHANGES --
  "passed" (it acted), "clear" (the binding point is ahead), "unknown" (it could not tell, with why). A module
  function taking the controller for the same reason as _curvelead_clear. behindrun2pnw: a verdict on a RUNNING
  episode carries phase="run" (and `started` is then the source the episode continues on, None = nothing binds any
  more, so the restore may begin); a START verdict has no phase key, so the two never collapse into one another."""
  key = (state, kw.get("why"), kw.get("started"), kw.get("phase"))
  if getattr(ctl, "_icbm_passed_state", None) != key:
    ctl._icbm_passed_state = key
    cloudlog.event("ces_icbm_passed", state=state, **kw)


def _passed_why_log(ctl, slot, why, **kw) -> None:
  """upcgate2pnw (Rule 2): change-only log of the passed-point mask's verdict for the callers that have no gate of their
  own -- the Tesla's CES curve scan (slot "ces") and the curve-DB candidate pool (slot "roaddb"). `why` is
  icbm_passed_points' reason ("ok" or the reason it could not tell, in which case the points are NOT filtered). Its own
  state per slot, so it never collides with _icbm_passed_gate's key. The starting state is "ok": a working mask logs
  nothing at boot, only its first failure and its recovery."""
  attr = f"_passed_why_{slot}"
  if getattr(ctl, attr, "ok") != why:
    setattr(ctl, attr, why)
    cloudlog.event("ces_passed_mask", slot=slot, why=why, **kw)


def _curve_passed_filter(ctl, points, lat, lon, v_ego):
  """upcgate2pnw: `points` without the ones the truck has already driven past (icbm_passed_points -- the SAME geometry
  as behindgate2pnw, no second mask), for a scan that has no gate of its own: the Tesla's CES curve trip. mapd
  publishes its current way from the way's first node, so the just-driven stretch stays in the list and the scanners'
  unsigned distance can bind to it (Tesla 2026-09-30 22:36:18-23, a loop ramp: Experimental/"curve" on a 21 mph node
  160-170 deg behind, 223 -> 289 m and receding).

  Cannot tell (no heading, under ICBM_PASSED_MIN_V, off/reversed path, too many points) -> `points` unchanged, the
  decision is exactly today's, and the reason is logged when it changes. A bug here costs the filter, never the
  decision: any exception returns `points` unchanged and is logged (throttled). Nothing passed -> the SAME list."""
  if not points or lat is None or lon is None:
    return points                 # nothing to filter and no candidate either; not a failure
  try:
    # This runs every control cycle (100 Hz) but its inputs change at the ~1 Hz GPS/map refresh (_read_map), and the
    # mask is ~0.8 ms for a long way off-device: reuse the last answer while list, fix, heading and the speed floor
    # are the same objects/values. The list is HELD in the key, so an id() can never be recycled into a false hit.
    key = (lat, lon, getattr(ctl, "_cur_bearing", None), v_ego >= ICBM_PASSED_MIN_V)
    hit = getattr(ctl, "_passed_cache", None)
    if hit is not None and hit[0] is points and hit[1] == key:
      return hit[2]
    mask, why = icbm_passed_points(points, lat, lon, getattr(ctl, "_cur_bearing", None), v_ego)
    _passed_why_log(ctl, "ces", why)
    out = points if mask is None or not any(mask) else [p for p, gone in zip(points, mask, strict=True) if not gone]
    ctl._passed_cache = (points, key, out)
    return out
  except Exception:
    now = time.monotonic()
    if now - (getattr(ctl, "_passed_err_t", None) or -1e9) > ICBM_ERR_LOG_S:
      ctl._passed_err_t = now
      cloudlog.exception("upcgate2pnw: passed-point filter FAILED -- the CES curve scan runs WITHOUT it (a curve just driven can trip Experimental)")
    return points


def _icbm_start_why_of(ctl, sig, ep_ceiling, vis_v, vis_dist, far_v, far_dist, eff_fn, firm, late_drop, late_vmax,
                       target, late_why):
  """icbmlatestart2pnw telemetry (Rule 2: a withheld start must be visible). For a START tick: "env" (the decel envelope
  bound), "track" / "trackLead" / "trackBound" (the tracking window started it; the second and third say a lead / a
  lead-bound truck is why it was NOT held to the envelope), "lateWait" (the tracking window WOULD have started it and
  the late rule withheld it), else None. Two extra pure calls, only on a START tick with a decision to explain."""
  def decide(**kw):
    args = dict(map_scale=ctl._veh.icbm_map_scale, firm_decel=firm, far_v=far_v, far_dist=far_dist, eff_fn=eff_fn,
                late_drop=late_drop, late_apex_max=late_vmax, late_hold=None)
    args.update(kw)
    return icbm_curve_target(sig["v_ego"], sig["v_set"], sig.get("map_target_v", 0.0),
                             sig.get("map_target_dist", float("inf")), ep_ceiling, icbm_map_eff_scale,
                             vis_v, vis_dist, **args)[0]
  try:
    if target is not None:
      if decide(track=False) is not None:
        return "env"
      return {"lead": "trackLead", "bound": "trackBound", "shallow": "trackShallow"}.get(late_why, "track")
    if late_drop > 0.0 and decide(track=True, late_drop=0.0) is not None:
      return "lateWait"
  except Exception:
    now = time.monotonic()
    if now - (getattr(ctl, "_icbm_why_err", None) or -1e9) > ICBM_ERR_LOG_S:
      ctl._icbm_why_err = now
      cloudlog.exception("icbmlatestart2pnw: icbmStartWhy classification FAILED -- telemetry only, control unaffected")
    return "err"
  return None


def _icbm_passed_gate(ctl, now, target, sig, plat, plon, ref, far_v, far_dist, far_raw, vis, ceiling=None, running=False):
  """behindgate2pnw: the passed-point gate. Called whenever a map/far candidate would bind. Returns
  (target, sig, far_v, far_dist, far_raw), updating ctl._icbm_src / _icbm_gate. icbmslow2pnw carries
  far_raw (the far candidate's own unscaled mapd rating) through unchanged on every early return, so
  the penalty floor downstream can never be applied against a candidate this gate replaced.

  The binding point was passed exactly when that source's candidate CHANGES once the passed points are removed:
  upcoming_curve keeps the first lowest point and icbm_far_map_candidate the lowest cap, so removing other points
  cannot change a pick that was not itself removed. Then the decision is re-taken on the points still ahead (another
  curve may bind instead), with `vis` as the caller's own decision used it. When the binding point is ahead, nothing
  here changes the decision. A failure falls back to the ungated decision and says so (throttled).

  running=False is the START gate (ceiling None -- no episode holds one yet, vision only where it may start).

  behindrun2pnw (owner 2026-09-14, "Behind-curve gate: yes"): running=True is the same gate on a RUNNING cap episode
  -- a passed point may neither lower its target nor keep it bound (which holds the restore back). The caller passes
  what that episode's own decision used: `ceiling` = its latched ceiling (== ref), and vision without the start rule.
  A curve still ahead keeps full authority: the target is re-decided on the points still ahead, exactly as the running
  episode would decide it had the passed points not been there. Labelled "mapPassedRun" / phase="run"."""
  src = ctl._icbm_src
  run = {"phase": "run"} if running else {}
  try:
    points = ctl._map_targets
    mask, why = icbm_passed_points(points, plat, plon, getattr(ctl, "_cur_bearing", None), sig["v_ego"])
    if mask is None:
      _icbm_passed_log(ctl, "unknown", why=why, src=src, **run)
      return target, sig, far_v, far_dist, far_raw
    ahead = [p for p, gone in zip(points, mask, strict=True) if not gone]
    near = (sig.get("map_target_v", 0.0), sig.get("map_target_dist", float("inf")))
    far = (far_v, far_dist, far_raw)
    veh = ctl._veh
    eff_fn = getattr(ctl, "_icbm_eff_fn", None)     # curveshape2pnw: the live pricer, None otherwise
    firm, late_drop, late_vmax, late_hold = _icbm_tick_params(ctl, veh)   # icbmlatestart2pnw: this tick's values
    if src == "map":
      a_near = upcoming_curve(ahead, plat, plon, sig["v_ego"], C.CURVE_MAP_LOOKAHEAD_S)
      if a_near == near:
        _icbm_passed_log(ctl, "clear", src=src, **run)
        return target, sig, far_v, far_dist, far_raw
      a_far = icbm_far_map_candidate(ahead, plat, plon, sig["v_ego"], ref, icbm_map_eff_scale,
                                     veh.icbm_map_scale, firm, eff_fn=eff_fn)
    else:
      a_far = icbm_far_map_candidate(ahead, plat, plon, sig["v_ego"], ref, icbm_map_eff_scale,
                                     veh.icbm_map_scale, firm, eff_fn=eff_fn)
      if a_far == far:
        _icbm_passed_log(ctl, "clear", src=src, **run)
        return target, sig, far_v, far_dist, far_raw
      a_near = upcoming_curve(ahead, plat, plon, sig["v_ego"], C.CURVE_MAP_LOOKAHEAD_S)
    new_sig = {**sig, "map_target_v": a_near[0], "map_target_dist": a_near[1]}
    new_target, _, new_src = icbm_curve_target(
      sig["v_ego"], sig["v_set"], a_near[0], a_near[1], ceiling, icbm_map_eff_scale, vis[0], vis[1],
      map_scale=veh.icbm_map_scale, firm_decel=firm, far_v=a_far[0], far_dist=a_far[1], track=True,
      eff_fn=eff_fn, late_drop=late_drop, late_apex_max=late_vmax, late_hold=late_hold)
  except Exception:
    try:
      if now - (getattr(ctl, "_icbm_passed_err", None) or -1e9) > ICBM_ERR_LOG_S:
        ctl._icbm_passed_err = now
        cloudlog.exception("behindgate2pnw: passed-point gate FAILED -- " +
                           ("a RUNNING ICBM slowdown continues WITHOUT it (a passed curve can deepen it and hold the restore)"
                            if running else "ICBM starts WITHOUT it (a passed curve can start a slowdown)"))
    except Exception:
      pass                        # logging must not become the thing that raises
    return target, sig, far_v, far_dist, far_raw
  ctl._icbm_gate = "mapPassedRun" if running else "mapPassed"
  ctl._icbm_src = new_src
  _icbm_passed_log(ctl, "passed", src=src, dist=round(float(near[1] if src == "map" else far[1]), 1),
                   passed=sum(mask), started=new_src, **run)
  return new_target, new_sig, a_far[0], a_far[1], a_far[2]


# --- icbmfalsify2pnw ------------------------------------------------------------------------------------------
# END a RUNNING map-sourced curve slowdown the truck has PROVED wrong.
#
# Every earlier corroborator tried to refuse a slowdown BEFORE the curve and was rejected on the evidence:
# icbm_map_sanity (vision + point geometry) raised the target on 86 weekend ticks, SEVEN of them on real curves the
# truck then needed >3.0 m/s^2 for; the icbmK polyline veto gave 33 vetoes, 5 false, under-reading a real curve by up
# to 77x; vision is only unbiased inside ~50 m = 1.7 s at highway speed. They are all PREDICTIONS.
#
# This is a MEASUREMENT. It does nothing until the truck has driven to where the map said the curve was, and then
# compares the curvature the truck ACTUALLY measured there against the curvature the map's own target implies:
#     k_map  = A_LAT / target^2        what the cap being commanded is asking the road to be
#     k_meas = |ach_lat| / v_ego^2     what the truck drove  (ach_lat = _ach_lat(kActl, v_ego), so this is |kActl|)
# CURVATURE IS SPEED-INDEPENDENT: k = |a_lat| / v^2 is the same number at 69 mph or 44, so "I measured a gentle curve"
# cannot be explained away by "the slowdown worked" -- which is exactly the confounder that makes measured lateral
# ACCELERATION useless here. And it can only ever END a cap: it never lowers a target and never commands
# acceleration. Ending the cap hands the speed back through the existing restore path (1 mph per 0.4 s).
#
# EVIDENCE (drives/2026-09-12/central-oregon-weekend/icbmfalsify_replay.py over 123 map/far ICBM episodes; the
# thresholds were tuned on that corpus, so this is IN-SAMPLE): the rule as the design states it aborts 35 episodes,
# 0 of them false, cutting 759 s of slowdown. With the PER-CANDIDATE arrival this file implements (see §5 below) it
# is 26 aborts, still 0 false, 682 s. The 2026-09-08 20:28 phantom is OUT of sample and fires at 20:29:04 either way
# -- but it buys only ~3 s of that event's 34 s, because the speed is given away on the APPROACH, before anything is
# measurable. No safe way to veto a slowdown before the curve exists on this truck; the value here is the 682 s
# elsewhere. See docs/ICBMFALSIFY2PNW.md.
ICBM_FALSIFY_A_LAT = VTSC_A_LAT   # 2.5 -- the SAME A_LAT_TARGET icbm_curve_target/VTSC solve the curve with, so
                                  # k_map is literally the inverse of the target the map asked for.
ICBM_FALSIFY_RATIO = 2.0          # end the cap only when the map asked for MORE THAN 2x the measured curvature
ICBM_FALSIFY_HOLD_S = 2.0         # sustained this long, so one noisy tick can never end a cap
ICBM_FALSIFY_PASS_M = 25.0        # the candidate must come this close before we believe the truck reached it
ICBM_FALSIFY_PAST_M = 10.0        # ...and then recede this far: the truck is PAST it, not approaching it. The first
                                  # arrival test accepted "within 60 m", which at 30 mph is still ~2 s BEFORE the
                                  # curve -- the truck was measuring the straight it had not yet left, and that
                                  # produced both of the replay's false aborts.
ICBM_FALSIFY_MIN_V = 8.0          # m/s; |a_lat| / v^2 is meaningless at crawl speed
ICBM_FALSIFY_JUMP_M = 10.0        # m of slack on top of v_ego*dt before a change in the candidate distance means
                                  # mapd picked a DIFFERENT point -- see icbm_falsify_tick's §5 note. Replayed over
                                  # the weekend corpus this sits on a plateau: 5 m and 10 m both give 26 aborts /
                                  # 682 s, 2 m gives 19 / 567, 20 m gives 27 / 692. 10 m leaves headroom for GPS
                                  # jitter at the 4 Hz tick rate (v*dt is only ~2 m at the MIN_V floor).
ICBM_FALSIFY_MAX_DT_S = 1.0       # s between ticks (~0.25 s nominal) beyond which nobody was watching: wall time
                                  # nobody measured through may not count toward the hold, and the distance track is
                                  # re-anchored rather than carried across the gap (same idiom as ICBM_LEAD_MAX_GAP_S).
# RULE 2: SteerLimitStatus carries NO TIMESTAMP. If controlsd stops publishing it, _sl_k_actl FREEZES at its last
# value and stays perfectly readable -- and a frozen small curvature would BUY A CAP REMOVAL. So the hold may only
# complete if the measurement has changed at least once inside it, which is what tying this to HOLD_S expresses.
# Cost, measured over the weekend corpus (18,591 moving ticks above MIN_V with a kActl): the longest run of a
# bit-identical kActl was 3 s (once), 2 s six times, 1 s 177 times -- kActl is a 6-decimal yaw-rate-derived reading
# refreshed at 5 Hz, so on a moving truck it does not repeat. A false "stale" only resets the hold and KEEPS the cap.
ICBM_FALSIFY_STALE_S = ICBM_FALSIFY_HOLD_S
ICBM_FALSIFY_LOG_S = ICBM_ERR_LOG_S   # rule-2: throttle the falsify crash log (this runs at ~4 Hz)


def icbm_measured_curvature(ach_lat, v_ego, min_v=ICBM_FALSIFY_MIN_V):
  """icbmfalsify2pnw (PURE): the curvature the truck ACTUALLY drove this tick = |a_lat| / v_ego^2 (1/m).

  None -- "not measurable" -- when either input is missing/non-finite or the speed is at or below `min_v`, where
  |a_lat| / v^2 is dominated by yaw noise. None is NOT zero: a zero would read as "perfectly straight road", which is
  the strongest possible evidence FOR ending a cap. Never raises."""
  try:
    if ach_lat is None or v_ego is None:
      return None
    a, v = abs(float(ach_lat)), float(v_ego)
  except (TypeError, ValueError):
    return None
  if not (math.isfinite(a) and math.isfinite(v)) or not (v > float(min_v)):
    return None
  return a / (v * v)


def icbm_falsify_tick(min_d, prev_d, held, dt, cand_dist, target, ach_lat, v_ego, meas_age):
  """icbmfalsify2pnw (PURE): one tick of the arrive-then-measure test on a RUNNING map/far cap.

  -> (min_d, prev_d, held, falsified, why, k_map, k_meas). `falsified` True means the cap this tick would command has
  been measured wrong and must be ended; `why` always names what the tick decided, so a zero is interpretable.

  ARRIVAL is PER CANDIDATE. The truck has reached THIS candidate only when it came within ICBM_FALSIFY_PASS_M and has
  SINCE receded ICBM_FALSIFY_PAST_M. Two things are deliberately not enough:
    * a bare "d grew" -- the candidate distance jumps when mapd re-picks a point (126 -> 300 m in the 09-08 trace),
      and would read as arrival one second into a slowdown for a point 300 m away;
    * a min_d carried across a candidate CHANGE -- which is ICBMFALSIFY2PNW.md §5, the one thing the implementer had
      to settle. A long curve has several map nodes. Once any node has been passed, an episode-wide min_d reads
      "arrived" for every later candidate too, INCLUDING A NODE STILL AHEAD, whose target would then be judged
      against curvature measured back at the node already behind. That is a cap removed on a curve nobody has driven
      yet. So the track is re-anchored the moment the candidate changes, and the physics says exactly when that is: a
      FIXED point's distance can change by at most v_ego*dt between ticks, so anything beyond that (plus
      ICBM_FALSIFY_JUMP_M of slack) is a different point. The two-node curve therefore stays capped by construction,
      not by a special case: the second node is simply never "arrived" until the truck drives to it.

  RULE 2 (this is what the `why` values are for): an unreadable speed, an unreadable lateral accel, a FROZEN one
  (meas_age), an unusable distance or wall time nobody measured through all RESET the hold. A missing input can never
  buy a cap removal. Never raises."""
  try:
    d = float(cand_dist) if cand_dist is not None else None
    if d is not None and not (math.isfinite(d) and d >= 0.0):
      d = None
  except (TypeError, ValueError):
    d = None
  if d is None:
    return None, None, 0.0, False, "noDistance", None, None
  try:
    step, v = float(dt), float(v_ego)
  except (TypeError, ValueError):
    return None, d, 0.0, False, "gap", None, None
  if not (math.isfinite(v) and 0.0 < step <= ICBM_FALSIFY_MAX_DT_S):
    return d, d, 0.0, False, "gap", None, None
  if prev_d is None:
    return d, d, 0.0, False, "start", None, None
  if abs(d - prev_d) > max(v, 0.0) * step + ICBM_FALSIFY_JUMP_M:
    return d, d, 0.0, False, "newPoint", None, None      # §5: mapd re-picked -- a DIFFERENT point, start again
  min_d = d if min_d is None else min(min_d, d)
  if not (min_d <= ICBM_FALSIFY_PASS_M and d > min_d + ICBM_FALSIFY_PAST_M):
    return min_d, d, 0.0, False, "approaching", None, None
  try:
    t = float(target)
  except (TypeError, ValueError):
    t = None
  # `not (t * t > 0.0)` rather than `t <= 0.0`, so the "Never raises" in this function's docstring is
  # actually TRUE (Fable 2026-09-17): a target below ~2.2e-162 underflows t*t to 0.0 while passing
  # `t > 0`, which is a ZeroDivisionError on the next line. That -- and ONLY that -- is what this
  # closes; a target around 1e-160 still passes and still yields k_map = inf. Both are unreachable
  # (targets are m/s, and the caller's max(..., 0.0) yields exactly 0.0), and the gate's own except
  # is fail-open, so this changes no reachable behaviour. It is here because a docstring that
  # promises more than the code delivers is what the next person will rely on -- which is also why
  # this comment does not claim the inf case is fixed when it is not.
  if t is None or not math.isfinite(t) or not (t * t > 0.0):
    return min_d, d, 0.0, False, "noTarget", None, None
  k_map = ICBM_FALSIFY_A_LAT / (t * t)
  try:
    age = float(meas_age)
  except (TypeError, ValueError):
    age = float("inf")
  # `age + step`, not `age`: this tick is about to credit `step` seconds of hold to THIS reading, so the reading has
  # to still be fresh at the END of the interval being credited. With a bare `age` a reading that froze exactly as the
  # hold began could carry it to HOLD_S - one tick before the staleness ever tripped, i.e. a single live measurement
  # plus repeats could end a cap. This way the hold provably cannot complete without the measurement changing.
  if not (math.isfinite(age) and age + step < ICBM_FALSIFY_STALE_S):
    return min_d, d, 0.0, False, "stale", k_map, None    # frozen reading: unreadable, not "straight road"
  k_meas = icbm_measured_curvature(ach_lat, v_ego)
  if k_meas is None:
    return min_d, d, 0.0, False, "unreadable", k_map, None
  if not (k_meas * ICBM_FALSIFY_RATIO < k_map):
    return min_d, d, 0.0, False, "consistent", k_map, k_meas   # the road matches the claim: the cap stands
  try:
    held = float(held) + step
  except (TypeError, ValueError):
    return min_d, d, 0.0, False, "unreadable", k_map, k_meas
  return min_d, d, held, held >= ICBM_FALSIFY_HOLD_S, "falsified", k_map, k_meas


def _icbm_falsify_log(ctl, state, **kw) -> None:
  """icbmfalsify2pnw (Rule 2, §7): the rule's verdict on a RUNNING map/far cap, logged when it CHANGES --
  "end" (the cap is being ended, with the numbers that justify it), "resume" (the evidence lapsed, so the cap is free
  to bind again, with the reason) and "blind" (the truck has ARRIVED but the measurement cannot be made, so the rule
  is inert and says so). A cap that silently disappears is exactly the failure this project forbids: the driver feels
  the truck stop slowing and nothing explains it. Module function taking the controller, same as _icbm_passed_log."""
  key = (state, kw.get("why"))
  if getattr(ctl, "_icbm_falsify_state", None) != key:
    ctl._icbm_falsify_state = key
    cloudlog.event("ces_icbm_falsify", state=state, **kw)


def _icbm_falsify_reset(ctl) -> None:
  """icbmfalsify2pnw: forget the running cap's arrival evidence. Called from __init__, from EVERY tick that has no
  map/far cap running (the evidence belongs to that cap: carrying a min_d into the next candidate would call a curve
  "passed" that is still ahead -- ICBMFALSIFY2PNW.md §5) and when ICBM goes inactive."""
  ctl._icbm_falsify_min_d = None
  ctl._icbm_falsify_prev_d = None
  ctl._icbm_falsify_held = 0.0
  ctl._icbm_falsify_t = None
  ctl._icbm_falsify_k = None
  ctl._icbm_falsify_k_t = None
  ctl._icbm_falsify_on = False
  ctl._icbm_falsify_state = None


def _icbm_falsify_gate(ctl, now, target, src, cand_dist, k_actl, v_ego):
  """icbmfalsify2pnw: the running-cap gate. -> the target, or None when the cap has been ENDED.

  Called ONLY while the episode is in its cap phase and the binding candidate is map/far sourced (§6: a vision-sourced
  cap is not falsifiable this way and is left alone). A START is never gated, so this can only ever end a slowdown
  that has already been running -- it can never stop one from beginning, and it never lowers anything.

  §5 -- ENDING THE CAP MUST NOT BLIND THE TRUCK TO A NODE STILL AHEAD. Nothing here is latched: the gate re-decides
  from scratch every tick on that tick's own binding candidate, and the caller's normal icbm_curve_target() path (plus
  the passed-point gate) runs unconditionally before it. So the instant the evidence lapses -- a different candidate
  binds, or the truck loads up in a curve a node ahead was right about -- `held` resets and the very next tick
  publishes the cap again. The cap ends; the FEATURE does not stop. icbm_falsify_tick's per-candidate arrival is what
  stops a node still ahead from being judged on curvature measured at one already behind.

  CRASH SAFETY (_icbm_step runs in selfdrived, restart_if_crash=False): a raise here falls back to the UNGATED
  decision -- the cap STANDS -- and says so, throttled. Fail-open for this rule means keeping the slowdown."""
  try:
    prev_t = getattr(ctl, "_icbm_falsify_t", None)
    dt = now - prev_t if prev_t is not None else 0.0
    ctl._icbm_falsify_t = now
    # Rule 2: age the MEASUREMENT, not the tick -- k_actl is what freezes if controlsd stops publishing, and ach_lat
    # cannot be used for this (it is k_actl * v_ego^2, so it keeps moving on a frozen k_actl as the truck slows).
    if getattr(ctl, "_icbm_falsify_k_t", None) is None or k_actl != getattr(ctl, "_icbm_falsify_k", None):
      ctl._icbm_falsify_k, ctl._icbm_falsify_k_t = k_actl, now
    min_d, prev_d, held, falsified, why, k_map, k_meas = icbm_falsify_tick(
      getattr(ctl, "_icbm_falsify_min_d", None), getattr(ctl, "_icbm_falsify_prev_d", None),
      getattr(ctl, "_icbm_falsify_held", 0.0) or 0.0, dt, cand_dist, target,
      _ach_lat(k_actl, v_ego), v_ego, now - ctl._icbm_falsify_k_t)
    ctl._icbm_falsify_min_d, ctl._icbm_falsify_prev_d, ctl._icbm_falsify_held = min_d, prev_d, held
    if not falsified:
      if why in ("stale", "unreadable"):        # arrived, but the rule cannot see -- Rule 2, say so
        _icbm_falsify_log(ctl, "blind", why=why, src=src,
                          kMap=round(k_map, 6) if k_map is not None else None)
      elif getattr(ctl, "_icbm_falsify_on", False):
        _icbm_falsify_log(ctl, "resume", why=why, src=src,
                          kMeas=round(k_meas, 6) if k_meas is not None else None)
      ctl._icbm_falsify_on = False
      return target
    ctl._icbm_gate = "mapFalsified"
    ctl._icbm_falsify_on = True
    _icbm_falsify_log(ctl, "end", why=None, src=src, kMap=round(k_map, 6), kMeas=round(k_meas, 6),
                      ratio=round(k_map / k_meas, 1) if k_meas > 0.0 else None,
                      dist=round(float(cand_dist), 1), minD=round(float(min_d), 1),
                      target=round(float(target), 2), held=round(float(held), 2))
    return None
  except Exception:
    try:
      if now - (getattr(ctl, "_icbm_falsify_err", None) or -1e9) > ICBM_FALSIFY_LOG_S:
        ctl._icbm_falsify_err = now
        cloudlog.exception("icbmfalsify2pnw: the falsify gate FAILED -- the RUNNING map slowdown CONTINUES without " +
                           "it (a curve the truck has already measured as gentle keeps holding the speed down)")
    except Exception:
      pass                        # logging must not become the thing that raises
    return target


CURVELEAD_TELE_KEYS = ("icbmOwnT", "icbmLeadT", "icbmLeadWhy", "icbmLeadS", "icbmKVis",
                       "icbmSaneT", "icbmSaneWhy", "icbmBehind")


# curvefix2pnw: throttle for icbm_penalise's turn-direction failure log (it runs per candidate at ~4 Hz, and the curve
# DB prices up to three candidates a tick). Module-level because icbm_penalise is a module function.
_ICBM_DIR_ERR = {"t": -1e9, "n": 0}


def icbm_penalise(veh, map_targets, target, src, sig, plat, plon, far_dist, far_raw, pricer=None):
  """The Lightning curve penalty, the map-rating floor and rain, applied to ONE candidate's apex `target` from
  source `src`. Returns (target, map_floor, floor_hit, is_left, dir_src). Lifted verbatim out of _icbm_step
  (curvedblive2pnw) so the curve DB can price every candidate the way ICBM prices the one it picked; _icbm_step
  calls it exactly where the inline block was, with the same inputs. A module function, not a method, because the
  ICBM tests bind _icbm_step onto bare stubs.

  curvefix2pnw: `is_left` is the direction the left factor was applied for, and `dir_src` where it came from
  ("vis" / "map" / "far"; "unknown" = no direction could be called, so no left factor; "err" = the lookup raised).
  Both reach ces_events as icbmLeft / icbmLeftSrc: the direction was never logged before, which is how the inverted
  vision sign below survived from 2026-07-11 to 2026-09-24.

  curveshape2pnw: `pricer` (the measured-shape ShapePricer) -- where it priced THIS map/far candidate, its price is
  the floor (the base hump is given back, as Part B does for vision; the left/descent extras still come off below it,
  owner answer 5). None, or a candidate it did not price, is the map-rating floor exactly as before."""
  turn, dir_src = 0, "unknown"
  try:
    if src == "vis":
      # curvefix2pnw: curve_lat_accel_vision = modelV2.orientationRate.z * v, and orientationRate.z is RIGHT-positive
      # in this tree (device frame, z down: modeld derives desiredCurvature from it with no sign flip, and
      # openpilot's internal curvature is right-positive). So a POSITIVE value is a RIGHT curve. MEASURED
      # 2026-09-24 on 147 in-curve ticks: visLat > 0 came with slKActl < 0, strAng < 0 and a rising GPS bearing on
      # 147 / 147 (drives/2026-09-24/vision-left-flag-check.md). The old `> 0 = left` put left_factor on every
      # right-hand vision curve and withheld it from every left-hand one.
      lat = float(sig.get("curve_lat_accel_vision", 0.0) or 0.0)
      turn = -1 if lat > 0.0 else (1 if lat < 0.0 else 0)
    elif src == "far":
      turn = map_turn_direction(map_targets, plat, plon, far_dist)
    elif src == "map":
      turn = map_turn_direction(map_targets, plat, plon, sig.get("map_target_dist", float("inf")))
    if turn != 0:
      dir_src = src
  except Exception as e:
    # Rule 2: the neutral fallback (no left factor) is kept, but it is no longer silent -- on a right curve a
    # failure here looks exactly like a correct "right", so the log is the only place it can show.
    turn, dir_src = 0, "err"
    _ICBM_DIR_ERR["n"] += 1
    now_w = time.monotonic()
    if now_w - _ICBM_DIR_ERR["t"] > ICBM_ERR_LOG_S:
      cloudlog.exception(f"icbm_penalise: turn direction FAILED for src={src} ({type(e).__name__}) -- the left-curve " +
                         f"factor is NOT applied ({_ICBM_DIR_ERR['n']} failure(s) since the last log)")
      _ICBM_DIR_ERR["t"], _ICBM_DIR_ERR["n"] = now_w, 0
  is_left = turn > 0
  # icbmslow2pnw: THE MAP-RATING FLOOR. The Lightning curve penalty may not push a MAP/FAR
  # target below that candidate's own raw mapd rating (scaled by icbm_map_floor_frac, default
  # 1.0). See the knob's comment in pnw_vehicle.py for the full why: the penalty was
  # calibrated 2026-07-11 against a 1.242x-inflated candidate, icbmcurve2pnw (2026-08-11)
  # made the composite scale 1.012x for tight/moderate curves, and nothing re-calibrated the
  # penalty against that — so it has been eating a margin that is no longer there.
  #
  # Deliberately NOT a change to curve_speed_penalty_ms itself: that function is SHARED with
  # VTSC (the op-long path), and 32 of the 35 binding 2026-07-11 washouts the penalty exists
  # for had no ICBM target at all (op-long/VTSC did the braking). A knob change would silently
  # weaken that protection the moment Alpha Long is switched back on; this floor leaves
  # op-long byte-identical. The 3 that WERE stock-ACC are analysed in docs/pnw/ICBMSLOW2PNW.md:
  # two are vision-sourced (unfloored), the third is map-sourced on one tick of eleven.
  #
  # curvefix2pnw Part B: VISION candidates are floored too, at vision's OWN speed for the curve (icbm_vision_apex,
  # solved at A_LAT_TARGET 2.5 m/s^2 -- the Lightning's lateral target), scaled by icbm_vis_floor_frac (default
  # 1.0). icbmslow2pnw left vision unfloored ("already a physics-derived safe speed, nothing to floor against"),
  # which is exactly why the hump could take it BELOW that safe speed: OR-34 2026-09-24 11:19, the camera read the
  # curve right (~69.2 mph at 2.5), the hump took ~3 mph more (66), and the curve needed 69.9. The pre-penalty
  # target IS the vision apex here (_icbm_binding_apex returns the apex itself), so the floor is that number.
  # `min(floor, target)` uses the PRE-penalty candidate, so the floor can only ever give back
  # penalty — it can never raise the target above what the curve candidate itself allowed
  # (and that value is already reduce-only vs `ref`). Rain is applied AFTER, so the driver's
  # wet-weather margin still bites through the floor (rain2pnw is not the EPS penalty).
  #
  # THE FLOOR BOUNDS THE *BASE* HUMP ONLY. The descent guard and the left-curve factor model
  # risk mapd's rating does NOT contain (adverse crown on a left; a descent eating the decel
  # budget) -- both came from the two downhill-LEFT washouts of 2026-07-11 -- so their EXTRA
  # over the flat-right penalty is still subtracted, below the floor. Flooring the multiplied
  # penalty instead would make left_factor and descent_gain silently do nothing on every
  # map/far curve the floor touches, which on this corpus is most of them.
  if src == "vis":
    map_flr = veh.icbm_vis_floor_ms(target)          # curvefix2pnw Part B
  else:
    raw_rating = {"map": sig.get("map_target_v", 0.0), "far": far_raw}.get(src, 0.0)
    map_flr = veh.icbm_map_floor_ms(raw_rating)
    if pricer is not None and src in ("map", "far"):
      shp = pricer.priced(raw_rating, sig.get("map_target_dist", float("inf")) if src == "map" else far_dist)
      if shp is not None:
        map_flr = shp
  pen_base = veh.curve_speed_penalty_ms(target)
  pen_full = veh.curve_speed_penalty_ms(target, pitch_rad=sig.get("pitch"),
                                        is_left=is_left)
  penalised = max(target - pen_full, 0.0)
  # max(pen_full - pen_base, 0.0): curve_speed_penalty_ms's multipliers are clamped >= 1, so
  # this is already non-negative -- the max() is a guard against a future edit, not live state.
  target = max(max(target - pen_base, min(map_flr, target))
               - max(pen_full - pen_base, 0.0), 0.0)
  flr_hit = target > penalised + 1e-9
  # rain2pnw: driver-selected wet-weather curve margin (same reduction the Tesla/VTSC gets).
  target = max(target - veh.rain_penalty_ms(), 0.0)
  return target, map_flr, flr_hit, is_left, dir_src


def _icbm_shape_step(ctl, now, sig, plat, plon, gps_state, ref, ep_ceiling, vis_v, vis_dist):
  """curveshape2pnw: run the measured-shape stage for this ICBM decision (icbm_shape.ShapeStage.tick). Returns the
  pricer ICBM's candidate functions use -- ONLY in live mode; shadow and off return None, so the real pipeline is
  byte-for-byte the one without this stage. `core` is ICBM's own candidate + penalty core on the SAME inputs the
  real pipeline gets. Rule 2: any failure is logged (shpOn=err, throttled cloudlog.exception) and ICBM runs without
  the stage. A module function taking the controller, like _icbm_passed_gate: the ICBM tests bind _icbm_step onto
  bare stubs, which have no stage -> None."""
  st = getattr(ctl, "_icbm_shape", None)
  if st is None:
    return None
  try:
    veh, pts = ctl._veh, ctl._map_targets
    v_ego, v_set = sig["v_ego"], sig["v_set"]
    map_v, map_d = sig.get("map_target_v", 0.0), sig.get("map_target_dist", float("inf"))

    firm, late_drop, late_vmax, late_hold = _icbm_tick_params(ctl, veh)    # icbmlatestart2pnw: this tick's values

    def core(eff):
      far_v, far_d, far_raw = icbm_far_map_candidate(pts, plat, plon, v_ego, ref, icbm_map_eff_scale, veh.icbm_map_scale,
                                                     firm, eff_fn=eff)
      t, _, src = icbm_curve_target(v_ego, v_set, map_v, map_d, ep_ceiling, icbm_map_eff_scale, vis_v, vis_dist,
                                    map_scale=veh.icbm_map_scale, firm_decel=firm,
                                    far_v=far_v, far_dist=far_d, track=True, eff_fn=eff, late_drop=late_drop,
                                    late_apex_max=late_vmax, late_hold=late_hold)
      if t is not None:
        t = icbm_penalise(veh, pts, t, src, sig, plat, plon, far_d, far_raw, pricer=eff)[0]
      # the candidate the record describes: the one that bound, else the near map candidate, else the far one
      if src == "far":
        cand = (far_raw, far_d)
      elif map_v and map_v > 0 and math.isfinite(map_d):
        cand = (map_v, map_d)
      elif far_raw and far_raw > 0 and math.isfinite(far_d):
        cand = (far_raw, far_d)
      else:
        cand = None
      return t, src, cand

    return st.tick(now, gps_state=gps_state, way_sel=getattr(ctl, "_way_sel", None), hwy=getattr(ctl, "_hwy_class", None),
                   reading=(ctl._icbm_k, getattr(ctl, "_icbm_k_dist", 0.0), ctl._icbm_k_n, ctl._icbm_k_ahead),
                   reading_t=getattr(ctl, "_icbm_k_t", None), v_ego=v_ego, posted=sig.get("spd_lim", 0.0), v_set=ref,
                   scale_fn=icbm_map_eff_scale, map_scale=veh.icbm_map_scale, core=core)
  except Exception as e:
    try:
      st.fail(now, e)
    except Exception:
      cloudlog.exception("icbm_shape: the failure path itself FAILED -- ICBM runs without the stage")
    return None


def _shape_tele(ctl) -> dict:
  """curveshape2pnw: the stage's ces_events fragment. A controller built without it (a permissive test stub) gets every
  key, nulled, with shpOn "absent" -- never a missing column that reads as "did not trigger"."""
  st = getattr(ctl, "_icbm_shape", None)
  if not isinstance(st, ShapeStage):
    return {**dict.fromkeys(SHAPE_TELE_KEYS), "shpOn": "absent"}
  return st.tele(time.monotonic())


def _curvebrain_tele(ctl) -> dict:
  """curvebrain2b2pnw: the Tesla need layer's ces_events fragment. A controller built without the attribute (a permissive
  test stub) gets every key, nulled, with cbOn "absent"; one built on a car without the capability (the Lightning) has
  the attribute set to None and reads cbOn "off" -- never a missing column that reads as "did not trigger"."""
  cb = getattr(ctl, "_curve_brain", "absent")
  if cb == "absent":
    return {**dict.fromkeys(CURVE_BRAIN_TELE_KEYS), "cbOn": "absent"}
  if cb is None:
    return {**dict.fromkeys(CURVE_BRAIN_TELE_KEYS), "cbOn": "off", "cbWhy": "noCapability"}
  return cb.tele(time.monotonic())


def _roaddb_tele(ctl) -> dict:
  """curvedblive2pnw: the curve DB's ces_events fragment. A controller built without it (a permissive test stub)
  gets every key, nulled, with cdb2On "absent" -- never a missing column that reads as "did not trigger"."""
  db = getattr(ctl, "_roaddb", None)
  if db is None:
    return {**dict.fromkeys(ROADDB_TELE_KEYS), "cdb2On": "absent"}
  return db.tele()


def _curvelead_tele(ctl) -> dict:
  """curvelead2pnw: the telemetry fragment for BOTH the CESStatus overlay feed and the ces_events record
  (one builder, so the two cannot drift). Every key in CURVELEAD_TELE_KEYS, always present; a missing or
  never-set attribute reads None. Never raises."""
  g = lambda n: getattr(ctl, n, None)   # noqa: E731
  behind = g("_icbm_behind")
  why = g("_icbm_lead_why")
  sane_why = g("_icbm_sane_why")
  return {
    "icbmOwnT": _round_or_none(g("_icbm_own_t"), 2),
    "icbmLeadT": _round_or_none(g("_icbm_lead_t"), 2),
    "icbmLeadWhy": why if isinstance(why, str) else None,
    "icbmLeadS": _round_or_none(g("_icbm_lead_s"), 1),
    "icbmKVis": _round_or_none(g("_icbm_kvis"), 5),
    "icbmSaneT": _round_or_none(g("_icbm_sane_t"), 2),
    "icbmSaneWhy": sane_why if isinstance(sane_why, str) else None,
    "icbmBehind": behind if isinstance(behind, bool) else None,
  }


def _curvelead_clear(ctl) -> None:
  """curvelead2pnw: ICBM inactive (forced Chill / no data) -> no stale telemetry, and the lead clock
  restarts. A module function taking the controller, not a method: the per-attribute controller stubs in
  the ICBM tests bind _icbm_step onto a bare object, and a missing method there would be swallowed by
  _icbm_step's except as a silent ICBM outage."""
  trk = getattr(ctl, "_icbm_lead_trk", None)
  if trk is not None:
    trk.reset()
  ctl._icbm_own_t = ctl._icbm_lead_t = ctl._icbm_lead_why = ctl._icbm_lead_s = None
  ctl._icbm_kvis = ctl._icbm_sane_t = ctl._icbm_sane_why = ctl._icbm_behind = None


def _curvelead_failed(ctl, now, own, e) -> None:
  """curvelead2pnw: lead pacing / sanity telemetry raised. ICBM has already fallen back to its own target;
  mark the record (icbmLeadWhy "error") and log -- throttled, it would otherwise repeat at ~4 Hz.
  silentexc2pnw: the line names the exception type `e` and counts the failures since the previous line; the first
  failure logs at once, then at most one line per CURVELEAD_ERR_LOG_S. getattr defaults, because the ICBM tests bind
  _icbm_step onto bare stubs and this runs on the failure path."""
  try:
    ctl._icbm_own_t, ctl._icbm_lead_t, ctl._icbm_lead_why = own, None, "error"
    ctl._icbm_sane_t = ctl._icbm_sane_why = ctl._icbm_behind = None
    ctl._icbm_lead_log = (False, "error", now)
    ctl._icbm_lead_fail_n = (getattr(ctl, "_icbm_lead_fail_n", 0) or 0) + 1
    last = getattr(ctl, "_icbm_lead_fail_log", None)
    if last is None or now - last >= CURVELEAD_ERR_LOG_S:
      n, ctl._icbm_lead_fail_log, ctl._icbm_lead_fail_n = ctl._icbm_lead_fail_n, now, 0
      cloudlog.exception(f"curvelead2pnw: lead pacing FAILED ({type(e).__name__}) -- ICBM is using its own curve " +
                         f"target (no lead pacing, no B telemetry) ({n} failure(s) since the last log)")
  except Exception:
    pass                        # the fallback itself already happened in the caller; logging must not raise


def _curvelead_note(ctl, now, own, pace, why, lead_s, lead_v, k_tight, vis_k, sane_t, sane_why, behind) -> None:
  """curvelead2pnw: store this tick's lead-pace / sanity telemetry on the controller and LOG the moments
  that matter (rule 2): lead pacing engaging and ending always; a change in WHY it is refused while ICBM has
  a target, throttled to ICBM_LEAD_LOG_S; and the two telemetry-only B verdicts turning on or off. Never
  raises -- logging must not become the thing that breaks ICBM."""
  ctl._icbm_own_t = own
  ctl._icbm_lead_t = pace
  ctl._icbm_lead_why = None if own is None else why
  ctl._icbm_lead_s = lead_s
  ctl._icbm_kvis = vis_k
  ctl._icbm_sane_t = sane_t
  ctl._icbm_sane_why = sane_why
  ctl._icbm_behind = behind
  mph = CV.MS_TO_MPH
  try:
    engaged = pace is not None
    was, last_why, last_t = getattr(ctl, "_icbm_lead_log", None) or (False, None, -1e9)
    if engaged != was:
      if engaged:
        cloudlog.info("curvelead2pnw: lead pacing ENGAGED -- ICBM curve target %.1f -> %.1f mph " +
                      "(lead %.1f mph, tracked %.1f s, tightest curvature %.5f 1/m)",
                      own * mph, pace * mph, float(lead_v) * mph, float(lead_s), float(k_tight))
      else:
        cloudlog.info("curvelead2pnw: lead pacing ENDED (%s) -- ICBM back to its own target %s",
                      why, "none" if own is None else f"{own * mph:.1f} mph")
      ctl._icbm_lead_log = (engaged, why, now)
    elif not engaged and own is not None and why != last_why and now - last_t >= ICBM_LEAD_LOG_S:
      cloudlog.info("curvelead2pnw: lead pacing refused (%s) -- ICBM target %.1f mph stands", why, own * mph)
      ctl._icbm_lead_log = (engaged, why, now)
    b_now = (sane_t is not None, behind is True)
    if b_now != (getattr(ctl, "_icbm_b_log", None) or (False, False)):
      if b_now[0]:
        cloudlog.info("curvelead2pnw: map-claim sanity WOULD raise ICBM %.1f -> %.1f mph -- TELEMETRY ONLY, not applied",
                      own * mph, sane_t * mph)
      if b_now[1]:
        cloudlog.info("curvelead2pnw: ICBM curve target %.1f mph is for a map point BEHIND the truck -- TELEMETRY ONLY, not applied",
                      own * mph)
      ctl._icbm_b_log = b_now
  except Exception:
    # a failed log line must never take ICBM down with it -- but a logger that ALWAYS fails would leave
    # these edges invisible for the whole drive, so say so (throttled, it runs at ~4 Hz).
    try:
      if now - (getattr(ctl, "_icbm_lead_log_err", None) or -1e9) > ICBM_ERR_LOG_S:
        ctl._icbm_lead_log_err = now
        cloudlog.exception("curvelead2pnw: telemetry logging FAILED -- lead-pace / sanity edges are not being logged")
    except Exception:
      pass


# --- icbmratchet2pnw (root-cause fix, field event 2026-08-10: computed ~31 mph target / ~13.86 m/s,
# ~15 mph delivered) --------------------------------------------------------------------------------
# ROOT CAUSE: IcbmEpisode._min_target only ever ratchets DOWN for the life of a cap episode
# (min(_min_target, cap_target) every tick), so a single transient low tick — e.g. a vision-
# curvature reading (orientationRate.z / icbm_vision_apex) distorted for one ~0.25 s brain tick by
# the truck being momentarily off-line/understeering under the ISO 3.0 clip — was treated exactly
# like a genuine, sustained curve reading and floored the whole episode at that outlier value. The
# VERY NEXT tick's recomputed (correct, ~31 mph) target could never undo it: caps are DEC-only by
# design (icbm_curve_target never commands an increase), and the only path back up is the bounded,
# guarded RESTORE — which only fires once the curve clears ENTIRELY, all the way to the driver's
# original pre-curve ceiling, never to an intermediate "that reading was noise, the real target is
# 31" value. So one bad tick permanently pinned the truck at the outlier speed for the rest of the
# curve.
#
# FIX: a tick that wants to drop the ratchet by more than ICBM_RATCHET_OUTLIER_DROP_MS below the
# LAST CONFIRMED target must PERSIST for ICBM_RATCHET_CONFIRM_S before it is adopted (updates
# _min_target) or published. While a drop is pending confirmation, the episode keeps commanding the
# last CONFIRMED target — still braking normally for whatever curve was already recognized, never
# silently going fully hands-off — just not lurching to the unconfirmed outlier. A tick that
# recovers back within the outlier band of the last confirmed target cancels the pending candidate
# outright: proven transient, never adopted, never published, never tapped toward.
#
# Only large SINGLE-tick drops are gated — ordinary continuous refinement (a curve's estimate
# tightening smoothly tick to tick as distance/geometry closes) is always small and passes straight
# through with no delay, so genuine sustained curves brake exactly as before. A drop this large
# across one ~0.25 s tick (icbm_curve_target/_icbm_step run at ~4 Hz, matching IcbmEpisode.step's
# docstring) is not something real road geometry produces — a candidate curve's RATED speed does
# not change tick to tick, only whether/when it starts binding — so this is a deliberately
# conservative "obviously not a real curve reading" gate, not a general smoothing filter that would
# blunt a genuine hard brake. See IcbmEpisode._ratchet_confirm for the mechanism.
ICBM_RATCHET_OUTLIER_DROP_MS = 3.0   # m/s (~6.7 mph). Defined directly in m/s, NOT as a multiple of
                                      # ICBM_EXEC_STEP_MS (that constant is itself already 1 mph in
                                      # m/s — an earlier draft of this fix wrote "3.0 * ICBM_EXEC_STEP_MS"
                                      # intending 3 m/s and got 3 mph instead, a Fable review catch).
                                      # The field glitch was a 16 mph (7.2 m/s) one-tick drop (31->15),
                                      # far above this — comfortably gates it while staying well clear
                                      # of ordinary tick-to-tick source/tiering jitter (a few mph at
                                      # most).
# icbmdbraise2pnw (drive 2026-10-19, Terwilliger right curve): a RUNNING cap may be lifted back up by a CURVE-DB raise
# (cdb2Dir raise/add, the DB's own number -- never mapd's or vision's), at most to the episode ceiling C and to the posted limit
# plus this margin (owner: ICBM restore <= limit + 5 mph), once it has read stable for ICBM_RATCHET_CONFIRM_S. The cap itself
# stays dec-only; this is a bounded "inc" the executor already knows (same RestoreGuard / ceiling clamp as the restore).
ICBM_DB_RAISE_OVER_MS = 5.0 * CV.MPH_TO_MS
ICBM_RATCHET_CONFIRM_S = 0.6                             # s; ~2-3 ticks at 4 Hz. Worst-case added
                                                          # travel before a genuine large drop is
                                                          # honored: v_ego * this (e.g. ~24 m at
                                                          # 90 mph) — a small fraction of the existing
                                                          # ICBM_MARGIN_M(30 m) start-early buffer and
                                                          # the (typically hundreds-of-metres) comfort-
                                                          # decel envelope; negligible against the many
                                                          # taps (ICBM_TAP_PERIOD_S=0.4 s each) a real
                                                          # multi-mph slowdown needs anyway.


# satele2pnw: every key SpeedAdjustController._publish_status() emits, forwarded into the ces_events tick
# record as "sa<Key>". A module constant so a test can assert publisher keys == forwarded keys against
# the REAL published dict -- a key published to /dev/shm but missing here silently evaporates.
LONG_P_TELE_KEYS = ("lpOn", "lpRaw", "lpUsed")   # wheelnoise2pnw, from SteerLimitStatus. None = the car does not smooth P
# brakelamp2pnw, from FordLatStatus (opendbc ford carcontroller): rule in force, brake bit, motor limit (Nm), threshold (m/s^2), why it is held off or runs with
# the stock thresholds
BRAKE_LAMP_TELE_KEYS = ("blOn", "blBit", "blCap", "blT", "blWhy")
# stopgo2pnw: the StopGoStatus mem-param fields (plannerd) that reach ces_events verbatim. ADD A KEY IN longitudinal_planner._stopgo_publish ->
# ADD IT HERE, or it evaporates in /dev/shm (test_stopgo_telemetry pins both directions).
STOPGO_TELE_KEYS = ("eng", "lAct", "e2eStop", "mpcA", "mpcStop", "stopHand", "stopHandWhy", "ssa",
                    "auto",   # autostart2pnw: which path started, why it ended, Ford's object distance
                    # fordgap2pnw: the truck's gap setting (1 to 4), whether it is valid now, and the T_FOLLOW in force (s)
                    "gapSet", "gapOk", "gapT", "stopNear", "follow", "fullStop",
                    "sonar")   # usshold3pnw: the front ultrasonic sensors of the Tesla
SA_TELE_KEYS = ("mode", "sl", "slRef", "ratio", "cap", "out", "vSet", "vCruise", "lastSet",
                "ovr", "eng", "polLatch", "polSupp", "polKey", "polAhead", "polTgt", "epLim", "noRst", "zoneTgt", "zoneN", "zoneLast",
                "icbmHold", "inst",
                # limitahead2pnw: the speed-limit look-ahead (shadow or live) -- see speedadjust _publish_status
                "laMode", "laNext", "laNextD", "laLive", "laN", "laTgt", "laPre", "laDs", "laD", "laMat", "laWhy", "laEvN",
                # fordtsr2pnw, teslalimit2pnw: the car's own speed limit vs the map -- see speedadjust _publish_status;
                # slWhy includes "region" (not a US state / position unknown: camera off), "holdExpired", "lookAhead"
                "slCam", "slCamSt", "slMap", "slSrc", "slWhy",
                # gashold2pnw: held speed, why the last hold ended -- see speedadjust _publish_status
                "gasHold", "gasHoldWhy")


def icbm_note_speedadjust(ep, sa_tele, limit_now) -> None:
  """sazoneset2pnw: fold this tick's posted limit and speedadjust's forwarded status (`sa_tele`, the "sa"-prefixed
  SA_TELE_KEYS dict) into the episode's restore bound. The ONE wiring point, shared by _icbm_step and the closed-loop
  tests so they cannot drift apart.
  "Proportional" = the driver has zone speeds on (speedadjust AutoSpeedReduce >= 2). A missing/unreadable mode is not
  evidence it is on: it falls back to limit + 5."""
  sa_tele = sa_tele or {}
  try:
    proportional = sa_tele.get("saMode") is not None and int(sa_tele.get("saMode")) >= 2
  except (TypeError, ValueError):
    proportional = False
  ep.note_limit(limit_now if limit_now is not None and limit_now > 0.0 else None, proportional)
  ep.note_sa_zone(sa_tele.get("saZoneTgt"), sa_tele.get("saZoneN"), sa_tele.get("saZoneLast"), limit_now,
                  sa_tele.get("saInst"))


def _wb_feed(ctl, car_state, now: float) -> None:
  """wheelbtnlog2pnw: feed each NEW carState's buttonEvents once (selfdrived re-passes CS_prev when no carState
  arrived, which would count a press twice). Telemetry only: a failure is logged and counted, never raised."""
  if getattr(ctl, "_wb", None) is None or car_state is ctl._wb_cs:   # stub built without __init__ / same message
    return
  ctl._wb_cs = car_state
  try:
    # str() of the capnp ButtonEvent.Type enum is the BARE name ("accelCruise") -- a log value, never compared
    ctl._wb.feed(now, [(str(b.type), b.pressed) for b in getattr(car_state, 'buttonEvents', ())])
  except Exception:
    ctl._wb_err += 1
    if ctl._wb_err % 1000 == 1:
      cloudlog.exception(f"wheelbtnlog2pnw: buttonEvents read failed ({ctl._wb_err}x) -- wb* fields miss presses")


def _wb_tele(ctl, now: float) -> dict:
  """wheelbtnlog2pnw: the driver's wheel-button fields for one record (tick, adopt or steer), over (previous one, now].

  carState.buttonEvents are fed every cycle in experimental_request. The rocker bits opendbc does not turn into
  ButtonEvents (PnwVehicle.wheel_rocker) come from card through the WheelRocker mem-param; their edges are merged
  by card's monotonic time (same system clock). An edge card published after the previous breadcrumb read the
  param but timed before that breadcrumb is counted HERE, so no press is lost between the two. When the car has
  a rocker and it cannot be read, wbRockWhy says why -- "no rocker press" is never faked."""
  if getattr(ctl, "_wb", None) is None:   # permissive test stub built without __init__; CESController.__init__ always sets it
    return {}
  since, ctl._wb_since = ctl._wb_since, now
  held, why, late = (), None, 0
  if ctl._veh.wheel_rocker:
    try:
      r = ctl.mem_params.get(WHEEL_ROCKER_PARAM, return_default=True) if ctl.mem_params is not None else None
      if ctl.mem_params is None:
        why = "no /dev/shm param store in this process"
      elif r is None:
        why = "WheelRocker never published: card's rocker reader is not running, or its publish is failing (see card log)"
      else:
        for t, name in r["edges"]:
          if t > ctl._wb_rock_t:
            ctl._wb.edges.append((t, name))
            ctl._wb_rock_t = t
            late += t <= since
        held = r["held"]
    except Exception as e:
      why = f"WheelRocker read failed: {type(e).__name__}: {e}"
  out = ctl._wb.fields(now, since, held)
  out["wbN"] += late
  if why:
    out["wbRockWhy"] = why
  if ctl._wb_err:
    out["wbErr"] = ctl._wb_err
  return out


def _ww_tele(ctl) -> dict:
  """wheelweight2pnw: wwSide/wwOffSide/wwOff/wwTq from selfdrived's wheel-weight detector, which selfdrived attaches as
  `ctl.wheel_weight`. No fields on a car without the capability (None)."""
  ww = getattr(ctl, "wheel_weight", None)
  return ww.tele() if ww is not None else {}


def _ww_pricing(ctl):
  """wheelweight2pnw stage 2: (offset side, offset deg, VehicleModel) for the curve brain while the learned angle offset points left or
  right (the detector's off_side; the clamp takes the offset whatever its cause, drives/2026-10-27/tesla-us34-corvallis), else None
  (offset small, unknown, no detector, or no vehicle model on this car)."""
  ww, vm = getattr(ctl, "wheel_weight", None), getattr(ctl, "_ww_vm", None)
  if ww is None or vm is None or ww.off_side not in ("left", "right") or ww.off is None:
    return None
  return ww.off_side, ww.off, vm


def _rhold_tele(ctl) -> dict:
  """restorehold2pnw: the two telemetry fields, from ONE builder for both the overlay feed and the ces_events record
  (the CURVELEAD_TELE_KEYS lesson: two hand-written copies drift). icbmRHold = the source holding the restore right
  now ("poly"/"vis"/"poly+vis"), None when no restore is held; icbmRHoldV = the speed (m/s) a held restore may rise
  to right now; icbmRHoldA = the predicted lateral accel (m/s^2) at the
  restore's target speed, None when no episode ceiling was there to evaluate against."""
  a = getattr(ctl, "_icbm_rhold_a", None)
  ep = getattr(ctl, "_icbm_ep", None)
  held = bool(getattr(ctl, "_icbm_rhold_on", False))
  lim = ep.ahead_limit() if held and ep is not None and hasattr(ep, "ahead_limit") else None
  return {"icbmRHold": getattr(ctl, "_icbm_rhold_src", None) if held else None,
          "icbmRHoldA": round(float(a), 2) if isinstance(a, (int, float)) and math.isfinite(a) else None,
          # the speed a held restore may rise to right now (m/s): max(held speed, the curve's safe speed)
          "icbmRHoldV": round(float(lim), 2) if isinstance(lim, (int, float)) and math.isfinite(lim) else None}


def _icbm_rhold_blind(ctl, why) -> None:
  """restorehold2pnw F3 (Fable, Rule 2): change-only event when a RUNNING restore cannot evaluate the curve ahead
  ("noGeom": no measurable polyline ahead and no vision; "badInput": no valid target speed). `why` None = not blind."""
  was = getattr(ctl, "_icbm_rhold_blind_why", None)
  if why is not None and why != was:
    cloudlog.event("ces_icbm_restore_hold", state="blind", why=why, stock_set=getattr(ctl, "_stock_set", None))
  ctl._icbm_rhold_blind_why = why


def _icbm_rhold_note(ctl, now, src) -> None:
  """restorehold2pnw: change-only log of a restore held for the curve ahead, and the telemetry source.

  "hold"    the restore is being held (src "poly"/"vis", the predicted lateral accel at the restore's target, the
            speed it is held at);
  "release" the curve ahead read clear and the restore carries on toward the ceiling;
  "ended"   the episode ended WHILE held -- the restore window ran out, a pedal / ACC off / a set change aborted it,
            or a new cap took over. The set stays where it was held; nothing is restored after this, so it is said
            out loud rather than left to look like an idle episode.
  A module function taking the controller, for the same reason as _curvelead_clear: the ICBM tests bind _icbm_step
  onto bare stubs, and a missing method would be swallowed by _icbm_step's except as a silent ICBM outage."""
  ep = getattr(ctl, "_icbm_ep", None)
  held = ep is not None and ep.phase == "restore" and getattr(ep, "ahead_cap", None) is not None
  was = bool(getattr(ctl, "_icbm_rhold_on", False))
  if held and not was:
    ctl._icbm_rhold_t0 = now
    a = getattr(ctl, "_icbm_rhold_a", None)
    cloudlog.event("ces_icbm_restore_hold", state="hold", src=src or getattr(ctl, "_icbm_rhold_src", None),
                   a=round(a, 2) if a is not None else None, ceiling=round(ep.ceiling, 2),
                   held_at=round(ep.ahead_cap, 2), stock_set=getattr(ctl, "_stock_set", None))
  elif was and not held:
    t0 = getattr(ctl, "_icbm_rhold_t0", None)
    cloudlog.event("ces_icbm_restore_hold", state="release" if ep is not None and ep.phase == "restore" else "ended",
                   phase=getattr(ep, "phase", None), held_s=round(now - t0, 1) if t0 is not None else None,
                   stock_set=getattr(ctl, "_stock_set", None))
    ctl._icbm_rhold_src = None
  ctl._icbm_rhold_on = held


class IcbmEpisode:
  """Cap -> clear -> RESTORE -> done state machine (pure, unit-tested; owned by CESController).

  DEC remains the rule for CAPS. The restore phase ONLY returns the stock set speed to the driver's
  OWN latched set (the ceiling ICBM itself latched when the first cap of the episode engaged) —
  restore ONLY what ICBM took, never fight the driver:
    - the ceiling is latched exclusively by an ICBM cap engaging (a driver-lowered set never arms it)
    - a restore never publishes a target above the latched ceiling
    - HARD ABORTS (reset -> silent -> executor stale-stops): driver gas/brake; stock ACC off;
      window expiry (ICBM_RESTORE_WINDOW_S); reaching the ceiling; the stock set moving in a way
      our taps can't explain (any decrease, or a rise faster than the executor tap cadence);
      a NEW cap engaging — DEC ALWAYS WINS: the restore episode is cancelled entirely and a fresh
      cap episode latches at the CURRENT set (after a partial restore the new ceiling is the
      partially-restored speed, never the old higher one — conservative on purpose)
    - if the driver lowered the set below anything we commanded during the cap phase, the episode
      ends WITHOUT any restore (their intent, not ours).
  The executor enforces its own independent envelope on top (ceiling clamp, stale heartbeat,
  cruise/override gates, RestoreGuard human-detection latch)."""

  def __init__(self, window_s: float = ICBM_RESTORE_WINDOW_S, clear_delay_s: float = ICBM_RESTORE_DELAY_S):
    self.latch_limit = None             # sazoneset2pnw (also cleared in reset()): limit at ceiling latch
    self.zone_cap = None                # sazoneset2pnw: STICKY stale-ceiling restore cap (m/s)
    self.zone_why = None                # sazoneset2pnw: "prop" / "limit5" / "saZone" / None
    self.zone_n0 = None                 # sazoneset2pnw (also cleared in reset()): speedadjust's zone count at latch
    self._sa_zone_n_idle = None         # ...as last read while idle; deliberately NOT cleared by reset()
    self._sa_restart_logged = False     # zonefollow2pnw (also cleared in reset())
    self._sa_inst0 = None               # zonefollow2pnw (also cleared in reset()): speedadjust's instance at latch
    self._sa_inst_idle = None           # ...as last read while idle; NOT cleared by reset()
    self._window_s = window_s
    self._clear_delay_s = clear_delay_s
    self.phase = "idle"                 # idle | cap | restore | gas (terwilliger2pnw: suspended by a gas press)
    self.ceiling = None                 # driver's own set (m/s), latched while an episode is active
    # icbmratchet2pnw: THREE distinct trackers, deliberately not conflated (Gemini review catch,
    # round 2 — a single "_min_target that's both the outlier-gating baseline AND whatever we most
    # recently acted on" let one bad engage tick poison the baseline for the rest of the episode):
    #   _min_target      lowest CONFIRMED target — the baseline future ticks are outlier-tested
    #                    against. Only updated when a value is genuinely accepted/confirmed, NEVER
    #                    from the bare, unconfirmed engage action alone.
    #   _committed_target the value currently being published/acted on (may rise; not confirmed-only)
    #                    — used as the "held" fallback during a pending window so a genuinely
    #                    consistent (if not yet confirmed) engage doesn't flicker back to v_set.
    #   _min_published   lowest value EVER published this episode, a plain running min (mirrors the
    #                    ORIGINAL pre-fix _min_target semantics exactly) — feeds the restore-
    #                    eligibility driver-lower-guard below, which cares about anything the
    #                    executor might actually have tapped toward, confirmed or not.
    self._min_target = None
    self._committed_target = None
    self._min_published = None
    # a candidate that would drop the ratchet by more than an outlier-sized step in one tick,
    # awaiting confirmation (see _ratchet_confirm) before it is adopted/published.
    self._pending_low_target = None
    self._pending_low_t0 = None         # monotonic time the pending candidate was first seen
    # icbmratchet2pnw: when the CURRENT ceiling was (re)latched at engage (Gemini review catch) — an
    # engage that goes silent again before this proves itself for ICBM_RATCHET_CONFIRM_S is treated
    # as unconfirmed noise, not a real curve; see step()'s clear-debounce entry.
    self._engage_t0 = None
    self._t0 = None                     # restore start (monotonic)
    self._clear_t0 = None               # first tick the curve was clear while capping (debounce)
    self._hold_set0 = None              # stock set snapshot at hold entry (movement = human)
    self._last_stock = None
    self._last_t = None
    # icbmmapfirst2pnw: where the binding candidate was when it last bound — a candidate that clears
    # while CLOSE to us was PASSED (apex behind -> early restore); one that clears while far ahead
    # was a detection dropout (keep the full flicker-proof debounce).
    self._last_cap_dist = None
    self._last_cap_vego = 0.0
    self._apex_passed = False
    self._late_tap_set = None           # the ONE absorbed late-tap baseline (anchored, never walked)
    self.ahead_cap = None               # restorehold2pnw (also cleared in reset()): speed a restore is held at
    self.ahead_vsafe = None             # restorehold2pnw: lowest safe speed of the curve ahead seen in this hold
    self._ahead_clear_t0 = None         # restorehold2pnw: first tick the curve ahead read clear while held
    self._bind_ref = None               # restorehold2pnw (c): binding reference of a cap that CARRIED the ceiling
    self._rcap_late_until = None        # restorehold2pnw F1: late-tap grace deadline at a mid-climb hold snapshot
    self._last_inc_t = None             # restorehold3pnw: when a restore tick last published "inc" (monotonic)
    # terwilliger2pnw: a driver GAS press suspends the episode instead of ending it (see _gas_hold). Also cleared in
    # reset(); `gas_res` is deliberately NOT (telemetry: the latest outcome, until the next ceiling latches).
    self._gas_t0 = None                 # monotonic start of the running gas suspension (None = not suspended)
    self._gas_set0 = None               # stock set when the gas went down: any unexplained move = the driver's set
    self._gas_absorbed = False          # our own last SET- tap landing late has been absorbed once
    self._after_gas = False             # this episode resumed after a gas press (the restore is labelled afterGas)
    self.restore_why = None             # "curve" / "afterGas" while in the restore phase (icbmRestoreWhy)
    self.gas_res = None                 # "hold" / "resumed" / "no:<why>" -- latest gas-resume outcome (icbmGas)
    self._dbr_t0 = None                 # icbmdbraise2pnw (also cleared in reset()): when the DB raise last became eligible
    self._hold_up_base = None           # icbmdbraise2pnw (also cleared in reset()): set at the clear snapshot while a raise tap was in flight
    self._dbr_prev = None               # icbmdbraise2pnw: last tick's bound (the published raise is the min of two ticks)
    self.db_raise = None                # icbmdbraise2pnw: "wait" / "acted" / "capped" / "noLimit" / "gas" / None (icbmDbRaise)

  def reset(self) -> None:
    self.phase = "idle"
    self.ceiling = None
    self._min_target = None
    self._committed_target = None
    self._min_published = None
    self._pending_low_target = None
    self._pending_low_t0 = None
    self._engage_t0 = None
    self._t0 = None
    self._clear_t0 = None
    self._hold_set0 = None
    self._last_stock = None
    self._last_t = None
    self._last_cap_dist = None
    self._last_cap_vego = 0.0
    self._apex_passed = False
    self._late_tap_set = None
    self._rcap_hold_set = None          # icbmrestorecap2pnw: stock set when the posted-limit hold began
    self.latch_limit = None             # sazoneset2pnw: debounced posted limit when the ceiling latched
    self.zone_cap = None                # sazoneset2pnw: STICKY stale-ceiling restore cap (m/s), only lowered
    self.zone_why = None                # sazoneset2pnw: "prop" / "limit5" / "saZone" / None
    self.zone_n0 = None                 # sazoneset2pnw: speedadjust's zone count when this episode began
    self._sa_restart_logged = False     # zonefollow2pnw: one error per episode
    self._sa_inst0 = None               # zonefollow2pnw: speedadjust's instance when this episode began
    self.ahead_cap = None               # restorehold2pnw
    self.ahead_vsafe = None             # restorehold2pnw
    self._ahead_clear_t0 = None         # restorehold2pnw
    self._bind_ref = None               # restorehold2pnw (c)
    self._rcap_late_until = None        # restorehold2pnw F1
    self._last_inc_t = None             # restorehold3pnw
    self._gas_t0 = None                 # terwilliger2pnw
    self._gas_set0 = None
    self._gas_absorbed = False
    self._after_gas = False
    self.restore_why = None
    self._dbr_t0 = None                 # icbmdbraise2pnw
    self._dbr_prev = None
    self.db_raise = None
    self._hold_up_base = None

  @property
  def bind_ceiling(self):
    """restorehold2pnw (c): the reference a cap's candidates are judged against. Normally the latched ceiling. For a
    cap that interrupted a HELD restore and carried the original ceiling (see _carry_on_cap) it is the set at that
    moment -- exactly what the ceiling used to be re-latched to -- so whether and where every curve binds, and so every
    SET- tap, is unchanged by the carry. Only what the restore gives back afterwards changes."""
    return self._bind_ref if self._bind_ref is not None else self.ceiling

  def ahead_limit(self):
    """restorehold2pnw: the speed a held restore may rise to right now -- max(held speed, safe speed of the curve
    ahead), or None when no hold is in force."""
    if self.ahead_cap is None:
      return None
    return self.ahead_cap if self.ahead_vsafe is None else max(self.ahead_cap, self.ahead_vsafe)

  def _ahead_bound(self, now, hold_ahead, stock_set, v_ego, restore_cap, v_safe=None):
    """restorehold2pnw: fold the curve-ahead hold into the restore's cap. Returns the cap to hand _restore_target.

    On the first held tick the hold latches the truck's CURRENT speed, max(stock set, vEgo) rounded up to the tap grid:
    the floor below which a hold never parks the set, because holding the set alone would let a truck still slowing
    toward a tapped-down set keep slowing -- a decel the restore would not have caused. Latched ONCE, never re-derived
    from vEgo while held, so it cannot creep upward tap by tap.
    Above that floor the restore may still rise to the curve's safe speed `v_safe` (owner 2026-09-24: resume as fast
    as possible). The hold keeps the LOWEST v_safe seen since it began, so a noisy reading can raise the cap only by
    ending the hold (1 s clear debounce, ICBM_RESTORE_HOLD_CLEAR_S), never tick by tick. No v_safe -> hold at the floor.
    The cap only ever LOWERS what the restore may publish (min with restore_cap), and at the cap _restore_target goes
    silent: nothing here can produce a SET- or a target below the current set."""
    if hold_ahead:
      self._ahead_clear_t0 = None
      if self.ahead_cap is None:
        try:
          v = float(v_ego)
        except (TypeError, ValueError):
          v = 0.0                       # unreadable speed -> hold the set itself (stock_set is validated > 0)
        s = float(stock_set)
        # Rounded UP to the executor's tap grid above the set: the executor ignores a gap under its 0.6-tap deadband,
        # so a latch of exactly vEgo (set 51, vEgo 51.2) left the ACC to settle 0.2 mph lower -- a sub-tap decel the
        # restore would not have caused (replay, 2026-09-17 18:31:53). Up to one tap faster is still withheld accel.
        steps = math.ceil((v - s) / ICBM_EXEC_STEP_MS - 1e-6) if math.isfinite(v) and v > s else 0
        self.ahead_cap = s + steps * ICBM_EXEC_STEP_MS
      try:
        vs = float(v_safe) if v_safe is not None else None
      except (TypeError, ValueError):
        vs = None
      if vs is not None and math.isfinite(vs) and vs > 0.0:
        self.ahead_vsafe = vs if self.ahead_vsafe is None else min(self.ahead_vsafe, vs)
    elif self.ahead_cap is not None:
      if self._ahead_clear_t0 is None:
        self._ahead_clear_t0 = now
      if now - self._ahead_clear_t0 >= ICBM_RESTORE_HOLD_CLEAR_S:
        self.ahead_cap = None
        self.ahead_vsafe = None
        self._ahead_clear_t0 = None
    lim = self.ahead_limit()
    if lim is None:
      return restore_cap
    return lim if restore_cap is None or lim < restore_cap else restore_cap

  def _carry_on_cap(self, now, stock_set):
    """restorehold2pnw (c): a curve that binds during a HELD restore must not re-latch the restore's ceiling at the held
    speed -- after that curve the restore continues to the ORIGINAL ceiling (the driver's pre-episode set, still under
    the episode's zone caps). Returns the episode state to carry into the new cap, or None to re-latch as before.
    None whenever the driver has spoken since the last restore tick: the set moved in a way our own taps cannot
    explain (down at all, up faster than the tap cadence, or up while we were silent at a hold). A pedal or ACC off
    never reaches here -- step() resets the episode first -- so in every such case the driver's value wins, as today."""
    if self.phase != "restore" or self.ahead_cap is None or self.ceiling is None or stock_set is None:
      return None
    # Fable (restorehold3pnw F1): the set has reached the ceiling -- the restore is complete, nothing left to carry.
    # Without this, the wider late-tap band could carry a ceiling BELOW the driver's set (63 carried over a set of 64).
    if stock_set >= self.ceiling - ICBM_RESTORE_DONE_TOL:
      return None
    if self._last_stock is not None:
      dt = max(now - (self._last_t if self._last_t is not None else now), 0.0)
      if (stock_set < self._last_stock - ICBM_RESTORE_DONE_TOL
          or stock_set > self._last_stock + ICBM_EXEC_STEP_MS * (dt / ICBM_TAP_PERIOD_S + 1.6)):
        return None
    hold0 = getattr(self, "_rcap_hold_set", None)
    # restorehold3pnw (Fable residual S3): inside a mid-climb hold's late-tap grace, up to ICBM_HOLD_LATE_TAPS of our
    # own taps may still land -- the same band step() applies. The strict one-tap tolerance here read them as the
    # driver, so a curve binding within 1.5 s of the hold re-latched the ceiling at the held set (75 -> 63).
    late_until = getattr(self, "_rcap_late_until", None)
    band = (ICBM_HOLD_LATE_TAPS * ICBM_EXEC_STEP_MS + ICBM_RESTORE_DONE_TOL
            if late_until is not None and now < late_until else ICBM_LATE_TAP_TOL)
    if hold0 is not None and stock_set > hold0 + band:
      return None
    return (self.ceiling, self.latch_limit, self.zone_cap, self.zone_why, self.zone_n0, self._sa_inst0,
            self._sa_restart_logged)

  def _db_raise(self, now, db_t, stock_set, limit_now, restore_cap, confirm_s=ICBM_RATCHET_CONFIRM_S):
    """icbmdbraise2pnw: the speed (m/s) a RUNNING cap may lift the stock set to this tick, or None. `db_t` is the curve DB's own
    target (min'd with the final cap) when the DB's raise/add is what binds, else None. Bounded by the episode ceiling C, the
    posted limit + ICBM_DB_RAISE_OVER_MS and the restore cap; must clear the set by one tap and hold for ICBM_RATCHET_CONFIRM_S
    (the published value is the lower of two ticks, so a single high tick never taps). The reason it is NOT acting is in
    self.db_raise (icbmDbRaise). A resumed-after-gas episode never raises: its driverSet guard would read our tap as the driver."""
    self.db_raise = None
    if db_t is None:
      self._dbr_t0 = self._dbr_prev = None
      return None
    if self._after_gas:
      self.db_raise = "gas"
      self._dbr_t0 = self._dbr_prev = None
      return None
    if limit_now is None or stock_set is None or self.ceiling is None:
      self.db_raise = "noLimit"          # Rule 2: an unknown limit is "no raise", said out loud
      self._dbr_t0 = self._dbr_prev = None
      return None
    bound = min(db_t, self.ceiling, limit_now + ICBM_DB_RAISE_OVER_MS, restore_cap if restore_cap is not None else db_t)
    if bound < stock_set + ICBM_RESTORE_DONE_TOL:
      self.db_raise = "capped" if db_t >= stock_set + ICBM_RESTORE_DONE_TOL else None
      self._dbr_t0 = self._dbr_prev = None
      return None
    if self._dbr_t0 is None:
      self._dbr_t0 = now
    out = bound if self._dbr_prev is None else min(bound, self._dbr_prev)
    self._dbr_prev = bound
    if now - self._dbr_t0 < confirm_s or out < stock_set + ICBM_RESTORE_DONE_TOL:   # icbmvisraise2pnw: vision confirms 1.0 s
      self.db_raise = "wait"
      return None
    self.db_raise = "acted"
    return out

  def _ratchet_confirm(self, now: float, cap_target: float, baseline: float) -> tuple:
    """icbmratchet2pnw: the robustness gate on the DOWNWARD ratchet. `baseline` is the reference an
    outlier-sized drop is measured against — self._min_target (the last CONFIRMED target) for an
    already-active cap episode, or the driver's own v_set for the very first tick of a fresh
    episode (there is no confirmed target yet; a Gemini/Fable review catch on the first version of
    this fix found that skipping confirmation entirely at engage let a single bad engage tick latch
    a ceiling/min_target that a subsequent immediate clear-and-reset (see step()'s clear-debounce
    handling of self._engage_t0) could not always undo before it reached the executor). Returns the
    target THIS tick should actually command/ratchet toward:
      - cap_target itself, immediately, when it is not an outlier-sized drop below `baseline` — the
        common case: flat, rising, or an ordinary small/gradual decrease. _min_target is updated
        (ratcheted down, never up; initialized on first use) exactly as before the fix.
      - the last CONFIRMED target (self._min_target, or `baseline` if nothing confirmed yet), while
        an outlier-sized drop is pending confirmation — never act on an unconfirmed low reading.
      - the pending candidate (the lowest value seen while it was pending), once an outlier-sized
        drop has persisted for >= ICBM_RATCHET_CONFIRM_S — a genuinely sustained lower target is
        adopted and _min_target ratchets down to it, same as the pre-fix behavior but proven, not
        assumed.
    A recovery back within the outlier band of `baseline` (checked every tick via the first branch)
    discards any pending candidate outright — a transient never gets a "grace" tap. A reading that
    ITSELF deviates from the currently-pending candidate by more than the outlier band (Gemini
    review catch: an extreme one-tick outlier landing inside an otherwise-legitimate pending window
    must not "hide" there and get adopted via the worst-seen min()) restarts the confirmation window
    at the new value instead of blending into the old one — noisy/unstable readings simply take
    longer to confirm, they never let one wild tick hijack a window opened by a different value.

    Returns (target, accepted): `accepted` is True only when `target` reflects THIS tick's own
    reading (immediate accept, or just-confirmed) -- False while holding at the last confirmed/
    baseline value during a pending window. The caller uses `accepted` to gate anything that should
    only trust an actually-acted-upon reading, e.g. the apex-passage distance snapshot (Fable review
    catch: an unconfirmed outlier's distance must not feed the early-restore decision)."""
    # held (published while pending): the CURRENT commitment, not the confirmed baseline -- a
    # genuinely consistent-but-unconfirmed engage must keep publishing its own value while it
    # confirms, not flicker back to `baseline` (which may be the driver's v_set, i.e. "uncapped").
    held = self._committed_target if self._committed_target is not None else baseline
    if cap_target >= baseline - ICBM_RATCHET_OUTLIER_DROP_MS:
      self._pending_low_target = None
      self._pending_low_t0 = None
      self._min_target = cap_target if self._min_target is None else min(self._min_target, cap_target)
      return cap_target, True
    # outlier-sized drop vs baseline: hold at the last confirmed (or baseline) value until this (or
    # a lower) reading persists ICBM_RATCHET_CONFIRM_S. Track the WORST (lowest) value seen among
    # readings CONSISTENT with each other during the window — conservative on purpose (never less
    # braking than warranted), consistent with the rest of the file's reduce-only bias.
    if (self._pending_low_t0 is None
        or abs(cap_target - self._pending_low_target) > ICBM_RATCHET_OUTLIER_DROP_MS):
      self._pending_low_target = cap_target
      self._pending_low_t0 = now
      return held, False
    self._pending_low_target = min(self._pending_low_target, cap_target)
    if now - self._pending_low_t0 >= ICBM_RATCHET_CONFIRM_S:
      confirmed = self._pending_low_target
      self._min_target = confirmed
      self._pending_low_target = None
      self._pending_low_t0 = None
      return confirmed, True
    return held, False

  def note_limit(self, limit_now, proportional: bool) -> None:
    """sazoneset2pnw: fold this tick's posted limit into the episode's STICKY zone cap. Call once per tick
    BEFORE step(). Only lowers self.zone_cap and never touches self.ceiling: the ceiling is the reference a
    curve's binding is judged against during the cap phase, and lowering it there could make a real curve
    stop binding mid-approach. The cap only ever limits the RESTORE (step's restore_cap).
    terwilliger2pnw: also while suspended by a gas press -- a limit that drops while the driver is on the power
    still bounds the restore that follows."""
    if self.phase not in ("cap", "restore", "gas") or self.ceiling is None:
      return
    cap, why = C.icbm_stale_zone_cap(self.ceiling, self.latch_limit, limit_now, proportional)
    if cap is not None and (self.zone_cap is None or cap < self.zone_cap):
      self.zone_cap, self.zone_why = cap, why

  def note_sa_zone(self, zone_tgt, zone_n, zone_last, limit_now=None, inst=None) -> None:
    """sazoneset2pnw (Fable review, measured): bound the RESTORE by speedadjust's zone speed when a zone set was in
    progress during this episode or BEGAN during it. A curve overlapping a zone entry latches the pre-zone set as
    its ceiling, and the posted limit may already read low at the latch -- so icbm_stale_zone_cap sees nothing
    stale and the restore handed back 75 mph in a 45 zone, permanently. Inputs are speedadjust's forwarded status
    (~1 Hz): zoneTgt (in progress, else None), zoneN (zone episodes opened), zoneLast (the latest one's target).
    zoneN catches a zone that opened and completed between two reads -- which happens when our own taps already
    had the set below the zone speed. Same contract as note_limit: call before step(); only lowers zone_cap;
    never touches the ceiling. An unreadable count at the start only loses the completed-zone case, logged via
    icbmZoneWhy never becoming "saZone"; an in-progress zone still binds. Also runs while suspended by a gas press."""
    def _pos(x):
      try:
        x = float(x)
      except (TypeError, ValueError):
        return None
      return x if math.isfinite(x) and x > 0.0 else None
    try:
      n = int(zone_n) if zone_n is not None else None
    except (TypeError, ValueError):
      n = None
    if self.phase not in ("cap", "restore", "gas") or self.ceiling is None:
      self._sa_zone_n_idle, self._sa_inst_idle = n, inst
      return
    if self.zone_n0 is None:
      self.zone_n0 = self._sa_zone_n_idle if self._sa_zone_n_idle is not None else n
    if self._sa_inst0 is None:
      self._sa_inst0 = self._sa_inst_idle if self._sa_inst_idle is not None else inst
    bound, why = _pos(zone_tgt), "saZone"
    if inst is not None and self._sa_inst0 is not None and inst != self._sa_inst0:
      # zonefollow2pnw (Fable review): speedadjust (plannerd) RESTARTED during this episode -- its zone count and last
      # target are gone, so a zone that ran just before the restart is invisible (measured: 73-75 mph in a 45 zone).
      # Unless this episode already holds a bound (a zone speed seen before the restart stays valid), fall back to the
      # limit + 5 backstop.
      lim = _pos(limit_now) if self.zone_cap is None else None
      if lim is not None and (bound is None or lim + C.ICBM_RESTORE_LIMIT_MARGIN_MS < bound):
        bound, why = lim + C.ICBM_RESTORE_LIMIT_MARGIN_MS, "saRestart"
      if not self._sa_restart_logged:
        self._sa_restart_logged = True
        cloudlog.error("icbm: speedadjust restarted mid-episode; restore capped at "
                       + (f"{bound:.2f} m/s ({why})" if bound is not None else
                          f"the bound it already had ({self.zone_why})" if self.zone_cap is not None else
                          "NOTHING -- posted limit unknown"))
    elif bound is None and n is not None and self.zone_n0 is not None and n != self.zone_n0:
      bound = _pos(zone_last)
    if bound is not None and (self.zone_cap is None or bound < self.zone_cap):
      self.zone_cap, self.zone_why = bound, why

  def _restore_target(self, stock_set, restore_cap, now=None, absorb=False):
    """The restore's publish for this tick: (target, "inc"), or (None, None) to HOLD silently.

    icbmrestorecap2pnw (driver report 2026-09-13 15:46 PT): restore used to return the latched
    ceiling unconditionally -- the set from BEFORE the curve -- so a curve that ended as the truck
    entered a 25 mph zone restored the set to 60 there, over 13 s, with the limit reading 25 the whole
    time. The cap bounds what "giving back what the curve took" may mean on the road the truck is now
    on. Holding (rather than ending) at the cap keeps the episode alive so a rising limit can resume
    it; the existing restore window still bounds how long that can last, so after a long low zone the
    set is simply left at the cap for the driver to raise.

    restorehold2pnw F1: `absorb` (the curve-ahead hold is the binding cap and we pressed SET+ within the late-tap grace)
    opens a late-tap grace window at the snapshot; step() absorbs up to ICBM_HOLD_LATE_TAPS of our own in-flight taps
    in it, then re-anchors once.
    """
    target = self.ceiling
    if restore_cap is not None:
      try:
        cap = float(restore_cap)
      except (TypeError, ValueError):
        cap = None
      if cap is not None and cap == cap and cap > 0.0 and cap < target:
        target = cap
        if stock_set is not None and stock_set >= target - ICBM_RESTORE_DONE_TOL:
          if getattr(self, "_rcap_hold_set", None) is None:
            self._rcap_hold_set = stock_set   # snapshot: from here nothing of OURS moves the set
            self._rcap_late_until = (now + ICBM_LATE_TAP_GRACE_S) if (absorb and now is not None) else None
          return None, None             # AT the posted-limit cap: hold, keep the episode
    self._rcap_hold_set = None          # publishing again -> the snapshot no longer applies
    self._rcap_late_until = None
    return target, "inc"

  def _gas_note(self, state, why=None, stock_set=None) -> None:
    """terwilliger2pnw: change-only log of the gas-resume path (one event per transition, never per tick)."""
    self.gas_res = state if why is None else f"no:{why}"
    cloudlog.event("ces_icbm_gas_resume", state=state, why=why, stock_set=stock_set,
                   ceiling=round(self.ceiling, 2) if self.ceiling is not None else None)

  def _gas_decline(self, why, stock_set) -> None:
    """End a gas-suspended (or resumed-but-not-yet-restoring) episode WITHOUT a restore, and say why."""
    self._gas_note("declined", why, stock_set)
    gas_res = self.gas_res
    self.reset()
    self.gas_res = gas_res

  def _gas_moved(self, now, stock_set):
    """terwilliger2pnw: the stock set moved in a way our executor cannot explain since the gas went down -> the
    driver has taken the set speed over (SET+ / SET- / RES; a Ford SET while overriding sets the current speed).
    The executor never presses while a pedal is down, so the ONLY movement of ours is the final SET- tap of the cap
    phase landing late (~1 s report lag): absorbed once, within ICBM_LATE_TAP_GRACE_S, at most ICBM_LATE_TAP_TOL."""
    if stock_set is None or stock_set <= 0.0:
      return "noSet"
    d = stock_set - self._gas_set0
    if d > ICBM_RESTORE_DONE_TOL:
      return "driverSet"
    if d < -ICBM_RESTORE_DONE_TOL:
      if not self._gas_absorbed and self._gas_t0 is not None and now - self._gas_t0 <= ICBM_LATE_TAP_GRACE_S \
         and -d <= ICBM_LATE_TAP_TOL:
        self._gas_set0, self._gas_absorbed = stock_set, True
        return None
      return "driverSet"
    if stock_set >= self.ceiling - ICBM_RESTORE_DONE_TOL:
      return "atCeiling"
    return None

  def _restore_abort(self, why, stock_set) -> None:
    """reset() for a restore the driver interrupted. A resumed-after-gas restore (terwilliger2pnw) also says so."""
    if self.restore_why == "afterGas":
      self._gas_note("ended", why, stock_set)
      gas_res = self.gas_res
      self.reset()
      self.gas_res = gas_res
      return
    self.reset()

  def _rearm_cap(self) -> None:
    """terwilliger2pnw: put the episode back at the START of its cap phase, keeping the ceiling, its road (zone caps,
    latch limit, speedadjust identity) and the ratchet's history (_min_target / _min_published, which feed the
    driver-lower guard). Every clear/restore timer and snapshot is dropped, so the curve must be seen clear afresh
    (full debounce, in-curve deferral, set-movement snapshot) before a restore may begin -- the ordinary path."""
    self.phase = "cap"
    self._clear_t0 = None
    self._engage_t0 = None
    self._hold_set0 = None
    self._late_tap_set = None
    self._pending_low_target = None
    self._pending_low_t0 = None
    self._last_cap_dist = None
    self._last_cap_vego = 0.0
    self._apex_passed = False
    self._t0 = None
    self._last_stock = None
    self._last_t = None
    self._rcap_hold_set = None
    self._rcap_late_until = None
    self.ahead_cap = None
    self.ahead_vsafe = None
    self._ahead_clear_t0 = None
    self._last_inc_t = None
    self.restore_why = None

  def _gas_hold(self, now, stock_set) -> bool:
    """terwilliger2pnw (owner 2026-09-24, "yes restore"): one tick with the ACCELERATOR alone down and stock ACC still
    engaged. True = the episode is (still) suspended; False = it ends exactly as before (logged when it had a ceiling).

    Terwilliger, 12:36:13.5 PT: a gas press mid-curve hard-aborted the episode, the set sat at 48 (ICBM's cap) for 44 s
    on open road, and the driver pressed SET+ 14 times. Now the pre-curve ceiling is KEPT through the press; once the
    gas lifts the episode re-enters its cap phase and the ordinary restore follows, with every restore guard.
    Declined (the episode ends, no restore, as before): the set was moved by the driver, it is already at/above the
    ceiling, or the press outlasts C.ICBM_GAS_RESUME_MAX_S (120 s, gaswin2pnw). A brake or ACC off is handled by the caller (ends everything)."""
    if self._gas_t0 is None:
      if self.phase not in ("cap", "restore") or self.ceiling is None:
        return False                    # no episode: exactly as before
      if stock_set is None or stock_set <= 0.0 or stock_set >= self.ceiling - ICBM_RESTORE_DONE_TOL:
        self._gas_decline("atCeiling" if stock_set is not None and stock_set > 0.0 else "noSet", stock_set)
        return False
      self._rearm_cap()
      # its OWN phase: to the candidate logic in _icbm_step an episode suspended by the gas is NOT a running cap (as it
      # was not before this change, when the press ended it) -- no running-cap gates (behindrun2pnw's mapPassedRun,
      # the stale-GPS hold, the cap's bind ceiling) act while the driver is on the power.
      self.phase = "gas"
      self._gas_t0, self._gas_set0, self._gas_absorbed = now, float(stock_set), False
      self._after_gas = False
      self._gas_note("hold", None, stock_set)
      return True
    why = self._gas_moved(now, stock_set) or ("gasLong" if now - self._gas_t0 > C.ICBM_GAS_RESUME_MAX_S else None)
    if why is not None:
      self._gas_decline(why, stock_set)
      return False
    return True

  def step(self, now, cap_target, v_set, stock_set, stock_on, driver_pedal,
           cap_dist=None, v_ego=0.0, in_curve=False, restore_cap=None, limit_now=None, hold_ahead=False,
           hold_vsafe=None, gas_resume=False, driver_gas=False, db_raise_t=None,
           raise_confirm_s=ICBM_RATCHET_CONFIRM_S):
    """One brain tick (~4 Hz). All inputs SI primitives; cap_target is the (penalty-applied) cap
    from icbm_curve_target or None. Returns (publish_target or None, direction 'dec'/'inc'/None).

    icbmmapfirst2pnw optional inputs (defaults keep the pre-mapfirst behavior identical):
      cap_dist  distance (m) of the binding candidate this tick (None/inf = unknown) — feeds the
                apex-passage detection for the EARLY restore (curve provably behind -> 1 s debounce
                instead of 3 s);
      v_ego     current speed (m/s), for the apex-passage window;
      in_curve  vehicle currently lateral-loaded (icbm_in_curve): a restore may not BEGIN and a
                running restore PAUSES (silent — executor stale-stops — WITHOUT resetting, so it
                resumes when the load clears) while True. Never raise the set mid-curve. All abort
                guards stay live throughout.

    icbmrestorecap2pnw optional input:
      restore_cap  absolute m/s the restore may not raise the set above (posted limit + the driver's
                   margin), or None = no cap. The restore target becomes min(ceiling, restore_cap).
                   At the cap the restore HOLDS silently -- it does not end -- so if the limit rises
                   within the restore window it follows back up toward the ceiling, never above
                   either. The executor already clamps target <= ceiling and presses inc only while
                   the set is below the TARGET, so a target below the ceiling needs no executor change.

    restorehold2pnw optional input:
      hold_ahead   the curve ahead is too sharp for the restore's target speed (icbm_restore_ahead_hold).
                   Read ONLY in the restore phase and at restore entry: the restore rises no further than
                   max(the truck's current speed, hold_vsafe) (see _ahead_bound) and resumes to the ceiling once it
                   reads clear for ICBM_RESTORE_HOLD_CLEAR_S. The cap phase ignores it: a cap binds, and taps SET-,
                   exactly as before. The one cap-side effect is (c): a cap that interrupts a HELD restore keeps the
                   original ceiling for the restore after it (_carry_on_cap). Default False = byte-identical.
      hold_vsafe   the curve's safe speed (m/s) from icbm_restore_ahead_hold; None = hold at the current speed.

    icbmdbraise2pnw optional input (None = the previous behaviour exactly):
      db_raise_t   m/s: this tick's target IS a curve-DB raise/add (not mapd's or vision's own number). A RUNNING cap then
                   returns (bound, "inc") instead of its dec-only target once the raise reads stable -- see _db_raise.
      raise_confirm_s  s that raise must read stable (icbmvisraise2pnw: a VISION raise passes ICBM_VIS_RAISE_CONFIRM_S).

    terwilliger2pnw optional inputs (defaults = the previous behaviour exactly):
      gas_resume   the car resumes an episode after a driver gas press (PnwVehicle.lightning_curve_slow);
      driver_gas   the pedal down this tick is the ACCELERATOR alone (driver_pedal True, brake up).
                   With both, a gas press SUSPENDS the episode (_gas_hold) instead of ending it; the brake, ACC off,
                   a driver set change or a set already at the ceiling still end it with no restore."""
    if v_set is None or v_set <= 0.0:
      if self._gas_t0 is not None or self._after_gas:
        self._gas_decline("noVSet", stock_set)
      self.reset()                      # no valid driver set -> hands off everything
      return None, None
    if not stock_on or driver_pedal:
      if gas_resume and stock_on and driver_gas and self._gas_hold(now, stock_set):
        # suspended: a cap present right now is still FORWARDED exactly as before (dec-only; the executor never
        # presses while a pedal is down), and nothing else is published
        return (float(cap_target), "dec") if cap_target is not None else (None, None)
      if self._gas_t0 is not None or self._after_gas:
        # the brake or ACC off during/after a suspension: everything ends, exactly as before -- and says so
        self._gas_decline("accOff" if not stock_on else "brake" if not driver_gas else "pedal", stock_set)
      # Gemini adversarial catch (ACC off/on survival): ANY pedal press or ACC-off in ANY phase
      # kills the episode entirely — no episode may exist while the driver is braking/gassing or
      # the ACC is disengaged. A cap present right now is still FORWARDED (dec-only; the executor
      # independently gates presses on cruise/pedals), but WITHOUT an episode/latch: when
      # conditions return, the next cap tick starts a FRESH episode latched at the THEN-current
      # set — so a post-brake re-engage at a lower set can never be "restored" to the old ceiling.
      self.reset()
      if cap_target is not None:
        return cap_target, "dec"
      return None, None
    if self._gas_t0 is not None:
      # terwilliger2pnw: the gas lifted. Resume the episode at the start of its cap phase (_rearm_cap ran when the
      # press began) unless the driver took the set over while pressing; either way the tick proceeds normally.
      why = self._gas_moved(now, stock_set)
      if why is not None:
        self._gas_decline(why, stock_set)
      else:
        self._gas_t0 = None
        self._after_gas = True
        self.phase = "cap"              # back at the start of the cap phase (_rearm_cap cleared its timers)
        self._gas_note("resumed", None, stock_set)
    elif self._after_gas and self.phase == "cap" and stock_set is not None and self._gas_set0 is not None \
         and stock_set > self._gas_set0 + ICBM_RESTORE_DONE_TOL:
      # after the lift, still before the restore: the cap phase only ever taps DOWN, so a rise is the driver (SET+/RES)
      # restoring it himself -- never restore past him.
      self._gas_decline("driverSet", stock_set)
    if cap_target is not None:
      cap_target = float(cap_target)
      # DEC ALWAYS WINS. A cap during RESTORE cancels the restore episode entirely and re-latches
      # at the CURRENT set; a cap during CAP just continues the episode (ceiling untouched).
      fresh = self.phase != "cap"
      if self.phase != "cap":
        carry = self._carry_on_cap(now, stock_set)   # restorehold2pnw (c): read BEFORE reset() wipes it
        self.reset()
        self.gas_res = None               # terwilliger2pnw: a new episode -- the last gas outcome no longer applies
        self.phase = "cap"
        self.ceiling = float(v_set)
        # sazoneset2pnw: remember which road this ceiling belongs to (None/0 = limit unknown at latch)
        try:
          self.latch_limit = float(limit_now) if limit_now is not None and float(limit_now) > 0.0 else None
        except (TypeError, ValueError):
          self.latch_limit = None
        if carry is not None:
          # restorehold2pnw (c): keep the ORIGINAL ceiling and its road (zone caps, speedadjust identity); candidates
          # are still judged against the current set (bind_ceiling), so every cap decision is exactly as before.
          (self.ceiling, self.latch_limit, self.zone_cap, self.zone_why, self.zone_n0, self._sa_inst0,
           self._sa_restart_logged) = carry
          self._bind_ref = float(v_set)
        self._engage_t0 = now             # icbmratchet2pnw: see the clear-debounce handling below
        # icbmratchet2pnw (Gemini review catch, round 2): run the engage tick through the SAME
        # confirmation bookkeeping as any later tick (baseline = v_set, nothing confirmed yet) so a
        # bad first reading can NEVER become the episode's permanent _min_target/baseline just
        # because it happened first — that previously let a LATER, unrelated glitch slip through
        # ungated by comparing against a tainted floor (exploit: glitch engages low, a real curve's
        # correct value arrives on the very next tick with no clear in between — the _engage_t0
        # guard below only fires on a clear, so it alone could not catch this). We still ACT on
        # (publish/tap toward) the engage tick's own reading immediately below — bounded to at most
        # one executor tap's worth of impact at the real ~0.25 s cadence — but _min_target itself is
        # left exactly where this bookkeeping call leaves it (None, unless the engage value is
        # already within the outlier band of v_set, in which case it's legitimately trustworthy
        # immediately, same as any other small/ordinary drop).
        self._ratchet_confirm(now, cap_target, float(v_set))
        publish_target, accepted = cap_target, True
      else:
        # icbmratchet2pnw: an outlier-sized single-tick drop is held pending confirmation instead
        # of ratcheting (and publishing) immediately — see _ratchet_confirm / the constants above.
        # baseline: the last CONFIRMED target, or (nothing confirmed yet — a fresh episode whose
        # very first tick was itself never validated) the driver's current set.
        baseline = self._min_target if self._min_target is not None else float(v_set)
        publish_target, accepted = self._ratchet_confirm(now, cap_target, baseline)
      # icbmratchet2pnw: track what we actually published — as the pending-hold fallback (so a
      # genuinely consistent-but-unconfirmed engage doesn't flicker back to v_set while it confirms)
      # and as the running worst-case-published (for the driver-lower-guard below), independently of
      # the CONFIRMED `_min_target` baseline — see the three fields' docstrings in __init__.
      self._committed_target = publish_target
      self._min_published = (publish_target if self._min_published is None
                              else min(self._min_published, publish_target))
      self._clear_t0 = None             # curve (re)bound: reset the clear debounce
      up = None if fresh else self._db_raise(now, None if db_raise_t is None else min(db_raise_t, cap_target),
                                             stock_set, limit_now, restore_cap, raise_confirm_s)
      # icbmmapfirst2pnw: remember where the binding candidate sits — used at clear to tell
      # "passed the curve" (early restore) from "detection dropout" (full debounce).
      # icbmratchet2pnw (Fable review catch): only snapshot from a CONFIRMED/accepted reading — an
      # unconfirmed, still-pending outlier's distance must not feed the apex-passage/early-restore
      # decision (it was never acted on, so the truck's actual position relative to it is moot).
      if accepted:
        try:
          self._last_cap_dist = float(cap_dist) if (cap_dist is not None and cap_dist == cap_dist
                                                    and cap_dist != float('inf')) else None
          self._last_cap_vego = max(float(v_ego), 0.0)
        except (TypeError, ValueError):
          self._last_cap_dist = None
          self._last_cap_vego = 0.0
      if up is not None:
        self._last_inc_t = now            # icbmdbraise2pnw: our SET+ taps are in flight for the set-report lag (see the clear block)
        return up, "inc"
      return publish_target, "dec"

    self._dbr_t0 = self._dbr_prev = self.db_raise = None   # icbmdbraise2pnw: no cap this tick, no raise window
    if self.phase == "cap":
      # clear DEBOUNCE: hold silent (ceiling retained, executor stale-stops within 2 s) until the
      # curve has stayed clear for clear_delay_s. A detection flicker or an S-curve gap therefore
      # keeps the ORIGINAL ceiling instead of starting a restore and re-latching lower.
      if self._clear_t0 is None:
        # icbmratchet2pnw (Gemini review catch): the engage that latched the CURRENT ceiling/
        # _min_target never had a chance to prove itself for ICBM_RATCHET_CONFIRM_S before the
        # candidate vanished again — an engage-then-immediate-clear is exactly the single-tick-
        # outlier signature this whole fix targets, just at the FIRST tick instead of a later one
        # (where _ratchet_confirm already catches it). Without this, a bad engage tick's ceiling/
        # _min_target could survive the clear and get reused — including by a later, unrelated,
        # genuinely-binding candidate reusing this SAME (unconfirmed, wrong) episode — because caps
        # are DEC-only: once a low value is tapped, only the fully separate, much slower guarded
        # RESTORE can undo it, never an in-episode recompute. Wipe the episode outright so any later
        # rebind starts completely fresh instead of resuming an unproven one.
        if self._engage_t0 is not None and (now - self._engage_t0) < ICBM_RATCHET_CONFIRM_S:
          self.reset()
          return None, None
        self._clear_t0 = now
        self._hold_set0 = stock_set     # snapshot: we go SILENT now, so nothing of ours moves the set
        # icbmdbraise2pnw: unless a DB-raise SET+ tap of ours is still in flight -- then it lands inside the debounce and moves the set UP.
        self._hold_up_base = stock_set if (self._last_inc_t is not None and now - self._last_inc_t < ICBM_LATE_TAP_GRACE_S) else None
        self._late_tap_set = None       # fresh clear window: any previous absorbed tap is void
        # icbmratchet2pnw (Fable review catch): a candidate awaiting confirmation must NOT survive
        # a gap in cap ticks. _ratchet_confirm measures WALL TIME, not contiguous low readings, so
        # without this an old pending value (e.g. a glitch tick just before a brief detection
        # dropout) could sit stale through the gap and then get instantly "confirmed" — using
        # elapsed time that includes the silent gap — the moment ANY new, unrelated, merely
        # outlier-sized-but-legitimate candidate rebinds, via the worst-seen min(). Void it here so
        # a rebind after any gap always starts its own fresh confirmation window.
        self._pending_low_target = None
        self._pending_low_t0 = None
        # icbmmapfirst2pnw: apex passage — the binding candidate vanished while within the tap
        # margin + ~1 s of travel of us => we drove past it (curve behind), not a dropout.
        self._apex_passed = (self._last_cap_dist is not None
                             and self._last_cap_dist <= ICBM_MARGIN_M + self._last_cap_vego * ICBM_APEX_PASS_TTA_S)
      # icbmmapfirst2pnw late-tap absorption (field false positive, 2026-07-12 18:08:26Z): the truck
      # reports the set with ~1 s lag, so the executor's FINAL in-flight tap can land AFTER we went
      # silent. Within the grace window, ONE small DOWNWARD move (<= one tap + deadband, measured
      # from the ORIGINAL snapshot) is our own tap, not a human — record it as an ALTERNATE
      # baseline. ANCHORED, adopted at most once, never walked (Gemini adversarial catch: walking
      # the baseline would let a driver's repeated SET- taps be absorbed one step at a time).
      # Upward movement is never absorbed; a second downward step lands below BOTH baselines and
      # the movement guard blocks the restore exactly as before.
      if (stock_set is not None and self._hold_set0 is not None
          and self._late_tap_set is None
          and (now - self._clear_t0) <= ICBM_LATE_TAP_GRACE_S
          and 0.0 < self._hold_set0 - stock_set <= ICBM_LATE_TAP_TOL):
        self._late_tap_set = stock_set
      # icbmdbraise2pnw: the same absorption for our own UPWARD taps (a DB raise stopped by the curve clearing). Walks the snapshot up, but
      # only inside the grace window of our last raise tap and by at most ICBM_HOLD_LATE_TAPS taps in total: a SET+ run beyond that is the driver.
      if (stock_set is not None and self._hold_up_base is not None and self._hold_set0 is not None
          and now - self._last_inc_t <= ICBM_LATE_TAP_GRACE_S
          and 0.0 < stock_set - self._hold_set0 <= ICBM_LATE_TAP_TOL
          and stock_set - self._hold_up_base <= ICBM_HOLD_LATE_TAPS * ICBM_EXEC_STEP_MS + ICBM_RESTORE_DONE_TOL):
        self._hold_set0 = stock_set
      # icbmmapfirst2pnw early restore (driver rule 3): when the curve is provably BEHIND us, begin
      # the restore after a short drive-out instead of the full flicker-proof hold. A dropout-style
      # clear (candidate still far ahead) keeps the original 3 s debounce unchanged.
      delay = min(self._clear_delay_s, ICBM_RESTORE_DELAY_FAST_S) if self._apex_passed else self._clear_delay_s
      if (now - self._clear_t0) < delay:
        return None, None
      if in_curve:
        # still lateral-loaded (e.g. long curve, or the NEXT bend of an S): hold silently — never
        # BEGIN raising the set mid-curve. Bounded: loaded too long with no re-bind -> give up.
        if (now - self._clear_t0) > ICBM_HOLD_MAX_S:
          if self._after_gas:
            self._gas_decline("loadedTooLong", stock_set)   # terwilliger2pnw (Rule 2)
          else:
            self.reset()
        return None, None
      # curve cleared (sustained) -> enter RESTORE only when the episode is cleanly ours:
      eligible = (stock_on and not driver_pedal and self.ceiling is not None
                  and stock_set is not None and stock_set > 0.0
                  # the current set is explainable by OUR taps — if the driver went lower than the
                  # lowest target we ever commanded, restoring would fight their intent: don't.
                  # icbmratchet2pnw: uses _min_published (everything actually published/tapped
                  # toward, incl. an unconfirmed-but-acted-on engage tick), NOT the stricter
                  # confirmed-only _min_target — this guard is about the EXECUTOR's real actions,
                  # which _min_target alone would understate.
                  and (self._min_published is None or stock_set >= self._min_published - ICBM_DRIVER_LOWER_TOL)
                  # Gemini adversarial catch (the 3 s blind spot): the brain is SILENT through the
                  # hold, so the executor does nothing — ANY set movement across the hold window is
                  # a HUMAN choosing a speed. Movement (either direction) -> no restore at all.
                  # icbmmapfirst2pnw: the set may alternatively match the ONE absorbed late-tap
                  # baseline (its own executor tap landing after silence) — nothing else.
                  and self._hold_set0 is not None
                  and (abs(stock_set - self._hold_set0) <= ICBM_RESTORE_DONE_TOL
                       or (self._late_tap_set is not None
                           and abs(stock_set - self._late_tap_set) <= ICBM_RESTORE_DONE_TOL))
                  # something to restore (not already at/above the ceiling)
                  and stock_set < self.ceiling - ICBM_RESTORE_DONE_TOL)
      if eligible:
        self.phase = "restore"
        self.restore_why = "afterGas" if self._after_gas else "curve"   # terwilliger2pnw: icbmRestoreWhy
        if self._after_gas:
          cloudlog.event("ces_icbm_gas_resume", state="restore", why="afterGas", stock_set=stock_set,
                         ceiling=round(self.ceiling, 2), restore_cap=restore_cap)
        self._t0 = now
        self._last_stock = stock_set
        self._last_t = now
        out = self._restore_target(stock_set, self._ahead_bound(now, hold_ahead, stock_set, v_ego, restore_cap,
                                                                hold_vsafe))
        if out[1] == "inc":
          self._last_inc_t = now
        return out
      if self._after_gas:
        # terwilliger2pnw (Rule 2): the resumed episode reached the restore gate and a guard refused it -- say which
        if stock_set is None or stock_set <= 0.0:
          why = "noSet"
        elif stock_set >= self.ceiling - ICBM_RESTORE_DONE_TOL:
          why = "atCeiling"
        elif self._min_published is not None and stock_set < self._min_published - ICBM_DRIVER_LOWER_TOL:
          why = "belowCommanded"
        else:
          why = "setMoved"
        self._gas_decline(why, stock_set)
        return None, None
      self.reset()
      return None, None

    if self.phase == "restore":
      # hard aborts / completion — any of these ends the episode entirely (unlatch, go silent)
      if (not stock_on or driver_pedal or stock_set is None or stock_set <= 0.0
          or (now - self._t0) > self._window_s
          or stock_set >= self.ceiling - ICBM_RESTORE_DONE_TOL):
        if self.restore_why == "afterGas":   # terwilliger2pnw (Rule 2): how the resumed restore ended
          done = stock_set is not None and stock_set >= self.ceiling - ICBM_RESTORE_DONE_TOL
          self._gas_note("done" if done else "ended", None if done else
                         "window" if stock_set is not None and stock_set > 0.0 and stock_on and not driver_pedal else "abort",
                         stock_set)
          gas_res = self.gas_res
          self.reset()
          self.gas_res = gas_res
          return None, None
        self.reset()
        return None, None
      # brain-side manual-intervention detection (the executor's RestoreGuard is the fine-grained
      # one; this catches it independently at the 4 Hz brain cadence):
      if self._last_stock is not None:
        dt = max(now - (self._last_t if self._last_t is not None else now), 0.0)
        if stock_set < self._last_stock - ICBM_RESTORE_DONE_TOL:
          self._restore_abort("driverSet", stock_set)   # set went DOWN: only a human does that during restore
          return None, None
        if stock_set > self._last_stock + ICBM_EXEC_STEP_MS * (dt / ICBM_TAP_PERIOD_S + 1.6):
          self._restore_abort("driverSet", stock_set)   # rose faster than our taps can: driver holding SET+
          return None, None
      # icbmrestorecap2pnw (Fable review): while HOLDING at the posted-limit cap the brain publishes
      # nothing, so any rise beyond one in-flight tap is the driver pressing SET+. Without this a
      # single tap every few seconds slipped under the fast-rise detector above and was absorbed as
      # if it were ours -- a residual that existed before, but the hold stretched its window from
      # the ~13 s a restore used to take to the full 45 s restore window. Same tolerance, same
      # reasoning as the cap-phase hold's _hold_set0 snapshot.
      hold0 = getattr(self, "_rcap_hold_set", None)
      late_until = getattr(self, "_rcap_late_until", None)
      if hold0 is not None and late_until is not None:
        # restorehold2pnw F1: inside the grace window our own in-flight taps may still land (up to
        # ICBM_HOLD_LATE_TAPS); more than that is the driver. At its end the snapshot is re-anchored ONCE on what
        # landed, and the strict one-tap tolerance below applies from then on.
        if stock_set > hold0 + ICBM_HOLD_LATE_TAPS * ICBM_EXEC_STEP_MS + ICBM_RESTORE_DONE_TOL:
          self._restore_abort("driverSet", stock_set)
          return None, None
        if now >= late_until:
          self._rcap_hold_set = stock_set
          self._rcap_late_until = None
      elif hold0 is not None and stock_set > hold0 + ICBM_LATE_TAP_TOL:
        self._restore_abort("driverSet", stock_set)
        return None, None
      self._last_stock = stock_set
      self._last_t = now
      # restorehold2pnw: updated BEFORE the in-curve pause so the hold latches and its clear debounce runs on every
      # restore tick, including the ones spent loaded in the curve itself.
      cap = self._ahead_bound(now, hold_ahead, stock_set, v_ego, restore_cap, hold_vsafe)
      if in_curve:
        # icbmmapfirst2pnw: PAUSE while lateral-loaded (a late-seen next bend) — go silent so the
        # executor stale-stops, but keep the episode so the restore resumes once the load clears.
        # All the aborts above (pedal/ACC/window/decrease/fast-rise) ran this tick and stay live.
        return None, None
      # restorehold3pnw (Fable residual S2): "were we pressing?" is a TIME question -- our taps stay in flight for the
      # set-report lag whatever the brain did since. A boolean reset by the in-curve pause (the 21:21:50 shape: inc,
      # pause, then the hold binds) opened no grace, and 2 of our late taps then reset the episode.
      lim = self.ahead_limit()
      absorb = (self._last_inc_t is not None and now - self._last_inc_t < ICBM_LATE_TAP_GRACE_S
                and lim is not None and (restore_cap is None or lim <= restore_cap))
      out = self._restore_target(stock_set, cap, now, absorb)
      if out[1] == "inc":
        self._last_inc_t = now
      return out

    return None, None                   # idle, no cap


def _haversine_m(lat1, lon1, lat2, lon2) -> float:
  """Great-circle distance in metres (pure)."""
  import math
  r = 6371000.0
  p1, p2 = math.radians(lat1), math.radians(lat2)
  dp = math.radians(lat2 - lat1); dl = math.radians(lon2 - lon1)
  a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
  return 2 * r * math.asin(min(1.0, a ** 0.5))


def map_turn_direction(points, cur_lat, cur_lon, target_dist, tol_m: float = 60.0) -> int:
  """icbmalign2pnw: turn DIRECTION of the map path at ~`target_dist` metres ahead: +1 = LEFT,
  -1 = right, 0 = straight/unknown. Finds the path point whose distance from the current position
  is closest to `target_dist` (the ICBM candidate's recorded distance — same haversine metric, so
  the match is exact for map/far candidates), then sums the signed turn (2-D cross product of
  successive segment vectors in a local east/north frame) over a small window around it.
  Sign: with x = east, y = north, cross(v0, v1) > 0 = counterclockwise viewed from above = LEFT —
  the same left-positive convention as vtsc_pnw.apex_turn_direction / openpilot steering.
  Ambiguous / too few points / no match within tol_m -> 0 (neutral: the left factor is simply not
  applied — fail-safe is 'no extra penalty', never a wrong-direction penalty). Pure."""
  if not points or cur_lat is None or cur_lon is None or target_dist == float('inf'):
    return 0
  pts = []
  for p in points:
    try:
      la, lo = float(p["latitude"]), float(p["longitude"])
    except (KeyError, TypeError, ValueError):
      continue
    if la != la or lo != lo:                      # NaN guard
      continue
    pts.append((la, lo))
  if len(pts) < 3:
    return 0
  # nearest path point to the candidate distance
  best_i, best_err = -1, float('inf')
  for i, (la, lo) in enumerate(pts):
    err = abs(_haversine_m(cur_lat, cur_lon, la, lo) - target_dist)
    if err < best_err:
      best_i, best_err = i, err
  if best_err > tol_m:
    return 0
  # signed turn accumulated over up to 2 corners each side of the candidate point (local EN frame;
  # per-corner cross is normalized = sin(turn angle), so GPS point spacing doesn't bias the sum)
  coslat = math.cos(math.radians(cur_lat))
  total = 0.0
  for j in range(max(1, best_i - 2), min(len(pts) - 1, best_i + 3)):
    ax = (pts[j][1] - pts[j - 1][1]) * coslat
    ay = pts[j][0] - pts[j - 1][0]
    bx = (pts[j + 1][1] - pts[j][1]) * coslat
    by = pts[j + 1][0] - pts[j][0]
    na, nb = math.hypot(ax, ay), math.hypot(bx, by)
    if na <= 0.0 or nb <= 0.0:
      continue
    total += (ax * by - ay * bx) / (na * nb)
  if abs(total) < 0.02:                           # ~1 deg total bend: too straight to call
    return 0
  return 1 if total > 0.0 else -1


def upcoming_curve(target_velocities, cur_lat, cur_lon, v_ego, lookahead_s) -> tuple[float, float]:
  """From pfeiferj's MapTargetVelocities (list of {latitude, longitude, velocity}) + current
  position, return (min_target_velocity, distance) of the most-binding upcoming curve within the
  lookahead distance (v_ego * lookahead_s). Returns (0.0, inf) if none / no data. Pure & testable.

  icbmonset: a point failing `_map_v_sane` (NaN, seen live 2026-07-11, OR a physically-implausible
  finite spike, seen live 2026-07-18 — mapd's curvature calc misfiring at curve entry) is skipped
  exactly like the pre-existing NaN case. Shared by CES's own curve trip (decide_active/
  curve_closeness, both CES1 and the ces2_core shadow, all cars) as well as ICBM's near-window
  candidate: provably a no-op for every existing decision there, since a value this high already
  fails every 'is this curve binding' comparison identically to 'no candidate' (v_ego - tv is always
  very negative, tv*scale is always far above any sharp-curve/binding threshold) — only the raw
  telemetry (mapV/curvePct) stops showing the nonsense number."""
  if not target_velocities or cur_lat is None or cur_lon is None:
    return 0.0, float('inf')
  horizon = max(v_ego, 1.0) * lookahead_s
  best_v, best_d = 0.0, float('inf')
  for p in target_velocities:
    try:
      d = _haversine_m(cur_lat, cur_lon, p["latitude"], p["longitude"])
      tv = float(p["velocity"])
    except (KeyError, TypeError, ValueError):
      continue
    if not _map_v_sane(tv) or d != d:   # icbmonset: NaN + curvature-noise guard
      continue
    if 0.0 < d <= horizon:
      # most-binding = lowest target speed ahead within the horizon
      if best_v == 0.0 or tv < best_v:
        best_v, best_d = tv, d
  return best_v, best_d


class Condition:
  """A debounced boolean signal: raw bool -> filtered -> compared to THRESHOLD. The filter is driven
  by the MEASURED loop dt (selfdrived runs at 100 Hz / DT_CTRL, not the model rate) so FILTER_TAU is a
  real time constant — using a fixed DT_MDL here made the debounce run 5x too fast (instant flapping)."""
  def __init__(self):
    self.f = FirstOrderFilter(0.0, C.FILTER_TAU, DT_CTRL)
    self.active = False

  def update(self, raw: bool, dt: float = DT_CTRL) -> bool:
    # tolerance, not equality: the measured dt jitters every cycle, and an exact != recomputed the
    # filter alpha (an exp()) at 100 Hz per condition for no behavioral gain
    if abs(dt - self.f.dt) > 1e-3:
      self.f.dt = dt
      self.f.update_alpha(C.FILTER_TAU)
    self.f.update(1.0 if raw else 0.0)
    self.active = self.f.x >= C.THRESHOLD
    return self.active

  def reset(self):
    self.f.x = 0.0
    self.active = False

  def force(self):
    """stopintent2pnw: charge the debounce to 'fully active' — used ONLY by the stop-intent fast
    path so the EXIT side behaves exactly as after a normal entry (the condition must genuinely
    clear and decay before Chill is considered; the return path keeps its full anti-flap dwell)."""
    self.f.x = 1.0
    self.active = True


def _lead_pull_away(s) -> bool:
  """pullaway2pnw (PURE): evidence-gated pull-away exception BELOW the redlight2pnw floor
  (ACCEL_ZONE_MIN_V). True only when ALL hold — any failure means the floor stands exactly as
  before (incident 2026-07-12 ~14:0x PT: ~17 mph behind a pulling-away lead, CES held Experimental
  and the truck lost the lead; driver rule: "the lead car cannot pull away"):
    (a) a lead is PRESENT with dRel in the sane 5-60 m band,
    (b) the lead is genuinely OPENING: at least PULLAWAY_DV faster than ego AND s["lead_opening"]
        (the PullAwayTracker's 3-spaced-sample monotonic dRel rise, which also enforces the
        model-stop recency guard — the yellow-light trap),
    (c) the model does NOT want to stop this cycle (the exact signal the red-light guard keys on),
    (d) ego is actually moving (>= PULLAWAY_MIN_V, never from standstill) and below the floor
        (above it, nothing changes — byte-identical).
  Callers that do not supply "lead_opening" (older pure tests) get False -> today's behavior."""
  return (bool(s["has_lead"])
          and not s.get("model_should_stop")
          and C.PULLAWAY_MIN_V <= s["v_ego"] < C.ACCEL_ZONE_MIN_V
          and C.PULLAWAY_DREL_LO <= s["lead_drel"] <= C.PULLAWAY_DREL_HI
          and (s["lead_vlead"] - s["v_ego"]) >= C.PULLAWAY_DV
          and bool(s.get("lead_opening", False)))


class PullAwayTracker:
  """pullaway2pnw: the STATEFUL evidence half of the pull-away exception (pure, unit-tested;
  owned by CESController). Produces the s["lead_opening"] bool from per-cycle observations:
    - dRel must RISE monotonically (>= PULLAWAY_OPEN_EPS per step) across PULLAWAY_SAMPLES
      samples spaced >= PULLAWAY_SAMPLE_GAP_S apart (a real, sustained opening — not radar noise);
    - a lead loss, dRel jump (> PULLAWAY_JUMP_M, lead swap / radar reacquire) restarts the
      evidence from scratch;
    - the model must not have wanted to stop within PULLAWAY_STOP_CLEAR_S (recency guard: a
      shouldStop flicker while a lead clears a yellow light must keep blocking after it clears)."""

  def __init__(self):
    self._hist = []            # [(t, dRel)] newest last, at most PULLAWAY_SAMPLES entries
    self._last_stop_t = None   # last time the model wanted to stop

  def update(self, now, has_lead, d_rel, model_should_stop) -> bool:
    if model_should_stop:
      self._last_stop_t = now
    if not has_lead or d_rel is None or d_rel <= 0.0:
      self._hist = []          # no (valid) lead: evidence dies with it
      return False
    if self._hist and abs(float(d_rel) - self._hist[-1][1]) > C.PULLAWAY_JUMP_M:
      self._hist = []          # discontinuity: different lead / radar reacquire
    if not self._hist or (now - self._hist[-1][0]) >= C.PULLAWAY_SAMPLE_GAP_S:
      self._hist.append((now, float(d_rel)))
      self._hist = self._hist[-C.PULLAWAY_SAMPLES:]
    opening = (len(self._hist) == C.PULLAWAY_SAMPLES
               and all(self._hist[i + 1][1] - self._hist[i][1] >= C.PULLAWAY_OPEN_EPS
                       for i in range(C.PULLAWAY_SAMPLES - 1)))
    stop_recent = (self._last_stop_t is not None
                   and (now - self._last_stop_t) < C.PULLAWAY_STOP_CLEAR_S)
    return opening and not stop_recent


def _accelerate_zone_base(s) -> bool:
  """PURE: True when we're slow but should be ACCELERATING into open road, so Experimental's timid
  e2e acceleration would hurt — keep Chill instead. Covers the two cases:
    - highway on-ramp merge (open road ahead, set speed = highway >> ramp speed)
    - stop&go where the lead has pulled away leaving a big gap (catch back up at Chill briskness)
  Requires open road ahead AND a set speed meaningfully above current speed. Only gates `lowSpeed`.

  redlight2pnw (SAFETY, driver report 2026-07-11, confirmed in ces_events — exp->chill at 0-5 mph
  with az=True): approaching a red light with no lead and a high set speed has the SAME signals as an
  on-ramp merge (open road + set >> ego), so this gate suppressed the low-speed Experimental hold at
  the last moment and Chill's MPC accelerated toward the set speed -> lurch through the light. Two
  fail-safe guards (both only ever KEEP Experimental, which DOES stop for lights):
    (a) defer to the model's stop prediction — if it says stop, this is never an accelerate-zone;
    (b) the NO-LEAD branch (pure open road = could be a red light) requires a real merge speed floor;
        near a stop you are never 'merging onto a highway'. The has-lead-far branch (a genuine lead
        pull-away, where a lead is present so it can't be a clear red light) is unchanged."""
  if s.get("model_should_stop"):
    return False
  no_lead = not s["has_lead"]
  if no_lead and s["v_ego"] < C.ACCEL_ZONE_MIN_V:
    return False
  open_ahead = no_lead or (s["lead_drel"] > C.GAP_OPEN_M
                           and s["lead_vlead"] >= s["v_ego"] - C.LEAD_PULLAWAY_MARGIN)
  want_faster = s["v_set"] > 0.0 and (s["v_set"] - s["v_ego"]) > C.ACCEL_ZONE_DV
  return open_ahead and want_faster


def _accelerate_zone(s) -> bool:
  """pullaway2pnw: the accelerate-zone is the UNCHANGED base (redlight2pnw semantics, floor and
  all) OR the evidence-gated lead-pull-away exception below the floor. Above the floor and in
  every no-lead case this is byte-identical to _accelerate_zone_base."""
  return _accelerate_zone_base(s) or _lead_pull_away(s)


def decide_active(s) -> tuple[bool, str]:
  """PURE decision core (no state, no filtering): given a signals dict-like `s`, return
  (any_condition_active, status). Used by both the live controller (post-filter) and the unit tests.

  Expected keys (all SI, primitives):
    v_ego, has_lead, lead_vlead, lead_drel, blinker,
    map_target_v, map_target_dist, curve_lat_accel_vision, time_to_curve,
    model_should_stop,
    toggles: curves/stops/low_speed/lead (bool enables)
  """
  t = s["toggles"]
  v = s["v_ego"]

  # 1) curve — map (primary, ~10 s) OR vision (fallback, ~3.5 s)
  # Freeway gate: on a known-freeway (OSM spd_lim >= CURVE_HWY_GATE) hand MODERATE curves to VTSC+MTSC
  # (bounded, decel-limited) and DON'T trip Experimental e2e curve braking — it stacks below the VTSC floor
  # and over-slows (driver gas-override on the 2026-06-28 Snoqualmie sweepers). spd_lim 0/unknown => not
  # gated (keep tripping, safe default). Only the curve reason is gated; stop/lead/radar are intact.
  # SHARP-curve exception: a genuinely sharp curve (map target < CURVE_SHARP_MAP_V) keeps the trip even on
  # a freeway — that's where steering-limit/EPS risk is (2026-06-28 North Bend descent take-control), so we
  # want maximum braking authority (e2e + VTSC + MTSC), not just the bounded cap.
  freeway_gated = s["spd_lim"] >= C.CURVE_HWY_GATE
  # Compare the SCALED map target (what MTSC actually drives to), not the raw one: mapd's raw safe-speeds
  # run systematically low (~1.5-1.8x), so the raw compare tripped Experimental on I-84 sweepers the driver
  # takes at 79-86 mph (raw 24-30 m/s, 2026-07-06 09:42-09:48 cluster). Genuinely sharp curves (scaled
  # target still < CURVE_SHARP_MAP_V) keep the exception and full braking authority.
  # sharpcurve2pnw iter2: use the TIERED effective scale (shared helper) so this classification and the
  # MTSC fold agree — a flat 1.8 here would inflate a tight curve's target past CURVE_SHARP_MAP_V and
  # drop its sharp flag exactly where full braking authority matters most.
  sharp_curve = 0.0 < s["map_target_v"] * C.tiered_map_scale(s["map_target_v"]) < C.CURVE_SHARP_MAP_V
  # ces2pnw lead-pacing gate (2026-07-08 02:12:57Z, lebowski first drive): a curve-triggered
  # Experimental HELD through an extended 100%-map winding stretch while the (faster) lead pulled away
  # 43->126 m — e2e crawls, and the driver ruled it unacceptable ("the lead car cannot pull away").
  # When a lead within CURVE_LEAD_PACE_DREL is pacing us (not slower than us minus the margin), the
  # curve trip is suppressed ENTIRELY — including sharp curves: the pacing lead is live evidence of a
  # drivable line, and VTSC+MTSC (tiered scale + decel envelope + sharp-curve firmer rate-limit) remain
  # the independent physical cap either way. A lead that brakes/slows flips to the slowLead trigger
  # below; a lead beyond the range (or lost) re-arms the curve trip immediately.
  lead_pacing = (s["has_lead"] and s["lead_drel"] < C.CURVE_LEAD_PACE_DREL
                 and s["lead_vlead"] >= v - C.LEAD_PULLAWAY_MARGIN)
  # ces2pnw accel-zone curve gate (2026-07-09 03:01-03:15Z on-ramp): a highway on-ramp IS a curve, so
  # the curve trip pinned the merge at 38-39 mph (set 90, no lead, aEgo ~0 for 7 s) while the driver
  # rode the gas — _accelerate_zone (already gating lowSpeed for exactly this merge case) now gates the
  # curve trip too. VTSC (vision) + tiered MTSC still cap the curved portion physically; suppressing
  # only the Experimental e2e layer lets Chill's MPC pull to the merge speed the moment VTSC releases.
  # Solo-cruising-at-set into a curve (v_set ~ v_ego, e.g. Terwilliger) keeps the trip: az is False there.
  if t["curves"] and v > C.CRUISING_SPEED and (not freeway_gated or sharp_curve) \
     and not lead_pacing and not _accelerate_zone(s):
    # MAP: pfeiferj MapTargetVelocities gives a safe curve speed ahead. Trip when an upcoming
    # target speed within the lookahead is meaningfully (>MIN_SLOWDOWN) below current speed.
    map_curve = (s["map_target_v"] > 0.0
                 and (v - s["map_target_v"]) > C.CURVE_MAP_MIN_SLOWDOWN
                 and 0.0 < s["map_target_dist"] / max(v, 1.0) < C.CURVE_MAP_LOOKAHEAD_S)
    # VISION fallback: predicted lateral accel over the (short) model horizon.
    vision_curve = (abs(s["curve_lat_accel_vision"]) > C.CURVE_LAT_ACCEL_ENTER
                    and s["time_to_curve"] < C.CURVE_VISION_LOOKAHEAD_S
                    and not s["blinker"])
    if map_curve or vision_curve:
      return True, "curve"

  # 2) stop light / stop sign — model predicts a stop, not currently following a lead.
  # stophold2pnw (A1, red-light lurch 2026-07-12 21:47:08Z): below STOP_HOLD_MAX_V the `not
  # has_lead` mask is LIFTED — stopped/creeping behind a lead at a light, the model's stop intent
  # must count (the original mask exists so lead-following decel AT SPEED doesn't trip
  # Experimental; at a creep the LIGHT governs, not the lead). This also re-arms the stopIntent
  # fast path in exactly the lurch geometry (raw_active becomes True, so a Chill machine re-enters
  # in one cycle when shouldStop asserts). Fail-safe: only ever KEEPS/ENTERS Experimental.
  if t["stops"] and s["model_should_stop"] and (not s["has_lead"] or v < C.STOP_HOLD_MAX_V):
    return True, "stop"

  # 3) low speed (city / complex / construction) — lead-aware threshold. TWO exceptions, both
  #    learned from the drive log (only ever REMOVE Experimental, so safe):
  #    (a) highway gate: skip on a road whose OSM speed limit is high — slow-but-following on a
  #        highway is normal Chill cruising, not a complex zone.
  #    (b) accelerate-zone: skip when we should be accelerating into open road (on-ramp merge /
  #        lead pulled away) — Experimental's timid e2e acceleration is bad there.
  thr = C.CES_SPEED_LEAD if s["has_lead"] else C.CES_SPEED
  on_highway = s["spd_lim"] >= C.LOWSPEED_HWY_GATE
  if t["low_speed"] and 1.0 <= v < thr and not on_highway and not _accelerate_zone(s):
    return True, "lowSpeed"

  # 4) slow / stopped lead — closing on a slower/stopped lead -> let e2e do the smooth decel
  if t["lead"] and s["has_lead"]:
    if (v - s["lead_vlead"]) > C.SLOW_LEAD_DV or s["lead_vlead"] < C.STOPPED_LEAD_V:
      return True, "slowLead"

  # pullaway2pnw telemetry: when the ONLY thing keeping us out of the lowSpeed Experimental hold
  # is the pull-away exception (base accel-zone would NOT fire), name the reason so field
  # validation reads straight off ces_events / the overlay `why` line.
  if (t["low_speed"] and 1.0 <= v < thr and not on_highway
      and not _accelerate_zone_base(s) and _lead_pull_away(s)):
    return False, "pullAway"
  return False, "chill"


def _clamp01(x: float) -> float:
  return 0.0 if x < 0.0 else (1.0 if x > 1.0 else x)


def curve_closeness(s) -> tuple[float, str]:
  """PURE, display-only: 'how close are we to tripping Experimental for a curve', 0.0..1.0, plus
  which half drives it ('map' / 'vision' / ''). 1.0 == at/over the entry threshold (switch imminent).
  Mirrors the curve branch of `decide_active` but as a continuous ratio for the on-screen feedback —
  it does NOT make the decision. 0.80 ~= "very close", 0.99 ~= "about to switch", >=1.0 == tripping."""
  t = s["toggles"]
  v = s["v_ego"]
  if not t["curves"] or v <= C.CRUISING_SPEED:
    return 0.0, ""
  # MAP half: how far the upcoming safe curve speed sits below us vs the slowdown that trips it,
  # but only while that curve is within the lookahead time.
  map_close = 0.0
  mv, md = s["map_target_v"], s["map_target_dist"]
  if mv > 0.0 and 0.0 < md / max(v, 1.0) < C.CURVE_MAP_LOOKAHEAD_S:
    map_close = _clamp01((v - mv) / C.CURVE_MAP_MIN_SLOWDOWN)
  # VISION half: predicted lateral accel vs the entry threshold, within the (short) vision horizon.
  vis_close = 0.0
  if s["time_to_curve"] < C.CURVE_VISION_LOOKAHEAD_S and not s["blinker"]:
    vis_close = _clamp01(abs(s["curve_lat_accel_vision"]) / C.CURVE_LAT_ACCEL_ENTER)
  if map_close >= vis_close:
    return map_close, ("map" if map_close > 0.0 else "")
  return vis_close, "vision"


def lead_metrics(has_lead: bool, d_rel: float, v_lead: float, v_ego: float) -> tuple[float, float]:
  """PURE (vtsctele2pnw): lead-follow metrics for telemetry — (gap seconds, lead speed delta m/s).
  gap = dRel/vEgo rounded to 1 decimal (0.0 when no lead or near-stopped, so a logged 0.0 always
  means 'not following'); delta = vLead - vEgo (positive = lead pulling away, negative = closing).
  Display/logging only — never gates control."""
  if not has_lead:
    return 0.0, 0.0
  gap = round(float(d_rel) / float(v_ego), 1) if float(v_ego) > 0.5 else 0.0
  return gap, round(float(v_lead) - float(v_ego), 1)


def decision_telemetry(s) -> dict:
  """PURE, display-only: a compact snapshot for the on-screen CES overlay. Reports the binding
  reason, the curve 'closeness' as a 0..100 %, and the upcoming map-curve preview (target speed +
  distance). Built from the SAME signals dict `decide_active` consumes, so the overlay can never
  disagree with the live decision."""
  raw_active, reason = decide_active(s)
  cpct, csrc = curve_closeness(s)
  md = s["map_target_dist"]
  gap_s, d_v = lead_metrics(s["has_lead"], s["lead_drel"], s["lead_vlead"], s["v_ego"])
  return {
    "rawActive": bool(raw_active),
    "reason": reason,
    "mdlEndX": round(float(s.get("mdl_end_x", 0.0)), 1),   # ces2-study replay dataset (log-only)
    # viskvis2pnw -- LOG-ONLY, nothing reads these. The model's tightest predicted curvature and how
    # far its horizon reaches (icbm_vision_curvature, computed every shadow tick at ces_pnw.py:3960).
    #
    # WHY THEY ARE HERE AND NOT ONLY IN icbmKVis: `icbmKVis` carries the same vis_k, but it is written
    # by _curvelead_note, which runs ONLY inside _icbm_step's lead-pacing block -- i.e. only on ticks
    # where ICBM already HAS a target. So the one quantity that could say whether vision agreed with
    # a map slowdown is recorded only where ICBM already decided to slow, and is null everywhere else.
    # Measured 2026-09-19: across every corpus, a correctly-computed vision curvature coexists with an
    # ICBM decision on ONE drive, 56 ticks -- not enough to answer whether vision could ever contribute.
    # These two ride `sig` directly, so they are present on every tick the model produced a reading,
    # independent of what ICBM did. That is the whole point: the comparison needs the ticks where ICBM
    # did NOT act just as much as the ones where it did.
    #
    # NULL means "no reading": any car but the Lightning (only the ICBM shadow path, `veh.ces_shadow`,
    # computes it) or a model hiccup. **0.0 is NOT null here, and that is deliberate** -- unlike
    # slKActl on the Tesla, where an exact zero is a dead sensor (D1), the model always produces a
    # path, so k = 0 is a real reading of a straight road. Applying _zero_is_null here would throw
    # away the majority of the evidence: the ticks where vision saw nothing are exactly the ones a
    # "does vision agree with the map?" question needs.
    "visKMax": _round_or_none(s.get("vis_k_max"), 6),
    "visKRch": _round_or_none(s.get("vis_reach"), 0),
    "curvePct": int(round(cpct * 100)),
    "curveSrc": csrc,
    "mapV": round(float(s["map_target_v"]), 1),
    "mapDist": round(float(md), 0) if md != float('inf') else 0.0,
    "vEgo": round(float(s["v_ego"]), 1),
    # speedlimitdebug2pnw (driver req 2026-07-16): surface the OSM speed limit in the overlay feed
    # too (it was already logged per-event via self._speed_limit, just never in the live CESStatus
    # dict the on-screen box reads) so the overlay can flash it on a real change.
    "spdLim": round(float(s.get("spd_lim", 0.0)), 1),
    # accelerate-zone + the signals that drive it (also logged per event for later tuning)
    "accelZone": _accelerate_zone(s),
    "hwyGate": s.get("spd_lim", 0.0) >= C.LOWSPEED_HWY_GATE,   # lowSpeed suppressed: on a highway
    "vSet": round(float(s["v_set"]), 1),
    "dRel": round(float(s["lead_drel"]), 0),
    "vLead": round(float(s["lead_vlead"]), 1),
    # vtsctele2pnw: explicit lead-present bool (radarState.leadOne.present — a logged dRel of 0.0 is
    # ambiguous: 'no lead' vs 'lead at 0 m'), gap time (s) and lead speed delta (m/s), so
    # LongitudinalExt / curve-entry forensics stop inferring lead state from dRel>0.
    "lead": bool(s["has_lead"]),
    "gapS": gap_s,
    "dV": d_v,
    "aEgo": round(float(s.get("a_ego", 0.0)), 2),
    "gas": bool(s.get("gas", False)),
    # lowspeedcurve2pnw telemetry-first discovery (Hwy 99 2026-07-13 field issue #5: curvePct
    # stuck at 0 all drive): the RAW vision-curve inputs, so the next city drive shows WHICH gate
    # held it — weak predicted lat-accel (visLat vs CURVE_LAT_ACCEL_ENTER), the lookahead window
    # (visTtc vs CURVE_VISION_LOOKAHEAD_S), or blinker suppression (blnk True on signaled turns).
    "visLat": round(float(s.get("curve_lat_accel_vision", 0.0) or 0.0), 2),
    "visTtc": round(float(s.get("time_to_curve", 0.0) or 0.0), 1),
    "blnk": bool(s.get("blinker", False)),
    # stophold2pnw (B): the RAW per-cycle model stop intent (modelV2.action.shouldStop), NOT
    # debounced — this is the exact signal A1/A2/stopIntent/pullaway key on, and its absence from
    # the breadcrumb is why the 21:47:08Z lurch forensics could not tell red from green.
    "stp": bool(s.get("model_should_stop", False)),
  }


class ConditionalExperimentalSwitching:
  """Live controller. Owns the per-condition filters + the mode state machine (min-dwell + sustained
  clear). `mode()` returns 'experimental'/'chill'; `update(sm, toggles)` is called each cycle."""

  def __init__(self, exp_min_dwell: float = C.EXP_MIN_DWELL_S, chill_min_dwell: float = C.CHILL_MIN_DWELL_S):
    # one debounce filter per condition (entry) + one for the all-clear (exit)
    self._cond = Condition()        # "any condition active" (debounced)
    self._is_experimental = False
    self._dwell = 0.0               # s in current mode
    self._status = "chill"
    self._exp_min = exp_min_dwell   # min dwell in Experimental (gentle profile lengthens this)
    self._chill_min = chill_min_dwell  # min dwell in Chill / re-entry cooldown
    # stophold2pnw (A2): seconds model_should_stop has been CONTINUOUSLY clear. Initialized to the
    # hold threshold ("clear long ago") so a fresh machine never spuriously holds.
    self._stop_clear_s = C.STOP_CLEAR_HOLD_S
    # standstill2pnw (see the constants block for the field basis + design):
    self._ss_lead_s = 0.0        # s of continuous lead presence at standstill (promotion debounce)
    self._at_standstill = False  # True while Experimental at v < STANDSTILL_LATCH_V (latch active)
    self._ss_close_lead = False  # a lead was within STANDSTILL_RELEASE_DREL during the standstill
                                 #   (sticky across radar dropouts — the field flip ticks all show
                                 #   lead=False; only a SEEN gap > CLEAR_DREL clears it)
    self._release_hold = False   # armed at the release tick when _ss_close_lead; holds Experimental
                                 #   until v > STANDSTILL_RELEASE_V or the gap opens past CLEAR_DREL
    # cesnochill2pnw: True while the pure-v_ego Schmitt-trigger latch is armed (see the constants
    # block) — starts False (a fresh machine at cruise is not "stopping"; the first genuine
    # decel-to-a-stop arms it on its own from live v_ego).
    self._nochill_armed = False

  def reset(self):
    self._cond.reset()
    self._is_experimental = False
    self._dwell = 0.0
    self._status = "chill"
    self._stop_clear_s = C.STOP_CLEAR_HOLD_S  # stophold2pnw (A2)
    self._ss_lead_s = 0.0                     # standstill2pnw
    self._at_standstill = False
    self._ss_close_lead = False
    self._release_hold = False
    self._nochill_armed = False               # cesnochill2pnw

  def mode(self) -> str:
    return "experimental" if self._is_experimental else "chill"

  def status(self) -> str:
    return self._status

  def update_decision(self, signals: dict, dt: float = DT_CTRL) -> str:
    """Public entry point: run the full decision core, then apply the cesnochill2pnw hard latch as
    a FINAL override so it wins over every internal path (dwell expiry, A2, filter decay, a
    model_should_stop flicker, or any future addition) — closing the ordering gap that let a
    transient `chill` decision through anywhere in the stopping/stopped speed band (see the
    constants block for the field incident, the round-2 a_ego revert, and the wedge-impossibility
    proof). Behavior-neutral once genuinely moving away: the latch is a no-op there and the
    unmodified core governs exactly as before."""
    self._update_decision_core(signals, dt)
    self._apply_nochill_latch(float(signals.get("v_ego", 0.0)))
    return self.mode()

  def _apply_nochill_latch(self, v_now: float) -> None:
    """cesnochill2pnw: PURE v_ego Schmitt-trigger latch — no acceleration term (round 2's a_ego
    direction gate was reverted: Gemini review found it could wedge Experimental permanently on a
    gentle/leveling-off launch, and flapped on a_ego noise near the release band). One bit of
    armed/not memory, re-evaluated every tick from live v_ego alone — see the constants block for
    the full ARM/RELEASE spec and the wedge-impossibility proof (RELEASE depends on v_ego ALONE, so
    any tick above NOCHILL_RELEASE_V clears it unconditionally — a real launch cannot avoid producing
    such a tick). While armed, status is UNCONDITIONALLY "stopLatch" for the whole episode (Gemini
    review, round 1: avoids flapping between a stale core-computed reason and the latch tag every
    time the core's own dwell machinery cycles underneath) — `_dwell` is never touched here."""
    if self._nochill_armed:
      if v_now > C.NOCHILL_RELEASE_V:
        self._nochill_armed = False
    elif v_now < C.NOCHILL_ARM_V:
      self._nochill_armed = True
    if self._nochill_armed:
      self._is_experimental = True
      self._status = "stopLatch"   # cesnochill2pnw telemetry tag: unconditional for the whole hold

  def _update_decision_core(self, signals: dict, dt: float = DT_CTRL) -> str:
    """Advance the state machine one cycle from an extracted `signals` dict (see decide_active).
    `dt` is the MEASURED loop period (selfdrived runs at 100 Hz) so the dwell/debounce are real
    seconds. Separated from `update(sm)` so it is unit-testable without cereal messages."""
    raw_active, status = decide_active(signals)
    v_now = float(signals.get("v_ego", 0.0))
    has_lead = bool(signals.get("has_lead", False))
    d_rel = float(signals.get("lead_drel", 0.0) or 0.0)
    # stophold2pnw (A2): track how long the model's stop intent has been continuously clear —
    # updated FIRST so the timer is correct on every path out of this function (incl. the
    # stopIntent fast-path early return below). Capped at the threshold (no unbounded float).
    if bool(signals.get("model_should_stop")):
      self._stop_clear_s = 0.0
    else:
      self._stop_clear_s = min(self._stop_clear_s + dt, C.STOP_CLEAR_HOLD_S)
    # standstill2pnw: sustained-lead evidence at standstill (the promotion debounce) — updated
    # FIRST like _stop_clear_s so it is correct on every path. A lead DROPOUT resets it (strict
    # continuity: a single-tick radar ghost can never charge it). Capped at the threshold.
    if v_now < C.STANDSTILL_LATCH_V and has_lead:
      self._ss_lead_s = min(self._ss_lead_s + dt, C.STANDSTILL_PROMOTE_LEAD_S)
    else:
      self._ss_lead_s = 0.0
    # stopintent2pnw (driver-approved): ABSOLUTE stop-intent fast path. When the model's stop
    # intent (model_should_stop — the exact signal the red-light guard keys on) asserts AND the
    # decision ladder wants Experimental, entering Experimental bypasses EVERYTHING on the entry
    # side: the CHILL_MIN_DWELL_S re-entry cooldown, the ~1 s condition filter charge, and any
    # accel-zone adoption (the az is already dead while shouldStop by the existing gate). Churn
    # TOWARD stopping is the safe direction and is exempt from anti-flap; the RETURN to Chill
    # keeps the full normal dwell (filter force() + untouched exit path = the asymmetry).
    # This closes the pullaway2pnw occlusion trap (Gemini STOP, 2026-07-12: a departing lead
    # occludes a red light; shouldStop asserts only AFTER a pull-away Chill adoption — the 5 s
    # cooldown then held Chill through the intersection) and the PRE-EXISTING 5 s stop-blind
    # window after ANY accel-zone adoption. Respects the per-condition "stops" toggle; the
    # driver's forced-Chill button still wins upstream (it never reaches this state machine).
    if (not self._is_experimental and raw_active
        and bool(signals.get("model_should_stop"))
        and bool(signals.get("toggles", {}).get("stops", True))):
      self._is_experimental = True
      self._status = "stopIntent"      # telemetry tag: every fast-path preemption is visible
      self._dwell = 0.0
      self._cond.force()               # exit side sees a fully-charged condition (normal semantics)
      self._at_standstill = v_now < C.STANDSTILL_LATCH_V   # standstill2pnw: latch state from entry
      self._release_hold = False
      self._ss_close_lead = False
      return self.mode()
    # standstill2pnw PROMOTE: at standstill in Chill with the ladder wanting Experimental (only
    # slowLead / stop can be raw-active at v~0 — lowSpeed has a 1.0 floor, curve needs
    # CRUISING_SPEED), enter WITHOUT the CHILL_MIN_DWELL_S cooldown or the ~1 s filter charge —
    # at 0 mph those anti-flap timers were FIGHTING the trigger (the 11:34-11:38Z flapping), and
    # Experimental at standstill is strictly safer. Gated on STANDSTILL_PROMOTE_LEAD_S of
    # CONTINUOUS lead presence instead (radar-ghost debounce); the latch below then makes the
    # promoted state absorbing at standstill, so chill<->exp oscillation is structurally impossible
    # there. Exit semantics stay normal (force() = fully-charged condition, full return dwell).
    if (not self._is_experimental and raw_active
        and v_now < C.STANDSTILL_LATCH_V
        and self._ss_lead_s >= C.STANDSTILL_PROMOTE_LEAD_S):
      self._is_experimental = True
      self._status = status            # the real trigger (slowLead/stop) — meaningful in the logs
      self._dwell = 0.0
      self._cond.force()
      self._at_standstill = True
      self._release_hold = False
      self._ss_close_lead = has_lead and d_rel <= C.STANDSTILL_RELEASE_DREL
      return self.mode()
    cond_active = self._cond.update(raw_active, dt)   # debounced (real-time)
    self._dwell += dt

    if not self._is_experimental:
      # enter Experimental once the debounced condition is active AND we've been in Chill at least
      # the re-entry cooldown (de-flap: stops the instant snap-back that caused the stop&go sawtooth)
      if cond_active and self._dwell >= self._chill_min:
        self._is_experimental = True
        self._status = status
        self._dwell = 0.0
        self._at_standstill = v_now < C.STANDSTILL_LATCH_V   # standstill2pnw: latch state from entry
        self._release_hold = False
        self._ss_close_lead = has_lead and d_rel <= C.STANDSTILL_RELEASE_DREL and self._at_standstill
    else:
      # standstill2pnw: maintain the latch / release-hold state EVERY Experimental tick (not only
      # when an exit is eligible — the release tick can land while a condition is still charged).
      if v_now < C.STANDSTILL_LATCH_V:
        self._at_standstill = True
        self._release_hold = False     # moot while stopped — the latch owns standstill
        if has_lead and d_rel <= C.STANDSTILL_RELEASE_DREL:
          self._ss_close_lead = True
        elif has_lead and d_rel > C.STANDSTILL_RELEASE_CLEAR_DREL:
          self._ss_close_lead = False  # a SEEN open gap clears it; lead-absent ticks keep the last
                                       # value (radar dropouts at standstill are the field norm —
                                       # every 11:34-11:38Z flip tick logged lead=False)
      else:
        if self._at_standstill:
          # the RELEASE tick: leaving standstill with a close lead arms the hold — the launch into
          # a short gap stays model-governed instead of a Chill MPC launch into a 9-14 m gap.
          self._release_hold = self._ss_close_lead
          self._at_standstill = False
          self._ss_close_lead = False
        if self._release_hold and (v_now > C.STANDSTILL_RELEASE_V
                                   or (has_lead and d_rel > C.STANDSTILL_RELEASE_CLEAR_DREL)):
          self._release_hold = False   # launch complete / gap opened: hand back to the ladder.
                                       # Lead LOSS deliberately does not disarm (a dropout mid-launch
                                       # must not re-open the jolt); the hold is bounded by v > 5.
      # stay Experimental; return to Chill only when the condition cleared (sustained via filter)
      # AND we've held Experimental at least EXP_MIN_DWELL_S
      if status != "chill":
        self._status = status      # keep showing the active reason
      if not cond_active and self._dwell >= self._exp_min:
        # standstill2pnw LATCH: at standstill (or during the close-lead release hold) an
        # Experimental machine may not demote — zero benefit to Chill at 0 mph, and every demotion
        # there sets up a lurch. A pure demotion GATE: no timer pauses (dwell keeps accumulating,
        # nothing can leak "frozen"), and it releases the instant v_ego rises / the hold disarms —
        # both re-checked from live signals every tick. NOT gated on the stops toggle: this is
        # mode-flap hygiene at 0 mph, not stop machinery. Fail-safe direction only (like A2): it
        # can never enter Experimental, only delay leaving it.
        if v_now < C.STANDSTILL_LATCH_V or self._release_hold:
          self._status = "standstillHold"   # telemetry: the hold is all that keeps Experimental
        # stophold2pnw (A2): standstill-departure hold. Below STANDSTILL_HOLD_V, "the conditions
        # cleared" (typically: the lead crept and slowLead dropped) is NOT sufficient to hand the
        # launch to Chill's MPC — the model must also have agreed GO (shouldStop continuously
        # clear for STOP_CLEAR_HOLD_S). Respects the per-condition "stops" toggle, like the
        # stopIntent fast path. Tagged "stopHold" so field logs show every hold explicitly.
        # Fail-safe direction only: this can never enter Experimental, only delay leaving it.
        elif (v_now < C.STANDSTILL_HOLD_V
              and self._stop_clear_s < C.STOP_CLEAR_HOLD_S
              and bool(signals.get("toggles", {}).get("stops", True))):
          self._status = "stopHold"   # telemetry: the hold is the only thing keeping Experimental
        else:
          self._is_experimental = False
          self._status = "chill"
          self._dwell = 0.0
          self._at_standstill = False   # standstill2pnw: clean slate for the next episode
          self._release_hold = False
          self._ss_close_lead = False
    return self.mode()


# ---------------------------------------------------------------------------
# Phase 2/3 — live wiring. Runs in selfdrived (which publishes the effective
# experimentalMode → both the planner AND the top-right icon follow it).
# Behavior-neutral: experimental_request() returns False whenever CES is
# disabled/non-Tesla, so selfdrived's `manual OR request` == manual == upstream.
# ---------------------------------------------------------------------------

def _toggles_from_params(params) -> dict:
  """Per-condition enables; default ON (the master switch is the real gate)."""
  def gb(k, default=True):
    try:
      return params.get_bool(k)
    except Exception:
      note_fail("ces_pnw", f"CES condition param {k}")
      return default
  # ces2core2pnw: "turns" (CESTurns) is the CES2 turn-signal condition — default OFF (study §5.2
  # rule 3: ships dark for the first drives), unlike the four v1 conditions which default ON.
  # decide_active (v1) ignores the key entirely.
  return {"curves": gb("CESCurves"), "stops": gb("CESStops"),
          "low_speed": gb("CESLowSpeed"), "lead": gb("CESLead"),
          "turns": gb("CESTurns", default=False)}


def _signals_from(car_state, lead, model, toggles: dict, map_target_v: float, map_target_dist: float,
                  spd_lim: float = 0.0, small=None) -> dict:
  """Build the decision primitives from STOCK messages (carState, radarState.leadOne, modelV2)
  plus the map-curve result (map_target_v/dist) and the OSM speed limit (spd_lim, m/s, for the
  lowSpeed highway gate). Defensive: missing/odd data falls back to 'nothing happening' (stay Chill).
  small: bigdrive3pnw, the small model's path while modelV2 is the big one's: the sharper curve of the two counts."""
  v_ego = float(car_state.vEgo)

  has_lead = bool(lead.present)
  lead_vlead = float(getattr(lead, 'vLead', 0.0)) if has_lead else 0.0
  lead_drel = float(getattr(lead, 'dRel', 0.0)) if has_lead else 0.0

  try:
    orz = list(model.orientationRate.z); vx = list(model.velocity.x); tb = list(model.orientationRate.t)
    # ces2-study: the model's trajectory ENDPOINT (position.x[-1], meters ahead) — the signal the
    # graded stop-urgency in the CES2 design keys on (DEC/CEM both use it). Logged from now so the
    # replay acceptance dataset accrues with every drive; NOT used in any decision yet.
    try:
      mdl_end_x = float(model.position.x[-1]) if len(model.position.x) else 0.0
    except Exception:
      note_fail("ces_pnw", "modelV2.position")
      mdl_end_x = 0.0
    vis_acc, ttc = vision_curve_lat_accel(orz, vx, tb, v_ego)
    if small is not None:
      vis_acc, ttc = max((vis_acc, ttc), vision_curve_lat_accel(small.orientationRate.z, small.velocity.x, small.orientationRate.t, v_ego),
                         key=lambda curve: abs(curve[0]))
    # icbmmapfirst2pnw: lateral accel AT t~0 (yaw_rate*speed at the first model point) — the
    # "currently loaded in a curve" signal for the ICBM start/restore gates (icbm_in_curve).
    lat_now = float(orz[0]) * float(vx[0]) if (orz and vx) else 0.0
  except Exception:
    note_fail("ces_pnw", "modelV2 curve inputs")
    vis_acc, ttc = 0.0, 10.0
    lat_now = 0.0
  try:
    model_should_stop = bool(model.action.shouldStop)
  except Exception:
    note_fail("ces_pnw", "modelV2.action.shouldStop")
    model_should_stop = False
  # ces2core2pnw: lane-change intent (modelV2.meta.laneChangeState != off) — the CES2 TURN
  # condition's "signaling a TURN, not a lane change" test (CEM F2's lane detection, v1 form).
  try:
    lane_change_intent = str(model.meta.laneChangeState) != "off"
  except Exception:
    note_fail("ces_pnw", "modelV2.meta.laneChangeState")
    lane_change_intent = False

  # set speed (openpilot's v_cruise, km/h on carState.vCruise) -> m/s; 255 is the unset sentinel.
  v_set_kph = float(getattr(car_state, 'vCruise', 0.0))
  v_set = v_set_kph * CV.KPH_TO_MS if 0.0 < v_set_kph < C.V_SET_MAX_KPH else 0.0

  return {
    "v_ego": v_ego, "has_lead": has_lead, "lead_vlead": lead_vlead, "lead_drel": lead_drel,
    "blinker": bool(car_state.leftBlinker or car_state.rightBlinker),
    "map_target_v": map_target_v, "map_target_dist": map_target_dist,   # map half (MapTargetVelocities)
    "curve_lat_accel_vision": vis_acc, "time_to_curve": ttc,            # vision fallback
    "mdl_end_x": mdl_end_x,                                             # ces2-study replay dataset
    "lat_accel_now": lat_now,                                           # icbmmapfirst2pnw: in-curve gate
    "model_should_stop": model_should_stop, "toggles": toggles,
    "v_set": v_set,                                                     # accelerate-zone (set-speed gap)
    "spd_lim": float(spd_lim),                                         # OSM speed limit (lowSpeed highway gate)
    "a_ego": float(getattr(car_state, 'aEgo', 0.0)),                   # logged for verification
    "gas": bool(getattr(car_state, 'gasPressed', False)),             # logged for verification
    "brake": bool(getattr(car_state, 'brakePressed', False)),         # icbmrestore2pnw: episode abort
    # ces2core2pnw: CES2-only inputs (v1 decide_active ignores both keys)
    "standstill": bool(getattr(car_state, 'standstill', False)),      # CEM standstill hold
    "lane_change_intent": lane_change_intent,                         # TURN condition lane test
  }


class CESStub:
  """stophold2pnw (C): inert fallback selfdrived installs when CESController CONSTRUCTION raises —
  a CES bug must degrade to stock behavior (never Experimental, never publish), never take
  selfdrived (safety-critical) down. Mirrors the CESController surface selfdrived touches."""

  # greenlead2pnw: selfdrived reads these UNCONDITIONALLY every cycle — without them the stub
  # itself would crash selfdrived with AttributeError (latent since greenlight2pnw shipped).
  green_light = False
  lead_departing = False

  def experimental_request(self, car_state, sm) -> bool:
    return False

  def enabled(self) -> bool:
    return False

  def status(self) -> str:
    return "chill"

  def log_take_control_alert(self, payload) -> None:
    # takecontrol2pnw: no event log writer exists in this fallback (CESController construction
    # already failed) -- consistent with every other telemetry method missing here, this is a no-op.
    pass

  _mads_resume_warned = False

  def log_mads_resume(self, payload) -> None:
    # madsresume2pnw: this method MUST exist here -- selfdrived calls it unconditionally, so without
    # it the stub would crash selfdrived with AttributeError on the first brake. But unlike
    # log_take_control_alert above it does NOT stay a silent no-op (Fable S3): CESController
    # construction having failed means the auto-resume's ONLY forensic channel is gone for the whole
    # drive, and "no madsResume records" is otherwise indistinguishable from "the brain never armed".
    # Warn once per process rather than per record.
    if not CESStub._mads_resume_warned:
      CESStub._mads_resume_warned = True
      try:
        cloudlog.error("madsresume2pnw: CES is a stub (construction failed) -- auto-resume records are NOT being written this drive")
      except Exception:
        pass


class CESController:
  """Live wrapper used by selfdrived. Owns the state machine + ~1 Hz param refresh + the 3-state
  button (CESButtonState: 0=CES, 1=forced Chill, 2=forced Experimental) + the map-curve read.
  Gated on openpilotLongitudinalControl (NOT brand — available on every car, like the stock
  Experimental toggle). experimental_request() returns False when disabled → behavior-neutral."""
  def __init__(self, CP, params=None):
    import platform
    from openpilot.common.params import Params
    self.CP = CP
    self.params = params or Params()
    # pfeiferj mapd writes MapTargetVelocities/LastGPSPositionPnw to the in-memory param store
    try:
      self.mem_params = Params("/dev/shm/params") if platform.system() != "Darwin" else self.params
    except Exception:
      note_fail("ces_pnw", "the mem-param store")
      self.mem_params = None
    # light-ces-gentle: the gentle profile is now USER-SELECTED via CESMode (1=Light), NOT gated on
    # carFingerprint. Light = longer dwell + VTSC owns curves (no curve->Experimental) on ANY car;
    # Standard = default tune. _read_params() rebuilds the state machine if the mode changes at runtime.
    self._mode = C.CES_MODE_OFF
    self._gentle = False
    self._sm = ConditionalExperimentalSwitching()
    # ces2core2pnw: the CES2 core runs EVERY tick (pure functions on the same sig dict — cheap).
    # Flag OFF (default): v1 decides, CES2 shadows; its would-be mode/reason/urgency + a cumulative
    # divergence-edge counter go into every ces_events record (ces2Mode/ces2Reason/ces2Urgency/
    # ces2Div). Flag ON (Ces2Core=1): CES2 decides and records mark ces2Live=true.
    self._ces2 = Ces2Core()
    self._ces2_live = False
    self._ces2_mode = None
    self._ces2_reason = None
    self._ces2_urg = 0.0
    self._ces2_div = DivergenceCounter()  # cumulative v1-vs-CES2 divergence EDGES this session
    self._enabled = False
    self._button = C.BTN_CES
    # wheelbtnlog2pnw: the DRIVER's steering-wheel buttons for the tick/steer breadcrumb (wheel_buttons_pnw.py)
    self._wb = WheelButtons()
    self._wb_cs = None                  # the last carState fed (selfdrived re-passes CS_prev when none arrived)
    self._wb_since = time.monotonic()   # end of the previous breadcrumb's window
    self._wb_rock_t = -math.inf         # newest rocker edge already merged from the WheelRocker mem-param
    self._wb_err = 0
    self._toggles = {"curves": True, "stops": True, "low_speed": True, "lead": True}
    self._map_targets = []          # cached MapTargetVelocities (refreshed ~1 Hz)
    # icbmcurv2pnw: measured curvature of the map polyline ahead. TELEMETRY ONLY.
    # icbmKN == 0 means UNMEASURABLE, NOT straight -- k == 0.0 is ambiguous between the two
    # (polyline_curvature docstring). Any gate built on this later MUST read icbmKN first.
    self._icbm_k = 0.0
    self._icbm_k_dist = 0.0
    self._icbm_k_v = 0.0
    self._icbm_k_n = 0
    self._icbm_k_ahead = True
    self._cur_lat = self._cur_lon = self._cur_bearing = None
    self._car_gps = None       # cargps2pnw: last CarGps dict from the carstate (Lightning, Tesla HW3)
    self._gps_src = None       # gpssel2pnw: LastGPSPositionPnw "src" -- which receiver lat/lon/bearing came from
    self._gps_fix_ts = None    # gpslag2pnw: LastGPSPositionPnw "fix_ts" (monotonic time the fix was valid)
    self._icbm_gps_age = None  # gpslag2pnw: age (s) of the fix ICBM projected on its last tick; None = no fix / ICBM idle
    # steerpower2pnw I3 review fix: bounded (wall_time, bearing, gps_valid) history, appended once per
    # _read_map() refresh (~1 Hz) -- see _nearest_bearing() above. Lets a steerEvent record look up
    # the bearing at its actual saturation ONSET instead of the live value at emit time.
    self._bearing_hist: deque = deque(maxlen=_BEARING_HIST_MAXLEN)
    self._vtsc_cap = self._vtsc_state = None
    # vtsctele2pnw: VTSC penalty components actually applied (from VTSCStatus) — logging only
    self._vtsc_pen = self._vtsc_pitch = None
    self._vtsc_dir = ""
    self._vtsc_tele: dict = {}   # curve-source forensics from VTSCStatus
    self._sa_tele: dict = {}     # satele2pnw: speedadjust forensics from SpeedAdjustStatus
    self._stopgo_tele: dict = {}  # stopgo2pnw: stop/launch forensics from StopGoStatus
    self._would_start: dict | None = None  # stopgotruck2pnw: the last record that was written
    self._would_start_after = time.monotonic()  # stopgotruck2pnw: an older record is of the drive before
    # lanecenter2pnw telemetry: lane-centering trim status (from LaneCenterStatus, published by
    # controlsd — see selfdrive/controls/lib/lane_centering.py) — logging only, never gates control
    # here. Defaulted so a missing/never-published param (feature disabled, or before the first
    # controlsd tick lands) reads as a clean "no data" row rather than an AttributeError.
    self._lc_corr = None     # applied correction (1/m)
    self._lc_act = False     # actively nudging this tick
    self._lc_gate = None     # why not acting (or "ok")
    self._lc_err = None      # center error at lookahead (m)
    self._lc_p1 = self._lc_p2 = None    # laneLineProbs[1]/[2]
    self._lc_s1 = self._lc_s2 = None    # laneLineStds[1]/[2] (m)
    self._lc_ystd = None     # E2E path position.yStd at lookahead (m)
    self._lc_w = None        # apparent lane width at lookahead (m)
    # lcroc2pnw: cumulative count of ticks the lane-centering correction_roc growth cap actually
    # clipped. CUMULATIVE, not per-tick — diff two consecutive records to see how often the cap bit
    # in that second. A per-tick boolean would be invisible at this 1 Hz sampling of a 5 Hz publish.
    self._lc_lim_n = None
    self._lc_spd_a = None      # lcramp2pnw: speed-authority multiplier actually applied
    # steerlimit-log2pnw telemetry: steering-limit status (from SteerLimitStatus, published by
    # controlsd — see docs/STEERING-LIMITS.md) — logging only, never gates control here. Defaulted
    # so a missing/never-published param (before the first controlsd tick lands) reads as a clean
    # "no data" row rather than an AttributeError.
    self._sl_curv_lim = False    # curvature_limited: clip_curvature's ISO jerk/accel/max-curv ceiling bound this tick
    self._sl_safe_lim = False    # steer_limited_by_safety: carcontroller/panda had to override the commanded angle
    self._sl_ang_des = None      # commanded steering angle (deg)
    self._sl_ang_act = None      # measured steering angle (deg) -- also already logged as strAng
    self._sl_ang_err = None      # angDes - angActual (deg)
    self._sl_sat = False         # LatControlAngle's own time-integrated saturation flag
    self._sl_lat_dem = None      # pre-clip lateral accel demand (m/s^2)
    self._sl_lat_max = None      # live ISO lateral-accel ceiling this tick (m/s^2), varies with roll
    self._sl_curv_max = None     # live "how tight a curve could we even ask for right now" (1/m)
    # fordkappalog2pnw: commanded vs achieved curvature (1/m), Ford wire convention (positive=left) —
    # see docs/STEERING-LIMITS.md "Ford curvature interface" and the kCmd/kActl/kErr comment block in
    # controlsd.py for the full derivation. Pure observation, same defaulting rationale as the sl*
    # fields above.
    self._sl_k_cmd = None        # commanded curvature this tick (-self.desired_curvature)
    self._sl_k_actl = None       # achieved/measured curvature, derived from CS.yawRate / vEgo
    self._sl_k_err = None        # kCmd - kActl -- sustained large + hands-off = real saturation
    # coopsteer-shadow2pnw: the SHADOW torque-nudge fragment (cp*) riding in the same SteerLimitStatus
    # dict. None == not published / no capability (Ford); on the Raven cpWhy is always a reason string.
    self._cp_off = None          # deg the nudge WOULD have added (never applied this round)
    self._cp_tgt = None          # raw pre-washout target (deg)
    self._cp_cap = None          # magnitude bound in force (deg)
    self._cp_why = None          # reason code (coopsteer_pnw.REASON_*) or "error"
    self._cp_tq = None           # CS.steeringTorque (Nm) -- THE sign-question input
    self._cp_rate = None         # CS.steeringRateDeg -- THE sign-question response
    self._cp_cmd = None          # angle the wire WOULD have carried (cmd + offset)
    self._cp_act = None          # coopsteer2pnw: actuation enabled (DisableCoopSteer off) as controlsd read it
    self._cp_app = None          # coopsteer2pnw: offset (deg) actually added to the actuator this tick
    # steertele2pnw: capability-analysis additions — see the steer_limit_status comment block in
    # controlsd.py for the full derivation of each. Same defaulting rationale as the sl* fields above.
    self._sl_lat_active = False  # CC.latActive this tick -- False means angDes/angAct froze to manual steering, not an openpilot capability signal
    self._sl_ang_sat = False     # un-fused angle-only saturation half (curvLim already isolates the curvature half of the fused "sat" flag)
    self._speed_limit = 0.0         # OSM speed limit (m/s, 0 = none) from mapd
    # mapd220-2pnw PHASE 1: mapd v2.2.0 mapdOut fields (@24/@26), bridged via mem params
    # (MapHighwayClass/MapConditionalSpeedLimit — see mapd_configd.py). PURE OBSERVATION: logged
    # only, never gates any curve/speed-limit decision here. See docs/MAPD-V220-UPGRADE.md.
    self._hwy_class = None          # HighwayClass enum name, e.g. "motorway" (None = no data yet)
    self._cond_spd_lim = ""         # raw OSM maxspeed:conditional text; "" = none
    # waysel2pnw (PURE OBSERVATION): how confident mapd is about WHICH way we are on, and how far off
    # its centreline. Answers "was the map even looking at our road?" when a curve target is absurd.
    self._way_sel = None            # current / predicted / possible / extended / fail (None = no data)
    self._way_off = None            # metres from the selected way's centreline (None = no data)
    self._frame = 0
    # telemetry / logging (display + diagnostics only — never gates control)
    self._last_mode = "off"         # last logged mode: off / chill / experimental
    self._tele_last = 0.0           # monotonic stamp of last CESStatus publish
    self._tick_last = 0.0           # monotonic stamp of last breadcrumb tick
    self._steer_tick_last = 0.0     # cessteerlog2pnw: monotonic stamp of last CES-off steer breadcrumb
    self._steer_event_seen_id = None  # steerevent2pnw: last SteerEvent.evId already appended (edge dedup;
                                       #   evId is now a per-process-salted STRING, see I2 review fix)
    self._steer_event_frame = 0       # steerevent2pnw B1: call counter -- throttles the mem-param GET
                                       #   itself to ~5 Hz instead of every ~100 Hz call
    self._steer_event_raw_last = None  # steerevent2pnw B1: last raw SteerEvent bytes seen -- skip
                                        #   json.loads entirely when unchanged since the last GET
    self._last_decide_t = None      # monotonic stamp of last state-machine step (for real dt)
    self._small_path, self._small_frame = None, -1   # bigdrive3pnw: small_path() of the modelV2 with this frame number
    self._bs_l = False              # bsm2pnw: last-seen blind-spot booleans (telemetry only —
    self._bs_r = False              #   proves BSM liveness in ces_events; never gates control here)
    # parkgate2pnw: the gear, sampled once per cycle in experimental_request(), used for TWO things:
    #   (1) the `gear`/`park` fields now on every record -- ces_events carried NO gear/park field at
    #       all, which is exactly why 93.7% parked content went unnoticed for months, and why a red-
    #       light stop (gear drive, vEgo 0) read the same as a charging session (gear park, vEgo 0);
    #   (2) the ~1 Hz breadcrumb gate below. Live carState, not the GearPark param: this IS the
    #       control path (CLAUDE.md Rule 3 prefers carState here), and the param would add a file
    #       read per tick to fetch a fact already in hand.
    self._gear = None               # capnp gearShifter enum, or None until a carState has been seen
    self._gear_name = None          # str(enum) -- the BARE name ('park'). A LOG field, never compared.
    self._v_ego_raw = None          # raw carState vEgo (None = unread), for the gate's moving interlock
    self._park_gate = ParkTickGate()
    self._park_err_t = None         # monotonic time of the last logged park-gate failure
    self._park_err_n = 0            # park-gate failures since that log line
    self._batt_sched = BattSchedule()  # chargelog2pnw: when an {"ev":"batt"} record is written
    self._batt_err_t = None
    self._batt_err_n = 0
    # True = the gate may suppress. Starts False so that until RecordWhileParked has been read even
    # once, the log keeps its old full-rate behaviour (Rule 2: an unread kill switch must not cost
    # telemetry). _read_params() sets it on the very first cycle (frame 0).
    self._park_gate_on = False
    self._rwp_err_t = None          # monotonic time of the last logged RecordWhileParked read failure
    self._rwp_err_n = 0             # RecordWhileParked read failures since that log line
    self._event_log_ok = False      # persistent "each adoption" trail (CES_EVENT_LOG)
    self._append_fail = 0           # stophold2pnw (C): consecutive _append_event failures (0 = healthy)
    try:
      os.makedirs(os.path.dirname(CES_EVENT_LOG), exist_ok=True)
      self._event_log_ok = True
    except Exception:
      self._event_log_ok = False
    # stophold2pnw (D): car identity in every record — `shadow` stopped being a car discriminator
    # the day Alpha-Long became an A/B switch on the Lightning (2026-07-12 session misattribution).
    self._car = str(getattr(CP, 'carFingerprint', '') or '') if CP is not None else ''
    # capability view (driver directive 2026-07-11: check CAPABILITIES, never fingerprints here —
    # pnw_vehicle.PnwVehicle is the one place that maps cars to features):
    #   _long_ok -> openpilot owns longitudinal (planner actuation)
    #   _shadow  -> CES runs shadow with ICBM as the actuator (stock-ACC buttons, no op-long)
    veh = PnwVehicle(CP)
    self._veh = veh                        # curveslow-lightning: per-car curve-speed penalty (ICBM apex)
    # curvedblive2pnw: the learned curve database, LIVE on ICBM's curve target (curvedb_live.py). Loads in its
    # own thread; OFF (and saying why in every record) on any car without the capability or with the kill switch.
    # ovrcar2pnw: the per-curve A limits (curve_brain.Overrides), for the platform the capability names; a car without it never
    # opens /data/pnw/curve_overrides.json.
    self._roaddb = CurveDbLive(veh.curvedb_v2_live, a_override=veh.curvedb_v2_lat_a,
                               overrides=(Overrides(platform=veh.curve_override_platform)
                                          if veh.curvedb_v2_live and veh.curve_override_platform else None))
    if veh.lightning_curve_slow:
      cloudlog.event("curvedb_v2_cfg", live=veh.curvedb_v2_live, switch=veh._curve_cfg["curvedb_v2_live"],
                     lat_a=veh.curvedb_v2_lat_a if veh.curvedb_v2_lat_a is not None else "mapd",
                     path=pnw_vehicle_module.CURVE_CONFIG_PATH)
    # icbmslow2pnw / Rule 2: _load_curve_config() is silent, so a /data/pnw/curve.json that sets
    # icbm_map_floor_frac to 0 would turn the map-rating floor off with nothing anywhere saying so.
    # One line per selfdrived start, only on the cars the floor can act on. Not put in
    # _load_curve_config itself: PnwVehicle is constructed by UI code too, repeatedly.
    if veh.lightning_curve_slow:
      cloudlog.event("ces_icbm_map_floor_cfg", frac=veh._curve_cfg["icbm_map_floor_frac"],
                     vis_frac=veh._curve_cfg["icbm_vis_floor_frac"],     # curvefix2pnw Part B
                     map_scale=veh.icbm_map_scale, path=pnw_vehicle_module.CURVE_CONFIG_PATH)
    # curveshape2pnw: the measured-shape stage (icbm_shape.py). Lightning only via the capability; "shadow" by default
    # (owner answer 7) -- it computes and logs, and hands ICBM nothing until curve.json says "live".
    self._icbm_shape = ShapeStage(veh.icbm_shape, veh.icbm_shape_why, veh.icbm_shape_lat_a, veh.icbm_shape_lat_a_70)
    self._icbm_eff_fn = None
    self._icbm_k_t = None
    if veh.lightning_curve_slow:
      shape_cfg = dict(mode=veh.icbm_shape, why=veh.icbm_shape_why, lat_a=veh.icbm_shape_lat_a,
                       lat_a_70=veh.icbm_shape_lat_a_70, path=pnw_vehicle_module.CURVE_CONFIG_PATH)
      if veh.icbm_shape_why.startswith(("INVALID", "default (curve.json unreadable")):
        cloudlog.error(f"icbm_shape: curve.json icbm_shape NOT honoured -- {veh.icbm_shape_why}")
      cloudlog.event("icbm_shape_cfg", **shape_cfg)
    # curvebrain2pnw 1/8: the shared curve brain's config, once per selfdrived start on the car whose VTSC may consume it
    # (curve.json's "tesla" section is parsed only there). NOTHING CONSUMES IT YET. lat_a is the configured value; the
    # live one is capped at openpilot's lateral clip - PnwVehicle.CURVE_LAT_CLIP_MARGIN at each speed.
    if veh.curve_brain_vtsc:
      if veh.curve_brain_why.startswith(("INVALID", "default (curve.json")):
        cloudlog.error(f"curve_brain: curve.json tesla section NOT honored -- {veh.curve_brain_why}")
      cloudlog.event("curve_brain_cfg", mode=veh.curve_brain, why=veh.curve_brain_why, lat_a=veh.curve_lat_a_cfg,
                     clip_margin=pnw_vehicle_module.CURVE_LAT_CLIP_MARGIN, path=pnw_vehicle_module.CURVE_CONFIG_PATH,
                     vtsc_release_later=veh.vtsc_release_later, vtsc_notch_vego=veh.vtsc_notch_from_vego,
                     vtsc_hold_envelope=veh.vtsc_hold_envelope, vtsc_db_first=veh.vtsc_db_first)
    # curvebrain2b2pnw: the Tesla's need layer -- loads the SAME curve DB file the Lightning uses (read-only index, own
    # thread) and publishes the CurveBrain mem-param VTSC reads. None on any car without the capability.
    self._curve_brain = CurveBrain(veh) if veh.curve_brain_vtsc else None
    # wheelweight2pnw stage 2: the car's own vehicle model, for pricing curves toward a detected wheel weight (ww_price_pnw)
    self._ww_vm = None
    if veh.wheel_weight_detect:
      try:
        self._ww_vm = raven_clamp_vm()
      except Exception:
        cloudlog.exception("curve_brain: wheel-weight vehicle model FAILED to build -- curve-DB rows are NOT offset-priced this drive")
    self._cb_last_pub = 0.0
    self._cb_err_t = None
    self._cb_err_n = 0
    self._rain_err_t = None                # silentexc3pnw: monotonic time of the last logged RainMode push failure
    self._rain_err_n = 0                   # silentexc3pnw: RainMode push failures since that log line
    self._long_ok = veh.op_long
    self._shadow = veh.ces_shadow
    # icbm2pnw: latched driver set speed while a curve cap is active (see icbm_curve_target), a
    # publish throttle for the IcbmTarget mem-param heartbeat, and the last published target +
    # stock-ACC readings for the ces_events closed-loop trace.
    self._icbm_ceiling = None
    self._icbm_last_pub = 0.0
    self._icbm_last_target = None
    self._icbm_src = None                  # curveslow-lightning: "map"/"vis"/None for the drive log
    self._icbm_vis_raise, self._icbm_vis_v, self._icbm_vis_fed, self._icbm_vis_k0 = None, None, False, None   # icbmvisraise2pnw
    # curvedbtel2pnw section 3.4: the candidate _icbm_src names. `_cand_pt` is the (lat, lon),
    # resolved at the position the distance was measured from (see _icbm_step) -- that point is what
    # reaches ces_events as mapLat/mapLon, so they locate ICBM's candidate and not CES's nearer 10 s
    # one. `_cand_d` is ICBM's own distance and is a PRESENCE FLAG only: it is never emitted (mapCandD
    # is re-derived from the record's own fix), it only says "a map candidate was latched this tick".
    # Both null unless the source is an actual map point ("map"/"far"): vision/gpsHold/restore have
    # no map coordinate, and inventing one would put a real node under a source that never used it.
    self._icbm_cand_d = None
    self._icbm_cand_pt: tuple = (None, None)
    # icbmslow2pnw: the map-rating floor applied this tick (m/s; 0.0 = none) and whether it
    # actually gave penalty back. Telemetry-visible as icbmMapFlr / icbmMapFlrHit for the same
    # reason icbmFlr/icbmFlrHit are: without both, a drive log cannot tell "the floor never
    # applied" from "the floor applied and changed nothing".
    self._icbm_map_flr = 0.0
    self._icbm_map_flr_hit = False
    # curvefix2pnw: the turn direction the Lightning penalty used this tick (icbmLeft; None = no target) and where it
    # came from (icbmLeftSrc: vis/map/far/unknown/err). Never logged before -- an inverted vision sign hid for 2 months.
    self._icbm_left = None
    self._icbm_left_src = None
    # icbmrestore2pnw: the cap->clear->restore episode machine + the current direction for telemetry
    self._icbm_ep = IcbmEpisode()
    self._icbm_dir = None                  # "dec" while capping, "inc" while restoring, None idle
    # curvefloor2pnw: debounced posted limit currently backing the ICBM floor (0.0 = no floor), and
    # whether the floor actually RAISED the target this tick. Both telemetry-visible (icbmFlr/
    # icbmFlrHit) so a drive can show the floor working instead of leaving it to inference --
    # the same trap waysel2pnw fell into when its fields never reached ces_events.
    self._icbm_floor_lim = 0.0
    self._icbm_floor_pend = None   # (candidate_limit, first_seen) while a RISE settles
    self._icbm_rcap_state = None   # icbmrestorecap2pnw: icbm_restore_limit carry-over
    self._icbm_rcap = 0.0          # icbmrestorecap2pnw: the restore cap in force (m/s), 0 = none
    self._icbm_rhold_a = None      # restorehold2pnw: predicted lat accel at the restore's target (None = not evaluated)
    self._icbm_rhold_src = None    # restorehold2pnw: "poly"/"vis" while a restore is held, else None
    self._icbm_rhold_on = False    # restorehold2pnw: change-only log state
    self._icbm_rhold_t0 = None
    self._icbm_rhold_blind_why = None   # restorehold2pnw F3: change-only "blind restore" state
    self._icbm_floor_hit = False
    # icbmconsist2pnw: the POINT-MATCHED polyline reading beside mapd's own target -- telemetry only,
    # nothing reads these for control. icbmKAtGap is the load-bearing one: it says how far the nearest
    # measurable triplet fell from mapd's point, i.e. whether comparing them is legitimate at all.
    self._icbm_k_at = 0.0
    self._icbm_k_at_d = 0.0
    self._icbm_k_at_n = 0
    self._icbm_k_at_gap = 0.0
    self._icbm_err_last = -1e9      # rule-2 throttle for the _icbm_step failure log below
    self._stock_set = 0.0
    self._stock_on = False
    # pullaway2pnw: stateful evidence for the below-floor lead-pull-away exception (monotonic
    # dRel rise + model-stop recency). Feeds sig["lead_opening"]; pure logic stays in decide_active.
    self._pullaway_trk = PullAwayTracker()
    # greenlight2pnw/greenlead2pnw: ALWAYS-ON standstill dings (driver decision 2026-07-12: no
    # toggle). Runs every cycle BEFORE the CES-enabled gate so it works with CESMode off too.
    # selfdrived reads .green_light / .lead_departing (each True for exactly one cycle per firing)
    # and raises the matching alert event. _gl_ev_pending is the one-shot "glEv" marker the next
    # ces_events record consumes (records are ~1 Hz, firings are one 100 Hz tick — a latch, not a
    # per-tick flag, or every event would be invisible in the breadcrumb).
    self._gl = GreenLightDetector()
    self._gl_last_t = None
    self.green_light = False
    self.lead_departing = False
    self._gl_ev_pending = None
    # icbmmapfirst2pnw: start-gate telemetry — WHY a would-be new episode was suppressed this tick
    # ("inCurve" / "visCovered" / "visLate" / None) + the map coverage reach (m; 0 = mapd blind/dead,
    # the mapd-liveness evidence for the field logs). Display/log only — never gates control here.
    self._icbm_gate = None
    self._icbm_map_reach = None
    # curvelead2pnw: lead-continuity clock + this tick's lead-pace / map-claim telemetry (_curvelead_note).
    self._icbm_lead_trk = IcbmLeadTrack()
    _curvelead_clear(self)
    # curvedbtel2pnw (CURVEDB2PNW.md sections 3.1-3.6): the 100 Hz curvature/disqualifier accumulator
    # every ces_events record drains, plus the two per-tick samples that go with it. TELEMETRY ONLY --
    # no control path reads any of this. See CurvePeak's docstring for why it cannot live in a daemon.
    self._curve_peak = CurvePeak()
    self._pose_k = None             # section 3.1: deviceMotion-derived achieved curvature, this tick (signed)
    self._str_tq = None             # section 3.6: driver steering torque (per-car scale), this tick
    self._curve_err_t = None        # rule-2 throttle for the _curve_peak_step failure log
    self._curve_err_n = 0           # failures since that log line
    # icbmfalsify2pnw: the running cap's arrival evidence (min_d / prev_d / held / measurement age).
    _icbm_falsify_reset(self)
    self._icbm_falsify_err = None
    # curvedbshadow2pnw (CURVEDB2PNW.md Phase 2, SHADOW ONLY): the learned curve database says what
    # it WOULD have done on every ICBM map/far decision and writes a log line. NOTHING READS THE
    # ANSWER -- `_cdb` is touched in exactly two places below (the 100 Hz `tick` feed, whose return
    # is discarded, and the `**`-splat of `record()` into _event_record's dict). The one other
    # path is the writer queue: `_event_writer_main` calls write_line and `_drop` calls note_queue_drop
    # on the queued shadow, as discarded statements. tests/test_curvedb_read_boundary.py fails if
    # that ever stops being true.
    self._cdb = CurveDBShadow(self._car, sink=self._enqueue_event)    # curvedbasync2pnw: obs writes go via the ces_events writer thread

  def _set_mode(self, mode: int):
    """Apply a CESMode change: pick the gentle vs default dwell and (re)build the state machine only
    when the gentle flag actually flips, so we don't reset the dwell every ~1 Hz read."""
    gentle = C.ces_is_gentle(mode)
    if mode != self._mode or gentle != self._gentle:
      if gentle != self._gentle:
        if gentle:
          self._sm = ConditionalExperimentalSwitching(C.GENTLE_EXP_MIN_DWELL_S, C.GENTLE_CHILL_MIN_DWELL_S)
          self._ces2 = Ces2Core(C.GENTLE_EXP_MIN_DWELL_S, C.GENTLE_CHILL_MIN_DWELL_S)
        else:
          self._sm = ConditionalExperimentalSwitching()
          self._ces2 = Ces2Core()
      self._mode = mode
      self._gentle = gentle

  def _read_params(self):
    if self._frame % max(1, int(1.0 / DT_CTRL)) == 0:   # ~1 Hz (selfdrived steps at 100 Hz / DT_CTRL)
      # silentexc3pnw: logs its own read failures. cesmodehold2pnw: holds the last good mode through a failed read for
      # C.CES_MODE_HOLD_S. It never raises (every read, the hold and every log line are guarded inside it), so the
      # silent `except Exception: mode = CES_MODE_OFF` that sat here could not run and is gone; selfdrived's own
      # guard around experimental_request() still backstops it.
      self._set_mode(C.read_ces_mode(self.params, who="CES"))
      # rain2pnw: push the live wet-weather tier into the capability view (used by the ICBM curve
      # target below; applies in shadow too). Defensive — never let a param hiccup break _read_params.
      try:
        self._veh.set_rain_tier(self.params.get("RainMode", return_default=True))
      except Exception as e:
        # silentexc3pnw (Rule 2): was `except Exception: pass`. Fallback unchanged: the capability view keeps its last
        # rain tier, so ICBM's curve targets keep the old wet-weather margin. An unset RainMode reads its "0" default
        # and set_rain_tier() maps None / garbage to 0 itself, so neither reaches here; UnknownKeyName on a
        # params_keys.h / params_pyx.so mismatch or a code defect does. Logged once, then at most once per
        # CURVELEAD_ERR_LOG_S (60 s) with a count, own state (this runs ~1 Hz inside selfdrived's guarded call).
        self._rain_err_n += 1
        now = time.monotonic()
        if self._rain_err_t is None or now - self._rain_err_t >= CURVELEAD_ERR_LOG_S:
          cloudlog.exception(f"ces_pnw: RainMode unreadable ({type(e).__name__}) -- the rain tier stays at its last value " +
                             f"while this lasts ({self._rain_err_n} failure(s) since the last log)")
          self._rain_err_t = now
          self._rain_err_n = 0
      # parkgate2pnw: the kill switch, read OUTSIDE the `if self._enabled:` block below because the
      # CES-off "steer" breadcrumb (_steer_log_step) is gated too and runs precisely when CES is off.
      # parknorec2pnw registered RecordWhileParked as the one switch for "record in Park anyway", so
      # no new param key is added here (a new key would need a params_pyx.so rebuild on the car).
      try:
        self._park_gate_on = not self.params.get_bool("RecordWhileParked")
      except Exception as e:
        # Rule 2: keep the LAST known value -- on the first-ever failure that is False, i.e. the gate
        # stays open and the breadcrumb logs at full rate exactly as it did before this feature.
        self._rwp_err_n += 1
        now = time.monotonic()
        if self._rwp_err_t is None or now - self._rwp_err_t >= CURVELEAD_ERR_LOG_S:
          cloudlog.exception(f"ces_pnw: RecordWhileParked unreadable ({type(e).__name__}) -- the ces_events park " +
                             f"gate holds its last state (may_suppress={self._park_gate_on}) " +
                             f"({self._rwp_err_n} failure(s) since the last log)")
          self._rwp_err_t = now
          self._rwp_err_n = 0
      # CES is meaningful only when openpilot owns longitudinal (same gate as ExperimentalMode) —
      # except in Lightning shadow mode, where the pipeline runs for telemetry/display only.
      self._enabled = (self._long_ok or self._shadow) and C.ces_enabled(self._mode)
      if self._enabled:
        self._toggles = _toggles_from_params(self.params)
        try:
          self._button = C.read_ces_button(self.params, self._long_ok)
        except Exception:
          note_fail("ces_pnw", "CESButtonState")
          self._button = C.BTN_CES
        # ces2core2pnw: CES2 live flag (default OFF = shadow-only; any read failure -> OFF)
        try:
          self._ces2_live = bool(self.params.get_bool("Ces2Core"))
        except Exception:
          note_fail("ces_pnw", "Ces2Core")
          self._ces2_live = False
        self._read_map()
    self._frame += 1

  def _read_map(self):
    """Refresh map-curve inputs + GPS + OSM speed limit from the pfeiferj mem params (defensive — any
    failure => no map curve, vision fallback still works). GPS + speed limit are read regardless of
    the curves toggle because the event log wants them at all times."""
    # icbmcurv2pnw: clear BEFORE anything can return, so icbmK* always describe the polyline cached
    # on THIS refresh or nothing at all. Measured further down, once _map_targets and the GPS fix are
    # both fresh. Resetting next to the measurement instead would let the mem_params early-return
    # below clear _map_targets while icbmK* kept the PREVIOUS refresh's numbers -- a stale reading
    # that is indistinguishable from a live one, which is the exact failure mode this whole change
    # exists to remove.
    self._icbm_k = 0.0
    self._icbm_k_dist = 0.0
    self._icbm_k_v = 0.0
    self._icbm_k_n = 0
    self._icbm_k_ahead = True
    self._icbm_k_t = None     # curveshape2pnw: the refresh stamp of the reading above (ShapeLatch); None = no reading
    if self.mem_params is None:
      self._map_targets = []
      return
    # map curve targets — only when the curve condition is enabled
    if self._toggles.get("curves", True):
      try:
        self._map_targets = self.mem_params.get("MapTargetVelocities", return_default=True) or []
      except Exception:
        note_fail("ces_pnw", "MapTargetVelocities")
        self._map_targets = []
    else:
      self._map_targets = []
    # GPS (lat/lon/bearing) — always (map-curve distance + logging)
    try:
      pos = self.mem_params.get("LastGPSPositionPnw", return_default=True)
      if isinstance(pos, (bytes, str)):
        pos = json.loads(pos)
      self._cur_lat = float(pos["latitude"]); self._cur_lon = float(pos["longitude"])
      self._cur_bearing = float(pos.get("bearing", 0.0))
      self._gps_src = pos.get("src")   # gpssel2pnw: "car" | "device"; None = written before gpsfix2pnw
      self._gps_fix_ts = float(pos["fix_ts"]) if pos.get("fix_ts") is not None else None   # gpslag2pnw
    except Exception:
      note_fail("ces_pnw", "LastGPSPositionPnw")
      self._cur_lat = self._cur_lon = self._cur_bearing = None
      self._gps_src = self._gps_fix_ts = None
    # icbmcurv2pnw: measure the polyline geometry ICBM is about to act on. TELEMETRY ONLY -- no
    # control path reads these, and polyline_curvature() is pure and documented never to raise.
    # WHY IT LIVES HERE AND NOT IN VTSC: vtsc_controller.py:283 runs the same call, but its own
    # guard comment (:278) says the measurement "exists only with CESMode>0 AND op-long AND
    # VtscMapCurves=1". ICBM is the STOCK-ACC path -- op-long is False by definition on this truck --
    # so that measurement never runs here, and `mapKN` reads 0 on every Lightning tick. That is why
    # a mapd target of 20.3 m/s on a straight 70 mph road (2026-09-06 13:15) had nothing to
    # contradict it. Measuring on THIS path is the prerequisite for any consistency check.
    # DELIBERATELY NOT GATED to the Lightning: no fingerprint branches in feature code (the
    # capability-view rule), and on the Tesla -- where VTSC measures the same polyline with the same
    # A_LAT_TARGET (2.5 in both the DEFAULT and GENTLE profiles) -- icbmK/mapK on the same tick are a
    # free equality check on this wiring, from real drive data, at no risk.
    if self._map_targets and self._cur_lat is not None and self._cur_lon is not None:
      k, kd, kv, kn, kahead = polyline_curvature(self._map_targets, self._cur_lat, self._cur_lon,
                                                 MAP_SOURCE_HORIZON_M, VTSC_A_LAT, self._cur_bearing)
      self._icbm_k = float(k)
      self._icbm_k_dist = float(kd)
      # isfinite, not `== inf`: a NaN would serialise as a bare `NaN` token, which is not valid JSON
      # and would lose the WHOLE tick's snapshot, not just this field (same trap as mapKV).
      # CONSEQUENCE, and it bites the obvious way round: icbmKV == 0.0 encodes "NO FINITE BOUND"
      # (v_safe is inf on a straight road) as well as "unmeasurable". It NEVER means "0 m/s". Compare
      # in curvature space (icbmK) -- a speed comparison against icbmKV fails on the straightest
      # possible road, which is backwards. See docs/pnw/ICBMCURV2PNW.md section 5.
      self._icbm_k_v = float(kv) if math.isfinite(kv) else 0.0
      self._icbm_k_n = int(kn)
      self._icbm_k_ahead = bool(kahead)
      self._icbm_k_t = time.monotonic()
    # cargps2pnw: the CAR's own GPS fix (Lightning, Tesla HW3: teslagps2pnw), published by its carstate, on the Ford from the GWM's
    # APIMGPS messages at 1 Hz. Logged ALONGSIDE the device's own fix above, never instead of it --
    # nothing here or downstream consumes it, this is a side-by-side comparison channel so a drive
    # can show whether the truck's roof antenna actually beats the device's windshield view when it
    # matters (cold start, urban canyon). On a car without a publisher the key never appears and `car_gps` logs as None.
    try:
      cg = self.mem_params.get("CarGps", return_default=True)
      if isinstance(cg, (bytes, str)):
        cg = json.loads(cg)
      self._car_gps = cg if isinstance(cg, dict) and "lat" in cg else None
    except Exception:
      note_fail("ces_pnw", "CarGps")
      self._car_gps = None
    # OSM speed limit (m/s; 0 = none) — for the coarse highway guess in the log
    try:
      sl = self.mem_params.get("MapSpeedLimit", return_default=True)
      self._speed_limit = float(sl) if sl not in (None, "", b"") else 0.0
    except Exception:
      note_fail("ces_pnw", "MapSpeedLimit")
      self._speed_limit = 0.0
    # mapd220-2pnw PHASE 1: mapd v2.2.0 highwayClass/conditionalSpeedLimit — logging only (see
    # _event_record). Same cross-process mem-param read pattern as MapSpeedLimit just above.
    try:
      hc = self.mem_params.get("MapHighwayClass", return_default=True)
      self._hwy_class = str(hc) if hc not in (None, "", b"") else None
    except Exception:
      note_fail("ces_pnw", "MapHighwayClass")
      self._hwy_class = None
    try:
      csl = self.mem_params.get("MapConditionalSpeedLimit", return_default=True)
      self._cond_spd_lim = str(csl) if csl not in (None, b"") else ""
    except Exception:
      note_fail("ces_pnw", "MapConditionalSpeedLimit")
      self._cond_spd_lim = ""
    # waysel2pnw: same cross-process mem-param pattern. Both stay None when mapd is DEAD (the bridge
    # self-clears them) -- but note they do NOT protect against an OLD mapd: capnp's default for
    # waySelectionType is ordinal 0, which is `current`, so a binary that never sets the field would
    # log a confident "current" rather than nothing. Only reachable with a pre-v2.0.0 binary behind
    # /data/mapd/.override; the pin is v2.3.1 and mapd has set it unconditionally since v2.0.0.
    try:
      ws = self.mem_params.get("MapWaySel", return_default=True)
      self._way_sel = str(ws) if ws not in (None, "", b"") else None
    except Exception:
      note_fail("ces_pnw", "MapWaySel")
      self._way_sel = None
    try:
      wo = self.mem_params.get("MapWayOffset", return_default=True)
      self._way_off = float(wo) if wo not in (None, "", b"") else None
    except Exception:
      note_fail("ces_pnw", "MapWayOffset")
      self._way_off = None
    # VTSC applied cap + state — logging only (see _event_record)
    try:
      vt = self.mem_params.get("VTSCStatus", return_default=True)
      if isinstance(vt, (bytes, str)):
        vt = json.loads(vt)
      vt = {} if vt is None else vt   # not published yet (plannerd not running) is normal, not a failure
      self._vtsc_cap = round(float(vt["cap"]), 1) if vt.get("engaged") else None
      self._vtsc_state = vt.get("state")
      # vtsctele2pnw: penalty components VTSC actually applied this cycle (Lightning hump penalty
      # m/s, road pitch rad it used, apex turn direction "L"/"R"/"") — so over/under-slow curve
      # forensics read the real inputs instead of inferring descent/left multipliers after the fact.
      pen, pitch = vt.get("pen"), vt.get("pitch")
      self._vtsc_pen = round(float(pen), 2) if pen is not None else None
      self._vtsc_pitch = round(float(pitch), 4) if pitch is not None else None
      self._vtsc_dir = str(vt.get("dir") or "")
      # curvefloor2pnw / mapcurv2pnw: WHY each curve source did or didn't bind. Without ingesting
      # these here they never leave /dev/shm -- VTSCStatus is volatile and overwritten at 5 Hz, and
      # this cherry-picking read was the ONLY consumer, so the fields published by 62a51a4772 were
      # being computed and thrown away. That made the drive-replay they exist for impossible.
      # waysel2pnw: apexCurvature/apexDist/vCurveSafe are the FINAL post-fold values that actually set
      # the cap -- they were already being published here and discarded by this very list, so the cap's
      # own curvature had to be back-computed from the cap. curveWin/rsnMap/rsnVis say which source won.
      self._vtsc_tele = {k: vt.get(k) for k in VTSC_TELE_KEYS} if vt else {}
    except Exception:
      note_fail("ces_pnw", "VTSCStatus")
      self._vtsc_cap = self._vtsc_state = None
      self._vtsc_pen = self._vtsc_pitch = None
      self._vtsc_dir = ""
      self._vtsc_tele = {}
    # satele2pnw: speedadjust (police cap + limit-drop trim) internals — logging only. Same volatile
    # /dev/shm channel and same cherry-pick requirement as VTSCStatus above: without this read the
    # fields never leave the mem-param. Prefixed "sa" so they cannot collide with VTSC's keys in the
    # flattened tick record. Driver directive 2026-08-21 (the undiagnosable stuck-at-47-mph episode).
    try:
      st = self.mem_params.get("SpeedAdjustStatus", return_default=True)
      if isinstance(st, (bytes, str)):
        st = json.loads(st)
      # Fable review 2026-08-21: this list MUST cover every key _publish_status() emits, or the
      # missing ones evaporate in /dev/shm -- the exact trap satele2pnw's own commit message named,
      # and it had already caught vCruise + polKey (published, never picked up, while
      # params_keys.h advertised polKey as reaching ces_events).
      self._sa_tele = {"sa" + k[0].upper() + k[1:]: st.get(k) for k in SA_TELE_KEYS} if st is not None else {}   # None: not published yet
    except Exception:
      note_fail("ces_pnw", "SpeedAdjustStatus")
      self._sa_tele = {}
    # stopgo2pnw: stop/launch forensics (plannerd) -- logging only. Same /dev/shm channel and cherry-pick rule as SpeedAdjustStatus above.
    # Absent / unreadable is NORMAL while plannerd is not running (parked, offroad) -> keys null; a read that RAISES is logged (Rule 2).
    try:
      sg = self.mem_params.get("StopGoStatus", return_default=True)
      if isinstance(sg, (bytes, str)):
        sg = json.loads(sg)
      self._stopgo_tele = {k: sg.get(k) for k in STOPGO_TELE_KEYS} if isinstance(sg, dict) else {}
    except Exception as e:
      sg = None
      self._stopgo_tele = {}
      now_sg = time.monotonic()
      if now_sg - (getattr(self, "_stopgo_err_t", None) or -1e9) > 60.0:
        self._stopgo_err_t = now_sg
        cloudlog.error(f"stopgo2pnw: StopGoStatus read FAILED ({type(e).__name__}: {e}) -- stop/launch telemetry is null")
    if isinstance(sg, dict) and sg.get("wouldStart") is not None:
      self._would_start_line(sg["wouldStart"])
    # brakelamp2pnw: logging only. Absent on every car but the Lightning; a status older than 3 s is not shown (it is written at 4 Hz).
    try:
      fl = self.mem_params.get("FordLatStatus", return_default=True)
      live = isinstance(fl, dict) and 0. <= time.monotonic() - (fl.get("mono") or -1e9) < 3.
      self._brake_lamp_tele = {k: fl.get(k) if live else None for k in BRAKE_LAMP_TELE_KEYS}
    except Exception:
      self._brake_lamp_tele = {}
      now_bl = time.monotonic()
      if now_bl - (getattr(self, "_brake_lamp_err_t", None) or -1e9) > 60.0:
        self._brake_lamp_err_t = now_bl
        cloudlog.exception("brakelamp2pnw: FordLatStatus read failed, no brake lamp telemetry")
    # lanecenter2pnw telemetry: lane-centering trim status — logging only (see _event_record).
    # Same cross-process read as VTSCStatus just above: controlsd (100 Hz) publishes to
    # /dev/shm/params at ~5 Hz, this reads it at ~1 Hz. Fully defensive — any missing key, wrong
    # type, or malformed JSON degrades to the same None/"off" defaults set in __init__ rather than
    # raising; a stale telemetry read can never affect CES's own decisions (this method's output is
    # display/log-only throughout).
    try:
      lc = self.mem_params.get("LaneCenterStatus", return_default=True)
      if isinstance(lc, (bytes, str)):
        lc = json.loads(lc)
      # Before controlsd's first publish (feature/CES just started) the key reads back as None; treat
      # anything that isn't a dict as an empty "no data yet" row so every field cleanly defaults to
      # None below, instead of throwing an AttributeError into the except once per second until live.
      if not isinstance(lc, dict):
        lc = {}
      corr = lc.get("corr")
      self._lc_corr = round(float(corr), 5) if corr is not None else None
      self._lc_act = bool(lc.get("act", False))
      self._lc_gate = str(lc.get("gate")) if lc.get("gate") is not None else None
      err = lc.get("err")
      self._lc_err = round(float(err), 2) if err is not None else None
      p1, p2 = lc.get("p1"), lc.get("p2")
      self._lc_p1 = round(float(p1), 2) if p1 is not None else None
      self._lc_p2 = round(float(p2), 2) if p2 is not None else None
      s1, s2 = lc.get("s1"), lc.get("s2")
      self._lc_s1 = round(float(s1), 2) if s1 is not None else None
      self._lc_s2 = round(float(s2), 2) if s2 is not None else None
      ystd = lc.get("yStd")
      self._lc_ystd = round(float(ystd), 2) if ystd is not None else None
      w = lc.get("w")
      self._lc_w = round(float(w), 2) if w is not None else None
      lim_n = lc.get("limN")
      self._lc_lim_n = int(lim_n) if lim_n is not None else None
      # lcramp2pnw (Fable A1 2026-09-05): spdA was published to LaneCenterStatus but never
      # cherry-picked here, so the ramp was INVISIBLE in ces_events -- the same trap as
      # [[vtscstatus-telemetry-not-logged]]. Without it a drive cannot show whether the ramp
      # engaged at the moment of a complaint, which is the whole reason it was added.
      spd_a = lc.get("spdA")
      self._lc_spd_a = round(float(spd_a), 3) if spd_a is not None else None
    except Exception:
      note_fail("ces_pnw", "LaneCenterStatus")
      self._lc_corr = self._lc_err = None
      self._lc_p1 = self._lc_p2 = self._lc_s1 = self._lc_s2 = None
      self._lc_ystd = self._lc_w = None
      self._lc_lim_n = None
      self._lc_spd_a = None
      self._lc_act = False
      self._lc_gate = None
    # steerlimit-log2pnw telemetry: steering-limit status — logging only (see _event_record). Same
    # cross-process read as LaneCenterStatus just above: controlsd (100 Hz) publishes to
    # /dev/shm/params at ~5 Hz, this reads it at ~1 Hz. Fully defensive — any missing key, wrong
    # type, or malformed JSON degrades to the same None/False defaults set in __init__ rather than
    # raising; a stale telemetry read can never affect CES's own decisions (this method's output is
    # display/log-only throughout). See docs/STEERING-LIMITS.md.
    try:
      sl = self.mem_params.get("SteerLimitStatus", return_default=True)
      if isinstance(sl, (bytes, str)):
        sl = json.loads(sl)
      # Before controlsd's first publish the key reads back as None; treat anything that isn't a dict
      # as an empty "no data yet" row so every field cleanly defaults below, same pattern as lc above.
      if not isinstance(sl, dict):
        sl = {}
      self._sl_curv_lim = bool(sl.get("curvLim", False))
      self._sl_safe_lim = bool(sl.get("safeLim", False))
      ang_des = sl.get("angDes")
      self._sl_ang_des = round(float(ang_des), 2) if ang_des is not None else None
      ang_act = sl.get("angAct")
      self._sl_ang_act = round(float(ang_act), 2) if ang_act is not None else None
      ang_err = sl.get("angErr")
      self._sl_ang_err = round(float(ang_err), 2) if ang_err is not None else None
      self._sl_sat = bool(sl.get("sat", False))
      lat_dem = sl.get("latDem")
      self._sl_lat_dem = round(float(lat_dem), 3) if lat_dem is not None else None
      lat_max = sl.get("latMax")
      self._sl_lat_max = round(float(lat_max), 3) if lat_max is not None else None
      curv_max = sl.get("curvMax")
      self._sl_curv_max = round(float(curv_max), 5) if curv_max is not None else None
      # fordkappalog2pnw: commanded vs achieved curvature — same read/default pattern as the sl*
      # fields directly above, same dict, no separate publish/read cycle.
      k_cmd = sl.get("kCmd")
      self._sl_k_cmd = round(float(k_cmd), 6) if k_cmd is not None else None
      k_actl = sl.get("kActl")
      self._sl_k_actl = round(float(k_actl), 6) if k_actl is not None else None
      k_err = sl.get("kErr")
      self._sl_k_err = round(float(k_err), 6) if k_err is not None else None
      # steertele2pnw: same defensive get/default pattern as the sl* fields above, same dict, no
      # separate publish/read cycle.
      self._sl_lat_active = bool(sl.get("latActive", False))
      self._sl_ang_sat = bool(sl.get("angSat", False))
      # coopsteer-shadow2pnw: same dict, same defensive pattern. A missing key reads None -- and on
      # the Raven a None cpWhy therefore means "controlsd never published the fragment", which is
      # exactly the silent-evaporation failure this cherry-pick exists to make visible.
      cp_off = sl.get("cpOff")
      self._cp_off = round(float(cp_off), 3) if cp_off is not None else None
      cp_tgt = sl.get("cpTgt")
      self._cp_tgt = round(float(cp_tgt), 3) if cp_tgt is not None else None
      cp_cap = sl.get("cpCap")
      self._cp_cap = round(float(cp_cap), 2) if cp_cap is not None else None
      cp_why = sl.get("cpWhy")
      self._cp_why = str(cp_why) if cp_why is not None else None
      cp_tq = sl.get("cpTq")
      self._cp_tq = round(float(cp_tq), 3) if cp_tq is not None else None
      cp_rate = sl.get("cpRate")
      self._cp_rate = round(float(cp_rate), 2) if cp_rate is not None else None
      cp_cmd = sl.get("cpCmd")
      self._cp_cmd = round(float(cp_cmd), 3) if cp_cmd is not None else None
      cp_act = sl.get("cpAct")
      self._cp_act = bool(cp_act) if cp_act is not None else None
      cp_app = sl.get("cpApp")
      self._cp_app = round(float(cp_app), 3) if cp_app is not None else None
      self._long_p_tele = {k: sl.get(k) for k in LONG_P_TELE_KEYS}
    except Exception:
      note_fail("ces_pnw", "SteerLimitStatus")
      self._long_p_tele = {}
      self._sl_curv_lim = self._sl_safe_lim = self._sl_sat = False
      self._sl_ang_des = self._sl_ang_act = self._sl_ang_err = None
      self._sl_lat_dem = self._sl_lat_max = self._sl_curv_max = None
      self._sl_k_cmd = self._sl_k_actl = self._sl_k_err = None
      self._sl_lat_active = self._sl_ang_sat = False
      self._cp_off = self._cp_tgt = self._cp_cap = self._cp_why = None
      self._cp_tq = self._cp_rate = self._cp_cmd = None
      self._cp_act = self._cp_app = None
    # steerpower2pnw I3 review fix: append this refresh's (wall_time, bearing, gps_valid) sample to
    # the bounded history — see _nearest_bearing()/_BEARING_HIST_MAXLEN above. gps_valid mirrors the
    # exact "gps" test every record already uses (lat AND lon present); a no-fix sample is still
    # appended (bearing=None, gps_valid=False) so a lookup landing near it correctly resolves to "no
    # heading data at that time" instead of silently falling through to some other sample.
    self._bearing_hist.append((time.time(), self._cur_bearing,   # noqa: TID251 -- wall clock, ~1 Hz
                               self._cur_lat is not None and self._cur_lon is not None))
    _mapd_path_log(self)   # mapdpathlog2pnw: never raises (own guard)

  def enabled(self) -> bool:
    return self._enabled

  def status(self) -> str:
    return self._sm.status()

  def experimental_request(self, car_state, sm) -> bool:
    """True if CES wants Experimental this cycle. Reads params; advances the state machine.
    Safe to call always — returns False whenever CES is disabled (behavior-neutral)."""
    self._read_params()
    _wb_feed(self, car_state, time.monotonic())   # wheelbtnlog2pnw: the driver's wheel-button edges
    # bsm2pnw: sample the blind-spot booleans every cycle (cheap), so adopt/tick records carry them
    # even while CES is disabled — the point is drive-log evidence that BSM flips with passing cars.
    self._bs_l = bool(getattr(car_state, 'leftBlindspot', False))
    self._bs_r = bool(getattr(car_state, 'rightBlindspot', False))
    # icbm2pnw/lateral telemetry (driver req 2026-07-11 "more good data"): steering angle + driver
    # override per record — quantifies left-pull, curve-tracking failures and override clusters.
    self._str_ang = round(float(getattr(car_state, 'steeringAngleDeg', 0.0)), 1)
    self._str_prs = bool(getattr(car_state, 'steeringPressed', False))
    # parkgate2pnw: sample the gear + raw speed ONCE per cycle, here, so both per-tick record writers
    # below (_steer_log_step for CES-off, _publish_status for CES-on) see the same reading. Defaults
    # of None -- an absent carState or a car with no gearShifter reads "unknown", never "park", so
    # the gate below fails OPEN and the log keeps running. str() on a capnp enum yields the BARE
    # name ('park'), which is exactly what we want in a LOG field; the capnp-enum-str-trap is about
    # COMPARING that string, which ParkTickGate deliberately never does.
    self._gear = getattr(car_state, 'gearShifter', None)
    self._gear_name = str(self._gear) if self._gear is not None else None
    raw_v = getattr(car_state, 'vEgo', None)
    self._v_ego_raw = raw_v if isinstance(raw_v, (int, float)) else None
    # icbm2pnw closed-loop trace: the STOCK ACC's reported set speed + engagement — with the
    # published target (icbmT below) this shows every executor tap landing (set stepping down).
    try:
      self._stock_set = round(float(car_state.cruiseState.speed), 2)
      self._stock_on = bool(car_state.cruiseState.enabled)
    except Exception:
      note_fail("ces_pnw", "carState.cruiseState")
      self._stock_set, self._stock_on = 0.0, False
    # curvedbtel2pnw: the 100 Hz curvature/disqualifier accumulator every ces_events record drains.
    # Unconditional (like _steer_event_step below) -- what the road did and whether the driver
    # intervened are steering/localizer facts, not CES decisions. TELEMETRY ONLY; never raises.
    # Placed AFTER the _str_prs sample above (the driver-override bit reads it) and BEFORE the two
    # record writers below, so the record built on this tick includes this tick.
    self._curve_peak_step(car_state, sm)
    # greenlight2pnw: always-on (independent of CESMode/_enabled — display/sound only)
    self._green_light_step(car_state, sm)
    # cessteerlog2pnw: unconditional steer/lane-centering breadcrumb — no-ops once _enabled is True
    # (the normal tick/adopt path below already logs the same fields), so this only ever adds the
    # CES-off records that were previously missing from the log entirely.
    self._steer_log_step(car_state, sm)
    # steerevent2pnw: edge-triggered mirror of controlsd's flight-recorder burst into ces_events —
    # called unconditionally every cycle (NOT gated on C.TICK_S like _steer_log_step above),
    # independent of CESMode/_enabled since the underlying saturation edge is a controlsd/steering
    # fact, not a CES decision. The method throttles its OWN mem-param GET internally to ~5 Hz and
    # dedups on the raw payload before parsing (B1 review fix) — see its docstring.
    self._steer_event_step()
    if not self._enabled:
      if self._last_mode != "off":
        cloudlog.info("CES disabled (master OFF / no openpilot long) -> Chill baseline")
        self._last_mode = "off"
      self._sm.reset()
      self._ces2.reset()               # ces2core2pnw: shadow state resets with the live one
      return False

    # Build the decision signals every cycle while enabled — even in the forced button modes —
    # so the on-screen overlay always reflects what CES sees (curve %, upcoming curve preview).
    sig = None
    try:
      lead = sm['radarState'].leadOne
      model = sm['modelV2']
      v_ego = float(car_state.vEgo)
      # upcgate2pnw: a car with no ICBM gate (the Tesla) drops the points it has driven past before the curve scan. The
      # ICBM car (veh.ces_shadow) keeps the raw list: _icbm_passed_gate owns that decision and its log, byte for byte.
      scan_pts = self._map_targets if self._shadow else _curve_passed_filter(
        self, self._map_targets, self._cur_lat, self._cur_lon, v_ego)
      mtv, mtd = upcoming_curve(scan_pts, self._cur_lat, self._cur_lon, v_ego, C.CURVE_MAP_LOOKAHEAD_S)
      # gentle profile: VTSC handles curve speed (smooth, decel-limited), so CES does NOT trip
      # Experimental for curves on the truck — removes the chill<->experimental planner-mode flapping.
      toggles = {**self._toggles, "curves": False} if self._gentle else self._toggles
      frame = getattr(model, 'frameId', None)
      if frame != self._small_frame:   # once for each modelV2. Its message comes before it, so this loop can see the next one already
        self._small_path, self._small_frame = small_path(sm)[0], frame
      small = self._small_path
      sig = _signals_from(car_state, lead, model, toggles, mtv, mtd, self._speed_limit, small)
      # curvelead2pnw: the model's tightest predicted curvature + horizon reach, for ICBM's lead pacing. Only
      # where ICBM runs (ces_shadow) -- no other car computes or reads it. Own try: a model hiccup must cost
      # lead pacing (None -> refused as "noVis"), not the whole signals dict.
      if self._shadow:
        try:
          sig["vis_k_max"], sig["vis_reach"] = icbm_vision_curvature(
            model.orientationRate.z, model.velocity.x, model.position.x)
          if small is not None and sig["vis_k_max"] is not None:   # bigdrive3pnw: the more careful of the two
            k_small, reach_small = icbm_vision_curvature(small.orientationRate.z, small.velocity.x, small.position.x)
            sig["vis_k_max"] = None if k_small is None else max(sig["vis_k_max"], k_small)
            sig["vis_reach"] = min(sig["vis_reach"], reach_small)
        except Exception:
          note_fail("ces_pnw", "modelV2 curvature for ICBM lead pacing")
          sig["vis_k_max"], sig["vis_reach"] = None, 0.0
      # icbmalign2pnw: road pitch for the ICBM descent guard — the SAME message/field VTSC reads
      # (carControl.orientationNED[1], rad, < 0 = downhill; selfdrived's SubMaster subscribes
      # carControl). Own inner try: a carControl hiccup must not cost the whole signals dict.
      try:
        ned = sm['carControl'].orientationNED
        sig["pitch"] = float(ned[1]) if len(ned) == 3 else None
      except Exception:
        note_fail("ces_pnw", "carControl.orientationNED")
        sig["pitch"] = None
    except Exception:
      note_fail("ces_pnw", "the decision signals (carState, radarState, modelV2): CES holds Chill, ICBM and curve brain get none")
      sig = None

    # measured loop period — selfdrived steps at ~100 Hz; never assume a fixed DT (was the 5x bug)
    now_t = time.monotonic()
    # pullaway2pnw: advance the pull-away evidence every cycle and inject it into the signals dict
    # BEFORE the decision (decision_telemetry consumes the same dict, so the overlay/why agrees).
    if sig is not None:
      try:
        sig["lead_opening"] = self._pullaway_trk.update(now_t, sig["has_lead"], sig["lead_drel"],
                                                        sig["model_should_stop"])
      except Exception:
        note_fail("ces_pnw", "the pull-away tracker")
        sig["lead_opening"] = False
    dt = (now_t - self._last_decide_t) if self._last_decide_t is not None else DT_CTRL
    self._last_decide_t = now_t
    dt = min(max(dt, 1e-3), 0.5)           # clamp first call / scheduling hiccups

    # ces2core2pnw: advance the CES2 core every tick a sig is available — SHADOW when the flag is
    # OFF (v1 below stays the byte-identical decider), LIVE when Ces2Core=1. Pure functions on the
    # same dict (Ces2Core copies it, never mutates); any CES2 exception degrades to v1.
    ces2_want = None
    if sig is not None and self._button != C.BTN_CHILL:
      try:
        ces2_want = self._ces2.update_decision(sig, dt) == "experimental"
        self._ces2_mode = "experimental" if ces2_want else "chill"
        self._ces2_reason = self._ces2.status()
        self._ces2_urg = self._ces2.urgency
      except Exception:
        note_fail("ces_pnw", "the CES2 core")
        ces2_want = None
        self._ces2_mode = self._ces2_reason = None

    if self._button == C.BTN_CHILL:        # forced Chill
      self._sm.reset()
      self._ces2.reset()                   # ces2core2pnw: shadow state resets with the live one
      self._ces2_mode = self._ces2_reason = None
      want = False
    elif self._button == C.BTN_EXP:        # forced full Experimental
      want = True
    elif sig is not None:                  # BTN_CES: condition ladder decides
      # v1 ALWAYS advances (it is the live decider when the flag is OFF, and the reverse-shadow
      # divergence reference when the flag is ON).
      want_v1 = self._sm.update_decision(sig, dt) == "experimental"
      self._ces2_div.update(want_v1, ces2_want)   # divergence EDGES, not per-tick spam
      want = ces2_want if (self._ces2_live and ces2_want is not None) else want_v1
    else:
      want = False

    self._publish_status(sig, want)
    # icbm2pnw: in Lightning shadow mode the CES/planner path never actuates, but the ICBM brain
    # publishes a stock-ACC set-speed target the ford carcontroller executor follows (curve
    # slow-down, dec-only against the driver's own set — see icbm_curve_target). ICBM mirrors the
    # button: ACTIVE only in the CES state, SILENT in forced Chill. This is the driver's kill switch
    # for ICBM, so it must stay reachable in ONE tap from the default boot state (CES) — verified by
    # oplongexp2pnw's select_ces_cycle ordering (CES -> Chill -> Exp-confirm) in exp_button.py.
    # read_ces_button never returns BTN_EXP while op-long is off, so forced Exp stays unreachable HERE,
    # also with a CESButtonState left from before op-long was switched off. Publishing empty in Chill stops the executor.
    if self._shadow:
      self._icbm_step(sig, active=(sig is not None and self._button == C.BTN_CES))
    if getattr(self, "_curve_brain", None) is not None:      # getattr: permissive test stubs are built without it
      self._curve_brain_step(sig, now_t)
    return want and self._long_ok

  def _curve_brain_step(self, sig, now) -> None:
    """curvebrain2b2pnw: publish the CurveBrain mem-param (~4 Hz) for the Tesla's VTSC. Never raises into the control
    path; without a `sig` (no model / carState this cycle) nothing is published, so VTSC sees an aging entry and ignores it
    (>1 s = stale). The GPS position is projected to NOW (keep_s 0): the Lightning's 1.59 s lag is ICBM's tap-timing
    calibration, and a curve that looks ~50 m farther than it is would start the Tesla's slowdown late."""
    if now - self._cb_last_pub < CURVE_BRAIN_PUBLISH_S or self.mem_params is None or sig is None:
      return
    self._cb_last_pub = now
    try:
      plat, plon, _age, gps_state = icbm_project_position(self._cur_lat, self._cur_lon, self._cur_bearing,
                                                          getattr(self, "_gps_fix_ts", None), sig["v_ego"], now, keep_s=0.0)
      prof = VTSC_C.GENTLE_PROFILE if self._gentle else VTSC_C.DEFAULT_PROFILE
      payload = self._curve_brain.step(now, v_ego=sig["v_ego"], points=self._map_targets, plat=plat, plon=plon,
                                       gps_state=gps_state, way_sel=self._way_sel, hwy=self._hwy_class,
                                       a_decel=prof["A_DECEL"], ww=_ww_pricing(self))
      self.mem_params.put("CurveBrain", payload)
    except Exception as e:
      # Rule 2: throttled, with a count. The consequence is stated: VTSC gets no entry (stale) and runs as before.
      self._cb_err_n += 1
      if self._cb_err_t is None or now - self._cb_err_t >= 60.0:
        cloudlog.exception(f"curve_brain: publish FAILED ({type(e).__name__}) -- the Tesla VTSC gets no curve-DB need " +
                           f"(it ignores the stale entry and runs as before) ({self._cb_err_n} failure(s) since the last log)")
        self._cb_err_t, self._cb_err_n = now, 0

  # curvedbtel2pnw: the lateralControlState union members that carry a `saturated` field. The union
  # also has two legacy SCALAR members (desiredLateralJerk, version) that do not, so the membership
  # test -- rather than a try/except around the attribute -- is what keeps this branch free of a
  # per-tick exception that would otherwise flood _curve_peak_step's rule-2 error log.
  _SAT_UNION_MEMBERS = ("angleState", "torqueState", "pidState", "debugState",
                        "lqrStateDEPRECATED", "curvatureState")

  def _curve_peak_step(self, car_state, sm) -> None:
    """curvedbtel2pnw sections 3.1 / 3.3 / 3.5: advance the 100 Hz accumulator by one tick.

    TELEMETRY ONLY. Nothing here is read by any control path, and nothing here may raise into
    selfdrived's loop (this process is restart_if_crash=False). Called unconditionally from
    experimental_request BEFORE the `if not self._enabled` gate, because the facts it measures --
    what the road did, what the wheel was asked to do, whether the driver intervened -- are
    steering/localizer facts, not CES decisions, exactly like _steer_event_step's rationale.

    Zero new subscriptions: carState arrives as the argument, and both controlsState and deviceMotion
    are already in selfdrived's SubMaster (selfdrived.py:117/119).

    Rule 2: the failure path is LOGGED, throttled, with a count -- a silently dead accumulator is
    the visK failure (a field logged forever and never computed) that section 3.7 exists to prevent.
    kPeakN drops to 0 in every record while this is broken, so the log and the data agree."""
    try:
      v_ego = getattr(car_state, 'vEgo', None)
      # Achieved, from CAN. teslayaw2pnw: the Raven HW3 decodes it now (BrakeMessage 0x20a); D1 above
      # describes the tree before that. A car with no yaw sensor (PnwVehicle.yaw_rate_source False) still
      # reads the capnp default 0.0 there, which is no reading -> None, the same no-data rule as vEgo.
      k_actl = (_curvature_from_yaw(getattr(car_state, 'yawRate', None), v_ego)
                if self._veh.yaw_rate_source else None)
      # Achieved, from the localizer. Alive on BOTH cars (section 3.1).
      k_pose = _pose_curvature(sm['deviceMotion'], v_ego)
      self._pose_k = k_pose
      # section 3.6: one getattr, per-car scale (Ford +-8 Nm, Tesla +-20.5 Nm).
      str_tq = getattr(car_state, 'steeringTorque', None)
      try:
        self._str_tq = round(float(str_tq), 2) if str_tq is not None and math.isfinite(float(str_tq)) else None
      except (TypeError, ValueError):
        self._str_tq = None

      cs = sm['controlsState']
      k_cmd = float(cs.desiredCurvature)
      if not math.isfinite(k_cmd):
        k_cmd = None

      # section 3.5 disqualifiers, OR'd at control rate wherever the fact is available at control rate.
      dq = 0
      if self._str_prs:                         # already sampled this tick by experimental_request
        dq |= DQ_DRIVER
      if getattr(car_state, 'leftBlinker', False) or getattr(car_state, 'rightBlinker', False):
        dq |= DQ_BLINKER
      # Lane change: modelV2.meta.laneChangeState is the same per-tick source _signals_from already
      # uses. str() is required -- a capnp enum compares False against its own name otherwise
      # ([[capnp-enum-str-trap]]: str(x) is the BARE name, "off", never "LaneChangeState.off").
      try:
        if str(sm['modelV2'].meta.laneChangeState) != "off":
          dq |= DQ_LANECHG
      except (KeyError, AttributeError):
        note_fail("ces_pnw", "modelV2.meta.laneChangeState for dq")  # no model this tick: the lcGate sample below still applies
      if self._lc_gate == "lanechange":         # ~1 Hz sample, OR'd in as a second opinion
        dq |= DQ_LANECHG
      # Saturation, at 100 Hz: lac_log.saturated as controlsd itself computes it. Deliberately NOT
      # taken only from the sl* fields -- those come from SteerLimitStatus, which controlsd publishes
      # at 5 Hz and _read_map() samples at ~1 Hz, and section 3.3's whole argument is that a ~1 Hz
      # sample of a 100 Hz fact aliases. slAngSat in particular is an instantaneous threshold test.
      # The sampled flags are still OR'd in (union of sources, never a substitution): slCurvLim is
      # the curvature half, which lac_log.saturated fuses but SteerLimitStatus isolates.
      lcs = cs.lateralControlState
      w = str(lcs.which())
      if w in self._SAT_UNION_MEMBERS and getattr(lcs, w).saturated:
        dq |= DQ_SAT
      if self._sl_sat or self._sl_ang_sat or self._sl_curv_lim:
        dq |= DQ_SAT

      self._curve_peak.step(k_actl, k_cmd, k_pose, dq)
      # curvedbshadow2pnw: the same three curvatures and the same disqualifier roll-up feed the
      # shadow's own accumulator (its own, not this one -- `take()` is destructive, and coupling two
      # features through it would make each one's window depend on whether the other ran).
      # RETURNS NOTHING: this is a statement, never an expression, and the boundary test enforces it.
      self._cdb.tick(k_actl, k_cmd, k_pose, dq, v_ego, bool(self._str_prs))
    except Exception as e:
      # Rule 2: never silent. Throttled to one line per CURVELEAD_ERR_LOG_S with a count, because
      # this runs at 100 Hz and a persistent fault would otherwise flood the log it needs to be seen
      # in. The accumulator simply misses this tick; kPeakN shows how many ticks it did see.
      self._pose_k = None
      self._curve_err_n += 1
      try:
        now = time.monotonic()
        if self._curve_err_t is None or now - self._curve_err_t >= CURVELEAD_ERR_LOG_S:
          n, self._curve_err_t, self._curve_err_n = self._curve_err_n, now, 0
          cloudlog.exception(f"curvedbtel2pnw: _curve_peak_step FAILED ({type(e).__name__}) -- kPeak/kPose/dq are " +
                             f"not accumulating; the curvedb Phase-1 corpus is degraded ({n} failure(s) since the last log)")
      except Exception:
        pass                    # an error handler that can itself raise is worse than none

  def _green_light_step(self, car_state, sm) -> None:
    """greenlight2pnw/greenlead2pnw: advance the pure GreenLightDetector one cycle and latch the
    per-cause alert flags for selfdrived (each True for exactly the firing cycle):
      "green"      -> .green_light    (no lead, path opens: the greenLight alert)
      "lead"       -> .lead_departing (stopped lead pulls away from OUR standstill: leadDeparting)
      "leadMoving" -> telemetry record only, NO alert (driver rule #3: never ding while rolling)
    Best-effort: any message hiccup means 'no ding this cycle', never an exception into
    selfdrived's control loop. Model-based and car-agnostic — reads only vEgo/gasPressed,
    modelV2 (endpoint + shouldStop) and radarState.leadOne; no fingerprints, no CAN, no control
    output."""
    now = time.monotonic()
    dt = (now - self._gl_last_t) if self._gl_last_t is not None else DT_CTRL
    self._gl_last_t = now
    ev = None
    try:
      model = sm['modelV2']
      lead = sm['radarState'].leadOne
      try:
        mdl_end_x = float(model.position.x[-1]) if len(model.position.x) else 0.0
      except Exception:
        note_fail("ces_pnw", "modelV2.position for the green light")
        mdl_end_x = 0.0
      try:
        should_stop = bool(model.action.shouldStop)
      except Exception:
        note_fail("ces_pnw", "modelV2.action.shouldStop for the green light")
        should_stop = False
      has_lead = bool(lead.present)
      ev = self._gl.update(dt, float(car_state.vEgo), bool(getattr(car_state, 'gasPressed', False)),
                           should_stop, mdl_end_x, has_lead,
                           float(getattr(lead, 'dRel', 0.0)) if has_lead else 0.0,
                           float(getattr(lead, 'vLead', 0.0)) if has_lead else 0.0)
      if ev is not None:
        cloudlog.info("greenlead2pnw: %s mdlEndX=%.1f lead=%s", ev, mdl_end_x, has_lead)
        self._gl_ev_pending = ev   # one-shot marker for the next ces_events record ("glEv")
        # dedicated ces_events record (works even with CES off — log-validation channel)
        self._append_event({
          "t": round(time.time(), 1),  # noqa: TID251 -- wall clock, for route/time correlation
          "ev": "greenLight", "cls": ev, "mdlEndX": round(mdl_end_x, 1), "lead": has_lead,
          "dRel": round(float(getattr(lead, 'dRel', 0.0)), 1) if has_lead else 0.0,
          "vEgo": round(float(car_state.vEgo), 2),
          "lat": self._cur_lat, "lon": self._cur_lon,
        })
    except Exception:
      note_fail("ces_pnw", "the green light step (no dings)")
      ev = None
    self.green_light = ev == GL_EV_GREEN
    self.lead_departing = ev == GL_EV_LEAD

  def _would_start_line(self, would) -> None:
    """stopgotruck2pnw, log only: one line per start that the hand-off would have made on the truck (stopgo_pnw.WouldStart). StopGoStatus lives
    until the manager starts again, so a record of the drive before is still there: one from before the start of this selfdrived does not count."""
    if would == self._would_start:
      return
    self._would_start = would
    try:
      if not would["mono"] >= self._would_start_after:   # "not >=": no number is refused too
        cloudlog.warning(f"stopgotruck2pnw: wouldStart record refused, closed at {would['mono']:.1f} s, before this start at {self._would_start_after:.1f} s")
        return
      now_wall = time.time()  # noqa: TID251 -- wall clock, for route/time correlation
      rec = {"t": round(now_wall, 1), "ev": "wouldStart", "car": self._car, **would}
      if clock_bad(now_wall) or clock_bad(would["start"]):
        rec["clockBad"] = True
      self._append_event(rec)
    except Exception as e:   # once per record: the same one is not tried again
      cloudlog.error(f"stopgotruck2pnw: wouldStart record LOST ({type(e).__name__}: {e}): {would!r:.200}")

  def _steer_log_step(self, car_state, sm) -> None:
    """cessteerlog2pnw: LOGGING ONLY. The sl*/lc*/vtsc* steering/lane-centering diagnostics in the
    normal tick/adopt records (_event_record) are only ever written while CES is enabled
    (CESMode>0) — _read_params() only calls _read_map() (which refreshes those fields from the
    SteerLimitStatus/LaneCenterStatus/VTSCStatus mem-params) inside `if self._enabled:`. On a
    CES-off drive that leaves steering behavior completely invisible in ces_events.jsonl. This
    method closes that gap with its own throttled (~C.TICK_S, same cadence as the normal tick)
    breadcrumb, mirroring _green_light_step's "always-on, log-validation channel" pattern:
      - runs BEFORE the `if not self._enabled: return False` gate in experimental_request, but
        no-ops immediately once _enabled is True, so it NEVER duplicates the existing tick/adopt
        record and never runs while CES is on;
      - when CES is off, calls _read_map() itself (the thing _read_params() skips) — that method
        is a pure, defensive read against self.mem_params (published by controlsd independent of
        CES) with try/except around every field, so it is safe to call regardless of _enabled;
      - does NOT call experimental_request's own decision logic, _publish_status, the ICBM
        executor, CES2, or any mode/actuator path — only reads mem-params and appends one JSONL
        record via the same best-effort _append_event used everywhere else in this file.
    Any exception here is swallowed; a broken breadcrumb must never affect control.

    leadrate2pnw: `sm` is the SAME SubMaster experimental_request() already holds (it's passed
    through from there, this call site adds no new subscription) — used ONLY to read
    sm['radarState'].leadOne, exactly like _green_light_step/experimental_request already do
    elsewhere in this file, so the CES-off "steer" breadcrumb can carry hasLead/dRel/vLead too
    (previously only the enabled tick/adopt path had lead telemetry)."""
    if self._enabled:
      return   # the enabled tick/adopt path already logs sl*/lc*/vtsc* once per ~1 Hz — no duplicate
    now = time.monotonic()
    if now - self._steer_tick_last < C.TICK_S:
      return
    self._steer_tick_last = now
    # parkgate2pnw: same gear gate as the CES-on tick path, on the SAME shared ParkTickGate instance
    # (the two writers are mutually exclusive per tick, so the hysteresis survives CESMode flipping
    # mid-session). Evaluated BEFORE _read_map() so a suppressed tick costs nothing at all.
    park_d = self._park_decision(now)
    if park_d == PARK_SUPPRESS:
      return
    try:
      self._read_map()   # refresh sl*/lc*/vtsc*/GPS fields that _read_params() skips while CES is off
      # N1 review fix: keep the RAW read separate from the display-friendly v_ego -- a failed/absent
      # read must degrade achLat to None (not the false "driving straight" of k_actl * 0.0). raw_vego
      # is None exactly when the read failed; v_ego (the logged field) still defaults to 0.0 for
      # display continuity, matching controlsd's _ach_lat_ms2 pattern (None in, None out).
      try:
        raw_vego = getattr(car_state, 'vEgo', None)
        v_ego = round(float(raw_vego), 2) if raw_vego is not None else 0.0
      except Exception:
        note_fail("ces_pnw", "carState.vEgo for the steer record")
        raw_vego = None
        v_ego = 0.0
      now_wall = time.time()  # noqa: TID251 -- wall clock, for route/time correlation
      gps_valid = self._cur_lat is not None and self._cur_lon is not None
      # steerpower2pnw: pure functions, computed from fields already read just above by _read_map().
      ach_lat = _ach_lat(self._sl_k_actl, raw_vego)
      # leadrate2pnw: lead state, read directly from radarState.leadOne (same message CES already
      # subscribes to and reads elsewhere -- see experimental_request/_green_light_step). Defensive:
      # any failure here degrades to "no lead" telemetry-wise, never raises into this breadcrumb.
      # N-2 (Fable review): hasLead is genuinely THREE-STATE, not a plain bool -- False means "radar
      # read fine, no lead"; None means "the read itself failed / radarState unavailable this tick"
      # (the except below). Offline consumers filtering on the hasLead boolean should treat None as
      # "unknown", not silently coerce it to False -- a read failure is not the same fact as "no lead".
      has_lead = d_rel = v_lead = None
      try:
        lead = sm['radarState'].leadOne
        has_lead = bool(lead.present)
        if has_lead:
          d_rel_raw = float(getattr(lead, 'dRel', 0.0))
          v_lead_raw = float(getattr(lead, 'vLead', 0.0))
          # N-1 (Fable review): a NaN dRel/vLead from a corrupted radarState message would otherwise
          # round-trip straight through round()/float() into a bare, invalid-JSON NaN token -- same
          # guard as the existing vEgo NaN guard in the "alert" record above (search "takecontrol2pnw"
          # in this file). Gemini review note: this guards dRel/vLead INDEPENDENTLY of has_lead --
          # a genuinely-present lead (radar's own status bit True) with a corrupted distance reading
          # logs as hasLead=True, dRel=None (not hasLead=None/False) -- the lead itself is real, only
          # the poisoned field nulls. Offline consumers must not assume hasLead=True implies dRel is
          # non-null.
          d_rel = round(d_rel_raw, 1) if math.isfinite(d_rel_raw) else None
          v_lead = round(v_lead_raw, 1) if math.isfinite(v_lead_raw) else None
      except Exception:
        note_fail("ces_pnw", "radarState.leadOne for the steer record")
        has_lead = d_rel = v_lead = None
      rec = {
        "t": round(now_wall, 1),
        # cesOff: True means self._enabled is False here — this can include CESMode 1/2 (Light/
        # Standard) when the car has neither op-long nor shadow (see _enabled's definition).
        "ev": "steer", "cesOff": True, "cesMode": self._mode, "car": self._car, "vEgo": v_ego,
        # parkgate2pnw: gear name + the gate's own "in Park" verdict (which also folds in the
        # moving interlock, so it is NOT simply gear=="park"). Same two keys as the tick/adopt
        # record, by the same one-builder discipline the other shared fragments follow.
        "gear": self._gear_name, "park": self._park_gate.parked,
        "gps": gps_valid,
        "lat": self._cur_lat, "lon": self._cur_lon, "bearing": self._cur_bearing,
        "spdLim": round(self._speed_limit, 1) if self._speed_limit else 0.0,
        # cargps2pnw: the CAR's own GPS, logged ALONGSIDE the device fix (lat/lon/bearing
        # elsewhere in this record), never instead of it. None on a car whose
        # carstate does not publish CarGps, which is the intended "empty" case.
        "car_gps": self._car_gps,
        "gpsSrc": self._gps_src,   # gpssel2pnw: when "car", lat/lon/bearing ARE the car_gps fix
        # VTSC applied cap + state (from VTSCStatus) — same fields as the enabled-path tick record.
        "vtscCap": self._vtsc_cap, "vtscState": self._vtsc_state, **getattr(self, "_vtsc_tele", {}),
        **getattr(self, "_sa_tele", {}),
        **(getattr(self, "_stopgo_tele", None) or {}),
        # lanecenter2pnw fields (from LaneCenterStatus) — same subset the enabled-path tick logs.
        "lcCorr": self._lc_corr, "lcAct": self._lc_act, "lcGate": self._lc_gate, "lcErr": self._lc_err,
        "lcLimN": self._lc_lim_n,
        "lcSpdA": self._lc_spd_a,
        # steerlimit-log2pnw / steertele2pnw / fordkappalog2pnw fields (from SteerLimitStatus).
        "slCurvLim": self._sl_curv_lim, "slSafetyLim": self._sl_safe_lim,
        "slAngDes": self._sl_ang_des, "slAngAct": self._sl_ang_act, "slAngErr": self._sl_ang_err,
        "slLatDem": self._sl_lat_dem, "slLatMax": self._sl_lat_max, "slCurvMax": self._sl_curv_max,
        "slSat": self._sl_sat, "slLatAct": self._sl_lat_active, "slAngSat": self._sl_ang_sat,
        # curvedbtel2pnw section 3.2: slKActl exactly 0.0 is a DEAD SENSOR, not a straight road (it
        # is 0.0 on 7,218 of 7,221 moving Tesla ticks) -> null. slKCmd/slKErr are left alone: a
        # commanded exact zero is a genuine command, and slLatAct already says if lateral was active.
        "slKCmd": self._sl_k_cmd, "slKActl": _zero_is_null(self._sl_k_actl), "slKErr": self._sl_k_err,
        # coopsteer-shadow2pnw: SHADOW torque-nudge fields (from SteerLimitStatus). Sign question:
        # sign(cpTq) vs sign(cpRate)/d(slAngAct) at light torque; cpOff is what we WOULD have added.
        "cpOff": self._cp_off, "cpTgt": self._cp_tgt, "cpCap": self._cp_cap, "cpWhy": self._cp_why,
        "cpTq": self._cp_tq, "cpRate": self._cp_rate, "cpCmd": self._cp_cmd,
        "cpAct": self._cp_act, "cpApp": self._cp_app,
        **(getattr(self, "_long_p_tele", None) or {}),   # wheelnoise2pnw
        **(getattr(self, "_brake_lamp_tele", None) or {}),   # brakelamp2pnw
        # steerpower2pnw: LOGGING ONLY — delivered lateral accel (m/s^2, signed) + 8-pt compass
        # heading, to measure the truck's true hands-off steering capability by direction. I4 review
        # fix: heading nulls (not "N") when there's no current GPS fix, rather than _compass()
        # silently reading a no-fix-defaulted 0.0 bearing as true north.
        # curvedbtel2pnw section 3.2: exact 0.0 -> null here too, same reason as slKActl above
        # (achLat IS slKActl * vEgo^2, so a dead kActl produced a confident 0.00 m/s^2 lateral accel
        # -- that is precisely the reading that voided the design's v1 proof of concept).
        "achLat": _zero_is_null(round(ach_lat, 3) if ach_lat is not None else None),
        "heading": _heading_if_fixed(self._cur_bearing, gps_valid),
        # curvedbtel2pnw sections 3.1/3.3/3.5/3.6: the curvature-peak fragment. mapLat/mapLon are
        # null on this breadcrumb -- the CES-off record carries no map candidate (no mapDist) to
        # match against; the section 3.7 check treats that as an expected-null population.
        **_curve_tele(self, raw_vego, None),
        # leadrate2pnw: LOGGING ONLY — lead-car state alongside this breadcrumb, so offline analysis
        # can separate "driver holding a speed by choice" from "speed forced by a slow lead" even on
        # a CES-off drive (previously only the enabled tick/adopt path carried lead telemetry).
        # dRel/vLead null (not 0.0) when there is no lead -- 0.0 would be indistinguishable from a
        # genuine lead sitting right at the bumper.
        "hasLead": has_lead, "dRel": d_rel, "vLead": v_lead,
        **_ww_tele(self),   # wheelweight2pnw
      }
      if clock_bad(now_wall):
        rec["clockBad"] = True
      rec.update(self._park_gate.record_fields(park_d))   # parkgate2pnw: hold/release marker
      rec.update(_wb_tele(self, now))      # wheelbtnlog2pnw
      self._append_event(rec)
    except Exception:
      note_fail("ces_pnw", "the steer record")

  def _steer_event_step(self) -> None:
    """steerevent2pnw: edge-triggered mirror of controlsd's SteerEvent flight-recorder burst
    (docs/pnw/LANE-DEPARTURE-LOGGING-PROPOSALS.md Proposal 1) into ces_events.jsonl.

    Unlike _steer_log_step (throttled to ~C.TICK_S, CES-off only), this method is CALLED
    unconditionally every cycle from experimental_request() (selfdrived's ~100 Hz loop). It runs
    regardless of CESMode/_enabled: the underlying saturation episode is a controlsd/steering fact,
    independent of what CES itself is deciding.

    B1 review fix -- the mem-param GET itself is throttled internally, it is NOT done every call:
    Params.get() in this fork is a real file read + json.loads on every invocation (not a cached
    lookup, unlike the pattern _read_map's other fields might suggest -- those are also real reads,
    just made at _read_map's own ~1 Hz call cadence, not 100 Hz). Two layers keep this cheap:
      1. self._steer_event_frame counts calls; only every 20th (~5 Hz at this ~100 Hz call site)
         touches the param store at all. A rare event tolerates the <=~200 ms added latency -- the
         record carries its own srcT/t so nothing about the event's own timing is lost.
      2. Even at 5 Hz, the RAW bytes are read directly (mem_params.get_param_path + a plain file
         read) and compared against self._steer_event_raw_last BEFORE any json.loads -- an unchanged
         payload (the overwhelming majority of throttled reads, since a new event is rare) returns
         immediately without ever parsing JSON.
    Cost when idle: one file stat+read every ~200 ms + a bytes comparison. No JSON parsing and no
    _append_event write happens unless the raw payload actually changed.

    I3 review fix -- mem params are NOT cleared between drives (CLEAR_ON_MANAGER_START only fires on
    a manager restart, not on ignition), so a SteerEvent left over from a PREVIOUS drive would
    otherwise be picked up here on the next ignition and appended stamped with the new drive's wall
    time + current GPS -- wrong on both counts. The event's own wall-clock `t` (when controlsd
    actually emitted it) is checked against `now`; anything older than ~45 s is marked seen (so it's
    never reconsidered) but is NOT appended.

    Defensive: a missing mem store, a missing/never-published SteerEvent file, a malformed payload,
    or any field access failure is treated as 'nothing to log' and swallowed — this runs inside
    selfdrived's 100 Hz experimental_request() call and must never raise into it."""
    if self.mem_params is None:
      return
    # B1.1: throttle the GET itself to ~5 Hz -- see docstring.
    self._steer_event_frame += 1
    if self._steer_event_frame % 20 != 0:
      return
    try:
      path = self.mem_params.get_param_path("SteerEvent")
      try:
        with open(path, "rb") as f:
          raw = f.read()
      except FileNotFoundError:
        raw = b""   # never published yet (or a store that predates this key)
      # B1.2: dedup on the RAW bytes before parsing -- an unchanged payload means nothing new to log.
      if raw == self._steer_event_raw_last:
        return
      self._steer_event_raw_last = raw
      if not raw:
        return
      ev = json.loads(raw)
      if not isinstance(ev, dict) or not ev:
        return
      ev_id = ev.get("evId")
      if ev_id is None or ev_id == self._steer_event_seen_id:
        return   # either malformed (no evId) or already appended — edge dedup (evId is a string,
                 # salted per controlsd process -- see I2 review fix -- but plain `==` still works)
      self._steer_event_seen_id = ev_id   # mark seen now: a stale event below must never be
                                           # reconsidered even though it isn't appended
      now_wall = time.time()  # noqa: TID251 -- wall clock, rare edge-triggered append only
      # I3 review fix: skip (but keep marked-seen) a leftover event from a previous drive.
      src_t = ev.get("t")
      try:
        stale = src_t is not None and (now_wall - float(src_t)) > 45.0
      except Exception:
        stale = False
      if stale:
        return
      # steerpower2pnw I3 review fix: anchor the heading lookup on the episode's ONSET time
      # (controlsd's "onsetT", the idle->armed edge -- see the _flight_start_wall comment there), not
      # the emit time `src_t` used for staleness above. Falls back to src_t for an event emitted by a
      # pre-fix controlsd build that doesn't carry onsetT yet -- never worse than the old emit-time
      # behavior, and _nearest_bearing degrades to (None, False) if bearing_anchor_t is also None or
      # the history is empty (e.g. right at boot before _read_map has run once).
      onset_t = ev.get("onsetT")
      bearing_anchor_t = onset_t if onset_t is not None else src_t
      bearing_at_onset, gps_at_onset = _nearest_bearing(self._bearing_hist, bearing_anchor_t)
      rec = {
        "t": round(now_wall, 1),
        "ev": "steerEvent", "evId": ev_id, "car": self._car, "cesMode": self._mode,
        "durationS": ev.get("durationS"), "peakAngErr": ev.get("peakAngErr"),
        # steerpower2pnw: THE capability number — pass through controlsd's 100 Hz peak |achLat|
        # (m/s^2) for this episode as-is (already computed/rounded there — no re-derivation here).
        # Meaningful for offline direction-of-travel capability analysis when driverOverride is False.
        "peakAchLat": ev.get("peakAchLat"),
        # leadrate2pnw: pass through controlsd's 100 Hz peak steering-RATE accumulators as-is (already
        # computed/rounded there, same non-re-derivation contract as peakAchLat above). The S-curve
        # reversal that motivated this showed the binding limit is a SLEW RATE, not lateral accel --
        # peakCmdRate is how fast the plan asked to turn, peakActRate is how fast the wheel actually
        # followed; the gap between them (hands-off, driverOverride False) is the EPS slew ceiling.
        "peakCmdRate": ev.get("peakCmdRate"), "peakActRate": ev.get("peakActRate"),
        "peakLaneOff": ev.get("peakLaneOff"), "minLaneMargin": ev.get("minLaneMargin"),
        "minLaneConf": ev.get("minLaneConf"),
        # Never silently trust a low-confidence excursion: default True (flagged) if the source
        # event is missing the field for any reason, rather than defaulting to "confident".
        "laneLowConf": bool(ev.get("laneLowConf", True)),
        # I1 review fix: whether a driver steering override happened anywhere in the episode's own
        # window -- lets offline analysis separate genuine "openpilot couldn't steer" departures from
        # override-adjacent ones without silently dropping the latter.
        "driverOverride": bool(ev.get("driverOverride", False)),
        # steertrig2pnw: WHICH condition armed this episode ("sat"/"angSat"/"angErr"/"undershoot",
        # comma-joined) plus the two undershoot_turn inputs at the arming edge. Without these the
        # 33-events-in-19-min cluster of 2026-08-21 could not be attributed to any trigger: sat /
        # angSat / undershoot are evaluated at 100 Hz in controlsd while these records are ~1 Hz, so
        # offline reconstruction could only establish a negative (peakAngErr never reached the 8 deg
        # threshold, so it wasn't that branch). Pass-through, no re-derivation here.
        "trigWhy": ev.get("trigWhy"),
        "trigRatio": ev.get("trigRatio"),
        "trigDesLat": ev.get("trigDesLat"),
        # N5 review fix: True only when controlsd's 5 s defensive ceiling force-emitted this event
        # (still armed, no clean clear) -- durationS is then a known-truncated lower bound.
        "capped": bool(ev.get("capped", False)),
        "frameId": ev.get("frameId"), "modelLogMonoTime": ev.get("modelLogMonoTime"),
        "srcT": ev.get("t"),
        "trace": ev.get("trace") or [],
        # lat/lon/bearing stay the CURRENT (emit-time) GPS position -- same "close-tick snapshot"
        # convention as log_take_control_alert's "alert" records (see that docstring's NOTE), fine
        # for PLACING the episode on the map since position barely moves in a few seconds. heading is
        # the one field that needs the ONSET-time value (bearing_at_onset above) -- direction, unlike
        # position, can rotate 45-90 deg in that same window. I4 review fix: null (not "N") when no
        # GPS fix was current at the buffered onset sample (gps_at_onset).
        "gps": self._cur_lat is not None and self._cur_lon is not None,
        "lat": self._cur_lat, "lon": self._cur_lon, "bearing": self._cur_bearing,
        "heading": _heading_if_fixed(bearing_at_onset, gps_at_onset),
      }
      if clock_bad(now_wall):
        rec["clockBad"] = True
      self._append_event(rec)
    except Exception:
      note_fail("ces_pnw", "the SteerEvent record")

  # takecontrol2pnw: as of this feature, ces_events.jsonl carries THREE overlapping steering-related
  # record families for one physical wheel-saturation episode — each with its own trigger and its own
  # notion of "duration", so don't treat them as contradictory when digging through the log:
  #   "ev":"steer"      — steerlimit-log2pnw's ~1 Hz breadcrumb (see _steer_log_step above), samples
  #                        steer-limit state on a fixed clock regardless of any alert/event.
  #   "ev":"steerEvent" — steerevent2pnw's controlsd-side flight recorder, its OWN edge trigger
  #                        (slAngSat-based) sampled at up to 100 Hz around the peak.
  #   "ev":"alert","name":"steerSaturated" — THIS method: selfdrived's actual "Take Control" / "Turn
  #                        Exceeds Steering Limit" alert (the undershoot+turning+lac.saturated block
  #                        in selfdrived.py's update_events()) — the real driver-facing event, edge-
  #                        triggered + hold-off-debounced (see selfdrived._log_take_control_edge).
  def log_take_control_alert(self, payload: dict) -> None:
    """takecontrol2pnw: append one discrete {"ev":"alert","name":"steerSaturated",...} record to
    ces_events.jsonl. Called ONLY by selfdrived (selfdrive/selfdrived/selfdrived.py
    _log_take_control_edge/_emit_take_control_alert), on the rare rising/closing edge of ITS OWN
    steerSaturated ("Take Control" / "Turn Exceeds Steering Limit") decision — never every tick, and
    unconditionally regardless of CESMode/_enabled (the alert firing is a selfdrived fact, not a CES
    decision).

    `payload` is plain Python (str/float/bool/list/None only — no cereal/capnp objects), already
    built by the caller; this method does NOT decide anything and does NOT re-derive the trigger. It
    only enriches the record with fields ces already has cached from its own ~1 Hz _read_map()
    refresh (kept fresh regardless of CESMode by _steer_log_step/_read_params — steerlimit-log2pnw/
    steertele2pnw) and appends via the existing _append_event writer: GPS (self._cur_lat/_cur_lon/
    _cur_bearing) and steer-limit state (self._sl_ang_des/_sl_ang_act/_sl_ang_err/_sl_lat_dem/
    _sl_lat_max). No fresh mem-param read happens here.

    NOTE on phase="end" records: vEgo/gps/lat/lon/bearing/slAng*/slLat*/otherEvents here are all a
    CLOSE-TICK snapshot (~1 s after the episode, delayed by selfdrived's hold-off) — they are NOT the
    episode's peak/trigger-moment state. durationS (the one field that IS about the episode itself)
    is computed by the caller from the last frame the alert actually fired, not the close tick.

    See also the "three overlapping steering record families" note above CESController (or search
    ces_events.jsonl for '"ev":"steer"' / '"ev":"steerEvent"' / '"ev":"alert"') — this "alert" record
    is one of three different steering-related record types that can appear for one physical
    saturation episode; they have different triggers/durations and are not contradictory.

    Defensive: a malformed/partial payload or any field-access failure degrades to 'nothing logged'
    rather than raising — the caller already wraps this call in try/except as well (belt + braces),
    since this ultimately runs from selfdrived's ~100 Hz control loop."""
    try:
      now_wall = time.time()  # noqa: TID251 -- wall clock, rare edge-triggered append only
      v_ego = payload.get("vEgo")
      if v_ego is not None and not math.isfinite(v_ego):
        v_ego = None  # takecontrol2pnw: NaN/inf would serialize to a bare (invalid-JSON) NaN token
      rec = {
        "t": round(now_wall, 1),
        "ev": "alert", "name": payload.get("name", "steerSaturated"), "phase": payload.get("phase"),
        "car": self._car, "cesMode": self._mode,
        "vEgo": v_ego,
        "gps": self._cur_lat is not None and self._cur_lon is not None,
        "lat": self._cur_lat, "lon": self._cur_lon, "bearing": self._cur_bearing,
        # leadrate2pnw: heading was simply MISSING from this record (not gated too strictly -- there
        # was no "heading" key at all), so it always read back as None even on a valid fix, unlike the
        # "steer"/"tick"/"adopt" records taken the same moment. Same helper/gate those use: null only
        # on a genuine no-fix, not a blanket None.
        "heading": _heading_if_fixed(self._cur_bearing, self._cur_lat is not None and self._cur_lon is not None),
        # steerlimit-log2pnw fields — already-cached, no fresh read here (see docstring above).
        "slAngDes": self._sl_ang_des, "slAngAct": self._sl_ang_act, "slAngErr": self._sl_ang_err,
        "slLatDem": self._sl_lat_dem, "slLatMax": self._sl_lat_max,
        # co-active onroadEvents this frame (e.g. steerTempUnavailable/ldw), for correlation.
        "otherEvents": payload.get("otherEvents") or [],
      }
      if payload.get("durationS") is not None:
        rec["durationS"] = payload["durationS"]
      if payload.get("ev"):
        rec["ev"] = payload["ev"]   # steersatfloor2pnw: suppressed episodes are "alertSuppressed", never counted as "alert"
      for k in ("demand", "floor", "angErr", "supCount", "peakDemand", "peakAngErr", "escaped",  # steersatfloor2pnw: suppressed-alert fields
                "k", "kMeas", "laneConf",  # handsready2pnw: sharpTurnHands fire fields
                "radarErr"):  # radarvision2pnw: the radar fault flags behind a radarVisionOnly record
        if payload.get(k) is not None:
          rec[k] = payload[k]
      if clock_bad(now_wall):
        rec["clockBad"] = True
      self._append_event(rec)
    except Exception:
      note_fail("ces_pnw", "the take-control record")

  def log_mads_resume(self, payload: dict) -> None:
    """madsresume2pnw: append one {"ev":"madsResume", ...} record to ces_events.jsonl.

    Called ONLY by selfdrived (_mads_resume_step), and only on the brain's rare state transitions
    (arm / fire / refuse / offerEnd / verify) -- never every tick. UNCONDITIONAL: it does NOT
    depend on CESMode/_enabled, because the auto-resume decision is a selfdrived/MADS fact, not a
    CES one, and the whole point of these records is that a refusal is visible on a drive with CES
    switched off (the exact gap cessteerlog2pnw exists to close for the steering breadcrumb).

    `payload` is plain Python (str/float/bool/None only), already built by the brain. This method
    decides nothing and re-derives nothing; it only stamps the record with the fields ces already
    has cached (car, CESMode, GPS from its own ~1 Hz refresh) and appends via _append_event.

    READING THE LOG:
      "phase":"arm"       -- a brake press left MADS steering alone; the window is open. `setMs` is
                             the driver's captured set speed (null => gate 6 already failed).
      "phase":"fire"      -- every gate passed; the offer is on the wire. Exactly one per arm.
      "phase":"refuse"    -- the arm ended WITHOUT a resume. `reason` names the binding gate. Exactly
                             one per arm, and mutually exclusive with "fire".
      "phase":"offerEnd"  -- the offer was withdrawn; `reason` is "expired" or the gate that cut it.
      "phase":"verify"    -- what the truck's set speed actually came back at after a press.
                             reason "setHigher" (with "loud":true) is the one that matters: the PCM
                             restored something ABOVE what the driver had set. reason "noCruise"
                             means the press produced no re-engagement at all.
    So: NO records at all for a brake event means the brain never armed (MADS off, toggle off, or
    not this car). A record with "fired":false and a `reason` is an explained no-resume. Those two
    are deliberately impossible to confuse, and neither can be confused with a resume that fired.

    Defensive: any failure degrades to 'nothing logged' rather than raising -- the caller wraps this
    too, since it ultimately runs inside selfdrived's 100 Hz loop."""
    try:
      now_wall = time.time()  # noqa: TID251 -- wall clock, rare edge-triggered append only
      rec = {
        "t": round(now_wall, 1),
        "ev": "madsResume",
        "car": self._car, "cesMode": self._mode,
        "gps": self._cur_lat is not None and self._cur_lon is not None,
        "lat": self._cur_lat, "lon": self._cur_lon, "bearing": self._cur_bearing,
        "heading": _heading_if_fixed(self._cur_bearing,
                                     self._cur_lat is not None and self._cur_lon is not None),
      }
      rec.update(payload)
      if clock_bad(now_wall):
        rec["clockBad"] = True
      self._append_event(rec)
    except Exception:
      # Gemini review 2026-09-06: an `except Exception: pass` here would make the auto-resume's
      # ONLY forensic channel fail silently, which is exactly what CLAUDE.md rule 2 forbids. These
      # records are rare (a handful per brake event), so an unthrottled log cannot flood -- and a
      # broken record builder must announce itself rather than leaving the drive log dark.
      # (Disk-level append failures are ALREADY loud, via _append_event's consecutive-failure
      # escalation; this catch is for the record-building above it.)
      try:
        cloudlog.exception("madsresume2pnw: failed to build/append the madsResume record -- this drive's auto-resume forensics are INCOMPLETE")
      except Exception:
        pass

  def _icbm_step(self, sig, active: bool) -> None:
    """Publish the IcbmTarget mem-param at ~4 Hz (executor treats >2 s silence as stale-stop).
    Best-effort: never raises into the control path. `active` False -> publish empty (ICBM off)."""
    now = time.monotonic()
    if now - self._icbm_last_pub < 0.25 or self.mem_params is None:
      return
    self._icbm_last_pub = now
    try:
      if not active:
        self._icbm_ceiling = None
        self._icbm_last_target = None
        self._icbm_src = None
        self._icbm_cand_d = None        # curvedbtel2pnw: cleared with the source they belong to
        self._icbm_cand_pt = (None, None)
        self._icbm_dir = None
        self._icbm_gate = None          # icbmmapfirst2pnw
        self._icbm_map_reach = None
        self._icbm_vis_raise, self._icbm_vis_v, self._icbm_vis_fed, self._icbm_vis_k0 = "off", None, False, None   # icbmvisraise2pnw
        self._icbm_firm_t, self._icbm_late_t, self._icbm_late_vmax_t, self._icbm_start_why = None, None, None, None   # icbmlatestart2pnw: per-tick only
        self._icbm_late_latch = False
        self._icbm_late_hold_t, self._icbm_late_anchor, self._icbm_late_anchor_t = None, None, None
        if sig is not None and sig.get("has_lead", False):   # None: no signals this tick. The target must still be cleared below
          self._icbm_lead_seen_t = now      # a lead seen during a Chill interlude still counts
        self._icbm_gps_age = None         # gpslag2pnw
        self._icbm_stale_hold = None      # gpsdrgate2pnw
        self._icbm_passed_state = None    # behindgate2pnw: the next verdict after a Chill interlude logs again
        _icbm_falsify_reset(self)         # icbmfalsify2pnw: no arrival evidence carried across a Chill interlude
        # curvefloor2pnw (Fable 2026-09-05, F5): reset the floor state too. Without this a stale
        # icbmFlrHit=True is published alongside icbmT=None, and _icbm_floor_lim survives a Chill
        # interlude -- so the debounce carries a limit from before the gap into the road after it.
        self._icbm_floor_lim = 0.0
        self._icbm_floor_pend = None
        self._icbm_floor_hit = False
        # icbmslow2pnw: same reason -- never publish a stale map-rating floor beside icbmT=None
        self._icbm_map_flr = 0.0
        self._icbm_map_flr_hit = False
        self._icbm_left, self._icbm_left_src = None, None   # curvefix2pnw: same reason
        self._icbm_rcap_state = None    # icbmrestorecap2pnw: no stale limit across a Chill interlude
        self._icbm_rcap = 0.0
        # icbmconsist2pnw: never publish a stale point-match alongside icbmT=None
        self._icbm_k_at = 0.0
        self._icbm_k_at_d = 0.0
        self._icbm_k_at_n = 0
        self._icbm_k_at_gap = 0.0
        _curvelead_clear(self)          # curvelead2pnw: no stale lead-pace / sanity telemetry; lead clock restarts
        self._icbm_ep.reset()           # icbmrestore2pnw: forced Chill / no data ends any episode
        self._icbm_eff_fn = None        # curveshape2pnw: no pricer outlives its tick
        self._icbm_rhold_a = None       # restorehold2pnw: no stale prediction beside icbmT=None ...
        _icbm_rhold_note(self, now, None)   # ... and a hold cut short here is logged as "ended"
        _icbm_rhold_blind(self, None)
        self.mem_params.put("IcbmTarget", {})
        return
      # curvedbtel2pnw (Fable 2026-09-16): cleared at the TOP of the live path, and re-latched near
      # the bottom. _icbm_step swallows into its own except (loudly, but it swallows), so a raise
      # anywhere between here and the latch would otherwise leave THIS tick's icbmSrc paired with the
      # PREVIOUS publish's coordinates -- a confidently wrong position, which is strictly worse than
      # the null this feature replaced. Cleared here rather than beside `_icbm_gate` below because
      # the far-map scan already ran by that point; this must precede every map lookup in the tick.
      self._icbm_cand_d, self._icbm_cand_pt = None, (None, None)
      self._icbm_eff_fn = None          # curveshape2pnw: set below for THIS tick only (live mode)
      # curvelead2pnw: advance the lead-continuity clock on EVERY active tick, not only while a curve binds
      # -- "tracked through the approach" has to be measured before the curve asks for it.
      trk = getattr(self, "_icbm_lead_trk", None)
      if trk is None:
        trk = self._icbm_lead_trk = IcbmLeadTrack()
      lead_s, lead_why = trk.update(now, sig.get("has_lead", False), sig.get("lead_drel", 0.0),
                                    sig.get("lead_vlead", 0.0), sig["v_ego"])
      # gpslag2pnw: ICBM's own ego position for THIS tick (icbm_project_position). Every map lookup below
      # uses plat/plon, and the near map candidate is re-derived from it here, so the CES decision that
      # built `sig` is untouched. A stale fix (> ICBM_GPS_MAX_AGE_S) is NO GPS for these lookups.
      prev_gps_state = getattr(self, "_icbm_gps_state", None)
      plat, plon, gps_age, gps_state = icbm_project_position(self._cur_lat, self._cur_lon, self._cur_bearing,
                                                             getattr(self, "_gps_fix_ts", None), sig["v_ego"], now)
      self._icbm_gps_age = round(gps_age, 2) if gps_age is not None else None
      if gps_state != prev_gps_state:   # Rule 2: change-only, incl. the stale -> no-map-lookups state
        cloudlog.event("ces_icbm_gps", state=gps_state, prev=prev_gps_state, age=self._icbm_gps_age,
                       src=getattr(self, "_gps_src", None))
        self._icbm_gps_state = gps_state
      if gps_state in ("proj", "stale"):
        # "raw"/"none": the caller's candidate was computed from this very position already
        map_tv, map_td = upcoming_curve(self._map_targets, plat, plon, sig["v_ego"], C.CURVE_MAP_LOOKAHEAD_S)
        sig = {**sig, "map_target_v": map_tv, "map_target_dist": map_td}
      # curveslow-lightning: vision curve candidate (the 493-curve gap: ICBM was MAP-ONLY and blind to
      # camera-seen curves). icbm_curve_target picks the more-binding of map / vision / far-map.
      vis_v, vis_dist = icbm_vision_apex(sig["v_ego"], sig.get("curve_lat_accel_vision", 0.0),
                                         sig.get("time_to_curve", float("inf")))
      # descentcurve2pnw: full-horizon map candidate — at highway speed the 10 s window (~400 m at
      # 90 mph) hid curves that need the full 500 m mapd publishes (the 2026-07-11 silent-ICBM run).
      # Capability-supplied knobs: map_scale (<=1 OSM discount) + firm_decel (large-drop envelope);
      # both neutral (1.0 / 0.0) on any non-Lightning.
      # icbmrestore2pnw: the episode machine owns the ceiling latch now. While a CAP episode is
      # active, curve binding is judged against ITS latched ceiling (v_set follows the tapped-down
      # stock set); during restore/idle a fresh cap latches at the current set.
      # restorehold2pnw (c): bind_ceiling, not ceiling -- a cap that carried a held restore's original ceiling still
      # judges its candidates against the set it interrupted, exactly as when the ceiling was re-latched there.
      ep_ceiling = self._icbm_ep.bind_ceiling if self._icbm_ep.phase == "cap" else None
      ref = ep_ceiling if ep_ceiling is not None else sig["v_set"]
      # icbmlatestart2pnw: on a START tick of an open-road, at-set-speed truck a large-drop curve may start only through
      # the 0.8 m/s^2 envelope (late_drop > 0) and the far scan prices it at the comfort decel (firm 0), so the far
      # scan's ranking and the start rule agree. Running episodes, lead / lead-bound starts keep today's inputs exactly.
      # The tick's values are stored for the passed-point gate, shape stage and curve DB, which re-decide on the same inputs.
      if sig.get("has_lead", False):
        self._icbm_lead_seen_t = now
      lead_seen_t = getattr(self, "_icbm_lead_seen_t", None)
      # A START tick is a tick with no episode in its cap OR restore phase (a restore is an episode still in progress).
      late_ok, late_why = icbm_late_start_gate(
        self._icbm_ep.phase not in ("cap", "restore"), None if lead_seen_t is None else now - lead_seen_t, sig["v_ego"], ref)
      late_knob = self._veh.icbm_late_start_drop_ms
      late_vmax = self._veh.icbm_late_start_apex_max_ms
      if late_ok and late_knob > 0.0:
        # Scope: the rule (and firm 0 / the latch that go with it) applies only when the candidate that binds at the comfort
        # decel is COVERED (apex <= late_vmax and drop >= knob). A >30 mph apex keeps today's firm ramp and tracking start
        # exactly: the penalties lower its target after the envelope was sized, and an earlier start would only add flapping.
        cv, cd, _ = icbm_far_map_candidate(self._map_targets, plat, plon, sig["v_ego"], ref, icbm_map_eff_scale,
                                            self._veh.icbm_map_scale, 0.0)
        if not (cv > 0.0 and ref - cv >= late_knob and cv <= late_vmax):
          late_ok, late_why = False, "uncovered"
      if late_ok and late_knob > 0.0:
        # F3: a shallower curve ahead that would itself start the episode by the tracking window starts it FIRST, and a deeper
        # tight node behind it would then wait the ratchet confirmation (eating the 30 m margin). Then no late start: today's
        # decision. Probed with the unpriced (pre-shape) candidates -- the shape stage below needs this tick's values first.
        sh_v, sh_d, _ = icbm_far_map_candidate(self._map_targets, plat, plon, sig["v_ego"], ref, icbm_map_eff_scale,
                                               self._veh.icbm_map_scale, self._veh.icbm_firm_decel,
                                               skip_late=(late_knob, late_vmax))
        if sh_v > 0.0 and (_icbm_binding_apex(sig["v_ego"], ref, sh_v, sh_d,
                                              icbm_approach_decel(sig["v_ego"], sh_v, self._veh.icbm_firm_decel)) is not None
                           or _icbm_track_apex(sig["v_ego"], ref, sh_v, sh_d) is not None):
          late_ok, late_why = False, "shallow"
      if self._icbm_ep.phase != "cap":
        self._icbm_late_latch = False       # the late-started episode (if any) is over
        self._icbm_late_anchor = self._icbm_late_anchor_t = None
      # F1: a cap that STARTED late (a covered candidate) keeps the start tick's envelope (firm 0) on its running ticks, and its
      # covered candidates stay bound while ahead (late_hold: neither the 350 m tracking cap nor an envelope that shrinks
      # when the truck slows faster than 0.8 m/s^2 may un-bind it -- that flapped, each re-engage latching the ceiling at our
      # own lowered set).
      latched = bool(getattr(self, "_icbm_late_latch", False)) and self._icbm_ep.phase == "cap" and late_knob > 0.0
      hold_d = None
      if latched:
        # Hold ONLY the candidate that started the cap. Its along-path distance is dead-reckoned from the start tick (distance
        # at the last tick minus v_ego * dt) and re-anchored on the matching candidate each tick, so GPS jitter and map
        # refreshes are absorbed and no coordinates are needed. Once the truck is ICBM_LATE_HOLD_PASS_M past it the latch is
        # over, and the next node goes through the normal start logic on its own merits.
        a_d, a_t = getattr(self, "_icbm_late_anchor", None), getattr(self, "_icbm_late_anchor_t", None)
        if a_d is None or a_t is None:
          cloudlog.warning("icbmlatestart2pnw: the late-start spot is unknown -- hold released, the cap runs on today's rules")
          latched = False
        else:
          hold_d = a_d - max(float(sig["v_ego"]), 0.0) * max(now - a_t, 0.0)
          if hold_d < -ICBM_LATE_HOLD_PASS_M:
            latched, hold_d = False, None                   # passed it
        if not latched:
          self._icbm_late_latch = False
          self._icbm_late_anchor = self._icbm_late_anchor_t = None
      firm = 0.0 if (late_ok and late_knob > 0.0) or latched else self._veh.icbm_firm_decel
      late_drop = late_knob if (late_ok or latched) else 0.0
      late_hold = hold_d
      self._icbm_firm_t, self._icbm_late_t, self._icbm_late_vmax_t = firm, late_drop, late_vmax
      self._icbm_late_hold_t = late_hold
      self._icbm_start_why = None
      # curveshape2pnw: the measured-shape stage. Always computes + logs its decision (shp*); hands ICBM a pricer
      # ONLY in live mode. In shadow/off `eff_fn` is None and every call below is the pre-curveshape expression.
      eff_fn = self._icbm_eff_fn = _icbm_shape_step(self, now, sig, plat, plon, gps_state, ref, ep_ceiling,
                                                    vis_v, vis_dist)
      # icbmtrack2pnw: ICBM-only capped scale (19:58:37Z root cause — the tiered sweeper end
      # inflated a raw 64.9 mph curve to an effective 107 mph, so it never bound vs set 90).
      far_v, far_dist, far_raw = icbm_far_map_candidate(
        self._map_targets, plat, plon, sig["v_ego"], ref, icbm_map_eff_scale,
        self._veh.icbm_map_scale, firm, eff_fn=eff_fn)
      # icbmmapfirst2pnw start-policy gates (drive 2026-07-12): apply ONLY when a decision would
      # START a new episode — a running cap episode (phase 'cap', incl. its S-gap clear debounce)
      # continues with the full candidate set exactly as before ("an episode may continue").
      ttc = float(sig.get("time_to_curve", float("inf")) or float("inf"))
      in_curve = icbm_in_curve(sig.get("lat_accel_now", 0.0), sig.get("curve_lat_accel_vision", 0.0), ttc)
      starting = self._icbm_ep.phase != "cap"
      self._icbm_gate = None
      self._icbm_map_reach = None
      if starting:
        map_reach = icbm_map_reach(self._map_targets, plat, plon)
        self._icbm_map_reach = round(map_reach, 0)
      target, _, self._icbm_src = icbm_curve_target(
        sig["v_ego"], sig["v_set"], sig.get("map_target_v", 0.0),
        sig.get("map_target_dist", float("inf")), ep_ceiling, icbm_map_eff_scale,
        vis_v, vis_dist,
        map_scale=self._veh.icbm_map_scale, firm_decel=firm,
        far_v=far_v, far_dist=far_dist, track=True, eff_fn=eff_fn, late_drop=late_drop,
        late_apex_max=late_vmax, late_hold=late_hold)
      if starting:
        self._icbm_start_why = _icbm_start_why_of(
          self, sig, ep_ceiling, vis_v, vis_dist, far_v, far_dist, eff_fn, firm, late_drop, late_vmax, target, late_why)
      if target is not None and starting:
        if in_curve:
          # driver rule 2: NEVER begin a new dec episode while already loaded in the curve — hold
          # the current set (any source: braking mid-curve was the field complaint).
          self._icbm_gate = "inCurve"
          target, self._icbm_src = None, None
        elif self._icbm_src == "vis" and not icbm_vision_may_start(vis_dist, ttc, map_reach):
          # driver rule 1 (MAP-FIRST): live map coverage over this stretch -> the map verdict
          # (incl. "no slowdown needed") is authoritative for anticipatory slowing; and a too-late
          # vision curve must not start taps at the curve. mapd-dead fallback: reach 0.0 -> only
          # the time gate applies, vision keeps initiating where the map is blind.
          self._icbm_gate = "visCovered" if vis_dist <= map_reach else "visLate"
          # a still-binding map/far candidate may start the episode instead of the gated vision one
          target, _, self._icbm_src = icbm_curve_target(
            sig["v_ego"], sig["v_set"], sig.get("map_target_v", 0.0),
            sig.get("map_target_dist", float("inf")), ep_ceiling, icbm_map_eff_scale,
            0.0, float("inf"),
            map_scale=self._veh.icbm_map_scale, firm_decel=firm,
            far_v=far_v, far_dist=far_dist, track=True, eff_fn=eff_fn, late_drop=late_drop,
        late_apex_max=late_vmax, late_hold=late_hold)
      # behindgate2pnw: a map/far point the truck has already driven past may not START an episode (see
      # icbm_passed_points).
      # behindrun2pnw (owner 2026-09-14, "Behind-curve gate: yes"): nor may it lower a RUNNING cap episode's target or
      # keep it bound after the curve (which holds the restore back). Same test, same cannot-tell -> no gate; the
      # running episode is re-decided on its own inputs (latched ceiling, vision without the start rule).
      if target is not None and self._icbm_src in ("map", "far"):
        # vision exactly as the decision being re-taken used it: the MAP-FIRST start rule applies to a START
        # only; a running episode keeps vision's full authority (icbmmapfirst2pnw). Written as a statement
        # rather than an `or starting` expression so a running tick never NAMES map_reach -- that local only
        # exists on the starting path, and relying on `or` short-circuit to avoid a NameError here would put
        # the whole IcbmTarget publish one edit away from dying in _icbm_step's except.
        vis_gate = (vis_v, vis_dist)
        if starting and not icbm_vision_may_start(vis_dist, ttc, map_reach):
          vis_gate = (0.0, float("inf"))
        target, sig, far_v, far_dist, far_raw = _icbm_passed_gate(
          self, now, target, sig, plat, plon, ref, far_v, far_dist, far_raw, vis_gate,
          ceiling=ep_ceiling, running=not starting)
      # gpsdrgate2pnw: whether the running cap episode was ever bound by the MAP (stale hold). Sticky within the
      # episode (Fable B1): on a real approach vision joins the map/far candidate for the same curve, and a
      # last-binder record let a vision tick erase the map provenance -> no hold -> restore 50 m before the curve.
      if target is not None and (self._icbm_src in ("map", "far") or self._icbm_ep.phase != "cap"):
        self._icbm_cap_src = self._icbm_src
      # curveslow-lightning: lower the chosen apex on the Lightning (weaker EPS -> enter curves slower).
      # Penalty is >= 0 (never a speed-up), only lowers -> still reduce-only vs the ceiling; floor 0.
      # icbmalign2pnw: ICBM now applies the SAME descent + left-curve multipliers as VTSC — literally
      # the same shared function (PnwVehicle.curve_speed_penalty_ms, knobs from /data/pnw/curve.json),
      # so stock-ACC and op-long behavior stay aligned. Direction per source:
      #   vis      -> sign of the model's predicted lateral accel (lat = orientationRate.z * v). z > 0 is a
      #               RIGHT turn -- curvefix2pnw corrected this 2026-09-24 (it was read as LEFT; see icbm_penalise);
      #   map/far  -> map path geometry at the candidate's distance (map_turn_direction, same
      #               left-positive convention). Unknown direction / no pitch -> neutral (no-op).
      # Multipliers only ever RAISE the penalty (>= 1, clamped), so the target only moves DOWN:
      # DEC-only/ceiling semantics untouched.
      # icbmslow2pnw: cleared EVERY tick before the block below, so a tick with no target can never
      # publish the previous tick's floor as if it were live (the same staleness trap
      # _icbm_floor_hit documents).
      self._icbm_map_flr, self._icbm_map_flr_hit = 0.0, False
      self._icbm_left, self._icbm_left_src = None, None   # curvefix2pnw: same staleness rule as the floor
      if target is not None:
        (target, self._icbm_map_flr, self._icbm_map_flr_hit,
         self._icbm_left, self._icbm_left_src) = icbm_penalise(
          self._veh, self._map_targets, target, self._icbm_src, sig, plat, plon, far_dist, far_raw, pricer=eff_fn)
      # curvedblive2pnw: the learned road table replaces mapd's number for the curve (raise to the measured curve
      # within the +15 mph / posted + 10 caps, lower to exactly it) and adds sharp curves the map missed. Here, after the
      # penalties and before the posted-limit floor, so it compares against the target ICBM would have used.
      # Every gate is in curvedb_live.py; a failed gate is no effect at all. Lightning only (capability).
      roaddb = getattr(self, "_roaddb", None)      # getattr: the ICBM tests bind this method onto bare stubs
      db_raise_t = None                            # icbmdbraise2pnw: set only when the DB's own raise/add is what binds
      t_pre_db = target                            # icbmvisraise2pnw: a target the DB changed is the DB's, not mapd's
      if roaddb is not None and roaddb.enabled:
        target, far_dist = self._icbm_roaddb(target, sig, plat, plon, ref, ep_ceiling, starting, in_curve,
                                             vis_v, vis_dist, ttc, far_v, far_dist, far_raw)
        if target is not None and getattr(roaddb, "backed", False) and self._icbm_src in ("map", "far"):
          db_raise_t = target
      # icbmvisraise2pnw: a RUNNING cap on mapd's own number may be lifted by VISION through the same bounded raise as the DB
      # (IcbmEpisode._db_raise: pre-cap set, posted limit + 5 mph, restore cap), confirmed for ICBM_VIS_RAISE_CONFIRM_S. The target
      # itself becomes v_vis (as the DB's does), so the dec-only cap HOLDS the raised set; any failed gate gives mapd's number
      # back the same tick (lowering is never blocked). Gates and labels: icbm_vis_raise. Lightning only (capability a_lat).
      self._icbm_vis_v, self._icbm_vis_fed = None, False
      vis_raise_confirm = ICBM_RATCHET_CONFIRM_S
      if db_raise_t is None and target == t_pre_db:
        cand_d = {"map": sig.get("map_target_dist", float("inf")), "far": far_dist}.get(self._icbm_src)
        veh, pts, v_e = self._veh, self._map_targets, sig["v_ego"]

        def pen_fn(v):     # vision's own pricing: base hump given back (floor = v), descent + left extras and rain still off
          return icbm_penalise(veh, pts, v, "vis", sig, plat, plon, far_dist, far_raw)[0]

        def unseen_fn(trust):
          # the most-binding mapd point the camera has NOT measured, as a decel envelope from here at the COMFORT decel
          # (firm_decel 0: not the large-drop firming -- a raise must leave the whole comfort budget for a curve it cannot see)
          mask, _ = icbm_passed_points(pts, plat, plon, getattr(self, "_cur_bearing", None), v_e)   # None = unfiltered (stricter)
          ahead = pts if mask is None else [q for q, gone in zip(pts, mask, strict=True) if not gone]
          ev, ed, _ = icbm_far_map_candidate(ahead, plat, plon, v_e, ref, icbm_map_eff_scale, veh.icbm_map_scale, 0.0,
                                             eff_fn=eff_fn, min_d=trust)
          if not math.isfinite(ed):
            return float("inf")
          return math.sqrt(ev * ev + 2.0 * ICBM_A_DECEL * max(ed - ICBM_MARGIN_M, 0.0))
        try:
          v_vr, self._icbm_vis_raise = icbm_vis_raise(
            self._icbm_ep.phase == "cap", self._icbm_src, target, cand_d, v_e, sig.get("vis_k_max"),
            sig.get("vis_reach", 0.0), veh.icbm_restore_hold_lat_accel, getattr(self, "_icbm_vis_k0", None),
            sig.get("spd_lim", 0.0), pen_fn, unseen_fn)
        except Exception as e:
          # Rule 2: a defect here costs the vision raise (mapd's cap stands), never the IcbmTarget publish; said out loud
          v_vr, self._icbm_vis_raise = None, "err"
          now_w = time.monotonic()
          if now_w - getattr(self, "_icbm_vis_err_t", -1e9) > ICBM_ERR_LOG_S:
            self._icbm_vis_err_t = now_w
            cloudlog.exception(f"icbmvisraise2pnw: vision raise FAILED ({type(e).__name__}) -- mapd's cap stands")
      else:
        v_vr, self._icbm_vis_raise = None, "notMap"
      if v_vr is not None:
        k = float(sig["vis_k_max"])
        k0 = getattr(self, "_icbm_vis_k0", None)
        self._icbm_vis_k0 = k if k0 is None else min(k0, k)
        self._icbm_vis_v, self._icbm_vis_fed = round(v_vr, 2), True
        target = db_raise_t = min(v_vr, ref)     # never above the set the cap latched from (a straight road reads ~inf)
        vis_raise_confirm = ICBM_VIS_RAISE_CONFIRM_S
      else:
        self._icbm_vis_k0 = None
      # curvefloor2pnw: POSTED-LIMIT FLOOR for the ICBM path, low limits only.
      # 2026-08-11 06:52: spdLim 11.2 (25 mph), map target 7.3 m/s sustained 12 s, stock set tapped
      # 23.7 -> 7.15 (16 mph). icbmratchet2pnw only confirms single-tick OUTLIER drops, so nothing
      # caught it. Placed HERE -- after the penalties, before _icbm_ep.step -- so the floored value
      # is what the ratchet confirms and publishes; a RAISE can never trip the outlier-drop gate.
      # Floored at limit MINUS the same penalties VTSC subtracts (vtsc_controller floor_v), not at
      # the bare limit: flooring at the raw posted value would undo the Lightning curve margin and
      # the rain margin that were just applied, which icbmalign2pnw and rain2pnw exist to preserve.
      # min(..., ref) so the floor can only ever RAISE a too-low target toward the limit, never
      # command anything above the reference the driver/episode already allows.
      self._icbm_floor_lim, self._icbm_floor_pend = C.icbm_floor_limit(
        sig.get("spd_lim", 0.0), self._icbm_floor_lim, now, self._icbm_floor_pend)
      if target is not None and self._icbm_floor_lim > 0.0:
        try:
          floor = self._icbm_floor_lim - self._veh.curve_speed_penalty_ms(self._icbm_floor_lim) \
                                       - self._veh.rain_penalty_ms()
        except Exception:
          note_fail("ces_pnw", "the curve floor penalty")
          floor = 0.0            # any penalty failure -> no floor (pre-curvefloor2pnw behaviour)
        if floor > 0.0:
          floored = min(max(target, floor), ref)
          self._icbm_floor_hit = floored > target + 1e-9
          target = floored
        else:
          self._icbm_floor_hit = False
      else:
        self._icbm_floor_hit = False
      # icbmconsist2pnw: POINT-MATCHED POLYLINE CURVATURE -- TELEMETRY ONLY. NOTHING HERE TOUCHES
      # CONTROL, deliberately.
      #
      # THE GOAL: the 2026-09-08 20:28 phantom (mapd claimed a curve on a straight 60 mph motorway;
      # ICBM dragged the set 70 -> 44 mph) needs mapd's velocity checked against real geometry. The
      # polyline in mapd's own message is that geometry, and icbmcurv2pnw already measures it.
      #
      # WHY THIS IS NOT WIRED, having been built wired and then rejected on the evidence: the
      # existing `icbmK` is the horizon MAXIMUM curvature, not the curvature at MAPD'S point. A
      # review replaying all 4077 ticks of that drive found the two points were 51-328 m apart on
      # every one of the 28 ticks a check would have fired -- never closer than 50 m -- so it was
      # never actually comparing mapd's claim to mapd's curve. On 19:37:47 it contradicted a CORRECT
      # mapd claim (a ramp at R~=38 m, 22 m ahead) using an unrelated gentler curve 172 m further on,
      # and would have suppressed a real slowdown on R 62-172 m geometry. It also fired on 28 of 28
      # eligible ticks with ZERO reading consistent -- a consistency check that never finds
      # consistency is measuring a systematic offset (the pipeline's own scale and penalty factors),
      # not discriminating. And the polyline's under-read tail is p99 3.29x, far beyond any margin
      # that keeps a real curve safe.
      #
      # So: measure first, wire later. `icbmKAt` is the curvature at mapd's OWN target distance and
      # `icbmKAtGap` is how far off the nearest measurable triplet landed -- the number that says
      # whether a comparison is legitimate at all. Same telemetry-first discipline icbmcurv2pnw used
      # before anything read icbmK. Wire a check only once real drives show icbmKAtGap is routinely
      # small; on the one drive we have, it never was.
      self._icbm_k_at = 0.0
      self._icbm_k_at_d = 0.0
      self._icbm_k_at_n = 0
      self._icbm_k_at_gap = 0.0
      if target is not None and self._icbm_src in ("map", "far") and self._map_targets:
        try:
          at_d = {"map": sig.get("map_target_dist", float("inf")), "far": far_dist}.get(self._icbm_src)
          if at_d is not None and math.isfinite(float(at_d)):
            kat, katd, katn, katgap, _ = polyline_curvature_at(
              self._map_targets, plat, plon, MAP_SOURCE_HORIZON_M,
              float(at_d), self._cur_bearing)
            self._icbm_k_at = float(kat)
            self._icbm_k_at_d = float(katd)
            self._icbm_k_at_n = int(katn)
            self._icbm_k_at_gap = float(katgap)
        except (TypeError, ValueError):
          pass                # measurement only; a bad map_target_dist must not disturb control
      # curvelead2pnw (A): LEAD-PACED RELAXATION -- see icbm_lead_pace. After every reduction (penalties,
      # rain) and the posted-limit floor, so it can only RAISE the finished cap, capped at `ref` (the
      # driver's own set / the episode ceiling): ICBM stays DEC-only. When any gate fails -- including the
      # tick the lead stops being tracked -- `target` is simply ICBM's own, unchanged.
      # Known limit, deliberately not "fixed" here: IcbmEpisode's outlier ratchet holds a revert larger
      # than ICBM_RATCHET_OUTLIER_DROP_MS at the last published (relaxed) value for ICBM_RATCHET_CONFIRM_S
      # before publishing it -- the brain reverts the same tick, the PUBLISHED target ~0.6 s later. That
      # value was checked against the truck's bound one tick earlier; the ratchet is out of scope here.
      # Pinned in test_curvelead2pnw.py (closed loop through the Ford executor).
      # A bug anywhere in this block must cost lead pacing, never ICBM's own slowdown: it falls back to `own_t`
      # and says so (_curvelead_failed), instead of escaping into this method's except, where the whole
      # IcbmTarget publish would be lost and the executor would stale-stop.
      own_t = target
      try:
        cand_dist = {"map": sig.get("map_target_dist", float("inf")), "vis": vis_dist,
                     "far": far_dist}.get(self._icbm_src, float("inf"))
        vis_k, vis_reach = sig.get("vis_k_max"), sig.get("vis_reach", 0.0)
        a_lead = self._veh.icbm_lead_lat_accel
        pace, lead_pace_why, k_tight = icbm_lead_pace(
          own_t, ref, sig["v_ego"], self._icbm_src, cand_dist, sig.get("lead_vlead", 0.0), lead_s, lead_why,
          self._icbm_k, self._icbm_k_n, self._icbm_k_at, self._icbm_k_at_n, self._icbm_k_at_gap,
          vis_k, vis_reach, a_lead, self._veh.rain_penalty_ms())
        if pace is not None:
          target = pace
        # curvelead2pnw (B) -- TELEMETRY ONLY. What the geometry+vision sanity rule and the behind-the-truck
        # test WOULD do. Neither value is read by anything below; see icbm_map_sanity / icbm_path_behind.
        sane_t, sane_why = icbm_map_sanity(own_t, ref, sig["v_ego"], self._icbm_src, cand_dist,
                                           self._icbm_k_at, self._icbm_k_at_n, self._icbm_k_at_gap,
                                           vis_k, vis_reach, a_lead)
        behind = (icbm_path_behind(self._map_targets, plat, plon, cand_dist)
                  if own_t is not None and self._icbm_src in ("map", "far") else None)
        _curvelead_note(self, now, own_t, pace, lead_pace_why, lead_s, sig.get("lead_vlead", 0.0), k_tight,
                        vis_k, sane_t, sane_why, behind)
      except Exception as e:
        # silentexc2pnw: caught broadly (a code defect must cost lead pacing, not the IcbmTarget publish). The log
        # now names the exception type and counts failures; _curvelead_failed cannot raise (see there).
        target = own_t
        _curvelead_failed(self, now, own_t, e)
      # icbmrestore2pnw: run the episode machine — it forwards caps unchanged ('dec'), enters the
      # bounded GUARDED restore when the curve clears, and hard-aborts on any driver-intent signal.
      driver_pedal = bool(sig.get("gas")) or bool(sig.get("brake"))
      # terwilliger2pnw: the accelerator ALONE suspends the episode (the restore resumes after the lift) on a car with
      # the capability; the brake still ends everything. Tesla: gas_resume False -> exactly the previous behaviour.
      driver_gas = bool(sig.get("gas")) and not bool(sig.get("brake"))
      # gpsdrgate2pnw: STALE-GPS HOLD of a running map/far cap (ICBM_GPS_STALE_HOLD_MAX_S). Vision binding this
      # tick (target set) or the fix coming back ends it at once; so does leaving the cap phase.
      hold = getattr(self, "_icbm_stale_hold", None)
      hold_left = None
      if target is None and gps_state == "stale" and self._icbm_ep.phase == "cap":
        if hold is None:
          declined = ("notMap" if getattr(self, "_icbm_cap_src", None) not in ("map", "far") else
                      "noDistance" if self._icbm_ep._last_cap_dist is None else
                      "noCap" if self._icbm_ep._committed_target is None else None)
          if declined is None:
            hold = self._icbm_stale_hold = {"t0": now, "t": now, "left": self._icbm_ep._last_cap_dist + ICBM_MARGIN_M,
                                            "on": True}
            cloudlog.event("ces_icbm_stale_hold", state="hold", cap=round(self._icbm_ep._committed_target, 2),
                           dist=round(self._icbm_ep._last_cap_dist, 1), age=self._icbm_gps_age)
          else:                     # Rule 2: say why the cap was NOT held, once per episode (hold stays "off")
            self._icbm_stale_hold = {"on": False}
            cloudlog.event("ces_icbm_stale_hold", state="declined", why=declined, src=getattr(self, "_icbm_cap_src", None))
        if hold is not None and hold["on"]:
          hold["left"] -= max(float(sig["v_ego"]), 0.0) * (now - hold["t"])
          hold["t"] = now
          if hold["left"] > 0.0 and now - hold["t0"] <= ICBM_GPS_STALE_HOLD_MAX_S:
            target, self._icbm_src = self._icbm_ep._committed_target, "gpsHold"
            hold_left = max(hold["left"] - ICBM_MARGIN_M, 0.0)
          else:
            hold["on"] = False
            why = "passed" if hold["left"] <= 0.0 else "maxTime"
            cloudlog.event("ces_icbm_stale_hold", state="release", why=why, held_s=round(now - hold["t0"], 1))
            if why == "maxTime":
              # Fable B2: the curve is still unlocated, and "unknown is not clear" holds at the time bound too.
              # End the episode WITHOUT a restore: the set stays where ICBM put it, for the driver to raise.
              self._icbm_ep.reset()
      elif hold is not None:
        if hold["on"]:
          cloudlog.event("ces_icbm_stale_hold", state="release", why="gpsBack" if gps_state != "stale" else
                         ("capBound" if target is not None else "episodeEnded"), held_s=round(now - hold["t0"], 1))
        self._icbm_stale_hold = None
      # icbmfalsify2pnw: END a RUNNING map/far cap the truck has DRIVEN PAST and MEASURED WRONG (see
      # _icbm_falsify_gate). Placed HERE, last of the ICBM decision, for two reasons:
      #   * `target` is the value that will be published -- every penalty, the posted-limit floor and the
      #     lead pace have already been applied, so k_map = A_LAT/target^2 is computed on the same number
      #     the replay's icbmT was (a target raised by the lead pace simply makes the rule less willing to
      #     abort, which is the safe direction);
      #   * it is after gpsdrgate2pnw's stale hold, so a cap the truck has MEASURED wrong is not re-held
      #     the same tick by "we lost the fix, keep holding" -- a measurement outranks that guess. (A LATER
      #     tick can still re-hold on the sticky _icbm_cap_src; bounded by ICBM_GPS_STALE_HOLD_MAX_S, and
      #     the same exposure behindrun2pnw noted for any clear.)
      # THE ARRIVAL EVIDENCE BELONGS TO THE MAP/FAR CAP THAT IS RUNNING RIGHT NOW, so ANY tick without one
      # forgets it -- not just a tick where the EPISODE ended (`starting`). That was the original condition and
      # it left ICBMFALSIFY2PNW.md §5 open: a cap can stop binding, or be bound by vision / the stale-GPS hold,
      # for a few ticks WITHOUT the episode leaving its cap phase (the S-gap clear debounce holds the phase for
      # ~3 s). Across such a gap min_d and prev_d survived, and the next map candidate -- a DIFFERENT node, one
      # the truck has NOT driven to -- was measured against them: min_d <= PASS_M from the node already behind
      # made it read "arrived" immediately, so a curve STILL AHEAD could be falsified on curvature measured
      # before it. icbm_falsify_tick's own re-anchors do not cover this: the wall-time "gap" re-anchor needs
      # ICBM_FALSIFY_MAX_DT_S (1 s, i.e. > 4 ticks) and the "newPoint" jump test only sees a jump larger than
      # v_ego*dt + JUMP_M, which at 25 m/s over a 1 s hiatus is 35 m of slack. Resetting is the conservative
      # direction in both senses: the rule must re-arrive before it can end anything, and a cap it cannot judge
      # STANDS.
      if starting or target is None or self._icbm_src not in ("map", "far"):
        _icbm_falsify_reset(self)
      else:
        target = _icbm_falsify_gate(
          self, now, target, self._icbm_src,
          sig.get("map_target_dist", float("inf")) if self._icbm_src == "map" else far_dist,
          getattr(self, "_sl_k_actl", None), sig["v_ego"])
      # icbmmapfirst2pnw: hand the episode the binding candidate's DISTANCE (apex-passage detection
      # for the early restore) and the in-curve flag (restore entry deferral / restore pause).
      src_dist = {"map": sig.get("map_target_dist", float("inf")),
                  "vis": vis_dist, "far": far_dist, "gpsHold": hold_left}.get(self._icbm_src)
      # icbmrestorecap2pnw: bound what a RESTORE may give back by the road the truck is on NOW.
      # Driver report 2026-09-13 15:46 PT: the curve cleared as the truck entered a 25 mph zone and
      # restore tapped the set 27 -> 60 there. Updated every tick (not only during restore) so the
      # debounce history is warm when a restore begins.
      # getattr, not a bare attribute: an AttributeError here would be swallowed by this method's
      # own except and silently skip ICBM for the tick -- same reason _icbm_err_last is read this way.
      rcap_lim, self._icbm_rcap_state = C.icbm_restore_limit(sig.get("spd_lim", 0.0),
                                                             getattr(self, "_icbm_rcap_state", None), now)
      # sazoneset2pnw (driver directive 2026-09-13): the restore goes back to the pre-curve set; it is capped
      # ONLY when the limit dropped while this episode ran (see icbm_stale_zone_cap), and that cap is sticky.
      # "Proportional" = the driver has zone speeds on (speedadjust AutoSpeedReduce >= 2), read from its
      # forwarded status. A missing/unreadable mode is not evidence it is on: it falls back to limit + 5.
      icbm_note_speedadjust(self._icbm_ep, getattr(self, "_sa_tele", None), rcap_lim)
      self._icbm_rcap = float(self._icbm_ep.zone_cap) if self._icbm_ep.zone_cap is not None else 0.0
      # restorehold2pnw: would the curve ahead be too sharp at the speed a restore gives back (the latched ceiling,
      # or the zone cap below it)? Evaluated whenever an episode holds a ceiling so the telemetry shows it before
      # the restore begins; the episode acts on it ONLY in its restore phase. getattr: the stub-built controllers in
      # tests predate this field, and a missing attribute must cost the hold, not this whole publish.
      # The curve target (vision's bar and the safe-speed A) and the polyline's higher bar; the target at 0 turns the
      # whole hold off, polyline included.
      rhold, self._icbm_rhold_a, rhold_src, rhold_vsafe = False, None, None, None
      if self._icbm_ep.phase in ("cap", "restore") and self._icbm_ep.ceiling is not None:
        v_back = self._icbm_ep.ceiling if self._icbm_rcap <= 0.0 else min(self._icbm_ep.ceiling, self._icbm_rcap)
        a_tgt = getattr(self._veh, "icbm_restore_hold_lat_accel", 0.0)
        a_poly = getattr(self._veh, "icbm_restore_hold_poly_lat_accel", 0.0) if a_tgt > 0.0 else 0.0
        rhold, self._icbm_rhold_a, rhold_src, rhold_vsafe = icbm_restore_ahead_hold(
          v_back, self._icbm_k, self._icbm_k_n, self._icbm_k_ahead, sig.get("vis_k_max"), a_poly, a_tgt, a_tgt)
        if rhold:
          self._icbm_rhold_src = rhold_src
        # F3 (Fable, Rule 2): a RUNNING restore that cannot look ahead at all is said out loud once, not found post hoc
        # -- that is the exact shape of the Tumwater restore had the polyline been missing.
        _icbm_rhold_blind(self, rhold_src if self._icbm_ep.phase == "restore" and rhold_src in ("noGeom", "badInput")
                          else None)
      else:
        _icbm_rhold_blind(self, None)
      pub_target, direction = self._icbm_ep.step(now, target, sig["v_set"],
                                                 self._stock_set, self._stock_on, driver_pedal,
                                                 cap_dist=src_dist, v_ego=sig["v_ego"], in_curve=in_curve,
                                                 restore_cap=self._icbm_rcap if self._icbm_rcap > 0.0 else None,
                                                 limit_now=rcap_lim if rcap_lim > 0.0 else None,
                                                 hold_ahead=rhold, hold_vsafe=rhold_vsafe,
                                                 gas_resume=self._veh.lightning_curve_slow, driver_gas=driver_gas,
                                                 db_raise_t=db_raise_t, raise_confirm_s=vis_raise_confirm)
      if self._icbm_vis_fed:   # icbmvisraise2pnw: the episode's verdict on vision's raise; "held" = the set is already there
        self._icbm_vis_raise = self._icbm_ep.db_raise or "held"
      _icbm_rhold_note(self, now, rhold_src)
      if late_ok and late_knob > 0.0 and self._icbm_ep.phase == "cap":
        # this tick started the cap (late_ok is a START-tick quantity): remember WHERE the starting candidate is (cd, the
        # along-path distance of the covered candidate that qualified the start)
        self._icbm_late_latch, self._icbm_late_anchor, self._icbm_late_anchor_t = True, float(cd), now
      elif hold_d is not None and self._icbm_ep.phase == "cap":
        # a running held cap: re-anchor on the candidate that matches the dead-reckoned spot, else keep dead-reckoning
        # Map-node distances are UNSIGNED: past the node it reads as a positive distance again. So the re-anchor may never move the
        # tracked distance UP by more than ICBM_LATE_REANCHOR_SLACK_M, and stops within ICBM_LATE_REANCHOR_STOP_M of the node --
        # otherwise a node the passed-point gate cannot call passed (slow < 5 m/s, no heading, off path) would keep the latch alive
        # until it left the horizon, and the pass exit would never fire.
        near = (self._icbm_src in ("map", "far") and abs(src_dist - hold_d) <= ICBM_LATE_HOLD_TOL_M
                and hold_d > ICBM_LATE_REANCHOR_STOP_M)
        new_a = min(src_dist, hold_d + ICBM_LATE_REANCHOR_SLACK_M) if near else hold_d
        self._icbm_late_anchor, self._icbm_late_anchor_t = new_a, now
      self._icbm_ceiling = self._icbm_ep.ceiling
      self._icbm_dir = direction
      if direction == "inc" and getattr(self._icbm_ep, "db_raise", None) != "acted":   # icbmdbraise2pnw: a DB raise in a cap keeps its source label
        self._icbm_src = "restore"      # telemetry: the restore phase is its own source label
      # curvedbtel2pnw section 3.4 (Fable I1) -- TELEMETRY ONLY, nothing below reads it. Latched AFTER
      # the restore relabel so it can never name a distance for a source that is no longer a map
      # point, and taken from `src_dist`, which is the same distance the episode machine was just
      # handed: the record's mapLat/mapLon then locate the curve ICBM is ACTUALLY reacting to,
      # including a far candidate out at MAP_SOURCE_HORIZON_M that CES's own mapDist cannot see.
      #
      # The POINT is resolved HERE, not at record time, and that is the whole correctness argument
      # (Fable 2026-09-16, round 2). `src_dist` is a haversine from `plat`/`plon` -- ICBM's
      # PROJECTED position (icbm_project_position advances the fix by v * (age - ICBM_GPS_LAG_KEEP_S),
      # order +-25-40 m at highway speed). `_cur_lat`/`_cur_lon` at record time is a different origin
      # again, and CES's own mapDist is measured from THAT one. Handing a distance measured from one
      # origin to a matcher anchored on another picks the node whose distance happens to agree --
      # which is the NEIGHBOURING node once the offset approaches CURVE_CAND_TOL_M, or nothing at all.
      # Proven on this feature's own integration test: a candidate 300 m from the fix was logged as
      # the node at 339 m, and the test passed because the check was made against the same wrong
      # distance. Resolve where the distance was measured; carry the point, not the number.
      if self._icbm_src in ("map", "far"):
        self._icbm_cand_d = src_dist
        self._icbm_cand_pt = map_candidate_point(self._map_targets, plat, plon, src_dist)
      else:
        self._icbm_cand_d, self._icbm_cand_pt = None, (None, None)
      self._icbm_last_target = round(pub_target, 2) if pub_target is not None else None
      if pub_target is not None:
        # JSON params take a DICT (params_pyx serializes it; a pre-dumped string raises TypeError —
        # Gemini review catch that would have silently killed every publish)
        # ceiling: the episode latch, or — for an episode-less forwarded cap (ACC off / pedal
        # pressed, episode reset) — the driver's current set: the exact pre-restore reduce-only
        # semantics. The executor clamps target <= ceiling either way.
        ceil_pub = self._icbm_ceiling if self._icbm_ceiling is not None else sig["v_set"]
        payload = {"target": round(pub_target, 2), "ceiling": round(ceil_pub, 2), "ts": time.time()}  # noqa: TID251 -- wall clock heartbeat shared with the executor
        if direction == "inc":
          payload["dir"] = "inc"        # explicit marker: executor's inc path is ONLY reachable via this
          if getattr(self._icbm_ep, "db_raise", None) == "acted":
            # icbmdbraise2pnw: speedadjust must read these SET+ taps as ours, not the driver's (icbmvisraise2pnw: visRaise too)
            payload["why"] = "visRaise" if getattr(self, "_icbm_vis_fed", False) else "dbRaise"
        self.mem_params.put("IcbmTarget", payload)
      else:
        self.mem_params.put("IcbmTarget", {})
    except Exception:
      # RULE 2. This `except` used to be a bare `pass`, and it bit during this very change: a missing
      # attribute raised here, the publish never happened, and the ONLY symptom was a test failing
      # downstream on an absent target. In production the symptom is worse and quieter -- no
      # IcbmTarget publish means the Ford executor stale-stops after 2 s and ICBM is simply DEAD for
      # the rest of the drive, with nothing anywhere saying so.
      # Still swallowed (this must never raise into the control loop), but no longer silent.
      # Throttled: at ~4 Hz a persistent fault would otherwise flood the log it needs to be seen in.
      # getattr with a default, not self._icbm_err_last: this runs on the failure path, and an
      # AttributeError HERE would escape the except and reach the control loop -- an error handler
      # that can itself raise is worse than none. (Caught by a stub that lacked the field.)
      try:
        now_w = time.monotonic()
        due = now_w - getattr(self, "_icbm_err_last", -1e9) > ICBM_ERR_LOG_S
        if due:
          self._icbm_err_last = now_w
      except Exception:
        due = False
      if due:
        try:
          cloudlog.exception("icbm: _icbm_step FAILED -- no IcbmTarget published; the executor will stale-stop and ICBM is inert until this clears")
        except Exception:
          pass                      # logging must not become the thing that raises

  def _icbm_roaddb(self, target, sig, plat, plon, ref, ep_ceiling, starting, in_curve,
                   vis_v, vis_dist, ttc, far_v, far_dist, far_raw):
    """curvedblive2pnw: one ICBM decision through the curve DB (curvedb_live.CurveDbLive.decide).
    Returns (target, far_dist) and may relabel self._icbm_src. A defect here costs the DB, never ICBM:
    on any exception the target, source and distance are returned untouched, and it is logged."""
    try:
      inf = float("inf")
      v_ego, v_set = sig["v_ego"], sig["v_set"]
      veh = self._veh
      eff_fn = getattr(self, "_icbm_eff_fn", None)   # curveshape2pnw: the live pricer, None otherwise
      firm, late_drop, late_vmax, late_hold = _icbm_tick_params(self, veh)   # icbmlatestart2pnw: this tick's values

      def one(map_v=0.0, map_dist=inf, v_vis=0.0, d_vis=inf, v_far=0.0, d_far=inf):
        # a single source through ICBM's own binding rule
        return icbm_curve_target(v_ego, v_set, map_v, map_dist, ep_ceiling, icbm_map_eff_scale, v_vis, d_vis,
                                 map_scale=veh.icbm_map_scale, firm_decel=firm,
                                 far_v=v_far, far_dist=d_far, track=True, eff_fn=eff_fn, late_drop=late_drop,
        late_apex_max=late_vmax, late_hold=late_hold)[0]

      # points the truck has already passed never re-enter as a re-derived candidate (behindgate2pnw's own test)
      mask, _why = icbm_passed_points(self._map_targets, plat, plon, getattr(self, "_cur_bearing", None), v_ego)
      if self._map_targets:
        _passed_why_log(self, "roaddb", _why)     # upcgate2pnw (Rule 2): cannot tell -> the pool below is unfiltered
      passed = {id(p) for p, gone in zip(self._map_targets, mask, strict=True) if gone} if mask is not None else set()

      def cands_fn():
        vis = (vis_v, vis_dist)
        if starting and not icbm_vision_may_start(vis_dist, ttc, icbm_map_reach(self._map_targets, plat, plon)):
          vis = (0.0, inf)                  # the MAP-FIRST start rule, as _icbm_step applies it
        m_v, md, f_v, f_d, f_r = sig.get("map_target_v", 0.0), sig.get("map_target_dist", inf), far_v, far_dist, far_raw
        sig_c = sig
        if passed:
          # upcgate2pnw: BOTH sources are re-derived on the points still ahead. _icbm_passed_gate re-derives only the
          # source that bound, so with src=map and the gate clear the far candidate (or the reverse) reached the DB pool
          # unfiltered and a row at a passed node could lower it. Where the gate already re-derived, this is the same value.
          ahead = [p for p in self._map_targets if id(p) not in passed]
          m_v, md = upcoming_curve(ahead, plat, plon, v_ego, C.CURVE_MAP_LOOKAHEAD_S)
          f_v, f_d, f_r = icbm_far_map_candidate(ahead, plat, plon, v_ego, ref, icbm_map_eff_scale,
                                                 veh.icbm_map_scale, firm, eff_fn=eff_fn)
          sig_c = {**sig, "map_target_v": m_v, "map_target_dist": md}
        pre = {"map": (one(map_v=m_v, map_dist=md), md),
               "far": (one(v_far=f_v, d_far=f_d), f_d),
               "vis": (one(v_vis=vis[0], d_vis=vis[1]), vis[1])}
        cands = {s: None if a is None else
                 (icbm_penalise(veh, self._map_targets, a, s, sig_c, plat, plon, f_d, f_r, pricer=eff_fn)[0], d)
                 for s, (a, d) in pre.items()}
        pts = {"map": map_candidate_point(self._map_targets, plat, plon, md),
               "far": map_candidate_point(self._map_targets, plat, plon, f_d)}
        return cands, pts

      def recand_fn(s, pts):
        # the map/far candidate re-derived on a subset of mapd's points (a raised curve's stretch removed)
        pts = [p for p in pts if id(p) not in passed]
        if s == "map":
          tv, td = upcoming_curve(pts, plat, plon, v_ego, C.CURVE_MAP_LOOKAHEAD_S)
          a = one(map_v=tv, map_dist=td)
          sig2, fd, fr = {**sig, "map_target_v": tv, "map_target_dist": td}, far_dist, far_raw
        else:
          fv, td, fr = icbm_far_map_candidate(pts, plat, plon, v_ego, ref, icbm_map_eff_scale,
                                              veh.icbm_map_scale, firm, eff_fn=eff_fn)
          a = one(v_far=fv, d_far=td)
          sig2, fd = sig, td
        if a is None:
          return None
        return ((icbm_penalise(veh, self._map_targets, a, s, sig2, plat, plon, fd, fr, pricer=eff_fn)[0], td),
                map_candidate_point(pts, plat, plon, td))

      src0 = self._icbm_src
      t, src, fd = self._roaddb.decide(
        today=target, src=src0, cands_fn=cands_fn, recand_fn=recand_fn, points=self._map_targets, plat=plat, plon=plon, ref=ref,
        posted=sig.get("spd_lim", 0.0), horizon_m=ICBM_MAP_HORIZON_M, bind_fn=lambda v, d: one(v_far=v, d_far=d),
        min_drop=ICBM_MIN_DROP_MS, way_sel=self._way_sel, hwy=self._hwy_class, allow=not (starting and in_curve))
    except Exception as e:
      now_w = time.monotonic()
      if now_w - getattr(self, "_roaddb_err_t", -1e9) > ICBM_ERR_LOG_S:
        self._roaddb_err_t = now_w
        cloudlog.exception(f"curvedb_v2: decision FAILED ({type(e).__name__}) -- ICBM keeps its own target")
      return target, far_dist
    if src != src0 or t != target:
      self._icbm_src = src
      if fd is not None:
        far_dist = fd
      # gpsdrgate2pnw's sticky map provenance, re-taken for the source that now binds (same rule as above)
      if t is not None and (src in ("map", "far") or self._icbm_ep.phase != "cap"):
        self._icbm_cap_src = src
    return t, far_dist

  def _publish_status(self, sig, want: bool) -> None:
    """Log mode transitions and publish a throttled CESStatus snapshot to the in-memory param store
    for the on-screen overlay. Display/diagnostics only — never affects the returned decision."""
    mode = "experimental" if want else "chill"
    tele = decision_telemetry(sig) if sig is not None else {
      "reason": "noData", "curvePct": 0, "curveSrc": "", "mapV": 0.0, "mapDist": 0.0, "vEgo": 0.0,
      "stp": False,   # stophold2pnw (B): keep the key present on the noData path too
    }
    tele["mode"] = mode
    # stopintent2pnw: the adopt record must show WHICH entry path fired — decide_active's reason
    # cannot know the state machine took the fast path, so override from the sm status (it holds
    # "stopIntent" exactly for the cycle the preemption happened).
    # ces2core2pnw: when CES2 is LIVE, the CES2 core's status is the authoritative reason instead.
    if mode == "experimental":
      if self._ces2_live and self._ces2_reason:
        tele["reason"] = self._ces2_reason
      # standstill2pnw: the hold tags too — while a hold is the ONLY thing keeping Experimental,
      # decide_active's reason reads "chill", which made the 11:34 flapping forensics blind to WHY
      # the mode was held. Overlay/log now shows the state machine's authoritative reason.
      # cesnochill2pnw: "stopLatch" added — the hard latch's own override tag, so field telemetry
      # can never again show "reason": "chill" while mode is actually experimental.
      # expdefault3pnw: not in forced Experimental, where the state machine stands still and keeps an old status.
      elif self._button != C.BTN_EXP and self._sm.status() in ("stopIntent", "stopHold", "standstillHold", "stopLatch"):
        tele["reason"] = self._sm.status()
    # ces2core2pnw shadow A/B channel: CES2's would-be decision + graded urgency + the cumulative
    # divergence-edge counter, on EVERY record (the replay/acceptance dataset).
    tele["ces2Mode"] = self._ces2_mode
    tele["ces2Reason"] = self._ces2_reason
    tele["ces2Urgency"] = round(float(self._ces2_urg), 3)
    tele["ces2Div"] = self._ces2_div.count
    tele["ces2Live"] = self._ces2_live
    tele["button"] = int(self._button)
    tele["enabled"] = True
    # mapd diagnostics so the overlay can always show what mapd is up to (curve half is map-driven):
    tele["mapPts"] = len(self._map_targets)                       # MapTargetVelocities points cached
    tele["gps"] = self._cur_lat is not None and self._cur_lon is not None  # LastGPSPositionPnw fix present
    # icbm2pnw overlay feed (driver req 2026-07-11): current button-management target + the truck's
    # reported stock set speed, so the debug box can show "ICBM 24>18" while taps are stepping it down.
    # The shadow flag itself MUST be in the overlay feed too — the renderer keys the grey SHADOW
    # labels and the ICBM line on it (it was only in the ces_events record; the overlay kept showing
    # orange EXPERIMENTAL in shadow — driver caught it twice, 2026-07-11).
    tele["shadow"] = self._shadow
    if self._shadow:
      tele["icbmT"] = self._icbm_last_target
      tele["icbmSrc"] = self._icbm_src           # curveslow-lightning: "map"/"vis"/"restore" source
      tele.update(_curvelead_tele(self))         # curvelead2pnw: lead pacing (A) + sanity telemetry (B)
      # curvefloor2pnw: the posted-limit floor. icbmFlr = the debounced limit backing it (0 = no
      # floor active), icbmFlrHit = the floor actually raised the target on this tick. Without both
      # on the drive log there is no way to tell "the floor never applied" from "the floor applied
      # and was not needed" -- the exact ambiguity that made the 2026-08-11 over-slow hard to close.
      # icbmcurv2pnw: what the polyline ACTUALLY says, beside what mapd claimed. icbmKN==0 means
      # unmeasurable, not straight -- read it before believing icbmK. On the overlay feed as well as
      # the event log because CESStatus is the 5 Hz live channel: `cat /dev/shm/params/d/CESStatus`
      # answers "is the measurement running right now" without waiting for a drive.
      tele["icbmK"] = round(float(self._icbm_k), 6)
      tele["icbmKD"] = round(float(self._icbm_k_dist), 0)
      tele["icbmKV"] = round(float(self._icbm_k_v), 1)
      tele["icbmKN"] = int(self._icbm_k_n)
      tele["icbmKAhead"] = bool(self._icbm_k_ahead)
      # icbmconsist2pnw: the POINT-MATCHED reading beside mapd's own claim. icbmKAtGap says how far
      # the nearest measurable triplet fell from mapd's point -- i.e. whether comparing the two is
      # legitimate on this tick at all. Telemetry only; nothing consumes these for control yet.
      tele["icbmKAt"] = round(float(self._icbm_k_at), 6)
      tele["icbmKAtD"] = round(float(self._icbm_k_at_d), 0)
      tele["icbmKAtN"] = int(self._icbm_k_at_n)
      tele["icbmKAtGap"] = round(float(self._icbm_k_at_gap), 0)
      tele["icbmFlr"] = round(float(self._icbm_floor_lim), 1)
      # icbmslow2pnw: the map-rating floor (m/s) and whether it gave penalty back this tick.
      tele["icbmMapFlr"] = round(float(getattr(self, "_icbm_map_flr", 0.0) or 0.0), 2)
      tele["icbmMapFlrHit"] = bool(getattr(self, "_icbm_map_flr_hit", False))
      tele["icbmLeft"] = getattr(self, "_icbm_left", None)          # curvefix2pnw
      tele["icbmLeftSrc"] = getattr(self, "_icbm_left_src", None)
      tele["icbmRCap"] = round(float(getattr(self, "_icbm_rcap", 0.0) or 0.0), 1)   # icbmrestorecap2pnw: 0 = no cap
      tele.update(_rhold_tele(self))              # restorehold2pnw: restore held for the curve ahead
      # icbmrestorecap2pnw (Fable review): the hold publishes nothing, so without the phase a 45 s
      # hold is indistinguishable from idle in ces_events -- and on-car validation depends on it.
      tele["icbmPhase"] = getattr(getattr(self, "_icbm_ep", None), "phase", None)
      tele["icbmC"] = getattr(getattr(self, "_icbm_ep", None), "ceiling", None)   # uimax2pnw: driver's latched max, m/s (screen MAX SPEED)
      tele["icbmZoneWhy"] = getattr(getattr(self, "_icbm_ep", None), "zone_why", None)      # sazoneset2pnw
      tele["icbmRestoreWhy"] = getattr(getattr(self, "_icbm_ep", None), "restore_why", None)  # terwilliger2pnw
      tele["icbmGas"] = getattr(getattr(self, "_icbm_ep", None), "gas_res", None)             # terwilliger2pnw
      tele["icbmDbRaise"] = (None if getattr(self, "_icbm_vis_fed", False)                     # icbmdbraise2pnw
                             else getattr(getattr(self, "_icbm_ep", None), "db_raise", None))
      tele["icbmVisRaise"] = getattr(self, "_icbm_vis_raise", None)   # icbmvisraise2pnw: icbm_vis_raise gate / wait/acted/capped/held
      tele["icbmVisV"] = getattr(self, "_icbm_vis_v", None)           # icbmvisraise2pnw: vision's raise speed, m/s (None = refused)
      tele["icbmLatchLim"] = getattr(getattr(self, "_icbm_ep", None), "latch_limit", None)  # sazoneset2pnw
      tele["icbmFlrHit"] = bool(self._icbm_floor_hit)
      tele["icbmDir"] = self._icbm_dir           # icbmrestore2pnw: "dec" capping / "inc" restoring
      tele["icbmSet"] = self._stock_set
      tele["icbmOn"] = self._stock_on
      tele["icbmGate"] = self._icbm_gate         # icbmmapfirst2pnw: start suppressed & why (or None)
      tele["icbmStartWhy"] = getattr(self, "_icbm_start_why", None)   # icbmlatestart2pnw: env/track/trackLead/trackBound/lateWait
      tele["mapReach"] = self._icbm_map_reach    # icbmmapfirst2pnw: map coverage m (0/None = blind)

    # (a) transition ("adopt") — one record per chill<->experimental change, cloudlog + event file.
    if mode != self._last_mode:
      cloudlog.info("CES %s->%s button=%d reason=%s curve=%d%%(%s) vEgo=%.1f vSet=%.1f az=%s mapV=%.1f",
                    self._last_mode, mode, self._button, tele.get("reason"),
                    tele.get("curvePct", 0), tele.get("curveSrc", ""), tele.get("vEgo", 0.0),
                    tele.get("vSet", 0.0), tele.get("accelZone"), tele.get("mapV", 0.0))
      rec = self._event_record("adopt", tele)
      rec["from"], rec["to"] = self._last_mode, mode
      rec.update(_wb_tele(self, time.monotonic()))   # wheelbtnlog2pnw: adopt drains the window too, so no press is lost
      self._append_event(rec)
      self._last_mode = mode
    else:
      # (b) heartbeat ("tick") — ~1 Hz breadcrumb so the WHOLE drive's GPS track + state is captured
      # (lets us place every adoption on the route and apply the highway / 300 ft buffer in analysis).
      now2 = time.monotonic()
      if now2 - self._tick_last >= C.TICK_S:
        self._tick_last = now2
        # parkgate2pnw: suppress the breadcrumb while the shifter is in PARK -- and only then. A
        # red-light stop is vEgo 0 in DRIVE and still logs at full rate. While suppressing, one
        # marked record per PARK_HEARTBEAT_S is still written (carrying parkGate/parkSupp), so the
        # window can never be misread as a dead logger. Adopt records above are never gated.
        park_d = self._park_decision(now2)
        if park_d != PARK_SUPPRESS:
          rec = self._event_record("tick", tele)
          rec.update(self._park_gate.record_fields(park_d))
          rec.update(_wb_tele(self, now2))      # wheelbtnlog2pnw
          self._append_event(rec)

    # ~5 Hz publish to /dev/shm/params (put a dict -> JSON; nonblocking so the safety loop never waits)
    if self.mem_params is None:
      return
    now = time.monotonic()
    if now - self._tele_last < 0.2:
      return
    self._tele_last = now
    try:
      # stophold2pnw (C): wall-clock heartbeat — the overlay's NO-SIGNAL dead-man compares this
      # against its own clock, so a dead/silent publisher becomes VISIBLE (the driver's "silence
      # must be loud" rule, born of the 2026-07-12 false-silence investigation).
      tele["ts"] = round(time.time(), 2)  # noqa: TID251 -- wall clock heartbeat shared with the overlay
      self.mem_params.put("CESStatus", tele)
    except Exception:
      note_fail("ces_pnw", "the CESStatus write (the overlay goes dead)")

  def _park_decision(self, now: float) -> str:
    """parkgate2pnw: ask the park gate, in the one place both per-tick writers share.

    Wrapped because a TELEMETRY gate must never reach control. _steer_log_step's own try/except is
    deliberately entered AFTER this call (so a suppressed tick costs no _read_map work), which would
    otherwise leave a raise here to propagate into selfdrived's guard around experimental_request()
    -- and that guard forces CES to Chill. A logging decision must not be able to change what the
    car does (Fable review 2026-09-19, finding 3).

    Fails OPEN (returns PARK_LOG: write the record) and says so, throttled -- never silently. A gate
    that stopped gating would otherwise be invisible, since "logging everything" is also what the
    healthy pre-feature behaviour looks like."""
    try:
      decision = self._park_gate.update(self._gear, self._v_ego_raw, now, self._park_gate_on)
    except Exception as e:
      self._park_err_n += 1
      if self._park_err_t is None or now - self._park_err_t >= CURVELEAD_ERR_LOG_S:
        cloudlog.exception(f"ces_pnw: park gate raised ({type(e).__name__}) -- the ces_events breadcrumb " +
                           f"keeps logging in full ({self._park_err_n} failure(s) since the last log)")
        self._park_err_t = now
        self._park_err_n = 0
      return PARK_LOG
    self._batt_step(now)   # chargelog2pnw: before the park rotate, so a drive's end record closes that drive's file
    if self._park_gate.park_edge:
      # cesarchive2pnw: end of a drive -> rotate (and so archive) the drive's tail tonight, not days
      # from now. One tick per edge, so once per park transition. Never raises (see rotate_at_park).
      self._enqueue_event(_EV_PARK_ROTATE)    # cesasyncwrite2pnw: the writer thread rotates; never the loop
    return decision

  def _batt_step(self, now: float) -> None:
    """chargelog2pnw: an {"ev": "batt"} record once a minute in Park and at each drive's start and end (battlog.py).
    Never raises (it runs inside _park_decision's never-raise contract); a failure is logged, rate-limited."""
    try:
      gear = self._gear
      driving_gear = gear is not None and gear != GearShifter.park and gear != GearShifter.unknown
      why = self._batt_sched.step(self._park_gate.parked, driving_gear, now)
      fields = None
      if why is None and self._batt_sched.start_pending:
        fields = batt_fields(self.mem_params, self._veh.everdrive, self._veh.battery_status)
        if self._batt_sched.start_due(has_reading(fields), now):
          why = "driveStart"
      if why is None:
        return
      if fields is None:
        fields = batt_fields(self.mem_params, self._veh.everdrive, self._veh.battery_status)
      now_wall = time.time()  # noqa: TID251 -- wall clock, for route/time correlation
      rec = {"t": round(now_wall, 1), "ev": "batt", "why": why, "car": self._car, "gear": self._gear_name, **fields}
      if clock_bad(now_wall):
        rec["clockBad"] = True
      # The Tesla can lose power with no shutdown (car off while it Supercharges): sync the file now, on the writer
      # thread after this line, so the record is on disk rather than in the page cache. Never blocks this loop. Only
      # when the line was queued: a sync of nothing would log a spurious failure.
      if self._append_event(rec):
        self._enqueue_event(_EV_FSYNC)
    except Exception as e:
      self._batt_err_n += 1
      if self._batt_err_t is None or now - self._batt_err_t >= CURVELEAD_ERR_LOG_S:
        cloudlog.exception(f"ces_pnw: battery record failed ({type(e).__name__}) -- " +
                           f"{self._batt_err_n} failure(s) since the last log")
        self._batt_err_t = now
        self._batt_err_n = 0

  def _event_record(self, kind: str, tele: dict) -> dict:
    """Build one rich, flat record for the persistent CES_EVENT_LOG. `kind` is "adopt" (a CES mode
    transition) or "tick" (a ~1 Hz breadcrumb). Includes GPS (lat/lon/bearing), OSM speed limit, a
    coarse highway guess, the accelerate-zone decision + its inputs (vSet/dRel/vLead/aEgo/gas), and
    the curve/map diagnostics — everything needed to verify behavior against the route later."""
    vego = float(tele.get("vEgo") or 0.0)
    hwy = (self._speed_limit >= C.HWY_SPEED_LIMIT) or (vego >= C.HWY_VEGO)  # coarse; authoritative = GPS+OSM+300ft in analysis
    now_wall = time.time()  # noqa: TID251 -- wall clock, for route/time correlation
    # steerpower2pnw: pure functions, computed from fields already read by _read_map() (see __init__).
    # N1 review fix: `vego` above is the "or 0.0"-defaulted value the `hwy` coarse guess intentionally
    # tolerates -- but that same fallback fed straight into achLat made a genuine no-data record
    # (_publish_status's "noData" sentinel tele, or any tele missing "vEgo") indistinguishable from
    # "driving perfectly straight" (k_actl * 0**2 = 0.0). achLat instead uses the RAW reading, None
    # when there isn't one (missing key, or the noData sentinel) -- matching controlsd's
    # _ach_lat_ms2(k_actl, CS.vEgo), which never fakes a 0.0 v_ego in the first place.
    raw_vego = tele.get("vEgo")
    no_data = tele.get("reason") == "noData"
    ach_lat = None if (no_data or raw_vego is None) else _ach_lat(self._sl_k_actl, raw_vego)
    # curvedbtel2pnw section 3.4 (Fable I1): the candidate distance mapLat/mapLon are resolved at.
    # ICBM's own latched one whenever icbmSrc names a map point -- including a FAR candidate out past
    # CES's ~308 m 10 s horizon, where `tele["mapDist"]` reads 0.0 and the coordinates came back null
    # on exactly the far-map phantoms section 3.4 exists to locate. Falls back to mapDist for every
    # other source, exactly as before.
    # getattr, like its _icbm_rcap/_icbm_ep neighbours below: a controller built before this feature
    # (or a permissive test stub) must degrade to the old mapDist behaviour, not raise mid-record.
    cand_d = getattr(self, "_icbm_cand_d", None)
    # The POINT, not the number, when ICBM is the one naming the candidate -- ICBM measured that
    # distance from its projected position, so nothing downstream can re-match it correctly.
    cand_pt = getattr(self, "_icbm_cand_pt", None) if cand_d is not None else None
    if cand_d is None:
      cand_d = tele.get("mapDist")
    rec = {
      "t": round(now_wall, 1),
      "ev": kind, "mode": tele.get("mode"), "reason": tele.get("reason"),
      # wheelbtnlog2pnw: the CES ON-SCREEN mode button (CESButtonState 0=CES 1=Chill 2=Exp), NOT a wheel button --
      # the wheel buttons are wbLast/wbN/wbHeld/wbAge. `button` is the old name, kept for one release only because
      # tools/curvebrain/golden.py reads it from logged ticks; drop it after that reads cesBtn.
      "cesBtn": int(self._button), "button": int(self._button),
      "vEgo": tele.get("vEgo"), "vSet": tele.get("vSet"), "aEgo": tele.get("aEgo"), "gas": tele.get("gas"),
      "accelZone": tele.get("accelZone"),
      # stophold2pnw (B): raw model stop intent — red-vs-green is decidable from the breadcrumb now
      "stp": tele.get("stp"),
      # stophold2pnw (D): car identity (shadow is no longer a car discriminator — alpha-long A/B)
      "car": self._car,
      # parkgate2pnw: THE GEAR, on every record. Before this the log had no gear/park field at all,
      # so a red-light stop and a truck parked in a driveway charging were the same row (vEgo 0) --
      # which is how 93.7% parked content hid for months. `park` is the gate's verdict (gear==park
      # AND not moving), not a restatement of `gear`: the two differ exactly when the gear decode is
      # wrong, which is the case worth being able to see.
      "gear": self._gear_name, "park": self._park_gate.parked,
      "curvePct": tele.get("curvePct"), "curveSrc": tele.get("curveSrc"),
      # lowspeedcurve2pnw: raw vision-curve trigger inputs (why did curvePct stay 0? — Hwy 99
      # 2026-07-13). None on the noData path, same as every other tele passthrough.
      "visLat": tele.get("visLat"), "visTtc": tele.get("visTtc"), "blnk": tele.get("blnk"),
      "mapV": tele.get("mapV"), "mapDist": tele.get("mapDist"), "mapPts": tele.get("mapPts"),
      # mapd220-2pnw PHASE 1: mapd v2.2.0 highwayClass/conditionalSpeedLimit telemetry. PURE
      # OBSERVATION — this is the dataset a later phase validates curve-tiering/freeway-floor/
      # posted-limit gating against (docs/MAPD-V220-UPGRADE.md); nothing here changes any target.
      # condSpdLim truncated to bound the JSONL row size (raw OSM text, unbounded upstream).
      "hwyClass": self._hwy_class,
      "condSpdLim": (self._cond_spd_lim[:80] if self._cond_spd_lim else ""),
      "waySel": self._way_sel,          # waysel2pnw
      "wayOff": self._way_off,          # waysel2pnw
      "dRel": tele.get("dRel"), "vLead": tele.get("vLead"),
      # vtsctele2pnw: explicit lead-present bool + gap time (s) + lead speed delta (m/s)
      # leadrate2pnw: "hasLead" is an ALIAS of the same value as "lead" below (both come straight from
      # s["has_lead"] via decision_telemetry's tele dict) -- added under this name so tick/adopt and
      # the CES-off "steer" record (_steer_log_step) share one field name for the same fact.
      "lead": tele.get("lead"), "hasLead": tele.get("lead"), "gapS": tele.get("gapS"), "dV": tele.get("dV"),
      "gps": tele.get("gps"), "lat": self._cur_lat, "lon": self._cur_lon, "bearing": self._cur_bearing,
      "spdLim": round(self._speed_limit, 1), "hwy": bool(hwy),
      "car_gps": self._car_gps,           # cargps2pnw: Lightning and Tesla HW3
      "gpsSrc": self._gps_src,            # gpssel2pnw: when "car", lat/lon/bearing ARE the car_gps fix
      # VTSC applied cap + state (from the VTSCStatus mem param) — without this channel the 2026-07-06
      # I-84 gas-override cluster couldn't be attributed (VTSC/MTSC vs CES) from the log alone.
      "vtscCap": self._vtsc_cap, "vtscState": self._vtsc_state, **getattr(self, "_vtsc_tele", {}),
        **getattr(self, "_sa_tele", {}),
        **(getattr(self, "_stopgo_tele", None) or {}),
      # vtsctele2pnw: the penalty components VTSC actually applied (Lightning penalty m/s, the road
      # pitch it used, apex turn direction L/R) — 2026-07-12 westbound over-slow forensics needed
      # these and had to infer them.
      "vtscPen": self._vtsc_pen, "vtscPitch": self._vtsc_pitch, "vtscDir": self._vtsc_dir,
      # bsm2pnw: blind-spot booleans (carState.left/rightBlindspot) — liveness evidence for the
      # lane-change BSM gate; expect these to flip as traffic passes on real drives.
      "bsL": self._bs_l, "bsR": self._bs_r,
      # lanecenter2pnw telemetry: lane-centering trim status (from LaneCenterStatus) — display/log
      # only, same as vtscCap/vtscState above. lcGate explains why lcCorr isn't (fully) applied on
      # any given tick ("ok" = acting; see lane_centering.py's _finish_status for the full code list).
      "lcCorr": self._lc_corr, "lcAct": self._lc_act, "lcGate": self._lc_gate, "lcErr": self._lc_err,
      "lcP1": self._lc_p1, "lcP2": self._lc_p2, "lcS1": self._lc_s1, "lcS2": self._lc_s2,
      "lcYStd": self._lc_ystd, "lcW": self._lc_w,
      # lcroc2pnw: cumulative ticks the correction_roc growth cap clipped (diff consecutive records).
      "lcLimN": self._lc_lim_n, "lcSpdA": self._lc_spd_a,
      # steerlimit-log2pnw telemetry: steering-limit status (from SteerLimitStatus) — display/log
      # only, same as lc* above. PURE OBSERVATION: never gates or alters any control value. See
      # docs/STEERING-LIMITS.md for what each field means and how to read them together.
      "slCurvLim": self._sl_curv_lim, "slSafetyLim": self._sl_safe_lim,
      "slAngDes": self._sl_ang_des, "slAngAct": self._sl_ang_act, "slAngErr": self._sl_ang_err,
      "slLatDem": self._sl_lat_dem, "slLatMax": self._sl_lat_max, "slCurvMax": self._sl_curv_max,
      "slSat": self._sl_sat,
      # steertele2pnw: capability-analysis pair — slLatAct disambiguates openpilot-engaged steering
      # from manual maneuvering (angDes/angAct freeze together when False), slAngSat is the un-fused
      # angle-only half of slSat (slCurvLim already isolates the curvature half). See the
      # steer_limit_status comment block in controlsd.py for the exact derivation of each.
      "slLatAct": self._sl_lat_active, "slAngSat": self._sl_ang_sat,
      # fordkappalog2pnw: commanded vs achieved curvature (1/m, Ford wire convention positive=left) —
      # the empirical saturation signal to characterize this truck's real curvature limit. Display/log
      # only, same as sl* above. See docs/STEERING-LIMITS.md "Ford curvature interface" section.
      # curvedbtel2pnw section 3.2: slKActl exactly 0.0 is a DEAD SENSOR, not a straight road (it is
      # 0.0 on 7,218 of 7,221 moving Tesla ticks, and non-zero on 1,097 of 1,136 Lightning ones) ->
      # null. slKCmd/slKErr are deliberately untouched: a commanded exact zero is a genuine command,
      # and slLatAct already distinguishes "lateral was not active".
      "slKCmd": self._sl_k_cmd, "slKActl": _zero_is_null(self._sl_k_actl), "slKErr": self._sl_k_err,
      # coopsteer-shadow2pnw: SHADOW torque-nudge fields (from SteerLimitStatus) -- same fragment the
      # CES-off "steer" breadcrumb carries, so the sign question can be settled on any drive.
      "cpOff": self._cp_off, "cpTgt": self._cp_tgt, "cpCap": self._cp_cap, "cpWhy": self._cp_why,
      "cpTq": self._cp_tq, "cpRate": self._cp_rate, "cpCmd": self._cp_cmd,
      "cpAct": self._cp_act, "cpApp": self._cp_app,
      **(getattr(self, "_long_p_tele", None) or {}),   # wheelnoise2pnw
      **(getattr(self, "_brake_lamp_tele", None) or {}),   # brakelamp2pnw
      # steerpower2pnw: LOGGING ONLY — delivered lateral accel (m/s^2, signed) + 8-pt compass heading,
      # to measure the truck's true hands-off steering capability by direction (see module docstring
      # near _ach_lat/_compass).
      # I4 review fix: null (not "N") when there's no current GPS fix, rather than _compass() reading
      # a no-fix-defaulted 0.0 bearing as true north.
      # curvedbtel2pnw section 3.2: exact 0.0 -> null, same reason as slKActl above (achLat IS
      # slKActl * vEgo^2, so the dead Tesla sensor produced a confident 0.00 m/s^2 lateral accel --
      # the reading that voided the design's own v1 proof of concept).
      "achLat": _zero_is_null(round(ach_lat, 3) if ach_lat is not None else None),
      "heading": _heading_if_fixed(self._cur_bearing, self._cur_lat is not None and self._cur_lon is not None),
      # curvedbtel2pnw sections 3.1/3.3/3.4/3.5/3.6 -- TELEMETRY ONLY, nothing reads these. The
      # per-second curvature PEAK (kPeak/kPoseP, section 3.3) rather than the 1-in-100 sample, the
      # localizer-derived achieved curvature that gives the Tesla one at all (kPose/achLatPose,
      # section 3.1), the map candidate's OWN position (mapLat/mapLon, section 3.4 -- keyed on where
      # the curve is, not where the truck is), the per-second disqualifier roll-up (dq/dqWhy,
      # section 3.5) and driver steering torque (strTq, section 3.6). Keys pinned by CURVE_TELE_KEYS.
      # cand_pt/cand_d (above) name the candidate icbmSrc actually used, so mapLat/mapLon locate the
      # SAME candidate the record names; mapCandD is the distance from this record's fix to it.
      **_curve_tele(self, raw_vego, cand_d, cand_pt),
      # curvedbshadow2pnw -- CURVEDB2PNW.md Phase 2, SHADOW ONLY. What the learned curve database
      # WOULD have commanded at this candidate, whether a row existed for it at all (cdbRow -- the
      # one number section 12 says decides whether Phase 2 is viable), and why it declined when it
      # declined. THE RETURN VALUE IS SPLATTED STRAIGHT INTO THIS RECORD AND BOUND TO NO NAME: that
      # is the read boundary, and tests/test_curvedb_read_boundary.py fails if it is ever loosened.
      # `cand_pt` -- ICBM's OWN latched candidate, the same point mapLat/mapLon reports whenever
      # icbmSrc names a map point -- deliberately, NOT the mapDist fallback _curve_tele also
      # accepts: see curvedb_tele's docstring for the 13x site-rate measurement behind that.
      **curvedb_tele(self, site_pt=cand_pt, now_wall=now_wall, v_ego=raw_vego,
                     v_set=tele.get("vSet")),
      # curvedblive2pnw: the LIVE curve DB's latest ICBM decision (row, curvature, A, v_db, direction, why-not,
      # ICBM's target without the DB and the target applied) + liveness. Keys pinned: ROADDB_TELE_KEYS.
      **_roaddb_tele(self),
      # curveshape2pnw: the measured-shape stage -- mode (shpOn off/shadow/live/err/absent), why, what it WOULD do to
      # ICBM's core (shpBase -> shpT, shpDir), the two curvatures and their mean, the price vs today's, counters.
      # Keys pinned: SHAPE_TELE_KEYS.
      **_shape_tele(self),
      # curvebrain2b2pnw: the Tesla need layer (cbOn = the live mode off/shadow/lower/raise, cbDb = the DB state, cbWhy
      # = why there is / is not a need, cbV/cbD/cbA/cbK/cbRow = the row it priced). Keys pinned: CURVE_BRAIN_TELE_KEYS.
      **_curvebrain_tele(self),
      # icbm2pnw: steering angle + driver-override flag (lateral quality forensics), and the shadow
      # marker — True on the Lightning where the planner path never actuates (ICBM may).
      "strAng": self._str_ang, "strPrs": self._str_prs, "shadow": self._shadow,
      "mdlEndX": round(float(tele.get("mdlEndX") or 0.0), 1),
      # viskvis2pnw: the model's own curvature reading on EVERY tick, not only the ones ICBM acted on.
      # Passed straight through from `tele`, and the two nulls do NOT mean the same thing:
      #   visKMax -- null on a non-Lightning and on a model hiccup; never 0.0 for "no reading".
      #   visKRch -- null on a non-Lightning, but **0.0 on a hiccup** (icbm_vision_curvature and its
      #              own except both return (None, 0.0)). A 0.0 reach is never a real horizon.
      # So the three states are distinguishable: (0.0, >0) straight road, (null, 0.0) hiccup,
      # (null, null) car that never computes it -- and `shadow` in the same record confirms which.
      # An earlier draft of this comment said "never 0.0" of BOTH, which would have had a future
      # analyst read visKRch=0.0 as a real reading (Fable 2026-09-19).
      "visKMax": tele.get("visKMax"), "visKRch": tele.get("visKRch"),
      # ces2core2pnw shadow A/B: CES2 would-be mode/reason, graded stop urgency, cumulative
      # divergence edges vs v1, and whether CES2 was LIVE (deciding) for this record.
      "ces2Mode": tele.get("ces2Mode"), "ces2Reason": tele.get("ces2Reason"),
      "ces2Urg": tele.get("ces2Urgency"), "ces2Div": tele.get("ces2Div"),
      "ces2Live": tele.get("ces2Live"),
      # icbm2pnw closed-loop trace: published curve target (m/s, None = ICBM idle), latched driver
      # ceiling, the truck's reported stock set speed + engagement. icbmT stepping the stockSet down
      # in consecutive ticks = executor taps landing.
      "icbmGpsAge": self._icbm_gps_age,   # gpslag2pnw: > ICBM_GPS_MAX_AGE_S = no map lookups that tick
      "icbmT": self._icbm_last_target, "icbmC": self._icbm_ceiling, "icbmSrc": self._icbm_src,
      # curvelead2pnw: icbmOwnT = ICBM's own curve target, icbmLeadT = the lead-paced cap that replaced it
      # (None = not relaxed), icbmLeadWhy = the gate that decided, icbmLeadS = seconds the lead has been
      # tracked, icbmKVis = the model's tightest curvature; icbmSaneT/icbmSaneWhy and icbmBehind are the
      # TELEMETRY-ONLY map-claim verdicts (B). Listed in CURVELEAD_TELE_KEYS -- pinned by a test.
      **_curvelead_tele(self),
      # icbmcurv2pnw: the map polyline's OWN geometry, beside the mapV/icbmT mapd asserted. NOT a
      # verdict: `icbmKN > 0 and icbmK ~= 0` does NOT mean "no curve" -- a real 90-degree corner
      # drawn with two 350 m legs among dense straight nodes reports exactly that, because only the
      # straight triplets clear the spacing gate (reproduced; pinned by test_icbmcurv.py's
      # test_a_coarse_corner_among_dense_nodes_is_a_MEASURED_ZERO). Read these as evidence, and read
      # docs/pnw/ICBMCURV2PNW.md section 5 before building any gate on them.
      "icbmK": round(float(self._icbm_k), 6), "icbmKD": round(float(self._icbm_k_dist), 0),
      "icbmKV": round(float(self._icbm_k_v), 1), "icbmKN": int(self._icbm_k_n),
      "icbmKAhead": bool(self._icbm_k_ahead),
      # icbmconsist2pnw (telemetry only)
      "icbmKAt": round(float(self._icbm_k_at), 6), "icbmKAtD": round(float(self._icbm_k_at_d), 0),
      "icbmKAtN": int(self._icbm_k_at_n), "icbmKAtGap": round(float(self._icbm_k_at_gap), 0),

      "icbmFlr": round(float(self._icbm_floor_lim), 1), "icbmFlrHit": bool(self._icbm_floor_hit),
      # icbmslow2pnw: the map-rating floor bounding the Lightning curve penalty on a MAP/FAR
      # candidate (m/s; 0.0 = no floor this tick) and whether it actually raised the target.
      # curvefix2pnw Part B: on icbmSrc=vis ticks this is VISION's own 2.5 m/s^2 speed (the vision floor).
      "icbmMapFlr": round(float(getattr(self, "_icbm_map_flr", 0.0) or 0.0), 2),
      "icbmMapFlrHit": bool(getattr(self, "_icbm_map_flr_hit", False)),
      # curvefix2pnw: the turn direction the penalty's left factor used (None = no target this tick) and its source
      # (vis / map / far; unknown = none could be called; err = the lookup raised, logged by icbm_penalise).
      "icbmLeft": getattr(self, "_icbm_left", None),
      "icbmLeftSrc": getattr(self, "_icbm_left_src", None),
      "icbmRCap": round(float(getattr(self, "_icbm_rcap", 0.0) or 0.0), 1),   # icbmrestorecap2pnw: restore cap, 0 = none
      **_rhold_tele(self),   # restorehold2pnw: icbmRHold = "poly"/"vis" while a restore is held, icbmRHoldA = m/s^2
      "icbmPhase": getattr(getattr(self, "_icbm_ep", None), "phase", None),   # icbmrestorecap2pnw: idle/cap/restore
      "icbmZoneWhy": getattr(getattr(self, "_icbm_ep", None), "zone_why", None),      # sazoneset2pnw: prop/limit5/None
      # terwilliger2pnw: "curve" / "afterGas" while restoring (else None); the latest gas-resume outcome
      # ("hold" / "resumed" / "no:<why>", until the next episode latches) -- ces_icbm_gas_resume logs each transition
      "icbmRestoreWhy": getattr(getattr(self, "_icbm_ep", None), "restore_why", None),
      "icbmGas": getattr(getattr(self, "_icbm_ep", None), "gas_res", None),
      "icbmDbRaise": (None if getattr(self, "_icbm_vis_fed", False)   # icbmdbraise2pnw: wait/acted/capped/noLimit/gas
                      else getattr(getattr(self, "_icbm_ep", None), "db_raise", None)),
      "icbmVisRaise": getattr(self, "_icbm_vis_raise", None),   # icbmvisraise2pnw: off/noCap/notMap/lowConf/noReach/kRise/noGain/wait/acted/capped/held
      "icbmVisV": getattr(self, "_icbm_vis_v", None),           # icbmvisraise2pnw: m/s
      "icbmLatchLim": getattr(getattr(self, "_icbm_ep", None), "latch_limit", None),  # sazoneset2pnw: limit at latch
      "icbmDir": self._icbm_dir,   # icbmrestore2pnw: "inc" rows in ces_events = restore taps
      "stockSet": self._stock_set, "stockOn": self._stock_on,
      # icbmmapfirst2pnw: start-gate + map coverage forensics (why vision did NOT initiate; whether
      # mapd was alive — mapReach 0/None with mapPts 0 = the mapd-outage signature).
      "icbmGate": self._icbm_gate, "mapReach": self._icbm_map_reach,
      "icbmStartWhy": getattr(self, "_icbm_start_why", None),   # icbmlatestart2pnw
      # greenlead2pnw: detector state per record ("idle"/"armed"/"fired" — the arming trail) plus
      # a ONE-SHOT event marker ("green"/"lead"/"leadMoving") on the record that follows an actual
      # firing, else None. Replaces the old "greenLight" field, which logged the (always-truthy)
      # state and read as true in 13,427/13,433 records on the 2026-07-13 drive — the arming trail
      # and the event are now separate, meaningful channels.
      "glSt": self._gl.state,
      "glEv": self._gl_ev_pending,
      **_ww_tele(self),   # wheelweight2pnw
    }
    self._gl_ev_pending = None   # consumed by exactly one record (adopt or tick, whichever is next)
    # stophold2pnw (D): mark (never drop) records written before the clock is plausibly synced —
    # the dead-RTC boot wrote a 2025-11-25-stamped record that corrupted the 07-12 gap analysis.
    if clock_bad(now_wall):
      rec["clockBad"] = True
    return rec

  # loopdiag2pnw: the last few synchronous ces_events appends as (end time, seconds), incl. the 20 MB rotation.
  # selfdrived's loop diagnostic asks only when an iteration was slow, "how long did event writes take since t?",
  # to say whether a telemetry write was the stall. Observation only. A bounded deque: no growth, no lock (all
  # writers and the reader are the selfdrived main thread).
  _event_writes = None

  def event_write_timing(self, since: float) -> dict:
    ws = [dt for (t, dt) in (self._event_writes or ()) if t >= since]
    q = self._ev_q
    return {"ces_event_writes": float(len(ws)), "ces_event_write_total": sum(ws), "ces_event_write_max": max(ws, default=0.0),
            "ces_event_drops": float(self._ev_drops), "ces_event_qdepth": float(q.qsize() if q is not None else 0)}

  # cesasyncwrite2pnw: the selfdrived loop NEVER does ces_events file I/O. 2026-10-11: two selfdrivedLagging
  # soft-disables (56 and 64 mph) were each one ~123 ms stall of which 96-99% was the synchronous append
  # below, on a /data that was ~90% full with loggerd writing hard. _append_event now only serialises and
  # put_nowait()s on a bounded queue; ONE daemon thread does the size check, rotation, archive hand-off and
  # the append exactly as before (same files, thresholds, open-per-append, no fsync).
  _ev_q = None                     # queue.Queue of str lines / (shadow, line) curvedb items / _EV_PARK_ROTATE / _EV_STOP, built lazily
  _ev_thread = None
  _ev_drops = 0                    # records dropped because the queue was full (writer stalled / dead)
  _ev_drops_logged = 0             # the drop count at the last (rate-limited) log line
  _ev_drop_log_t = None
  _ev_restarts = 0                 # writer restarts after a death
  _ev_dead_log_t = None

  def _ensure_event_writer(self) -> None:
    """Start the writer on first use; if it died, say so loudly and restart it (bounded). Cheap: one is_alive()."""
    th = self._ev_thread
    if th is not None and th.is_alive():
      return
    now = time.monotonic()
    if th is not None:                                       # it HAD been started, so it died
      if self._ev_restarts >= CES_EVENT_WRITER_MAX_RESTARTS:
        if self._ev_dead_log_t is None or now - self._ev_dead_log_t >= CES_EVENT_DROP_LOG_S:
          self._ev_dead_log_t = now
          cloudlog.error(f"ces_pnw: ces_events writer thread is DEAD and was restarted {self._ev_restarts}x already -- " +
                         "NOT restarting again; every ces_events record is being dropped")
        return
      self._ev_restarts += 1
      cloudlog.error(f"ces_pnw: ces_events writer thread DIED -- restarting it ({self._ev_restarts}/{CES_EVENT_WRITER_MAX_RESTARTS})")
    if self._ev_q is None:
      self._ev_q = queue.Queue(maxsize=CES_EVENT_QUEUE_MAX)
      _EV_CONTROLLERS.add(self)
    th = threading.Thread(target=self._event_writer_main, name="ces_events_writer", daemon=True)
    th.start()                       # may raise (RuntimeError: can't start new thread): _enqueue_event turns that into a counted drop
    self._ev_thread = th

  def _note_drop(self, why: str) -> None:
    """Count a dropped record and log it, rate-limited (never blocks, never raises into the loop)."""
    self._ev_drops += 1
    now = time.monotonic()
    if self._ev_drop_log_t is None or now - self._ev_drop_log_t >= CES_EVENT_DROP_LOG_S:
      cloudlog.error(f"ces_pnw: ces_events record(s) DROPPED ({why}); {self._ev_drops} dropped in total " +
                     f"({self._ev_drops - self._ev_drops_logged} since the last log)")
      self._ev_drop_log_t = now
      self._ev_drops_logged = self._ev_drops

  def _drop(self, item, why: str) -> None:
    """curvedbasync2pnw: a (shadow, line) item is a curvedb observation -- counted and logged on the shadow
    (cdbDrop, names its file), never in ces_events' evDrop."""
    if isinstance(item, tuple):
      item[0].note_queue_drop(why)
    else:
      self._note_drop(why)

  def _enqueue_event(self, item) -> bool:
    """put_nowait; a full queue or any failure of the machinery drops the item, COUNTS it and logs (rate-limited).
    Never blocks and never raises: a raise here would reach the adopt path in the loop and force Chill."""
    try:
      self._ensure_event_writer()
      th = self._ev_thread
      if th is None or not th.is_alive():
        self._drop(item, f"writer thread is DEAD after {self._ev_restarts} restart(s)")
        return False
      self._ev_q.put_nowait(item)
      return True
    except queue.Full:
      self._drop(item, f"queue FULL ({CES_EVENT_QUEUE_MAX}) -- the writer is stalled")
    except Exception as e:
      self._drop(item, f"enqueue raised {type(e).__name__}: {e}")
    return False

  def _event_writer_main(self) -> None:
    q = self._ev_q
    bind = getattr(cloudlog, "bind", None)
    if bind is not None:
      bind(daemon="selfdrived")            # swaglog bind is per-thread: without it this thread's lines are unattributed
    try:
      while True:
        item = q.get()
        try:
          if item is _EV_STOP:
            return
          t0 = time.monotonic()
          if item is _EV_PARK_ROTATE:
            rotate_at_park(CES_EVENT_LOG, CES_EVENT_LOG_GENERATIONS)    # never raises
          elif item is _EV_FSYNC:
            fsync_event_log(CES_EVENT_LOG)                              # never raises
          elif isinstance(item, tuple):               # curvedbasync2pnw: (shadow, line) -> the shadow's own file + cap logic
            item[0].write_line(item[1])               # never raises
          else:
            self._write_event_line(item)
          dt = time.monotonic() - t0
          if dt > CES_EVENT_SLOW_WRITE_S:
            kind = 'park rotate' if item is _EV_PARK_ROTATE else 'fsync' if item is _EV_FSYNC else \
              ('curvedb append' if isinstance(item, tuple) else 'append')
            cloudlog.warning(f"ces_pnw writer: write took {dt * 1000:.0f} ms ({kind}, " +
                             f"{q.qsize()} queued) -- disk stall; this used to stall selfdrived")
        finally:
          q.task_done()
    except BaseException as e:      # the loop detects is_alive() and restarts; this makes the death visible
      cloudlog.exception(f"ces_pnw: ces_events writer thread exiting on {type(e).__name__}")

  def _note_append_fail(self) -> None:
    # ~1-2 writes/s: warn once at 10 consecutive failures, then re-warn every ~600 (~5-10 min) --
    # loud enough to see, throttled enough to never flood swaglog. The write stays best-effort.
    self._append_fail += 1
    if self._append_fail == 10 or self._append_fail % 600 == 0:
      cloudlog.error(f"ces_pnw: ces_events append FAILING ({self._append_fail} consecutive) — telemetry trail is dark ({CES_EVENT_LOG})")

  def _write_event_line(self, line: str) -> None:
    """Writer thread: append one JSON line to the persistent CES_EVENT_LOG (append-only, outside the overlay so it
    survives reboot + swaglog rotation). Best-effort; repeated failure is not SILENT (stophold2pnw C)."""
    try:
      try:
        if os.path.getsize(CES_EVENT_LOG) > CES_EVENT_LOG_MAX_BYTES:
          rotate_event_log(CES_EVENT_LOG, CES_EVENT_LOG_GENERATIONS)
      except OSError:
        pass                                                # no file yet / stat race -> just append
      with open(CES_EVENT_LOG, "a") as f:
        f.write(line)
      self._append_fail = 0
    except Exception:
      self._note_append_fail()

  def _append_event(self, rec: dict) -> bool:
    """selfdrived-loop side: serialise + enqueue only (loopdiag2pnw times this, now ~0). Best-effort; never breaks control.
    True when the line was queued for the writer (chargelog2pnw uses it to queue an fsync only behind a real line)."""
    t0 = time.monotonic()
    try:
      if not self._event_log_ok:
        return False
      try:
        if self._ev_drops:
          rec = dict(rec, evDrop=self._ev_drops)     # cumulative drops so far, visible in the data and not only swaglog
        line = json.dumps(rec) + "\n"
      except Exception:
        self._note_append_fail()
        return False
      return self._enqueue_event(line)
    finally:
      t1 = time.monotonic()
      if self._event_writes is None:
        self._event_writes = collections.deque(maxlen=16)
      self._event_writes.append((t1, t1 - t0))

  def close_events(self, timeout: float = 1.0) -> bool:
    """Process stop (SelfdriveD.run's finally; the manager SIGKILLs ~5 s after SIGINT and atexit does not run in a
    forked child): drain the queue within `timeout`, say how many records were queued / flushed / lost, stop the writer."""
    q = self._ev_q
    if q is None:
      return True
    pending = q.unfinished_tasks
    ok = self.flush_events(timeout)
    lost = q.unfinished_tasks
    cdb_left = 0                                            # curvedbasync2pnw: leftover observations (counted + named via _drop)
    if lost:
      with q.mutex:
        leftover = [it for it in q.queue if isinstance(it, tuple)]
      for it in leftover:
        self._drop(it, "LOST at stop")
      cdb_left = len(leftover)
    lost -= cdb_left
    (cloudlog.info if ok else cloudlog.error)(
      f"ces_pnw: ces_events stop: {pending} item(s) queued, {pending - lost - cdb_left} flushed, {lost} other item(s) LOST " +
      "(ces_events records, or the one write in flight), " +
      f"{cdb_left} curvedb observation(s) LOST, {self._ev_drops} dropped earlier")
    try:
      q.put_nowait(_EV_STOP)
    except queue.Full:
      pass                                                  # writer is stalled; it is a daemon and dies with the process
    if self._ev_thread is not None:
      self._ev_thread.join(timeout)
    return ok

  def flush_events(self, timeout: float = 2.0) -> bool:
    """Best-effort wait for the writer to drain (atexit / tests). False = timed out with records still queued (logged)."""
    q = self._ev_q
    if q is None:
      return True
    deadline = _REAL_MONOTONIC() + timeout
    while q.unfinished_tasks and _REAL_MONOTONIC() < deadline:
      if self._ev_thread is None or not self._ev_thread.is_alive():
        break
      _REAL_SLEEP(0.002)
    if q.unfinished_tasks:
      cloudlog.error(f"ces_pnw: ces_events flush gave up with {q.unfinished_tasks} item(s) unwritten")
      return False
    return True
