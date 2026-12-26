#!/usr/bin/env python3
import json
import os
import random
import requests
import socket
import threading
import time
import traceback
import datetime
import zoneinfo
from collections.abc import Iterator

from cereal import log
import cereal.messaging as messaging
from openpilot.common.api import Api
from openpilot.common.utils import get_upload_stream
from openpilot.common.params import Params
from openpilot.common.realtime import set_core_affinity
from openpilot.system.hardware import PC
from openpilot.system.hardware.hw import Paths
from openpilot.system.loggerd.xattr_cache import getxattr, setxattr
from openpilot.common.swaglog import cloudlog
from openpilot.common.time_helpers import wall_time_valid

NetworkType = log.DeviceState.NetworkType
UPLOAD_ATTR_NAME = 'user.upload'
UPLOAD_ATTR_VALUE = b'1'

# connect2xnor: pass-2 ("firehose") files. These are the LARGE files that stock
# openpilot only uploads when the backend issues an Athena upload request. The
# user's self-hosted backend issues no such request, so we proactively upload
# them ourselves -- but ONLY over real external WiFi (see PASS2_NETWORK_TYPES).
FIREHOSE_FILES = {"rlog", "rlog.zst", "fcamera.hevc", "ecamera.hevc"}
# connect2pnw: the HD-video subset of pass 2, deferrable via the DeferHDVideoUpload toggle (driver
# req 2026-07-06): on a connection that qualifies as unmetered but is actually precious (RV park
# WiFi, borrowed hotspot), keep uploading logs (qlog/rlog/qcam) but HOLD the big video files.
# Deferred = skipped-but-kept: never xattr-marked, so they upload normally once the toggle is off.
HD_VIDEO_FILES = {"fcamera.hevc", "ecamera.hevc", "dcamera.hevc"}
DEFER_HD_PARAM = "DeferHDVideoUpload"

# uploadprio2pnw: pass-2 files that jump the queue ACROSS ALL segments. rlog is ~10% of the pass-2
# bytes (7.4 GB of a 72.7 GB backlog on 2026-08-27) but carries all the analysis value, yet raw
# os.listdir order puts it LAST inside every segment (['fcamera.hevc', 'ecamera.hevc', ..., 'rlog.zst'])
# because every pass-2 name shares the same default sort priority. On a 6 Mbit/s home uplink that put
# the cheapest, most valuable data behind ~27 h of video, fully exposed to the deleter.
PASS2_PRIORITY_FILES = {"rlog", "rlog.zst"}

# uploadprio2pnw: the wide (ecamera) road camera is half the video bytes. Skipping it halves the
# pass-2 backlog. Skipped-not-marked (never xattr-marked), so the files become uploadable again the
# moment the toggle goes back off -- but this is a PERMANENT skip, not a hold like DeferHDVideoUpload:
# the deleter stops protecting those segments while it is on, so under disk pressure some will
# already have been reclaimed by then. See the params_keys.h entry. Default OFF.
WIDE_CAMERA_FILES = {"ecamera.hevc"}
SKIP_WIDE_PARAM = "SkipWideCameraUpload"

# ceslogup2pnw: THE DEVICE'S OWN LOGS, not just the drive files.
#
# The CES event stream is the corpus every tuning decision on this fork is made from, and
# curvedbtel2pnw's Phase-1 gate wants 6-8 weeks of it retained AND REACHABLE. Nothing ever pulled it
# off the device: /data/pnw/ces_archive is WRITE-ONLY. It is budgeted at 2 GB and a generation that
# falls off the old end is simply gone -- prune_ces_archive says so loudly, but saying so does not
# bring the data back. Uploading makes the device's disk a cache instead of the only copy.
#
# CORRECTED 2026-09-19 (parkgate2pnw): this comment used to read "~95 days at the measured 21
# MB/day". Both halves were true and the conclusion was still wrong -- 93.7 % of the archived bytes
# were a PARKED truck (IsOnroad follows ignition, so charging in the driveway logged a breadcrumb a
# second, forever), so 2 GB held about **12.9 DRIVING HOURS**, not 95 days of anything useful. With
# the gear gate the same 2 GB holds **~140-150 driving hours**. Derivation, reproducible:
# docs/pnw/PARKGATE2PNW.md.
#
# These files live OUTSIDE Paths.log_root(), which is deliberate and load-bearing: the deleter only
# ever walks the log root, so it can never reclaim them, and their space stays governed by the
# archive's own budget. Nothing here copies, hardlinks or moves a byte -- the file is uploaded where
# it lies and marked with the same `user.upload` xattr as a drive file.
#
# >>> ALLOWLIST, NEVER A SWEEP. /data/pnw also holds the Waze proxy API KEY at
# location/police_proxy.json. An "upload everything under /data/pnw" rule would have published that
# key to S3 on its first run. So eligibility needs TWO independent gates -- a named directory AND a
# required filename prefix inside it -- both of which a newly-added secret would have to defeat to
# leave the device. Add a source here only after checking what else shares its directory.
#
# (dir, key prefix, required filename prefix)
#
# cesarchive2pnw added two more, each a directory that ONLY its archiver writes to (checked): net_archive
# (location_servicesd.rotate_net_log: hardlinked rotated generations) and curvedb_archive
# (the curve-DB shadow: per-boot copies of the observation corpus; its temp file is dot-prefixed, so it
# fails the name gate while half-written). Neither is under /data/pnw/location. Tuple order is the
# listing order.
PNW_LOG_SOURCES: tuple[tuple[str, str, str], ...] = (
  ("/data/pnw/ces_archive", "pnwlogs", "ces_events.jsonl."),
  ("/data/pnw/curvedb_archive", "pnwlogs", "curvedb_obs.jsonl."),
  ("/data/pnw/net_archive", "pnwlogs", "net_events.jsonl."),
)
# The archive names each generation by its own mtime (ces_events.jsonl.20260916T191100Z, with a .N
# suffix while a same-second file is still present, and a random `.b<hex>` token when the clock is
# untrusted -- time_helpers.wall_time_valid), so these keys do not collide in S3.
#
# That last clause is load-bearing and was NOT true at first (Fable 2026-09-16). The gateway presigns
# a plain put_object with no IfNoneMatch, so it returns no 412 and a repeated key silently
# OVERWRITES. The device-side `.N` loop only disambiguates while the earlier file still exists, and
# the dead RTC made 1970-stamped generations -- which prune_ces_archive, sorting by mtime, always
# evicts first, freeing the name. Worse than the overwrite: xattr_cache memoises "uploaded" against
# the PATH, so inside one uploader process a reused name inherits the previous file's b'1' and is
# never sent at all. Fixed in archive_rotated_generation, not here, because that is where the name
# is chosen; see the clock_bad branch there.
#
# Uploaded as .zst: do_upload compresses on the fly whenever the KEY ends in .zst and the file does
# not, and this is plain JSONL -- ~10x off a 20 MB generation, which is the difference between a
# tolerable and an intolerable amount of traffic on the hotspot.
PNW_LOG_SUFFIX = ".zst"
# How next_file_to_upload recognises one of ours in the merged listing. Derived from the table above
# so a new source cannot be added to one and forgotten in the other (which would list a file forever
# and never choose it -- a silent no-op, the exact failure mode Rule 2 is about).
PNW_LOG_PREFIXES: tuple[str, ...] = tuple(f"{prefix}/" for _, prefix, _ in PNW_LOG_SOURCES)

# cesarchive2pnw (owner, 2026-09-23): THE ONE METERED EXCEPTION. On a metered link (effective_metered)
# no drive file moves -- qlog, qcamera, rlog and video stay blocked exactly as before (the 2026-09-10
# incident sent 2.6 GB of video over a metered Starlink). Only these small device logs may go, and only
# until the bytes SENT while metered reach this cap per PACIFIC day. Bytes = what goes on the wire
# (the .zst size for a file compressed in flight). Unmetered traffic is neither counted nor limited.
PNW_LOG_METERED_DAILY_BYTES = 50 * 1024 * 1024
# The shared counter, persisted so a reboot cannot reset it to 0 mid-day: {"date": PT date, "bytes": n}.
# Written atomically (tmp + os.replace) and BEFORE each upload (reserve), refunded after a failure, so
# no byte is ever sent that the file does not already account for. Unreadable/corrupt -> the day is
# treated as EXHAUSTED (fail closed) and the file is rewritten that way, so it self-heals next day.
METERED_BUDGET_PATH = "/data/pnw/metered_budget.json"
# Without a trustworthy clock there is no "today", so no budget: metered uploads stop. "Trustworthy" is
# time_helpers.wall_time_valid, shared with ces_pnw (clockvalid2pnw). It was a 2020 epoch, but the 3X's
# dead RTC makes an unsynced boot read systemd's build date (2026-07-28), which passed it: a pre-sync
# metered upload would have been counted against that fake, fresh day -- up to one extra 50 MB per boot.
# Priority when the budget is short: each tier drains (oldest first) before the next is considered.
# "boot/" is the log root's boot directory -- the ONLY log-root files exempted on metered.
METERED_ORDER: tuple[str, ...] = ("ces_events.jsonl.", "curvedb_obs.jsonl.", "boot/", "net_events.jsonl.")


# rule2fixes2pnw: uploadable_firehose_files logs a failing SkipWideCameraUpload read at most once per this many
# seconds (first failure at once), each line carrying the failures since the previous one.
FIREHOSE_ERR_LOG_S = 60.0
_firehose_err_t: float | None = None
_firehose_err_n = 0


def uploadable_firehose_files(params=None) -> set[str]:
  """uploadprio2pnw: the pass-2 files the uploader is EVER going to send, given the permanent-skip
  toggles. The DELETER uses this for its keep-un-uploaded-last ordering: a file that will never be
  sent must not count as "still un-uploaded", or every segment stays pinned as un-uploaded forever
  and the ordering silently degenerates to plain oldest-first.

  DELIBERATELY does NOT consider DeferHDVideoUpload. Defer is a TEMPORARY hold ("skipped-but-KEPT",
  see HD_VIDEO_FILES above): the whole point is to upload that video later at home, so its segments
  MUST keep sorting last and must keep triggering the loud "deleting UN-UPLOADED segment" error if
  space ever forces their destruction. Subtracting it here would quietly turn "hold the video" into
  "discard the video under disk pressure" — on a device that sits at the deleter threshold today.
  When defer pins every segment, oldest-first-plus-a-loud-error IS the correct last resort.

  Best-effort — any param failure falls back to the full set (the pre-existing behaviour)."""
  global _firehose_err_t, _firehose_err_n
  try:
    p = params if params is not None else Params()
    if p.get_bool(SKIP_WIDE_PARAM):
      return FIREHOSE_FILES - WIDE_CAMERA_FILES
  except Exception as e:
    # rule2fixes2pnw (Rule 2): was `except Exception: pass`. FALLBACK KEPT, AND IT IS THE SAFE ONE: the FULL set,
    # i.e. SkipWideCameraUpload treated as OFF. Then ecamera still counts as "not yet uploaded", so the deleter
    # keeps such segments LONGER (worst case: the ordering flattens toward oldest-first) -- whereas the reduced
    # set would treat ecamera as never-to-be-sent and let it go first. Failing toward the full set can never make
    # the deleter drop an un-uploaded file earlier than it would with the toggle read correctly.
    # Caught broadly, not just UnknownKeyName/OSError: the deleter calls this with no guard of its own, and an
    # escaping exception would end the deleter thread (disk fills, loggerd stops). Logged with the type instead.
    # The deleter calls this once per sweep, every 0.1 s while out of space -> throttled with a count.
    _firehose_err_n += 1
    now = time.monotonic()
    if _firehose_err_t is None or now - _firehose_err_t >= FIREHOSE_ERR_LOG_S:
      cloudlog.exception(f"uploader: {SKIP_WIDE_PARAM} unreadable ({type(e).__name__}) -- deleter treats the skip as " +
                         f"OFF (full firehose set) ({_firehose_err_n} failure(s) since the last log)")
      _firehose_err_t = now
      _firehose_err_n = 0
  return FIREHOSE_FILES

# connect2xnor: only real external WiFi clients qualify for pass-2. The comma's
# own hotspot is never-default, so NM's PrimaryConnection stays LTE while
# hotspotting -> networkType reports `cell`, never `wifi`. So wifi cleanly means
# "not hotspot, not LTE". This is THE gate for proactive large-file uploads.
PASS2_NETWORK_TYPES = {int(NetworkType.wifi)}

# connect2xnor: param the UI reads to light the "Firehose Mode" indicator. Set
# only while a pass-2 (video/rlog) transfer is actually in flight.
FIREHOSE_ACTIVE_PARAM = "FirehoseActive"

# connect2pnw: Mbps of the in-flight pass-2 transfer, published once per completed HD file (~1/min)
# so the sidebar can show "CONNECT <n> Mbps" instead of a static "UPLOADING". One param write per
# file = negligible overhead (the speed is already computed for the upload_success log event).
FIREHOSE_SPEED_PARAM = "FirehoseSpeed"

# cesarchive2pnw: the connect2pnw HD-interleave (PASS2_INTERLEAVE: one pass-2 file after every 4 pass-1
# successes) is GONE, by owner decision 2026-09-23 -- every log now fully precedes any video. Pass 2
# runs only when pass 1 has nothing eligible left; see next_file_to_upload for the tiers.

# uploadretry2pnw: GENTLE retry cooldown. On a hard failure a file is NOT marked done (no silent data
# loss) but goes on this long per-file cooldown so it isn't re-picked every loop — no chatter, no
# livelock, no metered re-burn. 15 min is deliberately gentle; retries are effectively forever (the
# entry clears when the cooldown lapses) but spaced far apart.
RETRY_COOLDOWN_S = 900.0

# upload412ui2pnw: telling a benign dedupe 412 apart from a systemic outbreak (finding F1).
#
# A lone 412 is usually dedupe: the gateway already has this exact file from an earlier attempt whose
# 2xx we lost. That is NOT rare here -- this fork's only-2xx-marks-uploaded rule (uploadretry2pnw)
# means a dedupe'd file is a PERMANENT ORPHAN: it re-412s every RETRY_COOLDOWN_S forever (the deleter
# preserves un-uploaded files). A naive "N 412s in a row" counter false-alarms on that single orphan
# every night it sits parked with an otherwise-drained queue. A batch of several DISTINCT dedupe files
# (e.g. a connection drop right after the gateway accepted 3+ files but their 2xx ACKs were lost) makes
# it worse: those 412 sequentially with no shared cooldown, so a plain count crosses any small threshold
# in seconds. Neither case is the footgun -- both are files the gateway has legitimately already seen.
#
# The real outbreak signature (API_HOST reverted to the wrong backend, so EVERY upload_url GET 412s
# forever) is different: it declines files the gateway has *never* seen, including ones recorded AFTER
# the trouble started. Dedupe is impossible for those -- the gateway cannot already have a file that
# didn't exist yet when the streak of 412s began. So: remember when the current 412 streak started
# (first 412 since the last successful upload, any file/pass); if a LATER 412 in that same streak
# lands on a file recorded AFTER the streak's start, that file could not possibly be legitimate dedupe
# -- surface it. Both false-alarm cases above involve only files that predate the streak (they were
# recorded, and first attempted, before any 412 happened), so they never trigger no matter how many of
# them there are or how long the orphan keeps re-412ing.
#
# Clock-jump immunity: the streak start is stamped with time.monotonic() (a free-running counter, never
# adjusted by NTP/timezone), NOT a wall-clock reading. This fleet has cars with a dead RTC, so the wall
# clock can be badly wrong right after boot until NTP catches up (and the timezoned daemon shifts local
# time as the car crosses zones while driving) -- if we compared a wall-clock stamp taken at streak-start
# against a file mtime, an NTP jump or zone shift BETWEEN the stamp and the comparison would corrupt the
# comparison in either direction (false alarm on a jump-forward, masked real outbreak on a jump-back). We
# only ever store the monotonic instant; at comparison time we rebase it into the CURRENT wall-clock frame
# (see the rebase below), so both sides of every comparison are always evaluated in the same, current,
# correctly-set clock frame -- immune to whatever the clock was doing in between.
#
# Tradeoff (intentional): if nothing new is being recorded (parked, no drive), an outbreak can only
# ever re-412 pre-existing files, so it stays silent until a drive starts recording fresh files again.
# That's fine -- UP ERR only renders on the ONROAD CES overlay, so the only moment the alarm is useful
# to the driver is while driving, which is exactly when a fresh file will appear within seconds.
#
# Residual edge case (accepted, vanishingly unlikely): a file recorded MID-streak whose PUT actually
# succeeds but whose 2xx response is lost (so it's retried and 412s as "already there") is genuinely a
# fresh dedupe file and WOULD read as fresh here, since freshness alone can't tell it apart from an
# outbreak file. This needs an already-open streak (so streak_start predates the file) PLUS every
# response for that file lost while the PUT itself keeps succeeding -- and any adjacent 2xx anywhere
# resets the whole streak, closing the window. Not worth added complexity to rule out; noted here so
# the next reader doesn't have to rediscover it.

# connect2pnw device-locator (2026-07-08): the device roams WiFi segments and its LAN IP keeps
# changing, defeating SSH. AWS only ever sees the public NAT address, so the uploader self-reports
# its LAN IP as a `local_ip` query param on every upload_url request; the comma-uploader-api Lambda
# prints it as a CLIENT_IP line in CloudWatch. Look the device up any time with:
#   aws --profile dipeit logs filter-log-events --region us-west-2 \
#     --log-group-name /aws/lambda/comma-uploader-api --filter-pattern CLIENT_IP \
#     --start-time $(( ($(date +%s) - 3600) * 1000 )) --query 'events[-1].message' --output text


def _get_local_ip() -> str:
  # primary-route LAN address; the UDP connect only selects a route, no packet is sent.
  # Uncached on purpose: it must track WiFi roams, and the syscall cost is negligible per upload.
  try:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
      s.connect(("8.8.8.8", 80))
      return s.getsockname()[0]
    finally:
      s.close()
  except OSError:
    return ""

MAX_UPLOAD_SIZES = {
  "qlog": 25*1e6,  # can't be too restrictive here since we use qlogs to find
                   # bugs, including ones that can cause massive log sizes
  "qcam": 5*1e6,
}


def effective_metered(network_type: int, metered: bool, at_home: bool) -> bool:
  """Does this connection cost us money for DRIVE-FILE traffic? The single notion of cost this
  module decides with -- uploadgate3pnw (2026-09-10).

  NM's `metered` bit is about the LINK. This is about the POLICY: the driver's spec says a
  configured, GPS-gated priority network is his to use ("nothing should be blocked when on a wifi
  that is (1) either GPS preferred location or (2) unmetered"). So on such a network a link NM
  reports as metered is NOT expensive for our purposes, and everything downstream must agree on that --
  the pass-1 gate AND the per-file throttle inside list_upload_files, which on a `metered` listing
  silently drops qcamera.ts and any boot/crash log younger than 12 h.

  netrank2pnw NARROWED WHAT COUNTS AS "SUCH A NETWORK" -- this function did not change, `at_home` did.
  OnPriorityNetwork is set by network_arbiterd.on_priority_network: a configured entry whose saved NM
  profile is NOT EXPLICITLY `connection.metered = yes`. An earlier version of this docstring said a
  priority network qualifies "metered or not"; that is no longer true. The relaxation above now covers
  a configured network NM merely GUESSES is metered (the device-level `guess-yes` that deviceState's
  networkMetered reports for a profile nobody marked), and never one the driver explicitly marked
  metered: that is his statement that the link costs money, and list membership does not override it --
  the 2026-09-10 incident was 2,642 MB over a metered Starlink that was a configured entry at the time.

  That silent drop is why this is a named function and not an expression in the gate (Fable review
  2026-09-10). The first cut passed the RAW metered bit to step() while the gate used the relaxed
  one, so on a metered priority network pass 2 shipped 75 MB of video while pass 1 quietly withheld
  the 1 MB qcam -- no log line, sidebar still green because qlogs moved. That is precisely the
  "feature that quietly does nothing" Rule 2 bans, and it is the same two-specs-coexisting defect
  this commit exists to remove, one layer down.

  THE at_home QUALIFIER REQUIRES WIFI, exactly as it does in pass2_allowed. `at_home`
  (OnPriorityNetwork) means "the WLAN interface is ASSOCIATED with a configured priority SSID" -- not
  that the SSID is carrying our traffic. NM demotes a WiFi that fails its connectivity check
  (obstructed Starlink, unaccepted captive portal, dead router) and makes the modem primary while the
  wlan stays associated, so deviceState reports networkType=cell with OnPriorityNetwork still 1.
  Probed on the 3X 2026-09-10: the LTE device reports GENERAL.METERED "yes (guessed)". Without the
  WiFi requirement that state would upload drive files over the modem -- the most expensive link the
  device has, and the one the cost ladder in system/networkd exists to stay off. The arbiter's
  change-only write is also only as fresh as its 20 s poll, and it is `always_run` WITHOUT
  restart_if_crash, so a dead arbiter freezes OnPriorityNetwork at its last value until a manager
  restart; the WiFi requirement bounds what a frozen True can authorise.
  """
  return metered and not (at_home and network_type in PASS2_NETWORK_TYPES)


def pass1_allowed(network_type: int, metered: bool, at_home: bool) -> bool:
  # uploadgate2pnw (driver spec 2026-07-13): METERED -> no drive-FILE uploads at all, not even the
  # small pass-1 files (stock uploads them throttled on metered; the driver wants zero metered file
  # traffic). Unmetered (WiFi or LTE) -> pass 1 (qlog/qcam) flows. Location services are NOT gated by
  # this (driver qualification): the CloudWatch device locator gets its own tiny heartbeat below
  # (LOCATOR_PING_S) that runs on ANY connection, so the device stays findable on metered too.
  #
  # uploadgate3pnw (2026-09-10) -- the "metered -> nothing" rule above is now qualified by at_home,
  # because the two gates disagreed and the disagreement ran the expensive way round. MEASURED ON THE
  # TRUCK: on SSID "KarlMoik" (a mobile Starlink link, NM connection.metered = yes, and at the time
  # also a configured priority network so OnPriorityNetwork = 1):
  #     pass1_allowed(metered=True)                  -> False   1 MB qlogs BLOCKED
  #     pass2_allowed(metered=True, at_home=True)    -> True    75 MB HD video ALLOWED
  # 2,642 MB had gone out over that metered link since boot. The device was refusing to send the
  # small files while sending the large ones over the same connection, which is indefensible under
  # any reading of either spec.
  #
  # The cause was two specs coexisting: pass 2 was updated on 2026-09-05 to "nothing should be
  # blocked when on a wifi that is (1) either GPS preferred location or (2) unmetered", and pass 1
  # was left on the older 2026-07-13 rule. Both now decide from effective_metered(), so they cannot
  # drift apart again: if being on a priority network justifies a 75 MB video burst, it certainly
  # justifies a 1 MB qlog.
  #
  # Note what this does NOT do: it does not open metered NON-priority networks. On the driver's
  # Starlink (now removed from the priority list, since priority networks are meant to be stationary)
  # at_home is False and metered is True, so BOTH passes stay blocked -- that link being the
  # expensive one the cost ladder in system/networkd exists to rank below real WiFi.
  return not effective_metered(network_type, metered, at_home)


# uploadgate2pnw: device-locator heartbeat period. On a connection where file uploads are blocked
# (metered) no upload_url requests happen, which used to silence the CloudWatch CLIENT_IP locator.
# This standalone ping (~1 KB request, no file transferred) keeps the locator alive everywhere.
LOCATOR_PING_S = 300.0


def pass2_allowed(network_type: int, metered: bool, at_home: bool, onroad: bool, parked: bool,
                  defer_hd: bool = False) -> bool:
  # uploadgate2pnw (driver spec 2026-07-13, replacing the firehose2pnw gate that caused the commIssue
  # cascade): the FIRST check is the priority (GPS-gated home) WiFi. Pass 2 (rlog + HD video, 75 MB
  # bursts) runs ONLY when connected to one of the driver's priority networks — NEVER anywhere else,
  # no matter how unmetered the connection is. Rationale: an on-the-road hotspot may report unmetered,
  # but background 75 MB uploads saturate it and break the driver's own connectivity.
  #   at_home  = OnPriorityNetwork param (network_arbiterd, change-only write on SSID match)
  #   parked   = GearPark param (card, change-only write on gear transitions) — no msgq subscription
  #              in this process (lesson 2026-07-13: uploader carState subs caused the cascade).
  # The onroad block stays for the driving case; Park (or offroad) opens it so an EV charging at home
  # (ignition line on -> onroad True) still uploads. Metered blocks everything, everywhere.
  #
  # uploadgate2pnw2 (2026-08-21): the onroad block is RELAXED when defer_hd is set. The gate's stated
  # rationale is the 75 MB video burst; with DeferHDVideoUpload the pass-2 queue is rlog-only (~10-13 MB),
  # which is a different animal. Measured on the 3X during a live drive: 8-10 rlog uploads/min sustained
  # produced ZERO selfdrivedLagging events over 23 min, while a lag spike in the same session traced to
  # an unrelated CPU hog and coincided with the LOWEST upload rate (1-3/min). Video is still never
  # uploaded while driving — defer_hd is exactly the condition that holds it back (see HD_VIDEO_FILES in
  # list_upload_files), so this cannot re-open the case the gate was written for.
  # uploadanywifi2pnw (driver spec 2026-09-05, SUPERSEDES the onroad/parked condition above):
  # "nothing should be blocked when on a wifi that is (1) either GPS preferred location or (2) on
  # unmetered wifi -- car running or not should not play a role."
  #
  # So the gate is now exactly two independent qualifiers, and `onroad`/`parked` are no longer
  # consulted at all (the parameters are kept so no call site changes -- see the note below):
  #   (1) at_home       -- connected to a GPS-gated priority network the driver configured, OR
  #   (2) not metered   -- any WiFi the OS reports as unmetered.
  # WiFi itself is still required: both of the driver's qualifiers are phrased "on a wifi", and
  # PASS2_NETWORK_TYPES is what enforces that. A METERED, non-priority network is still blocked --
  # that is the one case neither qualifier covers, and it is the on-the-road-hotspot case the
  # original gate was written to protect.
  #
  # ACCEPTED RISK, recorded deliberately: the onroad block came from the 2026-07-13 commIssue
  # cascade, where pass-2 traffic while driving broke inter-process comms. The 2026-08-21 relaxation
  # that preceded this one was measured ONLY for the rlog-only queue (~10-13 MB/file, defer_hd set):
  # 8-10 uploads/min for 23 min with ZERO selfdrivedLagging. Full HD video while driving (75 MB
  # bursts) has NEVER been measured, and this change permits exactly that whenever DeferHDVideoUpload
  # is off. If commIssue / selfdrivedLagging returns, THIS is the first change to revert. The cheap
  # mitigation, if that happens, is to turn DeferHDVideoUpload ON rather than restoring the gate:
  # that keeps the driving queue rlog-only (the measured-safe shape) while still uploading video at
  # home. Driver was told this before the change was made and asked for it anyway.
  if network_type not in PASS2_NETWORK_TYPES:
    return False
  if metered and not at_home:
    return False
  return True

allow_sleep = bool(int(os.getenv("UPLOADER_SLEEP", "1")))
force_wifi = os.getenv("FORCEWIFI") is not None
fake_upload = os.getenv("FAKEUPLOAD") is not None


class FakeRequest:
  def __init__(self):
    self.headers = {"Content-Length": "0"}


class FakeResponse:
  def __init__(self):
    self.status_code = 200
    self.request = FakeRequest()


def get_directory_sort(d: str) -> list[str]:
  # ensure old format is sorted sooner
  o = ["0", ] if d.startswith("2024-") else ["1", ]
  return o + [s.rjust(10, '0') for s in d.rsplit('--', 1)]

def listdir_by_creation(d: str) -> list[str]:
  if not os.path.isdir(d):
    return []

  try:
    paths = [f for f in os.listdir(d) if os.path.isdir(os.path.join(d, f))]
    paths = sorted(paths, key=get_directory_sort)
    return paths
  except OSError:
    cloudlog.exception("listdir_by_creation failed")
    return []

def clear_locks(root: str) -> None:
  for logdir in os.listdir(root):
    path = os.path.join(root, logdir)
    try:
      for fname in os.listdir(path):
        if fname.endswith(".lock"):
          os.unlink(os.path.join(path, fname))
    except OSError:
      cloudlog.exception("clear_locks failed")


CLOCK_ERR = "CLOCK"          # uploadauth2pnw: LastUploadError shown (UP ERR CLOCK) when the clock stays invalid
CLOCK_ERR_AFTER_S = 600.0


class Uploader:
  def __init__(self, dongle_id: str, root: str):
    self.dongle_id = dongle_id
    self.api = Api(dongle_id)
    self.root = root

    self.params = Params()

    # stats for last successfully uploaded file
    self.last_filename = ""
    self.last_upload_mbps = 0.0   # connect2pnw: speed of the last measured upload (Mbps), for the UI indicator

    self.immediate_folders = ["crash/", "boot/"]
    self.immediate_priority = {"qlog": 0, "qlog.zst": 0, "qcamera.ts": 1}
    self._defer_hd = False   # DeferHDVideoUpload snapshot, refreshed per pass-2 selection
    self._skip_wide = False  # uploadprio2pnw: SkipWideCameraUpload snapshot, refreshed per listing
    self._retry_after: dict[str, float] = {}   # uploadretry2pnw: fn -> monotonic time it may retry
    self._upload_err_desc: str | None = None   # uploadretry2pnw: last LastUploadError we wrote (change-only)
    # upload412ui2pnw: MONOTONIC instant the current run of 412s with no success in between started;
    # None means no streak in progress. Reset to None on the next 2xx. Deliberately time.monotonic(),
    # not a wall-clock reading -- see the clock-jump-immunity paragraph in the "telling a benign dedupe
    # 412 apart from a systemic outbreak" comment above RETRY_COOLDOWN_S for why and how it's rebased
    # into the current wall-clock frame at comparison time.
    self._412_streak_start: float | None = None
    self._pnw_log_state: dict = {}   # ceslogup2pnw: change-only state for _pnw_log_note, per channel
    self._metered_full_day: str | None = None   # cesarchive2pnw: PT date the metered budget ran out
    self._clock_wait_logged = False   # uploadauth2pnw: 'waiting for a valid clock' logged once per wait
    self._clock_wait_start: float | None = None   # monotonic start of the current invalid-clock wait
    # clear any stale hard-error tag from a previous process run so the CES overlay never shows a ghost
    try:
      self.params.remove("LastUploadError")
    except Exception:
      cloudlog.exception("failed to clear stale upload error")

    # connect2xnor: clear the firehose indicator on startup so a stale param
    # from a crash doesn't leave the UI showing "uploading" forever.
    self._set_firehose_active(False)
    # connect2pnw phase indicator: same startup clear for the pass-1 flag (sidebar GREEN)
    self._pass1_active = None
    self.set_pass1_active(False)

  def set_pass1_active(self, active: bool) -> None:
    # connect2pnw (driver req 2026-07-09): sidebar upload-phase colors — GREEN while pass-1 (qlog/qcam)
    # uploads make progress, BLUE while a pass-2 HD transfer is in flight (FirehoseActive). Write only
    # on CHANGE (the main loop iterates fast; a per-iteration param write would be needless churn).
    if active == self._pass1_active:
      return
    self._pass1_active = active
    try:
      self.params.put_bool_nonblocking("Pass1UploadActive", active)
    except Exception:
      cloudlog.exception("failed to set pass1 active param")

  def _set_firehose_active(self, active: bool) -> None:
    # connect2xnor: drives the repurposed "Firehose Mode" UI indicator. ON only
    # while a pass-2 transfer is actually in flight.
    try:
      self.params.put_bool(FIREHOSE_ACTIVE_PARAM, active)
    except Exception:
      cloudlog.exception("failed to set firehose active param")

  def _set_firehose_speed(self, mbps: float) -> None:
    # connect2pnw: publish the just-finished pass-2 file's speed (Mbps) so the sidebar can show
    # "CONNECT <n> Mbps". Written once per completed HD file (~1/min) -- negligible overhead.
    try:
      self.params.put(FIREHOSE_SPEED_PARAM, round(mbps))
    except Exception:
      cloudlog.exception("failed to set firehose speed param")

  def _record_upload_error(self, code: int | None, last_exc) -> None:
    # uploadretry2pnw: surface a compact last-error for the CES overlay, CHANGE-ONLY (write only when
    # the description differs from what's shown) so a bad-network drive can't spam param writes — that
    # per-failure churn was part of the 2026-07-13 chattiness. No count (a count would change every
    # failure and defeat change-only).
    #
    # actionable-only (driver 2026-07-14): ONLY show an error the driver could actually act on — an HTTP
    # status FROM the server (e.g. 412 = the silent-data-loss footgun, 40x = auth). A code of None means
    # the request never reached the server (connection reset / timeout / DNS) — a transient network drop,
    # nothing to do about it while on the road — so it is NOT surfaced. The file is still preserved and
    # gently retried; a genuine server-side problem still shows. This kills the "UP ERR Connection error"
    # that lingered on flaky links with no actionable cause.
    #
    # upload412ui2pnw: 412 reaches this function too now (finding F1 — it used to take the
    # upload_ignored branch and never call here at all, so a systemic 412 outbreak never surfaced).
    # The dedupe-vs-outbreak judgment call is made by the CALLER (the streak/ctime discriminator in
    # upload(), see the comment above RETRY_COOLDOWN_S), not here — this function just records
    # whatever code it's handed, same as any other hard failure.
    try:
      if code is None:
        return                                 # transient network failure -> no actionable UP ERR
      desc = f"HTTP {code}"
      if desc != self._upload_err_desc:
        self._upload_err_desc = desc
        self.params.put("LastUploadError", desc)
    except Exception:
      cloudlog.exception("failed to record upload error")

  def _clear_upload_error(self) -> None:
    # uploadretry2pnw: a real 2xx clears the tag — change-only (only touch the param when one is shown).
    try:
      if self._upload_err_desc is not None:
        self._upload_err_desc = None
        self.params.remove("LastUploadError")
    except Exception:
      cloudlog.exception("failed to clear upload error")

  def clock_valid(self) -> bool:
    # uploadauth2pnw (finding F2): the 3X's RTC is dead, so before NTP/GPS the clock sits at the systemd
    # build date and every device token is already expired -- the signature-checking gateway would 401
    # each request. Hold ALL uploader traffic (and the locator ping) until the clock is real; say so once
    # per wait, not per loop.
    if wall_time_valid(time.time()):  # noqa: TID251 -- wall clock by definition (token expiry)
      self._clock_wait_logged = False
      self._clock_wait_start = None
      if self._upload_err_desc == CLOCK_ERR:
        self._clear_upload_error()
      return True
    now = time.monotonic()
    if self._clock_wait_start is None:
      self._clock_wait_start = now
    elif now - self._clock_wait_start >= CLOCK_ERR_AFTER_S and self._upload_err_desc != CLOCK_ERR:
      # Rule 2: a stuck clock must not look like an idle uploader. Change-only; cleared when the clock is valid.
      try:
        self._upload_err_desc = CLOCK_ERR
        self.params.put("LastUploadError", CLOCK_ERR)
      except Exception:
        cloudlog.exception("failed to record clock error")
    if not self._clock_wait_logged:
      self._clock_wait_logged = True
      cloudlog.warning("uploader: waiting for a valid clock (tokens would be expired) -- no uploads or locator ping yet")
    return False

  def _pnw_log_note(self, state: str, **kw) -> None:
    """ceslogup2pnw (Rule 2): change-only note about the pnw-log source. The listing runs many times a
    minute, so an unconditional log would be noise -- but a source that has become unreadable must not
    read the same as a source with nothing in it, which is exactly the "0 of 2,612 files uploaded"
    class of false conclusion this project has been bitten by. Errors go to cloudlog.error, the
    healthy summary to cloudlog.event, and both carry what was SCANNED."""
    # cesarchive2pnw: change-only PER CHANNEL (the source dir, or "metered"). With one state for
    # everything, three sources' "scanned" summaries alternate the key and log on every listing.
    chan = str(kw.get("src", "metered" if state.startswith("metered") else ""))
    key = (state, tuple(sorted((k, str(v)) for k, v in kw.items())))
    if self._pnw_log_state.get(chan) == key:
      return
    self._pnw_log_state[chan] = key
    try:
      if state in ("metered_corrupt", "metered_write_failed", "metered_no_tz"):
        cloudlog.error(f"cesarchive2pnw: metered telemetry budget {state} {kw} -- metered uploads are " +
                       "BLOCKED for today (fail closed)")
      elif state == "error":
        cloudlog.error(f"ceslogup2pnw: pnw log source UNREADABLE {kw} -- these logs are NOT reaching S3 and " +
                       "the on-device archive is now the only copy; it evicts oldest-first at its budget")
      else:
        cloudlog.event("pnw_log_upload", state=state, **kw)
    except Exception:
      pass   # logging must never be the thing that breaks the uploader

  def _list_pnw_log_files(self, metered: bool) -> Iterator[tuple[str, str, str]]:
    """ceslogup2pnw: the device's own logs, in the same (name, key, fn) shape as a drive file so they
    ride the whole existing pipeline -- xattr marking, retry cooldown, 412 handling, the lot.

    Deliberately NOT a sweep of /data/pnw; see PNW_LOG_SOURCES for why that would have published the
    Waze API key. Yields nothing on a metered link: these are never worth money."""
    if metered:
      return        # the metered exception is a separate, budgeted listing: _list_metered_files
    for src, prefix, want in PNW_LOG_SOURCES:
      yield from self._iter_pnw_source(src, prefix, want)

  def _iter_pnw_source(self, src: str, prefix: str, want: str) -> Iterator[tuple[str, str, str]]:
    """One PNW_LOG_SOURCES entry, oldest first (names are mtime stamps). All three gates live here."""
    now = time.monotonic()
    try:
      names = sorted(os.listdir(src))
    except FileNotFoundError:
      # Nothing has rotated into it yet. Normal on a fresh device and on any device that has not
      # yet filled 8 generations -- NOT an error, and explicitly not logged as one.
      self._pnw_log_note("absent", src=src)
      return
    except OSError as e:
      self._pnw_log_note("error", src=src, err=type(e).__name__)
      return
    eligible = done = notfile = 0
    for name in names:
      if not name.startswith(want):
        continue          # second gate: a file that is not a rotated generation never leaves
      fn = os.path.join(src, name)
      # THIRD gate, and the one that makes the second a real gate rather than a name check (Fable
      # 2026-09-16): `startswith` matches a NAME, and a name is not a file. A symlink
      # `ces_events.jsonl.link -> /data/pnw/location/police_proxy.json` dropped in this directory
      # passes the prefix test, and open() follows it -- the Waze API key uploads to S3 under a
      # pnwlogs/ key. Planting it needs write access here, which already implies read access to the
      # secret, so this is defense-in-depth rather than a live hole; it costs two lines, and the
      # commit that added the allowlist SELLS two independent gates, so the second one has to be
      # real. islink() is checked separately from isfile() because isfile() FOLLOWS the link and
      # would say True for exactly the case being excluded.
      # Same check fixes a non-security bug: a DIRECTORY named `ces_events.jsonl.somedir` was
      # yielded, getsize() returned 4096, and open() raised IsADirectoryError -> upload_failed ->
      # a 15-minute retry cooldown, re-entered forever with no error code and so no UP ERR.
      if os.path.islink(fn) or not os.path.isfile(fn):
        # Counted, not logged per-name: _pnw_log_note is change-only on (state, kwargs), so two
        # differently-named rejects would alternate the key and log on EVERY listing. The count
        # rides the `scanned` summary below, which is already aggregate and change-only.
        notfile += 1
        continue
      eligible += 1
      try:
        if getxattr(fn, UPLOAD_ATTR_NAME) == UPLOAD_ATTR_VALUE:
          done += 1
          continue
      except OSError:
        # Same contract as the drive-file loop: it may have been pruned out from under us.
        cloudlog.event("uploader_getxattr_failed", key=name, fn=fn)
        continue
      if self._retry_after.get(fn, 0.0) > now:
        continue
      yield name, f"{prefix}/{name}{PNW_LOG_SUFFIX}", fn
    # `notfile` is reported even when it is 0: a name that passed the prefix gate and was then
    # rejected for not being a regular file is exactly the case worth seeing, and a field that
    # only appears when non-zero cannot be told from a field that stopped being written.
    self._pnw_log_note("scanned", src=src, eligible=eligible, uploaded=done,
                       pending=eligible - done, notfile=notfile)

  # ---------------------------------------------------------------------------------------------
  # cesarchive2pnw: the metered exception (see PNW_LOG_METERED_DAILY_BYTES)
  # ---------------------------------------------------------------------------------------------
  def _list_boot_files(self) -> Iterator[tuple[str, str, str]]:
    """The log root's boot/ directory, oldest (mtime) first -- the one log-root source allowed on
    metered. Same gates as a drive file (lock, xattr, cooldown) plus the pnw sources' regular-file
    gate. Keys are exactly what the unmetered path uses, so nothing is ever uploaded twice."""
    src = os.path.join(self.root, "boot")
    try:
      names = os.listdir(src)
    except FileNotFoundError:
      return
    except OSError as e:
      self._pnw_log_note("error", src=src, err=type(e).__name__)
      return
    if any(n.endswith(".lock") for n in names):
      return
    now = time.monotonic()
    files = []
    for name in names:
      fn = os.path.join(src, name)
      try:
        if os.path.islink(fn) or not os.path.isfile(fn):
          continue
        files.append((os.path.getmtime(fn), name, fn))
      except OSError as e:
        # Usually the deleter racing us, but EACCES/EIO must not look the same (Rule 2): say which.
        cloudlog.event("uploader_stat_failed", key=f"boot/{name}", fn=fn, exc=type(e).__name__)
        continue
    for _, name, fn in sorted(files):
      try:
        if getxattr(fn, UPLOAD_ATTR_NAME) == UPLOAD_ATTR_VALUE:
          continue
      except OSError:
        cloudlog.event("uploader_getxattr_failed", key=f"boot/{name}", fn=fn)
        continue
      if self._retry_after.get(fn, 0.0) > now:
        continue
      yield name, f"boot/{name}", fn

  def _list_metered_files(self) -> Iterator[tuple[str, str, str]]:
    """Everything that may go on a metered link, in METERED_ORDER. Never a drive file."""
    for tier in METERED_ORDER:
      if tier == "boot/":
        yield from self._list_boot_files()
        continue
      for src, prefix, want in PNW_LOG_SOURCES:
        if want == tier:
          yield from self._iter_pnw_source(src, prefix, want)

  def _metered_today(self) -> str | None:
    """The Pacific date, or None when it cannot be trusted (then metered uploads stop, and say so)."""
    now = time.time()  # noqa: TID251 -- the budget is per calendar day; wall clock by definition
    if not wall_time_valid(now):
      self._pnw_log_note("metered_clock_invalid")   # change-only: no per-call value in the key
      return None
    try:
      tz = zoneinfo.ZoneInfo("America/Los_Angeles")
    except Exception as e:
      self._pnw_log_note("metered_no_tz", err=type(e).__name__)
      return None
    return datetime.datetime.fromtimestamp(now, tz).strftime("%Y-%m-%d")

  def _metered_write(self, today: str, used: int) -> bool:
    tmp = METERED_BUDGET_PATH + ".tmp"
    try:
      with open(tmp, "w") as f:
        json.dump({"date": today, "bytes": int(used)}, f)
        f.flush()
        os.fsync(f.fileno())
      os.replace(tmp, METERED_BUDGET_PATH)
      return True
    except OSError as e:
      self._pnw_log_note("metered_write_failed", err=type(e).__name__, path=METERED_BUDGET_PATH)
      return False

  def _metered_used(self, today: str) -> int | None:
    """Bytes already sent on metered today, or None = do not trust it (treat as exhausted)."""
    try:
      with open(METERED_BUDGET_PATH) as f:
        d = json.load(f)
      date, used = d["date"], d["bytes"]
      if not isinstance(date, str) or isinstance(used, bool) or not isinstance(used, int) or used < 0:
        raise ValueError(f"bad fields {d!r}")
    except FileNotFoundError:
      return 0                        # never used on metered yet (first write creates it)
    except (OSError, ValueError, KeyError, TypeError) as e:
      self._pnw_log_note("metered_corrupt", err=type(e).__name__, path=METERED_BUDGET_PATH)
      self._metered_write(today, PNW_LOG_METERED_DAILY_BYTES)   # persist "exhausted"; rolls over tomorrow
      return None
    return used if date == today else 0

  @staticmethod
  def _wire_size(key: str, fn: str) -> int:
    """Exactly the bytes do_upload will PUT: the compressed size when it compresses in flight."""
    stream, size = get_upload_stream(fn, key.endswith('.zst') and not fn.endswith('.zst'))
    stream.close()
    return size

  def step_metered(self, network_type: int) -> bool | None:
    """One upload on a METERED link: the next small device log in METERED_ORDER, only if it fits in
    what is left of today's PNW_LOG_METERED_DAILY_BYTES. A file that would push the total past the cap
    is not started, and nothing else is tried today (strict order). Returns like step()."""
    today = self._metered_today()
    if today is None or self._metered_full_day == today:
      return None
    used = self._metered_used(today)
    if used is None:
      return None
    # Materialise the listing (Fable 2026-09-23): taking only the first yield abandoned the generator before
    # _iter_pnw_source reached its change-only 'scanned ... pending=' note, so the backlog went unreported on
    # exactly the links where it builds up. The unmetered path already lists in full each loop; same cost.
    files = list(self._list_metered_files())
    d = files[0] if files else None
    if d is None:
      return None
    name, key, fn = d
    if key.startswith('boot/') and not key.endswith('.zst'):
      key += ".zst"                   # exactly as step() keys a boot log
    try:
      size = self._wire_size(key, fn)
    except OSError as e:
      cloudlog.event("upload_failed", exc=type(e).__name__, key=key, fn=fn, metered=True)
      self._retry_after[fn] = time.monotonic() + RETRY_COOLDOWN_S
      return False
    if used + size > PNW_LOG_METERED_DAILY_BYTES:
      self._metered_full_day = today
      self._pnw_log_note("metered_budget_reached", date=today, mb=round(used / 1e6, 1),
                         cap_mb=round(PNW_LOG_METERED_DAILY_BYTES / 1e6, 1), next_key=key, next_bytes=size,
                         note=f"metered telemetry budget reached: {used / 1e6:.1f} MB today")
      return None
    if not self._metered_write(today, used + size):     # reserve BEFORE sending, or do not send
      return None
    ok = self.upload(name, key, fn, network_type, True)
    if not ok:
      self._metered_write(today, used)                   # refund; a failed refund only over-counts
    return ok

  def list_upload_files(self, metered: bool, pass2: bool = False) -> Iterator[tuple[str, str, str]]:
    r = self.params.get("AthenadRecentlyViewedRoutes")
    requested_routes = [] if r is None else [route for route in r.split(",") if route]
    try:
      self._defer_hd = self.params.get_bool(DEFER_HD_PARAM)   # refresh once per listing
    except Exception:
      self._defer_hd = False
    try:
      self._skip_wide = self.params.get_bool(SKIP_WIDE_PARAM)  # uploadprio2pnw, same cadence
    except Exception:
      self._skip_wide = False

    # uploadretry2pnw: drop lapsed retry-cooldowns (those files become eligible again) — keeps the map
    # bounded to files that failed within the last RETRY_COOLDOWN_S.
    now = time.monotonic()
    if self._retry_after:
      self._retry_after = {f: t for f, t in self._retry_after.items() if t > now}

    # ceslogup2pnw: pass 1 only. A pnw log is a small file and must never be treated as a firehose
    # file -- pass 2 runs only on a priority network, which would strand the corpus for weeks.
    if not pass2:
      yield from self._list_pnw_log_files(metered)

    for logdir in listdir_by_creation(self.root):
      path = os.path.join(self.root, logdir)
      try:
        names = os.listdir(path)
      except OSError:
        continue

      if any(name.endswith(".lock") for name in names):
        continue

      for name in sorted(names, key=lambda n: self.immediate_priority.get(n, 1000)):
        key = os.path.join(logdir, name)
        fn = os.path.join(path, name)
        # skip files already uploaded
        try:
          ctime = os.path.getctime(fn)
          is_uploaded = getxattr(fn, UPLOAD_ATTR_NAME) == UPLOAD_ATTR_VALUE
        except OSError:
          cloudlog.event("uploader_getxattr_failed", key=key, fn=fn)
          # deleter could have deleted, so skip
          continue
        if is_uploaded:
          continue

        # uploadretry2pnw: a just-failed file is on cooldown -> skip it (advance to the next file) so
        # one persistently-failing file can't livelock the uploader or re-burn a connection.
        if self._retry_after.get(fn, 0.0) > now:
          continue

        # connect2xnor: split the two passes. Pass 1 (default) handles the small
        # files stock openpilot uploads proactively; pass 2 handles ONLY the
        # large firehose files (rlog/fcamera/ecamera). Each pass ignores the
        # other's files so they never interleave.
        # DeferHDVideoUpload: hold video in EITHER pass (Gemini: dcamera isn't a pass-2 file), keep
        # logs flowing. Skipped-not-marked -> uploads normally once the toggle is off.
        if self._defer_hd and name in HD_VIDEO_FILES:
          continue

        # uploadprio2pnw: SkipWideCameraUpload drops the wide road camera (half the video bytes).
        # Skipped-not-marked, same contract as defer above -- flip the toggle off and it uploads.
        if self._skip_wide and name in WIDE_CAMERA_FILES:
          continue

        if pass2:
          if name not in FIREHOSE_FILES:
            continue
        else:
          if name in FIREHOSE_FILES:
            continue

        # limit uploading on metered connections
        if metered:
          dt = datetime.timedelta(hours=12)
          if logdir in self.immediate_folders and (datetime.datetime.now() - datetime.datetime.fromtimestamp(ctime)) < dt:
            continue

          if name == "qcamera.ts" and not any(logdir.startswith(r.split('|')[-1]) for r in requested_routes):
            continue

        yield name, key, fn

  def next_file_to_upload(self, metered: bool) -> tuple[str, str, str] | None:
    """Pass 1 (small files), in TIERS -- cesarchive2pnw, owner 2026-09-23: "on unmetered networks always
    prioritize all the logs before you upload any videos. Small logs go first and then the larger
    ones." Each tier drains across ALL segments before the next starts:
      1. small device logs: crash/ and boot/ (listing order), then the pnwlogs archives (oldest first,
         in PNW_LOG_SOURCES order: ces_events, curvedb_obs, net_events)
      2. every qlog            (~0.43 MB/segment)
      3. every qcamera         (~2.3 MB/segment)
    Pass 2 (main(): only once this returns None) then takes every rlog, then HD video.
    A file on retry cooldown is not listed, so a tier counts as drained when everything still
    eligible in it is uploaded or cooling down -- a stuck file can never hold the next tier back."""
    upload_files = list(self.list_upload_files(metered))

    for name, key, fn in upload_files:
      if any(f in fn for f in self.immediate_folders):
        return name, key, fn

    # ceslogup2pnw's pnw-log tier, moved from LAST to here (tier 1) by cesarchive2pnw.
    #
    # The key-prefix test is NOT decoration, and it must not be loosened to "return the first thing
    # left" (Fable 2026-09-16). list_upload_files yields every non-firehose file in a segment,
    # INCLUDING dcamera.hevc -- the driver-facing camera. Stock never picks it because only
    # immediate-priority names are chosen; this tier is the only thing that keeps that true. A
    # loosening would proactively upload driver-cam video over any unmetered WiFi, and
    # next_file_to_upload would stop ever returning None while a segment had any leftover file, so
    # the idle 60 s backoff would never engage. Both halves are pinned by
    # TestDriveDataStillGoesFirst.
    for name, key, fn in upload_files:
      if key.startswith(PNW_LOG_PREFIXES):
        return name, key, fn

    # Tiers 2 and 3: ALL qlogs, then ALL qcameras (stock took them segment by segment).
    for prio in sorted(set(self.immediate_priority.values())):
      for name, key, fn in upload_files:
        if self.immediate_priority.get(name) == prio:
          return name, key, fn

    return None

  def next_pass2_file_to_upload(self, metered: bool) -> tuple[str, str, str] | None:
    # connect2xnor: oldest un-uploaded large file (listdir_by_creation already
    # sorts oldest-first), so video/logs leave the device before the deleter
    # reaches them.
    # uploadprio2pnw: but drain ALL rlogs first, across every segment -- not just first within each
    # segment. rlog is ~10% of the pass-2 bytes and carries the analysis value, so on a slow uplink
    # this secures it in hours instead of behind a day of video. The oldest-first walk is preserved
    # within each class, and the first non-priority file found is the fallback for when no rlog is
    # left, so behaviour with an rlog-free backlog is byte-identical to before.
    fallback: tuple[str, str, str] | None = None
    for name, key, fn in self.list_upload_files(metered, pass2=True):
      if name in PASS2_PRIORITY_FILES:
        return name, key, fn
      if fallback is None:
        fallback = (name, key, fn)
    return fallback

  def do_upload(self, key: str, fn: str):
    # connect2pnw device-locator: local_ip rides along as a query param (api_get forwards **kwargs
    # as query-string params); the Lambda logs it so the roaming device's LAN IP is findable in AWS.
    url_resp = self.api.get("v1.4/" + self.dongle_id + "/upload_url/", timeout=10, path=key,
                            local_ip=_get_local_ip(), access_token=self.api.get_token())
    if url_resp.status_code == 412:
      return url_resp

    # uploadauth2pnw (finding F1): ANY other non-200 is an error the CALLER must see. A 401 from the
    # signature-checking gateway carries a non-JSON body ('Unauthorized'); json.loads used to throw, the
    # caller got stat=None/code=None, _record_upload_error(None) is deliberately silent, and uploads
    # stopped with no sign. Returning the response makes upload() cool the file down, leave it un-marked
    # and record 'HTTP <code>' for the UP ERR overlay. Status + reason only: never the token or the body.
    if not 200 <= url_resp.status_code < 300:   # 2xx proceeds exactly as before; a 3xx/4xx/5xx never reaches the success path
      cloudlog.error("upload_url refused: HTTP %s %s (key=%s)", url_resp.status_code,
                     str(getattr(url_resp, "reason", "") or "")[:60], key)
      return url_resp

    url_resp_json = json.loads(url_resp.text)
    url = url_resp_json['url']
    headers = url_resp_json['headers']
    cloudlog.debug("upload_url v1.4 %s %s", url, str(headers))

    if fake_upload:
      return FakeResponse()

    stream = None
    try:
      compress = key.endswith('.zst') and not fn.endswith('.zst')
      stream, _ = get_upload_stream(fn, compress)
      response = requests.put(url, data=stream, headers=headers, timeout=10)
      return response
    finally:
      if stream:
        stream.close()

  def upload(self, name: str, key: str, fn: str, network_type: int, metered: bool) -> bool:
    try:
      sz = os.path.getsize(fn)
    except OSError:
      cloudlog.exception("upload: getsize failed")
      return False

    cloudlog.event("upload_start", key=key, fn=fn, sz=sz, network_type=network_type, metered=metered)

    if sz == 0:
      # tag files of 0 size as uploaded
      success = True
    elif name in MAX_UPLOAD_SIZES and sz > MAX_UPLOAD_SIZES[name]:
      cloudlog.event("uploader_too_large", key=key, fn=fn, sz=sz)
      success = True
    else:
      start_time = time.monotonic()

      stat = None
      last_exc = None
      try:
        stat = self.do_upload(key, fn)
      except Exception as e:
        last_exc = (e, traceback.format_exc())

      # uploadretry2pnw (driver req: never lose data): ONLY a real 2xx marks a file uploaded. 412
      # ("already in S3"/backend-declined), 401/403 (rejected/expired presigned PUT or bad token) and
      # network errors are NOT success -> the file stays un-xattr-marked and retries later (never
      # marked done without reaching S3). Retries are GENTLE: a failed file goes on a long per-file
      # cooldown so it isn't re-picked every loop (no livelock, no chatter) and the LastUploadError UI
      # tag is written CHANGE-ONLY (once when a new error appears, once when it clears — never per
      # failure; per-failure param writes were part of the 2026-07-13 chattiness we removed).
      code = stat.status_code if stat is not None else None
      if code in (200, 201):
        self.last_filename = fn
        dt = time.monotonic() - start_time
        content_length = int(stat.request.headers.get("Content-Length", 0))
        speed = (content_length / 1e6) / dt
        self.last_upload_mbps = speed * 8.0   # connect2pnw: MB/s -> Mbps for the sidebar indicator
        cloudlog.event("upload_success", key=key, fn=fn, sz=sz, content_length=content_length,
                       network_type=network_type, metered=metered, speed=speed)
        success = True
        self._retry_after.pop(fn, None)
        self._412_streak_start = None   # upload412ui2pnw: a clean upload proves the backend is reachable again
        self._clear_upload_error()
      else:
        success = False
        self._retry_after[fn] = time.monotonic() + RETRY_COOLDOWN_S   # gentle: back off this file
        if code == 412:
          # upload412ui2pnw (finding F1 fix): still behaves exactly as before by default -- NOT marked
          # uploaded, cooled down, silently retried, logged as upload_ignored. It only escalates to
          # _record_upload_error if THIS file's mtime postdates the streak's start (see the "telling a
          # benign dedupe 412 apart from a systemic outbreak" comment above RETRY_COOLDOWN_S): that is
          # the one case dedupe cannot explain, because the gateway can't already have a file that
          # didn't exist when the streak of 412s began.
          cloudlog.event("upload_ignored", key=key, fn=fn, sz=sz, network_type=network_type, metered=metered)
          if self._412_streak_start is None:
            # first 412 of a new streak -- this file necessarily predates "now" (it had to exist to be
            # attempted), so it can never itself satisfy the freshness check below. It only marks where
            # the streak began (as a monotonic instant -- see the field comment), for whichever LATER
            # 412 (if any) to be compared against.
            self._412_streak_start = time.monotonic()
          else:
            # Rebase the streak-start instant into the CURRENT wall-clock frame before comparing, so an
            # NTP jump / timezone shift that happened ANY TIME between streak-start and now can't skew
            # the result (see the clock-jump-immunity paragraph above RETRY_COOLDOWN_S). Both sides of
            # the comparison end up expressed in "now"'s clock, which is the only frame we trust.
            elapsed = time.monotonic() - self._412_streak_start
            effective_start = datetime.datetime.now() - datetime.timedelta(seconds=elapsed)
            try:
              # mtime, not ctime: ctime is ext4 inode-metadata-change time, which today happens to only
              # move on the upload success path (this file's own setxattr() call below) so an
              # un-uploaded orphan's ctime is stable -- but that's an accident of the current code, and
              # any future metadata touch (chmod/rename/xattr) would silently bump an orphan's ctime and
              # resurrect this false alarm. mtime is content-modification time; a closed log segment is
              # never rewritten, so it's also the semantically correct answer to "when was this file
              # actually recorded."
              is_fresh = datetime.datetime.fromtimestamp(os.path.getmtime(fn)) > effective_start
            except OSError:
              is_fresh = False   # deleter raced us; mtime unknowable -- don't guess, stay quiet
            if is_fresh:
              self._record_upload_error(412, last_exc)
        else:
          cloudlog.event("upload_failed", stat=stat, exc=last_exc, key=key, fn=fn, sz=sz, network_type=network_type, metered=metered)
          self._record_upload_error(code, last_exc)

    if success:
      # tag file as uploaded
      try:
        setxattr(fn, UPLOAD_ATTR_NAME, UPLOAD_ATTR_VALUE)
      except OSError:
        cloudlog.event("uploader_setxattr_failed", exc=last_exc, key=key, fn=fn, sz=sz)

    return success


  def step(self, network_type: int, metered: bool, pass2: bool = False) -> bool | None:
    # connect2xnor: pass2 picks the next large firehose file; pass1 (default) is
    # unchanged stock behavior.
    if not self.clock_valid():
      return None
    d = self.next_pass2_file_to_upload(metered) if pass2 else self.next_file_to_upload(metered)
    if d is None:
      return None

    name, key, fn = d

    # qlogs and bootlogs need to be compressed before uploading
    if key.endswith(('qlog', 'rlog')) or (key.startswith('boot/') and not key.endswith('.zst')):
      key += ".zst"

    # connect2xnor: light the firehose indicator only while the large transfer runs.
    if pass2:
      self._set_firehose_active(True)
    try:
      ok = self.upload(name, key, fn, network_type, metered)
      if pass2 and ok:
        self._set_firehose_speed(self.last_upload_mbps)   # connect2pnw: publish Mbps for the UI (~1/file)
      return ok
    finally:
      if pass2:
        self._set_firehose_active(False)


def _firehose_network_guard(uploader: Uploader, exit_event: threading.Event) -> None:
  # connect2pnw: the firehose ("uploading") indicator is set True for the full duration of a pass-2
  # HD PUT and only cleared in step()'s finally. If WiFi drops (or the connection is marked metered)
  # mid-transfer, the main uploader loop stays blocked inside that PUT until it times out (~10s), so
  # the green CONNECT->UPLOADING logo lingers while networkType already shows LTE / metered -- even
  # though no further HD data should move (the stalled PUT fails and the file re-sends on the next
  # eligible WiFi window). This daemon watches deviceState on its OWN SubMaster (the main loop is
  # busy) and clears the indicator within ~0.5s of the network leaving WiFi or becoming metered. It
  # only ever CLEARS (never sets) the flag, so it can't make the UI show "uploading" when ineligible;
  # the uploader still sets it True only under pass2_allowed (real, non-metered WiFi).
  if force_wifi:
    return
  sm = messaging.SubMaster(['deviceState'])
  while not exit_event.is_set():
    # a raised exception here would silently kill this daemon and revert to the stale-indicator bug
    # for the rest of the process, so swallow + back off (mirrors _set_firehose_active's safety).
    try:
      sm.update(1000)
      if not sm.updated['deviceState']:
        continue
      ds = sm['deviceState']
      onroad = ds.started   # onroad gate: clear the indicator too when a drive starts mid-transfer
      # uploadgate2pnw: gate inputs from PARAMS only (change-only writers elsewhere) — this guard
      # thread deliberately subscribes to nothing beyond the 2 Hz deviceState.
      at_home = uploader.params.get_bool("OnPriorityNetwork")
      parked = uploader.params.get_bool("GearPark")
      defer_hd = uploader.params.get_bool(DEFER_HD_PARAM)   # uploadgate2pnw2: relaxes the onroad block
      if not pass2_allowed(ds.networkType.raw, ds.networkMetered, at_home, onroad, parked, defer_hd) and uploader.params.get_bool(FIREHOSE_ACTIVE_PARAM):
        uploader._set_firehose_active(False)
        uploader._set_firehose_speed(0)   # connect2pnw: drop the stale Mbps too, so it can't show on resume
    except Exception:
      cloudlog.exception("firehose network guard iteration failed")
      time.sleep(1)


def main(exit_event: threading.Event | None = None) -> None:
  if exit_event is None:
    exit_event = threading.Event()

  try:
    set_core_affinity([0, 1, 2, 3])
  except Exception:
    cloudlog.exception("failed to set core affinity")
  if not PC:   # its tests run main() in a thread
    try:
      os.nice(19)   # jlswitch2pnw: never compete with the driving processes for the CPU. Threads started after this inherit it
    except OSError as e:
      cloudlog.warning(f"uploader: cannot renice: {e}")

  clear_locks(Paths.log_root())

  params = Params()
  dongle_id = params.get("DongleId")

  if dongle_id is None:
    cloudlog.info("uploader missing dongle_id")
    raise Exception("uploader can't start without dongle id")

  sm = messaging.SubMaster(['deviceState'])
  uploader = Uploader(dongle_id, Paths.log_root())

  # connect2pnw: clear the firehose ("uploading") indicator promptly when WiFi drops mid-transfer.
  # The main loop blocks inside the in-flight pass-2 PUT (up to its ~10s timeout) and can't clear the
  # flag itself in time; this daemon watcher does, on its own deviceState sub. Dies with the process.
  threading.Thread(target=_firehose_network_guard, args=(uploader, exit_event), daemon=True).start()

  backoff = 0.1
  last_locator_ping = 0.0   # uploadgate2pnw: standalone CloudWatch locator heartbeat (any connection)
  while not exit_event.is_set():
    sm.update(0)
    offroad = params.get_bool("IsOffroad")
    onroad = not offroad   # connect2pnw onroad gate: pass 2 (75 MB bursts) only while parked/at home
    network_type = sm['deviceState'].networkType if not force_wifi else NetworkType.wifi
    if network_type == NetworkType.none:
      if allow_sleep:
        time.sleep(60 if offroad else 5)
      continue

    # uploadgate2pnw: keep the CloudWatch device locator alive on EVERY connection, incl. metered
    # (driver: location services are never gated). A bare upload_url GET (~1 KB, no file follows)
    # carries the local_ip param the Lambda logs. Best-effort; never blocks the loop on failure.
    if time.monotonic() - last_locator_ping >= LOCATOR_PING_S:
      last_locator_ping = time.monotonic()
      try:
        uploader.api.get("v1.4/" + dongle_id + "/upload_url/", timeout=5, path="locator/ping",
                         local_ip=_get_local_ip(), access_token=uploader.api.get_token())
      except Exception:
        cloudlog.event("locator_ping_failed")

    # connect2xnor: honor force_wifi (test/debug) for the raw value too.
    network_type_raw = int(NetworkType.wifi) if force_wifi else sm['deviceState'].networkType.raw
    metered = sm['deviceState'].networkMetered

    # uploadgate3pnw: pass 1 consults at_home too now, so it needs its OWN read here. Pass 2 keeps a
    # separate read BELOW, after pass 1 has run -- deliberately, and NOT hoisted up to share this one.
    # uploader.step() can block for tens of seconds clearing a backlog on a slow link, and the truck
    # can leave the geofence inside that window; pass 2 is the 75 MB one, so it gets the freshest
    # answer available. Two Params reads per loop is one file read each. (Gemini wanted the fresh
    # read; Fable judged a single shared read acceptable but not better. Refreshing only ever moves
    # pass 2 in the conservative direction, so it is the cheap side to be wrong on.)
    at_home = params.get_bool("OnPriorityNetwork")

    # ONE notion of cost, used by the gate AND by step()'s per-file throttle -- see effective_metered.
    cost = effective_metered(network_type_raw, metered, at_home)

    p1 = None
    if pass1_allowed(network_type_raw, metered, at_home):
      p1 = uploader.step(network_type_raw, cost)                # pass 1 (small files)
      uploader.set_pass1_active(p1 is True)   # sidebar GREEN while pass-1 progresses (change-only write)
    else:
      # cesarchive2pnw: METERED. No drive file, ever -- only the small device logs, within the
      # persisted 50 MB/Pacific-day budget. Not shown as pass-1 progress (GREEN means drive files move).
      uploader.set_pass1_active(False)
      p1 = uploader.step_metered(network_type_raw)

    # uploadgate2pnw: PASS 2 (rlog + HD video) ONLY at a priority (home) network — never on other
    # WiFi/hotspots however unmetered (a background 75 MB burst kills an on-the-road hotspot), never
    # metered, and only offroad-or-parked (GearPark param from card; no msgq subs in this process).
    # cesarchive2pnw: pass 2 runs ONLY when pass 1 has nothing eligible left (p1 is None): every log
    # (small logs, qlog, qcamera) precedes any rlog/video. No interleave (owner decision 2026-09-23).
    at_home = params.get_bool("OnPriorityNetwork")   # RE-read: pass 1 above may have taken a while
    parked = params.get_bool("GearPark")
    defer_hd = params.get_bool(DEFER_HD_PARAM)   # uploadgate2pnw2: relaxes the onroad block (rlog-only)
    p2 = None
    if pass2_allowed(network_type_raw, metered, at_home, onroad, parked, defer_hd) and p1 is None:
      # same `cost` as pass 1: on a qualifying priority network the throttle inside list_upload_files
      # must not silently withhold files the gate just authorised. (For pass 2 specifically this is a
      # no-op today -- the throttle only touches qcamera.ts and crash//boot/ folders, none of which
      # are FIREHOSE_FILES -- but passing the raw bit here would re-create the very drift being fixed.)
      p2 = uploader.step(network_type_raw, effective_metered(network_type_raw, metered, at_home), pass2=True)

    # backoff from the combined outcome: None=nothing to do anywhere; True=made progress; False=failure
    results = [r for r in (p1, p2) if r is not None]
    if not results:
      success = None
    elif any(results):
      success = True
    else:
      success = False

    if success is None:
      backoff = 60 if offroad else 5
    elif success:
      backoff = 0.1
    else:
      cloudlog.info("upload backoff %r", backoff)
      backoff = min(backoff*2, 120)
    if allow_sleep:
      time.sleep(backoff + random.uniform(0, backoff))


if __name__ == "__main__":
  main()
