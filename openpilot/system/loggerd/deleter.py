#!/usr/bin/env python3
import errno
import json
import os
import shutil
import threading
import time

from openpilot.common.params import Params
from openpilot.common.hardware.hw import Paths
from openpilot.common.swaglog import cloudlog
from openpilot.system.loggerd.config import get_available_bytes, get_available_percent
from openpilot.system.loggerd.uploader import (listdir_by_creation, FIREHOSE_FILES, UPLOAD_ATTR_NAME,
                                                UPLOAD_ATTR_VALUE, UPLOAD_PARAM, HD_VIDEO_FILES, uploadable_firehose_files)

MIN_BYTES = 5 * 1024 * 1024 * 1024
MIN_PERCENT = 10

DELETE_LAST = ['boot', 'crash']

PRESERVE_ATTR_NAME = 'user.preserve'
PRESERVE_ATTR_VALUE = b'1'
PRESERVE_COUNT = 5

# deleterloss2pnw: shown on the home screen when a segment with un-uploaded firehose data is destroyed
LOSS_ALERT = "Offroad_UnuploadedDataDeleted"

# deleterloss2pnw: user.upload read failures seen in the current sweep; logged ONCE per sweep
# (a failed read still counts the file as uploaded -- never block freeing space -- but it is not silent)
_upload_read_errors: list[str] = []
# deleterrain2pnw: the same, for user.preserve reads (logged once per sweep, next to the upload-read line)
_preserve_read_errors: list[str] = []

# deleterrain2pnw: a whole sweep that raises is logged at most once per this many seconds (with a count)
SWEEP_ERR_LOG_S = 60.0
SWEEP_ERR_RETRY_S = 1.0


def has_preserve_xattr(d: str) -> bool:
  # rule2fixes2pnw: UNCACHED, same reason as user.upload below (deleterloss2pnw). loggerd sets user.preserve from
  # ANOTHER process, so xattr_cache's per-process memo kept the first "not set" answer until a reboot and a segment
  # preserved after that first sweep could be deleted as an ordinary one.
  path = os.path.join(Paths.log_root(), d)
  try:
    return getxattr_uncached(path, PRESERVE_ATTR_NAME) == PRESERVE_ATTR_VALUE
  except OSError as e:
    # deleterrain2pnw: a non-ENODATA error (EIO...) used to escape and END the deleter thread, which is not
    # restarted on crash -> the disk fills and recording stops. An unreadable flag counts
    # as NOT preserved: the fail-safe direction for disk space is to never block freeing it, the same choice
    # unuploaded_firehose makes for user.upload. Not silent: logged once per sweep, naming the segment.
    _preserve_read_errors.append(f"{path}: {e}")
    return False


def getxattr_uncached(path: str, attr_name: str) -> bytes | None:
  # deleterloss2pnw: the uploader sets user.upload in ITS process, so xattr_cache's per-process memo in
  # THIS process never sees it until a reboot: segments uploaded since boot kept looking un-uploaded
  # (sorted as "keep", and fired false loss alarms). ENODATA/ENOATTR = not set, as in xattr_cache.
  try:
    return os.getxattr(path, attr_name)
  except OSError as e:
    if e.errno == errno.ENODATA or (hasattr(errno, 'ENOATTR') and e.errno == errno.ENOATTR):
      return None
    raise


def unuploaded_firehose(d: str, firehose_files: set[str] | None = None) -> list[str]:
  # deleterloss2pnw: the names behind has_unuploaded_firehose (below), for the loss alarm/record.
  firehose = FIREHOSE_FILES if firehose_files is None else firehose_files
  seg_path = os.path.join(Paths.log_root(), d)
  try:
    names = os.listdir(seg_path)
  except OSError:
    return []
  out = []
  for name in sorted(names):
    if name not in firehose:
      continue
    try:
      if getxattr_uncached(os.path.join(seg_path, name), UPLOAD_ATTR_NAME) != UPLOAD_ATTR_VALUE:
        out.append(name)
    except OSError as e:
      _upload_read_errors.append(f"{os.path.join(seg_path, name)}: {e}")
  return out


def has_unuploaded_firehose(d: str, firehose_files: set[str] | None = None) -> bool:
  # connect2xnor: True if this segment still has a large pass-2 file
  # (rlog/fcamera/ecamera) that has NOT yet been uploaded (no user.upload=1
  # xattr). Such segments are kept preferentially so proactive WiFi uploads can
  # finish before the data is pruned. A stat error -> treat the file as already
  # handled (don't let a flaky xattr read block freeing space).
  # deleterloss2pnw: ...but that read error is logged once per sweep (_upload_read_errors).
  # uploadprio2pnw: `firehose_files` is the set the uploader will EVER send (see
  # uploadable_firehose_files, whose docstring carries the full rationale). A PERMANENTLY skipped file
  # (SkipWideCameraUpload) never gets the xattr, so counting it here would pin EVERY segment as
  # un-uploaded and silently flatten the sort below into plain oldest-first. DeferHDVideoUpload is
  # deliberately NOT in that reduction -- it is a temporary hold whose segments must stay protected.
  # Defaults to the full set, which is also what the caller uses for the un-uploaded ERROR alarm.
  return bool(unuploaded_firehose(d, firehose_files))


# deleterhdfirst2pnw: what the deleterLoss record's "kind" says. HD video is the cheap sacrifice (~70 MB/segment, the bulk
# of the bytes); the rlog (~10 MB/segment) is the file the analysis needs.
KIND_HD = "HD sacrificed"
KIND_LOG = "LOG LOST"


def strip_hd_video(d: str, firehose_files: set[str]) -> tuple[list[str], list[str], int]:
  """deleterhdfirst2pnw: delete ONLY the HD video files (fcamera/ecamera/dcamera) of segment `d`, keeping its logs.
  Returns (removed names, removed names that were NOT uploaded and the uploader would have sent, their bytes).
  dcamera is never uploaded by design and a SkipWideCameraUpload ecamera is never sent, so neither is a loss --
  they are in the first list only. A file that cannot be removed is logged and skipped; the caller then tries the
  next segment and finally the whole-segment delete, so space still gets freed."""
  seg_path = os.path.join(Paths.log_root(), d)
  unuploaded = set(unuploaded_firehose(d))
  removed: list[str] = []
  lost: list[str] = []
  lost_bytes = 0
  for name in sorted(HD_VIDEO_FILES):
    fn = os.path.join(seg_path, name)
    try:
      size = os.path.getsize(fn)
      os.remove(fn)
    except FileNotFoundError:
      continue
    except OSError:
      if fn not in _hd_remove_failed:
        _hd_remove_failed.add(fn)
        cloudlog.exception(f"deleterhdfirst2pnw: cannot remove {fn} (logged once per boot; the deleter moves on)")
      continue
    removed.append(name)
    if name in unuploaded and name in firehose_files:
      lost.append(name)
      lost_bytes += size
  return removed, lost, lost_bytes


# deleterhdfirst2pnw: pass-1 files. Not firehose, so never part of the ordering or the alert on their own, but a whole-segment
# delete that destroys them un-uploaded must say so (qcamera.ts is legitimately not uploaded on metered links).
SMALL_LOG_FILES = {"qlog", "qlog.zst", "qcamera.ts"}

# HD files that could not be removed, logged once per boot (a permanent failure must not log every 0.1 s sweep)
_hd_remove_failed: set[str] = set()


def new_loss_totals() -> dict[str, int]:
  return {"n_log": 0, "b_log": 0, "n_hd": 0, "b_hd": 0}


def report_unuploaded_loss(seg: str, files: list[str], nbytes: int, totals: dict[str, int], kind: str = KIND_LOG) -> None:
  """deleterloss2pnw: make a destroyed un-uploaded segment VISIBLE (Rule 2): an offroad alert the
  driver sees once parked, and one ces_events record (first in the metered upload order, rotated into
  the archive at Park). Never raises: recording must never stall on a failed alert or record."""
  try:
    # lazy: alertmanager pulls in selfdrived's event tables; an import failure must not stop the deleter
    from openpilot.selfdrive.selfdrived.alertmanager import set_offroad_alert
    # uploadoptin3pnw: whoever keeps uploads off loses nothing here, the oldest drives just make room. Only a clear switch-off counts
    if Params().get(UPLOAD_PARAM) is not True:
      set_offroad_alert(LOSS_ALERT, True, extra_text=(f"{totals['n_log']} segments' logs lost, {totals['n_hd']} HD-stripped, " +
                                                            f"{(totals['b_log'] + totals['b_hd']) / 1e6:.0f} MB since boot"))
  except Exception:
    cloudlog.exception(f"deleterloss2pnw: FAILED to raise {LOSS_ALERT} for {seg} -- the driver will not see this loss")
  try:
    from openpilot.selfdrive.car.accdrop_pnw import append_to_ces_log
    t = round(time.time(), 1)  # noqa: TID251 -- wall clock, the ces_events "t" field is a UTC epoch
    rec = {"t": t, "ev": "deleterLoss", "seg": seg, "files": files, "bytes": nbytes, "kind": kind,
           "n_log": totals["n_log"], "n_hd": totals["n_hd"]}
    append_to_ces_log(json.dumps(rec))
  except Exception:
    cloudlog.exception(f"deleterloss2pnw: FAILED to write the ces_events deleterLoss record for {seg}")


def get_preserved_segments(dirs_by_creation: list[str]) -> set[str]:
  # skip deleting most recent N preserved segments (and their prior segment)
  preserved = set()
  for n, d in enumerate(filter(has_preserve_xattr, reversed(dirs_by_creation))):
    if n == PRESERVE_COUNT:
      break
    date_str, _, seg_str = d.rpartition("--")

    # ignore non-segment directories
    if not date_str:
      continue
    try:
      seg_num = int(seg_str)
    except ValueError:
      continue

    # preserve segment and two prior
    for _seg_num in range(max(0, seg_num - 2), seg_num + 1):
      preserved.add(f"{date_str}--{_seg_num}")

  return preserved


def deleter_step(params: Params | None = None, loss: dict[str, int] | None = None) -> tuple[bool, str | None]:
  """ONE sweep. Returns (out of space, the segment that was deleted or whose HD video was stripped).
  `loss` (since-boot totals) is updated in place."""
  params = Params() if params is None else params
  loss = new_loss_totals() if loss is None else loss
  out_of_bytes = get_available_bytes(default=MIN_BYTES + 1) < MIN_BYTES
  out_of_percent = get_available_percent(default=MIN_PERCENT + 1) < MIN_PERCENT
  if not (out_of_percent or out_of_bytes):
    return False, None

  _upload_read_errors.clear()
  _preserve_read_errors.clear()
  dirs = listdir_by_creation(Paths.log_root())
  preserved_dirs = get_preserved_segments(dirs)

  # connect2xnor: precompute which segments still have un-uploaded large
  # pass-2 files so they sort LAST (deleted only as a last resort).
  # uploadprio2pnw: read the skip toggle ONCE per sweep, not per segment (one Params() reused).
  firehose_files = uploadable_firehose_files(params)
  unuploaded_dirs = {d for d in dirs if has_unuploaded_firehose(d, firehose_files)}

  # connect2xnor: sort key tuple, ascending -> first element deleted first.
  #   1. d in DELETE_LAST        (boot/crash kept over normal segments)
  #   2. d in preserved_dirs     (user.preserve segments)
  #   3. d in unuploaded_dirs    (NEW: segments with un-uploaded video/rlog)
  # So a fully-uploaded ordinary segment is always deleted before one whose
  # firehose files haven't left the device yet. If EVERY remaining segment
  # is un-uploaded (truly out of space), the oldest is still deleted so
  # logging never stalls -- and we log that data loss explicitly.
  # deleterhdfirst2pnw: ...and before the first un-uploaded ORDINARY segment is destroyed whole, the HD video of the
  # un-uploaded ordinary segments goes first (oldest first), logs kept. Order: 1. uploaded segments, 2. un-uploaded
  # HD video (KIND_HD), 3. only then whole un-uploaded segments, rlog included (KIND_LOG). The 10-10/10-11 trip lost
  # 328 rlog while ~70 MB HD files sat next to each; the rlog is what analysis needs and costs 1/7 of the space.
  # athenad's "clips" folder (copies made on request) has no firehose file: it goes after the uploaded segments and before
  # any un-uploaded one.
  ordered = sorted(dirs, key=lambda d: (d in DELETE_LAST, d in preserved_dirs, d in unuploaded_dirs))
  hd_pass_done = False
  deleted: str | None = None
  for delete_dir in ordered:
    delete_path = os.path.join(Paths.log_root(), delete_dir)

    if (delete_dir in unuploaded_dirs and delete_dir not in DELETE_LAST and delete_dir not in preserved_dirs
        and not hd_pass_done):
      hd_pass_done = True
      for hd_dir in (x for x in ordered if x in unuploaded_dirs and x not in DELETE_LAST and x not in preserved_dirs):
        hd_path = os.path.join(Paths.log_root(), hd_dir)
        try:
          if any(name.endswith(".lock") for name in os.listdir(hd_path)):
            continue
          removed, hd_lost, hd_lost_bytes = strip_hd_video(hd_dir, firehose_files)
        except OSError:
          cloudlog.exception(f"issue stripping HD video from {hd_path}")
          continue
        if not removed:
          continue
        unup = "UN-UPLOADED " if hd_lost else ""
        cloudlog.error(f"deleterhdfirst2pnw: {KIND_HD}: deleting {unup}HD video {removed} from {hd_path}, logs kept")
        if hd_lost:
          loss["n_hd"] += 1
          loss["b_hd"] += hd_lost_bytes
          report_unuploaded_loss(hd_dir, hd_lost, hd_lost_bytes, loss, KIND_HD)
        deleted = hd_path
        break
      if deleted:
        break

    try:
      # deleterrain2pnw: moved inside the try -- an OSError here (dir vanished, unreadable) used to escape the
      # sweep; now it is logged below and the NEXT candidate is tried instead of failing the whole sweep.
      if any(name.endswith(".lock") for name in os.listdir(delete_path)):
        continue

      # uploadprio2pnw: the ORDERING above uses the reduced set, but the ALARM uses the full one.
      # A segment can be safe to delete early (its only un-uploaded file is one we deliberately
      # skip) and still be data that never reached the backend — that must never go out as a
      # routine info line. One extra scan, of the single directory we are about to destroy.
      unuploaded = unuploaded_firehose(delete_dir)
      if delete_dir in unuploaded_dirs or unuploaded:
        # last resort: nothing fully-uploaded left to free; we are about to
        # delete data that never made it to the backend.
        cloudlog.error(f"connect2xnor: deleting UN-UPLOADED segment to free space: {delete_path}")
      # deleterloss2pnw: the VISIBLE alarm counts only files the uploader would ever send (the
      # ordering's set) -- a deliberately skipped ecamera is not a loss the driver can act on.
      lost = [n for n in unuploaded if n in firehose_files]
      lost_bytes = 0
      for n in lost:
        try:
          lost_bytes += os.path.getsize(os.path.join(delete_path, n))
        except OSError as e:
          cloudlog.error(f"deleterloss2pnw: cannot size {n} in {delete_path} ({e}) -- not counted in MB lost")
      # deleterhdfirst2pnw: pass-1 files destroyed un-uploaded are named too. With a firehose loss they ride in the
      # record; alone they are an error line only (no alert: qcamera.ts is legitimately not uploaded on metered links).
      small = unuploaded_firehose(delete_dir, SMALL_LOG_FILES)
      small_bytes = 0
      for n in small:
        try:
          small_bytes += os.path.getsize(os.path.join(delete_path, n))
        except OSError as e:
          cloudlog.error(f"deleterloss2pnw: cannot size {n} in {delete_path} ({e}) -- not counted in MB lost")
      if small and not lost:
        cloudlog.error(f"deleterhdfirst2pnw: deleting {delete_path} with un-uploaded small log file(s) {small} ({small_bytes} bytes)")
      cloudlog.info(f"deleting {delete_path}")
      shutil.rmtree(delete_path)
      deleted = delete_path
      if lost:
        loss["n_log"] += 1
        loss["b_log"] += lost_bytes + small_bytes
        report_unuploaded_loss(delete_dir, lost + small, lost_bytes + small_bytes, loss)
      break
    except OSError:
      cloudlog.exception(f"issue deleting {delete_path}")
  if _upload_read_errors:
    cloudlog.error(f"deleterloss2pnw: {len(_upload_read_errors)} user.upload read error(s) this sweep, " +
                   f"counted as uploaded; first: {_upload_read_errors[0]}")
  if _preserve_read_errors:
    cloudlog.error(f"deleterrain2pnw: {len(_preserve_read_errors)} user.preserve read error(s) this sweep, " +
                   f"counted as NOT preserved; first: {_preserve_read_errors[0]}")
  return True, deleted


def deleter_thread(exit_event: threading.Event):
  params = Params()          # uploadprio2pnw: one handle, reused for every sweep
  loss = new_loss_totals()  # deleterloss2pnw: un-uploaded segments/bytes destroyed since boot, split log-lost / HD-stripped
  sweep_err_t: float | None = None
  sweep_err_n = 0
  while not exit_event.is_set():
    # deleterrain2pnw: ANY exception escaping a sweep used to end this thread for good (manager does not restart the
    # deleter), after which nothing frees space and loggerd stops. Log it (throttled, with a count), wait, try again.
    try:
      out_of_space, _ = deleter_step(params, loss)
    except Exception:
      sweep_err_n += 1
      now = time.monotonic()
      if sweep_err_t is None or now - sweep_err_t >= SWEEP_ERR_LOG_S:
        cloudlog.exception(f"deleterrain2pnw: deleter sweep FAILED ({sweep_err_n} failure(s) since the last log) " +
                           f"-- retrying in {SWEEP_ERR_RETRY_S:.0f} s; no space is freed while this persists")
        sweep_err_t = now
        sweep_err_n = 0
      exit_event.wait(SWEEP_ERR_RETRY_S)
      continue
    exit_event.wait(.1 if out_of_space else 30)


def main():
  deleter_thread(threading.Event())


if __name__ == "__main__":
  main()
