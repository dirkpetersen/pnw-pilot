#!/usr/bin/env python3
import hashlib
import os
import re
import datetime
import subprocess
import shutil
import signal
import fcntl
import time
import threading
from collections import defaultdict
from pathlib import Path

from openpilot.cereal import log
from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.common.time_helpers import system_time_valid
from openpilot.common.markdown import parse_markdown
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.selfdrived.alertmanager import set_offroad_alert
from openpilot.common.hardware import AGNOS, HARDWARE

LOCK_FILE = os.getenv("UPDATER_LOCK_FILE", "/tmp/safe_staging_overlay.lock")
STAGING_ROOT = os.getenv("UPDATER_STAGING_ROOT", "/data/safe_staging")

OVERLAY_UPPER = os.path.join(STAGING_ROOT, "upper")
OVERLAY_METADATA = os.path.join(STAGING_ROOT, "metadata")
OVERLAY_MERGED = os.path.join(STAGING_ROOT, "merged")
FINALIZED = os.path.join(STAGING_ROOT, "finalized")

OVERLAY_INIT = Path(os.path.join(BASEDIR, ".overlay_init"))
NETWORK_TYPE_NAMES = {v: k for k, v in log.DeviceState.NetworkType.schema.enumerants.items()}

# do not allow to engage after this many hours onroad and this many routes
HOURS_NO_CONNECTIVITY_MAX = 27
ROUTES_NO_CONNECTIVITY_MAX = 84
# send an offroad prompt after this many hours onroad and this many routes
HOURS_NO_CONNECTIVITY_PROMPT = 23
ROUTES_NO_CONNECTIVITY_PROMPT = 80


class UserRequest:
  NONE = 0
  CHECK = 1
  FETCH = 2

class WaitTimeHelper:
  def __init__(self):
    self.ready_event = threading.Event()
    self.user_request = UserRequest.NONE
    signal.signal(signal.SIGHUP, self.update_now)
    signal.signal(signal.SIGUSR1, self.check_now)

  def update_now(self, signum: int, frame) -> None:
    cloudlog.info("caught SIGHUP, attempting to downloading update")
    self.user_request = UserRequest.FETCH
    self.ready_event.set()

  def check_now(self, signum: int, frame) -> None:
    cloudlog.info("caught SIGUSR1, checking for updates")
    self.user_request = UserRequest.CHECK
    self.ready_event.set()

  def sleep(self, t: float) -> None:
    self.ready_event.wait(timeout=t)

def write_time_to_param(params, param) -> None:
  t = datetime.datetime.now(datetime.UTC).replace(tzinfo=None)
  params.put(param, t, block=True)

# updlfs2pnw: AGNOS 20 has git-lfs only in the venv, not on the system PATH
VENV_GIT_LFS = "/usr/local/venv/bin/git-lfs"
GIT_LFS_MISSING = "updated: git-lfs not found"


def find_git_lfs() -> str | None:
  return shutil.which("git-lfs") or (VENV_GIT_LFS if os.access(VENV_GIT_LFS, os.X_OK) else None)


def run(cmd: list[str], cwd: str | None = None) -> str:
  # updlfs2pnw: never wait for a password on a tty (a 401 from a portal or the LFS server must fail, not hang the
  # updater), and put git-lfs on git's PATH (`git lfs ...` and the LFS filter commands run it by name)
  # GIT_ASKPASS empty, NOT echo: with echo, git-lfs sends the prompt text as a password on a 401, is refused and
  # asks again, without end (measured 501 requests in 20 s on git-lfs 3.6.1). Empty also stops core.askPass and
  # SSH_ASKPASS; BatchMode stops an ssh remote from asking.
  env = {**os.environ, "GIT_TERMINAL_PROMPT": "0", "GIT_ASKPASS": "", "GIT_SSH_COMMAND": "ssh -oBatchMode=yes",
         "SSH_ASKPASS_REQUIRE": "never"}
  if (lfs := find_git_lfs()) is not None:
    env["PATH"] = os.path.dirname(lfs) + os.pathsep + env.get("PATH", "")
  return subprocess.check_output(cmd, cwd=cwd, stderr=subprocess.STDOUT, encoding='utf8', stdin=subprocess.DEVNULL, env=env)


def set_consistent_flag(consistent: bool) -> None:
  os.sync()
  consistent_file = Path(os.path.join(FINALIZED, ".overlay_consistent"))
  if consistent:
    consistent_file.touch()
  elif not consistent:
    consistent_file.unlink(missing_ok=True)
  os.sync()

def invalidate_overlay() -> None:
  """Make the next init_overlay() build the staging area again. ownerfix2pnw (review): without OVERLAY_INIT
  launch_chffrplus.sh does not install a staged update, so withdraw it too; the UI must not offer it."""
  set_consistent_flag(False)
  Params().put_bool("UpdateAvailable", False, block=True)
  OVERLAY_INIT.unlink(missing_ok=True)


def parse_release_notes(basedir: str) -> bytes:
  try:
    with open(os.path.join(basedir, "RELEASES.md"), "rb") as f:
      r = f.read().split(b'\n\n', 1)[0]  # Slice latest release notes
    try:
      return bytes(parse_markdown(r.decode("utf-8")), encoding="utf-8")
    except Exception:
      return r + b"\n"
  except FileNotFoundError:
    pass
  except Exception:
    cloudlog.exception("failed to parse release notes")
  return b""

def setup_git_options(cwd: str) -> None:
  # We sync FS object atimes (which NEOS doesn't use) and mtimes, but ctimes
  # are outside user control. Make sure Git is set up to ignore system ctimes,
  # because they change when we make hard links during finalize. Otherwise,
  # there is a lot of unnecessary churn. This appears to be a common need on
  # OSX as well: https://www.git-tower.com/blog/make-git-rebase-safe-on-osx/

  # We are using copytree to copy the directory, which also changes
  # inode numbers. Ignore those changes too.

  # Set protocol to the new version (default after git 2.26) to reduce data
  # usage on git fetch --dry-run from about 400KB to 18KB.
  git_cfg = [
    ("core.trustctime", "false"),
    ("core.checkStat", "minimal"),
    ("protocol.version", "2"),
    ("gc.auto", "0"),
    ("gc.autoDetach", "false"),
  ]
  for option, value in git_cfg:
    run(["git", "config", option, value], cwd)


def dismount_overlay() -> None:
  if os.path.ismount(OVERLAY_MERGED):
    cloudlog.info("unmounting existing overlay")
    run(["sudo", "umount", "-l", OVERLAY_MERGED])


REPAIR_ALERT_PASSES = 3  # ownerfix2pnw: this many passes in a row that needed a repair means something keeps writing as root
_repair_streak = 0


def _foreign_owned(uid: int) -> list[str]:
  """Paths in BASEDIR that another user owns (stops at the first). A folder this user cannot read is still printed,
  as itself. An error with nothing printed is an error, not "nothing found". -ignore_readdir_race: a .pyc temp file
  that Python renames away during the walk is not an error."""
  cmd = ["find", BASEDIR, "-ignore_readdir_race", "-xdev", "!", "-uid", str(uid), "-print", "-quit"]
  r = subprocess.run(cmd, capture_output=True, encoding='utf8')
  found = r.stdout.splitlines()
  if not found and r.returncode != 0:
    raise subprocess.CalledProcessError(r.returncode, cmd, output=(r.stdout + r.stderr)[-2000:])
  return found


def _chown_foreign(uid: int) -> subprocess.CompletedProcess:
  """As root, give every path in BASEDIR that another user owns to uid (links themselves, not their targets)."""
  return subprocess.run(["sudo", "-n", "find", BASEDIR, "-ignore_readdir_race", "-xdev", "!", "-uid", str(uid), "-print",
                         "-exec", "chown", "-h", f"{uid}:{os.getgid()}", "{}", "+"], capture_output=True, encoding='utf8')


def repair_ownership() -> None:
  """ownerfix2pnw: ported from bluepilot eeb123012e (#599). The updater runs as comma and `git clean -xdff` in the
  overlay cannot empty a folder that root owns in BASEDIR (e.g. __pycache__ written by a `sudo python3`), so every
  update failed until someone fixed it by hand (2026-12-20). Give those paths back, using the same sudo the updater
  already uses for the overlay mount. A repair that leaves a foreign path raises, and main() counts the pass as a
  failure (UpdateFailedCount, and the Offroad_UpdateFailed alert after 5)."""
  global _repair_streak
  uid = os.getuid()
  if uid == 0:
    return  # root can clean anything; and `! -uid 0` would hand every comma file to root
  first = _foreign_owned(uid)
  if not first:
    _repair_streak = 0
    return
  staged_dropped = os.path.isfile(os.path.join(FINALIZED, ".overlay_consistent"))
  cloudlog.warning(f"updated: files in {BASEDIR} owned by another user, first {first[0]}; repairing ownership")
  # overlayfs: the lower layer (BASEDIR) must not change under a mounted overlay. Take it down; the rest of
  # init_overlay() then makes it again because OVERLAY_INIT is gone. That also deletes a staged update, so withdraw
  # it first (before anything here can raise): with OVERLAY_INIT gone launch_chffrplus.sh will not install it, and
  # the UI must not offer it.
  Params().put_bool("UpdateAvailable", False, block=True)
  set_consistent_flag(False)
  dismount_overlay()
  OVERLAY_INIT.unlink(missing_ok=True)
  r = _chown_foreign(uid)
  fixed = r.stdout.splitlines()  # stdout only: an error line is never counted as a repaired path
  if r.returncode != 0:
    # find's exit code alone does not decide (a path can vanish under chown); the check below does
    cloudlog.error(f"updated: ownership repair command failed, returncode={r.returncode}, stderr={r.stderr[-2000:]!r}")
  left = _foreign_owned(uid)
  if left:
    raise RuntimeError(f"ownership repair left {left[0]} owned by another user (returncode {r.returncode}, "
                       + f"stderr {r.stderr[-500:]!r}); git clean will fail")
  # only a repair that worked counts toward the streak: a failing one is already a failed pass
  _repair_streak += 1
  cloudlog.event("updated: repaired file ownership", count=len(fixed), paths=fixed[:20],
                 staged_update_dropped=staged_dropped, consecutive_passes=_repair_streak)
  if _repair_streak >= REPAIR_ALERT_PASSES:
    cloudlog.error(f"updated: ownership repair needed {_repair_streak} passes in a row; something keeps writing to "
                   + f"{BASEDIR} as root, and every repair drops the staged update")


def init_overlay() -> None:
  repair_ownership()

  # Re-create the overlay if BASEDIR/.git has changed since we created the overlay
  if OVERLAY_INIT.is_file() and os.path.ismount(OVERLAY_MERGED):
    git_dir_path = os.path.join(BASEDIR, ".git")
    new_files = run(["find", git_dir_path, "-newer", str(OVERLAY_INIT)])
    if not len(new_files.splitlines()):
      # A valid overlay already exists
      return
    else:
      cloudlog.info(".git directory changed, recreating overlay")

  cloudlog.info("preparing new safe staging area")

  params = Params()
  params.put_bool("UpdateAvailable", False, block=True)
  set_consistent_flag(False)
  dismount_overlay()
  run(["sudo", "rm", "-rf", STAGING_ROOT])
  if os.path.isdir(STAGING_ROOT):
    shutil.rmtree(STAGING_ROOT)

  for dirname in [STAGING_ROOT, OVERLAY_UPPER, OVERLAY_METADATA, OVERLAY_MERGED]:
    os.mkdir(dirname, 0o755)

  if os.lstat(BASEDIR).st_dev != os.lstat(OVERLAY_MERGED).st_dev:
    raise RuntimeError("base and overlay merge directories are on different filesystems; not valid for overlay FS!")

  # Leave a timestamped canary in BASEDIR to check at startup. The device clock
  # should be correct by the time we get here. If the init file disappears, or
  # critical mtimes in BASEDIR are newer than .overlay_init, continue.sh can
  # assume that BASEDIR has used for local development or otherwise modified,
  # and skips the update activation attempt.
  consistent_file = Path(os.path.join(BASEDIR, ".overlay_consistent"))
  if consistent_file.is_file():
    consistent_file.unlink()
  OVERLAY_INIT.touch()

  os.sync()
  mount_overlay()

  git_diff = run(["git", "diff", "--submodule=diff"], OVERLAY_MERGED)
  params.put("GitDiff", git_diff, block=True)
  cloudlog.info(f"git diff output:\n{git_diff}")


def mount_overlay() -> None:
  overlay_opts = f"lowerdir={BASEDIR},upperdir={OVERLAY_UPPER},workdir={OVERLAY_METADATA}"

  mount_cmd = ["mount", "-t", "overlay", "-o", overlay_opts, "none", OVERLAY_MERGED]
  run(["sudo"] + mount_cmd)
  run(["sudo", "chmod", "755", os.path.join(OVERLAY_METADATA, "work")])


REBUILD_AFTER_FETCHES = 3


def rebuild_overlay_keep_staged() -> None:
  """reviewfix2pnw: a new overlay, for one whose .git may be damaged (a stale lock file, a broken object). FINALIZED does not depend on
  it, so the staged update stays. OVERLAY_INIT stays as it is: launch_chffrplus.sh compares BASEDIR/.git with its time, and
  init_overlay() did the same earlier in this pass."""
  dismount_overlay()
  dirs = [OVERLAY_UPPER, OVERLAY_METADATA, OVERLAY_MERGED]
  run(["sudo", "rm", "-rf", *dirs])
  for dirname in dirs:
    os.mkdir(dirname, 0o755)
  mount_overlay()


# updlfs2pnw: git options for every command that writes the work tree: the LFS smudge filter OFF. The smudge filter
# passes a whole object through git's memory (the 3X ran out of memory on a 60.9 MB model); LFS files are written by
# `git lfs pull` / `git lfs checkout` instead, which stream to disk.
NOLFS = ["-c", "filter.lfs.smudge=", "-c", "filter.lfs.process=", "-c", "filter.lfs.required=false", "-c", "core.hooksPath=/dev/null"]
# For `git lfs pull` / `git lfs checkout`: without the LFS filter in git's config they print "Git LFS is not installed",
# skip writing the files and still exit 0. Passing it here makes them work whatever the device's git config is.
LFS_ON = ["-c", "filter.lfs.clean=git-lfs clean -- %f", "-c", "filter.lfs.smudge=git-lfs smudge -- %f",
          "-c", "filter.lfs.process=git-lfs filter-process", "-c", "filter.lfs.required=true"]


def _lfs_setting(path: str, key: str) -> str:
  """A git-lfs setting as git-lfs reads it: git config first, else the tree's .lfsconfig; one value, the last one
  wins (checked with git-lfs 3.7.1: of two fetchexclude lines only the second applies). "" when unset."""
  sources = [["git", "config", "--get", key]]
  if os.path.exists(os.path.join(path, ".lfsconfig")):
    sources.append(["git", "config", "-f", ".lfsconfig", "--get", key])
  for cmd in sources:
    try:
      return run(cmd, path).strip()
    except subprocess.CalledProcessError as e:
      if e.returncode != 1:  # 1 = key not set
        raise
  return ""


def lfs_fetch_skipped(path: str) -> set[str]:
  """Files that `git lfs pull` leaves as pointers on purpose (lfs.fetchinclude / lfs.fetchexclude), matched by
  git-lfs itself (`git lfs ls-files --include/--exclude` uses the same path filter as the fetch)."""
  include, exclude = _lfs_setting(path, "lfs.fetchinclude"), _lfs_setting(path, "lfs.fetchexclude")
  if not include and not exclude:
    return set()
  all_files = set(run(["git", *LFS_ON, "lfs", "ls-files", "-n"], path).splitlines())
  flt = ([f"--include={include}"] if include else []) + ([f"--exclude={exclude}"] if exclude else [])
  return all_files - set(run(["git", *LFS_ON, "lfs", "ls-files", "-n", *flt], path).splitlines())


def _file_hash(path: str, h) -> str:
  with open(path, "rb") as fh:  # 1 MB chunks: a 70 MB model must not be read into memory at once
    for chunk in iter(lambda: fh.read(1 << 20), b""):
      h.update(chunk)
  return h.hexdigest()


def check_lfs_files(path: str) -> int:
  """updlfs2pnw: every filter=lfs file of the staged tree must be its real object: size and sha256 of its LFS pointer
  in git (a file whose git blob is not a pointer must equal that blob). A ~130 byte pointer left by a skipped or failed
  LFS download would fail only later: a model in the build on the next boot, a .so or a sound at run time. Files
  matching the tree's lfs.fetchexclude may stay pointers. Raises if anything is wrong, or if no LFS file is found
  at all (that means the check could not see the tree), so the update fails and the device stays on its version.
  Returns the number of files checked."""
  t = time.monotonic()
  entries = []
  for item in run(["git", "ls-files", "-s", "-z", ":(attr:filter=lfs)"], path).split("\0"):
    if item:
      meta, f = item.split("\t", 1)
      mode, sha = meta.split()[:2]
      entries.append((mode, sha, f))
  if not entries:
    raise RuntimeError("updated: no filter=lfs files found in the staged tree, the LFS check cannot run")
  cat = subprocess.run(["git", "cat-file", "--batch"], cwd=path, input="".join(f"{sha}\n" for _, sha, _ in entries).encode(),
                       capture_output=True)
  if cat.returncode != 0:  # stderr apart from the blobs, but in the error: LastUpdateException shows it
    raise RuntimeError(f"updated: git cat-file --batch failed ({cat.returncode}): {cat.stderr.decode(errors='replace')}")
  batch = cat.stdout
  skipped = lfs_fetch_skipped(path)
  pos, n_real, excluded = 0, 0, []
  for mode, sha, f in entries:
    header_end = batch.index(b"\n", pos)
    size = int(batch[pos:header_end].split()[2])
    blob = batch[header_end + 1:header_end + 1 + size]
    pos = header_end + 1 + size + 1
    real = os.path.join(path, f)
    if mode == "120000":  # a symlink: git stores the link target
      if os.readlink(real).encode() != blob:
        raise RuntimeError(f"updated: {f} (symlink, LFS attribute) points elsewhere than in git")
      continue
    file_size = os.path.getsize(real)
    if not blob.startswith(b"version https://git-lfs"):  # committed as a plain file: must equal the blob
      if _file_hash(real, hashlib.sha1(b"blob %d\0" % file_size)) != sha:
        raise RuntimeError(f"updated: {f} (plain blob, LFS attribute) differs from git")
      continue
    pointer = dict(line.split(" ", 1) for line in blob.decode().splitlines() if " " in line)
    want_size, want_oid = int(pointer["size"]), pointer["oid"].removeprefix("sha256:")
    if f in skipped and file_size == len(blob) and _file_hash(real, hashlib.sha1()) == \
       hashlib.sha1(blob).hexdigest():
      excluded.append(f)
      continue
    if file_size != want_size:
      raise RuntimeError(f"updated: {f} in the staged tree is {file_size} bytes, expected {want_size} (LFS pointer, not downloaded?)")
    if _file_hash(real, hashlib.sha256()) != want_oid:
      raise RuntimeError(f"updated: {f} in the staged tree has the wrong sha256, expected {want_oid}")
    n_real += 1
  n_plain = len(entries) - n_real - len(excluded)
  cloudlog.info(f"updated: LFS check passed: {n_real} real, {n_plain} plain, {len(excluded)} excluded pointers {excluded}, {time.monotonic() - t:.2f} s")
  return len(entries)


def finalize_update() -> None:
  """Take the current OverlayFS merged view and finalize a copy outside of
  OverlayFS, ready to be swapped-in at BASEDIR. Copy using shutil.copytree"""

  # Remove the update ready flag and any old updates
  cloudlog.info("creating finalized version of the overlay")
  set_consistent_flag(False)

  # Copy the merged overlay view and set the update ready flag
  if os.path.exists(FINALIZED):
    shutil.rmtree(FINALIZED)
  shutil.copytree(OVERLAY_MERGED, FINALIZED, symlinks=True)

  # updlfs2pnw: LFS smudge off here too. copytree changes stat data, so git may re-check LFS files: with the smudge
  # on it would pass a whole object through memory. NOLFS (empty process=) also turns the clean filter off, so a
  # racy entry looks modified and reset writes the POINTER (installed git-lfs or not). `git lfs checkout` then writes the real files from the
  # local LFS store (no download), and check_lfs_files() fails the update if anything is still wrong.
  run(["git", *NOLFS, "reset", "--hard"], FINALIZED)
  run(["git", "submodule", "foreach", "--recursive", "git", "reset", "--hard"], FINALIZED)
  run(["git", *LFS_ON, "lfs", "checkout"], FINALIZED)
  check_lfs_files(FINALIZED)  # before the consistent flag, so a pointer is never staged as an update

  cloudlog.info("Starting git cleanup in finalized update")
  t = time.monotonic()
  try:
    run(["git", "gc"], FINALIZED)
    run(["git", "lfs", "prune"], FINALIZED)
    cloudlog.event("Done git cleanup", duration=time.monotonic() - t)
  except subprocess.CalledProcessError:
    cloudlog.exception(f"Failed git cleanup, took {time.monotonic() - t:.3f} s")

  set_consistent_flag(True)
  cloudlog.info("done finalizing overlay")


def handle_agnos_update() -> None:
  from openpilot.common.hardware.comma.agnos import flash_agnos_update, get_target_slot_number

  cur_version = HARDWARE.get_os_version()
  updated_version = run(["bash", "-c", r"unset AGNOS_VERSION && source launch_env.sh && \
                          echo -n $AGNOS_VERSION"], OVERLAY_MERGED).strip()

  cloudlog.info(f"AGNOS version check: {cur_version} vs {updated_version}")
  if cur_version == updated_version:
    return

  # prevent an openpilot getting swapped in with a mismatched or partially downloaded agnos
  set_consistent_flag(False)

  cloudlog.info(f"Beginning background installation for AGNOS {updated_version}")

  manifest_path = os.path.join(OVERLAY_MERGED, "openpilot/system/hardware/comma/agnos.json")
  if not os.path.isfile(manifest_path):  # releases before the openpilot/ move
    manifest_path = os.path.join(OVERLAY_MERGED, "system/hardware/tici/agnos.json")
  target_slot_number = get_target_slot_number()
  flash_agnos_update(manifest_path, target_slot_number, cloudlog)


class Updater:
  def __init__(self):
    self.params = Params()
    self.branches = defaultdict(str)
    self._has_internet: bool = False
    self.local_failure = False  # ownerfix2pnw: the pass failed before any network step; alert without has_internet

  @property
  def has_internet(self) -> bool:
    return self._has_internet

  @property
  def target_branch(self) -> str:
    b: str | None = self.params.get("UpdaterTargetBranch")
    if b is None:
      b = self.get_branch(BASEDIR)
    b = {
      ("tizi", "release3"): "release-tizi",
      ("tizi", "release3-staging"): "release-tizi-staging",
      ("mici", "release3"): "release-mici",
      ("mici", "release3-staging"): "release-mici-staging",
    }.get((HARDWARE.get_device_type(), b), b)
    return b

  @property
  def update_ready(self) -> bool:
    consistent_file = Path(os.path.join(FINALIZED, ".overlay_consistent"))
    # ownerfix2pnw (review): launch_chffrplus.sh installs only with OVERLAY_INIT present, so never offer it without
    if consistent_file.is_file() and OVERLAY_INIT.is_file():
      hash_mismatch = self.get_commit_hash(BASEDIR) != self.branches[self.target_branch]
      branch_mismatch = self.get_branch(BASEDIR) != self.target_branch
      on_target_branch = self.get_branch(FINALIZED) == self.target_branch
      return ((hash_mismatch or branch_mismatch) and on_target_branch)
    return False

  @property
  def update_available(self) -> bool:
    if os.path.isdir(OVERLAY_MERGED) and len(self.branches) > 0:
      hash_mismatch = self.get_commit_hash(OVERLAY_MERGED) != self.branches[self.target_branch]
      branch_mismatch = self.get_branch(OVERLAY_MERGED) != self.target_branch
      return hash_mismatch or branch_mismatch
    return False

  @property
  def fetch_needed(self) -> bool:
    """False when the target commit is installed or staged already. A fetch then builds the same tree again (~1 GB of
    writes, in a drive too), and it withdraws the staged update first, so a lost link would destroy it."""
    if self.update_available:
      return True
    installed = self.get_commit_hash(BASEDIR) == self.branches[self.target_branch] and self.get_branch(BASEDIR) == self.target_branch
    return not (installed or self.update_ready)

  @property
  def keep_staged(self) -> bool:
    """The staged update may stay when the fetch of a newer commit fails. Not if it is for another branch, or if the branch went back to an
    older commit: the next boot would install it. A tip that FINALIZED does not know is taken as newer."""
    tip = self.branches[self.target_branch]
    if not tip or not self.update_ready:
      return False
    try:
      run(["git", "merge-base", "--is-ancestor", tip, "HEAD"], FINALIZED)
    except subprocess.CalledProcessError:   # 1: not older, 128: unknown here
      return True
    cloudlog.warning(f"updated: {self.target_branch} went back to {tip[:7]}, the staged update is withdrawn if the fetch fails")
    return False

  def get_branch(self, path: str) -> str:
    return run(["git", "rev-parse", "--abbrev-ref", "HEAD"], path).rstrip()

  def get_commit_hash(self, path: str = OVERLAY_MERGED) -> str:
    return run(["git", "rev-parse", "HEAD"], path).rstrip()

  def set_params(self, update_success: bool, failed_count: int, exception: str | None) -> None:
    self.params.put("UpdateFailedCount", failed_count, block=True)
    self.params.put("UpdaterTargetBranch", self.target_branch, block=True)

    self.params.put_bool("UpdaterFetchAvailable", self.update_available, block=True)
    if len(self.branches):
      self.params.put("UpdaterAvailableBranches", ','.join(self.branches.keys()), block=True)

    last_uptime_onroad = self.params.get("UptimeOnroad", return_default=True)
    last_route_count = self.params.get("RouteCount", return_default=True)
    if update_success:
      self.params.put("LastUpdateTime", datetime.datetime.now(datetime.UTC).replace(tzinfo=None), block=True)
      self.params.put("LastUpdateUptimeOnroad", last_uptime_onroad, block=True)
      self.params.put("LastUpdateRouteCount", last_route_count, block=True)
    else:
      last_uptime_onroad = self.params.get("LastUpdateUptimeOnroad", return_default=True)
      last_route_count = self.params.get("LastUpdateRouteCount", return_default=True)

    if exception is None:
      self.params.remove("LastUpdateException")
    else:
      self.params.put("LastUpdateException", exception, block=True)

    # Write out current and new version info
    def get_description(basedir: str) -> str:
      if not os.path.exists(basedir):
        return ""

      version = ""
      branch = ""
      commit = ""
      commit_date = ""
      try:
        branch = self.get_branch(basedir)
        commit = self.get_commit_hash(basedir)[:7]
        version_h = os.path.join(basedir, "openpilot", "common", "version.h")
        if not os.path.isfile(version_h):  # 3devpnw, before the openpilot/ move
          version_h = os.path.join(basedir, "common", "version.h")
        with open(version_h) as f:
          version = f.read().split('"')[1]

        commit_unix_ts = run(["git", "show", "-s", "--format=%ct", "HEAD"], basedir).rstrip()
        dt = datetime.datetime.fromtimestamp(int(commit_unix_ts))
        commit_date = dt.strftime("%b %d")
      except Exception:
        cloudlog.exception("updater.get_description")
      return f"{version} / {branch} / {commit} / {commit_date}"
    self.params.put("UpdaterCurrentDescription", get_description(BASEDIR), block=True)
    self.params.put("UpdaterCurrentReleaseNotes", parse_release_notes(BASEDIR), block=True)
    self.params.put("UpdaterNewDescription", get_description(FINALIZED), block=True)
    self.params.put("UpdaterNewReleaseNotes", parse_release_notes(FINALIZED), block=True)
    self.params.put_bool("UpdateAvailable", self.update_ready, block=True)

    # Handle user prompt
    for alert in ("Offroad_UpdateFailed", "Offroad_ConnectivityNeeded", "Offroad_ConnectivityNeededPrompt"):
      set_offroad_alert(alert, False)

    dt_uptime_onroad = (self.params.get("UptimeOnroad", return_default=True) - last_uptime_onroad) / (60*60)
    dt_route_count = self.params.get("RouteCount", return_default=True) - last_route_count
    # updatebackoff2pnw (Fable review): stock alerted after 16 consecutive failures, which at the flat 5 min
    # retry was 75 min. Under the fetch backoff the 16th failure comes ~17.6 h later, so a device that never
    # stays up that long would never show the alert (Rule 2). The 5th failure lands at 5+10+20+40 = 75 min.
    # updlfs2pnw: a missing git-lfs fails every pass the same way, so show it at once
    # ownerfix2pnw: a local failure (before any network step) alerts after 5 without has_internet
    if exception is not None and ((failed_count > 4 and (self.has_internet or self.local_failure))
                                  or exception.startswith(GIT_LFS_MISSING)):
      set_offroad_alert("Offroad_UpdateFailed", True, extra_text=exception)
    # ownerfix2pnw (review): not for a local failure. Offroad_ConnectivityNeeded blocks onroad, and no internet
    # would fix a failed init_overlay; Offroad_UpdateFailed (above) reports that one after 5 passes.
    elif failed_count > 0 and not self.local_failure:
      if dt_uptime_onroad > HOURS_NO_CONNECTIVITY_MAX and dt_route_count > ROUTES_NO_CONNECTIVITY_MAX:
        set_offroad_alert("Offroad_ConnectivityNeeded", True)
      elif dt_uptime_onroad > HOURS_NO_CONNECTIVITY_PROMPT and dt_route_count > ROUTES_NO_CONNECTIVITY_PROMPT:
        remaining = max(round(HOURS_NO_CONNECTIVITY_MAX - dt_uptime_onroad), 1)
        set_offroad_alert("Offroad_ConnectivityNeededPrompt", True, extra_text=f"{remaining} hour{'' if remaining == 1 else 's'}")

  def check_for_update(self) -> None:
    cloudlog.info("checking for updates")

    excluded_branches = ('release2', 'release2-staging')

    try:
      run(["git", "ls-remote", "origin", "HEAD"], OVERLAY_MERGED)
      self._has_internet = True
    except subprocess.CalledProcessError:
      self._has_internet = False

    setup_git_options(OVERLAY_MERGED)
    # reviewfix2pnw: a damaged config without a remote must not look like a lost link, which keeps the overlay (see main)
    run(["git", "config", "--get", "remote.origin.url"], OVERLAY_MERGED)
    output = run(["git", "ls-remote", "--heads"], OVERLAY_MERGED)

    self.branches.clear()
    for line in output.split('\n'):
      ls_remotes_re = r'(?P<commit_sha>\b[0-9a-f]{5,40}\b)(\s+)(refs\/heads\/)(?P<branch_name>.*$)'
      x = re.fullmatch(ls_remotes_re, line.strip())
      if x is not None and x.group('branch_name') not in excluded_branches:
        self.branches[x.group('branch_name')] = x.group('commit_sha')

    cur_branch = self.get_branch(OVERLAY_MERGED)
    cur_commit = self.get_commit_hash(OVERLAY_MERGED)
    new_branch = self.target_branch
    new_commit = self.branches[new_branch]
    if (cur_branch, cur_commit) != (new_branch, new_commit):
      cloudlog.info(f"update available, {cur_branch} ({str(cur_commit)[:7]}) -> {new_branch} ({str(new_commit)[:7]})")
    else:
      cloudlog.info(f"up to date on {cur_branch} ({str(cur_commit)[:7]})")

  def fetch_update(self) -> None:
    cloudlog.info("attempting git fetch inside staging overlay")

    self.params.put("UpdaterState", "downloading...", block=True)
    if find_git_lfs() is None:  # before anything is written: without it no LFS file can be downloaded or checked
      self.local_failure = True  # no internet would fix it; never Offroad_ConnectivityNeeded
      raise RuntimeError(f"{GIT_LFS_MISSING} on PATH or at {VENV_GIT_LFS}; updates cannot install")

    setup_git_options(OVERLAY_MERGED)

    run(["git", "config", "--replace-all", "remote.origin.fetch", "+refs/heads/*:refs/remotes/origin/*"], OVERLAY_MERGED)

    branch = self.target_branch
    git_fetch_output = run(["git", "fetch", "origin", branch], OVERLAY_MERGED)

    # Only now withdraw the older staged update: `git fetch` does not touch it, and it is the step that a lost link stops
    # TODO: cleanly interrupt this and invalidate old update
    set_consistent_flag(False)
    self.params.put_bool("UpdateAvailable", False, block=True)
    cloudlog.info("git fetch success: %s", git_fetch_output)

    cloudlog.info("git reset in progress")
    # updlfs2pnw (as openpilot 1.0): check out with the LFS smudge filter OFF (NOLFS), then `git lfs pull` below,
    # which writes to disk directly and reads the .lfsconfig of the NEW tree. check_lfs_files() in finalize_update()
    # fails the update if a pointer is left.
    cmds = [
      ["git", *NOLFS, "checkout", "--force", "--no-recurse-submodules", "-B", branch, "FETCH_HEAD"],
      ["git", "branch", "--set-upstream-to", f"origin/{branch}"],
      ["git", *NOLFS, "reset", "--hard"],
      ["git", "clean", "-xdff"],
      ["git", "submodule", "sync"],
      ["git", "submodule", "update", "--init", "--recursive"],
      ["git", "submodule", "foreach", "--recursive", "git", "reset", "--hard"],
    ]
    r = [run(cmd, OVERLAY_MERGED) for cmd in cmds]
    cloudlog.info("git reset success: %s", '\n'.join(r))
    cloudlog.info("git lfs pull: %s", run(["git", *LFS_ON, "lfs", "pull"], OVERLAY_MERGED))

    # TODO: show agnos download progress
    if AGNOS:
      handle_agnos_update()

    # Create the finalized, ready-to-swap update
    self.params.put("UpdaterState", "finalizing update...", block=True)
    finalize_update()
    cloudlog.info("finalize success!")


def main() -> None:
  params = Params()

  # location2pnw: DisableUpdates is now honored LIVE inside the update loop below (it used to exit(0) here,
  # which killed the updater process -> un-pausing "Pause Updates" required a reboot to re-enable updates
  # and the software fields stayed blank). The process now always runs; while paused it just idles, and
  # un-pausing resumes within ~1 min with no reboot. While paused it never fetches/finalizes, so manual
  # deploys stay safe.

  with open(LOCK_FILE, 'w') as ov_lock_fd:
    try:
      fcntl.flock(ov_lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError as e:
      raise RuntimeError("couldn't get overlay lock; is another instance running?") from e

    # We also run onroad. nice 19 also gives the lowest best-effort io priority (7), for git and git-lfs too
    os.nice(19)

    # Check if we just performed an update
    if Path(os.path.join(STAGING_ROOT, "old_openpilot")).is_dir():
      cloudlog.event("update installed")

    if not params.get("InstallDate"):
      t = datetime.datetime.now(datetime.UTC).replace(tzinfo=None)
      params.put("InstallDate", t, block=True)

    updater = Updater()
    update_failed_count = 0 # TODO: Load from param?
    failed_fetch_count = 0  # updatebackoff2pnw: consecutive passes whose FETCH raised; sets the retry backoff
    wait_helper = WaitTimeHelper()

    # invalidate old finalized update
    set_consistent_flag(False)

    # set initial state
    params.put("UpdaterState", "idle", block=True)

    # Run the update loop
    first_run = True
    while True:
      wait_helper.ready_event.clear()

      # location2pnw: honor Pause Updates live — idle while paused, resume on un-pause (~1 min, no reboot).
      if params.get_bool("DisableUpdates"):
        params.put("UpdaterState", "updates paused", block=True)
        wait_helper.sleep(60)
        continue

      # Attempt an update
      exception = None
      fetch_started = False
      keep_staged = False
      # ownerfix2pnw (review): a pass that fails before the count above (init_overlay, the ownership repair) was
      # recorded as a success: UpdateFailedCount=0, LastUpdateTime=now. Such a failure is local, not a network one.
      counted = False
      try:
        # TODO: reuse overlay from previous updated instance if it looks clean
        init_overlay()

        # ensure we have some params written soon after startup
        updater.set_params(False, update_failed_count, exception)

        if not system_time_valid() or first_run:
          first_run = False
          wait_helper.sleep(60)
          continue

        update_failed_count += 1
        counted = True
        # ownerfix2pnw (Carbon review): cleared only here, after the pre-check set_params() above, so the last
        # pass's local failure cannot reach the Offroad_ConnectivityNeeded branch there (it blocks onroad)
        updater.local_failure = False

        # check for update
        params.put("UpdaterState", "checking...", block=True)
        updater.check_for_update()

        # download update
        # updatemetered2pnw: code updates go over ANY link, metered included (driver directive 2026-07-11,
        # reaffirmed 2026-09-13). Stock skipped the automatic fetch whenever NetworkMetered was set and the
        # last fetch was under 3 days old, so on its metered Starlink the truck sat on stale code for up to
        # 3 days unless someone sent a SIGHUP. The metered gate is for drive-data uploads only (system/loggerd/uploader.py).
        user_requested_fetch = wait_helper.user_request == UserRequest.FETCH
        if wait_helper.user_request == UserRequest.CHECK:
          cloudlog.info("skipping fetch, only checking")
        elif not updater.fetch_needed:
          cloudlog.info("skipping fetch, the target commit is installed or staged")
        else:
          # Rule 2: say which link the fetch is spending, on every fetch, so "metered" is never a guess.
          network_type = HARDWARE.get_network_type()
          cloudlog.event("updated: fetching update", metered=params.get_bool("NetworkMetered"),
                         network_type=NETWORK_TYPE_NAMES.get(network_type, network_type), user_requested=user_requested_fetch)
          keep_staged = updater.keep_staged  # here: the except below must not run git
          fetch_started = True
          if keep_staged and failed_fetch_count > 0 and failed_fetch_count % REBUILD_AFTER_FETCHES == 0:
            # `git ls-remote` works, `git fetch` does not: a weak link, or a damaged overlay, which only a new one heals
            cloudlog.event("updated: rebuilding overlay after failed fetches, staged update kept", failed_fetches=failed_fetch_count)
            rebuild_overlay_keep_staged()
          updater.fetch_update()
          write_time_to_param(params, "UpdaterLastFetchTime")
        update_failed_count = 0
      except subprocess.CalledProcessError as e:
        cloudlog.event(
          "update process failed",
          cmd=e.cmd,
          output=e.output,
          returncode=e.returncode
        )
        exception = f"command failed: {e.cmd}\n{e.output}"
        if not counted:
          update_failed_count += 1
          updater.local_failure = True
        # keepstaged2pnw: stock unlinked OVERLAY_INIT on EVERY failure, so the next pass's init_overlay() ran
        # `rm -rf STAGING_ROOT`, deleting a finalized update that was waiting for the next reboot, and the device
        # downloaded the git pack, the LFS objects and any AGNOS image again. `git ls-remote` fails when the link
        # is offline or behind a captive portal. It is a read-only remote query that only check_for_update() runs,
        # before fetch_update() writes anything, so the overlay and the finalized update are kept. Every other
        # failure invalidates as stock: init_overlay, a `git config`/`rev-parse` error (a broken overlay, which the
        # rebuild heals) and anything in fetch, AGNOS or finalize, where the overlay may be half-written. Keeping
        # cannot mark a partial update consistent: only a completed finalize_update() creates .overlay_consistent,
        # and fetch_update() removes it before it writes the work tree.
        # reviewfix2pnw: a failed `git fetch` keeps an older staged update too, if it is still one to install. A staged
        # update of another branch, or of a commit that the branch took back, must go: the next boot would install it. A
        # damaged overlay fails here too, so every REBUILD_AFTER_FETCHES failed fetches build the overlay again.
        if e.cmd[:2] == ["git", "ls-remote"] or (e.cmd[:2] == ["git", "fetch"] and keep_staged):
          cloudlog.event("updated: kept staged update after a check failure", cmd=e.cmd)
        else:
          cloudlog.event("updated: invalidated overlay after update failure", cmd=e.cmd, fetch_started=fetch_started)
          invalidate_overlay()
      except Exception as e:
        cloudlog.exception("uncaught updated exception, shouldn't happen")
        exception = str(e)
        if not counted:
          update_failed_count += 1
          updater.local_failure = True
        cloudlog.event("updated: invalidated overlay after update failure", cmd=None, fetch_started=fetch_started)
        invalidate_overlay()

      try:
        params.put("UpdaterState", "idle", block=True)
        update_successful = (update_failed_count == 0)
        updater.set_params(update_successful, update_failed_count, exception)
      except Exception:
        cloudlog.exception("uncaught updated exception while setting params, shouldn't happen")

      # infrequent attempts if we successfully updated recently
      # updatebackoff2pnw: a fetch that dies mid-download unlinks OVERLAY_INIT, so the next pass wipes the
      # staging overlay and re-downloads the git pack, every changed LFS object and any AGNOS image. Retrying
      # that at a flat 5 min is up to 288 full downloads a day on a metered link. Consecutive failed FETCHES
      # back off 5, 10, 20, 40, 80 min, capped at the normal 1.5 h interval, so a failing device never polls
      # less often than a healthy one. A pass that failed before fetching (offline: `git ls-remote` raised)
      # downloaded nothing and keeps the 5 min retry, so returning connectivity is noticed quickly; it leaves
      # the backoff level alone. Any successful pass resets it. SIGHUP still wakes this sleep immediately.
      prev_failed_fetch_count = failed_fetch_count
      if update_failed_count == 0:
        failed_fetch_count = 0
        wait = 1.5*60*60
      elif fetch_started:
        failed_fetch_count += 1
        wait = min(5*60 * 2**(failed_fetch_count - 1), 1.5*60*60)
      else:
        wait = 5*60
      if failed_fetch_count != prev_failed_fetch_count:
        cloudlog.event("updated: fetch retry backoff", failed_fetches=failed_fetch_count, retry_in_s=wait)
      wait_helper.user_request = UserRequest.NONE
      wait_helper.sleep(wait)


if __name__ == "__main__":
  main()
