#!/usr/bin/env python3
"""
mapd2pnw: installs and starts the pfeiferj `mapd` binary.

The binary is ~20 MB and NOT in git. `mapd_release.json` at the repo root pins url + version + sha256; ensure_mapd()
downloads it into MAPD_BINARY, outside the git tree so an update's `git clean` cannot delete it.

port0113: mapd writes its reader slots straight into msgq's shared memory, so its reader count MUST be the one of this
tree's msgq (25). The mapd of 3devpnw (/data/mapd/mapd, v2.3.1, 15 readers) would write at wrong places in live queues
such as modelV2 and selfdriveState. Therefore:
 - this branch has its OWN file name; /data/mapd/mapd stays as it is, for the way back to 3devpnw;
 - mapd is started ONLY through run_mapd() (MAPD_CMD), which tests the sha256 before each start, refuses loudly and then
   downloads the pinned file, so a new pin starts without a reboot;
 - the 15-reader builds in `refused_sha256` never start, also not with the override flag.

  PYTHONPATH=/data/openpilot:/data/openpilot/opendbc_repo /usr/local/venv/bin/python3 -m openpilot.system.mapd.installer
    [--check]   # status, no download
    [--run]     # test the checksum, download until it is right, then become mapd (how manager and mapd_configd start it)
"""
from __future__ import annotations

import hashlib
import json
import os
import sys
import time
import urllib.request

from openpilot.common.realtime import set_core_affinity
from openpilot.common.swaglog import cloudlog

# openpilot/system/mapd/installer.py -> up 4 = repo root. realpath() because openpilot/ can be reached through a symlink.
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__)))))
MAPD_RELEASE_CONFIG = os.path.join(REPO_ROOT, "mapd_release.json")

MAPD_PERSIST_DIR = "/data/mapd"
MAPD_FILE = "mapd-r25"   # NEVER "mapd": that is 3devpnw's 15-reader binary
if os.path.isdir("/data") and os.access("/data", os.W_OK):
  MAPD_BINARY = os.path.join(MAPD_PERSIST_DIR, MAPD_FILE)
else:
  MAPD_BINARY = os.path.join(REPO_ROOT, "openpilot", "selfdrive", MAPD_FILE)   # off-device; mapd does not run there

# The one command that starts mapd (process_config and mapd_configd's self-heal).
MAPD_CMD = [sys.executable, "-m", "openpilot.system.mapd.installer", "--run"]

# mapdpin2pnw: a hand-installed test build. `touch` this file and any executable MAPD_BINARY counts as installed, across
# reboots and updates, until the file is removed. Own name: a flag left by 3devpnw means nothing here.
MAPD_OVERRIDE_FLAG = os.path.join(MAPD_PERSIST_DIR, ".override-r25")

# mapd's stderr, because the manager and mapd_configd do not read it. A file and not a pipe: a full pipe stops mapd, and a
# pipe whose reader is gone kills it.
MAPD_LOG = "/tmp/mapd.log"
MAPD_LOG_MAX = 1 << 20


def _stderr_to_log() -> None:
  try:
    fd = os.open(MAPD_LOG, os.O_WRONLY | os.O_CREAT | os.O_TRUNC | os.O_APPEND, 0o644)   # APPEND: so that trim_log() works
    os.dup2(fd, 2)
    os.close(fd)
  except OSError as e:
    cloudlog.error(f"mapd installer: cannot write {MAPD_LOG} ({e}), the reason will not be known if mapd stops")


def last_log() -> str:
  """The end of mapd's stderr, or why there is none."""
  try:
    with open(MAPD_LOG, "rb") as f:
      f.seek(max(0, os.path.getsize(MAPD_LOG) - 2000))
      return f.read().decode(errors="replace").strip() or f"{MAPD_LOG} is empty"
  except OSError as e:
    return f"no mapd log: {e}"


def trim_log() -> None:
  """mapd_configd calls this in its loop: /tmp is in memory."""
  if os.path.exists(MAPD_LOG) and os.path.getsize(MAPD_LOG) > MAPD_LOG_MAX:
    os.truncate(MAPD_LOG, 0)


def load_release() -> dict:
  with open(MAPD_RELEASE_CONFIG) as f:
    rel = json.load(f)
  if len(rel["sha256"]) != 64 or rel["msgq_readers"] <= 0 or not rel["refused_sha256"]:
    raise ValueError(f"{MAPD_RELEASE_CONFIG}: sha256, msgq_readers and refused_sha256 are required")
  return rel


def _sha256(path: str) -> str:
  h = hashlib.sha256()
  with open(path, "rb") as f:
    for chunk in iter(lambda: f.read(1 << 20), b""):
      h.update(chunk)
  return h.hexdigest()


def override_active() -> bool:
  return os.path.exists(MAPD_OVERRIDE_FLAG) and os.path.exists(MAPD_BINARY) and os.access(MAPD_BINARY, os.X_OK)


def start_refusal(rel: dict | None = None) -> str | None:
  """Why the installed binary may not start, or None. Reads the whole file; any problem is a refusal, never a pass."""
  try:
    rel = rel or load_release()
    if not os.access(MAPD_BINARY, os.X_OK):
      return f"{MAPD_BINARY} is not installed or not executable"
    sha = _sha256(MAPD_BINARY)
  except (OSError, ValueError, KeyError, TypeError) as e:
    return f"cannot test {MAPD_BINARY}: {type(e).__name__}: {e}"
  if sha in rel["refused_sha256"]:
    return f"{MAPD_BINARY} is a 15-reader build ({sha[:12]}), it would corrupt the msgq queues of this version"
  if sha != rel["sha256"] and not override_active():
    return f"{MAPD_BINARY} has sha256 {sha[:12]}, the pinned {rel.get('version')} has {rel['sha256'][:12]}"
  return None


def run_mapd() -> None:
  """Test the checksum, download the pinned file until it is right, then exec mapd in this process (same pid, so the
  manager's signals reach it). The download was a thread of the manager: that forks its processes at the same time, and
  mapd was not started any more when a new pin came in after the manager's one start."""
  set_core_affinity([2, 3])   # upcores3pnw: all threads of mapd inherit it, away from plannerd on core 5. Refused: logged, mapd starts
  backoff = 10
  while (refusal := start_refusal()) is not None:
    msg = f"mapd NOT started: {refusal}"
    print(msg, file=sys.stderr)
    cloudlog.error(msg)
    try:
      ensure_mapd()
    except Exception as e:
      cloudlog.error(f"NO MAP DATA: {e}; next try in {backoff} s")
      time.sleep(backoff)
      backoff = min(backoff * 2, 300)   # the network comes up at some time
  # USE_MSGQ_PREFIX: otherwise gomsgq finds the /dev/shm names by a stat at start, a boot race that left mapd deaf and
  # mute for a whole drive (2026-07-06). mapd reads NUM_READERS and the queue sizes in this tree and exits with 78 if they
  # are missing or the live queues are different. QUEUE_SIZE 0 = always read them, also when a setting says a number.
  # MAPD_MSGQ_HEADER is only for v2.3.1-r25, the way back.
  env = {**os.environ, "USE_MSGQ_PREFIX": "true", "MAPD_OPENPILOT_DIR": REPO_ROOT, "MAPD_MSGQ_QUEUE_SIZE": "0",
         "MAPD_MSGQ_HEADER": os.path.join(REPO_ROOT, "msgq_repo", "msgq", "msgq.h")}
  _stderr_to_log()
  os.execve(MAPD_BINARY, [MAPD_BINARY], env)


# 2026-08-11: a forgotten override flag blocked a pin bump with no visible signal.
def override_shadows_pin(rel: dict | None = None) -> bool:
  """True when the override flag is masking a pinned release the installed binary does not match."""
  if not override_active():
    return False
  return _sha256(MAPD_BINARY) != (rel or load_release())["sha256"]


def present_status() -> str:
  """The line mapd_configd logs when the override is active. mapdlogmgr2pnw: not logged at the start of mapd or of the
  manager, because logmessaged does not run yet and the line is lost."""
  try:
    shadowed = override_shadows_pin()
    version = load_release().get("version") if shadowed else None
  except (OSError, ValueError, KeyError, TypeError) as e:
    return f"mapd installer: binary present, but it could not be compared to the pin: {e}"
  if shadowed:
    return (f"mapd installer: WARNING {MAPD_OVERRIDE_FLAG} is active and the installed binary does NOT match the pinned "
            + f"{version} -- the pin bump was IGNORED. Run `rm {MAPD_OVERRIDE_FLAG}` on the device to receive it.")
  return "mapd installer: binary present"


def is_installed(rel: dict | None = None) -> bool:
  return start_refusal(rel) is None


def ensure_mapd(retries: int = 3) -> str:
  """Download + install the pinned mapd binary if missing/stale. Returns its path.

  Atomic (download to a temp file in the same dir, sha-verify, chmod, rename) so a
  killed download or dropped link never leaves a half-written executable in place.
  """
  rel = load_release()
  dest = MAPD_BINARY
  expected = rel["sha256"]

  if is_installed(rel):
    if override_shadows_pin(rel):
      warning = present_status()
      print(warning)
      cloudlog.warning(warning)
    return dest

  os.makedirs(os.path.dirname(dest), exist_ok=True)
  url = rel["url"]
  if not url:
    msg = f"mapd installer: NO MAP DATA, {rel.get('version')} has no download url yet: copy it to {dest} by hand ({start_refusal(rel)})"
    cloudlog.error(msg)
    raise RuntimeError(msg)
  # Static temp name (not mkstemp): a download hard-killed mid-flight (ignition off,
  # reboot) leaves at most ONE stale temp that the next run simply overwrites — no
  # accumulating 20 MB orphans. os.replace() onto dest is still atomic.
  tmp = dest + ".download"
  last_err: Exception | None = None
  for attempt in range(1, retries + 1):
    try:
      req = urllib.request.Request(url, headers={"User-Agent": "pnw-mapd-installer"})
      with urllib.request.urlopen(req, timeout=60) as r, open(tmp, "wb") as out:
        while True:
          buf = r.read(1 << 20)
          if not buf:
            break
          out.write(buf)
      got = _sha256(tmp)
      if got != expected:
        raise ValueError(f"sha256 mismatch for mapd {rel.get('version')}: expected {expected}, got {got}")
      os.chmod(tmp, 0o755)
      os.replace(tmp, dest)
      print(f"mapd installer: installed {rel.get('version')} -> {dest} (sha256 {got[:12]}…)")
      return dest
    except Exception as e:
      last_err = e
      print(f"mapd installer: attempt {attempt}/{retries} failed: {e}")
  if os.path.exists(tmp):
    try:
      os.remove(tmp)
    except OSError as e:
      print(f"mapd installer: cannot remove {tmp}: {e}")
  raise RuntimeError(f"mapd installer: failed to download {url}: {last_err}")


def main() -> None:
  if "--run" in sys.argv:
    run_mapd()
  elif "--check" in sys.argv:
    print(f"mapd {load_release().get('version')} dest={MAPD_BINARY} override_active={override_active()} "
          + f"may_start={start_refusal() or 'yes'}\n{present_status() if os.path.exists(MAPD_BINARY) else 'no binary'}")
  else:
    ensure_mapd()


if __name__ == "__main__":
  main()
