# paramsrace2pnw: ported from bluepilot ef12df61f1 (#746).
"""A non-blocking params write is never lost, and freeing a Params object after it never aborts.

The old Params::putNonBlocking started a writer thread only when the last one had finished. A write queued after the
writer's last look at the queue, but before its thread ended, was never saved, and ~Params() then aborted the process
on assert(queue.empty()). An abort kills the process, so the loop runs in child processes, several at once.
The params live on tmpfs so a write takes about as long as on the device (well under 1 ms); on a laptop disk fsync
takes ~20 ms and the race window is almost never hit.
"""
import os
import subprocess
import sys

import pytest

from openpilot.common.basedir import BASEDIR

CHILDREN = 4
ITERATIONS = 500

LOOP = f"""
import random, shutil, tempfile, time
from openpilot.common.params import Params

d = tempfile.mkdtemp(dir="/dev/shm")
try:
  for _ in range({ITERATIONS}):
    p = Params(d)
    p.put_bool_nonblocking("IsMetric", True)
    time.sleep(random.random() * 0.0003)
    p.put_bool_nonblocking("IsMetric", False)
    del p
    if Params(d).get_bool("IsMetric"):
      raise SystemExit("the last non-blocking write was lost")
finally:
  shutil.rmtree(d)
"""


def test_two_nonblocking_writes_then_free():
  children = [subprocess.Popen([sys.executable, "-c", LOOP], cwd=BASEDIR, stdout=subprocess.DEVNULL,
                               stderr=subprocess.PIPE, text=True) for _ in range(CHILDREN)]
  try:
    errors = [child.communicate(timeout=120)[1] for child in children]
  finally:
    for child in children:
      child.kill()
  for child, stderr in zip(children, errors, strict=True):
    assert child.returncode == 0, stderr[-2000:]


NO_THREADS = """
import os, resource, shutil, sys, tempfile
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog

warm, readonly = sys.argv[1] == "1", sys.argv[2] == "1"
d = tempfile.mkdtemp(dir="/dev/shm")
try:
  p = Params(d)
  if warm:
    cloudlog.error("warm up")  # this process now has its log socket, as a running daemon does
  if readonly:
    os.chmod(os.path.join(d, os.environ.get("OPENPILOT_PREFIX", "d")), 0o500)  # the synchronous write cannot make its temp file
  resource.setrlimit(resource.RLIMIT_NPROC, (0, 0))  # every new thread fails with EAGAIN: std::async throws
  if sys.argv[3] == "bool":
    p.put_bool_nonblocking("IsMetric", True)
  else:
    p.put_nonblocking("IsMetric", True)
  del p
  if not readonly and not Params(d).get_bool("IsMetric"):
    raise SystemExit("the write was lost when the writer thread could not start")
finally:
  os.chmod(os.path.join(d, os.environ.get("OPENPILOT_PREFIX", "d")), 0o700)
  shutil.rmtree(d)
"""


def _no_threads(warm: bool, readonly: bool, method: str = "bool") -> subprocess.CompletedProcess:
  return subprocess.run([sys.executable, "-c", NO_THREADS, str(int(warm)), str(int(readonly)), method], cwd=BASEDIR,
                        capture_output=True, text=True, timeout=60)


@pytest.mark.skipif(os.getuid() == 0, reason="RLIMIT_NPROC does not apply to root")
@pytest.mark.parametrize("method", ["bool", "str"])
@pytest.mark.parametrize("warm", [False, True])
def test_a_writer_thread_that_cannot_start_writes_synchronously(warm, method):
  r = _no_threads(warm, readonly=False, method=method)
  assert r.returncode == 0, r.stderr[-2000:]  # cold: no cloudlog attempt, which would abort in libzmq
  assert "writer thread did not start" in r.stderr  # the fallback says so (Rule 2)
  # cloudlog gets it when the process already has its log socket (its StreamHandler echoes to stderr)
  assert ("params: put_nonblocking(IsMetric): writer thread did not start, written synchronously" in r.stderr) == warm


@pytest.mark.skipif(os.getuid() == 0, reason="RLIMIT_NPROC does not apply to root, nor do file modes")
def test_a_failed_synchronous_write_says_the_value_is_lost():
  r = _no_threads(warm=True, readonly=True)
  assert r.returncode == 0, r.stderr[-2000:]
  assert "synchronous write of IsMetric FAILED" in r.stderr
  assert "synchronous write FAILED, the value is lost" in r.stderr  # and cloudlog has it
