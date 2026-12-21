# paramsrace2pnw: ported from bluepilot ef12df61f1 (#746).
"""A non-blocking params write is never lost, and freeing a Params object after it never aborts.

The old Params::putNonBlocking started a writer thread only when the last one had finished. A write queued after the
writer's last look at the queue, but before its thread ended, was never saved, and ~Params() then aborted the process
on assert(queue.empty()). An abort kills the process, so the loop runs in child processes, several at once.
The params live on tmpfs so a write takes about as long as on the device (well under 1 ms); on a laptop disk fsync
takes ~20 ms and the race window is almost never hit.
"""
import subprocess
import sys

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
