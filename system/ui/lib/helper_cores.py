import os

from openpilot.common.swaglog import cloudlog
from openpilot.system.hardware import TICI

HELPER_CORES = {0, 1, 2, 3}  # never offline: power save only takes 4-7


def use_helper_cores() -> None:
  """First action of a thread that the ui renderer starts. A thread inherits the renderer's single core, where a daemon
  can hold it off while it has the GIL, and so hold off the renderer."""
  if TICI:
    try:
      os.sched_setaffinity(0, HELPER_CORES)
    except OSError:
      cloudlog.exception("ui: helper cores not set")
