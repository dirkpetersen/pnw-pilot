import sys
from pathlib import Path

from openpilot.system.hardware import AGNOS

MODELS_DIR = Path(__file__).resolve().parent / 'models'


def modeld_pkl_path():
  return MODELS_DIR / 'driving_tinygrad.pkl'

def load_oob(path):
  # scarab2pnw: openpilot 1.0 loader without the Chestnut (USB GPU) path. A missing or broken pkl raises.
  from tinygrad import Context
  device = 'QCOM' if AGNOS else 'METAL' if sys.platform == 'darwin' else 'CPU:LLVM'
  with Context(DEV=device):
    from tinygrad_repo.examples.openpilot.helpers import load_pickle
    return load_pickle(path, out_of_band=True)


MAX_NONFINITE_FRAMES = 20  # scarab2pnw: ~1 s at 20 Hz


class NonFiniteGuard:
  """scarab2pnw: a model frame with a NaN/inf output is dropped as invalid and logged; a run of them raises.

  One bad frame must not take the process down: modeld and dmonitoringmodeld have no restart_if_crash, so a
  raise keeps openpilot out until an ignition cycle. A cause that stays for MAX_NONFINITE_FRAMES still raises.
  """
  def __init__(self, name: str, limit: int = MAX_NONFINITE_FRAMES):
    self.name, self.limit = name, limit
    self.count = 0  # bad frames in a row
    self.total = 0

  def ok(self, *arrays) -> bool:
    import numpy as np
    from openpilot.common.swaglog import cloudlog
    bad = sum(int(np.count_nonzero(~np.isfinite(a))) for a in arrays)
    if bad == 0:
      if self.count:
        cloudlog.warning(f"{self.name}: model output finite again after {self.count} bad frames ({self.total} total)")
      self.count = 0
      return True
    self.count += 1
    self.total += 1
    cloudlog.error(f"{self.name}: model output not finite ({bad} values), frame invalid, {self.count} in a row, {self.total} total")
    if self.count >= self.limit:
      raise RuntimeError(f"{self.name}: model output not finite for {self.count} frames in a row")
    return False
