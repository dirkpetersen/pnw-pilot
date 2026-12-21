import sys
from collections import deque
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


MAX_NONFINITE_FRAMES = 20  # scarab2pnw: bad frames in the last NONFINITE_WINDOW frames that raise (20 in a row = ~1 s)
NONFINITE_WINDOW = 100  # ~5 s at 20 Hz
SETTLE_FRAMES = 20  # good frames in a row after a bad one before the output counts as valid again (~1 s)
MAX_EPISODES_IN_WINDOW, EPISODE_WINDOW = 3, 1200  # 3 bad episodes within ~60 s raise
MAX_EPISODES = 10  # bad episodes in the life of the process (a drive) that raise


class NonFiniteGuard:
  """scarab2pnw: a model frame with a NaN/inf output is dropped as invalid and logged; too many of them raise.

  One bad frame must not take the process down: modeld and dmonitoringmodeld have no restart_if_crash, so a
  raise keeps openpilot out until an ignition cycle. `settled` is False until SETTLE_FRAMES good frames in a row
  follow a bad one; the callers keep their output invalid until then. An episode is a bad frame while settled. It
  raises on MAX_NONFINITE_FRAMES bad frames within NONFINITE_WINDOW frames, on MAX_EPISODES_IN_WINDOW episodes within
  EPISODE_WINDOW frames, or on MAX_EPISODES episodes: a NaN that comes and goes would otherwise flip the car between
  enabled and softDisabling for the rest of the drive.
  """
  def __init__(self, name: str, limit: int = MAX_NONFINITE_FRAMES, window: int = NONFINITE_WINDOW, settle: int = SETTLE_FRAMES):
    self.name, self.limit, self.settle = name, limit, settle
    self.recent: deque[bool] = deque(maxlen=window)  # True = bad frame
    self.episode_frames: deque[int] = deque()  # frame numbers where an episode started, last EPISODE_WINDOW frames
    self.frame = 0
    self.count = 0  # bad frames in a row
    self.good_run = settle  # good frames in a row
    self.total = 0
    self.episodes = 0

  @property
  def settled(self) -> bool:
    return self.good_run >= self.settle

  def ok(self, *arrays) -> bool:
    import numpy as np
    from openpilot.common.swaglog import cloudlog
    bad = sum(int(np.count_nonzero(~np.isfinite(a))) for a in arrays)
    self.frame += 1
    self.recent.append(bad > 0)
    if bad == 0:
      if self.count:
        cloudlog.warning(f"{self.name}: model output finite again after {self.count} bad frames ({self.total} total)")
      self.count = 0
      self.good_run += 1
      return True
    if self.settled:
      self.episodes += 1
      self.episode_frames.append(self.frame)
    while self.episode_frames and self.episode_frames[0] <= self.frame - EPISODE_WINDOW:
      self.episode_frames.popleft()
    self.count += 1
    self.total += 1
    self.good_run = 0
    in_window = sum(self.recent)
    seen = f"{self.count} in a row, {in_window} in the last {len(self.recent)} frames, {self.total} total, episode {self.episodes}"
    cloudlog.error(f"{self.name}: model output not finite ({bad} values), frame invalid, {seen}")
    if in_window >= self.limit:
      raise RuntimeError(f"{self.name}: model output not finite for {in_window} of the last {len(self.recent)} frames")
    if len(self.episode_frames) >= MAX_EPISODES_IN_WINDOW or self.episodes >= MAX_EPISODES:
      eps = f"{len(self.episode_frames)} episodes within {EPISODE_WINDOW} frames, {self.episodes} this drive"
      raise RuntimeError(f"{self.name}: model output not finite in {eps}")
    return False
