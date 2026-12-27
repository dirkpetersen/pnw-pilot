import sys
import time
from collections import deque
from pathlib import Path

from openpilot.common.hardware import AGNOS
from openpilot.common.hardware.usb import CHESTNUT_USB_PRODUCT, USB_DEVICES_PATH, is_chestnut_usb_id

MODELS_DIR = Path(__file__).resolve().parent / 'models'


def modeld_pkl_path(chestnut: bool):
  prefix = 'big_' if chestnut else ''
  return MODELS_DIR / f'{prefix}driving_tinygrad.pkl'

def load_oob(path, chestnut=False):
  from tinygrad import Context
  device = 'USB+AMD:LLVM' if chestnut else 'QCOM' if AGNOS else 'METAL' if sys.platform == 'darwin' else 'CPU:LLVM'
  with Context(DEV=device):
    from tinygrad_repo.examples.openpilot.helpers import load_pickle
    return load_pickle(path, out_of_band=True)

def chestnut_present() -> bool:
  for d in USB_DEVICES_PATH.glob("*"):
    try:
      usb_id = (int((d / "idVendor").read_text(), 16), int((d / "idProduct").read_text(), 16))
      product = (d / "product").read_text().strip()
      if is_chestnut_usb_id(*usb_id) and product == CHESTNUT_USB_PRODUCT:
        return True
    except Exception:
      pass
  return False

def wait_for_chestnut(timeout: float = 10.) -> None:
  # the cable is detected before chestnut enumerates
  st = time.monotonic()
  while not chestnut_present():
    if time.monotonic() - st > timeout:
      raise TimeoutError("chestnut did not enumerate")
    time.sleep(0.1)

def chestnut_compiled() -> bool:
  """port0113: the one switch of comma's big model on a Chestnut (USB GPU). It stays False in this fork: its model files are not in our tree,
  and modeld and the UI take any cable without a USB host for a Chestnut, so a Jetlink cable or the Tesla's black panda would be one.
  Upstream has True since 6c03e6e9c2: test_chestnut_off_pnw.py fails when a merge brings that in."""
  return False


MAX_NONFINITE_FRAMES = 20  # scarab2pnw: bad frames in the last NONFINITE_WINDOW frames that raise (20 in a row = ~1 s)
NONFINITE_WINDOW = 100  # ~5 s at 20 Hz
# good frames in a row after a bad one before the output counts as valid again (~1 s). The model's history is full
# only after 36 frames (Fable, measured): frames 20-35 give 81-95 % of the full-history curvature (lat accel error
# <= 0.3 m/s^2). Kept at 20 on purpose: a longer frozen plan is worse at a curve entry or exit.
SETTLE_FRAMES = 20
MAX_EPISODES_IN_WINDOW, EPISODE_WINDOW = 3, 1200  # 3 bad episodes within ~60 s raise
MAX_EPISODES = 10  # bad episodes in the life of the process (a drive) that raise
MAX_UNSETTLED_FRAMES = 100  # ~5 s without SETTLE_FRAMES good frames in a row raise (a NaN every 6-20 frames)
MAX_TOTAL_NONFINITE = 200  # bad frames in the life of the process (a drive) that raise


class NonFiniteGuard:
  """scarab2pnw: a model frame with a NaN/inf output is dropped as invalid and logged; too many of them raise.

  One bad frame must not take the process down: manager does not start modeld and dmonitoringmodeld again, so a
  raise keeps openpilot out until an ignition cycle. `settled` is False until SETTLE_FRAMES good frames in a row
  follow a bad one; the callers keep their output invalid until then. An episode is a bad frame while settled. It
  raises on MAX_NONFINITE_FRAMES bad frames within NONFINITE_WINDOW frames, on MAX_EPISODES_IN_WINDOW episodes within
  EPISODE_WINDOW frames, on MAX_EPISODES episodes, on MAX_UNSETTLED_FRAMES frames in a row without settling, or on
  MAX_TOTAL_NONFINITE bad frames: a NaN that comes and goes would otherwise flip the car between enabled and
  softDisabling, or let it engage again after a short clean spell, for the rest of the drive.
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
    self.unsettled = 0  # frames in a row with settled False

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
      self._check_unsettled()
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
    if self.total >= MAX_TOTAL_NONFINITE:
      raise RuntimeError(f"{self.name}: model output not finite for {self.total} frames this drive")
    self._check_unsettled()
    return False

  def _check_unsettled(self) -> None:
    self.unsettled = 0 if self.settled else self.unsettled + 1
    if self.unsettled >= MAX_UNSETTLED_FRAMES:
      raise RuntimeError(f"{self.name}: model output not settled for {self.unsettled} frames ({self.total} bad this drive)")
