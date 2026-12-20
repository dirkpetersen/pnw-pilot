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
