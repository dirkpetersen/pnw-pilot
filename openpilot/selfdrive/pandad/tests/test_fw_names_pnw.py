"""pandad (C++) compares a panda's signature with the files that the panda build makes. A wrong name there refuses a good panda."""
import re
from pathlib import Path

from openpilot.selfdrive.pandad import pandad
from panda.python.constants import McuType


def test_up_to_date_reads_the_built_firmware_files():
  src = (Path(pandad.__file__).parent / "panda.cc").read_text()
  body = src[src.index("bool Panda::up_to_date()"):]
  names = re.findall(r'"([^"]+\.signed)"', body[:body.index("\n}\n")])
  assert sorted(names) == sorted(mcu.config.app_fn for mcu in McuType)
