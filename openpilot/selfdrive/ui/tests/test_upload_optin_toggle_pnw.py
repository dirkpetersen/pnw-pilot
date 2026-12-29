"""uploadoptin3pnw: the "Upload My Drives" row. The state is in its title, and it says when files wait."""
import inspect
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.ui.layouts.settings import toggles as T


@pytest.mark.parametrize("on, waiting, text", [
  (True, 7, "on"), (False, None, "off"), (False, 0, "off"), (False, 7, "off, 7 files wait"), (None, 7, "off, setting unreadable, 7 files wait")])
def test_state_text(on, waiting, text):
  row = SimpleNamespace(_params=SimpleNamespace(get=lambda k: {"UploadMyDrives": on, "UploadsWaiting": waiting}[k]), _uploads_read_at=-1e9)
  assert T.TogglesLayout._uploads_text(row) == text


def test_the_row_is_an_opt_in_on_every_car_and_names_the_server():
  init = inspect.getsource(T.TogglesLayout.__init__)
  block = init[(i := init.index('"UploadMyDrives": (')):init.index("\n      ),", i)]
  assert "self._uploads_text()" in block and block.rstrip().rstrip(",").endswith("False")   # no restart
  assert "UploadMyDrives" not in T.CAR_GATED
  text = T.DESCRIPTIONS["UploadMyDrives"]
  assert "Turn this ON to upload" in text and "private server of the developer of PNW Pilot" in text and "position" in text
