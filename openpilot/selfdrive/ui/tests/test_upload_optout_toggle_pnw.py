"""uploadsdefault3pnw: the "Disable Uploads" row. The state is in its title, with the files that wait or the refusal of the server."""
import inspect
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.ui.layouts.settings import toggles as T


@pytest.mark.parametrize("disabled, waiting, err, text", [
  (False, 7, None, "uploads on"), (None, None, None, "uploads on"), (False, None, "HTTP 401", "uploads on, server refused (HTTP 401)"),
  (False, None, "HTTP 500", "uploads on"), (False, None, "CLOCK", "uploads on"),
  (True, None, "HTTP 401", "uploads off"), (True, 0, None, "uploads off"), (True, 7, None, "uploads off, 7 files wait")])
def test_state_text(disabled, waiting, err, text):
  values = {"DisableUploads": disabled, "UploadsWaiting": waiting, "LastUploadError": err}
  row = SimpleNamespace(_params=SimpleNamespace(get=values.get), _uploads_read_at=-1e9)
  assert T.TogglesLayout._uploads_text(row) == text


def test_the_row_is_an_opt_out_on_every_car_and_names_the_server():
  init = inspect.getsource(T.TogglesLayout.__init__)
  block = init[(i := init.index('"DisableUploads": (')):init.index("\n      ),", i)]
  assert "self._uploads_text()" in block and block.rstrip().rstrip(",").endswith("False")   # no restart
  assert "DisableUploads" not in T.CAR_GATED
  text = T.DESCRIPTIONS["DisableUploads"]
  assert "Turn this ON to stop" in text and "enrolled" in text and "private server of the developer of PNW Pilot" in text and "position" in text
