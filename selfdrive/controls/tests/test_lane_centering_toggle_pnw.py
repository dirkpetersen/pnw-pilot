"""lanecenter2pnw: a toggle that cannot be read switches lane centering off, and says so once."""
from openpilot.selfdrive.controls import controlsd


def test_unreadable_toggle_is_off_and_logged_once(monkeypatch):
  logged = []
  monkeypatch.setattr(controlsd.cloudlog, "exception", lambda msg, *a, **k: logged.append(msg))
  c = controlsd.Controls.__new__(controlsd.Controls)
  c.params, c._lane_centering_enabled, c._lane_centering_err_logged = None, True, False   # no params: each read raises
  for _ in range(3):
    c._lane_centering_frame = 0
    c._read_lane_centering_enabled()
    assert c._lane_centering_enabled is False
  assert len(logged) == 1
