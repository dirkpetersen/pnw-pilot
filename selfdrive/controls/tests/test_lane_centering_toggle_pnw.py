"""lanecenter2pnw: a toggle that cannot be read switches lane centering off, and says so once."""
from types import SimpleNamespace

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


def test_which_model_steers():
  """lanebig2pnw: customReserved6 for the frame of modelV2; one frame apart keeps the last answer; no message = the small model"""
  class Sm(dict):
    alive, valid = {"customReserved6": True}, {"customReserved6": True}
  c = controlsd.Controls.__new__(controlsd.Controls)
  c.big_model, c.sm = False, Sm(customReserved6=SimpleNamespace(frameId=7, big=True))
  assert c._big_model_steers(6) is False and c._big_model_steers(7) is True and c._big_model_steers(8) is True
  c.sm["customReserved6"] = SimpleNamespace(frameId=9, big=False)
  assert c._big_model_steers(8) is True and c._big_model_steers(9) is False
  for lost in ("alive", "valid"):
    c.big_model, c.sm["customReserved6"] = True, SimpleNamespace(frameId=9, big=True)
    setattr(c.sm, lost, {"customReserved6": False})
    assert c._big_model_steers(9) is False
    setattr(c.sm, lost, {"customReserved6": True})
