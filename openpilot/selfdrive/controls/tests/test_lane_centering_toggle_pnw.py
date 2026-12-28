"""lanecenter2pnw: a toggle that cannot be read switches lane centering off, and says so once."""
import ast
import inspect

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


def test_controlsd_gives_the_values_of_the_car_and_no_other_model():
  """lanebig2pnw: the error for the big model is off until the review findings in LANEBIG2PNW.md are fixed."""
  calls = {ast.unparse(n.func): n for n in ast.walk(ast.parse(inspect.getsource(controlsd))) if isinstance(n, ast.Call)}
  update = calls["self.lane_centering.update"]
  assert len(update.args) == 7 and not update.keywords, "other_model is the eighth"
  assert ast.unparse(calls["LaneCenteringController"]) == "LaneCenteringController(veh.lane_centering_tuning, veh.lane_centering_file)"
