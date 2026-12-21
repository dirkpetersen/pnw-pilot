"""radarvision2pnw: "RADAR: VISION ONLY" in the lower-right info box while the radar reports a fault, also when the CES box
itself is hidden (CES off). No raylib: fonts are never touched, text width is stubbed, _render is not called."""
import types

import pytest

from cereal import car
from openpilot.selfdrive.ui.onroad import ces_status as cs


class SM(dict):
  alive = None


@pytest.fixture
def ui(monkeypatch):
  rr = car.RadarData.new_message()   # stands in for radarState: same .radarErrors field
  sm = SM(radarState=types.SimpleNamespace(radarErrors=rr.errors))
  sm.alive = {'radarState': True}
  params = types.SimpleNamespace(get_bool=lambda k: False)
  monkeypatch.setattr(cs, "ui_state", types.SimpleNamespace(params=params, started=True, is_metric=False, sm=sm))
  monkeypatch.setattr(cs, "measure_text_cached", lambda font, text, fs: types.SimpleNamespace(x=100.0))
  monkeypatch.setattr(cs, "read_ces_mode", lambda params, who: 0)       # CES OFF: its own box is hidden
  monkeypatch.setattr(cs, "ces_mode_lost", lambda who: False)
  r = object.__new__(cs.CesStatusRenderer)
  r.__dict__.update(_last_poll=-1e9, _mem=None, _onroad_t0=None, _ces_enabled=False, _no_signal=False, _dump=False,
                    _st={}, _vtsc={}, _mapdl="", _fordlat={}, _steerfault_n=0, _4sig_ok=False, _last_spdlim=None, _spdlim_change_t=0.0,
                    _cached_layout=None, _card_layout=None, _radar_layout=None, _bottom_offset=0.0,
                    font=None, font_bold=None)
  return r, rr.errors, sm


def shown(r):
  """The texts _render actually draws this poll (raylib replaced by a recorder)."""
  drawn = []
  rl = types.SimpleNamespace(Rectangle=lambda *a: a, Vector2=lambda *a: a, draw_rectangle_rounded=lambda *a: None,
                             draw_circle=lambda *a: None, draw_text_ex=lambda font, text, *a: drawn.append(text))
  cs.rl, saved = rl, cs.rl
  try:
    r._last_poll = -1e9
    r._update_state()
    r._render(types.SimpleNamespace(x=0.0, y=0.0, width=2000.0, height=1000.0))
  finally:
    cs.rl = saved
  return drawn or None


def test_healthy_radar_shows_nothing(ui):
  r, errs, sm = ui
  assert shown(r) is None


@pytest.mark.parametrize("flag", ["radarFault", "radarUnavailableTemporary"])
def test_faulted_radar_shows_the_line_with_ces_off(ui, flag):
  r, errs, sm = ui
  setattr(errs, flag, True)
  assert shown(r) == ["RADAR: VISION ONLY"]


def test_can_error_and_dead_radar_state_show_nothing(ui):
  r, errs, sm = ui
  errs.canError, errs.radarFault = True, True
  assert shown(r) is None
  errs.canError = False
  sm.alive['radarState'] = False
  assert shown(r) is None


def test_line_is_in_the_moving_ces_box(ui):
  r, errs, sm = ui
  errs.radarFault = True
  assert ("RADAR: VISION ONLY", cs._C.ORANGE, None, None) in r._lines_moving()


def test_offroad_shows_nothing(ui):
  r, errs, sm = ui
  errs.radarFault = True        # the last radarState of a drive that ended with the radar blocked
  cs.ui_state.started = False
  assert shown(r) is None
