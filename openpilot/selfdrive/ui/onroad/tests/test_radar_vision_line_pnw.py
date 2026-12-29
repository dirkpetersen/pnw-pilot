"""radarvision2pnw: "RADAR: VISION ONLY" in the lower-right info box while radard is vision-only (radarStatePnw, debounced),
also when the CES box itself is hidden (CES off); only with openpilot longitudinal. No raylib window: draw calls are
recorded, text width is stubbed."""
import types

import pytest

from openpilot.cereal import custom
from opendbc.car.structs import car
from openpilot.selfdrive.ui.onroad import ces_status as cs


class SM(dict):
  alive = None


@pytest.fixture
def ui(monkeypatch):
  rr = car.RadarData.new_message()   # stands in for radarState: same .radarErrors field
  pnw = custom.RadarStatePnw.new_message()
  sm = SM(radarState=types.SimpleNamespace(radarErrors=rr.errors), radarStatePnw=pnw)
  sm.alive = {'radarState': True, 'radarStatePnw': True}
  params = types.SimpleNamespace(get_bool=lambda k: False)
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True)
  monkeypatch.setattr(cs, "ui_state", types.SimpleNamespace(params=params, started=True, is_metric=False, sm=sm, CP=cp))
  monkeypatch.setattr(cs, "measure_text_cached", lambda font, text, fs: types.SimpleNamespace(x=100.0))
  monkeypatch.setattr(cs, "read_ces_mode", lambda params, who: 0)       # CES OFF: its own box is hidden
  monkeypatch.setattr(cs, "ces_mode_lost", lambda who: False)
  r = object.__new__(cs.CesStatusRenderer)
  r.__dict__.update(_last_poll=-1e9, _mem=None, _onroad_t0=None, _ces_enabled=False, _no_signal=False, _dump=False,
                    _st={}, _vtsc={}, _mapdl="", _fordlat={}, _steerfault_n=0, _4sig_ok=False, _last_spdlim=None, _spdlim_change_t=0.0,
                    _cached_layout=None, _card_layout=None, _card_metrics=None, _radar_layout=None, _bottom_offset=0.0,
                    font=None, font_bold=None)
  return r, pnw, sm


def shown(r):
  """The texts _render actually draws this poll (raylib replaced by a recorder)."""
  drawn = []
  rl = types.SimpleNamespace(Rectangle=lambda *a: a, Vector2=lambda *a: a, draw_rectangle_rounded=lambda *a: None,
                             draw_circle=lambda *a: None, draw_line_ex=lambda *a: None, draw_text_ex=lambda font, text, *a: drawn.append(text))
  cs.rl, saved = rl, cs.rl
  try:
    r._last_poll = -1e9
    r._update_state()
    r._render(types.SimpleNamespace(x=0.0, y=0.0, width=2000.0, height=1000.0))
  finally:
    cs.rl = saved
  return drawn or None


def test_healthy_radar_shows_nothing(ui):
  r, pnw, sm = ui
  assert shown(r) is None


def test_vision_only_shows_the_line_with_ces_off(ui):
  r, pnw, sm = ui
  pnw.visionOnly = True
  assert shown(r) == ["RADAR: VISION ONLY"]


def test_raw_flags_are_not_the_source_while_radarstatepnw_is_alive(ui):
  r, pnw, sm = ui
  sm['radarState'].radarErrors.radarFault = True   # the radar is healthy again but radard is still in its recovery hold
  pnw.visionOnly = True
  assert shown(r) == ["RADAR: VISION ONLY"]
  pnw.visionOnly = False                           # radard back on radar: the line follows radard, not the raw flag
  assert shown(r) is None


@pytest.mark.parametrize("flag", ["radarFault", "radarUnavailableTemporary", "wrongConfig"])
def test_dead_radarstatepnw_falls_back_to_the_raw_flags(ui, flag):
  r, pnw, sm = ui
  sm.alive['radarStatePnw'] = False
  setattr(sm['radarState'].radarErrors, flag, True)
  assert shown(r) == ["RADAR: VISION ONLY"]


@pytest.mark.parametrize("button,hide", [(1, False), (0, True)])
def test_ces_on_but_its_box_suppressed_still_shows_the_radar_line(ui, monkeypatch, button, hide):
  """The white alert is gone (owner 2026-12-20): CES on in a non-auto button mode, or HideCESDebug, must still show it."""
  r, pnw, sm = ui
  monkeypatch.setattr(cs, "read_ces_mode", lambda params, who: 2)
  cs.ui_state.params = types.SimpleNamespace(get_bool=lambda k: hide and k == "HideCESDebug")
  sm['carState'] = car.CarState.new_message(vEgo=20.0)
  r._mem = types.SimpleNamespace(get=lambda k, return_default=False:
                                 {"ts": cs.time.time(), "enabled": True, "button": button} if k == "CESStatus" else None)
  assert shown(r) is None
  pnw.visionOnly = True
  assert shown(r) == ["RADAR: VISION ONLY"]


def test_stock_longitudinal_shows_nothing(ui):
  r, pnw, sm = ui
  pnw.visionOnly = True
  cs.ui_state.CP = car.CarParams.new_message(openpilotLongitudinalControl=False)
  assert shown(r) is None


def test_line_is_in_the_moving_ces_box(ui):
  r, pnw, sm = ui
  pnw.visionOnly = True
  assert ("RADAR: VISION ONLY", cs._C.ORANGE, None, None) in r._lines_moving()


def test_offroad_shows_nothing(ui):
  r, pnw, sm = ui
  pnw.visionOnly = True         # the last radarStatePnw of a drive that ended vision-only
  cs.ui_state.started = False
  assert shown(r) is None


def test_no_signal_alarm_does_not_hide_the_radar_line(ui, monkeypatch):
  r, pnw, sm = ui
  monkeypatch.setattr(cs, "ces_mode_lost", lambda who: True)   # CES master unreadable past its hold -> NO-SIGNAL alarm
  r._onroad_t0 = cs.time.monotonic() - 1000.0                     # past the onroad grace
  assert shown(r) == ["CES: NO SIGNAL"]
  pnw.visionOnly = True
  assert shown(r) == ["CES: NO SIGNAL", "RADAR: VISION ONLY"]


def test_ces_turned_off_at_standstill_drops_the_card_and_shows_the_radar_line(ui, monkeypatch):
  r, pnw, sm = ui
  mode = [2]
  monkeypatch.setattr(cs, "read_ces_mode", lambda params, who: mode[0])
  sm['carState'] = car.CarState.new_message(vEgo=0.0)   # standstill -> the grouped CES card
  r._mem = types.SimpleNamespace(get=lambda k, return_default=False:
                                 {"ts": cs.time.time(), "enabled": True, "button": 0} if k == "CESStatus" else None)
  r._last_poll = -1e9
  r._update_state()
  assert r._card_layout is not None                      # CES on: the standstill card is built
  mode[0] = 0                                             # the driver turns CES off
  pnw.visionOnly = True
  assert shown(r) == ["RADAR: VISION ONLY"]
  assert r._card_layout is None
