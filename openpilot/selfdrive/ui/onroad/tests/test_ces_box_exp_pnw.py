"""expdefault3pnw: the lower right box in forced Experimental: the warnings stay, and nothing that only the CES rules give."""
import types

import pytest

from opendbc.car.structs import car
from openpilot.selfdrive.ui.onroad import ces_status as cs
from openpilot.selfdrive.ui.onroad.tests.test_radar_vision_line_pnw import shown, ui  # noqa: F401

CES_ONLY = ("why", "curve 9", "90%", "accel-zone", "hwy-gate", "no-lowSpd", "CHILL")


@pytest.fixture
def box(ui, monkeypatch):  # noqa: F811
  """show(button, v_ego, mode) -> the texts on the screen, with every rule of automatic on and each warning active."""
  r, _, sm = ui
  now = cs.time.time()
  monkeypatch.setattr(cs, "read_ces_mode", lambda params, who: 2)
  params = {"HideCESDebug": False, "RainMode": 1, "LastUploadError": "timeout"}
  cs.ui_state.params = types.SimpleNamespace(get_bool=lambda k: bool(params.get(k)), get=lambda k, return_default=False: params.get(k))
  sm["extrinsicsCalibration"] = types.SimpleNamespace(calStatus=cs._CAL_STATUS.uncalibrated, calPerc=40)
  monkeypatch.setattr(cs, "_MAX_LINES_MOVING", 99)   # the cap is not tested here
  r._rain_mph = {1: 3.0, 2: 5.0}

  def show(button, v_ego, quiet=False, **status):
    st = {"ts": now, "enabled": True, "button": button, "mode": "experimental", "reason": "stopLatch", "curvePct": 90, "curveSrc": "map",
          "accelZone": True, "hwyGate": True, "mapPts": 5, "gps": True, "spdLim": 20.0} | status
    mem = {"CESStatus": st, "VTSCStatus": {"enabled": True, "engaged": not quiet, "cap": 20.0},
           "FordLatStatus": {"ts": now, "mode": "angle" if quiet else "stock"}}
    r._mem = types.SimpleNamespace(get=lambda k, return_default=False: mem.get(k))
    sm["carState"] = car.CarState.new_message(vEgo=v_ego)
    return shown(r)
  show.params, show.r, show.sm = params, r, sm
  return show


@pytest.mark.parametrize("v_ego", [20.0, 0.0])
def test_the_warnings_show_in_forced_experimental_and_no_ces_reason(box, v_ego):
  box(0, v_ego)                                # automatic first: nothing of it may stay
  text = " | ".join(box(2, v_ego, spdLim=25.0))
  for want in ("STEER: STOCK", "CALIBRATING 40%", "UP ERR timeout", "RAIN -3", "limit 56", "slow"):
    assert want in text, want
  assert not [x for x in CES_ONLY if x in text], text
  assert "EXPERIMENTAL" not in text and "CES AUTO" not in text


@pytest.mark.parametrize("button", [0, 2])
@pytest.mark.parametrize("v_ego", [20.0, 0.0])
def test_the_first_row_is_only_the_three_dots(box, monkeypatch, button, v_ego):
  """Quiet drive: moving, the box is as wide as the dots; no gap for the missing word."""
  monkeypatch.setattr(cs, "measure_text_cached", lambda font, text, fs: types.SimpleNamespace(x=10.0 * len(text)))
  box.params.update(RainMode=0, LastUploadError=None)
  box.sm["extrinsicsCalibration"].calStatus = cs._CAL_STATUS.calibrated
  texts = box(button, v_ego, quiet=True, mode="chill", reason="chill", curvePct=0, accelZone=False, hwyGate=False)
  circles, boxes = [], []
  monkeypatch.setattr(cs, "rl", types.SimpleNamespace(
    Rectangle=lambda *a: a, Vector2=lambda *a: a, draw_text_ex=lambda *a: None, draw_line_ex=lambda *a: None,
    draw_rectangle_rounded=lambda rec, *a: boxes.append(rec), draw_circle=lambda x, y, r, color: circles.append((x, r))))
  box.r._render(types.SimpleNamespace(x=0.0, y=0.0, width=2000.0, height=1000.0))
  assert len(circles) == 3
  (bx, _, bw, _), = boxes
  assert bx + bw - (circles[-1][0] + circles[-1][1]) == pytest.approx(cs._PAD, abs=1)
  if v_ego:
    assert texts == [""]
    assert circles[0][0] - circles[0][1] - bx == pytest.approx(cs._PAD, abs=1)


@pytest.mark.parametrize("v_ego", [20.0, 0.0])
def test_automatic_keeps_all_but_the_mode_word(box, v_ego):
  text = " | ".join(box(0, v_ego))
  assert "CES AUTO" not in text and (">> EXPERIMENTAL" in text) == (v_ego == 0.0)
  assert "why stopLatch" in text and "90% map" in text and "accel-zone" in text and "hwy-gate" in text


@pytest.mark.parametrize("button,hide", [(1, False), (2, True)])
def test_hidden_in_chill_and_with_the_hide_row(box, button, hide):
  box.params["HideCESDebug"] = hide
  assert box(button, 20.0) is None
