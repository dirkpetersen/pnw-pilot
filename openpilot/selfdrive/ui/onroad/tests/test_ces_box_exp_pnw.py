"""expdefault3pnw: the lower right box in forced Experimental: the warnings stay, and nothing that only the CES rules give."""
import types

import pytest

from opendbc.car.structs import car
from openpilot.selfdrive.ui.onroad import ces_status as cs
from openpilot.selfdrive.ui.onroad.tests.test_radar_vision_line_pnw import shown, ui  # noqa: F401

CES_ONLY = ("why", "curve 9", "90%", "accel-zone", "hwy-gate", "no-lowSpd", "CES AUTO", "CHILL")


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

  def show(button, v_ego, **status):
    st = {"ts": now, "enabled": True, "button": button, "mode": "experimental", "reason": "stopLatch", "curvePct": 90, "curveSrc": "map",
          "accelZone": True, "hwyGate": True, "mapPts": 5, "gps": True, "spdLim": 20.0} | status
    mem = {"CESStatus": st, "VTSCStatus": {"enabled": True, "engaged": True, "cap": 20.0}, "FordLatStatus": {"ts": now, "mode": "stock"}}
    r._mem = types.SimpleNamespace(get=lambda k, return_default=False: mem.get(k))
    sm["carState"] = car.CarState.new_message(vEgo=v_ego)
    return shown(r)
  show.params = params
  return show


@pytest.mark.parametrize("v_ego", [20.0, 0.0])
def test_the_warnings_show_in_forced_experimental_and_no_ces_reason(box, v_ego):
  box(0, v_ego)                                # automatic first: nothing of it may stay
  text = " | ".join(box(2, v_ego, spdLim=25.0))
  for want in ("EXPERIMENTAL", "STEER: STOCK", "CALIBRATING 40%", "UP ERR timeout", "RAIN -3", "limit 56", "slow"):
    assert want in text, want
  assert not [x for x in CES_ONLY if x in text], text
  assert text.count("EXPERIMENTAL") == 1


@pytest.mark.parametrize("v_ego", [20.0, 0.0])
def test_automatic_is_unchanged(box, v_ego):
  text = " | ".join(box(0, v_ego))
  assert "CES AUTO" in text and "why stopLatch" in text and "90% map" in text and "accel-zone" in text and "hwy-gate" in text


@pytest.mark.parametrize("button,hide", [(1, False), (2, True)])
def test_hidden_in_chill_and_with_the_hide_row(box, button, hide):
  box.params["HideCESDebug"] = hide
  assert box(button, 20.0) is None
