"""expdefault3pnw: the wheel button shows the mode that selfdrived takes, from the first frame of the drive."""
from types import SimpleNamespace as NS

import pytest

from openpilot.common.params import ParamKeyFlag, Params
from openpilot.selfdrive.controls.lib.ces_pnw.ces_pnw_constants import read_ces_button
from openpilot.selfdrive.ui.onroad import exp_button as B

CES, CHILL, EXP = B._BTN_CES, B._BTN_CHILL, B._BTN_EXP


class SM(dict):
  alive = {"carState": True}


@pytest.fixture
def ui(monkeypatch):
  """The Tesla, at the first frame of a drive: selfdrived has not sent anything."""
  state = NS(sm=SM(selfdriveState=NS(engageable=False, enabled=False), selfdriveStatePnw=NS(experimentalMode=False), carState=NS(vEgo=0.0)),
             has_longitudinal_control=True, op_long_native=True, in_control=False, CP=NS(alphaLongitudinalAvailable=True), running=False)
  state.received_since_started = lambda service: state.running
  monkeypatch.setattr(B, "ui_state", state)
  return state


@pytest.fixture
def clock(monkeypatch):
  now = [1000.0]
  monkeypatch.setattr(B, "time", NS(monotonic=lambda: now[0]))
  return now


@pytest.fixture
def button(ui, clock, tmp_path):
  b = object.__new__(B.ExpButton)   # __init__ needs a window
  b._params = Params(str(tmp_path))
  b._params.put_bool("ConditionalExperimentalSwitching", True, block=True)
  b._param_poll_t = b._confirm_armed_until = b._enable_pending_until = b._disable_pending_until = b._hint_until = 0.0
  b._ces_master, b._ces_button = False, CES
  b._click_delay = b._click_callback = None
  return b


def tap(b):
  b._handle_mouse_release(None)
  return b._ces_button


def frame(b):
  b._update_state()
  return b._ces_button


def truck(ui, op_long):
  ui.op_long_native, ui.has_longitudinal_control = False, op_long


def test_orange_at_the_first_frame_and_the_taps_go_round(button):
  assert frame(button) == EXP
  assert [tap(button) for _ in range(4)] == [CES, EXP, CHILL, CES]


def test_an_early_tap_stays(button, clock):
  frame(button)
  tap(button)
  for _ in range(100):
    clock[0] += 0.05
    assert frame(button) == CES


def test_no_colour_of_the_drive_before(button, ui, clock):
  """The first frame can come just before the manager clears the tap of the drive before."""
  button._params.put("CESButtonState", CHILL, block=True)
  frame(button)
  button._params.clear_all(ParamKeyFlag.CLEAR_ON_IGNITION_ON)
  clock[0] += 0.016
  assert frame(button) == EXP


def test_the_params_are_read_at_2_hz_when_selfdrived_runs(button, ui, clock):
  ui.running = True
  frame(button)
  button._params.put_bool("StartInAutomaticMode", True, block=True)
  clock[0] += 0.1
  assert frame(button) == EXP
  clock[0] += 0.5
  assert frame(button) == CES


@pytest.mark.parametrize("op_long", [False, True])
@pytest.mark.parametrize("opt_out", [False, True])
@pytest.mark.parametrize("stored", [None, CES, CHILL, EXP])
def test_the_button_and_selfdrived_agree(button, ui, op_long, opt_out, stored):
  truck(ui, op_long)
  button._params.put_bool("StartInAutomaticMode", opt_out, block=True)
  if stored is not None:
    button._params.put("CESButtonState", stored, block=True)
  want = stored if stored is not None else EXP if op_long and not opt_out else CES
  if not op_long and want == EXP:
    want = CES
  assert frame(button) == read_ces_button(button._params, op_long) == want


def test_stock_acc_starts_in_automatic_and_chill_is_one_tap_away(button, ui):
  truck(ui, False)
  assert frame(button) == CES
  assert tap(button) == CHILL


def test_switching_openpilot_speed_control_on_with_the_button_starts_in_experimental(button, ui, clock):
  truck(ui, False)
  frame(button)
  tap(button)
  assert tap(button) == CES and button._confirm_armed_until > clock[0]
  clock[0] += 1.0
  tap(button)
  assert button._params.get_bool("AlphaLongitudinalEnabled") and button._params.get_bool("OnroadCycleRequested")
  assert read_ces_button(button._params, True) == EXP


@pytest.mark.parametrize("v_ego,in_control", [(20.0, True), (20.0, False), (0.0, True), (0.0, False)])
def test_on_the_truck_the_first_tap_goes_to_automatic_and_keeps_alpha_long(button, ui, v_ego, in_control):
  truck(ui, True)
  ui.sm["carState"].vEgo, ui.in_control = v_ego, in_control
  button._params.put_bool("AlphaLongitudinalEnabled", True, block=True)
  assert frame(button) == EXP
  assert tap(button) == CES and button._params.get("CESButtonState") == CES, "stored: not the same as no tap"
  assert button._params.get_bool("AlphaLongitudinalEnabled") and not button._params.get_bool("OnroadCycleRequested")
  assert button._hint_until == 0.0, "no refusal"
  assert tap(button) == EXP, "0 is a tap: the old cycle goes on"


@pytest.mark.parametrize("opt_out", [False, True])
@pytest.mark.parametrize("v_ego,button_after,op_long_after", [(20.0, EXP, True), (0.0, CHILL, False)])
def test_on_the_truck_a_tapped_experimental_leads_to_stock_acc_as_before(button, ui, opt_out, v_ego, button_after, op_long_after):
  truck(ui, True)
  ui.sm["carState"].vEgo = v_ego
  button._params.put_bool("AlphaLongitudinalEnabled", True, block=True)
  button._params.put_bool("StartInAutomaticMode", opt_out, block=True)
  button._params.put("CESButtonState", EXP, block=True)
  assert frame(button) == EXP
  assert tap(button) == button_after
  assert button._params.get_bool("AlphaLongitudinalEnabled") is op_long_after


def test_with_the_opt_out_the_taps_go_as_before(button):
  button._params.put_bool("StartInAutomaticMode", True, block=True)
  assert frame(button) == CES
  assert [tap(button) for _ in range(3)] == [EXP, CHILL, CES]


def test_ces_off_keeps_the_two_state_button(button):
  button._params.put_bool("ConditionalExperimentalSwitching", False, block=True)
  assert frame(button) == CES
  assert not button._ces_master
