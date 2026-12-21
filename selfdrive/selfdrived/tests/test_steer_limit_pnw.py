"""pscmtakecontrol2pnw: "Take Control" when the Lightning's PSCM reports LimitReached and the truck runs wide
(steer_limit_pnw.py, ported from BluePilot 6abd20e3a6), its wiring into selfdrived, and card's carStatePnw feed."""
from types import SimpleNamespace

import pytest

from cereal import log
from opendbc.car import structs
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.selfdrived import steer_limit_pnw as slp
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
from openpilot.selfdrive.selfdrived.steer_limit_pnw import HOLD_FRAMES, NEAR_HOLD_FRAMES, SteerLimitPnw

EventName = log.OnroadEvent.EventName
LCS = log.LaneChangeState
V = 25.0                      # m/s
ASK = 2.0                     # m/s^2 left turn asked
SHORT = (ASK - 0.6) / V       # yaw rate making 0.6 m/s^2 less than asked (shortfall)
MADE = (ASK - 0.1) / V        # making nearly all of it


def model(right_line_y=None, prob=0.9, lcs=LCS.off):
  """A modelV2 stand-in. A left turn runs wide RIGHT, so the right line (index 2) is the outer one."""
  lines = [SimpleNamespace(y=[-5.0]), SimpleNamespace(y=[-1.8]), SimpleNamespace(y=[] if right_line_y is None else [right_line_y]),
           SimpleNamespace(y=[5.0])]
  return SimpleNamespace(laneLines=lines, laneLineProbs=[0.9, 0.9, prob, 0.9], meta=SimpleNamespace(laneChangeState=lcs))


def run(sl, frames, ask=ASK, yaw=SHORT, flag=True, mdl=None, start=0):
  """Returns the frames (offset from start) that fired."""
  return [i for i in range(frames) if sl.saturated(start + i, ask, V, yaw, flag, mdl)]


# ---------------------------------------------------------------- the rule

def test_shortfall_at_the_limit_fires_once_after_hold():
  sl = SteerLimitPnw()
  fired = run(sl, 300)
  assert fired and fired[0] >= HOLD_FRAMES - 1
  assert sl.reason == "shortfall"
  assert fired == list(range(fired[0], 300))   # held while it lasts


def test_no_alert_without_the_pscm_flag():
  assert run(SteerLimitPnw(), 300, flag=False) == []


def test_no_alert_while_the_truck_makes_the_turn():
  assert run(SteerLimitPnw(), 300, yaw=MADE) == []


def test_no_alert_without_a_pose():
  assert run(SteerLimitPnw(), 300, yaw=None) == []


def test_not_turning_no_alert():
  assert run(SteerLimitPnw(), 300, ask=0.9, yaw=0.0) == []


def test_once_per_curve_then_rearms_after_the_curve():
  sl = SteerLimitPnw()
  assert run(sl, 100)                                     # fires
  assert run(sl, 10, yaw=MADE, start=100) == []           # stops
  assert run(sl, 200, start=110) == []                    # same curve: does not come back
  assert run(sl, 5, ask=0.5, yaw=0.0, start=310) == []    # the curve ends (re-arm)
  assert run(sl, 100, start=315)                          # next curve: fires again


def test_a_gap_in_frames_starts_over():
  sl = SteerLimitPnw()
  run(sl, HOLD_FRAMES - 5)
  assert run(sl, 10, start=HOLD_FRAMES + 50) == []        # the gate closed: the hold restarts


def test_request_taken_at_its_smallest_over_the_lag():
  sl = SteerLimitPnw()
  # a step into a much harder turn the truck has not had time to follow: no shortfall for the lag window
  run(sl, 100, ask=1.2, yaw=1.15 / V)
  fired = run(sl, HOLD_FRAMES + 40, ask=4.0, yaw=1.15 / V, start=100)
  assert fired and fired[0] >= HOLD_FRAMES + slp.LAG_FRAMES - 2


def test_outer_lane_line_with_the_flag_seen_in_the_curve():
  sl = SteerLimitPnw()
  run(sl, 20, yaw=MADE, mdl=model(2.0))                   # flag seen, far from the line
  fired = run(sl, 100, yaw=MADE, flag=False, mdl=model(1.05), start=20)   # flag gone, side 0.05 m from the line
  assert fired and fired[0] >= NEAR_HOLD_FRAMES - 1
  assert sl.reason == "laneLine"


def test_lane_line_needs_the_flag_in_this_curve():
  assert run(SteerLimitPnw(), 100, yaw=MADE, flag=False, mdl=model(1.05)) == []


@pytest.mark.parametrize("mdl", [model(1.05, prob=0.3), model(1.05, lcs=LCS.laneChangeStarting),
                                 model(1.05, lcs=LCS.laneChangeFinishing), model(None)])
def test_lane_line_ignored_when_unsure_or_changing_lanes(mdl):
  assert run(SteerLimitPnw(), 100, yaw=MADE, mdl=mdl) == []


def test_pre_lane_change_still_counts():
  assert run(SteerLimitPnw(), 100, yaw=MADE, mdl=model(1.05, lcs=LCS.preLaneChange))


def test_right_turn_uses_the_left_line():
  m = model()
  m.laneLines[1] = SimpleNamespace(y=[-1.05])             # a right turn runs wide LEFT
  assert run(SteerLimitPnw(), 100, ask=-ASK, yaw=-MADE, mdl=m)


# ---------------------------------------------------------------- selfdrived

def make_cp(brand, fp):
  cp = structs.CarParams.new_message()
  cp.brand = brand
  cp.carFingerprint = fp
  return cp


class _Lac:
  saturated = False          # openpilot's own check does NOT fire: only the PSCM rule can
  steeringAngleDesiredDeg = 0.0
  steeringAngleDeg = 0.0


def feed(sd, lim=2, seen=True, alive=True, valid=True):
  msg = log.Event.new_message(carStatePnw={"pscmLatCtlLim": lim, "pscmLatCtlLimSeen": seen})
  sd.sm.data['carStatePnw'] = msg.carStatePnw
  sd.sm.alive['carStatePnw'] = alive
  sd.sm.valid['carStatePnw'] = valid


def drive(sd, frames, yaw=SHORT):
  sd.calibrated_pose = SimpleNamespace(angular_velocity=SimpleNamespace(yaw=yaw))
  sd.sm.data['modelV2'] = None
  fired = []
  for f in range(1, frames + 1):
    sd.sm.frame = f
    sd.events = Events()
    sd._steer_sat_step(SimpleNamespace(vEgo=V), ASK, ASK, _Lac())
    if EventName.steerSaturated in sd.events.names:
      fired.append(f)
  return fired


def test_selfdrived_lightning_raises_take_control():
  with OpenpilotPrefix():
    sd = SelfdriveD(CP=make_cp("ford", "FORD_F_150_LIGHTNING_MK1"))
    assert sd.steer_limit is not None
    feed(sd)
    fired = drive(sd, 120)
    assert fired and fired[0] >= HOLD_FRAMES
    assert sd.last_steer_saturated_frame == fired[-1]     # the takecontrol2pnw recorder sees it


@pytest.mark.parametrize("kw", [{"lim": 1}, {"lim": 3}, {"seen": False}, {"alive": False}, {"valid": False}])
def test_selfdrived_no_alert_without_a_live_limit_reached(kw):
  with OpenpilotPrefix():
    sd = SelfdriveD(CP=make_cp("ford", "FORD_F_150_LIGHTNING_MK1"))
    feed(sd, **kw)
    assert drive(sd, 120) == []


def test_selfdrived_dead_feed_is_logged(monkeypatch):
  errors = []
  monkeypatch.setattr("openpilot.selfdrive.selfdrived.selfdrived.cloudlog.error", lambda m, *a: errors.append(m))
  with OpenpilotPrefix():
    sd = SelfdriveD(CP=make_cp("ford", "FORD_F_150_LIGHTNING_MK1"))
    feed(sd, alive=False)
    drive(sd, 50)
  assert sum("Take Control at the PSCM limit is DARK" in e for e in errors) == 1   # once per change, not per frame


def test_selfdrived_tesla_has_no_pscm_rule():
  with OpenpilotPrefix():
    sd = SelfdriveD(CP=make_cp("tesla", "TESLA_MODEL_S_HW3"))
    assert sd.steer_limit is None
    feed(sd)
    assert drive(sd, 120) == []


# ---------------------------------------------------------------- card

def test_card_publishes_the_pscm_report():
  from openpilot.selfdrive.car.card import Car
  sent = []
  stub = SimpleNamespace(pm=SimpleNamespace(send=lambda name, msg: sent.append((name, msg))), _pscmlim_err=0,
                         _pscmlim=SimpleNamespace(value=2))
  Car._send_car_state_pnw(stub, SimpleNamespace(canValid=True))
  stub._pscmlim = SimpleNamespace(value=None)
  Car._send_car_state_pnw(stub, SimpleNamespace(canValid=False))
  (n1, m1), (n2, m2) = sent
  assert n1 == n2 == 'carStatePnw'
  assert (m1.carStatePnw.pscmLatCtlLim, m1.carStatePnw.pscmLatCtlLimSeen, m1.valid) == (2, True, True)
  assert (m2.carStatePnw.pscmLatCtlLim, m2.carStatePnw.pscmLatCtlLimSeen, m2.valid) == (0, False, False)


def test_card_send_failure_never_escapes():
  from openpilot.selfdrive.car.card import Car
  stub = SimpleNamespace(pm=SimpleNamespace(send=lambda *a: (_ for _ in ()).throw(RuntimeError("x"))), _pscmlim_err=0,
                         _pscmlim=SimpleNamespace(value=2))
  Car._send_car_state_pnw(stub, SimpleNamespace(canValid=True))
  assert stub._pscmlim_err == 1


def test_frames_constants():
  assert HOLD_FRAMES == round(0.5 / DT_CTRL) and NEAR_HOLD_FRAMES == round(0.3 / DT_CTRL)
