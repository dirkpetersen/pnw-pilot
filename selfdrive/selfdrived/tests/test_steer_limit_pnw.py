"""pscmtakecontrol2pnw: "Take Control" when the Lightning's PSCM reports LimitReached and the truck runs wide
(steer_limit_pnw.py, ported from BluePilot 6abd20e3a6), its wiring into selfdrived, and card's carStatePnw feed.

Signs (measured, see steer_limit_pnw.py): desired_lateral_accel and yaw rate are + to the RIGHT; the model's y is + to
the right, laneLines[1] is the ego-left line (y < 0), laneLines[2] the ego-right line (y > 0)."""
from types import SimpleNamespace

import pytest

from cereal import log
from opendbc.car import structs
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.selfdrived import steer_limit_pnw as slp
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.selfdrive.selfdrived.selfdrived import STEER_LIMIT_DARK_FRAMES, SelfdriveD
from openpilot.selfdrive.selfdrived.steer_limit_pnw import HOLD_FRAMES, NEAR_HOLD_FRAMES, RELEASE_FRAMES, SteerLimitPnw

EventName = log.OnroadEvent.EventName
LCS = log.LaneChangeState
V = 25.0                      # m/s
ASK = 2.0                     # m/s^2 asked; + = right turn
RIGHT, LEFT = 1.0, -1.0


def short(side):              # yaw rate making 0.6 m/s^2 less than asked
  return side * (ASK - 0.6) / V


def made(side):               # making nearly all of it
  return side * (ASK - 0.1) / V


def model(left_y=-1.8, right_y=1.8, prob=0.9, lcs=LCS.off):
  """A modelV2 stand-in: [1] the ego-left line, [2] the ego-right line, y + right."""
  lines = [SimpleNamespace(y=[-5.4]), SimpleNamespace(y=[] if left_y is None else [left_y]),
           SimpleNamespace(y=[] if right_y is None else [right_y]), SimpleNamespace(y=[5.4])]
  return SimpleNamespace(laneLines=lines, laneLineProbs=[0.9, prob, prob, 0.9], meta=SimpleNamespace(laneChangeState=lcs))


def wide(side):
  """The truck run wide to the OUTER line of a turn to `side` (0.05 m from it); the inner line far away."""
  return model(left_y=-1.05, right_y=2.8) if side == RIGHT else model(left_y=-2.8, right_y=1.05)


def hug(side):
  """The truck hugging the INNER line of a turn to `side` (0.05 m from it); the outer line far away."""
  return model(left_y=-2.8, right_y=1.05) if side == RIGHT else model(left_y=-1.05, right_y=2.8)


def run(sl, frames, side=RIGHT, ask=ASK, yaw="short", flag=True, mdl=None, start=0):
  """Returns the frames (offset from start) that fired."""
  y = short(side) if yaw == "short" else made(side) if yaw == "made" else yaw
  return [i for i in range(frames) if sl.saturated(start + i, side * ask, V, y, flag, mdl)]


# ---------------------------------------------------------------- the rule

@pytest.mark.parametrize("side", [RIGHT, LEFT])
def test_shortfall_at_the_limit_fires_after_hold(side):
  sl = SteerLimitPnw()
  fired = run(sl, 300, side)
  assert fired and fired[0] >= HOLD_FRAMES - 1
  assert sl.reason == "shortfall"
  assert fired == list(range(fired[0], 300))   # held while it lasts


@pytest.mark.parametrize("side", [RIGHT, LEFT])
def test_no_alert_without_the_flag_or_while_making_the_turn_or_without_a_pose(side):
  assert run(SteerLimitPnw(), 300, side, flag=False) == []
  assert run(SteerLimitPnw(), 300, side, yaw="made") == []
  assert run(SteerLimitPnw(), 300, side, yaw=None) == []


def test_not_turning_no_alert():
  assert run(SteerLimitPnw(), 300, ask=0.9, yaw=0.0) == []


def test_once_per_curve_then_rearms_after_the_curve():
  sl = SteerLimitPnw()
  assert run(sl, 100)                                          # fires
  assert run(sl, RELEASE_FRAMES + 10, yaw="made", start=100)[-1] < RELEASE_FRAMES   # held, then released
  start = 100 + RELEASE_FRAMES + 10
  assert run(sl, 200, start=start) == []                       # same curve: does not come back
  assert run(sl, 5, ask=0.5, yaw=0.0, start=start + 200) == []  # the curve ends (re-arm)
  assert run(sl, 100, start=start + 205)                       # next curve: fires again


def test_a_one_frame_flicker_does_not_end_it_mid_washout():
  """Carbon 0149c694 #3: one frame of LimitClose and no shortfall must not drop the alert for the rest of the curve."""
  sl = SteerLimitPnw()
  assert run(sl, 100)
  assert run(sl, 1, flag=False, yaw="made", start=100) == [0]  # the flicker frame: still held
  assert run(sl, 400, start=101) == list(range(400))           # and it keeps going while the truck washes out


def test_released_when_the_curve_ends():
  sl = SteerLimitPnw()
  run(sl, 100)
  assert run(sl, 1, ask=0.5, yaw=0.0, start=100) == []


def test_a_gap_in_frames_starts_over():
  sl = SteerLimitPnw()
  run(sl, HOLD_FRAMES - 5)
  assert run(sl, 10, start=HOLD_FRAMES + 50) == []             # the gate closed: the hold restarts


def test_request_taken_at_its_smallest_over_the_lag():
  sl = SteerLimitPnw()
  # a step into a much harder turn the truck has not had time to follow: no shortfall for the lag window
  run(sl, 100, ask=1.2, yaw=1.15 / V)
  fired = run(sl, HOLD_FRAMES + 40, ask=4.0, yaw=1.15 / V, start=100)
  assert fired and fired[0] >= HOLD_FRAMES + slp.LAG_FRAMES - 2


# ---------------------------------------------------------------- the lane line, both turn directions

@pytest.mark.parametrize("side", [RIGHT, LEFT])
def test_outer_lane_line_fires_on_both_turns(side):
  """Carbon 0149c694 #1: a right turn runs wide LEFT (laneLines[1]), a left turn wide RIGHT (laneLines[2])."""
  sl = SteerLimitPnw()
  run(sl, 20, side, yaw="made", mdl=model())                   # flag seen, centred in the lane
  fired = run(sl, 100, side, yaw="made", flag=False, mdl=wide(side), start=20)
  assert fired and fired[0] >= NEAR_HOLD_FRAMES - 1
  assert sl.reason == "laneLine"


@pytest.mark.parametrize("side", [RIGHT, LEFT])
def test_hugging_the_inner_line_never_fires(side):
  """Carbon 0149c694 #1, scenario B: the apex line is not the outer line."""
  assert run(SteerLimitPnw(), 300, side, yaw="made", mdl=hug(side)) == []


@pytest.mark.parametrize("side", [RIGHT, LEFT])
def test_outer_clearance_picks_the_outer_line(side):
  assert slp.outer_clearance(wide(side), side * ASK) == pytest.approx(0.05)
  assert slp.outer_clearance(hug(side), side * ASK) == pytest.approx(1.8)


def test_lane_line_needs_the_flag_in_this_curve():
  assert run(SteerLimitPnw(), 100, yaw="made", flag=False, mdl=wide(RIGHT)) == []


@pytest.mark.parametrize("lcs", [LCS.laneChangeStarting, LCS.laneChangeFinishing])
def test_lane_line_ignored_during_a_lane_change(lcs):
  m = wide(RIGHT)
  m.meta.laneChangeState = lcs
  assert run(SteerLimitPnw(), 100, yaw="made", mdl=m) == []


def test_lane_line_ignored_when_unsure_or_missing():
  m = wide(RIGHT)
  m.laneLineProbs[1] = 0.3
  assert run(SteerLimitPnw(), 100, yaw="made", mdl=m) == []
  assert run(SteerLimitPnw(), 100, yaw="made", mdl=model(left_y=None)) == []


def test_pre_lane_change_still_counts():
  m = wide(RIGHT)
  m.meta.laneChangeState = LCS.preLaneChange
  assert run(SteerLimitPnw(), 100, yaw="made", mdl=m)


# ---------------------------------------------------------------- S-bends (Carbon dc7a7caa #1)

def test_s_bend_second_half_still_alerts():
  """Fired in the right half; the model steps straight to the left half (no frame under TURNING): it re-arms."""
  sl = SteerLimitPnw()
  assert run(sl, 100, RIGHT)
  fired = run(sl, 300, LEFT, ask=2.5, start=100)
  assert fired and sl.reason == "shortfall"


def test_s_bend_flag_from_the_first_half_does_not_count_in_the_second():
  sl = SteerLimitPnw()
  run(sl, 20, RIGHT, ask=1.5, yaw="made", mdl=model())       # flag seen in the right half only
  assert run(sl, 100, LEFT, ask=1.5, yaw="made", flag=False, mdl=wide(LEFT), start=20) == []


# ---------------------------------------------------------------- non-finite inputs (Rule 2, Carbon dc7a7caa #2)

@pytest.mark.parametrize("kw", [{"ask": float("nan")}, {"speed": float("nan")}, {"speed": float("inf")}])
def test_non_finite_primary_raises_and_the_next_frame_continues(kw):
  sl = SteerLimitPnw()
  run(sl, HOLD_FRAMES - 1)                                     # one frame short of firing
  with pytest.raises(ValueError):
    sl.saturated(HOLD_FRAMES - 1, kw.get("ask", ASK), kw.get("speed", V), short(RIGHT), True, None)
  # the bad frame is not a gate gap and changed no curve state: the next frame (as selfdrived counts) fires
  assert sl.saturated(HOLD_FRAMES, ASK, V, short(RIGHT), True, None)


def test_non_finite_secondary_input_keeps_a_firing_alert():
  sl = SteerLimitPnw()
  assert run(sl, 80)
  m = wide(RIGHT)
  m.laneLines[1].y = [float("nan")]
  assert sl.saturated(80, ASK, V, short(RIGHT), True, m)       # lane line dropped, shortfall still live
  assert "laneLines[1]" in sl.degraded
  assert sl.saturated(81, ASK, V, float("nan"), False, wide(RIGHT))   # yaw dropped: still held (near the line)
  assert "yaw_rate" in sl.degraded
  assert sl.saturated(82, ASK, V, short(RIGHT), True, None) and sl.degraded == ""


def test_non_finite_yaw_leaves_the_lane_line_rule():
  sl = SteerLimitPnw()
  run(sl, 20, yaw=float("nan"), mdl=model())
  assert run(sl, 100, yaw=float("nan"), flag=False, mdl=wide(RIGHT), start=20)
  assert sl.reason == "laneLine"


@pytest.mark.parametrize("field", ["y", "prob"])
def test_non_finite_lane_line_leaves_the_shortfall_rule(field):
  m = wide(RIGHT)
  if field == "y":
    m.laneLines[1].y = [float("nan")]
  else:
    m.laneLineProbs[1] = float("nan")
  sl = SteerLimitPnw()
  assert run(sl, 100, mdl=m) and sl.reason == "shortfall"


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


def feed(sd, lim=2, seen=True, alive=True, valid=True, pose_ok=True, model_ok=True, pose_valid=True, inputs_ok=True,
         angvel_ok=True, calib=True):
  sd.sm.data['carStatePnw'] = log.Event.new_message(carStatePnw={"pscmLatCtlLim": lim, "pscmLatCtlLimSeen": seen}).carStatePnw
  sd.sm.alive['carStatePnw'] = alive
  sd.sm.valid['carStatePnw'] = valid
  lp = log.Event.new_message(livePose={"inputsOK": inputs_ok, "sensorsOK": pose_ok,
                                       "angularVelocityDevice": {"valid": angvel_ok}}).livePose
  sd.sm.data['livePose'] = lp
  sd.sm.alive['livePose'] = True
  sd.sm.valid['livePose'] = pose_valid
  sd.pose_calibrator.calib_valid = calib
  sd.sm.data['modelV2'] = model()
  sd.sm.alive['modelV2'] = sd.sm.valid['modelV2'] = model_ok


def drive(sd, frames, yaw=None):
  sd.calibrated_pose = SimpleNamespace(angular_velocity=SimpleNamespace(yaw=short(RIGHT) if yaw is None else yaw))
  fired = []
  for f in range(1, frames + 1):
    sd.sm.frame = f
    sd.events = Events()
    sd._steer_sat_step(SimpleNamespace(vEgo=V), ASK, ASK, _Lac())
    if EventName.steerSaturated in sd.events.names:
      fired.append(f)
  return fired


def lightning():
  return SelfdriveD(CP=make_cp("ford", "FORD_F_150_LIGHTNING_MK1"))


def test_selfdrived_lightning_raises_take_control():
  with OpenpilotPrefix():
    sd = lightning()
    assert sd.steer_limit is not None
    feed(sd)
    fired = drive(sd, 120)
    assert fired and fired[0] >= HOLD_FRAMES
    assert sd.last_steer_saturated_frame == fired[-1]     # the takecontrol2pnw recorder sees it


@pytest.mark.parametrize("kw", [{"lim": 1}, {"lim": 3}, {"seen": False}, {"alive": False}, {"valid": False},
                                {"pose_ok": False}, {"model_ok": False}, {"pose_valid": False}, {"inputs_ok": False},
                                {"angvel_ok": False}, {"calib": False}])
def test_selfdrived_no_alert_without_trusted_inputs(kw):
  with OpenpilotPrefix():
    sd = lightning()
    feed(sd, **kw)
    assert drive(sd, 120) == []


def test_selfdrived_stale_pose_is_not_used():
  """Carbon 0149c694 #2: a frozen pose (locationd stalled) must not read as 'the truck is not turning'."""
  with OpenpilotPrefix():
    sd = lightning()
    feed(sd)
    sd.sm.alive['livePose'] = False
    assert drive(sd, 120, yaw=0.0) == []


def test_selfdrived_degraded_inputs_logged_once_per_change(monkeypatch):
  errors, warns = [], []
  monkeypatch.setattr("openpilot.selfdrive.selfdrived.selfdrived.cloudlog.error", lambda m, *a: errors.append(m))
  monkeypatch.setattr("openpilot.selfdrive.selfdrived.selfdrived.cloudlog.warning", lambda m, *a: warns.append(m))
  with OpenpilotPrefix():
    sd = lightning()
    feed(sd, alive=False)
    drive(sd, STEER_LIMIT_DARK_FRAMES - 2)
    assert not any("carStatePnw" in e for e in errors)        # under 1 s dead: no false DARK (card publish order)
    drive(sd, 50)   # restarts frames at 1 (a gate gap) but the dead counter keeps counting
    assert sum("carStatePnw alive=False" in e for e in errors) == 1
    feed(sd)
    drive(sd, 5)
    assert sum("all inputs live" in w for w in warns) == 1


def test_selfdrived_tesla_has_no_pscm_rule():
  with OpenpilotPrefix():
    sd = SelfdriveD(CP=make_cp("tesla", "TESLA_MODEL_S_HW3"))
    assert sd.steer_limit is None
    feed(sd)
    assert drive(sd, 120) == []


def test_selfdrived_non_finite_primary_is_logged_not_silent(monkeypatch):
  seen = []
  monkeypatch.setattr("openpilot.selfdrive.selfdrived.selfdrived.cloudlog.exception", lambda m, *a: seen.append(m))
  with OpenpilotPrefix():
    sd = lightning()
    feed(sd)
    sd.calibrated_pose = SimpleNamespace(angular_velocity=SimpleNamespace(yaw=short(RIGHT)))
    for f in range(1, 11):
      sd.sm.frame = f
      sd.events = Events()
      sd._steer_sat_step(SimpleNamespace(vEgo=float("nan")), ASK, ASK, _Lac())
      assert EventName.steerSaturated not in sd.events.names
  assert len(seen) == 1 and "NOT deciding" in seen[0]          # throttled: once, not per frame


def test_selfdrived_non_finite_secondary_is_logged(monkeypatch):
  errors = []
  monkeypatch.setattr("openpilot.selfdrive.selfdrived.selfdrived.cloudlog.error", lambda m, *a: errors.append(m))
  with OpenpilotPrefix():
    sd = lightning()
    feed(sd)
    assert drive(sd, 10, yaw=float("nan")) == []
  assert sum("yaw_rate is not finite" in e for e in errors) == 1


def test_selfdrived_mid_drive_dropout_logged_at_once(monkeypatch):
  """Carbon dc7a7caa #3: the 1 s grace is only before the feed was first live."""
  errors = []
  monkeypatch.setattr("openpilot.selfdrive.selfdrived.selfdrived.cloudlog.error", lambda m, *a: errors.append(m))
  with OpenpilotPrefix():
    sd = lightning()
    feed(sd)
    drive(sd, 5)
    feed(sd, valid=False)
    drive(sd, 1)
  assert sum("carStatePnw alive=True valid=False" in e for e in errors) == 1


# ---------------------------------------------------------------- card

def _stub(value, send=None):
  sent = []
  return SimpleNamespace(pm=SimpleNamespace(send=send or (lambda name, msg: sent.append((name, msg)))), _cspnw_err=0,
                         _pscmlim_err=0, _pscmlim=SimpleNamespace(value=value)), sent


def test_card_publishes_the_pscm_report():
  from openpilot.selfdrive.car.card import Car
  stub, sent = _stub(2)
  Car._send_car_state_pnw(stub, SimpleNamespace(canValid=True), True)
  stub._pscmlim = SimpleNamespace(value=None)
  Car._send_car_state_pnw(stub, SimpleNamespace(canValid=False), True)
  stub._pscmlim = SimpleNamespace(value=2)
  Car._send_car_state_pnw(stub, SimpleNamespace(canValid=True), False)   # the decode raised this tick
  (n1, m1), (n2, m2), (n3, m3) = sent
  assert n1 == n2 == n3 == 'carStatePnw'
  assert (m1.carStatePnw.pscmLatCtlLim, m1.carStatePnw.pscmLatCtlLimSeen, m1.valid) == (2, True, True)
  assert (m2.carStatePnw.pscmLatCtlLim, m2.carStatePnw.pscmLatCtlLimSeen, m2.valid) == (0, False, False)
  assert m3.valid is False                                      # Carbon 0149c694 #4: never a frozen value as live


def test_card_send_failure_never_escapes_and_has_its_own_counter():
  from openpilot.selfdrive.car.card import Car
  stub, _ = _stub(2, send=lambda *a: (_ for _ in ()).throw(RuntimeError("x")))
  Car._send_car_state_pnw(stub, SimpleNamespace(canValid=True), True)
  assert (stub._cspnw_err, stub._pscmlim_err) == (1, 0)


def test_card_replay_does_not_require_carstatepnw():
  """Carbon 0149c694 #6: card publishes carStatePnw only on the Lightning; as a required card sub it breaks replay."""
  from openpilot.selfdrive.test.process_replay.process_replay import CONFIGS
  card = next(c for c in CONFIGS if c.proc_name == "card")
  assert "carStatePnw" not in card.subs


def test_frames_constants():
  assert HOLD_FRAMES == round(0.5 / DT_CTRL) and NEAR_HOLD_FRAMES == round(0.3 / DT_CTRL)
  assert RELEASE_FRAMES == round(0.5 / DT_CTRL)
