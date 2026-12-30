"""pscmtakecontrol2pnw: "Take Control" when the Lightning's PSCM reports LimitReached and the truck runs wide
(steer_limit_pnw.py, ported from BluePilot 6abd20e3a6), its wiring into selfdrived, and card's carStatePnw feed.

Signs (measured, see steer_limit_pnw.py): desired_lateral_accel and yaw rate are + to the RIGHT; the model's y is + to
the right, laneLines[1] is the ego-left line (y < 0), laneLines[2] the ego-right line (y > 0)."""
from types import SimpleNamespace

import pytest

from openpilot.cereal import log
from opendbc.car import structs
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.selfdrived import steer_limit_pnw as slp
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.selfdrive.selfdrived.selfdrived import STEER_LIMIT_DARK_FRAMES, SelfdriveD
from openpilot.selfdrive.selfdrived.steer_limit_pnw import (HOLD_FRAMES, LOG_EVERY_FRAMES, NEAR_HOLD_FRAMES, RELEASE_FRAMES,
                                                            ReasonLog, SteerLimitPnw)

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


def run(sl, frames, side=RIGHT, ask=ASK, yaw="short", flag=True, mdl=None, start=0, speed=V):
  """Returns the frames (offset from start) that fired. mdl None: centred in the lane."""
  y = short(side) if yaw == "short" else made(side) if yaw == "made" else yaw
  mdl = model() if mdl is None else mdl
  return [i for i in range(frames) if sl.saturated(start + i, side * ask, speed, y, flag, mdl)]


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


# ---------------------------------------------------------------- bad inputs (Rule 2, Carbon bf0898b0)

def _bad(what):
  """(kwargs for run, the name `bad` must give) for one non-finite input."""
  nan = float("nan")
  if what in ("ask", "speed", "yaw"):
    return {what: nan}, {"ask": "desired_lateral_accel", "speed": "speed", "yaw": "yaw_rate"}[what]
  m = model()
  if what == "line1":
    m.laneLines[1].y = [nan]
  elif what == "line2":
    m.laneLines[2].y = [float("inf")]
  else:
    m.laneLineProbs[1] = nan
  return {"mdl": m}, {"line1": "laneLines[1].y[0]", "line2": "laneLines[2].y[0]", "prob1": "laneLineProbs[1]"}[what]


BAD = ["ask", "speed", "yaw", "line1", "line2", "prob1"]


@pytest.mark.parametrize("what", BAD)
def test_a_non_finite_input_drops_the_alert_and_starts_the_curve_over(what):
  sl = SteerLimitPnw()
  assert run(sl, 100) == list(range(HOLD_FRAMES - 1, 100))      # firing
  kw, name = _bad(what)
  assert run(sl, 1, start=100, **kw) == []                       # dropped, never raised
  assert name in sl.bad
  fired = run(sl, 100, start=101)                                 # re-armed: a fresh hold, no stale state
  assert fired and fired[0] == HOLD_FRAMES - 1
  assert sl.bad == ""


@pytest.mark.parametrize("what", ["line1", "line2", "prob1"])
def test_a_non_finite_lane_line_is_seen_on_a_straight(what):
  sl = SteerLimitPnw()
  kw, name = _bad(what)
  run(sl, 1, ask=0.2, yaw=0.0, **kw)
  assert name in sl.bad


def test_a_gate_gap_after_an_alert_re_arms():
  """Carbon bf0898b0 #1: no state spans a gap, whatever came before it."""
  sl = SteerLimitPnw()
  assert run(sl, 100)
  run(sl, 1, start=100, ask=float("nan"))
  fired = run(sl, 100, start=900)
  assert fired and fired[0] == HOLD_FRAMES - 1


# ---------------------------------------------------------------- ReasonLog

def _logs(monkeypatch):
  out = []
  monkeypatch.setattr("openpilot.selfdrive.selfdrived.steer_limit_pnw.cloudlog.error", lambda m, *a: out.append(("E", m)))
  monkeypatch.setattr("openpilot.selfdrive.selfdrived.steer_limit_pnw.cloudlog.warning", lambda m, *a: out.append(("W", m)))
  return out


def test_reason_log_flicker_logs_errors_only(monkeypatch):
  """Carbon 768733b2 #1: a fault on every other frame kills the alert; every line must say so, as an error."""
  out = _logs(monkeypatch)
  rl = ReasonLog("inputs", "Take Control at the PSCM limit is DARK")
  for f in range(2000):
    rl.update(f, "x bad" if f % 2 else "")
  assert len(out) == 4                                            # one line per 5 s, not 1000
  assert all(kind == "E" and "x bad" in m for kind, m in out)


def test_reason_log_never_loses_a_short_fault(monkeypatch):
  out = _logs(monkeypatch)
  rl = ReasonLog("inputs", "Take Control at the PSCM limit is DARK")
  rl.update(0, "a bad")
  rl.update(20, "b bad")                                          # inside the throttle, over at once
  for f in range(21, LOG_EVERY_FRAMES + 1):
    rl.update(f, "")
  assert [k for k, _ in out] == ["E", "E"] and "a bad" in out[0][1] and "b bad" in out[1][1]
  for f in range(LOG_EVERY_FRAMES + 1, 3 * LOG_EVERY_FRAMES):
    rl.update(f, "")
  assert len(out) == 2                                            # quiet once nothing is wrong


def test_reason_log_silent_when_live(monkeypatch):
  out = _logs(monkeypatch)
  rl = ReasonLog("inputs", "Take Control at the PSCM limit is DARK")
  for f in range(3 * LOG_EVERY_FRAMES):
    rl.update(f, "")
  assert out == []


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
  lp = log.Event.new_message(deviceMotion={"inputsOK": inputs_ok, "sensorsOK": pose_ok,
                                       "angularVelocityDevice": {"valid": angvel_ok}}).deviceMotion
  sd.sm.data['deviceMotion'] = lp
  sd.sm.alive['deviceMotion'] = True
  sd.sm.valid['deviceMotion'] = pose_valid
  sd.pose_calibrator.calib_valid = calib
  sd.sm.data['modelV2'] = model()
  sd.sm.alive['modelV2'] = sd.sm.valid['modelV2'] = model_ok


def drive(sd, frames, yaw=None, v=V):
  """Steps selfdrived's frames on from where the last drive() ended (sd.sm.frame keeps counting, as on the car)."""
  sd.calibrated_pose = SimpleNamespace(angular_velocity=SimpleNamespace(yaw=short(RIGHT) if yaw is None else yaw))
  fired = []
  for _ in range(frames):
    sd.sm.frame += 1
    sd.events = Events()
    sd._steer_sat_step(SimpleNamespace(vEgo=v), ASK, ASK, _Lac())
    if EventName.steerSaturated in sd.events.names:
      fired.append(sd.sm.frame)
  return fired


def lightning():
  return SelfdriveD(CP=make_cp("ford", "FORD_F_150_LIGHTNING_MK1"))


def test_selfdrived_lightning_raises_take_control():
  with OpenpilotPrefix():
    sd = lightning()
    assert sd.steer_limit is not None
    feed(sd)
    first = sd.sm.frame + 1
    fired = drive(sd, 120)
    assert fired and fired[0] - first == HOLD_FRAMES - 1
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
    sd.sm.alive['deviceMotion'] = False
    assert drive(sd, 120, yaw=0.0) == []


def test_selfdrived_feed_dropout_logged_after_start_grace(monkeypatch):
  errors, warns = [], []
  monkeypatch.setattr("openpilot.selfdrive.selfdrived.selfdrived.cloudlog.error", lambda m, *a, **k: errors.append(m))
  monkeypatch.setattr("openpilot.selfdrive.selfdrived.selfdrived.cloudlog.warning", lambda m, *a, **k: warns.append(m))
  monkeypatch.setattr("openpilot.selfdrive.selfdrived.selfdrived.cloudlog.exception", lambda m, *a, **k: errors.append(m))
  with OpenpilotPrefix():
    sd = lightning()
    feed(sd, alive=False)
    drive(sd, STEER_LIMIT_DARK_FRAMES - 2)
    assert not any("carStatePnw" in e for e in errors)        # under 1 s dead at start: no false DARK
    drive(sd, 50)
    assert sum("carStatePnw alive=False" in e for e in errors) == 1
    feed(sd)
    drive(sd, 2 * LOG_EVERY_FRAMES)
    # 2: the dead frames after the first line are named once more, then quiet; never a "live" line
    assert sum("carStatePnw" in e for e in errors) == 2 and not any("pscmtakecontrol2pnw" in w and "live" in w for w in warns)


def test_selfdrived_dead_feed_skips_the_step():
  """Carbon 768733b2 #2: a flag seen before the feed died must not fire later, nor shortfall frames counted while it
  was dead fire the moment it is back."""
  with OpenpilotPrefix():
    sd = lightning()
    feed(sd)
    drive(sd, 10, yaw=made(RIGHT))                         # flag seen, the truck makes the turn
    feed(sd, valid=False)
    sd.sm.data['modelV2'] = wide(RIGHT)                    # then wide while the feed is dead
    assert drive(sd, 100) == []
    feed(sd)                                               # back: needs a fresh hold
    first = sd.sm.frame + 1
    fired = drive(sd, 100)
    assert fired and fired[0] - first == HOLD_FRAMES - 1


def test_selfdrived_feed_dead_at_start_skips_the_step_but_logs_later():
  with OpenpilotPrefix():
    sd = lightning()
    feed(sd, alive=False)
    drive(sd, 10)
    assert sd.steer_limit._last_frame == -1                # never stepped


def test_selfdrived_tesla_has_no_pscm_rule():
  with OpenpilotPrefix():
    sd = SelfdriveD(CP=make_cp("tesla", "TESLA_MODEL_S_HW3"))
    assert sd.steer_limit is None
    feed(sd)
    assert drive(sd, 120) == []


@pytest.mark.parametrize("kw", [{"v": float("nan")}, {"v": float("-inf")}, {"v": float("inf")}, {"yaw": float("nan")}])
def test_selfdrived_non_finite_input_is_logged_throttled(monkeypatch, kw):
  errors = []
  monkeypatch.setattr("openpilot.selfdrive.selfdrived.selfdrived.cloudlog.error", lambda m, *a, **k: errors.append(m))
  with OpenpilotPrefix():
    sd = lightning()
    feed(sd)
    assert drive(sd, 2 * LOG_EVERY_FRAMES, **kw) == []
  assert sum("not finite" in e for e in errors) == 2             # one per 5 s


def test_selfdrived_step_failure_logged_per_episode(monkeypatch):
  """Carbon bf0898b0 #3: a later failure is logged too (throttled by time, not by a count that never resets)."""
  seen = []
  monkeypatch.setattr("openpilot.selfdrive.selfdrived.selfdrived.cloudlog.exception", lambda m, *a, **k: seen.append(m))
  with OpenpilotPrefix():
    sd = lightning()
    feed(sd)
    monkeypatch.setattr(sd.steer_limit, "saturated", lambda *a: 1 / 0)
    assert drive(sd, 10) == []
    assert len(seen) == 1 and "NOT deciding" in seen[0]
    drive(sd, LOG_EVERY_FRAMES)
    assert len(seen) == 2


def test_selfdrived_feed_dropout_not_silenced_by_the_input_log(monkeypatch):
  """Carbon bf0898b0 #3: two throttles, so a fresh input-log line never hides the feed going dark (or the reverse)."""
  errors = []
  monkeypatch.setattr("openpilot.selfdrive.selfdrived.selfdrived.cloudlog.error", lambda m, *a, **k: errors.append(m))
  with OpenpilotPrefix():
    sd = lightning()
    feed(sd)
    drive(sd, 5)
    drive(sd, 1, yaw=float("nan"))                         # the input log fires
    feed(sd, valid=False)
    drive(sd, 1, v=float("nan"))                           # mid-drive dropout, at once, with a bad input too
  assert sum("carStatePnw alive=True valid=False" in e for e in errors) == 1


# ---------------------------------------------------------------- card

def _stub(value, send=None):
  sent = []
  return SimpleNamespace(pm=SimpleNamespace(send=send or (lambda name, msg: sent.append((name, msg)))), _dial_gap=False, _cspnw_err=0,
                         _pscmlim_err=0, _pscmlim=SimpleNamespace(value=value),
                         CI=SimpleNamespace(CS=SimpleNamespace(lead_object_dist=12.5, lead_obstacle=True, front_sonar=float("nan"),
                                                                       tesla_autopilot="unavailable",
                                                               speed_cluster_unit="unknown", speed_limit_sign=0., speed_limit_sign_status="unavailable"))), sent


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
  assert m1.carStatePnw.fordObstacle is True
  assert m1.carStatePnw.fordLeadDist == 12.5                   # autostart2pnw
  assert (m3.carStatePnw.pscmLatCtlLim, m3.carStatePnw.pscmLatCtlLimSeen) == (0, False)   # Carbon 0149c694 #4: never a frozen value as live
  assert m3.valid and m3.carStatePnw.fordObstacle and m2.valid is False   # autostart2pnw: Ford's object does not need the decode


def test_card_send_failure_never_escapes_and_has_its_own_counter():
  from openpilot.selfdrive.car.card import Car
  stub, _ = _stub(2, send=lambda *a: (_ for _ in ()).throw(RuntimeError("x")))
  Car._send_car_state_pnw(stub, SimpleNamespace(canValid=True), True)
  assert (stub._cspnw_err, stub._pscmlim_err) == (1, 0)


def test_replay_carries_carstatepnw_from_card_to_selfdrived():
  """port0113: card sends it on every car now (it was the Lightning only), and selfdrived needs it for the FSD guard."""
  from openpilot.selfdrive.test.process_replay.process_replay import CONFIGS
  by_name = {c.proc_name: c for c in CONFIGS}
  assert "carStatePnw" in by_name["card"].subs and "carStatePnw" in by_name["selfdrived"].pubs


def test_frames_constants():
  assert HOLD_FRAMES == round(0.5 / DT_CTRL) and NEAR_HOLD_FRAMES == round(0.3 / DT_CTRL)
  assert RELEASE_FRAMES == round(0.5 / DT_CTRL)
