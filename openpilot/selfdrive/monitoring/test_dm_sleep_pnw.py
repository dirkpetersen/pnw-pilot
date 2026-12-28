"""sleep2pnw / dmturn2pnw / dmstop2pnw: sleep has its own strict counter that DmMode and dm.json never stretch; pose
distraction is relaxed while turning (commaai 5dcaf3bef) and an orange pose alert goes away at a stop (commaai
19d56f685), and neither of those weakens the sleep path."""
import math

import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_DMON
from openpilot.selfdrive.controls.lib.ces_pnw.green_light import attentive_now
from openpilot.selfdrive.monitoring import policy_pnw
from openpilot.selfdrive.monitoring.policy_pnw import PnwDriverMonitoring, PnwDriverMonitorSettings, DistractedType

EventName = log.OnroadEvent.EventName
S = PnwDriverMonitorSettings()
SLEEP_TO_GREEN = S._DISTRACTED_TIME - S._DISTRACTED_PRE_TIME_TILL_TERMINAL      # 3 s
SLEEP_TO_ORANGE = S._DISTRACTED_TIME - S._DISTRACTED_PROMPT_TIME_TILL_TERMINAL  # 5 s
SLEEP_TO_RED = S._DISTRACTED_TIME                                               # 11 s
LONG = 3600.  # a personal relaxed value as it could be in /data/pnw/dm.json


def make_msg(sleep=0., blink=0., yaw=0.):
  ds = log.DriverStateV2.new_message()
  d = ds.leftDriverData
  d.faceOrientation = [0., yaw, 0.]
  d.facePosition = [0., 0.]
  d.faceProb = 1.
  d.leftEyeProb = d.rightEyeProb = 1.
  d.leftBlinkProb = d.rightBlinkProb = blink
  d.faceOrientationStd = [0., 0., 0.]
  d.facePositionStd = [0., 0.]
  d.phoneProb = 0.
  d.sleepProb = sleep
  return ds


AWAKE = make_msg()
ASLEEP = make_msg(sleep=1.)
POSE_DISTRACTED = make_msg(blink=1.)


class _Params:
  def __init__(self):
    self.puts = []

  def get(self, k, return_default=False):
    return None

  def put_bool(self, k, v):
    self.puts.append((k, v))


def _dm(regime):
  dm = PnwDriverMonitoring(settings=PnwDriverMonitorSettings())
  dm.params = _Params()
  dm._dm_tier = None
  dm._dm_highway_t = (LONG, LONG)
  dm._dm_relaxed_t = (LONG, LONG)
  if regime == "off":
    dm._dm_mode = 0
  elif regime == "highway":
    dm._dm_mode, dm._road_relaxed = 1, True
  elif regime == "relaxed":
    dm._dm_mode = 2
  elif regime == "json_relaxed":
    dm._dm_tier = ("relaxed", LONG, LONG)
  dm._apply_dm_timeouts()
  return dm


ALERTS = {"vision": (EventName.driverDistracted1, EventName.driverDistracted2, EventName.driverDistracted3),
          "wheeltouch": (EventName.driverUnresponsive1, EventName.driverUnresponsive2, EventName.driverUnresponsive3)}


def _names(dm):
  """The events selfdrived makes from the message (selfdrived itself: selfdrived/tests/test_dm_events_pnw.py)."""
  m = dm.get_state_packet().driverMonitoringState
  names = [EventName.tooDistracted] if m.lockout or m.alwaysOnLockout else []
  if m.alertLevel.raw:
    names.append(ALERTS[str(m.activePolicy)][m.alertLevel.raw - 1])
  assert sorted(names) == sorted(dm.current_events.names)
  return names


def _run(dm, msgs, touch=None, standstill=None, steer=None, engaged=True):
  n = len(msgs)
  touch = touch or [False] * n
  standstill = standstill or [False] * n
  steer = steer or [0.] * n
  events = []
  for i in range(n):
    dm._update_states(msgs[i], [0, 0, 0], 20., engaged, standstill[i], steering_angle_deg=steer[i])
    dm._update_events(touch[i], engaged, standstill[i], False, 20.)
    events.append(_names(dm))
  return events


def at(t):
  return int(t / DT_DMON)


REGIMES = ["off", "highway", "relaxed", "json_relaxed"]


@pytest.mark.parametrize("regime", REGIMES)
def test_sleep_uses_strict_timers_in_every_dm_mode(regime):
  dm = _dm(regime)
  ev = _run(dm, [ASLEEP] * at(20))
  assert ev[at(SLEEP_TO_GREEN - 0.3)] == []
  assert ev[at(SLEEP_TO_GREEN + 0.3)] == [EventName.driverDistracted1]
  assert ev[at(SLEEP_TO_ORANGE + 0.3)] == [EventName.driverDistracted2]
  assert ev[at(SLEEP_TO_RED + 0.3)] == [EventName.driverDistracted3]
  assert dm.terminal_alert_cnt == 1


@pytest.mark.parametrize("regime", ["highway", "relaxed", "json_relaxed"])
def test_relaxed_pose_timer_is_not_shortened_by_the_sleep_counter(regime):
  # the same 20 s of closed-eye "pose" distraction without sleepProb stays silent on a relaxed tier
  dm = _dm(regime)
  ev = _run(dm, [POSE_DISTRACTED] * at(20))
  assert all(e == [] for e in ev)
  assert dm.awareness_sleep == 1.


def test_wheel_touch_does_not_clear_sleep_while_asleep():
  dm = _dm("relaxed")
  n = at(20)
  ev = _run(dm, [ASLEEP] * n, touch=[True] * n)
  assert ev[at(SLEEP_TO_ORANGE + 0.3)] == [EventName.driverDistracted2]
  assert ev[at(SLEEP_TO_RED + 0.3)] == [EventName.driverDistracted3]


def test_wheel_touch_clears_sleep_only_after_2s_awake():
  dm = _dm("relaxed")
  t0 = SLEEP_TO_ORANGE + 1
  msgs = [ASLEEP] * at(t0) + [AWAKE] * at(3)
  touch = [False] * at(t0) + [True] * at(3)
  ev = _run(dm, msgs, touch=touch)
  assert ev[at(t0 + 1.5)] == [EventName.driverDistracted2]  # touch + 1.5 s awake: not yet
  assert ev[-1] == []
  assert dm.awareness_sleep == 1.


def test_sleep_red_does_not_clear_by_itself():
  # pose red clears after 2 s attention (fork rule); sleep red stays until a touch while awake or a disengage
  dm = _dm("off")
  ev = _run(dm, [ASLEEP] * at(SLEEP_TO_RED + 1) + [AWAKE] * at(10))
  assert ev[-1] == [EventName.driverDistracted3]


def test_sleep_recovers_gradually_not_by_snap_back():
  dm = _dm("off")
  _run(dm, [ASLEEP] * at(SLEEP_TO_ORANGE + 0.5))
  a0 = dm.awareness_sleep
  _run(dm, [AWAKE] * at(1.9))
  assert dm.awareness_sleep == a0  # held during the 2 s awake debounce
  _run(dm, [AWAKE] * 4)
  assert a0 < dm.awareness_sleep < 1.
  _run(dm, [AWAKE] * at(5))
  assert dm.awareness_sleep == 1.


def test_sleep_at_standstill_holds_at_green_like_commaai():
  dm = _dm("relaxed")
  ev = _run(dm, [ASLEEP] * at(30), standstill=[True] * at(30))
  assert all(EventName.driverDistracted2 not in e and EventName.driverDistracted3 not in e for e in ev)


def test_stopping_clears_orange_pose_but_not_orange_sleep():
  stop = SLEEP_TO_ORANGE + 1
  standstill = [False] * at(stop) + [True] * at(5)
  # pose (default tier, same 11 s timeline): orange goes away within 0.5 s of the stop
  ev = _run(_dm("off"), [POSE_DISTRACTED] * at(stop + 5), standstill=standstill)
  assert ev[at(stop - 0.2)] == [EventName.driverDistracted2]
  assert ev[at(stop + 0.5)] == []
  # sleep: the alert stays
  ev = _run(_dm("off"), [ASLEEP] * at(stop + 5), standstill=standstill)
  assert ev[at(stop - 0.2)] == [EventName.driverDistracted2]
  assert ev[at(stop + 4)] == [EventName.driverDistracted2]


@pytest.mark.parametrize("steer,expect_distracted", [(0., True), (-90., False), (90., True)])
def test_turning_allows_head_yaw_toward_the_turn_only(steer, expect_distracted):
  dm = _dm("off")
  # head yaw (driver frame) that is distracted when going straight; steer -90 deg shifts the allowance by min(60 deg * 0.15, 0.39) rad
  msg = make_msg(yaw=-0.55)
  _run(dm, [msg], steer=[steer])
  assert (DistractedType.DISTRACTED_POSE in dm.distracted_types) == expect_distracted
  assert dm.pose.steer_yaw_offset == pytest.approx(math.radians(max(abs(steer) - 30., 0.)) * -math.copysign(1., steer) * 0.15
                                                   if steer else 0.)


def test_turning_does_not_hide_sleep():
  dm = _dm("off")
  ev = _run(dm, [ASLEEP] * at(8), steer=[-90.] * at(8))  # a turn that does relax pose
  assert ev[at(SLEEP_TO_ORANGE + 0.3)] == [EventName.driverDistracted2]


@pytest.mark.parametrize("bad", [float("nan"), -0.5, 1.5, float("inf")])
def test_invalid_sleep_prob_counts_as_asleep_and_is_logged(bad, monkeypatch):
  errors = []
  monkeypatch.setattr(policy_pnw.cloudlog, "error", lambda m, *a, **k: errors.append(m))
  dm = _dm("relaxed")
  ev = _run(dm, [make_msg(sleep=bad)] * at(SLEEP_TO_ORANGE + 0.5))
  assert ev[-1] == [EventName.driverDistracted2]
  assert errors and "invalid sleepProb" in errors[0]
  assert DistractedType.DISTRACTED_SLEEP in dm.distracted_types


def test_awake_real_values_are_not_sleep():
  dm = _dm("off")
  _run(dm, [make_msg(sleep=0.025)] * at(20))  # max awake sleepProb seen in 10 laptop log segments
  assert dm.awareness_sleep == 1.
  assert dm.sleep_alert_1_cnt == 0


def test_excessive_sleep_alerts_lock_out_until_ignition_cycle():
  dm = _dm("relaxed")
  cycle = [ASLEEP] * at(SLEEP_TO_GREEN + 0.5) + [AWAKE] * at(21)
  for _ in range(S._EXCESSIVE_SLEEP_ALERT_LOCKOUT_COUNT - 1):
    _run(dm, cycle)
  assert dm.sleep_alert_1_cnt == S._EXCESSIVE_SLEEP_ALERT_LOCKOUT_COUNT - 1
  assert not dm.too_distracted
  ev = _run(dm, cycle)
  assert dm.too_distracted
  packet = dm.get_state_packet().driverMonitoringState
  assert packet.lockout and packet.lockoutUntilRestart
  assert dm.params.puts == [("DriverTooDistracted", True)]  # once: a second put would undo the clear at ignition on
  assert EventName.tooDistracted in ev[-1]


def test_sleep_alert_count_has_a_cooldown():
  dm = _dm("relaxed")
  # two sleep green alerts 6 s apart count once (20 s cooldown)
  _run(dm, ([ASLEEP] * at(SLEEP_TO_GREEN + 0.5) + [AWAKE] * at(3)) * 2)
  assert dm.sleep_alert_1_cnt == 1


def test_passive_mode_orange_goes_away_at_a_stop():
  # wheel-touch (passive) path, stock single counter: commaai 19d56f685
  no_face = make_msg()
  no_face.leftDriverData.faceProb = 0.
  to_orange = S._AWARENESS_TIME - S._AWARENESS_PROMPT_TIME_TILL_TERMINAL + 1
  # the 30 s face-loss grace comes first: a face must be seen once, then lost for the grace plus the wheel-touch timeline
  t_stop = S._FACE_LOST_GRACE_TIME * DT_DMON + to_orange
  msgs = [AWAKE] + [no_face] * at(t_stop + 5)
  standstill = [False] * (1 + at(t_stop)) + [True] * at(5)
  ev = _run(_dm("off"), msgs, standstill=standstill)
  assert ev[at(t_stop - 0.2)] == [EventName.driverUnresponsive2]
  assert ev[at(t_stop + 1)] == []


# ---- Fable review 921ca9725, findings 1/2/4/7: the sleep counter must not recover without positive awake evidence ----

NO_FACE = make_msg(sleep=1.)
NO_FACE.leftDriverData.faceProb = 0.
HIGH_STD = make_msg(sleep=1.)
HIGH_STD.leftDriverData.faceOrientationStd = [1., 1., 1.]


def _first(ev, name):
  return next((i * DT_DMON for i, e in enumerate(ev) if name in e), None)


def _mix(a, b, frac_a, n):
  # deterministic interleave: frac_a of the frames are `a`
  out, acc = [], 0.
  for _ in range(n):
    acc += frac_a
    if acc >= 1.:
      acc -= 1.
      out.append(a)
    else:
      out.append(b)
  return out


@pytest.mark.parametrize("other", [NO_FACE, HIGH_STD], ids=["face_60pct", "low_std_60pct"])
def test_asleep_with_partial_face_or_std_still_goes_red(other):
  ev = _run(_dm("relaxed"), _mix(ASLEEP, other, 0.6, at(60)))
  # held until green (3 s / 0.6 = 5 s), then the no-evidence frames count too: red at 5 + 8 = 13 s
  assert _first(ev, EventName.driverDistracted1) == pytest.approx(SLEEP_TO_GREEN / 0.6, abs=0.3)
  assert _first(ev, EventName.driverDistracted3) == pytest.approx(SLEEP_TO_GREEN / 0.6 + SLEEP_TO_RED - SLEEP_TO_GREEN, abs=0.3)


@pytest.mark.parametrize("duty", [0.5, 0.7, 0.8])
def test_sleep_prob_flicker_still_goes_red(duty):
  # 0.9 / 0.4 flicker: the 0.4 frames are awake evidence but never 2 s in a row, so the counter only decays or holds
  ev = _run(_dm("relaxed"), _mix(make_msg(sleep=0.9), make_msg(sleep=0.4), duty, at(60)))
  assert _first(ev, EventName.driverDistracted3) == pytest.approx(SLEEP_TO_RED / duty, abs=1.)


@pytest.mark.parametrize("p", [0.49, 0.5])
def test_just_at_or_under_threshold_is_awake(p):
  dm = _dm("off")
  _run(dm, [make_msg(sleep=p)] * at(15))
  assert dm.awareness_sleep == 1. and dm.sleep_lvl == 0


def test_just_over_threshold_is_asleep():
  ev = _run(_dm("off"), [make_msg(sleep=0.51)] * at(15))
  assert _first(ev, EventName.driverDistracted3) == pytest.approx(SLEEP_TO_RED, abs=0.2)


def test_nodding_4s_asleep_2s_head_down_still_goes_red():
  ev = _run(_dm("relaxed"), ([ASLEEP] * at(4) + [NO_FACE] * at(2)) * 6)
  assert _first(ev, EventName.driverDistracted3) is not None


def test_head_drops_out_of_view_at_orange_alert_stays():
  t0 = SLEEP_TO_ORANGE + 1
  ev = _run(_dm("relaxed"), [ASLEEP] * at(t0) + [NO_FACE] * at(60))
  # Carbon: orange must not self-heal when the head droops out of view; the countdown goes on to red at 11 s
  assert all(DM_lvl(e) >= 2 for e in ev[at(t0):])
  assert _first(ev, EventName.driverDistracted3) == pytest.approx(SLEEP_TO_RED, abs=0.2)
  assert all(DM_lvl(e) == 3 for e in ev[at(SLEEP_TO_RED + 0.5):])  # red also past the 30 s face-loss grace


def test_face_lost_before_green_holds_not_decays():
  # one sleepy frame then 20 s of no face (glare): no false sleep alert from the no-evidence frames
  dm = _dm("relaxed")
  ev = _run(dm, [ASLEEP] * at(1) + [NO_FACE] * at(20))
  assert all(not (set(e) & {EventName.driverDistracted2, EventName.driverDistracted3}) for e in ev[:at(20)])
  assert dm.sleep_lvl == 0 and dm.awareness_sleep < 1.


def DM_lvl(names):
  return max((policy_pnw.DM_ALERT_LEVEL.get(n, 0) for n in names), default=0)


def test_touch_held_with_one_awake_frame_every_2_5s_still_alerts():
  frames = []
  for _ in range(24):
    frames += [ASLEEP] * (at(2.5) - 1) + [make_msg(sleep=0.45)]
  n = len(frames)
  ev = _run(_dm("relaxed"), frames, touch=[True] * n)
  assert _first(ev, EventName.driverDistracted3) is not None


def test_touch_held_with_face_lost_frames_still_alerts():
  frames = []
  for _ in range(12):
    frames += [ASLEEP] * (at(4.5) - 1) + [NO_FACE]
  ev = _run(_dm("relaxed"), frames, touch=[True] * len(frames))
  assert _first(ev, EventName.driverDistracted3) is not None


def test_red_then_face_lost_frame_with_wheel_pressed_stays_red():
  dm = _dm("off")
  _run(dm, [ASLEEP] * at(SLEEP_TO_RED + 1))
  ev = _run(dm, [NO_FACE] * at(3), touch=[True] * at(3))
  assert all(EventName.driverDistracted3 in e for e in ev)
  assert dm.awareness_sleep <= 0.


def test_all_nan_model_output_counts_as_asleep(monkeypatch):
  errors = []
  monkeypatch.setattr(policy_pnw.cloudlog, "error", lambda m, *a, **k: errors.append(m))
  nan = float("nan")
  msg = make_msg(sleep=nan)
  d = msg.leftDriverData
  d.faceProb = d.leftEyeProb = d.rightEyeProb = d.leftBlinkProb = d.rightBlinkProb = d.phoneProb = nan
  d.faceOrientation = [nan] * 3
  d.facePosition = [nan] * 2
  d.faceOrientationStd = [nan] * 3
  d.facePositionStd = [nan] * 2
  ev = _run(_dm("relaxed"), [msg] * at(15))
  assert _first(ev, EventName.driverDistracted3) == pytest.approx(SLEEP_TO_RED, abs=0.2)
  assert errors and "invalid sleepProb" in errors[0]


def test_always_on_disengaged_sleep_alerts_but_never_red():
  dm = _dm("relaxed")
  dm.always_on = True
  ev = _run(dm, [ASLEEP] * at(30), engaged=False)
  assert _first(ev, EventName.driverDistracted2) == pytest.approx(SLEEP_TO_ORANGE, abs=0.2)
  assert _first(ev, EventName.driverDistracted3) is None


def test_disengaged_without_always_on_is_quiet_and_resets():
  dm = _dm("relaxed")
  _run(dm, [ASLEEP] * at(SLEEP_TO_ORANGE + 1))
  ev = _run(dm, [ASLEEP] * at(10), engaged=False)
  assert all(e == [] for e in ev) and dm.awareness_sleep == 1.


def test_stop_does_not_lift_red_pose_or_red_sleep():
  stop = SLEEP_TO_RED + 1
  standstill = [False] * at(stop) + [True] * at(3)
  for msg in (POSE_DISTRACTED, ASLEEP):
    ev = _run(_dm("off"), [msg] * at(stop + 3), standstill=standstill)
    assert ev[-1] == [EventName.driverDistracted3]


def test_phone_orange_goes_away_at_a_stop():
  phone = make_msg()
  phone.leftDriverData.phoneProb = 1.
  stop = SLEEP_TO_ORANGE + 1
  ev = _run(_dm("off"), [phone] * at(stop + 3), standstill=[False] * at(stop) + [True] * at(3))
  assert ev[at(stop - 0.2)] == [EventName.driverDistracted2]
  assert ev[at(stop + 0.5)] == []


def test_awareness_status_carries_sleep_red():
  dm = _dm("off")
  _run(dm, [ASLEEP] * at(SLEEP_TO_RED + 1))
  assert dm.get_state_packet().driverMonitoringState.noResponseForceDecel  # controlsd forceDecel


def test_a_sleep_alert_under_the_wheel_touch_rules_is_never_an_attentive_driver():
  dm = _dm("relaxed")
  _run(dm, [ASLEEP] * at(SLEEP_TO_ORANGE + 0.3))
  dm.active_monitoring_mode, dm.driver_distracted = False, False   # low sun or an unclear pose in this very frame
  assert _names(dm) == [EventName.driverDistracted2]
  m = dm.get_state_packet().driverMonitoringState
  assert m.visionPolicyState.faceDetected and not attentive_now(m)


@pytest.mark.parametrize("counter", ["awareness", "awareness_sleep"])
@pytest.mark.parametrize("value, decel", [(0., False), (-0.01, True)])
def test_slow_down_starts_below_zero(counter, value, decel):
  dm = _dm("off")
  setattr(dm, counter, value)
  assert dm.get_state_packet().driverMonitoringState.noResponseForceDecel is decel   # 3devpnw: awarenessStatus < 0


class _SM(dict):
  pass


def _sm(ds, enabled, lateral_only, brake=False):
  from openpilot.cereal import messaging
  sm = _SM()
  cs = messaging.new_message('carState').carState
  cs.vEgo = 25.
  cs.gearShifter = "drive"
  cs.brakePressed = brake
  sm['carState'] = cs
  sd = messaging.new_message('selfdriveState').selfdriveState
  sd.enabled = enabled
  sm['selfdriveState'] = sd
  mads = messaging.new_message('madsState').madsState
  mads.available = True
  mads.lateralOnly = lateral_only
  sm['madsState'] = mads
  mv = messaging.new_message('modelV2').modelV2
  mv.meta.disengagePredictions.brakeDisengageProbs = [0.]
  sm['modelV2'] = mv
  lc = messaging.new_message('extrinsicsCalibration').extrinsicsCalibration
  lc.rpyCalib = [0., 0., 0.]
  sm['extrinsicsCalibration'] = lc
  sm['driverStateV2'] = ds
  return sm


@pytest.mark.parametrize("enabled,lateral_only,expect", [(True, False, True), (False, True, True), (False, False, False)])
def test_run_step_sleep_runs_under_mads_lateral_only(enabled, lateral_only, expect):
  dm = _dm("relaxed")
  ev = []
  for _ in range(at(SLEEP_TO_ORANGE + 0.5)):
    dm.run_step(_sm(ASLEEP, enabled, lateral_only))
    ev.append(_names(dm))
  assert (EventName.driverDistracted2 in ev[-1]) == expect


# ---- dmSleep telemetry (sleeplog_pnw) ----

def _logger(lines, t):
  from openpilot.selfdrive.monitoring.sleeplog_pnw import SleepLogger
  return SleepLogger(write_fn=lines.append, threaded=False, clock=lambda: t[0])


def test_sleeplog_one_record_per_second_only_while_active():
  import json
  lines, t = [], [0.]
  lg = _logger(lines, t)
  dm = _dm("off")
  for i in range(at(5)):
    _run(dm, [make_msg(sleep=0.3 if i == 5 else 0.01)], engaged=i < at(2.5))
    lg.step(dm, dm.sleep_prob)
    t[0] += DT_DMON
  recs = [json.loads(x) for x in lines]
  assert len(recs) == 2  # 2 s engaged, nothing after the disengage
  assert recs[0]["ev"] == "dmSleep" and recs[0]["spMax"] == 0.3 and recs[0]["spN"] == recs[0]["face"] > 0
  assert recs[0]["aw"] == 1. and recs[0]["lvl"] == 0 and recs[0]["n1"] == 0 and recs[0]["lock"] is False


def test_sleeplog_counts_invalid_values():
  import json
  lines, t = [], [0.]
  lg = _logger(lines, t)
  dm = _dm("off")
  for _ in range(at(1.2)):
    _run(dm, [make_msg(sleep=float("nan"))])
    lg.step(dm, float("nan"))
    t[0] += DT_DMON
  rec = json.loads(lines[0])
  assert rec["spMax"] is None and rec["spN"] == 0 and rec["spBad"] > 0


def test_sleeplog_write_failure_is_logged(monkeypatch):
  from openpilot.selfdrive.monitoring import sleeplog_pnw
  logged = []
  monkeypatch.setattr(sleeplog_pnw.cloudlog, "exception", lambda m, *a, **k: logged.append(m))

  def boom(_line):
    raise OSError("disk full")
  t = [0.]
  lg = sleeplog_pnw.SleepLogger(write_fn=boom, threaded=False, clock=lambda: t[0])
  dm = _dm("off")
  for _ in range(at(1.2)):
    _run(dm, [AWAKE])
    lg.step(dm, 0.)
    t[0] += DT_DMON
  assert lg.write_errors == 1 and "FAILED" in logged[0]


def test_looking_back_at_the_road_at_a_stop_clears_orange_at_once():
  # Carbon finding 4: the stop lift must not need the driver to stay distracted
  stop = SLEEP_TO_ORANGE + 1
  msgs = [POSE_DISTRACTED] * at(stop) + [AWAKE] * at(3)
  ev = _run(_dm("off"), msgs, standstill=[False] * at(stop) + [True] * at(3))
  assert ev[at(stop - 0.2)] == [EventName.driverDistracted2]
  assert ev[at(stop) + 1] == []


def test_sleeplog_writes_nothing_when_run_step_did_not_run():
  # Fable round 2 finding 1: stale DM state (sleep_active still True) must not be logged, e.g. in Park
  lines, t = [], [0.]
  lg = _logger(lines, t)
  dm = _dm("off")
  _run(dm, [ASLEEP] * at(4))
  assert dm.sleep_active
  for _ in range(at(3)):
    lg.step(dm, 0.9, active=False)
    t[0] += DT_DMON
  assert lines == []


def test_sleeplog_counts_asleep_frames():
  import json
  lines, t = [], [0.]
  lg = _logger(lines, t)
  dm = _dm("off")
  for i in range(at(1.2)):
    _run(dm, [ASLEEP if i < 7 else AWAKE])
    lg.step(dm, dm.sleep_prob)
    t[0] += DT_DMON
  rec = json.loads(lines[0])
  assert rec["asleepN"] == 7 and rec["drop"] == 0


def test_sleeplog_drops_records_when_the_writer_queue_is_full(monkeypatch):
  import threading
  from openpilot.selfdrive.monitoring import sleeplog_pnw
  errors = []
  monkeypatch.setattr(sleeplog_pnw.cloudlog, "error", lambda m, *a, **k: errors.append(m))
  release, written = threading.Event(), []

  def slow(line):
    release.wait(5.)
    written.append(line)
  t = [0.]
  lg = sleeplog_pnw.SleepLogger(write_fn=slow, threaded=True, clock=lambda: t[0])
  dm = _dm("off")
  import time as _time
  made = 0
  for _ in range(at(8.2)):
    _run(dm, [AWAKE])
    dropped = lg.dropped
    if lg.step(dm, 0.) is not None or lg.dropped > dropped:
      made += 1
      deadline = _time.monotonic() + 2.
      while made == 1 and not lg._q.empty() and _time.monotonic() < deadline:
        _time.sleep(0.01)  # let the writer take the first record and block on it
    t[0] += DT_DMON
  # 1 record in the blocked writer, QUEUE_MAX waiting, the rest dropped; one writer thread only
  assert made > 1 + sleeplog_pnw.QUEUE_MAX
  assert lg.dropped == made - 1 - sleeplog_pnw.QUEUE_MAX and errors and "dropped" in errors[0]
  assert sum(th.name == "dmsleeplog" for th in threading.enumerate()) == 1
  release.set()
  lg._q.join()
  assert len(written) == 1 + sleeplog_pnw.QUEUE_MAX


# ---- Carbon round 2 ----

def test_always_on_disengage_from_sleep_red_clears_it():
  dm = _dm("relaxed")
  dm.always_on = True
  _run(dm, [ASLEEP] * at(SLEEP_TO_RED + 1))
  assert dm.sleep_lvl == 3
  t_before = dm.terminal_time
  ev = _run(dm, [AWAKE] * at(3), engaged=False)
  assert all(DM_lvl(e) < 3 for e in ev) and dm.awareness_sleep == 1.
  assert dm.terminal_time == t_before


def test_always_on_orange_sleep_blocks_engagement():
  dm = _dm("relaxed")
  dm.always_on = True
  ev = _run(dm, [ASLEEP] * at(15), engaged=False)
  onset = _first(ev, EventName.driverDistracted2)
  assert onset == pytest.approx(SLEEP_TO_ORANGE, abs=0.2)
  assert EventName.tooDistracted in ev[at(onset)]
  assert EventName.tooDistracted not in ev[at(SLEEP_TO_GREEN + 0.5)]
  assert EventName.tooDistracted in ev[-1]


def test_driver_view_demo_does_not_run_the_sleep_counter():
  dm = _dm("relaxed")
  for _ in range(at(45)):
    dm.run_step(_sm(ASLEEP, False, False), demo=True)
  assert not dm.sleep_active and dm.awareness_sleep == 1.
  assert dm.sleep_alert_1_cnt == 0 and dm.terminal_time == 0 and not dm.too_distracted


# ---- Carbon round 3 (wt-merge review): MADS steering alone, DisableSleepDetection, spMax only from face frames ----

def _no_entry(dm):
  # what selfdrived does with the DM events: engageable = not NO_ENTRY; madsresume2pnw refuses on it (gate noEntry)
  from openpilot.selfdrive.selfdrived.events import ET, Events
  ev = Events()
  for name in _names(dm):
    ev.add(name)
  return ev.contains(ET.NO_ENTRY)


@pytest.mark.parametrize("enabled,lateral_only,expect_block", [(False, True, True), (True, False, False)])
def test_mads_steering_alone_orange_and_red_sleep_block_engagement(enabled, lateral_only, expect_block):
  dm = _dm("relaxed")
  assert not dm.always_on
  blocked, names = [], []
  for _ in range(at(SLEEP_TO_RED + 2)):
    dm.run_step(_sm(ASLEEP, enabled, lateral_only))
    blocked.append(_no_entry(dm))
    names.append(_names(dm))
  assert not any(blocked[:at(SLEEP_TO_ORANGE - 0.2)])  # green alone does not block
  assert EventName.driverDistracted2 in names[at(SLEEP_TO_ORANGE + 0.5)]
  assert blocked[at(SLEEP_TO_ORANGE + 0.5)] is expect_block  # orange
  assert EventName.driverDistracted3 in names[-1]
  assert blocked[-1] is expect_block  # red


def test_disable_sleep_detection_no_alert_no_decel_no_lockout_and_no_counting():
  dm = _dm("relaxed")
  dm.sleep_disabled = True
  for _ in range(at(SLEEP_TO_RED + 5)):
    dm.run_step(_sm(ASLEEP, False, True))
    assert _names(dm) == [] and not _no_entry(dm)
    assert not dm.get_state_packet().driverMonitoringState.noResponseForceDecel  # no forceDecel
  assert not dm.too_distracted and dm.terminal_time == 0
  assert dm.sleep_lvl == 0 and dm.awareness_sleep == 1. and dm.sleep_alert_1_cnt == 0  # nothing to fire later
  assert dm.sleep_active  # the dmSleep telemetry still runs
  assert DistractedType.DISTRACTED_SLEEP not in dm.distracted_types and not dm.driver_distracted


def test_turning_sleep_detection_back_on_starts_fresh():
  # Carbon round 4 finding 2: a red counter must not survive a disable/enable cycle
  dm = _dm("relaxed")
  for _ in range(at(SLEEP_TO_RED + 1)):
    dm.run_step(_sm(ASLEEP, True, False))
  assert dm.sleep_lvl == 3
  dm.sleep_disabled = True
  dm.run_step(_sm(AWAKE, True, False))
  dm.sleep_disabled = False
  dm.run_step(_sm(AWAKE, True, False))
  assert _names(dm) == [] and dm.get_state_packet().driverMonitoringState.visionPolicyState.awarenessPercent == 100


def _red_then(dm, frames):
  for _ in range(at(SLEEP_TO_RED + 1)):
    dm.run_step(_sm(ASLEEP, True, False))
  assert dm.sleep_lvl == 3
  names = []
  for ds, brake in frames:
    dm.run_step(_sm(ds, False, True, brake=brake))  # the brake ends cruise, MADS keeps steering
    names.append(_names(dm))
  return names


def test_mads_brake_and_awake_clears_sleep_red_before_the_lockout():
  # Carbon round 4 finding 1: brake (cruise off, MADS steers on) + 2 s seen awake clears red
  dm = _dm("relaxed")
  names = _red_then(dm, [(AWAKE, True)] * at(2.5) + [(AWAKE, False)] * at(1))
  assert EventName.driverDistracted3 not in names[-1] and dm.sleep_lvl == 0
  assert not dm.too_distracted and dm.terminal_time < S._MAX_TERMINAL_DURATION


def test_mads_brake_tap_then_awake_clears_sleep_red():
  dm = _dm("relaxed")
  names = _red_then(dm, [(AWAKE, True)] * at(0.3) + [(AWAKE, False)] * at(2.5))
  assert EventName.driverDistracted3 not in names[-1]


@pytest.mark.parametrize("frames", [
  [(ASLEEP, True)] * at(5),                                  # still seen asleep, foot on the brake
  [(ASLEEP, True)] * at(1) + [(AWAKE, False)] * at(5),       # braked while asleep, then no brake once awake
  [(AWAKE, False)] * at(5),                                  # awake, but no brake and no touch
])
def test_mads_sleep_red_stays_without_a_brake_while_awake(frames):
  dm = _dm("relaxed")
  names = _red_then(dm, frames)
  assert EventName.driverDistracted3 in names[-1]


def test_disable_sleep_detection_keeps_pose_alerts():
  dm = _dm("off")
  dm.sleep_disabled = True
  ev = _run(dm, [POSE_DISTRACTED] * at(SLEEP_TO_RED + 1))
  assert EventName.driverDistracted3 in ev[-1]


def test_sleep_status_text():
  dm = _dm("off")
  assert dm.sleep_status() == "on, 0 of 15 sleep alerts this drive"
  dm.sleep_disabled = True
  assert dm.sleep_status() == "off, sleep is only logged"
  dm.too_distracted = True  # a lockout from any cause, also after a dmonitoringd restart (count back at 0)
  assert dm.sleep_status().startswith("off, engagement blocked")
  dm.sleep_disabled = False
  assert dm.sleep_status().startswith("on, engagement blocked")


def test_dmonitoringd_toggle_reader_and_status_writer(monkeypatch):
  from openpilot.common.params import UnknownKeyName
  from openpilot.selfdrive.monitoring import dmonitoringd as D
  errors = []
  monkeypatch.setattr(D.cloudlog, "error", lambda m, *a, **k: errors.append(m))

  class P:
    def __init__(self, val):
      self.val, self.puts = val, []

    def get_bool(self, k):
      assert k == "DisableSleepDetection"
      if self.val is None:
        raise UnknownKeyName(k)
      return self.val

    def put(self, k, v):
      if self.val is None:
        raise UnknownKeyName(k)
      self.puts.append((k, v))
  assert D.read_sleep_disabled(P(True)) is True and D.read_sleep_disabled(P(False)) is False
  assert D.read_sleep_disabled(P(None)) is False and "stays ON" in errors[-1]  # unreadable: feature stays on, loudly
  dm, p = _dm("off"), P(False)
  last = D.publish_sleep_status(p, dm, None)
  last = D.publish_sleep_status(p, dm, last)
  assert p.puts == [("SleepDetectionStatus", "on, 0 of 15 sleep alerts this drive")]  # change-only
  dm.sleep_disabled = True
  D.publish_sleep_status(p, dm, last)
  assert p.puts[-1] == ("SleepDetectionStatus", "off, sleep is only logged")
  D.publish_sleep_status(P(None), dm, None)  # unregistered key: logged, dmonitoringd keeps running
  assert "not registered" in errors[-1]


def test_sleeplog_still_logs_when_disabled():
  import json
  lines, t = [], [0.]
  lg = _logger(lines, t)
  dm = _dm("off")
  dm.sleep_disabled = True
  for _ in range(at(1.2)):
    _run(dm, [ASLEEP])
    lg.step(dm, 1.)
    t[0] += DT_DMON
  rec = json.loads(lines[0])
  assert rec["off"] is True and rec["asleepN"] > 0 and rec["spMax"] == 1.  # raw evidence
  assert rec["aw"] == 1. and rec["lvl"] == 0 and rec["n1"] == 0  # the counter does not run


def test_sleeplog_spmax_ignores_frames_without_a_face():
  import json
  lines, t = [], [0.]
  lg = _logger(lines, t)
  dm = _dm("off")
  no_face = make_msg(sleep=0.45)
  no_face.leftDriverData.faceProb = 0.1
  for i in range(at(1.2)):
    msg = no_face if i == 3 else make_msg(sleep=0.02)
    _run(dm, [msg])
    lg.step(dm, msg.leftDriverData.sleepProb)
    t[0] += DT_DMON
  rec = json.loads(lines[0])
  assert rec["spMax"] == 0.02 and rec["spN"] == rec["face"] > 0 and rec["off"] is False
