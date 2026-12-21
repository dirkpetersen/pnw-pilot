"""sleep2pnw / dmturn2pnw / dmstop2pnw: sleep has its own strict counter that DmMode and dm.json never stretch; pose
distraction is relaxed while turning (commaai 5dcaf3bef) and an orange pose alert goes away at a stop (commaai
19d56f685), and neither of those weakens the sleep path."""
import math

import pytest

from cereal import log
from openpilot.common.realtime import DT_DMON
from openpilot.selfdrive.monitoring import helpers
from openpilot.selfdrive.monitoring.helpers import DriverMonitoring, DRIVER_MONITOR_SETTINGS, DistractedType
from openpilot.system.hardware import HARDWARE

EventName = log.OnroadEvent.EventName
S = DRIVER_MONITOR_SETTINGS(device_type=HARDWARE.get_device_type())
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
    self.puts = {}

  def put_bool_nonblocking(self, k, v):
    self.puts[k] = v

  def get(self, k, return_default=False):
    return None


def _dm(regime):
  dm = DriverMonitoring(settings=DRIVER_MONITOR_SETTINGS(device_type=HARDWARE.get_device_type()))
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


def _run(dm, msgs, touch=None, standstill=None, steer=None, engaged=True):
  n = len(msgs)
  touch = touch or [False] * n
  standstill = standstill or [False] * n
  steer = steer or [0.] * n
  events = []
  for i in range(n):
    dm._update_states(msgs[i], [0, 0, 0], 20., engaged, standstill[i], steering_angle_deg=steer[i])
    dm._update_events(touch[i], engaged, standstill[i], False, 20.)
    events.append(dm.current_events.names)
  return events


def at(t):
  return int(t / DT_DMON)


REGIMES = ["off", "highway", "relaxed", "json_relaxed"]


@pytest.mark.parametrize("regime", REGIMES)
def test_sleep_uses_strict_timers_in_every_dm_mode(regime):
  dm = _dm(regime)
  ev = _run(dm, [ASLEEP] * at(20))
  assert ev[at(SLEEP_TO_GREEN - 0.3)] == []
  assert ev[at(SLEEP_TO_GREEN + 0.3)] == [EventName.preDriverDistracted]
  assert ev[at(SLEEP_TO_ORANGE + 0.3)] == [EventName.promptDriverDistracted]
  assert ev[at(SLEEP_TO_RED + 0.3)] == [EventName.driverDistracted]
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
  assert ev[at(SLEEP_TO_ORANGE + 0.3)] == [EventName.promptDriverDistracted]
  assert ev[at(SLEEP_TO_RED + 0.3)] == [EventName.driverDistracted]


def test_wheel_touch_while_awake_clears_sleep():
  dm = _dm("relaxed")
  msgs = [ASLEEP] * at(SLEEP_TO_ORANGE + 1) + [AWAKE] * at(1)
  touch = [False] * at(SLEEP_TO_ORANGE + 1) + [True] * at(1)
  ev = _run(dm, msgs, touch=touch)
  assert ev[at(SLEEP_TO_ORANGE + 0.5)] == [EventName.promptDriverDistracted]
  assert ev[-1] == []
  assert dm.awareness_sleep == 1.


def test_sleep_red_does_not_clear_by_itself():
  # pose red clears after 2 s attention (fork rule); sleep red stays until a touch while awake or a disengage
  dm = _dm("off")
  ev = _run(dm, [ASLEEP] * at(SLEEP_TO_RED + 1) + [AWAKE] * at(10))
  assert ev[-1] == [EventName.driverDistracted]


def test_sleep_recovers_gradually_not_by_snap_back():
  dm = _dm("off")
  _run(dm, [ASLEEP] * at(SLEEP_TO_ORANGE + 0.5))
  a0 = dm.awareness_sleep
  _run(dm, [AWAKE])
  assert a0 < dm.awareness_sleep < 1.
  _run(dm, [AWAKE] * at(5))
  assert dm.awareness_sleep == 1.


def test_sleep_at_standstill_holds_at_green_like_commaai():
  dm = _dm("relaxed")
  ev = _run(dm, [ASLEEP] * at(30), standstill=[True] * at(30))
  assert all(EventName.promptDriverDistracted not in e and EventName.driverDistracted not in e for e in ev)


def test_stopping_clears_orange_pose_but_not_orange_sleep():
  stop = SLEEP_TO_ORANGE + 1
  standstill = [False] * at(stop) + [True] * at(5)
  # pose (default tier, same 11 s timeline): orange goes away within 0.5 s of the stop
  ev = _run(_dm("off"), [POSE_DISTRACTED] * at(stop + 5), standstill=standstill)
  assert ev[at(stop - 0.2)] == [EventName.promptDriverDistracted]
  assert ev[at(stop + 0.5)] == []
  # sleep: the alert stays
  ev = _run(_dm("off"), [ASLEEP] * at(stop + 5), standstill=standstill)
  assert ev[at(stop - 0.2)] == [EventName.promptDriverDistracted]
  assert ev[at(stop + 4)] == [EventName.promptDriverDistracted]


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
  assert ev[at(SLEEP_TO_ORANGE + 0.3)] == [EventName.promptDriverDistracted]


@pytest.mark.parametrize("bad", [float("nan"), -0.5, 1.5, float("inf")])
def test_invalid_sleep_prob_counts_as_asleep_and_is_logged(bad, monkeypatch):
  errors = []
  monkeypatch.setattr(helpers.cloudlog, "error", lambda m, *a, **k: errors.append(m))
  dm = _dm("relaxed")
  ev = _run(dm, [make_msg(sleep=bad)] * at(SLEEP_TO_ORANGE + 0.5))
  assert ev[-1] == [EventName.promptDriverDistracted]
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
  assert dm.params.puts == {"DriverTooDistracted": True}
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
  assert ev[at(t_stop - 0.2)] == [EventName.promptDriverUnresponsive]
  assert ev[at(t_stop + 1)] == []
