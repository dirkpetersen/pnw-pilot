"""port0113: 0.11.1 had a 1 s laneChangeFinishing phase after each lane change. Upstream removed it, so our own pause keeps the
next AUTO change at least as far away as today. A nudge does not wait."""
from types import SimpleNamespace

import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib import desire_helper as D

State = log.LaneChangeState


def cs(blinker=True, torque=0.):
  return SimpleNamespace(vEgo=30., leftBlinker=blinker, rightBlinker=False, steeringPressed=torque != 0., steeringTorque=torque,
                         leftBlindspot=False, rightBlindspot=False)


def after_one_change():
  """A DesireHelper right after a finished auto change with the blinker still on, then off for one tick."""
  dh = D.DesireHelper()
  dh.nudgeless_supported = dh.nudgeless_lane_change = True
  dh.update(cs(blinker=False), True, 0.)
  for _ in range(100):
    dh.update(cs(), True, 1.)
    if dh.lane_change_state == State.laneChangeStarting:
      break
  assert dh.lane_change_state == State.laneChangeStarting
  for _ in range(100):
    dh.update(cs(blinker=False), True, 0.)
    if dh.lane_change_state == State.off:
      return dh
  raise AssertionError("the change did not end")


def seconds_to_start(dh, torque=0.):
  for i in range(200):
    dh.update(cs(torque=torque if i > 1 else 0.), True, 0.)
    if dh.lane_change_state == State.laneChangeStarting:
      return i * DT_MDL
  raise AssertionError("no lane change")


def test_next_auto_change_waits_for_the_pause():
  t = seconds_to_start(after_one_change())
  assert t == pytest.approx(1. + D.AUTO_LANE_CHANGE_DELAY, abs=3 * DT_MDL)


def test_a_nudge_does_not_wait():
  assert seconds_to_start(after_one_change(), torque=1.) < 0.3


def test_the_first_change_has_no_pause():
  dh = D.DesireHelper()
  dh.nudgeless_supported = dh.nudgeless_lane_change = True
  dh.update(cs(blinker=False), True, 0.)
  assert seconds_to_start(dh) == pytest.approx(D.AUTO_LANE_CHANGE_DELAY, abs=3 * DT_MDL)
