"""jlswitch2pnw: the choice between the two models, its fades, the early hand-over, and the big model that drives."""
import functools
import gc
import math
import os
import random
import subprocess
import sys
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest
import tinygrad.device

from opendbc.car.structs import car
from openpilot.cereal import log, messaging
from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.setspeed_shadow_pnw import model_confidence
from openpilot.selfdrive.controls.lib.stop_hold import StopHold
from openpilot.selfdrive.modeld import modeld as M
from openpilot.selfdrive.modeld.constants import Plan
from openpilot.selfdrive.modeld.fill_model_msg import PublishState, fill_model_msg
from openpilot.selfdrive.modeld.parse_model_outputs import Parser
from openpilot.system.jetlink_pnw import adapter as J, early as E, shadowd, switch as S, tap
from openpilot.system.jetlink_pnw.tests.loopback import BIG, FRAME, SLICES, SMALL, SPEC, Drive, Server, ShadowProcess, Small, plan, raw_output
from openpilot.system.jetlink_pnw.tests.test_modeld import LIGHTNING, STOCK_SERVICES, blink, published
from openpilot.system.jetlink_pnw.tests.test_shadowd import Bus, Client, message
from tinygrad.device import Buffer
from tinygrad.tensor import Tensor

FRAME_NS = 50_000_000


@pytest.fixture(autouse=True)
def lost_file(tmp_path, monkeypatch):
  monkeypatch.setattr(J, "LOST", tmp_path / "lost")
  monkeypatch.setattr(J, "DRIVES", tmp_path / "drives")
  monkeypatch.setattr(J, "REFUSED", tmp_path / "refused")


class Clock:
  """Time goes on by 1 us at each look, and in a sleep. So a busy laptop changes nothing, and all of the real limits hold."""
  now = 1000.

  def monotonic(self):
    self.now += 1e-6
    return self.now

  def monotonic_ns(self):
    return int(self.monotonic() * 1e9)

  def sleep(self, s):
    self.now += s


@pytest.fixture(autouse=True)
def clock(monkeypatch):
  monkeypatch.setattr(S, "time", Clock())


@pytest.fixture
def real_clock(monkeypatch, clock):
  """For modeld's real loop with jetlink_shadowd on a thread. How long the laptop takes is not the subject there."""
  monkeypatch.setattr(S, "time", time)
  monkeypatch.setattr(S, "CHOOSE_S", 1.)
  monkeypatch.setattr(S, "SLOW_S", 1.)


@pytest.fixture
def no_rails(monkeypatch):
  """The two models may be as far apart as they like: for the tests of the fade alone."""
  monkeypatch.setattr(S, "rails", lambda big, small, v, path=0.: (big, ""))
  monkeypatch.setattr(S, "lateral_room", lambda v: math.inf)
  monkeypatch.setattr(S, "path_difference", lambda big, small, v: 0.0)


class Road:
  """Choice at 20 Hz, 40 ms after the camera. Each frame's answer is for the frame `age` before it, or none. rows = (out, source)."""
  def __init__(self, v=20.0, big=(0.0, 0.0, False), small=(0.0, 0.0, False)):
    self.c, self.v, self.big, self.small, self.blocked, self.signal = S.Choice(), v, big, small, False, False
    self.coming: list = []   # late answers that are not here yet
    self.raw: float | None = None   # the big model's wish before the smoothing. None: a settled one, as in `big`
    self.frame, self.history, self.answer, self.rows, self.said, self.parked = 1000, 500, None, [], [], False

  def go(self, n=1, age=0, every=1, late=False, **bad):
    """`every`: 2 = an answer only for every second frame. late: it comes 48 ms after the camera, so with the next frame's."""
    for _ in range(n):
      self.frame += 1
      now = self.frame * FRAME_NS
      if age is not None and self.frame % every == 0:
        self.history += 1
        a = S.Answer(self.frame - age, now - 20_000_000, "", self.history, *self.big, eof_ns=now - 40_000_000 - age * FRAME_NS,
                     raw=self.big[1] if self.raw is None else self.raw)
        came, self.coming = [*self.coming, a._replace(**bad)], []
        if late:
          self.coming = [came.pop()._replace(made_ns=now + 8_000_000)]
      else:
        came, self.coming = self.coming, []
      self.answer = came[-1] if came else self.answer
      self.changed = self.c.step(self.answer, self.frame, now, self.v, self.small, self.blocked, eof_ns=now - 40_000_000,
                                 earlier=came[:-1], parked=self.parked, signal=self.signal)
      self.rows.append((self.c.out, self.c.source))
      self.said.append((self.c.big, self.c.reason))
    return self

  def to_big(self):
    self.go(S.GOOD_FRAMES)
    assert self.c.big
    return self

  def lose(self):
    """No last answer to hold: out at this frame."""
    return self.go(drop="link lost: x")


def history_of(r):
  """(big, reason) of every frame."""
  return r.said


# -- the choice ----------------------------------------------------------------------------

def test_the_big_model_comes_after_two_good_seconds_and_goes_at_once(no_rails):
  r = Road(big=(.001, .5, True)).go(S.GOOD_FRAMES - 1)
  assert not r.c.big and r.c.reason == S.COMING_BACK and S.GOOD_FRAMES * DT_MDL == 2.0
  assert r.go().c.big and r.c.reason == "" and r.changed
  assert not r.go(drop="link lost: x").c.big and r.c.reason == "link lost: x" and r.changed, "the first frame"
  assert r.c.out[2] is False and r.c.since_good_ms == 50 and r.c.missing


def test_a_link_that_is_always_one_frame_late_never_drives():
  """The late copy."""
  assert not any(big for big, _ in history_of(Road().go(4000, age=1)))
  r = Road().to_big().go(S.PROVING_FRAMES)
  assert r.go(S.HOLDS, age=1).c.big and r.c.held_by_age == [S.HOLDS, 0, 0, 0]
  assert not r.go(200, age=1).c.big and r.c.changes == 1, "and one that drives is out"


@pytest.mark.parametrize("age", [1, 2, 3, 4])
def test_answers_in_a_row_that_are_late_but_young_drive_until_80(age):
  """2026-12-27: one stall of the laptop, then each answer is late for 5 to 17 frames. 37 of 96 losses, and in nearly all the answer was usable."""
  r = Road().to_big().go(S.PROVING_FRAMES)
  assert r.go(S.HOLDS_MAX // age, age=age).c.big and r.c.gap == S.HOLDS_MAX // age and r.c.changes == 0
  assert not r.go(age=age).c.big and r.c.reason == S.TOO_MANY_HELD


def test_the_stall_of_the_truck_is_no_loss_and_a_dead_link_after_late_answers_is():
  """04d0, 12:00:16: the answers in hand are 1, 2, 2, 1, 1, 1 frames old, then in time."""
  r = Told().to_big().go(S.PROVING_FRAMES)
  for age in (1, 2, 2, 1, 1, 1):
    assert r.go(age=age).c.big and not r.c.missing
  assert r.go(60).c.big and r.c.changes == 0 and r.told == []
  r.go(10, age=1)   # the last one is 1 frame old already, so 3 more frames may use it
  assert r.go(S.HOLDS - 1, age=None).c.big and not r.go(age=None).c.big and r.c.reason == S.LATE and r.c.changes == 1


def test_a_late_answer_on_a_rail_is_still_a_loss_in_a_long_row():
  r = Road().to_big().go(S.PROVING_FRAMES).go(8, age=1)
  r.big = (.01, 0., False)
  assert not r.go(age=1).c.big and r.c.reason == S.TOO_FAR


@pytest.mark.parametrize("gap", [1, 4])
def test_jetlinks_rule_four_frames_may_use_the_last_answer(gap):
  r = Told().to_big().go(S.PROVING_FRAMES - 1)
  for _ in range(20):
    assert all(r.go(age=None).c.big and not r.c.new and not r.c.missing for _ in range(gap))
    assert r.go(60).c.big
  assert r.c.changes == 0 and r.told == [] and r.c.held_by_age == [20] * gap + [0] * (4 - gap)
  assert not r.go(5, age=None).c.big and r.c.changes == 1 and r.c.reason == S.LATE, "the 5th in a row"
  assert r.go(5, age=None).c.changes == 1, "once"
  assert not r.go(S.GOOD_FRAMES - 1).c.big and r.go().c.big


def test_more_than_80_held_in_10_s_are_a_loss():
  r = Road().to_big().go(S.PROVING_FRAMES)
  for _ in range(100):   # exactly 80 of 200, for ever
    r.go().go(age=None).go(2).go(age=None)
  assert r.c.big and r.c.changes == 0
  assert r.go().go(2, age=None).c.reason == S.TOO_MANY_HELD and r.c.changes == 1


def test_late_answers_in_a_row_count_as_what_they_are_one_frame_old():
  """Neon and Carbon r10: the pattern of the truck, 4 answers in a row 1 ms too late. Each cost its place in the row, 10 for 4."""
  r = Road().to_big()
  for _ in range(100):   # 72 to 80 of 200
    assert r.go().go(4, age=1).go(6).c.big, r.c.reason
  assert r.c.changes == 0 and r.c.held_by_age == [400, 0, 0, 0]


def test_an_answer_counts_by_its_frames_when_modeld_drops_some():
  r = Road().to_big()
  r.frame += 2   # the camera's frames that modeld did not get
  assert not r.go(age=None).c.big and r.c.reason == S.LATE, "3 frames old, right after the change"
  r = Road().to_big().go(S.PROVING_FRAMES)
  r.frame += 2
  assert r.go(age=None).c.big and list(r.c.holds)[-1] == 3


def test_four_in_a_row_twice_a_second_are_a_loss_soon():
  """Neon r9, 5: 80 of 200 too, but the car steers with values that are up to 0.2 s old."""
  r = Road().to_big().go(S.PROVING_FRAMES)
  for _ in range(8):
    assert r.go(6).go(4, age=None).c.big
  assert r.go(6).go(age=None).c.reason == S.TOO_MANY_HELD


@pytest.mark.parametrize("before", [0, 5, S.PROVING_FRAMES - 4])
def test_two_in_a_row_are_held_right_after_the_change_and_three_are_a_loss(before):
  """The first drive in the truck: 5 losses in 20 s, each by one late answer 0.2 to 0.7 s after the change."""
  assert (S.HOLDS, S.HOLDS_MAX, S.HOLDS_FRAMES * DT_MDL, S.PROVING_FRAMES) == (4, 80, 10., 20)
  r = Road().to_big().go(before)
  assert r.go(2, age=None).c.big and not r.go(age=None).c.big and r.c.changes == 1 and r.c.reason == S.LATE
  r = Road().to_big().go(before)
  for _ in range(5):
    assert r.go(2, age=None).c.big and r.go().c.big


def test_after_the_frames_of_proof_three_in_a_row_are_held():
  assert Road().to_big().go(S.PROVING_FRAMES - 3).go(3, age=None).c.big


def test_a_held_answer_right_after_the_change_has_the_rails_of_now_too():
  r = Road(big=(.001, 0., False), small=(.001, 0., False)).to_big()
  r.small = (-.001, 0., False)   # 0.8 m/s2
  assert not r.go(age=None).c.big and r.c.reason == S.TOO_FAR and r.c.changes == 1
  assert abs(r.c.out[0] - r.small[0]) * 400 <= S.RAIL_LAT + 1e-9


def test_on_the_way_back_a_late_answer_takes_four_off_the_count():
  r = Road().go(30).go(age=None)
  assert r.c.good == 30, "it may still come"
  assert r.go().c.good == 30 - S.LATE_COST + 1
  r = Road().go(30).go(2, age=None)
  assert r.go().c.good == 30 - 2 * S.LATE_COST + 1
  r = Road().go(30).go(3, age=None)
  assert r.go().c.good == 1, "three in a row: all"
  r = Road().go(2).go(age=None)
  assert r.go().c.good == 1, "never under 0"
  r = Road().go(S.GOOD_FRAMES).lose()
  assert r.c.good == 0
  r = Road().to_big().go(3, age=None)
  assert not r.c.big and r.c.good == 0, "after a loss from zero"


def test_late_answers_on_the_way_back_count_once_each_with_a_real_clock(monkeypatch):
  """The answers come 42 ms after the camera, modeld is ready at 38, and one comes at 48: after the time, before the next frame."""
  w = Waiting(monkeypatch).go(30, ms=42.).go(ms=48.)
  good = w.t.choice.good
  assert w.go(ms=42.).t.choice.good == good - S.LATE_COST and w.go(ms=42.).t.choice.good == good - S.LATE_COST + 1
  assert not w.t.choice.big


BAD_LATE = {"lateral": dict(bigCurvature=.01), "acceleration": dict(bigAcceleration=-3.), "path": dict(path=[.05] * S.PATH_POINTS),
            "not finite": dict(bigCurvature=math.nan), "out of limits": dict(bigAcceleration=-20.), "history": dict(history=S.HISTORY - 1),
            "wrong clock": dict(of=-.06), "another picture": dict(of=.02), "far too old": dict(of=.1)}


@pytest.mark.parametrize("early", [True, False])
@pytest.mark.parametrize("bad", BAD_LATE)
def test_a_late_answer_that_is_bad_too_costs_all(monkeypatch, bad, early):
  """Carbon on 94ce29601: only lateness costs four. early False: the frame was handed over late, so its answer is late too."""
  if bad == "another picture" and not early:
    pytest.skip("modeld does not give the camera's time of such a frame to the choice, but the rails hold")
  w = Waiting(monkeypatch).go(30, ms=42.).go(ms=48., early=early, **BAD_LATE[bad]).go(ms=42.)
  assert w.t.choice.good <= 1
  w = Waiting(monkeypatch).go(30, ms=42.).go(ms=48., early=early).go(ms=42.)
  assert w.t.choice.good >= 30 - 2 * S.LATE_COST, "the same one, but good"


@pytest.mark.parametrize("bad", [dict(bigCurvature=.5), dict(bigCurvature=math.nan), dict(dropReason="link lost: x")])
def test_a_bad_answer_in_time_and_then_none_costs_all(monkeypatch, bad):
  """Neon on 94ce29601: the reason of the next frame was "no answer in time" and hid it."""
  w = Waiting(monkeypatch).go(S.GOOD_FRAMES + 1, ms=42.)
  w.t.choice.big, w.t.choice.good = False, S.GOOD_FRAMES - 1
  w.go(ms=42., **bad).go(ms=None)
  assert w.t.choice.good == 0 and not w.t.choice.big and w.t.choice.reason != S.LATE


def test_no_second_wait_after_one_in_vain(monkeypatch):
  """Neon 5: that frame cannot drive any more."""
  w = Waiting(monkeypatch).go(S.GOOD_FRAMES - 1, ms=42.)
  assert w.t.choice.ready and w.go(ms=None).naps and not w.t.choice.ready
  assert not w.go(ms=None).naps


def test_every_sixth_answer_late_and_outside_of_the_rail_never_drives(monkeypatch):
  w = Waiting(monkeypatch)
  for _ in range(100):
    w.go(5, ms=42.).go(ms=48., bigCurvature=.01)
    assert not w.t.choice.big and w.t.choice.good <= 6


def test_an_answer_that_is_two_frames_late_cannot_be_tested_and_costs_all(monkeypatch):
  w = Waiting(monkeypatch).go(30, ms=42.).go(ms=100.)
  assert w.go(ms=42.).t.choice.good > 20, "missing"
  assert w.go(ms=42.).t.choice.good <= 1 and w.t.choice.reason == S.LATE, "here it is"


@pytest.mark.parametrize("age, good", [(.12, True), (.16, False)])
def test_an_answer_that_is_read_too_late_costs_all(monkeypatch, age, good):
  """Neon r8, 1: modeld stood still, and the answer to the frame before had no limit in time."""
  w = Waiting(monkeypatch).go(30, ms=42.).go(ms=48.)
  w.now = w.eof + age
  assert w.go(ms=None).t.choice.good == pytest.approx(26 if good else 0, abs=2 if good else 0)


@pytest.mark.parametrize("v, reason", [(20., S.TOO_FAR), (3., S.SLOW_FAR)])
@pytest.mark.parametrize("next_ms", [None, 36.])   # alone, or together with a good answer to the frame after it
def test_a_late_answer_on_a_rail_says_so(monkeypatch, v, reason, next_ms):
  """Neon r8, 2 and 3: "good again" for ever, or a rail in the reason and none in the log."""
  w = Waiting(monkeypatch)
  w.v = v
  w.go(5, ms=42.)
  for _ in range(S.REFUSED_FRAMES // 2 + S.MARK_EVERY):
    w.go(ms=48., bigAcceleration=-1.8, path=[.02] * S.PATH_POINTS).go(ms=next_ms)
    assert (w.t.choice.reason, w.t.choice.held) == (reason, "acceleration") and w.t.choice.path == pytest.approx(.02 * max(5., v))
    assert not w.t.choice.big and not w.t.choice.good
  assert J.refused() == reason


def test_the_reason_goes_with_the_speed_of_its_own_frame(monkeypatch):
  w = Waiting(monkeypatch)
  w.v = S.RAIL_SPEED + .1
  w.go(5, ms=42.).go(ms=48., bigAcceleration=-1.8)
  w.v = S.RAIL_SPEED - .1
  assert w.go(ms=42.).t.choice.reason == S.TOO_FAR and w.go(ms=42.).t.choice.reason == S.COMING_BACK


@pytest.mark.parametrize("was, now, why", [(-.1, .1, S.SLOW_FAR), (.1, -.1, S.TOO_FAR)])
def test_the_reason_stays_while_the_next_answer_is_on_its_way(monkeypatch, was, now, why):
  """Neon r10, 5."""
  w = Waiting(monkeypatch)
  w.v = S.RAIL_SPEED + was
  assert w.go(5).go(bigAcceleration=-1.8).t.choice.reason == why
  w.v = S.RAIL_SPEED + now
  assert w.go(ms=42.).t.choice.reason == why and w.t.choice.pending


def test_a_late_answer_is_checked_at_the_speed_of_its_own_frame():
  """Neon r8, 4: 6.01 m/s2 at 30 m/s and 5.97 at the next frame."""
  r = Road(v=30., big=(.0065, 0., False), small=(.0065, 0., False)).go(30).go(age=None)
  a = r.answer._replace(frame_id=r.frame, eof_ns=r.c.asked[1], made_ns=r.c.asked[1] + 50_000_000, curvature=.00668)
  now = (r.frame + 1) * FRAME_NS
  r.c.step(a, r.frame + 1, now, 29.9, r.small, eof_ns=now - 40_000_000)
  assert r.c.reason == "out of limits" and r.c.good == 0


@pytest.mark.parametrize("bad", [dict(made_ns=10**15), dict(made_ns=1), dict(eof_ns=1)])
def test_answers_to_this_frame_that_are_far_too_old_cost_all(bad):
  """They came to the current frame, so nothing called them late: 100 of them cost nothing."""
  r = Road().go(S.GOOD_FRAMES - 1).go(**bad)
  assert r.c.new and r.c.reason == S.LATE and r.c.good == 0
  assert not r.go(S.GOOD_FRAMES - 1).c.big and r.go().c.big


@pytest.mark.parametrize("what", ["signal", "small model"])
def test_what_a_late_answer_hides_costs_all(what):
  r = Road().go(30).go(age=None)
  a = r.answer._replace(frame_id=r.frame, eof_ns=r.c.asked[1], made_ns=r.c.asked[1] + 50_000_000)
  now = (r.frame + 1) * FRAME_NS
  r.c.step(a, r.frame + 1, now, r.v, r.small, what == "signal", what != "small model", now - 40_000_000)
  assert r.c.reason == (S.LATE if what == "signal" else S.SMALL_NEW) and r.c.good == 0


def test_the_change_needs_an_answer_to_the_current_frame():
  r = Road().go(S.GOOD_FRAMES - 1).go(age=None)
  assert not r.c.big
  r.c.good = S.GOOD_FRAMES
  assert not r.go(age=None).c.big


@pytest.mark.parametrize("late, seconds", [(.05, 4), (.1, 8), (.18, 60), (.35, None)])
def test_how_long_the_way_back_takes_with_late_answers(late, seconds):
  """The mean of 40 ways back. None: a really poor link never drives, in 40 times one minute."""
  rng, took = random.Random(1), []
  for _ in range(40):
    r = Road()
    while not r.c.big and len(r.rows) < (1200 if seconds is None else 20000):
      r.go(age=None if rng.random() < late else 0)
    took.append(len(r.rows) * DT_MDL)
    assert r.c.big is (seconds is not None)
  assert seconds is None or 2. <= np.mean(took) < seconds


def test_on_the_way_back_three_late_ones_start_the_2_s_again():
  r = Road().go(S.GOOD_FRAMES - 1).go(age=None)
  r.go(age=None)
  assert r.c.gap == 2 and r.c.good == S.GOOD_FRAMES - 1 - S.LATE_COST
  r.go(2, age=None)
  assert r.c.good == 0
  assert not r.go(S.GOOD_FRAMES - 1).c.big and r.go().c.big


def test_an_old_answer_is_held_against_the_small_model_of_now():
  """Ours on top of Jetlink's rule: it cannot steer away or let go of the brake."""
  r = Road(big=(.001, 0., False), small=(.001, 0., False)).to_big().go(S.PROVING_FRAMES)
  r.small = (0., -2., True)
  r.go(2, age=None)
  assert r.c.big and r.c.held == "acceleration" and r.c.source == (.001, -2., True)
  r.small = (-.002, -2., True)
  assert not r.go(age=None).c.big and r.c.reason == S.TOO_FAR and r.c.source == r.small


@pytest.mark.parametrize("held, big", [(1, True), (3, True)])
def test_a_held_answer_has_a_limit_in_time_too(held, big):
  """The camera started again: the number fits, the time does not."""
  r = Road().to_big().go(S.PROVING_FRAMES).go(held, age=None)
  assert r.c.big is big
  old = r.answer.eof_ns - S.MAX_AGE_NS
  r.answer = r.answer._replace(made_ns=old + 1, eof_ns=old)
  assert not r.go(age=None).c.big


def test_an_answer_just_after_the_wait_does_not_count_for_the_way_back():
  ms, r = 47, Road()
  for _ in range(S.GOOD_FRAMES + 1):
    r.frame += 1
    now = r.frame * FRAME_NS   # 40 ms after the camera; the answer to the frame before came `ms` after its own
    a = S.Answer(r.frame - 1, now - 90_000_000 + ms * 1_000_000, "", r.frame - 1, *r.big, eof_ns=now - 90_000_000)
    r.c.step(a, r.frame, now, 20., r.small, eof_ns=now - 40_000_000)
  assert not r.c.big and not r.c.ready and r.c.gap and r.c.reason == S.LATE
  prev = S.Answer(r.frame, now - 40_000_000 + ms * 1_000_000, "", r.frame, *r.big, eof_ns=now - 40_000_000)
  r.frame, now = r.frame + 1, now + FRAME_NS
  a = S.Answer(r.frame, now - 1_000_000, "", r.frame, *r.big, eof_ns=now - 40_000_000)
  r.c.step(a, r.frame, now, 20., r.small, eof_ns=now - 40_000_000, earlier=[prev])
  assert not r.c.big, "the first answer to its own frame"


def test_no_answer_at_all_after_the_big_model_drove():
  """Review finding 6."""
  r = Road().to_big()
  r.answer = None
  assert not r.go(age=None).c.big and r.c.reason == "no answer yet" and r.c.changes == 1


BAD = {"not finite": dict(curvature=math.nan), "not finite ": dict(acceleration=math.inf),
       "out of limits": dict(curvature=S.MAX_LAT_ACCEL / 400 * 1.01), "out of limits ": dict(acceleration=S.MAX_ACCEL + .01),
       "out of limits  ": dict(acceleration=S.MIN_ACCEL - .01), "its history is not full": dict(history=S.HISTORY - 1),
       "link lost: x": dict(drop="link lost: x")}


@pytest.mark.parametrize("reason", BAD)
def test_each_bad_answer_is_refused_on_its_own_frame(reason):
  r = Road().to_big().go(**BAD[reason])
  assert not r.c.big and r.c.reason == reason.strip() and r.changed and r.c.missing
  assert np.isfinite(r.c.out).all()
  assert not r.go(S.GOOD_FRAMES - 1).c.big and r.go().c.big, "and it needs all of the good frames again"


def test_the_limits_do_not_refuse_real_driving(no_rails):
  r = Road(v=20., big=(5.5 / 400, -9.0, True)).to_big()
  assert r.c.big
  r = Road(v=2., big=(.19, 2., False)).to_big()
  assert r.c.big
  assert not Road(v=1., big=(.21, 0., False)).go(100).c.big, "no car turns like this"
  assert not Road(v=math.nan).go(100).c.big


def test_frame_numbers_from_the_future_and_a_camera_that_starts_again():
  r = Road().to_big()
  r.frame = 3   # camerad again; the last answer is for frame 1039
  assert not r.go(age=None).c.big and r.c.reason == S.WRONG_FRAME
  r.history = 0   # jetlink_shadowd starts the history over
  assert not r.go(S.HISTORY - 1).c.big and r.c.reason == "its history is not full"
  assert not r.go(S.GOOD_FRAMES - 1).c.big and r.go().c.big
  # the same number again, but the answer is from before the restart
  r.frame -= 1
  old = (r.frame + 1) * FRAME_NS - S.MAX_AGE_NS
  r.answer = r.answer._replace(frame_id=r.frame + 1, eof_ns=old, made_ns=old + 1)
  assert not r.go(age=None).c.big and r.c.new and r.c.reason == S.LATE


def test_a_late_answer_after_the_change_back_does_not_count():
  r = Road().to_big().go(5, age=None)
  for _ in range(100):   # each answer comes one frame too late
    r.go(age=2)
    assert not r.c.big and r.c.good == 0


def test_an_answer_of_the_old_link_does_not_count():
  r = Road().to_big()
  old = r.answer
  r.go(60, age=None)   # link lost, 3 s
  r.answer = old       # it comes out of a queue now
  assert not r.go(age=None).c.big and r.c.reason == "no answer in time"
  r.history = 0        # the new link
  assert not r.go(S.HISTORY + S.GOOD_FRAMES - 2).c.big and r.go().c.big


def flap(r):
  for _ in range(S.GIVE_UP):
    r.to_big().lose().go(20, age=None)
  assert r.c.gave_up and r.c.reason == S.GAVE_UP
  return r


def test_flapping_gives_up_and_it_tries_again_twice_in_a_drive():
  """Owner, 2026-12-25: after 10 minutes."""
  assert S.RETRY_FRAMES * DT_MDL == 600 and S.RETRIES == 2
  r = Road()
  for n in range(1, S.RETRIES + 1):
    before = r.c.changes
    flap(r)
    assert r.c.changes == before + S.GIVE_UP, "finding 4: one change back is one"
    assert not r.go(S.RETRY_FRAMES - 21).c.big and r.go().c.big and not r.c.gave_up and r.c.retries == n
    r.lose()
    assert not r.c.gave_up, "it counts from the start again"
    r.go(S.GIVE_UP_FRAMES)
  assert not flap(r).go(40000).c.big and r.c.gave_up, "for the rest of the drive"


def test_losses_in_park_do_not_count():
  """2026-12-26: two of the five were the cable test and the start of the engine."""
  r = Road(v=0.)
  r.parked = True
  for _ in range(S.GIVE_UP + 1):
    r.to_big().lose()
  assert r.c.changes == S.GIVE_UP + 1 and not r.c.gave_up, "measure_early.py counts them"
  r.parked = False
  assert flap(r).c.changes == 2 * S.GIVE_UP + 1, "the drive has its whole budget"


def test_a_gear_that_is_not_known_counts_and_does_not_end_park():
  """Neon r9, 1: the camera's bus sleeps while the truck charges."""
  r = flap(Road(v=0.))
  r.parked = True
  r.go(3)
  r.parked, at = None, r.c.gave_up_at
  assert not r.go(S.GOOD_FRAMES + 5).c.big and r.c.gave_up and (r.c.gave_up_at, r.c.retries) == (at, 0)
  r = Road(v=0.)
  r.parked = None
  assert flap(r).c.gave_up


@pytest.mark.parametrize("park", [True, False])
def test_the_real_reason_is_told_when_the_pause_is_over(monkeypatch, park):
  """Neon r10, 2: it said "gave up" for the whole next drive, also with the cable unplugged."""
  w = Waiting(monkeypatch).go(S.GOOD_FRAMES + 5)
  w.t.choice.gave_up, w.t.choice.gave_up_at = S.GAVE_UP, w.t.choice.frame
  if park:
    w.cs = Car(gearShifter=car.CarState.GearShifter.park)
  w.go(5, dropReason="link lost: x")
  assert w.t.choice.reason == J.refused() == S.GAVE_UP
  if park:
    w.cs = Car()
  else:
    w.t.choice.gave_up_at -= S.RETRY_FRAMES
  w.go(S.REFUSED_FRAMES + S.MARK_EVERY, dropReason="link lost: x")
  assert w.t.choice.reason == J.refused() == "link lost: x"


def test_the_budget_starts_again_when_the_car_leaves_park():
  r = flap(Road())
  r.c.retries = S.RETRIES
  r.parked = True
  assert not r.go(S.GOOD_FRAMES + 5).c.big and r.c.gave_up, "not yet"
  r.parked, r.small, r.big = False, (S.TURN_CURVATURE * 1.1, 0., False), (S.TURN_CURVATURE * 1.1, 0., False)
  assert not r.go(S.GOOD_FRAMES + 5).c.big, "not with turned wheels"
  r.small = r.big = (0., 0., False)
  assert r.go().c.big and not r.c.retries and not r.c.falls and not r.c.gave_up
  r.lose()
  assert not r.c.gave_up and len(r.c.falls) == 1


def test_leaving_park_does_not_help_a_choice_that_is_too_slow():
  r = Road().to_big()
  r.c.gave_up, r.parked = S.TOO_SLOW, True
  r.go(3)
  r.parked = False
  assert not r.go(S.GOOD_FRAMES + 5).c.big and r.c.gave_up == S.TOO_SLOW


@pytest.mark.parametrize("gear, alive, valid, still, parked", [("park", True, True, True, True), ("park", False, True, True, None),
                                                               ("park", True, False, True, None), ("park", True, True, False, None),
                                                               ("unknown", True, True, True, None),
                                                               ("drive", True, True, True, False)])
def test_only_a_known_park_is_park(monkeypatch, gear, alive, valid, still, parked):
  w = Waiting(monkeypatch)
  w.cs = Car(alive, valid, gearShifter=getattr(car.CarState.GearShifter, gear), standstill=still)
  w.go(3)
  assert w.t.choice.parked is w.t.parked is parked


def test_the_end_of_the_pause_at_the_end_of_park_is_logged_and_no_refusal_stays(monkeypatch):
  w = Waiting(monkeypatch).go(S.GOOD_FRAMES + 5)
  w.t.choice.gave_up, w.t.choice.gave_up_at = S.GAVE_UP, w.t.choice.frame
  w.cs = Car(gearShifter=car.CarState.GearShifter.park)
  w.go(S.REFUSED_FRAMES + 5)
  assert J.refused() == S.GAVE_UP
  w.cs = Car()
  assert not w.go().t.choice.big and J.refused() == "" and [x for x in w.lines if "left Park" in x], "at once, not when it is back"
  assert not w.go(S.GOOD_FRAMES - 2).t.choice.big and w.go(2).t.choice.big and J.refused() == ""


def test_the_end_of_a_pause_that_began_with_another_reason_is_logged_too(monkeypatch):
  """Neon and Carbon r12: at the frame of the last loss the reason is that loss, and the car left Park at the next frame."""
  w = Waiting(monkeypatch)
  w.cs = Car(gearShifter=car.CarState.GearShifter.park)
  w.go(S.GOOD_FRAMES + S.PROVING_FRAMES + 10)
  assert w.t.choice.big
  w.t.choice.falls.extend([w.t.choice.frame] * (S.GIVE_UP - 1))
  w.cs = Car(valid=False)
  w.go(dropReason="link lost: x")
  assert w.t.choice.gave_up == J.refused() == S.GAVE_UP != w.t.choice.reason
  w.cs = Car()
  w.go(dropReason="link lost: x")
  assert w.t.choice.gave_up == J.refused() == "" and [x for x in w.lines if "left Park" in x]


@pytest.mark.parametrize("v, curvature, blocked, waits", [(20., .0030, False, True), (20., .0020, False, False), (3., -.015, False, True),
                                                              (3., -.005, False, False), (20., 0., True, True)])
def test_it_never_tries_again_in_a_turn_or_while_blocked(v, curvature, blocked, waits):
  r = flap(Road(v=v, big=(0., 0., False), small=(0., 0., False)))
  r.big = r.small = (curvature, 0., False)
  r.blocked = blocked
  assert r.go(S.RETRY_FRAMES + 100).c.big is not waits and r.c.retries == 1 and not r.c.gave_up, "not for one frame"
  r.big, r.blocked = (0., 0., False), False
  r.small = r.big
  assert r.go(S.GOOD_FRAMES if blocked else 1).c.big, "at its end"


def test_after_the_new_try_it_comes_back_in_a_turn_as_before():
  r = flap(Road()).go(S.RETRY_FRAMES)
  assert r.c.big
  r.lose()
  r.big = r.small = (.003, 0., False)
  assert r.go(S.GOOD_FRAMES).c.big


def test_a_choice_that_was_too_slow_never_tries_again():
  r = Road().to_big()
  r.c.gave_up = S.TOO_SLOW
  assert not r.go(3 * S.RETRY_FRAMES).c.big and r.c.reason == S.TOO_SLOW


def test_a_new_try_needs_all_of_the_two_good_seconds():
  r = flap(Road()).go(S.RETRY_FRAMES + 100, age=None)
  assert not r.go(S.GOOD_FRAMES - 1).c.big and r.go().c.big


def test_the_return_after_a_give_up_is_silent_and_a_new_loss_is_told():
  r = Told()
  flap(r)
  r.go(1000, age=None)   # the give-up is told, when the last sign is 30 s old
  told = len(r.told)
  r.go(S.RETRY_FRAMES)
  assert r.c.big and len(r.told) == told and r.c.drives > S.PROVING_FRAMES
  assert len(r.go(S.HOLDS + S.LOST_FRAMES + 1, age=None).told) == told + 1


def test_a_long_lane_change_is_no_loss_but_a_dead_link_in_it_is():
  r = Told().to_big()
  r.blocked = True
  assert not r.go(400).c.big and r.told == []
  r.blocked = False
  assert r.to_big().told == []
  r.blocked = True
  assert len(r.go(100, age=None).told) == 1


def test_rare_changes_do_not_end_it():
  r = Road()
  for _ in range(3 * S.GIVE_UP):
    r.to_big().lose().go(S.GIVE_UP_FRAMES // (S.GIVE_UP - 1))
  assert not r.c.gave_up and r.c.changes == 3 * S.GIVE_UP


# -- telling the driver -----------------------------------------------------------------------

class Told(Road):
  """Road with the rule for the sign and the tone. told = the frames at which the driver is told."""
  def __init__(self, **kw):
    super().__init__(**kw)
    self.loss, self.told = S.Loss(), []

  def go(self, n=1, age=0, every=1, **bad):
    for _ in range(n):
      super().go(1, age, every, **bad)
      if self.loss.step(self.c, self.frame * DT_MDL):
        self.told.append(self.frame)
    return self


def test_a_loss_is_told_once_after_half_a_second():
  r = Told().go(200, age=None)
  assert r.told == [], "it never drove"
  r.to_big()
  at = r.frame
  r.go(1000, age=None)
  assert r.told == [at + S.PROVING_HOLDS + S.LOST_FRAMES + 1]


def test_a_short_gap_is_only_logged_but_many_of_them_are_told():
  r = Told().to_big().go(S.LOST_FRAMES, age=None).go(200)
  assert r.told == [] and r.c.big
  for _ in range(40):
    r.go(3).go(3, age=None)   # never back
  assert len(r.told) == 1


def test_a_real_loss_is_told_at_most_every_30_s_and_not_forgotten():
  r = Told().to_big().go(20, age=None).to_big().lose()
  r.go(int(S.TELL_S / DT_MDL), age=None)
  assert len(r.told) == 2 and (r.told[1] - r.told[0]) * DT_MDL == pytest.approx(S.TELL_S, abs=.06), "still lost then: told"
  r.go(2000).go(20, age=None)
  assert len(r.told) == 3


def test_a_link_that_loses_every_second_frame_is_told():
  """Review 3, finding 3: it changed to the small model for good and said nothing."""
  r = Told().to_big()
  r.go(300, every=2)
  assert not r.c.big and len(r.told) == 1 and out_for(r) <= S.OUT_S + .11


def out_for(r):
  """Seconds from the last frame of the big model to the first sign."""
  return (r.told[0] - 1000 - max(n for n, (big, _) in enumerate(r.said) if big) - 1) * DT_MDL


@pytest.mark.parametrize("rhythm", ["every second frame, and three more in 63", "three in 41"])
def test_missing_frames_now_and_then_do_not_delay_the_sign(rhythm):
  """Review 5, finding 1: 44.5 and 19.6 s without a word."""
  r = Told()
  r.to_big().lose()
  while len(r.said) < 500:
    if "second" in rhythm:
      r.go(60, every=2).go(3, age=None)
    else:
      r.go(38).go(3, age=None)
  assert not r.c.big and len(r.told) == 1 and out_for(r) <= S.OUT_S + .11


def healthy(r, n, new):
  """A link that is good enough: one frame in new + 1 has no answer in time."""
  for _ in range(n):
    r.go(new // 2).go(age=None).go(new - new // 2)
  return r


@pytest.mark.parametrize("new", [60, 120])
def test_a_short_gap_on_a_link_with_some_late_answers_is_silent(new):
  """Reviews 4 and 5: a used answer that is not new counted as a lost frame, or the way back was 0.7 s too long."""
  for gap in (2, S.LOST_FRAMES):
    r = healthy(Told().to_big(), 10, new)
    r.go(gap, age=None)
    assert r.c.big is (gap <= S.HOLDS)
    healthy(r, 20, new)
    assert r.c.big and r.told == []
  r.go(S.HOLDS + S.LOST_FRAMES + 1, age=None)
  assert len(r.told) == 1, "a full loss: at once"


def degraded(r, rhythm, seconds):
  """Answers come, but the big model never comes back."""
  end = r.frame + int(seconds / DT_MDL)
  while r.frame < end:
    if rhythm == "5 Hz":
      r.go(4, every=4)
    elif rhythm == "always one frame late":
      r.go(age=1)
    elif rhythm == "three in 41 missing":
      r.go(38).go(3, age=None)
    else:
      r.go(60, every=2).go(3, age=None)
  return r


@pytest.mark.parametrize("rhythm", ["5 Hz", "always one frame late", "three in 41 missing", "every second, and three more in 63"])
def test_a_link_that_gets_bad_is_told(rhythm):
  r = Told().to_big().go(curvature=math.nan)
  at = r.frame
  degraded(r, rhythm, 40)
  assert not r.c.big and len(r.told) == 1 and (r.told[0] - at) * DT_MDL <= S.OUT_S + 2.


def test_an_answer_from_the_future_is_refused():
  r = Road().to_big().go(made_ns=10**15)
  assert not r.c.big and r.c.reason == "no answer in time"


def test_a_loss_with_no_answer_object():
  r = Told().to_big()
  r.answer = None
  assert len(r.go(20, age=None).told) == 1


def test_giving_up_is_told_at_once():
  r = Told()
  for _ in range(S.GIVE_UP):
    r.to_big().lose()
  assert r.c.gave_up == S.GAVE_UP and r.told == [r.frame]


@pytest.mark.parametrize("error", [False, True])
def test_the_file_for_the_sign_and_the_tone(monkeypatch, error):
  monkeypatch.setattr(S, "HISTORY", 1)
  monkeypatch.setattr(S, "GOOD_FRAMES", 3)
  t = S.ModeldSwitch()
  small = SimpleNamespace(desiredCurvature=0., desiredAcceleration=0., shouldStop=False)
  for frame in range(1, 40):
    m = big_answer(frame, 50, bigCurvature=0., bigAcceleration=0.)
    if frame == 10:
      assert t.choice.big and J.lost() is None
      if error:
        monkeypatch.setattr(t, "log", lambda *a: 1 / 0)
    queue = [m.to_bytes()] if frame < 10 or error else []
    t.sock = SimpleNamespace(receive=lambda non_blocking, queue=queue: queue.pop() if queue else None)
    one(t, frame, small)
  assert J.lost() is not None and t.dead == error


@pytest.mark.parametrize("broken", ["file", "log"])
def test_a_stop_tells_the_driver_and_a_failure_of_that_is_logged(monkeypatch, broken):
  """Review finding 3 of the sign."""
  t, lines = S.ModeldSwitch(), []
  t.loss.open = True
  if broken == "file":
    monkeypatch.setattr(J, "tell_lost", lambda: 1 / 0)
  monkeypatch.setattr(S, "cloudlog", SimpleNamespace(exception=lambda line: lines.append(line) if broken == "file" else 1 / 0))
  t.stop("a test", 1, None)
  assert ("cannot be told" in lines[-1]) if broken == "file" else J.lost() is not None


# -- the fade ------------------------------------------------------------------------------

@pytest.mark.parametrize("v", [5., 15., 31.])
@pytest.mark.parametrize("big, small", [(3., 0.), (3., 2.5), (-3., 3.), (.3, .25)])
def test_a_fault_in_a_curve_does_not_jump(v, big, small, no_rails):
  """Lateral acceleration in m/s2; steady sources, so each step is the fade's own."""
  r = Road(v=v, big=(big / v**2, 0., False), small=(small / v**2, 0., False)).to_big().go(60)
  at = len(r.rows)
  r.lose().go(60, age=None)
  lat = np.array([out[0] for out, _ in r.rows[at - 1:]]) * v**2
  assert lat[0] == pytest.approx(big)
  steps = np.abs(np.diff(lat))
  assert steps.max() <= S.FADE_JERK * DT_MDL + 1e-9
  took = np.argmax(np.isclose(lat, small)) * DT_MDL
  assert took == pytest.approx(max(S.FADE_S, abs(big - small) / S.FADE_JERK), abs=.051), "0.5 s, longer only for the jerk"
  assert np.all(np.diff(np.abs(lat - small)) <= 1e-9), "no overshoot"


def test_the_curvature_follows_its_new_source_during_the_fade(no_rails):
  """The new model has its part of each step at once, and what was sent last goes out."""
  r = Road(v=20., big=(.002, 0., False), small=(0., 0., False)).to_big().go(60).lose()
  r.small = (.005, 0., False)
  r.go(age=None)
  assert r.c.out[0] == pytest.approx(.002 * r.c.left[0] + .005 * (1 - r.c.left[0])) and 0 < r.c.left[0] < 1


def test_a_fault_in_the_middle_of_braking_lets_go_slowly(no_rails):
  r = Road(big=(0., -3., True), small=(0., .5, False)).to_big().go(60)
  assert r.c.out[1:] == (-3., True)
  at = len(r.rows)
  r.lose().go(60, age=None)
  a = np.array([out[1] for out, _ in r.rows[at - 1:]])
  assert np.diff(a).max() <= S.FADE_JERK * DT_MDL + 1e-9 and a[-1] == .5
  assert r.rows[at][0][2] is False


@pytest.mark.parametrize("to_big", [True, False])
def test_harder_braking_comes_at_once_from_the_small_model_and_fades_in_from_the_big_one(to_big, no_rails):
  hard, soft = (0., -3., True), (0., -1., False)
  r = Road(big=hard if to_big else soft, small=soft if to_big else hard)
  r.go(S.GOOD_FRAMES - 1)
  if not to_big:
    r.go(60).lose()
  else:
    r.go()
  assert r.changed and r.c.out[1:] == (pytest.approx(-1. - S.FADE_JERK * DT_MDL) if to_big else -3., True)
  if to_big:
    r.small = (0., -2., False)
    assert r.go().c.out[1] <= -2., "its own braking is not held back by that"
    assert r.go(9).c.out[1] == -3.


def test_braking_that_starts_during_the_fade_is_not_late(no_rails):
  r = Road(big=(0., -2., False), small=(0., 1., False)).to_big().go(60).lose().go(2, age=None)
  assert -2 < r.c.out[1] < -1
  r.small = (0., -2.5, True)
  assert r.go(age=None).c.out[1:] == (-2.5, True)


def test_never_later_than_the_source_whatever_comes(no_rails):
  """Random models, faults and speeds: braking and shouldStop, every frame."""
  rng = np.random.default_rng(1)
  r = Road()
  r.c.falls = type("Never", (list,), {"append": lambda s, x: None, "popleft": lambda s: None, "__getitem__": lambda s, i: math.inf})()
  used = 0
  for _ in range(20000):
    r.v = float(np.clip(r.v + rng.normal(0, .3), 0, 35))
    r.big = (float(rng.normal(0, 1) / max(r.v, 5)**2), float(np.clip(r.big[1] + rng.normal(0, .4), -4, 2)), bool(rng.random() < .1))
    r.small = (float(rng.normal(0, 1) / max(r.v, 5)**2), float(np.clip(r.small[1] + rng.normal(0, .4), -4, 2)), bool(rng.random() < .1))
    r.go(age=None if rng.random() < .01 else 0)
    out, source = r.rows[-1]
    assert out[1] <= (max(source[1], r.small[1]) if r.c.big else source[1]) + 1e-9 and out[2] == source[2] and np.isfinite(out).all()
    used += r.c.big
  assert used > 5000


# -- modeld with the test ON ------------------------------------------------------------------

@pytest.fixture
def test_on():
  Params().put_bool("DisableJetlink", False, block=True)


def a_device(monkeypatch, line):
  """tinygrad's Device["GPU"] has this timeline; all other devices are the real ones."""
  real = tinygrad.device.Device

  class Devices:
    def __getitem__(self, name):
      return SimpleNamespace(timeline=SimpleNamespace(host=SimpleNamespace(view=lambda fmt: line))) if name == "GPU" else real[name]

    def __getattr__(self, name):
      return getattr(real, name)
  monkeypatch.setattr(tinygrad.device, "Device", Devices())


class Gpu:
  """A small model whose warp and run are on a pretend GPU, with tinygrad's timeline. `warp_s`: when the warp is ready."""
  warp_s = 0.0
  jumps = 1

  def __init__(self, monkeypatch):
    gpu = self
    self.line, self.seen = [0, 0], []

    class Line:
      def __getitem__(_, i):
        if i == 0 and time.monotonic() >= gpu.ready:
          gpu.line[0] = max(gpu.line[0], gpu.warp_mark)
        return gpu.line[i]
    self.ready, self.warp_mark = 0.0, 0
    a_device(monkeypatch, Line())

    class Model(Small):
      model_device = "GPU"

      def run_warp(self, **kw):
        gpu.line[1] += gpu.jumps
        gpu.warp_mark, gpu.ready = gpu.line[1], time.monotonic() + gpu.warp_s
        return Tensor(np.full(FRAME, self.runs % 251, np.uint8), device="CPU").realize()

      def copy_outputs(self):
        gpu.line[0] = gpu.line[1]
        return "outputs"

      def run(self, bufs, transforms, inputs, after_enqueue=None):
        out = super().run(bufs, transforms, inputs)
        self.input_queues = {"new_img": self.run_warp()}
        gpu.line[1] += 1   # the small model
        assert self.copy_outputs() == "outputs"
        return out
    self.model = Model


@pytest.fixture
def gpu(monkeypatch):
  monkeypatch.setattr(E, "START_S", 5.)   # a busy laptop is not a slow comma
  monkeypatch.setattr(E, "END_S", 10.)
  return Gpu(monkeypatch)


class RealPub(ShadowProcess):
  """jetlink_shadowd with its real publisher: modeld reads the answers. And a camera for it: its end of frame is now, as in the car, so that modeld can
  wait, and the next picture comes when jetlink_shadowd is done with this one. Else a busy laptop is a slow link."""
  def __init__(self, monkeypatch, *args):
    super().__init__(monkeypatch, *args)
    shadowd.messaging.PubMaster = messaging.PubMaster
    self.posted = self.taken = self.done = 0
    self.lost = False
    arrived, post, send, run, beat = tap.FrameTap.arrived, tap.FrameTap.post, tap.FrameTap.send, shadowd.Shadow.run, J.beat

    def posting(tap_, inputs, frame_id, *a):
      self.posted = frame_id
      post(tap_, inputs, frame_id, *a)

    def sending(tap_, *a):
      send(tap_, *a)
      end = time.monotonic() + 20
      while self.taken and self.done < self.posted and J.link_is_up():   # msgq drops the frames before the first one that is taken
        assert time.monotonic() < end, f"no answer to frame {self.posted}"
        time.sleep(.0005)

    def running(shadow, f):
      self.taken = f.frameId
      return run(shadow, f)

    def beating(text):   # right after the answer went out, or was held back; and at a new link, where the frame before is lost
      beat(text)
      # msgq holds 5 frames. A reader that stalls for longer is put behind the newest one, which it then never gets. The car sends the next one 50 ms
      # later, but here modeld would wait for it for ever. Only before the first wait can so many be unread: a second loss is a fault
      lost = text == shadowd.NO_FRAMES and 0 < self.taken < self.posted and not self.lost
      self.lost |= lost
      self.done = self.posted if lost or text.endswith("no frame yet") else self.taken
    for what, name, new in ((tap.FrameTap, "arrived", lambda tap_, eof: arrived(tap_, time.monotonic_ns())), (tap.FrameTap, "post", posting),
                            (tap.FrameTap, "send", sending), (shadowd.Shadow, "run", running), (J, "beat", beating)):
      monkeypatch.setattr(what, name, new)


def test_a_stall_at_the_first_frame_does_not_stop_the_harness(monkeypatch, tmp_path, gpu, real_clock, no_rails):
  """2026-12-26, a full laptop: "no answer to frame 8" after 20 s."""
  Params().put_bool("DisableJetlink", False, block=True)
  send, first, go_on = tap.FrameTap.send, [], threading.Event()

  def sending(*a):   # inside RealPub's, which waits after it
    send(*a)
    if first and not go_on.is_set() and shadow.posted >= first[0] + 6:
      shadow.taken = first[0]
      go_on.set()
  monkeypatch.setattr(tap.FrameTap, "send", sending)
  with RealPub(monkeypatch, Server(), tmp_path) as shadow:
    run = shadowd.Shadow.run

    def stalled(self, f):
      if not first:
        first.append(f.frameId)
        assert go_on.wait(20)
      return run(self, f)
    monkeypatch.setattr(shadowd.Shadow, "run", stalled)
    Drive(monkeypatch, frames=40, small=gpu.model, pace=.012).run()
  assert shadow.lost and shadow.taken == 40


def logged(monkeypatch):
  """What the choice logs. Not with a socket: msgq drops what was sent before the first receive after the publisher came."""
  got, real = [], S.ModeldSwitch.__init__

  def init(self):
    real(self)
    self.pub = SimpleNamespace(send=lambda dat: got.append(messaging.log_from_bytes(dat).customReserved8))
  monkeypatch.setattr(S.ModeldSwitch, "__init__", init)
  return got


def sources(monkeypatch):
  """jlball2pnw: each customReserved6, with the clock when it went out."""
  got, real = [], S.ModeldSwitch.__init__

  def init(self):
    real(self)
    self.source_pub = SimpleNamespace(send=lambda dat: got.append((time.monotonic(), messaging.log_from_bytes(dat).customReserved6)))
  monkeypatch.setattr(S.ModeldSwitch, "__init__", init)
  return got


@pytest.mark.parametrize("fault", ["none", "close", "nan"])
@pytest.mark.parametrize("hand_over", ["early", "late"])
def test_modelv2_is_the_same_bytes_while_the_big_model_may_not_drive(monkeypatch, tmp_path, gpu, real_clock, no_rails, fault, hand_over):
  monkeypatch.setattr(S, "GOOD_FRAMES", 10**9)
  if hand_over == "late":
    monkeypatch.setattr(E, "switched_off", lambda: True)
  Params().put_bool("DisableJetlink", True, block=True)
  off = Drive(monkeypatch, frames=200, on_frame=blink, small=gpu.model).run()
  Params().put_bool("DisableJetlink", False, block=True)
  seen = logged(monkeypatch)
  server = Server(fault=lambda frame_id, s: fault if s.frames in (80, 81) and fault in ("close", "nan") else None)
  with RealPub(monkeypatch, server, tmp_path):
    on = Drive(monkeypatch, frames=200, on_frame=blink, small=gpu.model, pace=.012).run()
  assert on.services == off.services == STOCK_SERVICES and len(off.sent) == 600
  assert published(on) == published(off)
  assert {plan(m) for _, m, _ in on.of("modelV2")} == {SMALL} and all(valid for _, _, valid in on.of("modelV2")[1:]), "finding 5: no invalid frame"
  assert not any(m.big for m in seen)
  early_frames = [m for m in seen if m.handedMs > 0]
  assert (len(early_frames) > len(seen) / 2) if hand_over == "early" else not early_frames
  # the big model's pixels: the frame it says it is
  assert server.images and all(pixel == frame_id % 251 for frame_id, pixel in server.images)


@pytest.mark.parametrize("fault", ["none", "close", "nan"])
def test_modelv2_is_the_big_models_when_it_drives(monkeypatch, tmp_path, gpu, real_clock, no_rails, fault):
  """The action and the first 10 points of orientationRate.z, and nothing else."""
  for name, value in dict(HISTORY=20, GOOD_FRAMES=5, MAX_LAT_ACCEL=1e9, MAX_AGE_NS=10**9, HOLDS=20, HOLDS_MAX=1000, PROVING_FRAMES=0,
                          WAIT_UNTIL_S=1., WAIT_LATE_S=1.).items():
    monkeypatch.setattr(S, name, value)
  Params().put_bool("DisableJetlink", True, block=True)
  off = Drive(monkeypatch, frames=200, on_frame=blink, small=gpu.model).run()
  Params().put_bool("DisableJetlink", False, block=True)
  seen, said = logged(monkeypatch), sources(monkeypatch)
  server = Server(fault=lambda frame_id, s: fault if s.frames in (80, 81) and fault != "none" else None)
  with RealPub(monkeypatch, server, tmp_path):
    on = Drive(monkeypatch, frames=200, on_frame=blink, small=gpu.model, pace=.012).run()
  changed = 0
  for (_, service, a), (_, _, b) in zip(off.sent, on.sent, strict=True):
    assert a.valid == b.valid
    if service != "cameraOdometry":
      changed += str(getattr(a, service).action) != str(getattr(b, service).action)
  assert changed > 20 and changed % 2 == 0, "in modelV2 and in its copy drivingModelData"
  assert without_the_big_model(on) == without_the_big_model(off)
  rates = [list(m.orientationRate.z) for _, m, _ in on.of("modelV2")]
  assert {round(x, 3) for z in rates for x in z[S.PATH_POINTS:]} == {SMALL} and all(len(z) == 33 for z in rates)
  near = [z[:S.PATH_POINTS] for z in rates]
  assert all(max(z) - min(z) < 1e-6 for z in near) and {SMALL, BIG} <= {round(z[0], 3) for z in near}, "and the values of the fades"
  assert all(m.drives for m in seen) and any(m.big for m in seen)
  # jlball2pnw: the meta is the small model's (without_the_big_model), and the big one's confidence goes beside each modelV2, before it
  models = on.of("modelV2")
  assert [s.frameId for _, s in said] == [m.frameId for _, m, _ in models] and all(a[0] < b[0] for a, b in zip(said, models, strict=True))
  conf = {plan: (1 - 1 / (1 + math.exp(-plan))) ** 2 for plan in (SMALL, BIG)}
  assert any(s.big for _, s in said) and {round(s.confidence, 5) for _, s in said if s.big} == {round(conf[BIG], 5)}
  waits = [s.confidence for _, s in said if not s.big]   # its own value also then, or not known
  assert math.isnan(waits[0]) and {round(x, 5) for x in waits if not math.isnan(x)} == {round(conf[BIG], 5)}
  assert {round(model_confidence(m.meta.disengagePredictions), 5) for _, m, _ in models} == {round(conf[SMALL], 5)}


def without_the_big_model(d):
  """All that modeld sent, as text (all fields), less the clock readings and what the big model may write."""
  out = []
  for _, service, msg in d.sent:
    b = msg.as_builder()
    b.logMonoTime = 0
    if service != "cameraOdometry":
      getattr(b, service).modelExecutionTime = 0
      getattr(b, service).init("action")
    if service == "modelV2":
      b.modelV2.orientationRate.z = [0.] * S.PATH_POINTS + list(b.modelV2.orientationRate.z)[S.PATH_POINTS:]
    out.append(str(b))
  return out


@pytest.mark.parametrize("why", ["disabled", "another car"])
def test_off_is_today(monkeypatch, tmp_path, gpu, why):
  """No switch, no wrapped call, no message, and neither file is even loaded."""
  import openpilot.system.jetlink_pnw as package
  Params().put_bool("DisableJetlink", why == "disabled", block=True)
  monkeypatch.setattr(J, "READY", tmp_path / "ready")
  J.beat("test")
  for name in ("switch", "early"):
    monkeypatch.delitem(sys.modules, f"openpilot.system.jetlink_pnw.{name}")
    monkeypatch.delattr(package, name, raising=False)
  sock = messaging.sub_sock(S.SERVICE)
  taps, real = [], M.jetlink_tap
  monkeypatch.setattr(M, "jetlink_tap", lambda CP: taps.append(real(CP)) or taps[-1])
  d = Drive(monkeypatch, frames=10, small=gpu.model)
  if why == "another car":
    Params().put("CarParams", car.CarParams.new_message(brand="tesla", carFingerprint="TESLA_MODEL_S_HW3").to_bytes(), block=True)
  d.run()
  assert taps == [None]
  assert "run_warp" not in vars(d.small) and "copy_outputs" not in vars(d.small) and not messaging.drain_sock(sock)
  assert not [n for n in ("switch", "early") if f"openpilot.system.jetlink_pnw.{n}" in sys.modules]


def test_a_choice_that_cannot_start_leaves_the_shadow(monkeypatch, test_on):
  lines = []
  monkeypatch.setattr(tap, "cloudlog", SimpleNamespace(exception=lines.append))
  monkeypatch.setattr(S, "ModeldSwitch", lambda: 1 / 0)
  t = tap.FrameTap()
  assert t.sock is not None and t.switch is None and t.early is None and len(lines) == 1


# -- modeld's side ---------------------------------------------------------------------------

class Car(dict):
  """modeld's sm, as far as the switch looks."""
  def __init__(self, alive=True, valid=True, **kw):
    super().__init__(carState=SimpleNamespace(**{"leftBlinker": False, "rightBlinker": False, "gearShifter": "drive",
                                                 "standstill": True} | kw),
                     carControl=SimpleNamespace(latActive=True), controlsState=SimpleNamespace(curvature=.02))
    self.alive, self.valid = {"carState": alive}, {"carState": valid}


ACTION = log.ModelDataV2.Action(desiredCurvature=.001, desiredAcceleration=.5, shouldStop=False)


@functools.cache
def _v2(plan):
  """What modeld's own code makes of a model that gives `plan` everywhere (loopback.py), as bytes."""
  m = messaging.new_message("modelV2")
  outputs = Parser().parse_outputs({k: raw_output(plan)[np.newaxis, v] for k, v in SLICES.items()})
  fill_model_msg(m, outputs, ACTION, PublishState(), 0, 0, 0, 0., 0, 0., True)
  return m.to_bytes()


def v2(frame_id=0, plan=0., rate=0.):
  m = messaging.log_from_bytes(_v2(plan)).as_builder()
  m.modelV2.frameId, m.modelV2.orientationRate.z = frame_id, [rate] * 33
  return m


def small_v2():
  return v2().modelV2


def one(t, frame_id, action=ACTION, v=20., lane="off", signal=False, good_run=S.FULL_FRAMES):
  """What tap.py does with one frame of modeld's. The message as it is published."""
  m = small_v2()
  m.action, m.meta.laneChangeState = ACTION, lane
  t.choose(m, frame_id, v, action, signal, good_run)
  out = m.action.desiredCurvature, m.action.desiredAcceleration, m.action.shouldStop
  t.report(frame_id, None)
  return out


EOFS: dict[int, int] = {}


@pytest.fixture(autouse=True)
def new_camera():
  EOFS.clear()


def eof_of(frame_id):
  """The camera's end of this frame: 10 ms ago, when a test first asks for it."""
  return EOFS.setdefault(frame_id, S.time.monotonic_ns() - 10_000_000)


def big_answer(frame_id, history=500, path=None, eof_ns=None, path_end=math.nan, **kw):
  msg = messaging.new_message(S.ANSWERS, valid=True)
  msg.logMonoTime = S.time.monotonic_ns()
  kw["timestampEof"] = eof_of(frame_id) if eof_ns is None else eof_ns
  kw = {"bigAcceleration": .2} | kw
  msg.customReserved7.answer = {"frameId": frame_id, "history": history, "bigCurvature": .001, "bigAccelerationRaw": kw["bigAcceleration"], **kw}
  msg.customReserved7.path, msg.customReserved7.pathEnd = [0.] * S.PATH_POINTS if path is None else path, path_end
  return msg


def answer(pm, *args, **kw):
  pm.send(S.ANSWERS, big_answer(*args, **kw))


def frames(t, pm, n, start=1, v=None, **kw):
  for i in range(start, start + n):
    if pm is not None:
      answer(pm, i, **kw)
    one(t, i, **({} if v is None else {'v': v}))


def test_the_log_has_every_change_and_else_5_hz(monkeypatch):
  got = logged(monkeypatch)
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  frames(t, pm, 81)
  frames(t, None, 8, 82)
  assert [m.frameId for m in got] == [1, 5, 9, 13, 17, 21, 25, 29, 33, 37, 40, 41, 45, 49, 53, 57, 61, 65, 69, 73, 77, 81, 85, 86, 89]
  to_big, back = (next(m for m in got if m.frameId == f) for f in (40, 86))
  assert to_big.big and not to_big.reason and to_big.jumpAccel == pytest.approx(-.3) and to_big.fadedAccel == pytest.approx(-.03), "it fades in"
  assert not back.big and back.reason == "no answer in time" and back.answerAge == 5 and back.changes == 1
  assert back.reused == 4 and list(back.heldByAge) == [1, 1, 1, 1]
  assert back.jumpAccel == pytest.approx(.3) and back.fadedAccel == pytest.approx(.03) and back.sinceGoodMs > 0
  assert back.smallAcceleration == .5 and back.bigAcceleration == pytest.approx(.2) and back.acceleration == pytest.approx(.23)


def test_a_new_jetlink_shadowd_is_heard():
  """Killed and started again: another publisher on the same queue."""
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  frames(t, pm, 50)
  assert t.choice.big
  pm = messaging.PubMaster([S.ANSWERS])
  frames(t, pm, 50, 60, history=50)
  assert t.choice.reason == "its history is not full"
  frames(t, pm, 50, 110)
  assert t.choice.big


@pytest.mark.parametrize("where", ["receive", "garbage", "log", "action"])
def test_any_error_ends_the_test_and_not_modeld(monkeypatch, where):
  lines, t, action = [], S.ModeldSwitch(), ACTION
  monkeypatch.setattr(S, "cloudlog", SimpleNamespace(error=lambda line, exc_info: lines.append(line) or 1 / 0))   # a broken log too
  if where == "receive":
    t.sock = None
  elif where == "garbage":
    t.sock = SimpleNamespace(receive=lambda non_blocking: b"\xff" * 64)
  elif where == "log":
    t.pub = None
  else:
    action = None
  for i in range(5):
    one(t, i, action)
  assert t.dead and len(lines) == 1


@pytest.mark.parametrize("before, after", [(.0011, 0.), (.0009, .0012)])
def test_a_slow_choice_ends(monkeypatch, before, after):
  """Two limits: the part before modelV2 (CHOOSE_S), and all of it with the report (SLOW_S)."""
  lines, clock, t = [], [0.0], S.ModeldSwitch()
  monkeypatch.setattr(S, "cloudlog", SimpleNamespace(error=lambda line, exc_info: lines.append(line)))
  monkeypatch.setattr(S, "time", SimpleNamespace(monotonic=lambda: clock[0], monotonic_ns=lambda: int(clock[0] * 1e9)))

  def takes(what, seconds):
    real = what.step
    monkeypatch.setattr(what, "step", lambda *a: (clock.append(clock.pop() + seconds), real(*a))[1])
  takes(t.choice, before)
  takes(t.loss, after)
  for i in range(50):
    one(t, i)
  assert t.dead and t.frames == (S.SLOW_MAX if after else S.CHOOSE_MAX + 1) and len(lines) == 1


def test_the_choice_is_cheap_and_leaves_no_garbage():
  """With the big model in the message at each frame. Laptop: median under 0.6 ms, generous. modeld runs with the garbage collector off."""
  t, queue, took = S.ModeldSwitch(), [], []
  t.sock = SimpleNamespace(receive=lambda non_blocking: queue.pop(0) if queue else None)
  dats = [big_answer(i, path=[.01] * S.PATH_POINTS).to_bytes() for i in range(1, 601)]
  small = small_v2()
  small.action = ACTION
  messages = [log.Event.new_message() for _ in dats]
  for m in messages:
    m.modelV2 = small
  gc.collect()
  gc.disable()
  try:
    for i, (dat, m) in enumerate(zip(dats, messages, strict=True), 1):
      if i == 101:
        gc.collect()   # from here on it drives
      queue.append(dat)
      v = m.modelV2
      start = time.thread_time()   # not the time in which other programs had the core
      t.choose(v, i, 20., ACTION, eof_ns=eof_of(i))
      took.append(time.thread_time() - start)
      t.report(i, None)
      assert t.choice.big is (i >= S.GOOD_FRAMES) and (i < S.GOOD_FRAMES + 30 or v.orientationRate.z[0] == pytest.approx(.01))
    del m, v
    garbage = gc.collect()
  finally:
    gc.enable()
  print(f"choice: median {np.median(took) * 1e6:.0f} us, 99 % {np.percentile(took, 99) * 1e6:.0f} us; garbage {garbage}")
  assert garbage < 50
  assert np.median(took[100:]) < .0006
  assert not t.dead and t.choice.drives == 601 - S.GOOD_FRAMES


# -- what comes from the big model ---------------------------------------------------------------

def with_frame(t, frame_id, v=20.):
  m = small_v2()
  m.frameId, m.action, m.meta.laneChangeState = frame_id, ACTION, "off"
  t.choose(m, frame_id, v, ACTION)
  t.report(frame_id, None)
  return m


def test_which_parts_come_from_which_model():
  """Only what has a rail. radard takes velocity.x[0] off the small model's leads, so velocity must be the small model's too."""
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  frames(t, pm, 80, bigCurvature=.0015, path=[.01] * S.PATH_POINTS)
  assert t.choice.big and not t.choice.fading
  answer(pm, 81, bigCurvature=.0015, path=[.001 * i for i in range(S.PATH_POINTS)])
  got, want = with_frame(t, 81), small_v2()
  want.frameId, want.action = 81, {"desiredCurvature": .0015, "desiredAcceleration": got.action.desiredAcceleration}
  assert got.action.desiredAcceleration != ACTION.desiredAcceleration
  want.orientationRate.z = [.001 * i for i in range(S.PATH_POINTS)] + [0.] * (33 - S.PATH_POINTS)
  assert str(got.as_reader()) == str(want.as_reader())


def test_a_held_frame_uses_the_last_path_again():
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  frames(t, pm, 80, path=[.01] * S.PATH_POINTS)
  for i in range(81, 85):
    m = with_frame(t, i)
    assert m.frameId == i and rate_of(m) == pytest.approx(.01) and t.choice.big, "Jetlink's rule: the number is this frame's"
  assert 0 < rate_of(with_frame(t, 85)) < .01 and not t.choice.big and not t.dead


def rate_of(m):
  return m.orientationRate.z[3]


@pytest.mark.parametrize("path", [[], [0.] * 9, [0.] * 11, [0.] * 9 + [math.nan], [math.inf] + [0.] * 9])
def test_an_answer_without_its_whole_path_is_none(path):
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  frames(t, pm, 60)
  assert t.choice.big
  answer(pm, 61, path=path)
  with_frame(t, 61)
  assert not t.choice.big and t.choice.reason == S.NOT_WHOLE and not t.dead


@pytest.mark.parametrize("v, rate, big", [(20., .024, True), (20., .026, False), (20., -.026, False), (2., .19, True), (2., .21, False), (8.9, .11, True),
                                          (8.9, .114, False), (10.1, .073, True), (10.1, .076, False), (11.2, .044, True), (11.2, .045, False)])
def test_the_path_that_the_car_steers_with_has_the_same_rail(v, rate, big):
  """0.5 m/s2, up to 9 m/s 1.0, at 5 m/s under it. Nothing is cut: outside, the small model's at that frame."""
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  frames(t, pm, 60, v=v)
  answer(pm, 61, path=[rate] * S.PATH_POINTS)
  m = with_frame(t, 61, v)
  assert t.choice.big is big and t.choice.path == pytest.approx(abs(rate) * max(v, 5.)) and not t.dead
  part = 1 - t.choice.left[0] if big else t.choice.left[0]
  assert 0 < part <= 1 and rate_of(m) == pytest.approx(rate * part if big else 0)
  assert big or t.choice.reason == (S.TOO_FAR if v > 5 else S.SLOW_FAR) and "lateral" in t.choice.held


@pytest.mark.parametrize("point", [0, 9])
def test_the_part_of_the_path_that_is_checked(point):
  """Every point to 0.79 s. The Ford steering reads up to 0.3 s ahead and logs 0.7."""
  from openpilot.selfdrive.modeld.constants import ModelConstants
  assert ModelConstants.T_IDXS[S.PATH_POINTS - 2] < .7 < ModelConstants.T_IDXS[S.PATH_POINTS - 1]
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  frames(t, pm, 60)
  assert t.choice.big
  answer(pm, 61, path=[.05 * (i == point) for i in range(S.PATH_POINTS)])
  with_frame(t, 61)
  assert not t.choice.big


def test_a_path_that_is_far_does_not_come_back_before_2_s_inside():
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  for i in range(1, 201):
    answer(pm, i, path=[.05] * S.PATH_POINTS)
    with_frame(t, i)
    assert not t.choice.big and t.choice.reason in (S.TOO_FAR, "its history is not full")
  frames(t, pm, S.GOOD_FRAMES - 1, 201)
  assert not t.choice.big
  frames(t, pm, 1, 200 + S.GOOD_FRAMES)
  assert t.choice.big


def test_the_slow_turns_of_2026_12_28_stay_with_the_big_model():
  """11:14:50 and 11:14:57, 15 mph, 0.54 and 0.52 m/s2 apart: the big one was nearer to what the driver did. The same at 25 mph is too far."""
  for big, small in ((-.0220, -.0347), (-.0233, -.0356)):
    r = Told(v=6.6, big=(small, 0., False), small=(small, 0., False)).to_big()
    r.big = (big, 0., False)
    assert r.go(100).c.big and r.c.held == "" and r.c.out[0] == big and r.told == []
    r.v = S.FAST_V
    assert not r.go().c.big and r.c.reason == S.TOO_FAR


FAR = {"too far": (20., (.002, 0., False), False), "at low speed": (3., (.05, 0., False), False), "signal": (20., (.002, 0., False), True),
       "acceleration": (20., (0., -2., False), False)}


@pytest.mark.parametrize("name", FAR)
def test_after_too_far_it_is_back_one_second_after_the_two_agree(name):
  """Owner, 2026-12-28: it was out for 5 to 10 s, and 2 s of that were only this count."""
  r = Told(v=FAR[name][0]).to_big().go(60)
  _, r.big, r.signal = FAR[name]
  assert not r.go(100).c.big and S.AGREE_FRAMES * DT_MDL == 1.
  r.big, r.signal = r.small, False
  assert not r.go(S.AGREE_FRAMES - 1).c.big and r.c.reason == S.COMING_BACK and r.go().c.big
  assert not r.go(drop="link lost: x").c.big and not r.go(S.GOOD_FRAMES - 1).c.big and r.go().c.big, "the next one is a real loss"


@pytest.mark.parametrize("bad", [dict(drop="link lost: x"), dict(curvature=math.nan), dict(acceleration=math.inf), dict(acceleration=-11.), dict(history=50),
                                 dict(eof_ns=1), dict(age=-1), dict(age=S.HOLDS + 1), dict(n=S.LATE_ROW, age=None), "blocked", "small", "speed"],
                         ids=str)
@pytest.mark.parametrize("before", [False, True])
def test_a_real_fault_while_it_is_too_far_takes_the_whole_two_seconds(bad, before):
  """At any time after the change: also when it is good again long before the two agree."""
  r = Told().to_big().go(60)
  r.big = (.002, 0., False)
  r.go(10)
  if not before:
    r.big = r.small
    r.go(5)
  if bad == "blocked":
    r.blocked = True
    r.go()
    r.blocked = False
  elif bad == "small":
    r.small, small = None, r.small
    r.go()
    r.small = small
  elif bad == "speed":
    r.v = math.nan
    r.go()
    r.v = 20.
  else:
    r.go(**bad)
  if before:
    r.go(10)
    r.big = r.small
  went = next(n for n in range(1, 100) if r.go().c.big)
  # the answer to the frame before a frame without small model or speed counts for nothing either
  assert S.GOOD_FRAMES <= went <= S.GOOD_FRAMES + 1


def test_one_late_answer_on_the_quick_way_back_costs_only_its_four():
  r = Told().to_big().go(60)
  r.big = (.002, 0., False)
  r.go(10)
  r.big = r.small
  r.go(10).go(late=True)
  went = next(n for n in range(1, 100) if r.go().c.big)
  assert S.AGREE_FRAMES - 10 < went <= S.AGREE_FRAMES - 10 + S.LATE_COST


def test_a_loss_by_too_many_held_answers_takes_the_whole_two_seconds():
  r = Told().to_big()
  for _ in range(200):
    if not r.go(age=1).c.big:
      break
    r.go()
  assert r.c.reason == S.TOO_MANY_HELD
  assert next(n for n in range(1, 100) if r.go().c.big) >= S.GOOD_FRAMES


def test_a_loss_by_the_clock_alone_takes_the_whole_two_seconds():
  """One frame where modeld itself was late: the answer that it holds is too old, and no other rule sees it."""
  r = Told().to_big().go(60)
  r.frame += 1
  r.c.step(r.answer, r.frame, r.frame * FRAME_NS + S.MAX_AGE_NS, r.v, r.small, eof_ns=r.frame * FRAME_NS - 40_000_000)
  assert not r.c.big and r.c.reason == S.LATE and r.c.late < S.LATE_ROW
  assert next(n for n in range(1, 100) if r.go().c.big) >= S.GOOD_FRAMES


def test_after_giving_up_for_too_far_it_takes_the_whole_two_seconds():
  r = Told().to_big()
  for _ in range(S.GIVE_UP):
    r.big = (.002, 0., False)
    r.go(5)
    r.big = r.small
    r.go(S.AGREE_FRAMES)
  assert r.c.gave_up == S.GAVE_UP and not r.c.big
  r.parked = True
  r.go(5)
  r.parked = False
  assert not r.go(S.GOOD_FRAMES - 1).c.big and r.go().c.big


@pytest.mark.parametrize("v, loss", [(4.99, False), (5., True)])
def test_too_far_to_the_side_at_low_speed_is_no_loss(v, loss):
  """In the recorded drive most of them were at a stop or in a slow turn."""
  r = Told(v=v).to_big()
  r.big = (.041, 0., False)
  assert not r.go().c.big and r.c.changes == loss and r.c.reason == (S.TOO_FAR if loss else S.SLOW_FAR)
  r.go(200)
  assert bool(r.told) is loss
  r.big = r.small
  assert not r.go(S.AGREE_FRAMES - 1).c.big and r.go().c.big and r.c.changes == loss


@pytest.mark.parametrize("inside", [False, True])
def test_a_speed_around_5_ms_does_not_make_it_flicker(inside):
  """Both sides of the limit in turn, and the big model at the rail: each way back takes the whole 1 s, and each change fades."""
  r = Told(v=5., small=(.01, 0., False)).to_big()
  last, big, steps = r.c.out[0], [], []
  for i in range(1200):
    r.v = 5. + .3 * math.sin(i / 3)
    r.big = (.01 + (.0355 if inside and i % 90 > 10 else .0405), 0., False)
    r.go()
    steps.append(abs(r.c.out[0] - last) * r.v ** 2)
    last = r.c.out[0]
    big.append(r.c.big)
  changes = np.flatnonzero(np.diff(big))
  assert (len(changes) > 10) is inside
  assert all(b - a >= S.AGREE_FRAMES for a, b in zip(changes, changes[1:], strict=False) if big[b + 1])
  jump = .005 * 5.3 ** 2   # the big model's own step in this test
  assert max(steps) <= S.FADE_JERK * DT_MDL + jump + 1e-6 and not any(big[:S.AGREE_FRAMES])
  assert inside or r.c.changes <= 1


def test_a_path_that_is_far_in_the_log(monkeypatch):
  got = logged(monkeypatch)
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  frames(t, pm, 60)
  assert t.choice.big
  answer(pm, 61, path=[.05] * S.PATH_POINTS)
  with_frame(t, 61)
  assert got[-1].pathLatAccel == pytest.approx(1.) and got[-1].reason == S.TOO_FAR and not t.choice.big


def test_low_speed_too_far_in_the_log_and_the_mark(monkeypatch):
  got = logged(monkeypatch)
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  frames(t, pm, 60, v=4.)
  assert J.drives()
  frames(t, pm, 1, 61, v=4., bigCurvature=.05)
  assert got[-1].reason == S.SLOW_FAR and not got[-1].big and got[-1].held == "lateral" and not J.drives()
  frames(t, pm, 200, 62, v=4., bigCurvature=.05)
  assert not J.drives() and J.lost() is None and t.choice.changes == 0


@pytest.mark.parametrize("where", ["action", "path"])
def test_an_error_in_the_middle_gives_the_small_values_back(where):
  """tap.choose(): half of each model is worse than either."""
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  frames(t, pm, 60, path=[.01] * S.PATH_POINTS)
  answer(pm, 61, path=[.01] * S.PATH_POINTS)
  writes = []

  class Rates(list):
    def __setitem__(self, i, x):
      writes.append(i)
      if where == "path" and len(writes) == 5:
        raise OSError("in the middle")
      super().__setitem__(i, x)

  class Half(SimpleNamespace):
    def __setattr__(self, name, x):
      if where == "action" and name == "desiredAcceleration":
        raise OSError("in the middle")
      super().__setattr__(name, x)
  small = [.002 + .0001 * i for i in range(33)]
  z = Rates(small)
  m = SimpleNamespace(orientationRate=SimpleNamespace(z=z), action=Half(), meta=SimpleNamespace(laneChangeState="off"))
  t.choose(m, 61, 20., ACTION)
  assert writes and isinstance(t.failed, OSError) and m.action is ACTION and list(z) == small
  t.report(61, None)
  assert t.dead


def test_the_answer_and_its_path_go_together(monkeypatch, tmp_path):
  """jetlink_shadowd: one message for modeld, before the log's. Empty for an answer that is none."""
  monkeypatch.setattr(J, "READY", tmp_path / "ready")
  client, sent = Client(), []
  good = client.infer
  client.infer = lambda *a, **kw: good(*a, **kw) if a[2] != 2 else raw_output(float("nan"))
  bus = Bus([message(i) for i in range(1, 5)])
  monkeypatch.setattr(bus, "send", lambda service, msg: sent.append((service, msg.as_reader())))
  with pytest.raises(StopIteration):
    shadowd.serve(shadowd.Shadow(client, SPEC, J.adapter().model_face()), bus, bus)
  assert [s for s, _ in sent] == [S.ANSWERS, "customReserved15"] * 4
  for (_, both), (_, logged_one) in zip(sent[::2], sent[1::2], strict=True):
    a = both.customReserved7.answer
    assert str(a) == str(logged_one.customReserved15) and both.logMonoTime == logged_one.logMonoTime
    if a.dropReason:
      assert len(both.customReserved7.path) == 0 and np.isnan(both.customReserved7.pathEnd)
      assert not len(both.customReserved7.rate) and not len(both.customReserved7.speed) and not len(both.customReserved7.x)
      continue
    assert list(both.customReserved7.path) == pytest.approx([BIG] * S.PATH_POINTS) and np.isfinite(a.bigCurvature)
    assert np.isfinite(both.customReserved7.pathEnd)
  assert sum(m.customReserved15.dropReason != "" for s, m in sent if s == "customReserved15") == 1


def test_the_path_is_the_turn_rate_of_the_first_points(monkeypatch):
  shadow = shadowd.Shadow(Client(), SPEC, J.adapter().model_face())
  real = shadow.parser.parse_outputs
  plan = np.arange(33 * 15, dtype=np.float32).reshape(1, 33, 15) * 1e-4
  monkeypatch.setattr(shadow.parser, "parse_outputs", lambda outs: real(outs) | {"plan": plan})
  shadow.run(message(1).customReserved16)
  m = messaging.new_message("modelV2")
  outputs = real({k: raw_output(0.)[np.newaxis, v] for k, v in SLICES.items()}) | {"plan": plan}
  fill_model_msg(m, outputs, ACTION, PublishState(), 0, 0, 0, 0., 0, 0., True)
  assert shadow.rates == pytest.approx(S.near_rate(m.modelV2)), "as modeld's own code fills orientationRate.z"
  assert shadow.path_end == pytest.approx(m.modelV2.position.x[-1]) and shadow.path_end > 0
  assert [pytest.approx(p) for p in shadow.whole] == [list(m.modelV2.orientationRate.z), list(m.modelV2.velocity.x), list(m.modelV2.position.x)]


def test_plannerd_gets_the_whole_path_and_the_log_has_its_turn_rate(monkeypatch):
  """bigcurve3pnw: rate, speed and x in the answer; the rate in the log with bigX, so that a drive can be replayed."""
  shadow, sent = shadowd.Shadow(Client(), SPEC, J.adapter().model_face()), []
  for i in (1, 2):
    shadow.path = i == 1   # serve() sets it for every 4th
    shadowd.send(shadow, SimpleNamespace(send=lambda service, msg: sent.append(msg.as_reader())), shadow.run(message(i).customReserved16))
  both, logged, _, second = sent
  a = both.customReserved7
  assert len(a.rate) == len(a.speed) == len(a.x) == 33 and [list(a.rate), list(a.speed), list(a.x)] == shadow.whole
  assert list(a.rate)[:S.PATH_POINTS] == list(a.path) and a.x[-1] == a.pathEnd
  assert list(logged.customReserved15.bigRate) == list(a.rate) and not len(second.customReserved15.bigRate)


def test_one_point_that_is_not_finite_is_no_answer(monkeypatch):
  shadow = shadowd.Shadow(Client(), SPEC, J.adapter().model_face())
  real = shadow.parser.parse_outputs
  def parse(outs):
    out = real(outs)
    out["plan"] = out["plan"].copy()
    out["plan"][0, 3, Plan.ORIENTATION_RATE.start + 2] = np.inf
    return out
  monkeypatch.setattr(shadow.parser, "parse_outputs", parse)
  r = shadow.run(message(1).customReserved16).customReserved15
  assert r.dropReason == "not finite" and r.bigCurvature == 0


# -- the review of commit 1: numbers, times and ends --------------------------------------------

def driving(monkeypatch):
  """It has driven for longer than PROVING_FRAMES: from then on the last answer may be used again."""
  w = Waiting(monkeypatch).go(S.GOOD_FRAMES + S.PROVING_FRAMES + 10)
  assert w.t.choice.big and w.t.choice.drives > S.PROVING_FRAMES
  return w


def test_camerad_starts_again(monkeypatch):
  """N1: the answers to the pictures before that have higher numbers, or by chance the same."""
  w = driving(monkeypatch)
  w.frame = 0
  w.go(ms=None)
  assert not w.t.choice.big and w.t.choice.reason != "" and w.t.answer is None
  w.go(5, ms=20., frameId=1060, eof_ns=round(1003 * 1e9))   # still on their way
  assert not w.t.choice.big and w.t.choice.good == 0
  w = driving(monkeypatch)
  old = round(w.eof * 1e9)
  w.frame, w.eof = w.frame - 1, w.eof + 1.5
  w.go(ms=20., eof_ns=old)
  w.frame -= 1
  assert w.go(ms=None).t.answer is None, "forgotten, whatever its age"
  assert not w.t.choice.big and w.t.choice.good == 0, "the same number, another picture"


def test_an_answer_with_a_number_from_the_future(monkeypatch):
  w = driving(monkeypatch)
  w.go(ms=20., frameId=w.frame + 11)
  assert not w.t.choice.big and w.t.choice.reason == S.WRONG_FRAME and w.end == pytest.approx(46., abs=.01), "wait() does not take it either"


@pytest.mark.parametrize("skipped, big", [(0, True), (3, True), (4, False), (6, False)])
def test_the_camera_skips_frames(monkeypatch, skipped, big):
  """The answer has just been made, for a picture from before the gap: one that is more than HOLDS frames old never drives."""
  w = driving(monkeypatch)
  last = w.frame
  w.frame, w.eof = w.frame + skipped, w.eof + skipped * .05
  w.go(ms=30., frameId=last, of=.05 * (skipped + 1))
  assert w.t.choice.big is big and (big or w.t.choice.reason == S.LATE)
  assert not big or w.t.choice.held_by_age == [skipped == n for n in range(4)]


def test_the_age_counts_from_the_picture(monkeypatch):
  """The numbers fit and it has just been made, but the picture is old: the camera stood still."""
  w = driving(monkeypatch)
  last, old = w.frame, round(w.eof * 1e9)
  w.eof += .3
  w.go(ms=30., frameId=last, eof_ns=old)
  assert not w.t.choice.big and w.t.choice.reason == S.LATE


def test_the_first_frame_after_an_outage_of_the_small_model():
  """N2: from what was sent last to the small model of now, but never farther from it than the rail. What the two were apart a second ago means
  nothing any more."""
  for small, big, now in (((.002, 0., False), (.0013, 0., False), (0., 0., False)), ((.0012, 0., False), (.0019, 0., False), (.0032, .4, False)),
                          ((0., 0., False), (.0007, -1., False), (0., 0., False))):
    r = Road(v=25., big=big, small=small).to_big().go(60)
    sent = r.c.out
    r.small = None
    r.go(20, age=None)
    assert r.c.out == sent and r.c.fading
    r.small, last, low, high = now, sent, min(sent[0], now[0]), max(sent[0], now[0])
    for _ in range(60):
      r.go(age=None)
      assert abs(r.c.out[0] - now[0]) * 25 ** 2 <= S.RAIL_LAT + 1e-6
      assert abs(r.c.out[0] - last[0]) * 25 ** 2 <= S.FADE_JERK * DT_MDL + 1e-6 or abs(last[0] - now[0]) * 25 ** 2 > S.RAIL_LAT
      assert r.c.out[1] - last[1] <= S.FADE_JERK * DT_MDL + 1e-6
      assert low - 1e-9 <= r.c.out[0] <= high + 1e-9, "between the two, never beyond"
      last = r.c.out
    assert last == now and not r.c.fading


def test_an_outage_without_the_big_model_is_as_without_jetlink():
  r = Road(small=(.002, -1., False))
  r.go(5, age=None)
  r.small = None
  r.go(20, age=None)
  assert not r.c.fading
  r.small = (0., .5, False)
  assert r.go(age=None).c.out == r.small


def two_models(rng, r):
  """Both, inside each other's rails."""
  v5 = max(r.v, 5.) ** 2
  small = (float(np.clip(r.small[0] * v5 + rng.normal(0, .1), -3, 3) / v5), float(np.clip(r.small[1] + rng.normal(0, .3), -3.4, 2)), False)
  return small, (small[0] + float(rng.uniform(-.49, .49)) / v5, small[1] + float(rng.uniform(-1.4, .29)), False)


def test_the_output_is_always_between_the_two_models():
  """Carbon 1, the property. Random models, losses, holds, changes back in the middle of a fade, and outages of the small model."""
  rng = np.random.default_rng(3)
  r, jerk = Road().to_big(), S.FADE_JERK * DT_MDL
  r.c.count = lambda: None
  fades = middle = frozen = held_low = outages = 0
  for _ in range(40000):
    r.v = float(np.clip(r.v + rng.normal(0, .2), 0, 35))
    last, was, fading, old = r.c.out, r.c.big, r.c.fading, r.c.old_now[:2]
    small, big = two_models(rng, r)
    if rng.random() < .002:
      keep, r.small = r.small, None
      r.go(8, age=None)
      assert r.c.out == last, "sent again"
      r.small = keep
      outages += r.c.fading
      continue
    r.small, r.big = small, big
    if rng.random() < .3:
      r.c.good = S.GOOD_FRAMES   # so that it comes back in the middle of a fade
    r.go(age=None if rng.random() < .1 else 0)
    source, now, end = r.c.source, r.c.out, r.c.old_now[:2]
    if not fading and not r.c.fading:
      assert now == source
      continue
    fades += 1
    middle += fading and r.c.big != was
    # the other end of the fade: the other model at this frame, or what was sent last, or the end of the frame before
    live = small[:2] if r.c.big else S.rails(big, small, r.v)[0][:2]
    room = S.lateral_room(r.v)
    assert any(end[1] == x[1] and end[0] == pytest.approx(np.clip(x[0], small[0] - room, small[0] + room), abs=1e-12) for x in (live, last[:2], old))
    frozen += end == old
    for n in (0, 1):
      low, high = min(source[n], end[n]), max(source[n], end[n])
      if n == 1:
        assert now[1] <= last[1] + jerk + 1e-9, "at its end too"
        held_low += now[1] < low - 1e-9
        low = min(low, last[1] + jerk, small[1])   # both let go of the brake; or what was sent last was less braking than the small model wants now
      assert low - 1e-9 <= now[n] <= high + 1e-9, (n, now, source, end)
    assert now[1] <= max(source[1], small[1]) + 1e-9
  assert min(fades, frozen) > 3000 and min(middle, held_low) > 100 and outages > 20, (fades, middle, frozen, held_low, outages)


def test_a_model_that_brakes_less_in_the_fade_gives_no_throttle():
  """Carbon 1, first example: from -0.60 to +0.25 m/s2 in one frame."""
  r = Road(big=(0., -1.2, False), small=(0., .3, False)).to_big().go(5)
  before = r.c.out[1]
  r.big = (0., -.2, False)
  r.go()
  assert before < 0 and r.c.out[1] <= before + S.FADE_JERK * DT_MDL + 1e-9 and r.c.out[1] < 0
  for _ in range(20):
    r.go()
    assert r.c.out[1] <= .3
  assert r.c.out[1] == -.2


def test_what_is_left_of_the_big_model_is_not_added_in_a_curve():
  """Carbon 1, second example: 1.65 m/s2 where neither wanted more than 1.30."""
  r = Road(big=(.00325, 0., False), small=(.0020, 0., False)).to_big().go(30)
  r.blocked = True   # a change with both models there
  for small in (.0026, .00325, .00325, .00325):
    r.small = (small, 0., False)
    r.go()
    assert .0020 <= r.c.out[0] <= .00325 + 1e-12


def test_it_never_steers_to_the_other_side_of_both():
  """Carbon 1, third example: -0.38 m/s2 when both went back to zero."""
  r = Road(big=(.0012, 0., False), small=(0., 0., False)).to_big()
  r.big = (0., 0., False)
  for _ in range(20):
    assert 0 <= r.go().c.out[0] <= .0012


def test_a_change_in_the_middle_of_a_fade_starts_from_what_was_sent(no_rails):
  r = Road(big=(.002, -2., False), small=(0., 0., False)).to_big().go(3)
  mid = r.c.out
  r.lose()
  assert 0 < mid[0] < .002 and 0 < mid[0] - r.c.out[0] <= mid[0] * .1 + 1e-9
  assert mid[1] < r.c.out[1] <= mid[1] + S.FADE_JERK * DT_MDL + 1e-9


def test_a_value_outside_of_the_rail_is_no_end_of_the_fade():
  """It is what the small model takes over from: that must not go out for a moment."""
  r = Road(big=(.001, 0., False), small=(0., 0., False)).to_big().go(60)
  r.big = (.005, 0., False)
  r.go()
  assert r.c.reason == S.TOO_FAR and .0008 < r.c.out[0] < .001
  last = r.c.out[0]
  assert r.go().c.out[0] < last


def test_the_fade_to_the_big_model_stays_inside_the_rail():
  """It comes back in the middle of a fade, so it starts from what was sent last. Then a curve begins, and both models go there at once."""
  r = Road(big=(.001, 0., False)).to_big().go(60).lose().go(2)
  r.c.good = S.GOOD_FRAMES
  assert r.go().c.big and r.c.fading
  r.small, r.big = (.004, 0., False), (.0045, 0., False)
  assert r.go().c.big and (r.c.out[0] - .004) * 400 == pytest.approx(.2 - r.c.left[0] * (.2 + S.RAIL_LAT)), "the end that goes out is at the rail"


def test_the_limit_upwards_goes_on_after_the_end_of_the_fade():
  r = Road(big=(0., -1., False), small=(0., -1., False)).to_big().go(60).lose().go(7)
  assert r.c.fading and not r.c.capped
  r.small, last = (0., 1., False), r.c.out[1]
  for _ in range(20):
    r.go(age=None)
    assert r.c.out[1] - last <= S.FADE_JERK * DT_MDL + 1e-9
    last = r.c.out[1]
  assert last == 1. and not r.c.fading


def test_the_other_models_live_values_do_not_come_back_in(no_rails):
  """The coordinator's case 3: that would be a step."""
  r = Road(big=(.002, 0., False), small=(0., 0., False)).to_big().go(60).lose()
  last = r.c.out[0]
  r.big = (-.004, 0., False)
  for _ in range(9):
    r.go()
    assert 0 <= r.c.out[0] <= last
    last = r.c.out[0]


@pytest.mark.parametrize("comes_back", [False, True])
def test_the_other_model_is_lost_in_the_middle_of_a_fade(comes_back, no_rails):
  """It fades on from its last value, at the same pace, and a live value that comes back is not used."""
  r = Road(big=(.002, 0., False), small=(0., 0., False)).to_big().go(60)
  r.blocked, r.big = True, (.001, 0., False)
  r.go(3)
  assert r.c.out[0] == pytest.approx(.001 * .7), "the big model as it is now"
  r.big = (.002, 0., False)
  assert r.go().c.out[0] == pytest.approx(.002 * .6)
  r.go(age=None)
  r.big = (-.004, 0., False)
  for left in (.4, .3, .2, .1, 0.):
    assert r.go(age=0 if comes_back else None).c.out[0] == pytest.approx(.002 * left, abs=1e-12)


def test_an_outage_of_the_small_model_in_the_middle_of_a_fade():
  r = Road(big=(.001, 0., False), small=(0., 0., False)).to_big().go(60).lose().go(4, age=None)
  last = r.c.out[0]
  r.small = None
  r.go(20, age=None)
  r.small = (-.003, 0., False)
  r.go(age=None)
  assert (r.c.out[0] + .003) * 400 == pytest.approx(.9 * S.RAIL_LAT), "Carbon 2: the small model alone holds it now: from its rail, and the fade goes on"
  assert r.c.jump[:2] == pytest.approx(((-.003 - last) * 400, (r.c.out[0] - last) * 400)), "in the log like a change"


def test_the_end_of_the_early_hand_over_in_the_pause(monkeypatch):
  """It may not try again after that, and the driver reads the new reason."""
  w = driving(monkeypatch)
  w.t.choice.gave_up, w.t.choice.gave_up_at = S.GAVE_UP, w.t.choice.frame
  w.go(20)
  assert J.refused() == S.GAVE_UP and not w.t.dead
  w.tap.early.dead = True
  w.go(2)
  assert J.refused() == S.NO_EARLY and w.t.dead


@pytest.mark.parametrize("bad", [{}, {"bigCurvature": .5}, {"bigAcceleration": -3.}, {"bigAcceleration": .5}, {"bigCurvature": .01}])
def test_no_answer_is_overwritten_unseen(monkeypatch, bad):
  """Carbon 2: it came after the wait, so together with the next one, and was out of the limits, or on a rail. Only the next one is in time."""
  w = Waiting(monkeypatch).go(S.GOOD_FRAMES - 2, ms=42.)
  assert w.t.choice.good == S.GOOD_FRAMES - 2 and not w.t.choice.big
  w.go(ms=48., **bad).go(ms=36.)
  assert len(w.t.fresh) == 2 and w.t.choice.new and w.t.choice.good == (0 if bad else S.GOOD_FRAMES - 1 - S.LATE_COST), "only late: four less"
  assert w.go(S.LATE_COST + 1, ms=36.).t.choice.big is not bool(bad)
  w.go(S.GOOD_FRAMES - 2 - S.LATE_COST, ms=36.)
  assert w.t.choice.big is not bool(bad) and w.go(ms=36.).t.choice.big, "else all of the 2 s"


@pytest.mark.parametrize("rate, big", [(.024, True), (.026, False)])
def test_the_path_of_the_answer_before_is_checked_too(monkeypatch, rate, big):
  w = Waiting(monkeypatch).go(S.GOOD_FRAMES - 2, ms=42.)
  w.go(ms=48., path=[rate] * S.PATH_POINTS).go(ms=36.)
  assert len(w.t.fresh) == 2 and bool(w.t.choice.good) is big
  assert w.go(S.LATE_COST + 1, ms=36.).t.choice.big is big


def test_a_frame_without_an_answer_right_before_it_would_drive(monkeypatch):
  """The proof for the frame before came late, and this one waited in vain."""
  w = Waiting(monkeypatch).go(S.GOOD_FRAMES - 1, ms=42.)
  assert w.t.choice.ready
  w.go(ms=None)
  assert w.naps and w.t.choice.gap == 1 and not w.t.choice.big
  assert not w.go(ms=42.).t.choice.big


def test_two_answers_wait_in_the_real_queue():
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  frames(t, pm, 60)
  answer(pm, 61, bigCurvature=.5)
  frames(t, pm, 1, 62)
  assert not t.choice.big and t.choice.reason == "out of limits"


def test_a_bad_answer_between_two_good_ones_is_a_loss_too(monkeypatch):
  """Late and out of limits, while the big model drives: the next one came in the same frame."""
  w = driving(monkeypatch)
  w.go(ms=48., bigCurvature=.5)
  assert w.t.choice.big, "not here yet"
  w.go(ms=20.)
  assert not w.t.choice.big and w.t.choice.reason == "out of limits" and w.t.choice.changes == 1


@pytest.mark.parametrize("since", [5, S.PROVING_FRAMES + 10])
@pytest.mark.parametrize("held", [0, S.HOLDS])
@pytest.mark.parametrize("what", ["long", "blip"])
def test_a_blocked_frame_is_never_a_late_answer(monkeypatch, since, held, what):
  """Carbon 4: it did not wait for the answer, and said that none came in time."""
  if held and since < S.PROVING_FRAMES:
    pytest.skip("then the big model is out already")
  w = Waiting(monkeypatch).go(S.GOOD_FRAMES + since, ms=42.)
  assert w.t.choice.big
  w.go(held, ms=None)
  assert w.t.choice.big
  w.got.clear()
  w.cs.valid = {"carState": False}
  w.go(ms=42.)
  assert not w.naps and not w.t.choice.big and w.t.choice.reason == S.LANE_CHANGE and w.t.choice.changes == 0
  w.go(30 if what == "long" else 0, ms=42.)
  assert w.t.choice.reason == S.LANE_CHANGE and not w.t.choice.missing
  w.cs = Car()
  w.go(S.GOOD_FRAMES + 2, ms=42.)
  assert w.t.choice.big and w.t.choice.changes == 0 and J.lost() is None
  assert not any(m.gapFrames for m in w.got if m.gapOpen) or held


def test_a_blocked_frame_after_a_gap_of_the_camera_is_no_loss(monkeypatch):
  """The last answer is too old by the clock, and nobody waited for the one to this frame."""
  w = driving(monkeypatch)
  w.eof += .3
  w.cs.valid = {"carState": False}
  w.go(ms=42.)
  assert not w.t.choice.big and w.t.choice.reason == S.LANE_CHANGE and w.t.choice.changes == 0


def test_one_missing_answer_on_the_way_back_is_one_gap(monkeypatch):
  """The next ones come just after modelV2, as always: the gap is over with the first of them."""
  w = Waiting(monkeypatch).go(10, ms=42.).go(ms=None).go(ms=42.)
  assert w.t.choice.gap and w.t.choice.good == 9 - S.LATE_COST + 1
  w.go(ms=42.)
  assert not w.t.choice.gap and w.t.choice.reason == S.COMING_BACK
  assert w.go(S.GOOD_FRAMES + 2, ms=42.).t.choice.big
  w = Waiting(monkeypatch).go(10, ms=42.).go(5, ms=42., dropReason="not finite")
  assert w.t.choice.gap and w.t.choice.reason == "not finite", "an answer that is none is a gap too"


@pytest.mark.parametrize("side", ["leftBlinker", "rightBlinker", None])
def test_the_blinkers_of_the_car_make_too_far_no_loss(monkeypatch, side):
  w = driving(monkeypatch)
  if side:
    setattr(w.cs["carState"], side, True)
  w.go(S.LOST_FRAMES + 5, bigCurvature=.01)
  assert not w.t.choice.big and w.t.choice.reason == (S.LANE_CHANGE if side else S.TOO_FAR)
  assert (J.lost() is None) is bool(side)


@pytest.mark.parametrize("off_early", [0, 1])
@pytest.mark.parametrize("seconds", [.2, 1.5, 6.])
def test_the_end_of_a_turn_with_the_signal_on_is_no_loss(monkeypatch, off_early, seconds):
  """Neon, Carbon: the sign came when the blinker went off. The answer to the frame before came with the signal on, and so did all 20 of FAR_FRAMES."""
  w = driving(monkeypatch)
  w.v = 10.
  w.cs["carState"].leftBlinker = True
  w.go(round(seconds / DT_MDL), ms=42., bigCurvature=.01)
  assert not w.t.choice.big and w.t.choice.reason == S.LANE_CHANGE and not w.t.choice.far
  w.cs["carState"].leftBlinker = False
  w.go(off_early, ms=42., bigCurvature=.01)
  assert w.t.choice.reason == S.LANE_CHANGE, "the answer that is there is of the frame before"
  for _ in range(S.GOOD_FRAMES + 2):
    w.go(ms=42.)
    assert J.lost() is None and w.t.choice.far <= off_early
  assert w.t.choice.big and w.t.choice.changes == 0


@pytest.mark.parametrize("small, big", [(-.5, -.1), (-.5, -2.1), (0., 1.2)])
@pytest.mark.parametrize("on, after", [(18, 0), (20, 0), (20, 2), (1, 0)])
def test_a_second_on_the_acceleration_rail_with_a_turn_signal_in_it_is_no_loss(small, big, on, after):
  """Neon jl3, 2: the signal went off after 0.9 to 1 s, and the first or third frame after it was told as a loss."""
  r = Told(v=12., big=(0., small, False), small=(0., small, False)).to_big().go(S.PROVING_FRAMES)
  r.signal, r.big = True, (0., big, False)
  assert r.go(on).c.big and r.c.held == "acceleration"
  r.signal = False
  r.go(S.FAR_FRAMES + 1 - on)
  assert not r.c.big and r.c.reason == S.LANE_CHANGE, "still not longer than 1 s"
  r.go(after)
  r.big = r.small
  assert r.go(S.GOOD_FRAMES).c.big and r.told == [] and r.c.changes == 0
  r.big = (0., big, False)
  assert not r.go(S.FAR_FRAMES + 1).c.big and r.c.reason == S.TOO_FAR and r.told == [r.frame] and r.c.changes == 1, "a second without a signal is one"


def test_too_far_to_the_side_right_after_the_signal_is_a_loss():
  r = Told().to_big()
  r.signal, r.big = True, (0., -2., False)
  r.go(10)
  r.signal, r.big = False, (.002, -2., False)
  assert not r.go().c.big and r.c.reason == S.TOO_FAR


def test_too_far_after_the_turn_signal_is_a_loss(monkeypatch):
  w = driving(monkeypatch)
  w.cs["carState"].leftBlinker = True
  w.go(30, ms=42., bigCurvature=.01)
  w.cs["carState"].leftBlinker = False
  w.go(S.LOST_FRAMES, ms=42., bigCurvature=.01)
  assert J.lost() is None and w.t.choice.reason == S.TOO_FAR
  assert w.go(2, ms=42., bigCurvature=.01) and J.lost() is not None


def test_a_signal_goes_with_its_own_frame(monkeypatch):
  """Neon 2: slow and with the signal on, and at the next frame neither, but no new answer."""
  w = driving(monkeypatch)
  w.v, w.cs["carState"].leftBlinker = S.RAIL_SPEED - .1, True
  assert w.go(ms=42., bigCurvature=.05).t.choice.reason == S.LANE_CHANGE
  w.v, w.cs["carState"].leftBlinker = S.RAIL_SPEED + .1, False
  assert w.go(ms=42.).t.choice.reason == S.LANE_CHANGE and w.t.choice.held == "lateral"
  assert w.go(ms=42.).t.choice.reason == S.COMING_BACK
  w = driving(monkeypatch)
  assert w.go(ms=42., bigCurvature=.01).t.choice.reason == S.TOO_FAR
  w.cs["carState"].leftBlinker = True
  assert w.go(ms=42.).t.choice.reason == S.TOO_FAR, "the signal came later"


@pytest.mark.parametrize("cs", [Car(leftBlinker=True, rightBlinker=True), Car(leftBlinker=True, valid=False), Car(leftBlinker=True, alive=False)])
def test_hazard_lights_and_an_old_blinker_excuse_nothing(monkeypatch, cs):
  """Neon 3. Only the small model drives, and the answer to such a frame, read at the next one, is what it is: too far."""
  w = driving(monkeypatch)
  w.cs = cs
  assert not w.go(ms=42., bigCurvature=.01).t.choice.big and w.t.choice.reason == S.LANE_CHANGE and not w.naps
  w.cs = Car()
  assert w.go(ms=42.).t.choice.reason == S.TOO_FAR and w.t.choice.held == "lateral"


def test_a_lane_change_excuses_nothing_while_it_is_blocked(monkeypatch):
  """Neon jl3, 4: the hazard lights come on in the middle of it."""
  t = driving(monkeypatch).t
  one, signals = small_v2(), []
  one.meta.laneChangeState = "laneChangeStarting"
  t.step = lambda *args: signals.append(args[-1])
  for blocked in (False, True):
    t.choose(one, t.last_id + 1, 20., ACTION, blocked=blocked)
  assert signals == [True, False]


def test_a_forgotten_turn_signal_excuses_nothing_after_20_s():
  far = (.002, 0., False)
  r = Told().to_big()
  r.signal, r.v = True, 0.
  r.go(2 * S.SIGNAL_FRAMES)   # a red light
  r.v = 20.
  r.go(S.SIGNAL_FRAMES - 1).big = far
  assert r.go().c.reason == S.LANE_CHANGE and r.c.changes == 0
  r.big = r.small
  r.go(S.GOOD_FRAMES).big = far
  assert r.c.big and r.go().c.reason == S.TOO_FAR and r.c.changes == 1
  assert r.go(S.LOST_FRAMES).told, "and the driver is told"
  r.blocked, r.signal = True, False   # carState is not known for a moment
  r.go().blocked, r.signal = False, True
  assert r.go().c.reason == S.TOO_FAR, "still the same one"
  r.signal = False
  r.go().signal = True
  assert r.go().c.reason == S.LANE_CHANGE, "a new one"


def test_no_answers_during_a_turn_signal_is_still_a_loss(monkeypatch):
  w = driving(monkeypatch)
  w.cs["carState"].leftBlinker = True
  w.go(S.LOST_FRAMES + 5, ms=None)
  assert w.t.choice.reason == S.LATE and J.lost() is not None


@pytest.mark.parametrize("waited", [False, True])
def test_the_stamp_of_modelv2_is_the_time_it_goes_out(monkeypatch, waited):
  """N4: with the wait before it, the stamp of its making hid the delay. comma's modeld waits before it makes the message."""
  Params().put_bool("DisableJetlink", False, block=True)
  ends = []

  def choose(self, *args):
    time.sleep(.002)
    ends.append(time.monotonic_ns())
    return waited
  monkeypatch.setattr(tap.FrameTap, "choose", choose)
  d = Drive(monkeypatch, frames=30).run()
  stamps = {}
  for _, service, m in d.sent:
    stamps.setdefault(service, []).append(m.logMonoTime)
  assert set(stamps) == set(STOCK_SERVICES)
  for service, got in stamps.items():
    assert all((stamp >= end) is waited for stamp, end in zip(got[-20:], ends[-20:], strict=True)), service


def test_modeld_is_told_that_it_waited(monkeypatch):
  w = driving(monkeypatch)
  assert w.took is False
  assert w.go(ms=43.).took is True and w.go(ms=20.).took is False


@pytest.mark.parametrize("drove", [False, True])
def test_the_end_of_the_early_hand_over_is_a_refusal(monkeypatch, drove):
  """N5 A: no answer can come in time any more, and the mark stayed green."""
  w = driving(monkeypatch) if drove else Waiting(monkeypatch).go(5)
  w.curvature = -.001   # so that there is something to fade
  w.go(3)
  w.tap.early.dead = True
  last = w.t.choice.out[0]
  for _ in range(40):
    w.go(early=False, ms=60.)
    assert abs(w.t.choice.out[0] - last) * 400 <= S.FADE_JERK * DT_MDL + 1e-6
    last = w.t.choice.out[0]
  assert w.t.dead and last == pytest.approx(-.001) and not J.drives()
  assert J.refused() == S.NO_EARLY and (J.lost() is not None) is drove, "before it drove only the mark says it"
  assert sum(S.NO_EARLY in line for line in w.lines) == 1


@pytest.mark.parametrize("ms", [42., None])
def test_a_wait_that_is_switched_off_is_a_refusal(monkeypatch, ms):
  """N5 B: with answers just after modelV2 it began again every 2 s, for ever."""
  w = driving(monkeypatch)
  w.over = .002
  for _ in range(S.WAIT_LATE_MAX + 1):
    w.go(ms=None).go(3)
  w.over = 0.
  assert not w.t.waits
  w.go(30, ms=ms)
  assert w.t.dead and J.refused() == S.NO_WAIT and J.lost() is not None and not J.drives()
  assert sum(S.NO_WAIT in line for line in w.lines) == 1


def test_no_wait_is_no_wait_in_the_log(monkeypatch):
  """N6: a look at the clock takes time too, and gave a wait that ended at 0 ms."""
  w = driving(monkeypatch)
  w.tick = 2e-6
  w.go(9)
  assert [(m.answerWaitMs, m.waitEndMs) for m in w.got[-2:]] == [(0., 0.)] * 2
  w.go(5, ms=43.)
  assert w.got[-1].answerWaitMs == pytest.approx(5., abs=.6) and w.got[-1].waitEndMs == pytest.approx(43., abs=.6)


def test_the_frame_of_the_next_try_is_no_gap(monkeypatch):
  """N7: choose() and Choice.step() did not agree on that frame if there is a wait."""
  monkeypatch.setattr(S, "RETRY_FRAMES", 100)
  w = driving(monkeypatch)
  w.t.choice.gave_up, w.t.choice.gave_up_at = S.GAVE_UP, w.t.choice.frame
  seen = []
  for _ in range(110):
    w.go(ms=42.)
    seen.append((w.t.choice.big, w.t.choice.gap))
  assert not any(gap for _, gap in seen), seen
  assert [big for big, _ in seen].index(True) in (100, 101) and w.t.choice.retries == 1


def test_an_error_around_the_choice_is_a_loss_and_not_the_end_of_modeld(monkeypatch):
  """N8."""
  w = driving(monkeypatch)
  w.curvature = .0007
  w.cs = {}
  w.go()
  assert w.t.dead and J.lost() is not None and not J.drives() and "failed" in J.refused()
  assert w.sent.action.desiredCurvature == pytest.approx(.0007)


# -- the big model that really drives ----------------------------------------------------------

# -- the reviews of the whole range -------------------------------------------------------------

def test_only_the_sleep_is_not_the_choices_own_time(monkeypatch):
  """Neon 2: reading an answer in wait() was taken for sleep, so a slow one was in no limit and no log."""
  w = driving(monkeypatch)
  real = w.t.sock.receive

  def slow(non_blocking):
    dat = real(non_blocking)
    w.now += .0003 if dat is not None else 0.
    return dat
  w.t.sock = SimpleNamespace(receive=slow)
  w.go(ms=42.)
  assert w.naps and w.t.waited == pytest.approx(.0003, abs=1e-6) and w.t.asleep == pytest.approx(.004, abs=S.WAIT_STEP_S + 1e-6)


def test_the_refusal_goes_away_last(monkeypatch, test_on):
  """Neon 3: it was gone before the choice was built, and when nothing more could be written the mark was green."""
  monkeypatch.setattr(J, "READY", J.REFUSED.with_name("ready"))
  Params().put("CarParams", LIGHTNING.copy().to_bytes(), block=True)
  J.beat(J.RUNS)
  J.tell_refused("from the drive before")
  at, real, write = [], S.ModeldSwitch, J._write
  monkeypatch.setattr(S, "ModeldSwitch", lambda: at.append(J.refused()) or real())
  assert tap.FrameTap().switch is not None
  assert at == [None] and J.refused() == "" and J.ui_mark(Params()) == "runs"
  J.tell_refused("from the drive before")

  def full(path, text):
    if path != J.READY:
      raise OSError(28, "No space left on device")
    write(path, text)
  monkeypatch.setattr(J, "_write", full)
  t = tap.FrameTap()
  assert t.switch is None and t.early is None and t.sock is not None
  assert J.refused() is None and J.ui_mark(Params()) == "dropped"


@pytest.mark.parametrize("why", ["gave up", "dead"])
def test_a_refusal_that_cannot_be_written_is_not_green_either(monkeypatch, why):
  """In the middle of the drive: the file still said that it may drive."""
  Params().put("CarParams", LIGHTNING.copy().to_bytes(), block=True)
  monkeypatch.setattr(J, "READY", J.REFUSED.with_name("ready"))
  w = driving(monkeypatch)
  J.beat(J.RUNS)
  J.tell_drives(False)
  assert J.refused() == "" and J.ui_mark(Params()) == "runs"

  def full(path, text):
    raise OSError(28, "No space left on device")
  monkeypatch.setattr(J, "_write", full)
  if why == "dead":
    w.cs = {}
  else:
    w.t.choice.gave_up, w.t.choice.gave_up_at = S.GAVE_UP, w.t.choice.frame
  w.go(3)
  assert w.t.dead and J.refused() is None and J.ui_mark(Params()) == "dropped"


def test_only_values_of_one_frame_are_compared_on_the_way_back(monkeypatch):
  """Neon 4: the answer to the frame before against the small model of now. In a curve that begins, the two were never near."""
  w = Waiting(monkeypatch)
  for n in range(S.GOOD_FRAMES + 20):
    w.curvature = .001 * (-1) ** n   # 0.8 m/s2 between two frames, and both models say the same
    w.go(ms=42., bigCurvature=w.curvature, path=[w.curvature * 20.] * S.PATH_POINTS)
    assert w.t.choice.reason in ("", S.COMING_BACK) or n == 0, (n, w.t.choice.reason)
    assert w.t.choice.big or w.t.choice.good in (n, n + 1)
  assert w.t.choice.big and not w.t.choice.changes


def test_the_path_in_the_log_is_of_one_frame_too(monkeypatch):
  w = Waiting(monkeypatch).go(3, ms=42.)
  w.go(ms=48., path=[.1] * S.PATH_POINTS)
  assert math.isnan(w.t.choice.path), "it is not here yet"
  w.go(ms=42.)
  assert w.t.choice.path == pytest.approx(2.)
  w = Waiting(monkeypatch).go(1, ms=42.)   # no good answer yet: nobody waits for the next one
  w.rate = .1   # the small model of now, against the answer to the frame before
  assert w.go(ms=42.).t.choice.path == 0.
  assert w.go(ms=42.).t.choice.path == pytest.approx(2.), "now it waited: the answer to this frame"


def test_the_path_in_the_log_belongs_to_the_rail_in_the_log(monkeypatch):
  monkeypatch.setattr(S, "LOG_EVERY", 1)
  w = Waiting(monkeypatch).go(3, ms=36.).go(ms=36., path=[.06] * S.PATH_POINTS)
  assert w.got[-1].held == "lateral" and w.got[-1].pathLatAccel == pytest.approx(1.2)
  w.go(ms=42.)
  assert w.got[-1].held == "lateral" and w.got[-1].pathLatAccel == pytest.approx(1.2), "no answer is new, both are as before"
  w.go(ms=36.)
  assert w.got[-1].held == "" and w.got[-1].pathLatAccel == 0.
  w.go(dropReason="link lost: x")
  assert w.got[-1].held == "" and math.isnan(w.got[-1].pathLatAccel), "nothing was compared"


def test_the_path_of_a_held_answer_is_compared_with_the_small_model_of_now(monkeypatch):
  w = driving(monkeypatch)
  w.rate = .03   # 0.6 m/s2
  w.go(ms=None)
  assert not w.t.choice.big and w.t.choice.reason == S.TOO_FAR and w.t.choice.path == pytest.approx(.6)


@pytest.mark.parametrize("big", [dict(bigAcceleration=.5), dict(bigAcceleration=-1.8), dict(bigCurvature=.002)])
def test_a_healthy_link_is_never_late_while_it_is_blocked(monkeypatch, big):
  """Carbon 2: an answer 42 ms after the camera that touches a rail counted as none, and after 0.55 s the sign came."""
  w = driving(monkeypatch)
  w.go(10, ms=42.)
  w.cs.valid = {"carState": False}
  for _ in range(200):
    w.go(ms=42., **big)
    assert w.t.choice.reason == S.LANE_CHANGE and not w.t.choice.gap and not w.t.choice.missing
  assert J.lost() is None and w.t.choice.changes == 0
  w.go(S.LOST_FRAMES + 5, ms=None)
  assert w.t.choice.reason == S.LATE and J.lost() is not None, "the link died in it"


@pytest.mark.parametrize("big", [dict(bigAcceleration=-1.8), dict(bigCurvature=.002)])
def test_a_rail_on_the_way_back_is_a_rail_and_not_a_late_answer(monkeypatch, big):
  w = Waiting(monkeypatch).go(5, ms=42.)
  w.go(2, ms=42., **big)
  for _ in range(S.FAR_FRAMES + 5):
    w.go(ms=42., **big)
    assert w.t.choice.reason == S.TOO_FAR and not w.t.choice.gap and not w.t.choice.good and not w.t.choice.missing
  assert w.t.choice.far > S.FAR_FRAMES
  w.go(ms=20., **big)
  far = w.t.choice.far
  w.go(ms=42., **big)   # nothing new at this frame, and that is no "inside"
  assert not w.t.choice.new and w.t.choice.reason == S.TOO_FAR and w.t.choice.far == far + 1
  w.go(ms=42., history=5)
  w.go(ms=42., history=5)
  assert w.t.choice.reason == "its history is not full" and not w.t.choice.gap


@pytest.mark.parametrize("cut", ["", " ", " x"])
def test_a_refusal_without_its_line_end_is_none(cut):
  """Neon 5: a file that was cut off said that the big model may drive."""
  J.tell_refused("")
  assert J.refused() == ""
  J.REFUSED.write_text(J.REFUSED.read_text().rstrip("\n") + cut)
  assert J.refused() is None


@pytest.mark.parametrize("text", ["", "\n", "gave up", "x y\nz", "12", "-1 5\n", "1.5 2\nx", "\u0661\nx"])
def test_a_refusal_in_another_format_is_none(text):
  """Neon 5 A: it raised, and the mark showed the last colour or an error."""
  J.REFUSED.write_text(text)
  assert J.refused() is None


ENDS = {"slow": S.TOO_SLOW, "early": S.NO_EARLY, "wait": S.NO_WAIT, "frames": S.NO_FRAMES, "error": "gave up: the choice failed (TypeError)",
        "report": "gave up: the report failed (ZeroDivisionError)"}


@pytest.mark.parametrize("phase", range(4))
@pytest.mark.parametrize("why", ENDS)
def test_the_last_message_says_why(monkeypatch, why, phase):
  """Neon 8, Carbon 3: it ended without one, or with one from before."""
  w = Waiting(monkeypatch).go(8 + phase)
  if why == "slow":
    real = w.t.new_frame
    monkeypatch.setattr(w.t, "new_frame", lambda frame_id: setattr(w, "now", w.now + .003) or real(frame_id))
    w.go(S.CHOOSE_MAX)
  elif why == "early":
    w.tap.early.dead = True
  elif why == "wait":
    w.t.waits = False
  elif why == "frames":
    w.tap.sock = None
  elif why == "error":
    monkeypatch.setattr(S, "path_difference", lambda *a: None + 1)
  else:
    monkeypatch.setattr(w.t.loss, "step", lambda *a: 1 / 0)
  w.go()
  last, n = w.got[-1], len(w.got)
  assert w.t.dead and last.reason == ENDS[why] and last.frameId == w.frame and not last.big
  assert last.waits is (why != "wait") and last.earlyStopped is (why == "early")
  assert why != "slow" or last.waitMs == pytest.approx(3., abs=.1) and last.switchMs == pytest.approx(3., abs=.1)
  w.go(9)
  assert len(w.got) == n, "and it is the last one"


def test_an_answer_that_nobody_can_use_has_no_age(monkeypatch):
  w = Waiting(monkeypatch).go(8).go(4, dropReason="not finite")
  assert w.got[-1].answerAge == -1000
  assert w.go(4).got[-1].answerAge == 0


def test_the_message_for_a_lost_link_has_no_path(monkeypatch, tmp_path):
  """Neon 9: a ping that failed sent the last good one again."""
  from jetlink.transport.base import LinkError
  monkeypatch.setattr(J, "READY", tmp_path / "ready")
  client, sent = Client(), []
  def ping(timeout):
    raise LinkError("gone")
  client.ping = ping
  bus = Bus([message(1), None])
  monkeypatch.setattr(bus, "send", lambda service, msg: sent.append(msg.as_reader()))
  with pytest.raises(LinkError):
    shadowd.serve(shadowd.Shadow(client, SPEC, J.adapter().model_face()), bus, bus)
  good, lost = (m.customReserved7 for m in sent if m.which() == S.ANSWERS)
  assert len(good.path) and not good.answer.dropReason and not len(lost.path) and "link lost" in lost.answer.dropReason


def test_the_numbers_of_the_rails():
  """Changing one is a decision of its own."""
  assert (S.RAIL_LAT_SLOW, S.SLOW_V, S.FAST_V) == (1., 9., 11.2)
  assert (S.RAIL_LAT, S.RAIL_SPEED, S.RAIL_GAS, S.RAIL_BRAKE, S.SMALL_BRAKES, S.FAR_FRAMES * DT_MDL, S.ACCEL_MIN) == (.5, 5., .3, 1.5, -1., 1., -3.5)
  assert S.RETRY_FRAMES > S.GIVE_UP_FRAMES and (S.TURN_LAT, S.TURN_CURVATURE) == (1., .01)
  assert (S.WAIT_UNTIL_S, S.WAIT_LATE_S, S.WAIT_LATE_MAX) == (.046, .047, 5)


@pytest.mark.parametrize("v, big, small, out, held", [
  (20., (.0, .2, False), (.0, .1, False), (.0, .2, False), ""),
  (20., (.002, .1, False), (.0, .1, False), (.002, .1, False), "lateral"),
  (20., (-.002, .1, False), (.0, .1, False), (-.002, .1, False), "lateral"),
  (0., (.041, .1, False), (.0, .1, False), (.041, .1, False), "lateral"),            # a stop is no free play for the wheel
  (0., (.039, .1, False), (.0, .1, False), (.039, .1, False), ""),
  (9., (.0122, .1, False), (.0, .1, False), (.0122, .1, False), ""),                # 1.0 m/s2 to 20 mph
  (9., (.0125, .1, False), (.0, .1, False), (.0125, .1, False), "lateral"),
  (10.1, (.0073, .1, False), (.0, .1, False), (.0073, .1, False), ""),              # 0.75 in the middle of the ramp
  (10.1, (.0074, .1, False), (.0, .1, False), (.0074, .1, False), "lateral"),
  (11.2, (.0039, .1, False), (.0, .1, False), (.0039, .1, False), ""),              # 0.5 from 25 mph on
  (11.2, (.0041, .1, False), (.0, .1, False), (.0041, .1, False), "lateral"),
  (20., (.0, .9, False), (.0, .1, False), (.0, .4, False), "acceleration"),
  (20., (.0, -1.3, False), (.0, .1, False), (.0, -1.3, False), ""),                 # harder braking is allowed ...
  (20., (.0, -3., True), (.0, .1, False), (.0, -1.4, False), "acceleration"),       # ... to 1.5 more, and only the small one stops the car at speed
  (2., (.0, .0, True), (.0, .0, False), (.0, .0, True), ""),
  (2.01, (.0, .0, True), (.0, .0, False), (.0, .0, False), ""),
  (2.01, (.0, .0, False), (.0, .0, True), (.0, .0, True), ""),
  (4.99, (.0, .2, False), (.0, -.05, False), (.0, -.05, False), ""),                # slow: it never brakes less than the small one
  (4.99, (.0, .2, False), (.0, .0, False), (.0, .2, False), ""),
  (5., (.0, .2, False), (.0, -.05, False), (.0, .2, False), ""),
  (20., (.0, -9., False), (.0, -2.5, False), (.0, -3.5, False), "acceleration"),    # ... and never under openpilot's limit
  (20., (.0, -9., False), (.0, -4., False), (.0, -4., False), "acceleration"),      # the small model's own value is not made softer
  (20., (.0, -3.8, False), (.0, -4., False), (.0, -4., False), ""),                 # ... and between the two is on no rail
  (20., (.0, -.85, False), (.0, -1.1, False), (.0, -1.1, False), ""),               # the small one brakes: the harder of the two
  (20., (.0, -1.2, False), (.0, -1.1, False), (.0, -1.2, False), ""),
  (20., (.0, -.75, False), (.0, -1., False), (.0, -.75, False), ""),
  (20., (.0, .3, False), (.0, .1, True), (.0, .1, True), ""),                       # it stops: stop, and no more gas
  (20., (.002, .9, False), (.0, .1, False), (.002, .4, False), "lateral and acceleration"),
  (20., (.002, -3., False), (.0, .1, False), (.002, -1.4, False), "lateral and acceleration")])
def test_each_rail(v, big, small, out, held):
  got, by = S.rails(big, small, v)
  assert got[:2] == pytest.approx(out[:2]) and got[2] is out[2] and by == held


def test_the_published_values_never_leave_the_rails():
  """Random models, speeds and faults, with the fade: every frame of the big model."""
  rng = np.random.default_rng(2)
  r = Road().to_big()
  r.c.count = lambda: None
  used = 0
  for _ in range(20000):
    if r.c.big:
      r.big = (float(r.small[0] + rng.normal(0, .15) / max(r.v, 5)**2), float(np.clip(r.big[1] + rng.normal(0, .4), -6, 2.9)), bool(rng.random() < .1))
      r.c.far = 0
    r.v = float(np.clip(r.v + rng.normal(0, .3), 0, 35))
    r.small = (float(np.clip(r.small[0] * max(r.v, 5)**2 + rng.normal(0, .1), -3, 3) / max(r.v, 5)**2), float(np.clip(r.small[1] + rng.normal(0, .2), -4, 2)),
               bool(rng.random() < .1))
    if not r.c.big:
      r.big = r.small
    fading = r.c.fading
    r.go(age=None if rng.random() < .005 else 0)
    used += r.c.big
    if r.c.big:
      (lat, accel, stop), small = r.c.out, r.small
      assert abs(lat - small[0]) * max(r.v, 5)**2 <= S.side_limit(r.v) + 1e-9
      assert accel <= small[1] + S.RAIL_GAS + 1e-9 and (accel <= small[1] or small[1] >= S.SMALL_BRAKES and not small[2])
      assert small[2] if r.v > S.STOP_SPEED and stop else stop or not small[2]
      # the fade never holds braking back, but it may brake on for a moment: then the last value was in its own rails
      assert accel >= min(small[1], max(small[1] - S.RAIL_BRAKE, S.ACCEL_MIN)) - 1e-9 or fading or r.c.fading
  assert used > 10000


@pytest.mark.parametrize("v", [5., 15., 31.])
@pytest.mark.parametrize("small, big", [(2.5, 2.99), (2.5, 2.01), (-2.5, -2.99), (.2, -.29)])
def test_a_loss_in_a_curve_with_the_car_limits_on_top(v, small, big):
  """controlsd's clip_curvature at 100 Hz, after the link dies in the middle of a curve. m/s2."""
  from openpilot.selfdrive.controls.lib.drive_helpers import MAX_LATERAL_JERK, clip_curvature
  r = Road(v=v, big=(big / v**2, 0., False), small=(small / v**2, 0., False)).to_big()
  wheel, lat = r.small[0], []
  for i in range(100):
    r.c.far = 0
    if i == 40:
      r.lose()
    else:
      r.go(age=0 if i < 40 else None)
    for _ in range(5):
      wheel, _ = clip_curvature(v, wheel, r.c.out[0], 0.)
      lat.append(wheel * v**2)
  assert lat[199] == pytest.approx(big, abs=.01) and lat[-1] == pytest.approx(small, abs=.01)
  assert lat[200 + round(100 * S.FADE_S) + 5] == pytest.approx(small, abs=.01), "after the 0.5 s"
  assert np.abs(np.diff(lat)).max() * 100 <= MAX_LATERAL_JERK + 1e-6
  assert np.abs(np.array(lat) - small).max() <= S.RAIL_LAT + 1e-6


def test_too_far_for_a_second_is_a_loss_that_is_told_at_once():
  r = Told(big=(0., -2., False), small=(0., .1, False))
  r.big = r.small
  r.to_big()
  r.big = (0., -2., False)
  r.go(S.FAR_FRAMES)
  assert r.c.big and r.c.held == "acceleration" and r.told == [] and r.c.out[1] >= -1.4 - 1e-9
  r.go()
  assert not r.c.big and r.c.reason == S.TOO_FAR and r.changed and r.c.changes == 1 and r.told == [r.frame]
  r.go(200)
  assert not r.c.big, "still too far"
  r.big = r.small
  assert not r.go(S.AGREE_FRAMES - 1).c.big and r.go().c.big, "inside for all of the 1 s"
  r.go(3, age=None).go(S.GOOD_FRAMES - 1)
  r.big = (0., -2., False)
  r.go()
  r.big = r.small
  assert not r.go(S.GOOD_FRAMES - 1).c.big and r.go().c.big, "one frame on a rail starts them again"
  r.big = (0., -2., False)
  r.go(S.FAR_FRAMES)
  r.big = r.small
  assert r.go().c.big and r.c.far == 0, "a short time on the rail is only held"
  r.big, r.v = (0., -2., False), S.RAIL_SPEED - .01
  r.go(200)
  assert r.c.big and r.c.held == "acceleration" and r.c.out[1] == pytest.approx(-1.4), "near a stop the rail is enough"
  r.v = S.RAIL_SPEED
  r.loss.told = -math.inf
  assert not r.go(S.FAR_FRAMES + 1).c.big and len(r.told) == 2


def test_never_while_it_is_blocked_and_that_is_no_loss():
  r = Told()
  r.blocked = True
  assert not r.go(200).c.big and r.c.reason == S.LANE_CHANGE
  r.blocked = False
  r.to_big()
  for _ in range(S.GIVE_UP + 2):
    r.blocked = True
    assert not r.go(100).c.big and r.changed is False
    r.blocked = False
    assert not r.go(S.GOOD_FRAMES - 1).c.big and r.go().c.big, "from zero"
  assert r.c.changes == 0 and r.told == [] and not r.c.gave_up
  r.blocked = True
  assert r.go(200).told == [], "10 s of it"
  at = r.go().frame
  assert r.go(50, age=None).told == [at + S.LOST_FRAMES + 2], "a link that dies in it is one; nobody waited for the first answer"


def test_the_result_is_put_into_the_message(monkeypatch):
  got = logged(monkeypatch)
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  out = []
  for i in range(1, 101):
    if i <= 80:
      answer(pm, i, bigCurvature=.0015, bigAcceleration=.2)
    out.append(one(t, i))
  small = (ACTION.desiredCurvature, ACTION.desiredAcceleration, False)
  assert out[:39] == [small] * 39 and out[79] == pytest.approx((.0015, .2, False)) and out[-1] == small
  assert abs(out[39][0] - .001) * 400 <= S.FADE_JERK * DT_MDL + 1e-6, "with the fade"
  assert all(m.drives for m in got) and got[-1].changes == 1
  # who drove, for every frame, from the messages alone
  known = {m.frameId - n: bool(m.drove >> n & 1) for m in got for n in range(min(4, m.frameId))}
  assert [known[i] for i in range(1, 98)] == [40 <= i <= 84 for i in range(1, 98)]
  assert J.lost() is not None


def test_the_source_says_at_each_frame_whose_speed_it_is(monkeypatch):
  """jlball2pnw: with the frame number of modelV2, the confidence of the answer in use, and as the JL mark: a start by the small model is not the big one."""
  said = sources(monkeypatch)
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  frames(t, pm, 60, bigConfidence=.75)
  one(t, 61)   # held: the same answer again
  answer(pm, 62)
  one(t, 62)
  monkeypatch.setattr(t.choice, "step", lambda *a: setattr(t.choice, "reason", S.START))
  one(t, 63)
  assert t.choice.big and [s.frameId for _, s in said] == list(range(1, 64))
  assert [s.big for _, s in said] == [False] * (S.GOOD_FRAMES - 1) + [True] * (62 - S.GOOD_FRAMES + 1) + [False]
  assert [s.confidence for _, s in said if s.big] == pytest.approx([.75] * (61 - S.GOOD_FRAMES + 1) + [math.nan], nan_ok=True)


def test_the_source_message_costs_next_to_nothing():
  """It goes out before modelV2, inside CHOOSE_S."""
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  frames(t, pm, 60, bigConfidence=.75)
  took = []
  for i in range(2000):
    start = time.perf_counter()
    t.tell_source(i, True)
    took.append(time.perf_counter() - start)
  print(f"customReserved6: median {np.median(took) * 1e6:.0f} us, 99 % {np.percentile(took, 99) * 1e6:.0f} us")
  assert np.median(took) < S.CHOOSE_S / 5


class Broken:
  def __init__(self):
    self.tried = 0

  def send(self, dat):
    self.tried += 1
    raise OSError("no more")


SMALL_DRIVES = ACTION.desiredCurvature, ACTION.desiredAcceleration, False


@pytest.mark.parametrize("log_works", [True, False])
def test_what_cannot_say_that_it_drives_does_not_drive(monkeypatch, log_works):
  """The publisher stays broken for the rest of the drive: no frame of modeld may raise."""
  lines = []
  monkeypatch.setattr(S.cloudlog, "exception", lambda line: lines.append(line) if log_works else 1 / 0)
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  frames(t, pm, 60, bigAcceleration=.4)
  assert t.choice.big
  t.source_pub = broken = Broken()
  for i in range(61, 200):
    answer(pm, i, bigAcceleration=.4)
    assert one(t, i) == SMALL_DRIVES and t.dead
  t.bad_frame(200, 20., None)
  assert not J.drives() and broken.tried == 1 and len(lines) == log_works


def test_it_does_not_drive_after_a_send_that_failed_in_a_bad_frame_or_when_dead(monkeypatch):
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  t.source_pub = Broken()
  t.bad_frame(1, 20., None)
  frames(t, pm, 60, 2, bigAcceleration=.4)
  assert t.dead and not J.drives()
  t.source_pub = broken = Broken()
  monkeypatch.setattr(S.cloudlog, "exception", lambda line: 1 / 0)   # and the log too
  assert one(t, 63) == one(t, 64) == SMALL_DRIVES and broken.tried == 1


def test_an_error_of_the_choice_and_each_frame_after_it_say_the_small_model(monkeypatch):
  said = sources(monkeypatch)
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  frames(t, pm, 60, bigAcceleration=.4)
  assert said[-1][1].big
  monkeypatch.setattr(t.choice, "step", lambda *a: 1 / 0)
  assert one(t, 61) == one(t, 62) == SMALL_DRIVES and t.dead
  assert [(s.frameId, s.big) for _, s in said[60:]] == [(61, False), (62, False)]


def test_an_error_before_the_choice_says_the_small_model(monkeypatch):
  said, t = sources(monkeypatch), tap.FrameTap()
  t.switch = S.ModeldSwitch()
  assert t.choose(small_v2(), 7, 20., ACTION, {}, S.FULL_FRAMES) is False   # no carState: KeyError
  assert isinstance(t.switch.failed, KeyError) and [(s.frameId, s.big) for _, s in said] == [(7, False)]


def test_a_bad_frame_says_at_once_that_the_big_model_does_not_drive(monkeypatch):
  said = sources(monkeypatch)
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  frames(t, pm, 60)
  assert said[-1][1].big
  t.bad_frame(61, 20., None)
  assert [(s.frameId, s.big) for _, s in said[60:]] == [(61, False)]


def test_the_confidence_and_the_path_end_come_also_while_the_small_model_drives(monkeypatch):
  """Set Speed Assist needs the first when it misses the message of the take over. The second is for stopnear2pnw."""
  said = sources(monkeypatch)
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  one(t, 1)
  answer(pm, 2, bigConfidence=.25, path_end=7.5)
  one(t, 2)
  assert [(s.big, s.confidence, s.pathEnd) for _, s in said] == [(False, *[pytest.approx(math.nan, nan_ok=True)] * 2), (False, .25, 7.5)]


@pytest.mark.parametrize("where", ["receive", "step", "not finite", "write", "tell"])
def test_any_error_gives_the_small_model_its_message_back(monkeypatch, where):
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  frames(t, pm, 60, bigAcceleration=.4)
  assert t.choice.big and J.drives()
  small = (ACTION.desiredCurvature, ACTION.desiredAcceleration, False)
  if where == "receive":
    t.sock = None
  elif where == "step":
    monkeypatch.setattr(t.choice, "step", lambda *a: 1 / 0)
  elif where == "not finite":
    monkeypatch.setattr(t.choice, "step", lambda *a: setattr(t.choice, "out", (math.nan, 0., False)))
  elif where == "write":
    monkeypatch.setattr(t.choice, "step", lambda *a: setattr(t.choice, "out", (.002, .1, "x")))
  else:
    monkeypatch.setattr(J, "tell_drives", lambda big, but="": 1 / 0)
  answer(pm, 61, bigAcceleration=.4)
  out = [one(t, i) for i in range(61, 66)]
  assert out[1:] == [small] * 4 and (out[0] == small or where == "tell") and t.dead
  assert where == "tell" or not J.drives() and J.lost() is not None


def slow_choice(monkeypatch, t, late):
  """choose() takes 1.2 ms at the frames for which late(frame) is true, else 0.3. Returns the log's lines."""
  lines, real = [], t.choice.step
  monkeypatch.setattr(S, "cloudlog", SimpleNamespace(error=lambda line, exc_info: lines.append(line), warning=lines.append))
  extra = [0.0]
  monkeypatch.setattr(S, "time", SimpleNamespace(monotonic=lambda: extra[0], monotonic_ns=S.time.monotonic_ns))

  def step(a, frame_id, *args):
    extra[0] += .0012 if late(frame_id) else .0003
    return real(a, frame_id, *args)
  monkeypatch.setattr(t.choice, "step", step)
  return lines


def test_the_limit_for_the_wait_of_modelv2():
  import inspect
  assert "CHOOSE_S, CHOOSE_MAX = 0.001, 5 " in inspect.getsource(S) and "MINUTE = 1200 " in inspect.getsource(S)
  assert S.MARK_EVERY * DT_MDL == 1. and J.DRIVES_S == 1.5, "an old mark lives half a second longer than the pause between two"


def test_a_comma_that_is_too_slow_never_lets_the_big_model_drive(monkeypatch):
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  lines = slow_choice(monkeypatch, t, lambda n: True)
  out = []
  for i in range(1, 80):
    answer(pm, i)
    out.append(one(t, i))
  assert t.dead and t.frames == S.CHOOSE_MAX + 1 and not t.drove and not J.drives()
  assert set(out) == {out[0]} and out[0][0] == pytest.approx(ACTION.desiredCurvature)
  assert len(lines) == 1 and "6 over 1 ms before modelV2" in lines[0]
  assert J.lost() is None and J.refused() == S.TOO_SLOW, "it never drove: the mark and the Status line say why"


@pytest.mark.parametrize("late, ends", [(lambda n: n > 100 and n % 10 == 0, True), (lambda n: 100 < n <= 105, False), (lambda n: n % 241 == 0, False)])
def test_a_slow_choice_ends_the_driving_and_rare_ones_do_not(monkeypatch, late, ends):
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  slow_choice(monkeypatch, t, late)
  frames(t, pm, 1500)
  assert t.dead is ends and bool(J.drives()) is not ends
  assert not ends or J.lost() is not None, "it drove: the driver is told"


def test_too_slow_after_a_give_up_is_final(monkeypatch):
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  t.choice.gave_up = S.GAVE_UP
  slow_choice(monkeypatch, t, lambda n: True)
  frames(t, pm, 10)
  assert t.dead


@pytest.mark.parametrize("drove", [False, True])
def test_the_end_is_a_loss_only_when_it_drove(monkeypatch, drove):
  """jltoggle2pnw: a truck with ADB, a USB panda, a phone or nothing in the port has nothing to lose. The mark and the Status line say why."""
  monkeypatch.setattr(J, "no_computer", lambda: pytest.fail("modeld may not load Jetlink"))
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  frames(t, pm, 60 if drove else 5)
  assert t.choice.big is drove
  monkeypatch.setattr(t.choice, "step", lambda *a: 1 / 0)
  frames(t, pm, 5)
  assert t.dead and (J.lost() is not None) is drove and J.refused() == "the choice failed (ZeroDivisionError)"


def test_a_slow_choice_fades_out_before_it_ends(monkeypatch):
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  frames(t, pm, 60, bigCurvature=.002)
  assert t.choice.big
  t.choice.gave_up = S.TOO_SLOW
  curvatures = []
  for i in range(61, 90):
    answer(pm, i, bigCurvature=.002)
    curvatures.append(one(t, i)[0])
  assert t.dead and curvatures[-1] == pytest.approx(.001)
  assert np.abs(np.diff(curvatures)).max() * 400 <= S.FADE_JERK * DT_MDL + 1e-6


def test_a_slow_choice_lets_go_of_the_brake_before_it_ends():
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  frames(t, pm, 70, bigAcceleration=-.5)
  assert t.choice.big and t.choice.out[1] == -.5
  t.choice.gave_up = S.TOO_SLOW
  out = []
  for i in range(71, 90):
    answer(pm, i, bigAcceleration=-.5)
    out.append(one(t, i)[1])
  assert t.dead and np.diff(out).max() <= S.FADE_JERK * DT_MDL + 1e-6 and out[-1] == .5


# -- reviews of the driving mode, 2026-12-25 -------------------------------------------------------

@pytest.mark.parametrize("sm, blinks", [(Car(), False), (Car(leftBlinker=True), False), (Car(rightBlinker=True), False), (Car(alive=False), True),
                                        (Car(valid=False), True)])
def test_a_turn_signal_does_not_take_it_off_and_an_unknown_car_state_does(monkeypatch, sm, blinks):
  Params().put_bool("DisableJetlink", False)
  monkeypatch.setattr(J, "link_is_up", lambda: False)
  t, pm, m = tap.FrameTap(), messaging.PubMaster([S.ANSWERS]), small_v2()
  def go(sm, n, at):
    for i in range(at, at + n):
      answer(pm, i)
      t.choose(m, i, 20., ACTION, sm, 100)
      t.send(None, None, i, 20., ACTION)
  go(Car(), 60, 1)
  assert t.switch.choice.big
  go(sm, 1, 61)
  assert t.switch.choice.big is not blinks and (not blinks or t.switch.choice.reason == S.LANE_CHANGE)
  go(sm, 100, 62)
  go(Car(), S.GOOD_FRAMES - 1, 162)
  assert t.switch.choice.big is not blinks
  go(Car(), 1, 162 + S.GOOD_FRAMES - 1)
  assert t.switch.choice.big and t.switch.choice.changes == 0 and J.lost() is None


@pytest.mark.parametrize("lane", ["preLaneChange", "laneChangeStarting", "laneChangeFinishing"])
def test_it_drives_in_each_state_of_a_lane_change_and_too_far_is_no_loss(lane):
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  frames(t, pm, 60)
  assert t.choice.big
  answer(pm, 61)
  one(t, 61, lane=lane)
  assert t.choice.big and not t.choice.reason
  answer(pm, 62, bigCurvature=.01)
  one(t, 62, lane=lane)
  assert not t.choice.big and t.choice.reason == S.LANE_CHANGE and t.choice.changes == 0 and not J.drives()


def test_the_new_models_own_step_is_not_held_back():
  """What the small model wants now comes in with the fade; more acceleration is limited until it is there."""
  r = Road(big=(.001, -1., False), small=(0., -.5, False)).to_big().go(60)
  assert r.c.out == (.001, -1., False)
  r.small = (.003, 2., False)   # +2.5 m/s2 at the frame of the loss
  r.lose()
  fade = S.FADE_JERK * DT_MDL
  assert r.c.out[1] == pytest.approx(-1. + fade) and r.c.out[0] == pytest.approx(.003 - .9 * S.RAIL_LAT / 400), "to the side from the rail"
  r.go(18, age=None)
  assert r.c.out[1] == pytest.approx(-1. + 19 * fade) and r.c.out[0] == .003 and r.c.fading
  assert r.go(age=None).c.out[1] == 2. and not r.c.fading


def test_the_new_models_own_step_at_the_take_over():
  r = Road(big=(.001, .1, False), small=(0., 0., False)).go(S.GOOD_FRAMES - 1)
  r.big, r.small = (.004, .6, False), (.0035, .5, False)
  r.go()
  assert r.c.big and r.c.held == "" and r.c.out[:2] == pytest.approx((.0035 + .00005, .15)), "from where the small model is now, but not faster up"


@pytest.mark.parametrize("v", [1., 4., 20.])
def test_no_take_over_on_a_rail_at_any_speed(v):
  """C3."""
  r = Road(v=v, big=(0., -3., False), small=(0., 0., False))
  assert not r.go(200).c.big and r.c.reason == (S.TOO_FAR if v > 5 else S.SLOW_FAR)
  r.big = (0., -1.4, False)
  assert not r.go(S.GOOD_FRAMES - 1).c.big and r.go().c.big
  assert r.c.out[1] == pytest.approx(-1.4 * DT_MDL / S.FADE_S), "its extra braking fades in"
  r.small = (0., -1., False)
  assert r.go().c.out[1] <= -1., "the small one's braking comes at once"


def bad_frames(t, n, start):
  for i in range(start, start + n):
    t.bad_frame(i, 20., None)


def test_a_bad_frame_of_the_small_model_ends_the_big_one():
  """C4: this branch of modeld never came to the choice."""
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  frames(t, pm, 60, bigAcceleration=.1)
  assert t.choice.big and J.drives()
  last = t.choice.out
  bad_frames(t, 1, 61)
  assert not t.choice.big and t.choice.reason == S.SMALL_BAD and not J.drives() and t.choice.changes == 1 and J.lost() is None
  bad_frames(t, S.LOST_FRAMES, 62)
  assert J.lost() is not None and t.choice.out == last and not t.dead
  first = None
  for i in range(80, 180):
    answer(pm, i)
    out = one(t, i, good_run=i - 80 + 20)
    first = first or out
    assert t.choice.big == (i - 80 + 20 >= S.FULL_FRAMES + S.GOOD_FRAMES - 1), i
  assert first[1] == pytest.approx(.1 + .04), "it fades from the last output"


def test_a_bad_first_frame_is_no_error():
  t = S.ModeldSwitch()
  bad_frames(t, 20, 1)
  assert not t.dead and J.lost() is None and t.choice.changes == 0
  assert one(t, 21) == pytest.approx((.001, .5, False))


def test_the_log_of_a_bad_frame_has_no_times_of_the_frame_before(monkeypatch, test_on):
  got, t = logged(monkeypatch), tap.FrameTap()
  t.early.done, t.early.ages = 1, (.001, .009, .011)
  t.switch.frames = S.LOG_EVERY
  t.bad_frame(2, 20.)
  assert len(got) == 1 and got[0].handedMs == got[0].warpMs == got[0].submitMs == 0


def test_a_give_up_in_a_bad_frame():
  r = flap(Road())
  r.small = None
  r.go(S.RETRY_FRAMES + 1)
  assert not r.c.big and r.c.reason == S.SMALL_BAD


def test_modeld_with_bad_frames(monkeypatch, tmp_path, gpu, real_clock, no_rails):
  """The whole of modeld.main(): 21 frames are the last output again, the big model is out, and nothing is handed over early."""
  for name, value in dict(HISTORY=20, GOOD_FRAMES=5, MAX_LAT_ACCEL=1e9, MAX_AGE_NS=10**9, HOLDS=20, HOLDS_MAX=1000, PROVING_FRAMES=0,
                          WAIT_UNTIL_S=1., WAIT_LATE_S=1.).items():
    monkeypatch.setattr(S, name, value)
  Params().put_bool("DisableJetlink", False, block=True)
  seen, early_calls = logged(monkeypatch), []
  monkeypatch.setattr(S, "LOG_EVERY", 1)
  real = E.Early.before
  monkeypatch.setattr(E.Early, "before", lambda self, model, inputs, frame_id, v: early_calls.append(frame_id) or real(self, model, inputs, frame_id, v))
  monkeypatch.setattr(gpu.model, "bad", staticmethod(lambda run: run == 120), raising=False)
  with RealPub(monkeypatch, Server(), tmp_path):
    d = Drive(monkeypatch, frames=250, small=gpu.model, pace=.012).run()
  sent = d.of("modelV2")
  assert len(sent) == 250 and [i for i, (_, _, ok) in enumerate(sent, 1) if not ok and i > 1] == list(range(120, 140))
  assert {str(m.action) for _, m, _ in sent[118:139]} == {str(sent[118][1].action)}, "what is sent stays the last output"
  drove = {m.frameId: m.big for m in seen}
  assert sum(drove[i] for i in range(60, 120)) > 30 and not any(drove[i] for i in range(120, 140 + 16)), [(m.frameId, m.reason) for m in seen[:120]]
  assert sum(drove[i] for i in range(200, 251)) > 25, [(m.frameId, m.reason) for m in seen[160:]]
  assert {m.reason for m in seen if 120 <= m.frameId < 140} == {S.SMALL_BAD}
  assert not set(early_calls) & set(range(121, 141)) and {120, 141} <= set(early_calls)
  assert J.lost() is not None


def test_the_turn_signal_in_modeld(monkeypatch, tmp_path, gpu, real_clock, no_rails):
  for name, value in dict(HISTORY=20, GOOD_FRAMES=5, MAX_LAT_ACCEL=1e9, MAX_AGE_NS=10**9, HOLDS=20, HOLDS_MAX=1000, PROVING_FRAMES=0,
                          WAIT_UNTIL_S=1., WAIT_LATE_S=1., LOG_EVERY=1).items():
    monkeypatch.setattr(S, name, value)
  Params().put_bool("DisableJetlink", False, block=True)
  seen = logged(monkeypatch)
  with RealPub(monkeypatch, Server(), tmp_path):
    Drive(monkeypatch, frames=200, small=gpu.model, pace=.012, on_frame=lambda d: setattr(d, "blinker", 120 <= d.frame < 150)).run()
  signal = [m for m in seen if 122 <= m.frameId <= 149]
  assert any(m.big for m in signal) and S.LANE_CHANGE not in {m.reason for m in seen}


def test_too_far_while_it_is_out_is_told_at_once():
  """C5, N8."""
  r = Told(big=(0., 0., False), small=(0., 0., False)).to_big().lose()
  r.big = (0., -2., False)
  r.go(S.LOST_FRAMES - 1)
  assert r.told == [] and r.c.reason == S.TOO_FAR
  assert r.go().told == [r.frame], "Carbon 4: each of them counts like a missing answer"


def test_too_far_with_the_turn_signal_on_is_no_loss():
  for v, big in ((20., (.002, 0., False)), (20., (0., -2., False)), (3., (.05, 0., False))):
    r = Told(v=v).to_big().go(S.PROVING_FRAMES)
    r.signal = True
    assert r.go(200).c.big and not r.c.reason, "the signal alone changes nothing"
    r.big = big
    assert not r.go(200).c.big and r.c.reason == S.LANE_CHANGE and r.told == [] and r.c.changes == 0
    r.big = r.small
    assert not r.go(S.AGREE_FRAMES - 1).c.big and r.go().c.big, "also while it is still on"
    assert not r.go(S.LOST_FRAMES + 5, age=None).c.big and r.c.changes == 1 and r.told, "a dead link is one"


@pytest.mark.parametrize("small, stop, more, stays", [(1., False, .4, True), (0., False, .99, True), (1., False, 1.05, False), (-.05, False, .4, False),
                                                      (-.9, False, .4, False), (-2.5, False, 3.7, False), (0., True, .4, False)])
def test_more_gas_than_the_rail_is_no_loss_while_both_want_to_go(small, stop, more, stays):
  """2026-12-27, 20:25:42 and 20:29:04 PT: +0.37 and +0.40 on an on-ramp took the big model off, once for 103 s."""
  r = Told(small=(0., small, stop), big=(0., small, stop)).to_big()
  r.big = (0., small + more, False)
  r.go(S.FAR_FRAMES)
  assert r.c.big and r.c.held == "acceleration" and r.c.gas_cut and r.c.out[1] <= small + S.RAIL_GAS + 1e-9
  assert r.go().c.big is stays and (stays or r.c.reason == S.TOO_FAR and r.told == [r.frame] and not r.c.gas_cut)
  assert r.go(400).c.big is stays and r.c.changes == (not stays) and r.c.held == "acceleration"


def test_the_small_model_slows_in_the_middle_of_a_merge():
  r = Told(small=(0., 1., False), big=(0., 1., False)).to_big()
  r.big = (0., 1.4, False)
  r.go(400).small = (0., -1.1, False)
  assert r.go().c.big and r.c.out[1] == -1.1, "its braking comes at once"
  assert not r.go(S.FAR_FRAMES).c.big and r.told == [r.frame]


@pytest.mark.parametrize("signal", [False, True])
def test_it_never_takes_over_with_more_gas_than_the_rail(signal):
  r = Told(small=(0., 1., False), big=(0., 1.4, False))
  r.signal = signal
  assert not r.go(200).c.big and r.c.held == "acceleration" and r.c.reason == (S.LANE_CHANGE if signal else S.TOO_FAR)
  r.big = r.small
  assert not r.go(S.GOOD_FRAMES - 1).c.big and r.go().c.big


def test_set_speed_assist_is_told_what_the_small_model_wanted(monkeypatch):
  said, w = sources(monkeypatch), driving(monkeypatch)
  assert said[-1][1].big and math.isnan(said[-1][1].cutSmall)
  w.go(ms=42., bigAcceleration=.4)
  assert said[-1][1].big and said[-1][1].cutSmall == 0.
  w.go(ms=42., bigAcceleration=.25)
  assert math.isnan(said[-1][1].cutSmall)
  w.go(ms=42., bigAcceleration=.4, bigCurvature=.01)
  assert not said[-1][1].big and math.isnan(said[-1][1].cutSmall), "the small one drives"


@pytest.mark.parametrize("broken", ["", "tell_refused", "tell_drives"])
def test_an_error_before_it_ever_drove_is_told_by_the_mark(monkeypatch, broken):
  """C6. And one way to tell it that fails takes no other with it."""
  t = S.ModeldSwitch()
  if broken:
    monkeypatch.setattr(J, broken, lambda *a: 1 / 0)
  t.sock = None
  one(t, 1)
  assert t.dead and J.lost() is None
  assert J.refused() == (None if broken == "tell_refused" else "the choice failed (AttributeError)")


@pytest.mark.parametrize("where", ["queue", "switch"])
def test_a_start_that_fails_is_told_by_the_mark(monkeypatch, where):
  Params().put_bool("DisableJetlink", False, block=True)
  J.tell_refused("from the drive before")
  if where == "queue":
    monkeypatch.setattr(tap, "reserve_queue", lambda *a: 1 / 0)
    with pytest.raises(ZeroDivisionError):
      tap.FrameTap()
  else:
    monkeypatch.setattr(S, "ModeldSwitch", lambda: 1 / 0)
    assert tap.FrameTap().switch is None
  assert J.lost() is None and "did not start" in J.refused()


def test_no_more_frames_is_told_by_the_mark(monkeypatch):
  Params().put_bool("DisableJetlink", False, block=True)
  told = []
  monkeypatch.setattr(J, "tell_lost", lambda: told.append(True))
  t = tap.FrameTap()
  t.sock = None
  for i in range(1, 20):
    t.choose(small_v2(), i, 20., ACTION, Car(), 100)
    t.send(None, None, i, 20., ACTION)
  assert told == [] and J.refused() == S.NO_FRAMES and t.switch.dead


def test_a_give_up_shows_its_reason_until_the_next_try(monkeypatch):
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  t.choice.gave_up = S.GAVE_UP
  frames(t, pm, 1)
  assert J.refused() == S.GAVE_UP
  monkeypatch.setattr(S, "RETRY_FRAMES", 10)
  frames(t, pm, 60, 2)
  assert t.choice.big and J.refused() == ""


def test_no_log_and_no_file_before_modelv2(monkeypatch):
  """C7."""
  pm, t, busy = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch(), [False]
  def never(*a, **kw):
    assert not busy[0], "before modelV2"
  monkeypatch.setattr(S, "cloudlog", SimpleNamespace(warning=never, error=never, exception=never))
  for name in ("tell_lost", "tell_drives", "tell_refused"):
    monkeypatch.setattr(J, name, never)
  monkeypatch.setattr(t, "pub", SimpleNamespace(send=never))
  for i in range(1, 700):
    if i % 60 > 3:
      answer(pm, i)
    if i == 690:
      t.sock = None   # an error too
    busy[0] = True
    t.choose(small_v2(), i, 20., ACTION)
    busy[0] = False
    t.report(i, None)
  assert t.choice.gave_up and t.dead and isinstance(t.failed, AttributeError)


def test_an_error_before_the_choice_writes_nothing_old(monkeypatch):
  """The message of this frame may not get the values of the one before."""
  w = driving(monkeypatch)
  w.curvature, w.cs = .0007, {}
  w.go()
  assert w.sent.action.desiredCurvature == pytest.approx(.0007) and not w.got[-1].drove & 1 and w.got[-1].drove & 2


@pytest.mark.parametrize("where", ["before", "after"])
def test_the_log_says_who_drove_when_the_choice_fails(monkeypatch, where):
  """One bit for each frame, also when the error comes before the choice of that frame."""
  w = Waiting(monkeypatch).go(S.GOOD_FRAMES + 3)
  assert w.t.choice.big and 0 < w.t.drove < 16
  drove = w.t.drove
  if where == "before":
    w.cs = {}
  else:
    monkeypatch.setattr(S, "lateral_room", lambda *a: 1 / 0)
  w.go()
  assert w.t.dead and w.got[-1].drove == drove << 1 and not w.got[-1].big


def test_the_way_back_of_choose_cannot_raise():
  """C7."""
  class Message:
    action = property(lambda self: 1 / 0, lambda self, a: 1 / 0)
    meta = SimpleNamespace(laneChangeState="off")
  Params().put_bool("DisableJetlink", False, block=True)
  t = tap.FrameTap()
  assert t.choose(Message(), 1, 20., ACTION, Car(), 100) is False
  t.send(None, None, 1, 20., ACTION)
  assert t.switch.dead


@pytest.mark.parametrize("every, ends", [(50, True), (70, False)])
def test_slow_frames_count_in_one_minute(monkeypatch, every, ends):
  """C7, N5: twenty in the whole drive ended it."""
  t, clock = S.ModeldSwitch(), [0.0]
  monkeypatch.setattr(S, "time", SimpleNamespace(monotonic=lambda: clock[0], monotonic_ns=S.time.monotonic_ns))
  monkeypatch.setattr(t, "log", lambda frame_id, early: clock.__setitem__(0, clock[0] + (.003 if frame_id % every == 0 else 0)))
  monkeypatch.setattr(S, "LOG_EVERY", 1)
  for i in range(3000):
    one(t, i)
  assert t.dead is ends


def test_the_mark_is_written_once_a_second(monkeypatch):
  pm, t, wrote = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch(), []
  monkeypatch.setattr(J, "tell_drives", lambda big, but="": wrote.append((t.frames, big)))
  frames(t, pm, 101)
  assert wrote == [(0, False), (39, True), (40, True), (60, True), (80, True), (100, True)]
  frames(t, None, 5, 102)
  assert wrote[-1][1] is False and len(wrote) == 7


def test_a_new_modeld_takes_the_old_mark_away():
  J.tell_drives(True)
  assert J.drives()
  S.ModeldSwitch()
  assert not J.drives()


# -- the wait for the answer, and what the log says about the gaps --------------------------------

class Waiting:
  """FrameTap and its ModeldSwitch with a pretend clock. Every frame comes 38 ms after the camera, and its answer `ms` after the camera."""
  def __init__(self, monkeypatch):
    self.now, self.eof, self.frame, self.queue, self.naps, self.lines = 1000., 1000., 1000, [], [], []
    self.curvature, self.rate, self.cs, self.took = 0., 0., Car(), None
    monkeypatch.setattr(S, "time", SimpleNamespace(monotonic=self.clock, monotonic_ns=lambda: int(self.now * 1e9), sleep=self.sleep))
    monkeypatch.setattr(S, "cloudlog", SimpleNamespace(error=lambda line, exc_info=None: self.lines.append(line), warning=self.lines.append))
    self.got = logged(monkeypatch)
    Params().put_bool("DisableJetlink", False, block=True)
    monkeypatch.setattr(J, "link_is_up", lambda: False)
    # camerad's clock is ahead by `boot` seconds
    monkeypatch.setattr(tap, "time", SimpleNamespace(CLOCK_BOOTTIME=7, monotonic=lambda: self.now, monotonic_ns=lambda: round(self.now * 1e9),
                                                     clock_gettime_ns=lambda clock: round(self.now * 1e9) + round(self.boot * 1e9)))
    self.tap = tap.FrameTap()
    self.t = self.tap.switch
    self.t.sock = SimpleNamespace(receive=self.receive)

  def sleep(self, s):
    self.naps.append(s)
    self.now += s + self.over

  over = 0.   # a sleep takes so much longer
  v, boot = 20., 0.
  tick = 0.   # and a look at the clock

  def clock(self):
    self.now += self.tick
    return self.now

  def receive(self, non_blocking):
    assert non_blocking
    return self.queue.pop(0)[1] if self.queue and self.queue[0][0] <= self.now else None

  def go(self, n=1, ms: float | None = 20., early=True, of: float = 0., **kw):
    """of: the picture of the answer is that much older."""
    for _ in range(n):
      self.frame += 1
      self.eof = eof = round(self.eof + .05, 6)
      if ms is not None:
        m = big_answer(self.frame, **{"history": self.frame, "eof_ns": round((eof - of) * 1e9), "bigCurvature": 0., "bigAcceleration": 0.} | kw)
        m.logMonoTime = int((eof + ms * 1e-3) * 1e9)
        self.queue.append((eof + ms * 1e-3, m.to_bytes()))
      self.now, self.naps = max(self.now, eof + .038), []
      m = small_v2()
      m.action.desiredCurvature, m.orientationRate.z = self.curvature, [self.rate] * 33
      self.tap.arrived(round(eof * 1e9) + round(self.boot * 1e9))
      self.tap.early.done = self.frame if early else None
      small = log.ModelDataV2.Action(desiredCurvature=self.curvature, desiredAcceleration=0., shouldStop=False)
      self.took = self.tap.choose(m, self.frame, self.v, small, self.cs, 100)
      self.sent = m
      self.end = (self.now - eof) * 1e3
      self.tap.send(None, None, self.frame, 20., None)
    return self


# -- reviews of round 3 ----------------------------------------------------------------------------

@pytest.mark.parametrize("pause", ["lane change", "low speed"])
def test_a_lane_change_stops_the_clock_of_a_loss_and_does_not_set_it_back(pause):
  """Carbon 4: with a turn signal every 5 s the sign never came."""
  r = Told(small=(0., 0., False)).to_big().lose()
  told_after = 0
  for _ in range(20):
    r.go(38).go(3, age=None)   # never back
    told_after += 41
    if r.told:
      break
    if pause == "lane change":
      r.blocked = True
      r.go(30)
      r.blocked = False
    else:
      r.v, r.big = 3., (.05, 0., False)
      r.go(30)
      r.v, r.big = 20., (0., 0., False)
  assert len(r.told) == 1 and told_after * DT_MDL <= S.OUT_S + 41 * DT_MDL


@pytest.mark.parametrize("pause", ["lane change", "low speed"])
def test_a_long_lane_change_alone_is_no_loss(pause):
  r = Told().to_big()
  if pause == "lane change":
    r.blocked = True
  else:
    r.v, r.big = 3., (.05, 0., False)
  assert r.go(1000).told == [] and not r.c.big


def test_too_far_now_and_then_counts_like_missing_answers():
  """Carbon 4: 0.9 s of it, then inside again, and so on."""
  r = Told(big=(0., 0., False), small=(0., 0., False)).to_big()
  r.big = (.002, 0., False)
  r.go(S.LOST_FRAMES)
  assert r.told == [] and r.c.reason == S.TOO_FAR
  r.big = (0., 0., False)
  r.go(10)
  assert r.told == []
  r.big = (.002, 0., False)
  assert r.go().told == [r.frame]
  assert r.go(200).told == r.told[:1] and len(r.told) == 1, "the 30 s hold"


def test_a_refusal_for_10_s_is_shown_and_logged_once(monkeypatch):
  """Carbon 5: before it ever drove there is no loss, so the mark stayed green for the whole drive."""
  Params().put("CarParams", LIGHTNING.copy().to_bytes(), block=True)
  monkeypatch.setattr(J, "READY", J.REFUSED.with_name("ready"))
  w = Waiting(monkeypatch)
  J.beat(J.RUNS)
  w.go(S.REFUSED_FRAMES, bigCurvature=.01)
  assert J.refused() == "" and not [x for x in w.lines if "10 s" in x]
  w.go(S.MARK_EVERY, bigCurvature=.01)
  assert J.refused() == S.TOO_FAR
  assert J.ui_mark(Params()) == "runs", "the answers are in time, only the paths differ"
  assert [x for x in w.lines if "10 s" in x] == [f"jetlink switch: the big model does not come (back) for over 10 s: {S.TOO_FAR}"]
  w.go(100, dropReason="not finite")
  assert J.refused() == "not finite" and J.ui_mark(Params()) == "dropped"
  w.go(100, bigCurvature=.01)
  assert len([x for x in w.lines if "10 s" in x]) == 2, "each reason once"
  w.go(S.GOOD_FRAMES + 2)
  assert w.t.choice.big and J.refused() == ""
  assert J.lost() is None and not [x for x in w.lines if "tries again" in x]


def test_an_unknown_car_state_is_no_refusal(monkeypatch):
  w = Waiting(monkeypatch)
  w.cs.valid = {"carState": False}
  w.go(3 * S.REFUSED_FRAMES)
  assert w.t.choice.reason == S.LANE_CHANGE and J.refused() == ""


def test_no_answer_at_all_is_no_refusal(monkeypatch):
  """The computer is still starting: the row of Jetlink itself says what it does."""
  w = Waiting(monkeypatch).go(3 * S.REFUSED_FRAMES, ms=None)
  assert w.t.choice.reason == S.NOT_YET and J.refused() == ""


def test_the_reason_stays_while_it_comes_back_and_is_written_once_a_second(monkeypatch):
  wrote = []
  monkeypatch.setattr(J, "tell_refused", wrote.append)
  w = Waiting(monkeypatch).go(S.REFUSED_FRAMES + S.MARK_EVERY, bigCurvature=.01)
  wrote.clear()
  w.go(S.MARK_EVERY + 5)
  assert w.t.choice.reason == S.COMING_BACK and wrote == []
  for _ in range(50):
    w.go(bigCurvature=.01).go(dropReason="not finite")
  assert len(wrote) <= 100 / S.MARK_EVERY + 1


def test_an_old_reason_is_not_told_after_the_pause(monkeypatch):
  monkeypatch.setattr(S, "RETRY_FRAMES", 300)
  w = Waiting(monkeypatch).go(S.REFUSED_FRAMES + S.MARK_EVERY, bigCurvature=.01)
  assert J.refused() == S.TOO_FAR
  w.t.choice.gave_up, w.t.choice.gave_up_at = S.GAVE_UP, w.t.choice.frame
  w.go()
  assert J.refused() == S.GAVE_UP
  w.go(400)
  assert w.t.choice.big and J.refused() == "" and [x for x in w.lines if "tries again" in x]


@pytest.mark.parametrize("hole", ["no small values", "not handed over"])
def test_a_frame_that_nobody_could_answer_in_time_has_no_answer_in_time(hole):
  """Carbon 7: with eof_ns 0 the age is that of the clock itself, under the limit right after a start of the computer."""
  c = S.Choice()
  x = S.Answer(5, 20_000_000, "", 500, 0., 0., False, 0)
  c.asked = 5, 1, 20., (0., 0., False)
  assert c.came(x)
  c.asked = (5, 1, 20., None) if hole == "no small values" else (5, 0, 20., (0., 0., False))
  assert not c.came(x)


@pytest.mark.parametrize("gear, planned", [("park", True), ("drive", False), ("unknown", False)])
def test_the_scripts_own_changes_are_no_losses_in_park(monkeypatch, gear, planned):
  """Carbon 8: a few LATE blocks, and modeld gave up for 10 min. While the truck drives each of them counts as before."""
  w = driving(monkeypatch)
  w.cs["carState"].gearShifter = getattr(car.CarState.GearShifter, gear)
  for _ in range(S.GIVE_UP + 1):
    w.tap.early.off = True
    w.go(100, ms=47., early=False)   # each answer is 1 frame old: a loss after 80
    assert not w.t.choice.big
    w.tap.early.off = False
    w.go(60)
  assert w.t.choice.big is planned and (w.t.choice.gave_up == "") is planned
  assert (w.t.choice.changes == 0) is planned


def test_the_log_says_if_a_wait_was_possible(monkeypatch):
  """Neon 3, Carbon 8: 0 ms is a number when each answer was there already."""
  w = Waiting(monkeypatch).go(8, early=False)
  assert not w.got[-1].waitPossible
  w.go(S.GOOD_FRAMES + 4)
  assert w.got[-1].waitPossible and w.got[-1].answerWaitMs == 0
  w.go(8, early=False)
  assert not w.got[-1].waitPossible


@pytest.mark.parametrize("lat_active", [False, True])
def test_the_big_model_starts_from_the_steered_curvature(early, lat_active):
  """Carbon 5: with turned wheels in Park the small model says the wheel's curvature, and the big one said 0."""
  early.sm["carControl"].latActive = lat_active
  early.frame(1)
  assert early.sent[0].steeredCurvature == pytest.approx(math.nan if lat_active else .02, nan_ok=True)
  early.tap.bad_frame(2, 0.)
  assert math.isnan(early.tap.steered)


@pytest.mark.parametrize("v, want", [(0., .02), (20., None)])
def test_turned_wheels_at_a_standstill_are_no_difference(v, want):
  shadow = shadowd.Shadow(Client(), SPEC, J.adapter().model_face())
  def ask(i, steered):
    m = message(i)
    assert math.isnan(m.customReserved16.steeredCurvature), "a message without it seeds nothing"
    m.customReserved16.vEgo, m.customReserved16.steeredCurvature = v, steered
    return shadow.run(m.customReserved16).customReserved15.bigCurvature
  first = ask(1, .02)
  assert first == pytest.approx(.02) if want else first != pytest.approx(.02)
  assert ask(2, math.nan) == pytest.approx(.02) or v, "openpilot steers: it goes on from its own"
  assert ask(3, .03) == pytest.approx(.03) or v


class Drives:
  """Random drives through choose() and bad_frame(), with a pretend clock, and what must be true at each frame. It knows only what went in and what came
  out, and which model drives."""
  FADE = round(S.FADE_S / DT_MDL)   # good frames in a row after a change or an outage: then the output is the driving model's

  def __init__(self, monkeypatch, seed):
    self.rng, self.now, self.queue = random.Random(seed), 1000., []
    self.seen = dict.fromkeys(("frames", "fades", "ends", "cut", "outages", "held", "twins", "no speed", "turned round", "unfair", "starts", "blocked"), 0)
    monkeypatch.setattr(S, "time", SimpleNamespace(monotonic=lambda: self.now, monotonic_ns=lambda: round(self.now * 1e9), sleep=self.sleep))
    monkeypatch.setattr(S, "tap", SimpleNamespace(reserve_queue=lambda service: None))
    monkeypatch.setattr(S, "messaging", SimpleNamespace(sub_sock=lambda s: self, pub_sock=lambda s: self, log_from_bytes=messaging.log_from_bytes))
    monkeypatch.setattr(S, "cloudlog", SimpleNamespace(error=lambda *a, **kw: None, warning=lambda *a: None))
    for name in ("tell_drives", "tell_refused", "tell_lost"):
      monkeypatch.setattr(J, name, lambda *a: None)
    self.monkeypatch, self.answers = monkeypatch, {}
    self.got: list = []   # answers that modeld has read in this frame

  def sleep(self, s):
    self.now += s + 1e-6   # a real one is never shorter

  def send(self, dat):
    pass

  def receive(self, non_blocking):
    if not (self.queue and self.queue[0][0] <= self.now):
      return None
    dat = self.queue.pop(0)[1]
    self.got.append(messaging.log_from_bytes(dat).customReserved7.answer)
    return dat

  def ask(self, frame, eof, big, raw, delay, fault=""):
    m = log.Event.new_message()
    m.logMonoTime = round((eof + delay) * 1e9)
    a = m.init(S.ANSWERS)
    r = a.answer
    r.frameId, r.history, r.timestampEof, r.bigCurvature, r.bigAcceleration, r.bigShouldStop = frame, 500, round(eof * 1e9), big[0], big[1], big[2]
    r.bigAccelerationRaw = raw
    a.path = big[3:]
    if fault == "history":
      r.history = 5
    elif fault == "not finite":
      r.bigCurvature = math.nan
    elif fault == "out of limits":
      r.bigAcceleration = -20.
    elif fault == "link lost":
      r.dropReason = "link lost: x"
    elif fault == "clock":
      m.logMonoTime = r.timestampEof - 1
    self.queue.append((eof + delay, m.to_bytes()))
    self.queue.sort(key=lambda x: x[0])

  def drive(self, frames=240):
    rng, seen = self.rng, self.seen
    quick = rng.random() < .8   # it comes back so soon that a fade turns round
    for name, value in dict(GOOD_FRAMES=(good := rng.choice((2, 4, 8)) if quick else 40), AGREE_FRAMES=good // 2,
                            GIVE_UP=1000 if quick else 5, PROVING_FRAMES=rng.choice((0, 20)),
                            HOLDS_MAX=1000 if quick else 80).items():
      self.monkeypatch.setattr(S, name, value)
    twin = rng.random() < .3   # both models' points are their curvature x speed, at one speed: then the output's are too
    self.queue.clear()
    t, frame, good_run = S.ModeldSwitch(), 100, 100
    stands = not twin and rng.random() < .3   # at first, with a big model that says "stop" and does not brake
    v, lat, apart = 0. if stands else rng.uniform(5 if twin else 0, 35), [0.] * 11, [0.] * 11
    speed_up, ramp, small_a, big_a = 0., 0., .4 if stands else 0., -.1 if stands else 0.
    outage = gap = blink = blocked = 0
    last = start = small = None
    fair, smalls, faulty = 0, {}, {}   # frames since anything that was wrong and not only late; the small model by frame
    known, was_unknown = 0, False   # frames since one without a speed
    was, count, gone = False, 0, []   # gone: the big model's values that were good since the last change, any of them may be held
    for n in range(frames):
      previous, frame, self.now = frame, frame + 1, self.now + .05
      stands &= n < 160
      eof = self.now - .038
      if rng.random() < .004:
        frame = rng.randint(1, 90)   # camerad starts again
      if not twin and not stands:
        speed_up = rng.uniform(-6, 4) if rng.random() < .03 else speed_up
        v = min(max(v + speed_up * .05, 0.), 35.)
      kv = max(v, 5.)
      # m/s2 to the side: the small model's 11 values, and how far the big model's are from them
      x = rng.random()
      ramp = rng.uniform(-6, 6) if x < .04 else 0. if x < .08 else ramp
      jump = rng.uniform(-3, 3) if rng.random() < .04 else 0.
      jump = -2 * lat[0] if rng.random() < .01 else jump
      lat = [min(max(a + ramp * .05 + jump, -4.), 4.) for a in lat]
      if rng.random() < .1:
        lat = [lat[0]] * 11 if twin else [lat[0] + rng.uniform(-.3, .3) for _ in lat]
      if rng.random() < .15:
        far = .7 if rng.random() < .1 else .49
        apart = [rng.uniform(-far, far)] * 11 if twin else [rng.uniform(-far, far) for _ in lat]
      if stands:   # near each other: outside of the rails the big model never takes over, and there is no start
        small_a = rng.uniform(.1, .8) if rng.random() < .03 else small_a
        big_a = rng.uniform(-.25, .05) if rng.random() < .03 else big_a
      else:
        small_a = min(max(small_a + (rng.uniform(-3, 3) if rng.random() < .05 else rng.gauss(0, .05)), -3.4), 1.8)
        big_a = small_a + rng.uniform(-1.4, .29) if rng.random() < .3 else big_a
      small = (lat[0] / kv ** 2, small_a, rng.random() < .02, *(a / kv for a in lat[1:]))
      raw = big_a + rng.gauss(0, .05) if rng.random() < .99 else rng.choice((math.nan, -1.))
      big = ((lat[0] + apart[0]) / kv ** 2, big_a, v < .3 and raw < .1, *((a + b) / kv for a, b in zip(lat[1:], apart[1:], strict=True)))
      gap = gap - 1 if gap else rng.randint(1, 12) if rng.random() < .04 else 0
      if not gap:
        self.answers[frame] = big
        self.ask(frame, eof, big, raw, .1 if rng.random() < .02 else rng.uniform(.0465, .08) if rng.random() < .1 else rng.uniform(.03, .045),
                 fault := rng.choice(("history", "not finite", "out of limits", "link lost", "clock")) if rng.random() < .01 else "")
        faulty[frame] = fault
      blink = blink - 1 if blink else rng.randint(1, 30) if rng.random() < .008 else 0
      blocked = blocked - 1 if blocked else rng.randint(1, 20) if rng.random() < .004 else 0
      outage = outage - 1 if outage else rng.randint(1, 25) if rng.random() < .006 else 0
      if outage:
        t.bad_frame(frame, v, None)
        count, good_run, fair = 0, 20, 0
        self.got.clear()
        seen["outages"] += 1
        assert not t.choice.big and not t.dead
        continue
      good_run += 1
      no_speed = rng.random() < .004
      known = 0 if no_speed else known + 1
      z = [*small[3:], *(7.,) * 23]
      action = SimpleNamespace(desiredCurvature=small[0], desiredAcceleration=small[1], shouldStop=small[2])
      m = SimpleNamespace(orientationRate=SimpleNamespace(z=z), action=SimpleNamespace(**vars(action)), meta=SimpleNamespace(laneChangeState="off"))
      t.choose(m, frame, math.nan if no_speed else v, action, blink > 0 and not blocked, good_run, round(eof * 1e9), blocked=blocked > 0)
      seen["blocked"] += blocked > 0
      assert not (blocked and t.choice.big)
      t.report(frame, None)
      smalls[frame], fair = (round(eof * 1e9), small, kv), fair + 1
      for a in self.got:
        ours = smalls.get(a.frameId)
        if a.frameId not in (previous, frame) or ours is None or faulty[a.frameId] or ours[0] == a.timestampEof and \
           any(abs(b - s) > room * 1.01 for b, s, room in self.sides(self.answers[a.frameId], *ours[1:])):
          fair = 0
          seen["unfair"] += 1
      self.got.clear()
      fair = 0 if blocked or good_run < S.FULL_FRAMES else fair
      assert was or not t.choice.big or fair >= t.choice.need - 1, "an answer that is bad or not testable costs all, also a late one"
      assert not t.dead and t.failed is None and z[10:] == [7.] * 23
      out = (m.action.desiredCurvature, m.action.desiredAcceleration, m.action.shouldStop, *z[:10])
      is_big, seen["frames"], seen["starts"] = t.choice.big, seen["frames"] + 1, seen["starts"] + t.choice.starting
      assert not t.choice.starting or is_big and v <= S.STOP_SPEED and not out[2] and out[1] <= small[1] + 1e-6
      seen["turned round"] += is_big != was and 0 < count < self.FADE
      count = 1 if is_big != was or not count else count + 1
      start = last if count == 1 or start is None else start
      if no_speed:
        assert out == small and not is_big
        was_unknown = True
        last, was, start, gone, count = out, is_big, out, [], self.FADE   # nothing is left of the fade
        seen["no speed"] += 1
        continue
      assert not is_big or not was_unknown or known >= t.choice.need, "the answer to a frame without a speed counts for nothing"
      gone = gone[-1:] if count == 1 or count > self.FADE else gone
      start, gone = self.inside(start, small, kv), [self.inside(x, small, kv) for x in gone]   # what is held stays where the rail puts it
      self.check(small, out, kv, is_big, t, last, start, gone, count, twin and v)
      used = self.answers.get(t.answer.frame_id) if t.answer is not None else None
      if used is not None and all(abs(b - s) <= r + 1e-6 for b, s, r in self.sides(used, small, kv)):
        gone.append(used)
      last, was = out, is_big
    self.answers.clear()

  @staticmethod
  def sides(a, b, kv):
    """The 11 values to the side of both, and the rail of each."""
    return [(a[0], b[0], S.side_limit(kv) / kv ** 2)] + [(x, y, S.side_limit(kv) / kv) for x, y in zip(a[3:], b[3:], strict=True)]

  @classmethod
  def inside(cls, held, small, kv):
    if held is None:
      return None
    x = [min(max(h, s - r), s + r) for h, s, r in cls.sides(held, small, kv)]
    return x[0], held[1], held[2], *x[1:]

  def check(self, small, out, kv, is_big, t, last, start, gone, count, twin):
    seen, eps = self.seen, 1e-6
    big = self.answers.get(t.answer.frame_id) if t.answer is not None else None
    if big is not None and not all(abs(b - s) <= r + eps for b, s, r in self.sides(big, small, kv)):
      seen["cut"] += 1
      big = None
    assert not is_big or big is not None, "it drives from outside of the rail"
    ends = [small, *gone, *(x for x in (big, last, start) if x is not None)]
    ends = [self.sides(x, small, kv) for x in ends]
    for i, (o, s, room) in enumerate(self.sides(out, small, kv)):
      assert abs(o - s) <= room + eps, ("outside of the rail", i, (o - s) / room)
      values = [e[i][0] for e in ends]
      assert min(values) - eps <= o <= max(values) + eps, ("beyond all of them", i, o, values)
    source = big if is_big else small
    seen["fades"] += count < self.FADE
    seen["held"] += is_big and not t.choice.new
    # to the small model always 0.5 s. To the big one the old values can be at the other rail, 2 m/s2 away under 20 mph: 0.7 s at 3 m/s3
    if count >= (math.ceil(2 * S.RAIL_LAT_SLOW / S.FADE_JERK / DT_MDL) if is_big else self.FADE):
      seen["ends"] += count in (self.FADE, 14)
      assert is_big or (out[0], *out[3:]) == (small[0], *small[3:]), "exactly: a rest of 1e-16 is a fade that goes on"
      assert all(abs(o - x) <= eps for o, x, _ in self.sides(out, source, kv)), ("the fade is not over", count)
    if twin:
      seen["twins"] += count < self.FADE
      assert all(abs(z - out[0] * twin) <= eps * 10 for z in out[3:]), "one share for all of them"
    assert out[1] <= max(small[1], min(source[1], small[1] + S.RAIL_GAS)) + eps
    assert out[1] <= small[1] + eps or is_big and small[1] >= S.SMALL_BRAKES and not small[2], "its braking comes at once"


@pytest.mark.parametrize("seed", range(8))
def test_random_drives_never_leave_the_rails_nor_the_two_models(monkeypatch, seed):
  """2,000 drives of 12 s in all. The reviews of round 4: the near path went past both models, to the other side, and out of its rail."""
  d = Drives(monkeypatch, seed)
  for _ in range(250):
    d.drive()
  low = {name: n for name, n in d.seen.items() if n <= (20 if name == "no speed" else 200)}
  assert not low, f"seen too seldom: {low} of {d.seen}"


@pytest.mark.parametrize("turn", [2., 6., 12.])
def test_a_loss_is_over_in_half_a_second_also_when_the_small_model_goes_on_turning(turn):
  """Neon 2: it stood at the rail for 1.3 s. turn: m/s3."""
  r = Road(big=(.0012, 0., False), small=(0., 0., False)).to_big().go(60)
  assert r.c.out[0] == .0012
  apart = []
  for i in range(10):
    r.small = (-turn * .05 * (i + 1) / 400, 0., False)
    r.go(drop="link lost: x")
    apart.append((r.c.out[0] - r.small[0]) * 400)
  assert apart[-1] == pytest.approx(0, abs=1e-9) and all(b < a for a, b in zip(apart, apart[1:], strict=False)) and apart[0] <= S.RAIL_LAT


def test_a_speed_that_is_not_a_number_gives_the_small_model(monkeypatch):
  """Neon 3 of round 4, 2 of round 5."""
  w = driving(monkeypatch)
  w.curvature, w.rate = .0005, .01
  w.go(bigCurvature=.0009, path=[.02] * S.PATH_POINTS)
  w.v = math.nan
  w.go(bigCurvature=.0009, path=[.02] * S.PATH_POINTS)
  assert not w.t.choice.big and w.t.choice.reason == S.NO_SPEED and not w.t.dead
  assert w.sent.action.desiredCurvature == pytest.approx(.0005) and rate_of(w.sent) == pytest.approx(.01)
  assert math.isnan(w.got[-1].pathLatAccel) and math.isfinite(w.got[-1].fadedLatAccel) and math.isfinite(w.got[-1].jumpLatAccel)
  w.v = 20.
  w.go(bigCurvature=.0009)
  assert w.sent.action.desiredCurvature == pytest.approx(.0005), "nothing is left of the fade"
  for v in (math.nan, math.inf):
    assert S.lateral_room(v) == 0. and S.path_difference([0.], [0.], v) == math.inf, "no speed, no rail: nothing fits"
  r = Road().go(5)
  for v in (20., math.nan):
    r.v = v
    r.go(age=None)
    assert r.c.came(r.answer._replace(frame_id=r.frame, eof_ns=r.c.asked[1], made_ns=r.c.asked[1] + 42_000_000)) is (v == 20.)


@pytest.mark.parametrize("v, loss", [(4.9, False), (5., True)])
@pytest.mark.parametrize("both, big", [(-.6, -.2), (.6, -1.)])
def test_the_acceleration_rail_at_low_speed_is_no_loss(v, loss, both, big):
  """Carbon 3: at a red light after a lane change both models brake, one 0.4 m/s2 less; or only one brakes."""
  r = Told(v=v, big=(0., both, False), small=(0., both, False)).to_big()
  r.blocked = True
  r.go(20)
  r.blocked, r.big = False, (0., big, False)
  r.go(30)
  assert r.c.held == "acceleration" and r.c.reason == (S.TOO_FAR if loss else S.SLOW_FAR) and bool(r.told) is loss
  assert bool(r.go(400).told) is loss


# -- modeld waits ----------------------------------------------------------------------------------

def test_modeld_waits_for_the_answer_to_this_frame(monkeypatch):
  w = Waiting(monkeypatch).go(S.GOOD_FRAMES - 1)
  assert not w.t.choice.big and not w.naps, "never before it is ready"
  w.go(30, ms=44.)
  assert w.t.choice.big and w.t.choice.new and w.end == pytest.approx(44., abs=S.WAIT_STEP_S * 1e3 + .01)
  assert max(w.naps) <= S.WAIT_STEP_S and w.t.waited == pytest.approx(0, abs=1e-9), "asleep, and it is not the choice's own time"
  w.go(ms=20.)
  assert not w.naps and w.end == pytest.approx(38.)
  w.go(ms=47.)
  assert w.t.choice.big and not w.t.choice.new and w.end == pytest.approx(46., abs=.01), "then the last answer is held"
  w.go(4)
  assert max(m.waitEndMs for m in w.got) == pytest.approx(46., abs=.01) and max(m.answerWaitMs for m in w.got) == pytest.approx(8., abs=.01)
  assert max(m.waitMs for m in w.got) < .01 and w.got[-1].waits


def test_the_wait_ends_when_the_link_is_lost(monkeypatch):
  """The message is about the frame before: nothing comes for this one."""
  w = Waiting(monkeypatch).go(S.GOOD_FRAMES + 30)
  w.go(ms=42., dropReason="link lost: x", frameId=w.frame)
  assert not w.t.choice.big and w.end == pytest.approx(42., abs=S.WAIT_STEP_S * 1e3 + .01)


def test_the_10_s_start_new_after_a_loss():
  r = Road().to_big().go(S.PROVING_FRAMES)
  for _ in range(S.HOLDS_MAX - 2):
    r.go(age=None).go()
  r.lose().go(S.GOOD_FRAMES + S.PROVING_FRAMES)
  assert r.c.big and r.c.changes == 1
  for _ in range(3):
    r.go(age=None).go()
  assert r.c.big


def test_a_frame_that_was_not_handed_over_early_is_a_gap_at_once():
  """No answer to it can come in time, so it is not one that may still come."""
  for eof, gap in ((1, 0), (0, 1)):
    r = Road()   # nobody waited: there is no good answer yet
    r.frame += 1
    now = r.frame * FRAME_NS
    r.c.step(r.answer, r.frame, now, 20., r.small, eof_ns=(now - 40_000_000) * eof)
    assert (r.c.gap, r.c.pending) == (gap, not gap)


def test_each_gap_has_its_own_message(monkeypatch):
  got = logged(monkeypatch)
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  frames(t, pm, 60)
  for i in range(61, 66):
    frames(t, None if i in (61, 63) else pm, 1, i)
  assert [m.frameId for m in got if m.gapFrames and not m.gapOpen and m.frameId > 60] == [62, 64]


@pytest.mark.parametrize("boot", [.02, 10.])
def test_the_clock_of_camerad_is_ahead_when_the_comma_has_slept(monkeypatch, boot):
  """Neon 1: with 20 ms it waited until 66 ms and said 46; with 10 s no answer was ever in time."""
  monkeypatch.setattr(Waiting, "boot", boot)
  w = driving(monkeypatch).go(ms=43.)
  assert w.t.choice.big and w.t.choice.new and w.end == pytest.approx(43., abs=.6)
  w.go(ms=None)
  assert w.end == pytest.approx(46., abs=.1) and w.t.latest_awake * 1e3 == pytest.approx(w.end, abs=.1)
  assert w.tap.eof_ns == pytest.approx(w.eof * 1e9, abs=2)


def test_modeld_waits_only_for_a_frame_that_went_out_early(test_on):
  t, eofs = tap.FrameTap(), []
  t.arrived(10**9)
  t.switch.choose = lambda *args: eofs.append(args[-3])
  t.early.done = 5
  for frame in (5, 6):
    t.choose(None, frame, 20., ACTION, Car(), 100)
  assert eofs == [t.eof_ns, 0] and t.eof_ns == pytest.approx(10**9, abs=5e8)


def test_answers_that_come_just_before_or_just_after_modelv2_are_all_good(monkeypatch):
  """They are waited for on the way back too, from the first good one on."""
  w = Waiting(monkeypatch)
  for n in range(S.GOOD_FRAMES - 1):
    w.go(ms=(35., 44.)[n % 3 > 0])
    assert not w.t.choice.big and not w.t.choice.gap and w.t.choice.good == n + 1, "each one counts"
  w.go(ms=35.)
  assert w.t.choice.big and w.t.choice.changes == 0
  w = Waiting(monkeypatch)
  w.go(200, ms=48.)
  assert not w.t.choice.big and w.t.choice.good == 0, "these are too late"


def test_it_does_not_wait_when_that_is_known_to_be_useless(monkeypatch):
  w = Waiting(monkeypatch).go(S.GOOD_FRAMES + 30)
  w.go(ms=None, early=False)
  assert not w.naps, "not handed over early"
  w.cs.valid = {"carState": False}
  w.go(ms=None)
  assert not w.naps, "blocked"
  w.cs.valid = {"carState": True}
  w.go(ms=None)
  assert not w.naps, "on the way back"
  w.go(S.GOOD_FRAMES + 30).go(dropReason="link lost: x")
  w.go(ms=None)
  assert not w.naps, "no link"
  w = Waiting(monkeypatch).go(S.GOOD_FRAMES + 30)
  w.now += 1.   # modeld is late
  w.go(ms=None)
  assert not w.naps
  t, start = w.t, w.now
  t.wait(w.frame + 9, w.now + 5.)
  assert w.now == start, "the camera's clock is another one"


def test_a_wait_that_ends_too_late_too_often_is_the_last_one(monkeypatch):
  w = Waiting(monkeypatch).go(S.GOOD_FRAMES + 30)
  w.over = .0095
  for n in range(S.WAIT_LATE_MAX):
    w.go(ms=None).go(10)
    assert w.end == pytest.approx(38.) and w.t.waits and w.t.choice.big, n
  w.go(S.MINUTE)
  w.go(ms=None).go(10)
  assert w.t.waits, "over a longer time it may"
  for _ in range(S.WAIT_LATE_MAX):
    w.go(ms=None).go(10)
  w.go(3)
  assert not w.t.waits and w.t.dead and J.refused() == S.NO_WAIT and not w.got[-1].waits, "test_a_wait_that_is_switched_off_is_a_refusal"
  w.go(ms=45.)
  assert not w.naps


def test_every_gap_is_in_the_log_with_its_length_and_reason(monkeypatch):
  w = Waiting(monkeypatch).go(S.GOOD_FRAMES + 30)
  w.got.clear()
  for bad in (dict(ms=None), dict(ms=None, early=False)):
    w.go(3, **bad).go(20)
  w.go(dropReason="link lost: x").go(7, ms=None).go(20)
  ends = [(m.gapFrames, m.gapReason) for m in w.got if m.gapFrames and not m.gapOpen]
  assert ends == [(3, "answer late"), (3, "frame not handed over early"), (8, "link lost: x")]
  assert not w.got[-1].gapFrames and not w.got[-1].gapReason


# -- the early hand-over ------------------------------------------------------------------------

@pytest.fixture
def early(monkeypatch, tmp_path, test_on):
  """A FrameTap with a pretend clock, model and GPU: warp ready at warp_ms, copy and message for free."""
  monkeypatch.setattr(J, "READY", tmp_path / "ready")
  monkeypatch.setattr(E, "OFF", tmp_path / "off")
  J.beat("test")
  w = SimpleNamespace(broken=False, now=100., warp_ms=8., line=[7, 7], sent=[], order=[], logs=[])
  clock = SimpleNamespace(CLOCK_BOOTTIME=7, clock_gettime_ns=lambda clock: int(w.now * 1e9),
                          monotonic=lambda: w.now, monotonic_ns=lambda: int(w.now * 1e9), sleep=lambda s: setattr(w, "now", w.now + s))
  for m in (tap, E):
    monkeypatch.setattr(m, "time", clock)
  log = SimpleNamespace(**dict.fromkeys(("warning", "error", "exception"), w.logs.append))
  for m in (tap, E):
    monkeypatch.setattr(m, "cloudlog", log)

  class Line:
    def __getitem__(self, i):
      if w.broken:
        raise IndexError("no such field")
      if i == 0 and w.now >= w.warp_at:
        w.line[0] = max(w.line[0], w.warp_mark)
      return w.line[i]
  a_device(monkeypatch, Line())
  w.pixels = np.random.default_rng(0).integers(0, 256, FRAME, np.uint8)
  img = Tensor(w.pixels, device="CPU").realize()

  class Model:
    model_device = "GPU"
    input_queues: dict = {}

    def run_warp(self, **kw):
      w.line[1] += w.jump
      w.warp_mark, w.warp_at = w.line[1], w.t0 + w.warp_ms * 1e-3
      return img

    def copy_outputs(self):
      w.order.append(("wait", w.now - w.t0))
      w.now = max(w.now, w.t0 + .035)
      return "outputs"

    def run(self):
      self.input_queues = {"new_img": self.run_warp(a=1)}
      w.now += .002
      w.line[1] += 1
      return self.copy_outputs()
  w.jump, w.model, w.sm = 1, Model(), Car()
  w.tap = t = tap.FrameTap()
  t.sock = SimpleNamespace(send=lambda dat: (w.sent.append(messaging.log_from_bytes(dat).customReserved16), w.order.append(("sent", w.now - w.t0))))
  w.inputs = {"desire_pulse": np.zeros(8, np.float32), "traffic_convention": np.zeros(2), "action_t": np.array([.3, .4], np.float32)}
  monkeypatch.setattr(Buffer, "as_memoryview", as_memoryview_of(w, Buffer.as_memoryview))

  def frame(n):
    w.now = 100. + n * .05
    w.t0 = w.now
    w.order.clear()
    t.arrived(int((w.now - 55.) * 1e9))
    w.now += .001
    t.before(w.model, w.inputs, n, 20., w.sm)
    assert w.model.run() == "outputs"
    t.choose(small_v2(), n, 20., ACTION, w.sm, 100)
    w.order.append(("out", w.now - w.t0))
    w.now += .002
    t.send(w.model, w.inputs, n, 20., ACTION)
    return dict(w.order)
  w.frame = frame
  return w


def as_memoryview_of(w, real):
  def as_memoryview(self, *a, **kw):
    if self.nbytes == np.prod(FRAME):
      w.order.append(("waited for the small model", 0))
    return real(self, *a, **kw)
  return as_memoryview


def test_the_frame_goes_out_while_the_small_model_runs(early):
  at = early.frame(1)
  assert [name for name, _ in early.order] == ["sent", "wait", "out"], "one message, before the wait; no wait for the small model in it"
  assert .008 <= at["sent"] < .0085 and at["out"] == pytest.approx(.035), "the small model is not later"
  assert early.sent[0].frame == early.pixels.tobytes() and early.sent[0].frameId == 1 and early.sent[0].vEgo == 20
  assert math.isnan(early.sent[0].smallCurvature), "not known yet, and not 0"
  assert early.tap.early.ages == pytest.approx((.003, .008, .008), abs=.0005) and early.tap.early.missed == 0
  early.inputs["desire_pulse"][3] = 1
  early.frame(2)
  assert early.sent[1].desire[3] == 1 and early.inputs["desire_pulse"].tolist() == [0, 0, 0, 1, 0, 0, 0, 0], "the small model's inputs are not touched"
  assert [s.frameId for s in early.sent] == [1, 2] and list(early.sent[1].actionT) == pytest.approx([.3, .4])


def test_a_warp_that_is_not_ready_takes_the_late_copy(early):
  early.warp_ms = 24.
  at = early.frame(1)
  assert at["wait"] < E.START_S + 2 * E.POLL_S and at["out"] == pytest.approx(.035), "no longer than the limit"
  assert at["sent"] > at["out"] and early.sent[0].smallAcceleration == .5 and early.tap.early.missed == 1
  early.warp_ms = 8.
  assert early.frame(2)["sent"] < .01 and [s.frameId for s in early.sent] == [1, 2]


def test_the_early_limits_leave_the_small_model_its_time():
  """The small model was ready at 33.3 ms at the earliest; the message took 3.1 ms at most."""
  assert E.START_S + tap.COPY_S + .0031 <= E.END_S <= .033


@pytest.mark.parametrize("where", ["no number", "device", "buffer", "socket"])
def test_an_error_early_ends_only_the_early_hand_over(early, monkeypatch, where):
  if where == "no number":
    early.jump = 0
  elif where == "device":
    early.model.model_device = "nothing"
  elif where == "buffer":
    real = Buffer._host_mv
    monkeypatch.setattr(Buffer, "_host_mv", lambda self: None if self.nbytes == np.prod(FRAME) and not early.tap.early.dead else real(self))
  else:
    ok = early.tap.sock
    early.tap.sock = SimpleNamespace(send=lambda dat: 1 / 0 if not early.tap.early.dead else ok.send(dat))
  for n in range(1, 4):
    assert early.frame(n)["sent"] > .035
  assert early.tap.early.dead and [s.frameId for s in early.sent] == [1, 2, 3] and early.tap.sock is not None
  assert len([line for line in early.logs if "no early hand-over" in line]) == 1


def test_slow_early_copies_end_it(early):
  send = early.tap.sock.send
  early.tap.sock = SimpleNamespace(send=lambda dat: (send(dat), setattr(early, "now", early.now + (.025 if not early.tap.early.dead else 0))))
  for n in range(1, 10):
    early.frame(n)
  assert early.tap.early.dead and early.tap.early.slow == E.SLOW_MAX and len(early.sent) == 9


@pytest.mark.parametrize("why", ["link", "file", "sock"])
def test_no_early_copy_when_nobody_wants_it(early, why):
  if why == "link":
    J.READY.unlink()
  elif why == "file":
    E.OFF.touch()
    os.utime(E.OFF, ns=(100 * 10**9,) * 2)   # the pretend clock's now
  else:
    early.tap.sock = None
  at = early.frame(1)
  assert at["wait"] == pytest.approx(.003) and (at.get("sent", 0) > .035) == (why == "file")
  if why == "file":
    early.now += E.OFF_S + .1   # its script was killed
    assert early.frame(50)["sent"] < .01
    assert [("switched off" in line, "on again" in line) for line in early.logs if "early hand-over" in line] == [(True, False), (False, True)], "never silent"


def test_the_early_way_ends_with_the_test(early):
  """Review 3, finding 1: it went on in front of modelV2, without a log."""
  assert early.frame(1)["sent"] < .01
  early.tap.switch.stop("a test", 1, None, error=False)
  early.frame(2)
  assert early.tap.early.dead and early.model.run_warp.__name__ == "run_warp", "and its wrappers are gone"
  assert early.frame(3)["sent"] > .035 and early.sent[-1].smallAcceleration == .5, "the late copy, as without the test"
  assert len([line for line in early.logs if "no early hand-over" in line]) == 1


def test_a_file_written_between_the_two_reads(early, monkeypatch):
  """Review 3, finding 4: the off file, and the heartbeat."""
  def stat():
    early.now += .001
    return SimpleNamespace(st_mtime_ns=int(early.now * 1e9))
  monkeypatch.setattr(E, "OFF", SimpleNamespace(stat=stat))
  assert E.switched_off()
  monkeypatch.setattr(J, "time", E.time)
  monkeypatch.setattr(J, "os", SimpleNamespace(stat=lambda path: stat()))
  assert J.link_is_up()


def test_copies_that_are_given_up_end_it(early, monkeypatch):
  """Review finding 2: each cost 5 ms before modelV2, and none was counted."""
  monkeypatch.setattr(early.tap, "copy", lambda frame, deadline: early.now >= early.t0 + .035)
  for n in range(1, E.SLOW_MAX + 1):
    assert not early.tap.early.dead
    early.frame(n)
  assert early.tap.early.dead and early.tap.early.missed == E.SLOW_MAX
  assert len([line for line in early.logs if "no early hand-over" in line]) == 1


def test_a_warp_that_is_always_late_ends_it_and_one_that_is_seldom_late_does_not(early):
  for n in range(1, 400):
    early.warp_ms = 24. if n % 3 == 0 else 8.
    early.frame(n)
  assert not early.tap.early.dead and early.tap.early.missed == 133
  early.warp_ms = 24.
  for n in range(400, 400 + E.MISSED_MAX):
    early.frame(n)
  assert early.tap.early.dead


@pytest.mark.parametrize("when", ["at the start", "before the warp", "after the warp"])
def test_a_timeline_that_cannot_be_read_never_comes_out_of_the_model(early, when):
  """Review finding 3."""
  calls, warp = [], early.model.run_warp

  def run_warp(**kw):
    calls.append(1)
    early.broken = when == "after the warp"
    return warp(**kw)
  early.model.run_warp = original = run_warp
  early.broken = when == "at the start"
  if when == "before the warp":
    early.frame(1)
    early.broken = True
  n = len(calls)
  assert early.frame(2)["sent"] > .035 and early.tap.early.dead and len(calls) == n + 1
  assert early.model.run_warp is original, "ours are gone"
  assert early.model.copy_outputs.__func__ is type(early.model).copy_outputs


@pytest.mark.parametrize("name", ["run_warp", "copy_outputs"])
def test_an_error_of_the_model_itself_comes_out_unchanged(early, name):
  early.frame(1)
  calls = []

  class Broken(Exception):
    pass
  originals = list(early.tap.early.originals)

  def bad(*a, **kw):
    calls.append(1)
    raise Broken
  early.tap.early.stop("a new start for the test", error=False)
  setattr(early.model, name, bad)
  early.tap.early.dead, early.tap.early.model = False, None
  with pytest.raises(Broken):
    early.frame(2)
  assert calls == [1] and originals


@pytest.mark.parametrize("service", ["customReserved8", "customReserved7"])
def test_no_memory_for_a_queue_ends_the_test_before_any_socket(monkeypatch, test_on, service):
  """Review finding 1: later it would be a SIGBUS in modeld."""
  real, order, lines = tap.reserve_queue, [], []

  def reserve(name=tap.SERVICE):
    order.append(name)
    if name == service:
      raise OSError(28, "No space left on device")
    real(name)
  monkeypatch.setattr(tap, "reserve_queue", reserve)
  monkeypatch.setattr(tap, "cloudlog", SimpleNamespace(exception=lines.append))
  monkeypatch.setattr(S.messaging, "sub_sock", lambda *a, **kw: order.append("socket"))
  t = tap.FrameTap()
  assert t.sock is not None and t.switch is None and service in order and "socket" not in order and len(lines) == 1


def test_the_memory_is_really_taken():
  path = f"/dev/shm/msgq_{os.environ['OPENPILOT_PREFIX']}/"
  S.ModeldSwitch()
  for service in (S.SERVICE, S.ANSWERS):
    st = os.stat(path + service)
    assert st.st_blocks * 512 >= st.st_size > 100_000, "not sparse"


# -- jetlink_shadowd's answers -------------------------------------------------------------------

def test_jetlink_shadowd_sends_each_answer(monkeypatch, tmp_path):
  monkeypatch.setattr(J, "READY", tmp_path / "ready")
  bus = Bus([message(i) for i in range(1, 41)])
  with pytest.raises(StopIteration):
    shadowd.serve(shadowd.Shadow(Client(), SPEC, J.adapter().model_face()), bus, bus)
  assert [m.frameId for m in bus.sent] == list(range(1, 41))
  assert [m.frameId for m in bus.sent if len(m.bigX)] == list(range(1, 41, 4)) and all(m.bigAcceleration > 0 for m in bus.sent)
  assert J.READY.read_text().startswith(J.GETS_READY)


def test_who_reads_the_source():
  """jlball2pnw: the ball, and plannerd for Set Speed Assist. A new reader in a control process needs its own thought.
  The planner reads pathEnd (stopnear2pnw), only of the same frame: not known or not the same frame = no near stop.
  VTSC (bigcurve3pnw) takes the big model's path only when it drives the same frame."""
  found = subprocess.run(["git", "grep", "-E", r"^[^#]*customReserved6\b", "--", "*.py", "*.cc", "*.h"], cwd=BASEDIR,
                         capture_output=True, text=True, check=True)
  assert {f for line in found.stdout.splitlines() if "/tests/" not in (f := line.split(":")[0])} == {   # process_replay: plannerd's ignore list
    f"openpilot/{f}" for f in ("cereal/services.py", "selfdrive/test/process_replay/process_replay.py",
                               "system/jetlink_pnw/switch.py", "selfdrive/ui/ui_state.py", "selfdrive/ui/onroad/confidence_ball.py",
                               "selfdrive/controls/plannerd.py", "selfdrive/controls/lib/setspeed_shadow_pnw.py",
                               "selfdrive/controls/lib/longitudinal_planner.py", "selfdrive/controls/lib/vtsc_pnw/vtsc_pnw.py")}


def test_only_this_directory_names_the_log_of_the_choice():
  found = subprocess.run(["git", "grep", "-lE", r"customReserved8\b", "--", "*.py", "*.cc", "*.h"], cwd=BASEDIR, capture_output=True, text=True, check=True)
  assert {f for f in found.stdout.split() if not f.startswith("openpilot/system/jetlink_pnw/")} == {"openpilot/cereal/services.py"}


def test_the_time_stamp_is_the_end_of_the_answer(monkeypatch, tmp_path):
  """Review finding 5: it was the start of the round trip."""
  monkeypatch.setattr(J, "READY", tmp_path / "ready")
  ended = []

  class Slow(Client):
    def infer(self, *a, **kw):
      raw = super().infer(*a, **kw)
      time.sleep(.05)
      ended.append(time.monotonic_ns())
      return raw
  msg = shadowd.Shadow(Slow(), SPEC, J.adapter().model_face()).run(message(1).customReserved16)
  assert ended[0] <= msg.logMonoTime <= time.monotonic_ns()


def test_one_read_of_the_clock_after_the_answer(monkeypatch):
  """Review finding 5: the age is the one at the moment of the choice."""
  t, clock, seen = S.ModeldSwitch(), [10**9], []
  monkeypatch.setattr(S, "time", SimpleNamespace(monotonic=S.time.monotonic, monotonic_ns=lambda: clock.append(clock[-1] + 1) or clock[-1]))
  t.sock = SimpleNamespace(receive=lambda non_blocking: clock.append(clock[-1] + 5 * 10**7))
  monkeypatch.setattr(t.choice, "step", lambda a, frame, now_ns, *rest: seen.append(now_ns))
  t.choose(small_v2(), 1, 20., ACTION)
  assert seen == [10**9 + 5 * 10**7 + 1]


class ParkedTruck(dict):
  """The messages for measure_early.py. The first customReserved8 comes after `first` updates."""
  gear, stop_at, first, miss, gone, silent, deaf, wait_ms = "park", None, 0, 0, "", "", False, .4
  late_wait_ms, age, drop, slept, last, changes, drives = .1, 0, "", 4., None, 0, False
  waited = True

  def __init__(self, services):
    super().__init__({s: getattr(messaging.new_message(s), s) for s in services})
    self.alive = self.updated = dict.fromkeys(services, True)
    self.seen = dict.fromkeys(services, False)
    self.logMonoTime = dict.fromkeys(services, 40_000_000)
    self["carState"].gearShifter = self.gear
    self.n, self.offs = 0, []

  def update(self, timeout):
    time.sleep(.001)
    self.n += 1
    self.logMonoTime["customReserved8"] = time.monotonic_ns()
    self.seen = dict.fromkeys(self.seen, True) | {"customReserved8": self.n > self.first}
    if self.gone and sum(not off for off in self.offs) > 3:   # it stops in the first EARLY block
      self.alive = self.alive | {self.gone: False}
      self.updated = self.updated | {self.gone: False}
    if self.silent:
      self.updated = self.updated | {self.silent: False}
    self["modelV2"].frameId += 1
    self.offs.append(E.switched_off())
    r = self["customReserved8"]
    r.waitMs, r.waits = self.late_wait_ms if self.offs[-1] else self.wait_ms, True
    r.answerAge, r.answerWaitMs, r.waitEndMs = -1000 if self.drop else self.age, 0 if self.offs[-1] else self.slept, 42.
    r.drives, r.changes = self.drives, self.changes + self.n // 100
    if self.last is not None and time.monotonic() > self.last[0]:   # modeld gives up at the end of the only EARLY block
      self.last[1](self, r)
    r.waitPossible = not self.offs[-1] and self.waited
    r.handedMs, r.warpMs = (0, 0) if self.offs[-1] and not self.deaf else (11, 9)
    r.earlyMissed += 0 if self.offs[-1] else self.miss
    r.earlyStopped = self.stop_at is not None and sum(not off for off in self.offs) > self.stop_at


@pytest.fixture
def parked(monkeypatch, tmp_path, capsys):
  from openpilot.system.jetlink_pnw import measure_early as measure
  for m in (measure, E):
    monkeypatch.setattr(m, "OFF", tmp_path / "off")
  monkeypatch.setattr(J, "link_is_up", lambda: True)
  monkeypatch.setattr(measure, "SETTLE_S", 0.)
  monkeypatch.setattr(sys, "argv", ["x", "--block", ".05", "--blocks", "4"])
  trucks = []

  def run(**kw):
    truck = type("Truck", (ParkedTruck,), kw)
    monkeypatch.setattr(measure.messaging, "SubMaster", lambda services: trucks.append(truck(services)) or trucks[-1])
    code = measure.main()
    assert not (tmp_path / "off").exists(), "no file is left behind"
    return code, capsys.readouterr().out, trucks[-1]
  return run


@pytest.mark.parametrize("boot", [20_000_000, 10**10])
def test_the_script_knows_that_camerad_has_another_clock(parked, monkeypatch, boot):
  ns = time.monotonic_ns
  monkeypatch.setattr(tap, "time", SimpleNamespace(CLOCK_BOOTTIME=7, monotonic_ns=ns, clock_gettime_ns=lambda clock: ns() + boot))
  update = ParkedTruck.update
  def later(truck, timeout):
    update(truck, timeout)
    truck["modelV2"].timestampEof = boot
  monkeypatch.setattr(ParkedTruck, "update", later)
  line = next(x for x in parked()[1].splitlines() if "modelV2 stamp" in x)
  assert float(line.split("p50")[1].split()[0]) == pytest.approx(40., abs=.5)


def test_the_script_for_the_parked_comma(parked):
  code, out, truck = parked(miss=1)
  late, early = out.split("LATE copy")[1].split("EARLY hand-over:")
  assert code == 0 and "Done" in out and True in truck.offs and False in truck.offs
  assert "early copy and message" in early and "early copy and message" not in late
  assert "early hand-overs missed: 0" in late, "review finding 7: the EARLY blocks were counted here"
  assert int(early.split("hand-overs missed: ")[1].split()[0]) > 10


def test_the_script_takes_a_wait_of_0_ms_as_a_number(parked):
  """Neon 3, Carbon 8: each answer was there already. It said that there is no data."""
  code, out, _ = parked(slept=0.)
  assert code == 0 and "Done" in out


def test_the_script_fails_when_modelv2_waits_too_long(parked, monkeypatch):
  code, out, _ = parked(wait_ms=1.1)
  assert code == 1 and "FAIL: modelV2 waits 1.10 ms" in out and "Done" not in out


def test_the_script_looks_at_the_early_blocks_alone(parked, monkeypatch):
  """Neon 2: half of the messages were from the LATE ones, where modeld never writes, so 99 % could not see it."""
  assert parked(wait_ms=.4, late_wait_ms=1.1)[0] == 0
  import openpilot.system.jetlink_pnw.measure_early as measure
  real = np.percentile
  monkeypatch.setattr(measure.np, "percentile", lambda values, p: real(values, 50) if p == 99 else real(values, p))
  assert parked(wait_ms=1.1)[0] == 1, "as many LATE ones as EARLY ones"


@pytest.mark.parametrize("kw, empty", [(dict(drop="not finite"), "LATE usable answers"), (dict(age=30), "usable answers"),
                                       (dict(slept=0., waited=False), "EARLY wait for the answer")])
def test_the_script_fails_without_answers_that_can_be_used(parked, kw, empty):
  """Carbon 4: every answer was thrown away, and it said 100 % and Done."""
  code, out, _ = parked(**kw)
  assert code == 1 and "FAIL: no data for" in out and empty in out and "Done" not in out
  assert not kw.get("drop") or "same frame 0.0 %, same or the frame before 0.0 %" in out


@pytest.mark.parametrize("reason, code", [(S.TOO_SLOW, 1), (S.NO_WAIT, 1), ("gave up: the choice failed (X)", 1), (S.TOO_FAR, 0), (S.GAVE_UP, 1)])
def test_the_script_sees_the_end_in_the_last_message(parked, monkeypatch, reason, code):
  """Carbon 3: modeld gave up in the last 2 s, alive was still True, and it said Done."""
  monkeypatch.setattr(sys, "argv", ["x", "--block", ".05", "--blocks", "2"])
  got = parked(last=(time.monotonic() + .1 + .001, lambda sm, r: setattr(r, "reason", reason)))
  assert got[0] == code and (f"FAIL: modeld says: {reason}" in got[1]) is bool(code)


def test_the_script_waits_for_a_message_after_the_end(parked, monkeypatch):
  from openpilot.system.jetlink_pnw import measure_early as measure
  monkeypatch.setattr(measure, "LAST_WAIT_S", .05)
  def silent(sm, r):
    sm.updated = sm.updated | {"customReserved8": False}
  code, out, _ = parked(last=(time.monotonic() + .02, silent))
  assert code == 1 and "FAIL: no message from the choice in modeld after the end of the block" in out and "Done" not in out


def test_the_script_says_how_often_the_small_model_came_back(parked):
  assert int(parked(changes=700)[1].split("count as a loss: ")[1].split(".")[0]) < 100, "only those of this run"


def test_the_script_stops_out_of_park(parked):
  code, out, _ = parked(gear="drive")
  assert code == 1 and "not in Park" in out


def test_the_script_waits_for_the_first_message(parked):
  """Review finding 7: carState wakes it 100 times a second, customReserved8 comes 5 times."""
  assert parked(first=150)[0] == 0


def test_the_script_fails_when_the_early_way_ends_in_the_middle(parked):
  code, out, _ = parked(stop_at=3)
  assert code == 1 and "FAIL" in out and "Done" not in out


@pytest.mark.parametrize("service", ["modelV2", "driverStateV2", "customReserved8"])
def test_the_script_fails_when_a_message_stops_or_gives_no_data(parked, service):
  """Review 3, finding 5: it said Done."""
  code, out, _ = parked(gone=service)
  assert code == 1 and f"FAIL: no more {service}" in out and "Done" not in out
  code, out, _ = parked(silent=service)
  assert code == 1 and ("FAIL: no message from the choice" if service == "customReserved8" else "FAIL: no data for LATE") in out and "Done" not in out


def test_the_script_fails_when_the_off_file_does_nothing(parked):
  """Review 4, finding 4: it compared early with early."""
  code, out, _ = parked(deaf=True)
  assert code == 1 and "FAIL: an early hand-over in a LATE block" in out and "Done" not in out


def test_the_script_fails_without_an_early_block(parked, monkeypatch):
  monkeypatch.setattr(sys, "argv", ["x", "--block", ".05", "--blocks", "1"])
  code, out, _ = parked()
  assert code == 1 and "EARLY small" in out


# -- the words -------------------------------------------------------------------------------

def test_the_texts_are_true():
  """Review 3, finding 7."""
  from openpilot.cereal import custom
  from openpilot.selfdrive.ui.layouts.settings.toggles import DESCRIPTIONS
  text = DESCRIPTIONS["DisableJetlink"]
  assert "steers and brakes" in text and "BIG MODEL LOST" in text and "Test" not in text
  last = max(f.proto.ordinal.explicit for f in custom.CustomReserved8.schema.fields.values())
  with open(os.path.join(BASEDIR, "docs/pnw/CAPNP-FORK-ORDINALS.md")) as f:
    assert f"`CustomReserved8` (service `customReserved8`, jlswitch2pnw) = @0 to @{last}:" in f.read()


# -- the start from a standstill ----------------------------------------------------------------

def standing(small=-.08, big=-.13, v=0.):
  """The big model drives, and both say stop."""
  r = Told(v=v, small=(.001, small, True), big=(.0012, big, True)).to_big().go(20)
  assert r.c.out[1:] == (big, True) and r.c.reason == ""
  return r


def wants(r, small, big):
  """The acceleration of each, and "stop"."""
  r.small, r.big = (r.small[0], *small), (r.big[0], *big)
  return r


STOPS = {  # drives/2026-12-26/lightning-impala-first-drive, raw4: the small model and Impala until the driver pressed the gas, 5 rows a second at most
  "09:34:31": (False, [((.02, True), (-.04, True), 12), ((.07, True), (.01, True), 12), ((.06, True), (-.01, True), 70), ((.06, False), (-.05, True), 4),
                       ((.05, True), (-.05, True), 6)]),
  "09:35:41": (True, [((.07, False), (-.09, True), 12), ((.24, False), (-.04, True), 12), ((.31, False), (-.01, True), 12), ((.24, False), (-.03, True), 12)]),
  "09:37:47": (True, [((.01, True), (-.14, True), 4), ((.05, False), (-.13, True), 12), ((.12, False), (-.10, True), 12), ((.13, False), (-.10, True), 8)]),
  "09:38:58": (True, [((-.01, True), (-.12, True), 4), ((.05, False), (-.08, True), 12), ((.16, False), (.06, True), 12), ((.17, False), (.07, True), 6)])}


def up_to(last, wanted):
  """The most that is sent after `last`: FADE_JERK."""
  return pytest.approx(min(wanted, last + S.FADE_JERK * DT_MDL))


@pytest.mark.parametrize("stop", STOPS)
def test_the_four_stops_of_the_first_drive(stop):
  starts, rows = STOPS[stop]
  r, go = standing(), 0
  for small, big, frames in rows:
    wants(r, small, big)
    for _ in range(frames):
      last = r.c.out[1]
      r.go()
      go = 0 if small[1] else go + 1
      started = go >= S.START_FRAMES
      assert starts or not started, "0.2 s of go is a flicker"
      assert r.c.out == ((.0012, up_to(last, small[0]), False) if started else (.0012, *big)) and r.c.reason == (S.START if started else "")
  assert started is starts and r.c.big and not r.c.changes and not r.told and not r.c.falls


@pytest.mark.parametrize("big", [(-.13, True), (.5, False)])
def test_a_red_light_where_the_small_model_never_says_go(big):
  """The big model alone does not start the car either, as before."""
  r = wants(standing(), (-.08, True), big)
  for _ in range(1200):
    assert r.go().c.out[2] and r.c.out[1] <= 0. and not r.c.starting


def test_a_small_model_that_flickers_does_not_start():
  r = standing()
  for _ in range(50):
    wants(r, (.1, False), (-.1, True)).go(S.START_FRAMES - 1)
    assert r.c.out[1:] == (-.1, True)
    wants(r, (.05, True), (-.1, True)).go()
    assert r.c.out[1:] == (-.1, True)


def test_the_small_model_stops_the_start_at_once():
  r = wants(standing(), (.2, False), (-.1, True)).go(S.START_FRAMES + 3)
  assert r.c.out[1:] == (.2, False)
  wants(r, (.05, True), (-.1, True)).go()
  assert r.c.out[1:] == (-.1, True) and r.c.reason == ""
  assert wants(r, (.2, False), (-.1, True)).go(S.START_FRAMES - 1).c.out[2] and not r.go().c.out[2], "and it may start again"


def test_a_big_model_that_brakes_in_the_start_is_obeyed_at_once():
  r = wants(standing(), (.3, False), (-.1, True)).go(S.START_FRAMES + 5)
  r.v = 1.
  wants(r, (.6, False), (-.25, False)).go(10)
  assert r.c.out[1] == .6, "that is its bias"
  wants(r, (.6, False), (-.8, False)).go()
  assert r.c.out[1:] == (-.8, False) and r.c.reason == ""
  r.v = 0.
  assert wants(r, (.6, False), (-.8, True)).go(100).c.out[1:] == (-.8, True), "for as long as it brakes"
  assert wants(r, (.6, False), (-.1, True)).go(S.START_WAIT_FRAMES - 1).c.out[2] and not r.go().c.out[2]
  assert not r.c.changes and not r.told


@pytest.mark.parametrize("v, big", [(.8, (.1, False)), (S.STOP_SPEED + .01, (-.25, False))])
def test_the_end_of_the_start_has_no_step(v, big):
  r = wants(standing(), (.3, False), (-.1, True)).go(S.START_FRAMES)
  r.v = 1.
  wants(r, (.8, False), (.05, False)).go(20)
  assert r.c.out[1] == .8
  r.v = v
  wants(r, (.8, False), big)
  if v < S.STOP_SPEED:
    assert r.go(S.START_GO_FRAMES - 1).c.out[1] == .8 and r.c.starting, "one or two of them are a flicker"
  last, steps = r.c.out[1], 0
  while r.c.reason:
    out = r.go().c.out[1]
    assert big[0] <= out < last and last - out <= S.FADE_JERK * DT_MDL
    last, steps = out, steps + 1
  assert last == pytest.approx(big[0]) and steps == round(S.FADE_S / DT_MDL)


@pytest.mark.parametrize("loss", ["link", "lane change", "too far"])
def test_a_loss_in_the_start_goes_on_with_the_small_model(loss):
  r = wants(standing(), (.4, False), (-.1, True)).go(S.START_FRAMES)
  r.v = 1.
  wants(r, (.4, False), (-.1, False)).go(5)
  assert r.c.out[1] == .4
  if loss == "link":
    r.lose()
  elif loss == "lane change":
    r.blocked = True
  else:
    r.big = (.1, *r.big[1:])
  for _ in range(40):
    r.go(**({"drop": "link lost: x"} if loss == "link" else {}))
    assert not r.c.big and r.c.out[1:] == (pytest.approx(.4), False) and r.c.reason != S.START
  assert r.c.changes == (loss == "link")


def test_a_big_model_that_comes_back_at_a_standstill_starts_too():
  r = wants(Told(v=0.), (.3, False), (.1, True)).go(S.GOOD_FRAMES + S.START_FRAMES - 2)
  assert r.c.big and r.c.out[2] and r.c.reason == ""
  assert not r.go().c.out[2] and r.c.reason == S.START and r.go(5).c.out[1:] == (pytest.approx(.3), False)


def test_the_start_in_the_log_and_the_mark(monkeypatch):
  w = Waiting(monkeypatch)
  w.v = 0.
  monkeypatch.setattr(J, "tell_drives", lambda big, but="": told.append((big, but)))
  told = []
  w.go(S.GOOD_FRAMES + 5, bigShouldStop=True, bigAcceleration=-.1)   # the small one of Waiting never says stop
  assert w.got[-1].big and w.got[-1].reason == S.START and told[-1] == (True, S.START)
  assert not w.sent.action.shouldStop and w.sent.action.desiredAcceleration == 0.


@pytest.mark.parametrize("v, big", [(0., (.2, False)), (1., (-.1, True))])
def test_no_start_when_the_big_model_goes_too_or_the_car_rolls(v, big):
  r = wants(standing(), (.4, False), big)
  r.v = v
  assert r.go(S.START_FRAMES + 5).c.out[1:] == big and r.c.reason == ""


def test_the_small_models_own_braking_is_not_taken_for_the_big_ones():
  r = wants(standing(), (.3, False), (-.1, True)).go(S.START_FRAMES)
  r.v = 1.
  wants(r, (-.05, False), (-.1, False)).go(3)
  wants(r, (-.4, False), (-.1, False)).go(3)   # the rail puts the big one at -0.4 too
  assert r.c.out[1] == -.4
  assert wants(r, (.3, False), (-.1, False)).go(5).c.out[1] == .3


def test_a_start_ends_with_a_loss():
  r = wants(standing(), (.3, False), (-.1, True)).go(S.START_FRAMES).lose()
  r.v = 1.
  wants(r, (.3, False), (.05, False)).go(S.GOOD_FRAMES + 20)
  assert r.c.big and r.c.out[1] == .05 and r.c.reason == ""


class Truck(Told):
  """Both models through modeld's own get_action_from_model(): "stop" only under 0.3 m/s and by the raw value, the acceleration smoothed over 0.3 s.
  The truck does at once what is sent, and with "stop" it brakes with 2 m/s2. held: by something else, the MPC behind a lead."""
  def __init__(self, v=0.):
    super().__init__(v=v)
    self.actions = [log.ModelDataV2.Action(), log.ModelDataV2.Action()]
    self.to_big()
    self.steps = []

  def drive(self, seconds, small, big, held=False, late=False):
    for _ in range(round(seconds / DT_MDL)):
      for i, raw in enumerate((small, big)):
        self.actions[i] = M.get_action_from_model({"action": np.array([[0., raw]])}, self.actions[i], .3, .3, self.v)
      self.raw = big
      self.small, self.big = ((0., a.desiredAcceleration, a.shouldStop) for a in self.actions)
      last, was = self.c.out[1], self.c.start_part
      self.go(late=late)
      if was or self.c.start_part:
        self.steps.append(self.c.out[1] - last)
        assert self.steps[-1] <= S.FADE_JERK * DT_MDL + 1e-9
      if self.c.starting:
        assert self.c.out[1] <= self.small[1] + 1e-9 and not self.c.out[2]
      self.v = 0. if held else max(0., self.v + DT_MDL * (-2. if self.c.out[2] else self.c.out[1]))
    return self

  def until(self, what, *a):
    for n in range(1000):
      if what(self):
        return n * DT_MDL
      self.drive(DT_MDL, *a)
    raise AssertionError(f"never, at {self.v} m/s: {self.c.reason}")


def test_the_light_goes_green_while_the_truck_still_rolls():
  """Reviews r11: it had braked, so it never started again."""
  r = Truck(v=10.)
  r.until(lambda r: r.v < .27, -1., -1.)
  assert r.v > .1 and r.c.big and r.c.go == 0
  assert r.until(lambda r: r.c.starting, .5, -.1) <= .8   # 0.35 s until the big model's smoothed braking is over
  assert r.until(lambda r: r.v > 2., .8, .8) < 5. and not r.c.out[2] and r.c.big and not r.c.changes


def test_a_full_stop_and_go():
  r = Truck(v=10.)
  r.until(lambda r: r.v == 0., -1., -1.)
  r.drive(3., -.1, -.12)
  assert r.c.out[2]
  assert r.until(lambda r: r.c.starting, .3, -.05) == pytest.approx(S.START_FRAMES * DT_MDL)
  assert r.until(lambda r: r.v > .5, .5, -.05) < 3.
  r.drive(3., .8, 1.2)
  assert r.v > 2. and r.c.reason == "" and r.c.out[1] == pytest.approx(1.1, abs=.01), "the big model has it back"


def test_a_brief_stop_with_a_big_model_that_still_brakes_at_the_first_go():
  """Carbon r11, 1 B: one frame of -0.31 at the first "go"."""
  r = Truck(v=5.)
  r.until(lambda r: r.v == 0., -1.2, -1.2)
  r.drive(.3, -.1, -.1)
  assert r.big[1] < S.START_BRAKE
  assert r.until(lambda r: r.c.starting, .4, -.1) <= .6


def test_behind_a_lead_that_leaves():
  """The small model never says "stop" there, the MPC holds the truck."""
  r = Truck(v=10.)
  r.until(lambda r: r.v < .3, -1.5, -1.5)
  r.drive(20., .12, -.15, held=True)
  assert r.v == 0. and r.c.starting, "as without the computer: the planner still has the MPC's stop"
  assert r.until(lambda r: r.v > 1., .5, -.1) < 4.


def test_a_stop_in_the_fade_counts_at_once_and_a_new_start_has_no_jump():
  """Reviews r14: the fade held it back for 5 frames. Carbon and Neon r11: 0.1 to 1.0 of the small model in one frame, +0.9 m/s2."""
  r = Truck()
  r.drive(1., 1., -.1, held=True)
  r.drive(.4, 1., .5, held=True)
  assert not r.c.starting and 0 < r.c.start_part < 1 and not r.c.out[2]
  for _ in range(S.START_FRAMES - 1):
    r.drive(DT_MDL, 1., -.1, held=True)
    assert r.c.out[1:] == r.big[1:] and r.c.out[2] and not r.c.start_part and r.c.reason == ""
  r.drive(DT_MDL, 1., -.1, held=True)
  assert r.c.starting and not r.c.out[2] and r.changed and r.c.jump[2] >= r.c.jump[3] and 0 < r.c.jump[3] <= .15 + 1e-9


@pytest.mark.parametrize("v", [.29, S.STANDSTILL])
def test_no_start_while_the_truck_moves(v):
  """Reviews r11 to r14: each start in a creep had a way to take a new stop of the big model for its bias. Now it stops first."""
  r = wants(standing(), (.9, False), (-.25, False))
  r.v = v
  r.go(200)
  wants(r, (.9, False), (-.25, True)).go(200)
  assert r.c.out[1:] == (-.25, True) and not r.c.go
  r.v = S.STANDSTILL - .01
  assert r.go(S.START_FRAMES - 1).c.out[1:] == (-.25, True)
  r.v = v
  assert r.go().c.out[2] and not r.c.go, "it has to stand for all of them"
  r.v = 0.
  assert r.go(S.START_FRAMES - 1).c.out[2]
  assert r.go().c.out[1:] == (pytest.approx(-.1), False) and r.c.jump[2:] == (pytest.approx(1.15), pytest.approx(.15))


@pytest.mark.parametrize("v", [0., .2])
@pytest.mark.parametrize("after", [0, 1, 2])
@pytest.mark.parametrize("raw", [-1.5, -.35, -.25])
@pytest.mark.parametrize("skipped", [False, True])
def test_what_the_small_model_did_before_the_takeover_does_not_count(v, after, raw, skipped):
  """Neon r14, 2 A and Carbon r14, 3: both said "go" for 2 s, and the first "stop" of the big model at or after its return was a start."""
  r = wants(Told(v=v), (.8, False), (.45, False)).go(S.GOOD_FRAMES - 1 + after)
  assert r.c.big is (after > 0)
  if skipped:
    r.go(age=None if after else 0)
  r.raw, a = raw, .45
  for _ in range(S.START_FRAMES - 1):
    a += .1535 * (raw - a)
    wants(r, (.8, False), (a, True)).go()
    assert r.c.big and r.c.out[2] and not r.c.start_part
  assert r.go().c.starting is (v == 0. and raw > S.START_BRAKE)


def test_the_count_of_go_does_not_live_through_a_loss():
  """Neon r14, 2 B: "go" of the big model from before the loss, and one more at its return, began the count of the start again."""
  r = wants(standing(), (.5, False), (.3, False)).go(20)
  assert r.c.big_go > S.START_GO_FRAMES
  wants(r.lose(), (.5, False), (.08, True)).go(S.GOOD_FRAMES - 1)
  assert not r.c.big and not (r.c.go or r.c.big_go or r.c.start_wait)
  wants(r, (.5, False), (.08, False)).go()
  assert r.c.big and r.c.big_go == 1
  assert not wants(r, (.5, False), (.08, True)).go(S.START_FRAMES - 1).c.starting and r.go().c.starting


def test_no_stop_at_the_limit_of_the_speed():
  r = wants(standing(), (.8, False), (-.1, True)).go(S.START_FRAMES + 6)
  r.v = S.STOP_SPEED   # rails() still lets the big model stop at just this speed
  assert r.go().c.out[1:] == (.8, False)


@pytest.mark.parametrize("seed", range(6))
def test_random_starts(seed):
  """What drive() asserts, and: the truck does not stand for long when only the big model says "stop" and does not brake."""
  rng, r, waits, starts = random.Random(seed), Truck(v=seed / 2), 0, 0
  for _ in range(400):
    small, big = rng.choice((-1.5, -.5, -.1, .05, .15, .5, 1.5)), rng.choice((-2., -.5, -.35, -.25, -.1, .05, .15, 1.2))
    for _ in range(rng.choice((1, 2, 8, 30))):
      was = r.c.starting
      r.drive(DT_MDL, small, big, held=rng.random() < .2)
      starts += r.c.starting and not was
      if not r.c.big:
        waits = 0
        continue
      only_big = r.big[2] and not r.small[2] and r.big[1] > S.START_BRAKE and big > S.START_BRAKE and r.c.asked[2] < S.STANDSTILL
      waits = waits + 1 if only_big and r.c.out[2] else 0
      assert waits < (S.START_WAIT_FRAMES if r.c.start_wait else S.START_FRAMES)
      assert not r.small[2] or r.c.out[2], "never against the small model's stop"
      assert r.big[1] > S.START_BRAKE or r.c.left[1] or r.c.out[1] <= max(r.big[1], r.small[1] - S.RAIL_BRAKE) + 1e-9, "its braking counts at once"
      assert not r.c.starting or was or r.c.asked[2] < S.STANDSTILL
      if big <= S.START_BRAKE:   # reviews r13: also what the smoothing still hides
        assert not r.c.starting and (r.c.left[1] or r.c.out[1] <= max(r.big[1], r.small[1] - S.RAIL_BRAKE) + 1e-9) and r.c.out[2] >= r.big[2]
  assert starts > 10 and r.steps


@pytest.mark.parametrize("go", [3, 4, 7])
@pytest.mark.parametrize("v", [0., .2, .31, S.STOP_SPEED])
@pytest.mark.parametrize("raw", [-1.5, -.35, -.25, .09, math.nan])
def test_no_stop_is_held_back_in_the_fade(go, v, raw):
  """Neon r14, 5 and Carbon r14, 2: in its first two frames a "stop" was a new start at once, and later it waited for 5 frames."""
  r = wants(standing(), (.8, False), (-.1, True)).go(S.START_FRAMES + 6)
  r.v = min(v, .2)
  wants(r, (.8, False), (.2, False)).go(go)
  assert not r.c.starting and 0 < r.c.start_part < 1 and not r.c.go
  r.v, r.raw = v, raw
  for a in (.0, -.1, -.2, -.28):
    wants(r, (.8, False), (a, True)).go()
    assert r.c.out[1:] == (a, True) and not r.c.start_part and r.c.reason == ""


@pytest.mark.parametrize("v", [0., .2, 1.])
@pytest.mark.parametrize("a", [.3, .0])
def test_an_unknown_raw_wish_is_taken_for_braking(v, a):
  """It may be one. The big model's own values are never more than what it wants."""
  r = standing()
  r.raw = math.nan
  assert wants(r, (.8, False), (-.1, True)).go(200).c.out[1:] == (-.1, True) and not r.c.go
  for fade in (False, True):
    r = wants(standing(), (.8, False), (-.1, True)).go(S.START_FRAMES + 6)
    if fade:
      wants(r, (.8, False), (.2, False)).go(3)
    assert r.c.out[1] > .5 and r.c.starting is not fade
    r.v, r.raw = v, math.nan
    wants(r, (.8, False), (a, False)).go()
    assert r.c.out[1:] == (a, False) and not r.c.start_part


def test_a_held_answer_counts_for_nothing():
  """Neon r14, 1: one "stop", held for 4 frames because the link hung, was 5 of them."""
  for _ in range(3):
    r = standing()
    wants(r, (.8, False), (.3, False)).go(S.PROVING_FRAMES)
    r.raw = -.25   # not under the limit: only the count keeps it from a start
    wants(r, (.8, False), (.2, True)).go()
    assert r.c.go == 1
    r.go(S.HOLDS, age=None)
    assert r.c.big and r.c.held_by_age == [1] * S.HOLDS and r.c.go == 1 and not r.c.starting and r.c.out[2]
    assert not r.go(S.START_FRAMES - 1).c.starting and r.go().c.starting, "and it begins again after a missing one"
  r.raw = -1.
  assert wants(r, (.8, False), (-.1, True)).go().c.start_wait == S.START_WAIT_FRAMES
  r.go(S.HOLDS, age=None)
  assert r.c.big and r.c.start_wait == S.START_WAIT_FRAMES
  r = wants(standing(), (.8, False), (.3, False)).go(S.PROVING_FRAMES)
  wants(r, (.8, False), (.05, True)).go(2)
  wants(r, (.8, False), (.12, False)).go()
  r.go(2, age=None)
  assert r.c.big_go == 1


def test_braking_in_an_answer_that_came_late_ends_the_start():
  r = wants(standing(), (.8, False), (-.1, True)).go(S.PROVING_FRAMES)
  r.raw = -1.5
  wants(r, (.8, False), (-.2, True)).go(age=1)
  assert not r.c.new and r.c.out[1:] == (-.2, True) and not r.c.start_part


@pytest.mark.parametrize("v", [0., .2])
@pytest.mark.parametrize("raw", [-1.5, -1., -.7])
def test_braking_when_every_second_frame_is_skipped(v, raw):
  """Neon r14, 4 and Carbon r14, 4: jetlink_shadowd smooths over the answers that it made, so the raw wish could not be calculated back."""
  r = wants(standing(), (.8, False), (.3, False)).go(S.PROVING_FRAMES)
  r.v, r.raw, a = v, raw, .3
  for _ in range(20):
    a += .1535 * (raw - a)
    wants(r, (.8, False), (a, True)).go().go(age=None)
    assert r.c.big and r.c.out[1:] == (pytest.approx(max(a, .8 - S.RAIL_BRAKE)), True) and not r.c.start_part


@pytest.mark.parametrize("v", [0., .2])
@pytest.mark.parametrize("raw", [-.3, -.32, -.35, -.4, -.7])
@pytest.mark.parametrize("before", [-.05, .2, .3])
def test_there_is_no_gap_between_the_two_limits(v, raw, before):
  """Neon r14, 3 and Carbon r14, 1: raw -0.35 was a start for 0.3 to 1 s, until the smoothed value was at -0.3 too."""
  r = Truck()
  for _ in range(60):
    r.v = v
    r.drive(DT_MDL, before, before)
  for _ in range(60):
    r.v = v
    r.drive(DT_MDL, .8, raw)
    assert r.c.big and r.c.out[1:] == r.big[1:] and r.c.out[2] and not r.c.start_part


def test_a_start_in_the_fade_of_the_takeover_fades_like_any_takeover():
  """Neon and Carbon r12: the steering stayed at that of the frame before while both models turned."""
  r = wants(Told(v=0.), (.05, False), (-.1, True)).go(S.GOOD_FRAMES - 1)
  assert not r.c.big and not r.c.fading
  for k in range(1, S.START_FRAMES + 4):
    a, last = .05 + .05 * k, r.c.out[1]
    r.small, r.big = (.002 * k, a, False), (.002 * k + .001, -.1, True)
    r.go()
    assert r.c.big and r.c.starting is (k >= S.START_FRAMES) and r.c.old is None and r.small[0] <= r.c.out[0] <= r.big[0]
    if r.c.starting:
      assert r.c.out[1:] == (up_to(last, a), False)


@pytest.mark.parametrize("raw", [(True,) * 4 + (False,), (True, True, False, False), (True, False)])
def test_a_big_model_that_flickers_at_its_limit_does_not_hold_the_truck(raw):
  """Neon r12, 1: 0.08 and 0.11 in turn. Each "go" began the count again, and StopHold or the next "stop" took the "go" away."""
  r, hold = standing(), StopHold()
  held = []
  for i in range(40):
    wants(r, (.4, False), (.086, raw[i % len(raw)])).go()
    held.append(hold.update(r.c.out[2]))
    assert r.c.starting is (sum(raw[n % len(raw)] for n in range(i + 1)) >= S.START_FRAMES), "at the fifth stop"
  assert not any(held[2 * S.START_FRAMES:]) and r.c.starting and r.c.out[1] == .4


def test_three_go_in_a_row_begin_the_count_again():
  """Then the big model drives off by itself, and a "stop" after it is a new one."""
  r = standing()
  for _ in range(10):
    wants(r, (.4, False), (.086, True)).go(S.START_FRAMES - 1)
    assert r.c.go == S.START_FRAMES - 1 and r.c.out[2]
    assert wants(r, (.4, False), (.086, False)).go(2).c.go == S.START_FRAMES - 1
    assert not r.go().c.go and not r.c.start_part


def test_no_start_and_brake_again_and_again():
  """Neon r12, 2: something that only the big model brakes for."""
  r = wants(standing(), (.5, False), (-.1, True)).go(S.START_FRAMES)
  assert r.c.starting
  for _ in range(3):
    wants(r, (.5, False), (-1., True)).go(60)   # it does not get shorter while it brakes
    wants(r, (.5, False), (-.15, True)).go(S.START_WAIT_FRAMES - 1)
    assert r.c.out[1:] == (-.15, True) and r.c.reason == ""
    assert r.go().c.starting


def test_the_wait_after_a_start_always_ends():
  """Also when the big model goes on to brake for single frames, and without a start before there is none."""
  r = wants(standing(), (.5, False), (-.1, True)).go(S.START_FRAMES)
  frames = 0
  while frames == 0 or not r.c.starting:
    wants(r, (.5, False), (-.28 if frames % 6 else -.32, True)).go()
    frames += 1
  assert frames <= 1.5 * S.START_WAIT_FRAMES
  r = wants(standing(), (.5, False), (-1., True)).go(60)
  assert not wants(r, (.5, False), (-.1, True)).go(S.START_FRAMES - 1).c.starting and r.go().c.starting


def test_a_loss_ends_the_wait():
  r = wants(standing(), (.5, False), (-.1, True)).go(S.START_FRAMES)
  wants(r, (.5, False), (-1., True)).go()
  assert r.c.start_wait == S.START_WAIT_FRAMES
  assert not r.lose().c.start_wait


def test_the_raw_wish_comes_with_the_answer():
  pm, t = messaging.PubMaster([S.ANSWERS]), S.ModeldSwitch()
  answer(pm, 1, bigAccelerationRaw=-.7)
  one(t, 1)
  assert t.answer.raw == pytest.approx(-.7) and t.answer.acceleration == pytest.approx(.2)
  assert math.isnan(messaging.new_message("customReserved15").customReserved15.bigAccelerationRaw), "one that does not say it"


def creeping(big, small=.8):
  """The big model drives and says "go" at 0.2 m/s."""
  r = Truck(v=.2)
  for _ in range(60):
    r.v = .2
    r.drive(DT_MDL, small, big)
  r.v = .2
  assert r.c.big and r.c.out[1:] == (pytest.approx(big, abs=.01), False) and not r.c.go and r.c.reason == ""
  return r


@pytest.mark.parametrize("raw", [-1.5, -.6, -.35, -.25])
def test_a_new_stop_while_it_creeps_is_no_start(raw):
  """Neon r13, A: the truck accelerated for 0.1 to 0.3 s, and then the brake came."""
  r = creeping(.3)
  for _ in range(20):
    last = r.c.out[1]
    r.drive(DT_MDL, .8, raw)
    assert r.c.out[1] < last and r.c.out[2] and not r.c.starting, "at once"
    if r.v == 0.:
      break
  assert r.v == 0.
  r.drive(1., .8, raw)
  assert r.c.starting is (raw > S.START_BRAKE), "-0.25 is what it wants at rest too"


def test_one_frame_under_its_limit_while_it_creeps_is_no_start():
  """Neon r13, B: 0.12 and one frame of 0.09, and the truck got up to 0.6."""
  r = creeping(.12)
  for i in range(60):
    r.v = .2
    r.drive(DT_MDL, .8, .12 if i % (S.START_GO_FRAMES + 1) else .09)
    assert r.c.out[1] < .13 and not r.c.start_part


@pytest.mark.parametrize("raw", [-1.5, -.6, -.35])
@pytest.mark.parametrize("v", [.1, 1.])
def test_braking_in_the_fade_of_a_start_is_not_taken_for_its_bias(raw, v):
  r = Truck()
  r.drive(1., .8, -.1, held=True)
  r.drive(.4, .8, .5, held=True)
  assert not r.c.starting and 0 < r.c.start_part < 1 and r.big[1] > 0
  r.v = v
  r.drive(DT_MDL, .8, raw)
  assert r.c.out[1] == r.big[1] > S.START_BRAKE and r.c.out[2] is (v < .3) and not r.c.start_part


def test_after_a_stop_in_the_fade_it_starts_again_from_a_standstill():
  r = Truck()
  r.drive(1., .8, -.1, held=True)
  r.drive(.4, .8, .5)
  assert 0 < r.c.start_part < 1 and r.v > S.STANDSTILL
  r.drive(DT_MDL, .8, .05)
  assert r.c.out[1:] == r.big[1:] and r.c.out[2]
  assert r.until(lambda r: r.v == 0., .8, .05) <= .3
  assert r.until(lambda r: r.c.starting, .8, .05) == pytest.approx(S.START_FRAMES * DT_MDL)


def test_the_source_is_the_small_model_for_all_of_a_start(monkeypatch):
  """jlball2pnw with the start: Set Speed Assist and the ball take the confidence of the model whose acceleration goes out, also after a "stop" in
  the fade, and in the wait after a start that the big model's braking has ended. customReserved8 says the same."""
  said, w = sources(monkeypatch), Waiting(monkeypatch)
  w.v, checked = 0., []
  w.go(S.GOOD_FRAMES + 20, bigAcceleration=-.1, bigConfidence=.75)   # the fade of the takeover is over

  def go(n, a, stop, big):
    for _ in range(n):
      logs = len(w.got)
      w.go(bigAcceleration=a, bigShouldStop=stop, bigConfidence=.75)
      s, c = said[-1][1], w.t.choice
      assert (s.frameId, s.big) == (w.frame, big) and c.big and (c.reason == S.START) is not big
      assert s.confidence == .75, "also while the small model drives"
      assert not big or w.sent.action.desiredAcceleration == pytest.approx(a), "then it is the big model's own"
      for row in w.got[logs:]:
        checked.append(row.big and not row.reason)
        assert row.frameId == w.frame and checked[-1] is big
  go(S.START_FRAMES - 1, -.1, True, True)
  go(3, -.1, True, False)
  go(7, .15, False, False)   # the fade
  go(S.START_FRAMES - 1, .1, True, True)
  go(1, .1, True, False)
  assert w.t.choice.starting
  go(3, -.5, True, True)
  go(S.START_WAIT_FRAMES - 1, -.1, True, True)
  assert w.sent.action.shouldStop and w.t.choice.start_wait == 1
  go(1, -.1, True, False)
  go(S.START_GO_FRAMES - 1 + round(S.FADE_S / DT_MDL) - 1, .15, False, False)
  go(5, .15, False, True)
  assert {True, False} <= set(checked)


@pytest.mark.parametrize("hold", [False, True])
@pytest.mark.parametrize("small", [.5, 1.5])
@pytest.mark.parametrize("raws", [(.09, .11), (.08, .12), (.08, .13), (.08, .08, .12, .12), (.09, .09, .12, .12), (.08, .08, .13, .13), (.08,) * 4 + (.11,)])
def test_a_wish_that_flickers_across_the_limit_starts_once(raws, small, hold):
  """Neon and Carbon r15, 1: one "go" ended the start, and the "stop" after it stopped the truck, twice a second for ever. hold: with the planner's StopHold.
  Over 0.3 m/s a mean wish of 0.105 is the big model's own again, so 2 m/s takes up to 16 s."""
  r, planner, starts, stops = Truck(), StopHold(), 0, 0
  for i in range(450):
    v, was = r.v, r.c.starting
    r.drive(DT_MDL, small, raws[i % len(raws)])
    starts += r.c.starting and not was
    stop = planner.update(r.c.out[2])
    stops += starts and r.c.out[2]
    if hold:
      r.v = max(0., v + DT_MDL * (-2. if stop else r.c.out[1]))
    if r.v > S.STOP_SPEED:
      break
  assert starts == 1 and not stops and r.v > S.STOP_SPEED


@pytest.mark.parametrize("every", [3, 4, 5])
@pytest.mark.parametrize("raws", [(-.1,), (.08, .12)])
def test_late_answers_do_not_hold_the_truck(every, raws):
  """Neon r15, 2: each held frame began the count again. On the truck 20 to 36 % were late."""
  r = Truck()
  for i in range(400):
    r.drive(DT_MDL, .5, raws[i % len(raws)], late=i % every == 0, held=i < 60)
    assert r.c.big
    assert i < 20 or r.c.starting or r.v > S.STOP_SPEED or r.c.start_part
    if r.v > S.STOP_SPEED:
      break
  assert r.v > S.STOP_SPEED


def test_a_lost_answer_begins_the_count_again():
  r = Truck()
  for i in range(100):
    r.go(age=None) if i % S.START_FRAMES == 0 else r.drive(DT_MDL, .5, -.1)
    assert r.c.big and not r.c.starting and r.c.go < S.START_FRAMES


@pytest.mark.parametrize("v, before, late, then", [(.2, -.05, -1.5, -.28), (0., -.05, -1.5, -.28), (1., .05, -.8, -.25), (0., .05, math.nan, -.1)])
def test_a_late_brake_ends_the_start(v, before, late, then):
  """Neon r15, 3 and Carbon r15, 2 A: it came together with the next answer, and only that one was looked at."""
  r = Truck()
  r.drive(2., .8, before, held=True)
  assert r.c.starting
  r.v = v
  if math.isnan(late):
    r.raw = late
    r.go(late=True)
  else:
    r.drive(DT_MDL, .8, late, late=True)
  assert r.c.starting and r.c.out[1:] == (pytest.approx(.8, abs=.01), False), "it is not here yet"
  r.v = v
  r.drive(DT_MDL, .8, then)
  assert r.big[1] > S.START_BRAKE and r.c.out[1:] == r.big[1:] and not r.c.start_part and r.c.start_wait == S.START_WAIT_FRAMES - 1


@pytest.mark.parametrize("v, small_stops", [(0., True), (.2, False)])
def test_a_late_answer_is_not_one_of_the_count(v, small_stops):
  """Neon 2 and Carbon 1 of r16: the answer to a frame in which the small model said "stop", or the truck rolled, counted with the next one."""
  r = standing()
  r.v = v
  wants(r, (.06, small_stops), (-.05, True)).go(late=True)
  r.v = 0.
  assert wants(r, (.06, False), (-.05, True)).go(S.START_FRAMES - 1).c.go == S.START_FRAMES - 1 and r.c.out[2]
  assert r.go().c.starting


def test_a_stop_that_is_held_ends_the_fade():
  """Neon r16, 1: the speed goes over the limit and back under it, without a new answer."""
  r = wants(standing(), (.8, False), (-.1, True)).go(S.START_FRAMES + 20)
  r.v = S.STOP_SPEED - .01
  assert wants(r, (.8, False), (-.25, True)).go().c.starting
  r.v = S.STOP_SPEED + .01
  assert r.go(age=None).c.start_part == .9 and not r.c.starting and not r.c.out[2]
  r.v = S.STOP_SPEED - .01
  assert r.go(age=None).c.out[1:] == (-.25, True) and r.c.big and not r.c.start_part


def test_a_late_stop_ends_the_fade():
  """Carbon r15, 2 B: the next answer was from over 0.3 m/s, where the model never says "stop"."""
  r = Truck()
  r.drive(1., .8, -.1, held=True)
  r.drive(.35, .8, .5, held=True)
  assert not r.c.starting and .5 < r.c.start_part < 1
  r.v = .28
  r.drive(DT_MDL, .8, -.2, late=True)
  assert r.c.start_part
  r.v = .31
  r.drive(DT_MDL, .8, -.25)
  assert not r.big[2] and r.c.out[1:] == r.big[1:] and not r.c.start_part and not r.c.start_wait


def test_a_late_brake_begins_the_count_again():
  r = Truck()
  r.drive((S.START_FRAMES - 1) * DT_MDL, .8, -.1)
  assert r.c.go == S.START_FRAMES - 1
  r.drive(DT_MDL, .8, -.5, late=True)
  r.drive((S.START_FRAMES - 1) * DT_MDL, .8, -.1)
  assert r.c.go == S.START_FRAMES - 1 and not r.c.starting and r.drive(DT_MDL, .8, -.1).c.starting


@pytest.mark.parametrize("raw, lines", [(math.nan, 1), (.1, 0)])
def test_a_big_model_without_the_raw_wish_is_logged_once(monkeypatch, raw, lines):
  """Neon r15, 4 and Carbon r15, 3."""
  w = Waiting(monkeypatch).go(S.GOOD_FRAMES + 100, bigAccelerationRaw=raw)
  assert w.t.choice.big and w.lines.count(f"jetlink switch: {S.NO_RAW}") == lines
