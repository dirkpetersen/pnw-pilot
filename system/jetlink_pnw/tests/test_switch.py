"""jlswitch2pnw: the choice between the two models, its fades, its practice faults, and the early hand-over. Dry run: modelV2 never changes."""
import gc
import math
import os
import subprocess
import sys
import time
from types import SimpleNamespace

import numpy as np
import pytest
import tinygrad.device

from cereal import car, messaging
from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld import modeld as M
from openpilot.system.jetlink_pnw import adapter as J, early as E, shadowd, switch as S, tap
from openpilot.system.jetlink_pnw.tests.loopback import FRAME, SMALL, SPEC, Drive, Server, ShadowProcess, Small, plan
from openpilot.system.jetlink_pnw.tests.test_modeld import LIGHTNING, STOCK_SERVICES, blink, published
from openpilot.system.jetlink_pnw.tests.test_shadowd import Bus, Client, message
from tinygrad.device import Buffer
from tinygrad.tensor import Tensor

FRAME_NS = 50_000_000


@pytest.fixture(autouse=True)
def lost_file(tmp_path, monkeypatch):
  monkeypatch.setattr(J, "LOST", tmp_path / "lost")


class Road:
  """Choice at 20 Hz. Each frame's answer is for the frame `age` before it, or none. rows = (out, source)."""
  def __init__(self, v=20.0, big=(0.0, 0.0, False), small=(0.0, 0.0, False)):
    self.c, self.v, self.big, self.small = S.Choice(), v, big, small
    self.frame, self.history, self.answer, self.rows, self.said = 1000, 500, None, [], []

  def go(self, n=1, age=1, every=1, **bad):
    """`every`: 2 = an answer only for every second frame."""
    for _ in range(n):
      self.frame += 1
      now = self.frame * FRAME_NS
      if age is not None and self.frame % every == 0:
        self.history += 1
        a = S.Answer(self.frame - age, now - 20_000_000, "", self.history, "", *self.big)
        self.answer = a._replace(**bad)
      self.changed = self.c.step(self.answer, self.frame, now, self.v, self.small)
      self.rows.append((self.c.out, self.big if self.c.big else self.small))
      self.said.append((self.c.big, self.c.reason))
    return self

  def to_big(self):
    self.go(S.GOOD_FRAMES)
    assert self.c.big
    return self


def history_of(r):
  """(big, reason) of every frame."""
  return r.said


# -- the choice ----------------------------------------------------------------------------

@pytest.mark.parametrize("age", [0, 1])
def test_the_big_model_comes_after_two_good_seconds_and_goes_at_once(age):
  r = Road(big=(.001, .5, True)).go(S.GOOD_FRAMES - 1, age=age)
  assert not r.c.big and r.c.reason == S.COMING_BACK and S.GOOD_FRAMES * DT_MDL == 2.0
  assert r.go(age=age).c.big and r.c.reason == "" and r.changed
  if age == 0:   # the answer for the frame before may be used
    assert r.go(age=None).c.big and not r.c.new and r.c.reused == 1
  assert not r.go(age=None).c.big and r.c.reason == "no answer in time" and r.changed, "the first frame without an answer"
  assert r.c.out[2] is False and r.c.since_good_ms == (50 if age else 100), "the whole time without an answer"


@pytest.mark.parametrize("age", [0, 1])
def test_a_link_that_loses_every_second_frame_never_drives(age):
  """Review finding 4: one answer counted for two frames."""
  assert not any(big for big, _ in history_of(Road().go(4000, age=age, every=2)))
  r = Road().go(S.GOOD_FRAMES, age=0)
  assert r.c.big
  r.go(200, age=0, every=2)
  assert not r.c.big and r.c.changes == 1, "and one that drives is out"


def test_a_late_answer_now_and_then_is_no_reason_to_change():
  """Early hand-over with an answer that sometimes comes just after modelV2."""
  r = Road().to_big()
  for _ in range(200):
    r.go(5, age=0).go(age=None)
    assert r.c.big
  assert r.c.reused == 200 and r.c.changes == 0


def test_no_answer_at_all_after_the_big_model_drove():
  """Review finding 6."""
  r = Road().to_big()
  r.answer = None
  assert not r.go(age=None).c.big and r.c.reason == "no answer yet" and r.c.changes == 1


@pytest.mark.parametrize("fault, frames", [("held back 0.1 s", 2), ("held back 0.5 s", 10), ("held back 3 s", 60)])
def test_practice_ends_when_its_time_is_over(fault, frames):
  """Review finding 6: the link dies during a practice fault."""
  r = Road().to_big().go(practice=fault).go(frames + 2, age=None)
  assert not r.c.big and r.c.practice and r.c.changes == 0
  r.go(8, age=None)
  assert not r.c.practice and r.c.changes == 1, "still nothing: real"
  assert r.go(200, age=None).c.changes == 1, "and counted once"


def test_a_practice_mark_on_a_bad_answer_does_not_cover_a_dead_link():
  r = Road().to_big().go(practice="not finite", curvature=math.nan)
  assert not r.c.big and r.c.practice and r.c.changes == 0
  assert r.go(10, age=None).c.changes == 1

BAD = {"no answer in time": dict(made_ns=0), "not finite": dict(curvature=math.nan), "not finite ": dict(acceleration=math.inf),
       "out of limits": dict(curvature=S.MAX_LAT_ACCEL / 400 * 1.01), "out of limits ": dict(acceleration=S.MAX_ACCEL + .01),
       "out of limits  ": dict(acceleration=S.MIN_ACCEL - .01), "its history is not full": dict(history=S.HISTORY - 1),
       "link lost: x": dict(drop="link lost: x")}


@pytest.mark.parametrize("reason", BAD)
def test_each_bad_answer_is_refused_on_its_own_frame(reason):
  r = Road().to_big().go(**BAD[reason])
  assert not r.c.big and r.c.reason == reason.strip() and r.changed and r.c.missing
  assert np.isfinite(r.c.out).all()
  assert not r.go(S.GOOD_FRAMES - 1).c.big and r.go().c.big, "and it needs all of the good frames again"


def test_the_limits_do_not_refuse_real_driving():
  r = Road(v=20., big=(5.5 / 400, -9.0, True)).to_big()
  assert r.c.big
  r = Road(v=2., big=(.19, 2., False)).to_big()
  assert r.c.big
  assert not Road(v=1., big=(.21, 0., False)).go(100).c.big, "no car turns like this"
  assert not Road(v=math.nan).go(100).c.big


def test_the_same_answer_is_not_used_for_a_third_frame():
  """A frozen computer: finding 3 of the refused version."""
  r = Road().go(S.GOOD_FRAMES, age=0)
  assert r.c.big and r.go(age=None).c.big, "the frame before it is allowed"
  assert not r.go(age=None).c.big


def test_frame_numbers_from_the_future_and_a_camera_that_starts_again():
  r = Road().to_big()
  r.frame = 3   # camerad again; the last answer is for frame 1039
  assert not r.go(age=None).c.big and r.c.reason == "no answer in time"
  r.history = 0   # jetlink_shadowd starts the history over
  assert not r.go(S.HISTORY - 1).c.big and r.c.reason == "its history is not full"
  assert not r.go(S.GOOD_FRAMES - 1).c.big and r.go().c.big
  # the same number again, but the answer is from before the restart
  r.frame -= 1
  old = r.answer._replace(made_ns=(r.frame + 1) * FRAME_NS - S.MAX_AGE_NS)
  assert S.refuse(old, r.frame + 1, (r.frame + 1) * FRAME_NS, 20.) == "no answer in time"


def test_a_late_answer_after_the_change_back_does_not_count():
  r = Road().to_big().go(age=None)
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


def test_flapping_ends_for_the_drive_and_each_change_counts_once():
  r = Road()
  for n in range(1, S.GIVE_UP + 1):
    r.to_big().go(age=None).go(20, age=None)
    assert r.c.changes == n, "finding 4: one change back is one"
  assert r.c.gave_up and r.c.reason == S.GAVE_UP
  assert not r.go(20000).c.big, "for good"


def test_rare_changes_do_not_end_it():
  r = Road()
  for _ in range(3 * S.GIVE_UP):
    r.to_big().go(age=None).go(S.GIVE_UP_FRAMES // (S.GIVE_UP - 1))
  assert not r.c.gave_up and r.c.changes == 3 * S.GIVE_UP


def test_practice_faults_do_not_count_as_flapping():
  r = Road()
  for _ in range(3 * S.GIVE_UP):
    r.to_big().go(practice="held back 0.5 s")   # still good
    assert r.c.big and not r.go(age=None).c.big and r.answer.practice
  assert not r.c.gave_up and r.c.changes == 0


# -- telling the driver -----------------------------------------------------------------------

class Told(Road):
  """Road with the rule for the sign and the tone. told = the frames at which the driver is told."""
  def __init__(self):
    super().__init__()
    self.loss, self.told = S.Loss(), []

  def go(self, n=1, age=1, every=1, **bad):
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
  assert r.told == [at + S.LOST_FRAMES + 1]


def test_a_short_gap_is_only_logged_but_many_of_them_are_told():
  r = Told().to_big().go(S.LOST_FRAMES, age=None).go(200)
  assert r.told == [] and r.c.big
  r.go(age=None)
  for _ in range(20):
    r.go(5).go(age=None)   # never back
  assert len(r.told) == 1


def test_a_real_loss_is_told_at_most_every_30_s_and_not_forgotten():
  r = Told().to_big().go(20, age=None).to_big().go(age=None)
  r.go(int(S.TELL_S / DT_MDL), age=None)
  assert len(r.told) == 2 and (r.told[1] - r.told[0]) * DT_MDL == pytest.approx(S.TELL_S, abs=.06), "still lost then: told"
  r.go(2000).go(20, age=None)
  assert len(r.told) == 3


def test_practice_is_told_every_5_minutes_and_never_hides_a_real_loss():
  def practice(r, frames=61):
    return r.go(practice="held back 3 s").go(frames, age=None)
  r = practice(Told().to_big()).to_big()
  assert len(r.told) == 1
  r.go(int(2 * S.TELL_S / DT_MDL))
  practice(r).to_big()
  assert len(r.told) == 1, "too soon"
  practice(r, 200).to_big()
  assert len(r.told) == 2, "it lasts longer than any practice fault: real"
  r.go(int(S.TELL_PRACTICE_S / DT_MDL))
  assert len(practice(r).told) == 3
  r.to_big().go(20, age=None)
  assert len(r.told) == 4, "a real one right after practice"


@pytest.mark.parametrize("fault, held", [("held back 0.1 s", 2), ("held back 0.5 s", 10), ("not finite", 0), ("out of limits", 0)])
def test_a_real_loss_right_after_a_practice_fault_is_told_in_time(fault, held):
  """Review finding 2 of the sign: hidden for 4 s, or for good when it was shorter."""
  r = Told().to_big()
  r.loss.told[True] = r.frame * DT_MDL   # practice was told just now
  r.go(practice=fault, **({} if held else {"curvature": math.nan})).go(held, age=None).go(10)
  assert not r.c.big and r.told == []
  at = r.frame
  r.go(50, age=None)   # and it comes back after 2.5 s
  assert len(r.told) == 1 and r.told[0] - at <= S.LOST_FRAMES + 2


def test_a_link_that_loses_every_second_frame_is_told():
  """Review 3, finding 3: it changed to the small model for good and said nothing."""
  r = Told().go(S.GOOD_FRAMES, age=0)
  r.go(200, age=0, every=2)
  assert len(r.told) == 1 and out_for(r) == pytest.approx(S.OUT_S, abs=.11)


def out_for(r):
  """Seconds from the last frame of the big model to the first sign."""
  return (r.told[0] - 1000 - max(n for n, (big, _) in enumerate(r.said) if big) - 1) * DT_MDL


@pytest.mark.parametrize("rhythm", ["every second frame, and one more in 81", "one in 39, late copy"])
def test_missing_frames_now_and_then_do_not_delay_the_sign(rhythm):
  """Review 5, finding 1: 44.5 and 19.6 s without a word."""
  r = Told()
  if "second" in rhythm:
    r.go(S.GOOD_FRAMES, age=0).go(100, age=0, every=2)
    while len(r.said) < 500:
      r.go(80, age=0, every=2).go(3, age=None)
  else:
    r.to_big()
    while len(r.said) < 500:
      r.go(age=None).go(38)
  assert not r.c.big and len(r.told) == 1 and out_for(r) <= S.OUT_S + .11


def healthy(r, n, new=5):
  """The early way with a link that is good enough: one answer in new + 1 comes after modelV2 and is used one frame later."""
  for _ in range(n):
    r.go(new, age=0).go(age=None)
  return r


@pytest.mark.parametrize("new", [4, 5])
def test_a_short_gap_on_a_link_with_some_late_answers_is_silent(new):
  """Reviews 4 and 5: a used answer that is not new counted as a lost frame, or the way back was 0.7 s too long."""
  for gap in (2, S.LOST_FRAMES):
    r = healthy(Told().go(S.GOOD_FRAMES, age=0), 10, new)
    assert r.c.big
    r.go(gap, age=None)
    assert not r.c.big
    healthy(r, 20, new)
    assert r.c.big and r.told == []
  r.go(S.LOST_FRAMES + 2, age=None)
  assert len(r.told) == 1, "a full loss: at once"


@pytest.mark.parametrize("new", [4, 5])
@pytest.mark.parametrize("fault, held", [("not finite", 0), ("out of limits", 0), ("held back 0.1 s", 2), ("held back 0.5 s", 10), ("held back 3 s", 60)])
def test_a_practice_loss_does_not_turn_into_a_real_one(fault, held, new):
  """Reviews 4 and 5: 60 s after the last practice sign, and good answers right after the fault."""
  r = healthy(Told().go(S.GOOD_FRAMES, age=0), 10, new)
  r.loss.told[True] = r.frame * DT_MDL
  r.go(age=0, practice=fault, **({} if held else {"curvature": math.nan})).go(held, age=None)
  assert not r.c.big
  healthy(r, 20, new)
  assert r.c.big and r.told == [] and r.c.changes == 0


def test_a_link_that_dies_in_a_practice_fault_is_told_as_real_too():
  """After the practice sign, and once."""
  r = Told().to_big()
  at = r.go(practice="held back 3 s").frame
  r.go(400, age=None)
  assert r.told == [at + S.LOST_FRAMES + 1, at + 63 + S.LOST_FRAMES + 1] and r.loss.practice is False


def degraded(r, rhythm, seconds):
  """Answers come, but the big model never comes back."""
  end = r.frame + int(seconds / DT_MDL)
  while r.frame < end:
    if rhythm == "10 Hz":
      r.go(2, age=0, every=2)
    elif rhythm == "13 Hz":
      r.go(3, age=0, every=3)
    elif rhythm == "one in 39 missing, late copy":
      r.go(age=None).go(38)
    else:
      r.go(80, age=0, every=2).go(3, age=None)
  return r


@pytest.mark.parametrize("shown", [False, True])
@pytest.mark.parametrize("rhythm", ["10 Hz", "13 Hz", "one in 39 missing, late copy", "every second, and one more in 81"])
def test_a_bad_link_after_a_practice_fault_is_told_as_real(rhythm, shown):
  """Review 6, finding 1: silent for up to 5 minutes, or for good when the practice sign was shown."""
  r = Told().to_big()
  if shown:
    r.go(practice="held back 3 s").go(60, age=None)
    assert len(r.told) == 1
  else:
    r.loss.told[True] = r.frame * DT_MDL
    r.go(practice="not finite", curvature=math.nan)
  signs, at = len(r.told), r.frame
  degraded(r, rhythm, 40)
  assert not r.c.big and len(r.told) == signs + 1 and not r.loss.practice
  assert (r.told[-1] - at) * DT_MDL <= S.OUT_S + S.PRACTICE_SLACK_S + .1


def test_practice_right_after_a_real_glitch_is_no_real_loss():
  """Review 6, finding 2: ten frames held back on purpose counted as real, and then a true loss had to wait 30 s."""
  r = Told().to_big().go(age=None).go(10)
  r.go(practice="held back 0.5 s").go(10, age=None).go(S.GOOD_FRAMES)
  assert r.c.big and r.told == []
  assert len(r.go(S.LOST_FRAMES + 2, age=None).told) == 1


@pytest.mark.parametrize("made_ns", [10**15, 1])
def test_a_practice_mark_with_a_wrong_time_hides_nothing(made_ns):
  """Review 4, finding 2."""
  r = Told().to_big()
  r.loss.told[True] = r.frame * DT_MDL
  at = r.frame
  r.go(practice="held back 0.1 s", made_ns=made_ns).go(30, age=None)
  assert not r.c.practice and r.c.changes == 1 and r.told == [at + S.LOST_FRAMES + 1]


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
    r.to_big().go(age=None)
  assert r.c.gave_up and r.told == [r.frame]


@pytest.mark.parametrize("error", [False, True])
def test_the_file_for_the_sign_and_the_tone(monkeypatch, error):
  monkeypatch.setattr(S, "HISTORY", 1)
  monkeypatch.setattr(S, "GOOD_FRAMES", 3)
  t = S.SwitchTest()
  small = SimpleNamespace(desiredCurvature=0., desiredAcceleration=0., shouldStop=False)
  for frame in range(1, 40):
    m = messaging.new_message("customReserved15", valid=True)
    m.customReserved15.frameId, m.customReserved15.history = frame, 50
    if frame == 10:
      assert t.choice.big and J.lost() is None
      if error:
        monkeypatch.setattr(t, "log", lambda *a: 1 / 0)
    t.take()   # the clock
    t.look(m.to_bytes() if frame < 10 or error else None, frame, 20., small, None)
  assert J.lost() is not None and J.lost()[1] is False and t.dead == error


@pytest.mark.parametrize("broken", ["file", "log"])
def test_a_stop_tells_the_driver_and_a_failure_of_that_is_logged(monkeypatch, broken):
  """Review finding 3 of the sign."""
  t, lines = S.SwitchTest(), []
  t.loss.open = True
  if broken == "file":
    monkeypatch.setattr(J, "tell_lost", lambda drove: 1 / 0)
  monkeypatch.setattr(S, "cloudlog", SimpleNamespace(exception=lambda line: lines.append(line) if broken == "file" else 1 / 0))
  t.stop("a test")
  assert ("cannot be told" in lines[-1]) if broken == "file" else J.lost() is not None


@pytest.mark.parametrize("text", ["", "drove\n", "x"])
def test_an_unknown_loss_is_an_error_and_not_practice(text):
  J.LOST.write_text(text)
  with pytest.raises(ValueError):
    J.lost()


# -- the fade ------------------------------------------------------------------------------

@pytest.mark.parametrize("v", [5., 15., 31.])
@pytest.mark.parametrize("big, small", [(3., 0.), (3., 2.5), (-3., 3.), (.3, .25)])
def test_a_fault_in_a_curve_does_not_jump(v, big, small):
  """Lateral acceleration in m/s2; steady sources, so each step is the fade's own."""
  r = Road(v=v, big=(big / v**2, 0., False), small=(small / v**2, 0., False)).to_big().go(60)
  at = len(r.rows)
  r.go(60, age=None)
  lat = np.array([out[0] for out, _ in r.rows[at - 1:]]) * v**2
  assert lat[0] == pytest.approx(big)
  steps = np.abs(np.diff(lat))
  assert steps.max() <= S.FADE_JERK * DT_MDL + 1e-9
  took = np.argmax(np.isclose(lat, small)) * DT_MDL
  assert took == pytest.approx(max(S.FADE_S, abs(big - small) / S.FADE_JERK), abs=.051), "0.5 s, longer only for the jerk"
  assert np.all(np.diff(np.abs(lat - small)) <= 1e-9), "no overshoot"


def test_the_curvature_follows_its_new_source_during_the_fade():
  """The fade is on the difference: the small model's own steering into a curve is not held back."""
  r = Road(v=20., big=(.002, 0., False), small=(0., 0., False)).to_big().go(age=None)
  before = r.c.out[0] - r.c.offset
  r.small = (.005, 0., False)
  r.go(age=None)
  assert before == 0 and r.c.out[0] - r.c.offset == .005


def test_a_fault_in_the_middle_of_braking_lets_go_slowly():
  r = Road(big=(0., -3., True), small=(0., .5, False)).to_big().go(60)
  assert r.c.out[1:] == (-3., True)
  at = len(r.rows)
  r.go(60, age=None)
  a = np.array([out[1] for out, _ in r.rows[at - 1:]])
  assert np.diff(a).max() <= S.FADE_JERK * DT_MDL + 1e-9 and a[-1] == .5
  assert r.rows[at][0][2] is False


@pytest.mark.parametrize("to_big", [True, False])
def test_harder_braking_and_a_stop_come_at_once(to_big):
  hard, soft = (0., -3., True), (0., -1., False)
  r = Road(big=hard if to_big else soft, small=soft if to_big else hard)
  r.go(S.GOOD_FRAMES - 1)
  if not to_big:
    r.go(60).go(age=None)
  else:
    r.go()
  assert r.changed and r.c.out[1:] == (-3., True)


def test_braking_that_starts_during_the_fade_is_not_late():
  r = Road(big=(0., -2., False), small=(0., 1., False)).to_big().go(60).go(3, age=None)
  assert -2 < r.c.out[1] < -1
  r.small = (0., -2.5, True)
  assert r.go(age=None).c.out[1:] == (-2.5, True)


def test_never_later_than_the_source_whatever_comes():
  """Random models, faults and speeds: braking and shouldStop, every frame."""
  rng = np.random.default_rng(1)
  r = Road()
  r.c.falls = type("Never", (list,), {"append": lambda s, x: None, "popleft": lambda s: None, "__getitem__": lambda s, i: math.inf})()
  used = 0
  for _ in range(20000):
    r.v = float(np.clip(r.v + rng.normal(0, .3), 0, 35))
    r.big = (float(rng.normal(0, 1) / max(r.v, 5)**2), float(np.clip(r.big[1] + rng.normal(0, .4), -4, 2)), bool(rng.random() < .1))
    r.small = (float(rng.normal(0, 1) / max(r.v, 5)**2), float(np.clip(r.small[1] + rng.normal(0, .4), -4, 2)), bool(rng.random() < .1))
    r.go(age=None if rng.random() < .01 else 1)
    out, source = r.rows[-1]
    assert out[1] <= source[1] and out[2] == source[2] and np.isfinite(out).all()
    used += r.c.big
  assert used > 5000


# -- modeld with the test ON ------------------------------------------------------------------

@pytest.fixture
def test_on():
  Params().put_bool("Jetlink", True)
  Params().put_bool("JetlinkSwitchTest", True)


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

      def run(self, bufs, transforms, inputs):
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
  """jetlink_shadowd with its real publisher: modeld reads the answers."""
  def __init__(self, *args):
    super().__init__(*args)
    shadowd.messaging.PubMaster = messaging.PubMaster


def logged(monkeypatch):
  """What the choice logs. Not with a socket: msgq drops what was sent before the first receive after the publisher came."""
  got, real = [], S.SwitchTest.__init__

  def init(self):
    real(self)
    self.pub = SimpleNamespace(send=lambda dat: got.append(messaging.log_from_bytes(dat).customReserved8))
  monkeypatch.setattr(S.SwitchTest, "__init__", init)
  return got


@pytest.mark.parametrize("fault", ["none", "close", "nan", "practice"])
@pytest.mark.parametrize("hand_over", ["early", "late"])
def test_modelv2_is_the_same_bytes_with_the_test_on(monkeypatch, tmp_path, gpu, fault, hand_over):
  monkeypatch.setattr(S, "HISTORY", 20)   # so that the big model "drives" soon
  monkeypatch.setattr(S, "GOOD_FRAMES", 5)
  monkeypatch.setattr(S, "MAX_LAT_ACCEL", 1e9)
  # a busy laptop: old answers may be used, and practice starts after the big model "drove". The rules have their own tests
  monkeypatch.setattr(S, "MAX_AGE", 8)
  monkeypatch.setattr(S, "MAX_AGE_NS", 10**9)
  monkeypatch.setattr(S, "HELD_COSTS", 0)
  if fault == "practice":
    monkeypatch.setattr(S, "FAULTS", (("held back 0.5 s", .5),))
    monkeypatch.setattr(S.Practice, "EVERY_S", 1.)
    monkeypatch.setattr(S.Practice, "READY", 40)
  if hand_over == "late":
    monkeypatch.setattr(E, "switched_off", lambda: True)
  off = Drive(monkeypatch, frames=200, on_frame=blink, small=gpu.model).run()
  Params().put_bool("Jetlink", True)
  Params().put_bool("JetlinkSwitchTest", True)
  seen = logged(monkeypatch)
  server = Server(fault=lambda frame_id, s: fault if s.frames in (80, 81) and fault in ("close", "nan") else None)
  with RealPub(monkeypatch, server, tmp_path):
    on = Drive(monkeypatch, frames=200, on_frame=blink, small=gpu.model, pace=.012).run()
  assert on.services == off.services == STOCK_SERVICES and len(off.sent) == 600
  assert published(on) == published(off)
  assert {plan(m) for _, m, _ in on.of("modelV2")} == {SMALL} and all(valid for _, _, valid in on.of("modelV2")[1:]), "finding 5: no invalid frame"
  assert any(m.big for m in seen), [m.reason for m in seen]
  early_frames = [m for m in seen if m.handedMs > 0]
  assert (len(early_frames) > len(seen) / 2) if hand_over == "early" else not early_frames
  if fault != "none":
    first = next(i for i, m in enumerate(seen) if m.big)
    assert any(not m.big for m in seen[first:])
  if fault == "practice":
    assert any(m.practice for m in seen)
  # the big model's pixels: the frame it says it is
  assert server.images and all(pixel == frame_id % 251 for frame_id, pixel in server.images)


@pytest.mark.parametrize("jetlink", [False, True])
def test_off_is_today(monkeypatch, tmp_path, gpu, jetlink):
  """No switch, no wrapped call, no message, and neither file is even loaded."""
  import openpilot.system.jetlink_pnw as package
  Params().put_bool("Jetlink", jetlink)
  if jetlink:
    monkeypatch.setattr(J, "READY", tmp_path / "ready")
    J.beat("test")
  for name in ("switch", "early"):
    monkeypatch.delitem(sys.modules, f"openpilot.system.jetlink_pnw.{name}")
    monkeypatch.delattr(package, name, raising=False)
  sock = messaging.sub_sock(S.SERVICE)
  taps, real = [], M.jetlink_tap
  monkeypatch.setattr(M, "jetlink_tap", lambda CP: taps.append(real(CP)) or taps[-1])
  d = Drive(monkeypatch, frames=10, small=gpu.model).run()
  assert (taps[0] is not None) == jetlink and not (jetlink and (taps[0].switch or taps[0].early))
  assert "run_warp" not in vars(d.small) and "copy_outputs" not in vars(d.small) and not messaging.drain_sock(sock)
  assert not [n for n in ("switch", "early") if f"openpilot.system.jetlink_pnw.{n}" in sys.modules]


def test_the_test_that_cannot_start_leaves_the_shadow(monkeypatch, test_on):
  lines = []
  monkeypatch.setattr(tap, "cloudlog", SimpleNamespace(exception=lines.append))
  monkeypatch.setattr(S, "SwitchTest", lambda: 1 / 0)
  t = tap.FrameTap(LIGHTNING.as_reader())
  assert t.sock is not None and t.switch is None and t.early is None and len(lines) == 1
  assert tap.FrameTap(car.CarParams.new_message(brand="tesla", carFingerprint="TESLA_MODEL_S_HW3").as_reader()).switch is None


# -- modeld's side ---------------------------------------------------------------------------

ACTION = SimpleNamespace(desiredCurvature=.001, desiredAcceleration=.5, shouldStop=False)


def answer(pm, frame_id, history=500, **kw):
  msg = messaging.new_message(S.ANSWERS, valid=True)
  msg.customReserved15 = {"frameId": frame_id, "history": history, "bigCurvature": .001, "bigAcceleration": .2, **kw}
  pm.send(S.ANSWERS, msg)


def frames(t, pm, n, start=1, **kw):
  for i in range(start, start + n):
    if pm is not None:
      answer(pm, i - 1, **kw)
    t.look(t.take(), i, 20., ACTION, None)


def test_the_log_has_every_change_and_else_5_hz(monkeypatch):
  got = logged(monkeypatch)
  pm, t = messaging.PubMaster([S.ANSWERS]), S.SwitchTest()
  frames(t, pm, 80)
  frames(t, None, 8, 81)
  assert [m.frameId for m in got] == [1, 5, 9, 13, 17, 21, 25, 29, 33, 37, 40, 41, 45, 49, 53, 57, 61, 65, 69, 73, 77, 81, 85]
  to_big, back = (next(m for m in got if m.frameId == f) for f in (40, 81))
  assert to_big.big and not to_big.reason and to_big.jumpAccel == pytest.approx(-.3) and to_big.fadedAccel == pytest.approx(-.3), "less gas: at once"
  assert not back.big and back.reason == "no answer in time" and back.answerAge == 2 and back.changes == 1
  assert back.jumpAccel == pytest.approx(.3) and back.fadedAccel == pytest.approx(.15) and back.sinceGoodMs > 0
  assert back.smallAcceleration == .5 and back.bigAcceleration == pytest.approx(.2) and back.acceleration == pytest.approx(.35)


def test_a_new_jetlink_shadowd_is_heard():
  """Killed and started again: another publisher on the same queue."""
  pm, t = messaging.PubMaster([S.ANSWERS]), S.SwitchTest()
  frames(t, pm, 50)
  assert t.choice.big
  pm = messaging.PubMaster([S.ANSWERS])
  frames(t, pm, 50, 60, history=50)
  assert t.choice.reason == "its history is not full"
  frames(t, pm, 50, 110)
  assert t.choice.big


@pytest.mark.parametrize("where", ["receive", "garbage", "log", "action"])
def test_any_error_ends_the_test_and_not_modeld(monkeypatch, where):
  lines, t, action = [], S.SwitchTest(), ACTION
  monkeypatch.setattr(S, "cloudlog", SimpleNamespace(exception=lambda line: lines.append(line) or 1 / 0))   # a broken log too
  if where == "receive":
    t.sock = None
  elif where == "garbage":
    t.sock = SimpleNamespace(receive=lambda non_blocking: b"\xff" * 64)
  elif where == "log":
    t.pub = None
  else:
    action = None
  for i in range(5):
    t.look(t.take(), i, 20., action, None)
  assert t.dead and len(lines) == 1


def test_a_slow_choice_ends(monkeypatch):
  lines, clock, t = [], [0.0], S.SwitchTest()
  monkeypatch.setattr(S, "cloudlog", SimpleNamespace(error=lines.append))

  def now():
    clock[0] += .0011
    return clock[0]
  monkeypatch.setattr(S, "time", SimpleNamespace(monotonic=now, monotonic_ns=lambda: int(clock[0] * 1e9)))
  for i in range(50):
    t.look(t.take(), i, 20., ACTION, None)
  assert t.dead and t.frames == S.SLOW_MAX and len(lines) == 1


def test_the_choice_is_cheap_and_leaves_no_garbage():
  """Laptop: median under 0.3 ms, generous. modeld runs with the garbage collector off."""
  pm, t, took = messaging.PubMaster([S.ANSWERS]), S.SwitchTest(), []
  frames(t, pm, 10)
  gc.collect()
  gc.disable()
  try:
    for i in range(400):
      answer(pm, i)
      start = time.perf_counter()
      t.look(t.take(), i + 1, 20., ACTION, None)
      took.append(time.perf_counter() - start)
    del i
    objects = gc.collect()
  finally:
    gc.enable()
  print(f"choice: median {np.median(took) * 1e6:.0f} us, 99 % {np.percentile(took, 99) * 1e6:.0f} us")
  assert np.median(took) < .0003 and not t.dead
  # answer() makes its messages with new_message(**kwargs), which leaves cycles on pycapnp 2.2.2; the choice alone:
  gc.collect()
  gc.disable()
  try:
    for i in range(200):
      t.look(None, i, 20., ACTION, None)
    alone = gc.collect()
  finally:
    gc.enable()
  assert alone < 50, (alone, objects)


# -- the early hand-over ------------------------------------------------------------------------

@pytest.fixture
def early(monkeypatch, tmp_path, test_on):
  """A FrameTap with a pretend clock, model and GPU: warp ready at warp_ms, copy and message for free."""
  monkeypatch.setattr(J, "READY", tmp_path / "ready")
  monkeypatch.setattr(E, "OFF", tmp_path / "off")
  J.beat("test")
  w = SimpleNamespace(broken=False, now=100., warp_ms=8., line=[7, 7], sent=[], order=[], logs=[])
  clock = SimpleNamespace(monotonic=lambda: w.now, monotonic_ns=lambda: int(w.now * 1e9), sleep=lambda s: setattr(w, "now", w.now + s))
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
  w.jump, w.model = 1, Model()
  w.tap = t = tap.FrameTap(LIGHTNING.as_reader())
  t.sock = SimpleNamespace(send=lambda dat: (w.sent.append(messaging.log_from_bytes(dat).customReserved16), w.order.append(("sent", w.now - w.t0))))
  w.inputs = {"desire_pulse": np.zeros(8, np.float32), "traffic_convention": np.zeros(2), "action_t": np.array([.3, .4], np.float32)}
  monkeypatch.setattr(Buffer, "as_memoryview", as_memoryview_of(w, Buffer.as_memoryview))

  def frame(n):
    w.now = 100. + n * .05
    w.t0 = w.now
    w.order.clear()
    t.arrived(int((w.now - 55.) * 1e9))
    w.now += .001
    t.before(w.model, w.inputs, n, 20.)
    assert w.model.run() == "outputs"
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
  early.tap.switch.stop("a test", error=False)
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


@pytest.mark.parametrize("service", ["customReserved8", "customReserved15"])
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
  t = tap.FrameTap(LIGHTNING.as_reader())
  assert t.sock is not None and t.switch is None and service in order and "socket" not in order and len(lines) == 1


def test_the_memory_is_really_taken():
  path = f"/dev/shm/msgq_{os.environ['OPENPILOT_PREFIX']}/"
  S.SwitchTest()
  for service in (S.SERVICE, S.ANSWERS):
    st = os.stat(path + service)
    assert st.st_blocks * 512 >= st.st_size > 100_000, "not sparse"


# -- jetlink_shadowd's practice -------------------------------------------------------------------

def test_practice_faults_come_in_turn_and_are_marked(monkeypatch):
  clock = [0.0]
  monkeypatch.setattr(S, "time", SimpleNamespace(monotonic=lambda: clock[0]))
  p, sent = S.Practice(), []
  for i in range(20 * 60 * 11):
    clock[0] = i * DT_MDL
    r = SimpleNamespace(history=min(i, 5000), dropReason="", practice="", bigCurvature=.001, bigAcceleration=.1)
    sent.append((p.apply(r), r))
  faults = [(i, r) for i, (_, r) in enumerate(sent) if r.practice]
  assert [r.practice for _, r in faults] == [n for n, _ in S.FAULTS] * 2 and np.diff([i for i, _ in faults]).tolist() == [1200] * 9
  held = [next(n for n in range(1, 99) if sent[i + n][0]) - 1 for i, _ in faults[:5]]
  assert held == [2, 10, 60, 0, 0] and all(ok for i, _ in faults for ok in [sent[i][0]])
  bad = [S.Answer(1, 0, "", 500, r.practice, r.bigCurvature, r.bigAcceleration, False) for _, r in faults[3:5]]
  assert [S.refuse(a, 1, 1, 20.) for a in bad] == ["not finite", "out of limits"]


def test_no_practice_before_the_big_model_could_drive(monkeypatch):
  clock = [0.0]
  monkeypatch.setattr(S, "time", SimpleNamespace(monotonic=lambda: clock[0]))
  p = S.Practice()
  clock[0] = 1000.
  for history, drop in ((S.Practice.READY - 1, ""), (9999, "not finite")):
    r = SimpleNamespace(history=history, dropReason=drop, practice="", bigCurvature=0., bigAcceleration=0.)
    assert p.apply(r) and not r.practice
  assert S.Practice.READY > S.HISTORY + S.GOOD_FRAMES


@pytest.mark.parametrize("on", [False, True])
def test_jetlink_shadowd_sends_each_answer_only_for_the_test(monkeypatch, tmp_path, on):
  Params().put_bool("JetlinkSwitchTest", on)
  monkeypatch.setattr(J, "READY", tmp_path / "ready")
  bus = Bus([message(i) for i in range(1, 41)])
  with pytest.raises(StopIteration):
    shadowd.serve(shadowd.Shadow(Client(), SPEC, J.adapter().model_face()), bus, bus)
  assert [m.frameId for m in bus.sent] == list(range(1, 41, 1 if on else 4))
  assert [m.frameId for m in bus.sent if len(m.bigX)] == list(range(1, 41, 4)) and all(m.bigAcceleration > 0 for m in bus.sent)
  assert "the big model runs" in J.READY.read_text()


def test_only_this_directory_names_the_log_of_the_choice():
  found = subprocess.run(["git", "grep", "-lE", r"customReserved8\b", "--", "*.py", "*.cc", "*.h"], cwd=BASEDIR, capture_output=True, text=True, check=True)
  assert {f for f in found.stdout.split() if not f.startswith("system/jetlink_pnw/")} == {"cereal/services.py"}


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


def test_the_late_copy_does_not_make_the_answer_older(monkeypatch):
  """Review finding 5: the clock is read once, when modeld has published."""
  t, seen = S.SwitchTest(), []
  monkeypatch.setattr(t.choice, "step", lambda a, frame, now_ns, *rest: seen.append(now_ns))
  dat, at = t.take(), time.monotonic_ns()
  time.sleep(.02)   # send_late()
  t.look(dat, 1, 20., ACTION, None)
  assert abs(seen[0] - at) < 5e6


class ParkedTruck(dict):
  """The messages for measure_early.py. The first customReserved8 comes after `first` updates."""
  gear, stop_at, first, miss, gone, silent, deaf = "park", None, 0, 0, "", "", False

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
    self.seen = dict.fromkeys(self.seen, True) | {"customReserved8": self.n > self.first}
    if self.gone and sum(not off for off in self.offs) > 3:   # it stops in the first EARLY block
      self.alive = self.alive | {self.gone: False}
      self.updated = self.updated | {self.gone: False}
    if self.silent:
      self.updated = self.updated | {self.silent: False}
    self["modelV2"].frameId += 1
    self.offs.append(E.switched_off())
    r = self["customReserved8"]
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


def test_the_script_for_the_parked_comma(parked):
  code, out, truck = parked(miss=1)
  late, early = out.split("LATE copy")[1].split("EARLY hand-over:")
  assert code == 0 and "Done" in out and True in truck.offs and False in truck.offs
  assert "early copy and message" in early and "early copy and message" not in late
  assert "early hand-overs missed: 0" in late, "review finding 7: the EARLY blocks were counted here"
  assert int(early.split("hand-overs missed: ")[1].split()[0]) > 10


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
  assert code == 1 and "FAIL: no data for LATE" in out and "Done" not in out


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
  text = DESCRIPTIONS["JetlinkSwitchTest"]
  assert "PRACTICE" in text and "tone" in text and "notice nothing" not in text
  last = max(f.proto.ordinal.explicit for f in custom.CustomReserved8.schema.fields.values())
  with open(os.path.join(BASEDIR, "docs/pnw/CAPNP-FORK-ORDINALS.md")) as f:
    assert f"`CustomReserved8` (service `customReserved8`, jlswitch2pnw) = @0 to @{last}:" in f.read()
