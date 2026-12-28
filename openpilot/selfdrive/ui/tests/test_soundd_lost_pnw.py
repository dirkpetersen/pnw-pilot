"""jlswitch2pnw: the tone for a lost big model may never touch an openpilot sound, whatever goes wrong with it."""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.ui import soundd
from openpilot.common.params import Params
from openpilot.selfdrive.ui.soundd import AudibleAlert, Soundd
from openpilot.system.jetlink_pnw import adapter as J

N = soundd.SAMPLE_BUFFER


@pytest.fixture
def world(tmp_path, monkeypatch):
  monkeypatch.setattr(J, "LOST", tmp_path / "lost")
  Params().put_bool("DisableJetlink", False, block=True)
  now, lines = [1000.0], []
  clock = SimpleNamespace(monotonic=lambda: now[0], monotonic_ns=lambda: round(now[0] * 1e9))
  monkeypatch.setattr(soundd, "time", clock)
  monkeypatch.setattr(J, "time", clock)
  monkeypatch.setattr(soundd.cloudlog, "exception", lines.append)
  w = SimpleNamespace(now=now, lines=lines, s=Soundd())
  w.s.current_volume = .5

  def play(seconds, alert=None):
    """soundd's loop and the audio callback: 85 ms each. Returns what was played."""
    out = []
    for _ in range(round(seconds * soundd.SAMPLE_RATE / N)):
      now[0] += N / soundd.SAMPLE_RATE
      if alert is not None:
        w.s.update_alert(alert)
      w.s.update_tone()
      data = np.zeros((N, 1), np.float32)
      w.s.callback(data, N, None, None)
      out.append(data[:, 0])
    return np.concatenate(out)
  w.play = play

  def end_alert():
    """A looping alert finishes its loop, then it is over."""
    w.s.current_sound_frame = 10**9
    w.s.update_alert(AudibleAlert.none)
    for _ in range(60):
      if w.s.current_alert == AudibleAlert.none:
        return
      play(.1, AudibleAlert.none)
    raise AssertionError("the alert does not end")
  w.end_alert = end_alert
  return w


def test_once_for_each_loss(world):
  assert not world.play(3).any(), "no file, no tone"
  tone = world.s.tone_sound
  for _ in range(2):
    J.tell_lost()
    got = world.play(20)
    at = np.flatnonzero(got)[0] // N * N
    np.testing.assert_array_equal(got[at:at + len(tone)], tone * .5)
    assert not got[at + len(tone):].any(), "not repeated while it stays lost"
  assert .3 < len(tone) / soundd.SAMPLE_RATE < 1 and world.lines == []


def test_an_openpilot_sound_goes_first_and_is_unchanged(world):
  for start_tone_first in (False, True):
    fresh = Soundd()
    fresh.current_volume = .5
    fresh.update_alert(AudibleAlert.warningImmediateUser)
    want = np.concatenate([fresh.get_sound_data(N) for _ in range(20)])
    J.tell_lost()
    if start_tone_first:
      assert world.play(.3).any()
    got = world.play(20 * N / soundd.SAMPLE_RATE, AudibleAlert.warningImmediateUser)
    np.testing.assert_array_equal(got, want)
    world.end_alert()
    world.now[0] += 60


def test_an_alert_that_starts_between_the_loop_and_the_audio_thread(world):
  world.s.update_alert(AudibleAlert.warningImmediateUser)
  want = world.s.get_sound_data(N).copy()
  world.s.current_sound_frame, world.s.tone_frame = 0, 0
  np.testing.assert_array_equal(world.s.get_sound_data(N), want)


def test_a_tone_that_an_alert_cut_does_not_come_back(world):
  J.tell_lost()
  assert world.play(.3).any()
  world.play(1, AudibleAlert.refuse)
  world.s.update_alert(AudibleAlert.none)
  assert world.s.current_alert == AudibleAlert.none and not world.play(5).any()


def test_a_loss_during_an_alert_is_played_after_it_only_when_it_is_still_new(world):
  for wait, plays in ((1, True), (5, False)):
    J.tell_lost()
    world.play(wait, AudibleAlert.warningSoft)
    world.end_alert()
    assert world.play(3).any() == plays


def test_a_loss_between_two_reads_of_the_clock(world, monkeypatch):
  """Review finding 1: modeld writes the file while soundd reads it."""
  real = J.lost

  def lost():
    world.now[0] += .00005
    J.tell_lost()
    monkeypatch.setattr(J, "lost", real)
    return real()
  monkeypatch.setattr(J, "lost", lost)
  assert world.play(3).any()


def test_a_time_from_the_future_is_judged_later(world):
  J.tell_lost()
  world.now[0] -= 1
  assert not world.play(.5).any() and world.play(2).any()


def test_no_tone_when_jetlink_is_disabled(world):
  """Neon: the switch starts soundd again, and the file is not old yet."""
  J.tell_lost()
  Params().put_bool("DisableJetlink", True, block=True)
  world.s = Soundd()
  assert not world.play(3).any()


def test_an_old_file_at_the_start_is_silent(world):
  J.tell_lost()
  world.now[0] += 100
  world.s = Soundd()
  assert not world.play(3).any()


@pytest.mark.parametrize("fault", ["no sound file", "no params", "file cannot be read", "read raises", "bad frame", "bad sound"])
def test_no_fault_stops_an_openpilot_sound(world, monkeypatch, fault):
  J.tell_lost()
  if fault == "no sound file":
    monkeypatch.setattr(soundd, "LOST_FILE", "missing.wav")
    world.s = Soundd()
  elif fault == "no params":
    real = soundd.Params
    monkeypatch.setattr(soundd, "Params", lambda *path: real(*path) if path else 1 / 0)
    world.s = Soundd()
  elif fault == "file cannot be read":
    J.LOST.unlink()
    (J.LOST.parent / "f").touch()
    monkeypatch.setattr(J, "LOST", J.LOST.parent / "f" / "lost")   # NotADirectoryError
  elif fault == "read raises":
    monkeypatch.setattr(J, "lost", lambda: 1 / 0)
  elif fault == "bad frame":
    world.s.tone_frame = "x"
    monkeypatch.setattr(J, "lost", lambda: None)
  else:
    world.s.tone_sound = np.zeros((10, 10))
  assert not world.play(3).any()
  assert len(world.lines) == 1, "said once"
  assert world.play(.5, AudibleAlert.warningImmediateUser).any()


def test_the_loop_calls_it_after_the_alerts():
  import inspect
  loop = inspect.getsource(Soundd.soundd_thread)
  assert 0 < loop.index("self.get_audible_alert(sm)") < loop.index("self.update_tone()") < loop.index("rk.keep_time()")
