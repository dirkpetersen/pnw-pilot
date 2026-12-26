"""uiphase2pnw: the end of the drawing follows the camera frame. Simulated clock, raylib's wait and camera."""
import random
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.ui import ui
from openpilot.selfdrive.ui.lib import camera_phase
from openpilot.selfdrive.ui.lib.camera_phase import BAD, FPS, CameraPhase

ARRIVAL = 2.1  # ms, camera frame to message, measured
AFTER_DRAW = 2.0  # ms, state update and buffer swap


def in_bad_place(place):
  return BAD[0] <= place % 50 <= BAD[1]


class Sim:
  """Times in ms. raylib: the time from start to start is the target, or the work if that is longer."""

  def __init__(self, mocker, locked=True, start=20.0, camera=50.0, ui_ppm=0.0, draw=lambda i: 19.0, lost=lambda t: False, shift=lambda t: 0.0):
    self.now, self.camera, self.drift, self.draw = 1e6 + start, camera, 1 + ui_ppm * 1e-6, draw
    self.lost, self.shift = lost, shift  # of the camera
    self.fps = FPS
    self.calls, self.places, self.periods, self.i = [], [], [], 0
    self.ui_state = SimpleNamespace(started=True, sm={"roadCameraState": SimpleNamespace(timestampEof=0)})
    self.phase = CameraPhase() if locked else None
    self.log = mocker.patch.object(camera_phase, "cloudlog")
    self.rl = mocker.patch.object(camera_phase, "rl", mocker.Mock(set_target_fps=self.set_target_fps))
    mocker.patch.object(camera_phase, "time", SimpleNamespace(CLOCK_BOOTTIME=7, clock_gettime_ns=self.clock))

  def clock(self, clk):
    assert clk == 7  # not CLOCK_MONOTONIC
    return int(self.now * 1e6)

  def set_target_fps(self, fps):
    self.calls.append(fps)
    self.fps = fps

  def last_frame(self, t):
    """The newest frame at or before t."""
    s = self.shift(t)
    return (t - s - 1e6) // self.camera * self.camera + 1e6 + s

  def run(self, n):
    for _ in range(n):
      start = self.now
      draw = self.draw(self.i)
      self.now += draw
      self.places.append(self.now - self.last_frame(self.now))
      if self.phase:
        self.phase.update(self.ui_state)
      self.now += AFTER_DRAW
      if not self.lost(self.now):
        self.ui_state.sm["roadCameraState"].timestampEof = int(self.last_frame(self.now - ARRIVAL) * 1e6)
      self.now = max(self.now, start + 1000 / self.fps * self.drift)
      self.periods.append(self.now - start)
      self.i += 1
    return self

  def bad(self, skip=0):
    return sum(map(in_bad_place, self.places[skip:])) / len(self.places[skip:])


def jitter(i):  # most drawings about 19 ms, all 15 to 30
  return random.Random(i).triangular(15, 30, 19)


def uniform(i):
  return random.Random(i).uniform(15, 30)


# ppm: the ui's clock against the camera. 2000 ppm = 0.1 ms in each drawing, more than any drive showed
@pytest.mark.parametrize("draw, limit", [(jitter, 0.01), (uniform, 0.05)])
@pytest.mark.parametrize("camera, ppm", [(50.0, 0), (50.0, 20), (50.0, -20), (50.0, 300), (50.0, -300), (50.0, 2000), (50.0, -2000),
                                         (1000 / 20.1, 0), (1000 / 19.9, 0)])
def test_drift(mocker, camera, ppm, draw, limit):
  before = Sim(mocker, False, start=27.0, camera=camera, ui_ppm=ppm, draw=draw).run(12000)
  after = Sim(mocker, True, start=27.0, camera=camera, ui_ppm=ppm, draw=draw).run(12000)
  print(f"\n{draw.__name__} camera {1000 / camera:.1f} Hz, {ppm:+} ppm: bad place before {before.bad():.1%}, after {after.bad(20):.2%}")
  assert after.bad(20) < limit
  assert before.bad() > 0.1
  assert 28 < sum(p % 50 for p in after.places[20:]) / len(after.places[20:]) < 38
  assert max(after.periods) < 53


@pytest.mark.parametrize("start", range(0, 50, 5))
def test_locks_in_one_second_from_everywhere_and_draws_each_camera_frame_once(mocker, start):
  s = Sim(mocker, start=start, ui_ppm=300).run(20)
  s.places.clear()
  first = s.last_frame(s.now)
  s.run(1000)
  assert all(30 <= p <= 38 for p in s.places)
  assert (s.last_frame(s.now) - first) / s.camera == pytest.approx(1000)


def test_correction_is_quiet_in_raylibs_log_and_rare_without_jitter(mocker):
  s = Sim(mocker, start=15.0, ui_ppm=300).run(1000)
  assert len(s.calls) < 50
  levels = [c.args[0] for c in s.rl.set_trace_log_level.call_args_list]
  assert levels == [s.rl.TraceLogLevel.LOG_WARNING, s.rl.TraceLogLevel.LOG_DEBUG] * len(s.calls)


@pytest.mark.parametrize("eof", [0, 1, int(1e15), int((1e6 - 400) * 1e6)], ids=["none", "after boot", "future", "old"])
def test_without_a_usable_frame_todays_pacing(mocker, eof):
  s = Sim(mocker, lost=lambda t: True)
  s.ui_state.sm["roadCameraState"].timestampEof = eof
  s.run(100)
  assert s.calls == [] and s.periods == [50.0] * 100


def test_lost_frames_hold_then_todays_pacing_then_lock_again(mocker):
  one = Sim(mocker, draw=jitter, lost=lambda t: int(t // 50) % 3 == 0).run(3000)
  assert one.bad(20) < 0.01 and one.phase.no_frame == 0
  gap = Sim(mocker, start=0.0, lost=lambda t: t < 1e6 + 5000).run(100)
  assert gap.calls == []
  assert all(30 <= p <= 38 for p in gap.run(100).places[-80:])
  gap.lost = lambda t: True
  gap.run(8)
  gap.calls.clear()
  gap.run(100)
  assert gap.fps == FPS and gap.calls == [] and gap.periods[-100:] == [50.0] * 100


def test_camera_restart(mocker):
  back = 1e6 + 10000
  s = Sim(mocker, draw=jitter, lost=lambda t: back - 3000 < t < back, shift=lambda t: 21.0 if t >= back else 0.0).run(1000)
  after = s.places[230:]
  assert sum(map(in_bad_place, after)) / len(after) < 0.01
  assert max(s.periods) < 52.7


def test_long_drawing(mocker):
  s = Sim(mocker, draw=lambda i: 73.0 if i % 100 == 50 else 19.0).run(1000)
  assert max(s.periods) == 75.0  # its own work, no wait on top
  assert all(30 <= p <= 38 for i, p in enumerate(s.places) if i > 20 and not 50 <= i % 100 <= 65)


def test_offroad_is_untouched_also_with_a_running_camera(mocker):
  s = Sim(mocker, start=0.0)
  s.ui_state.started = False
  s.run(50)
  assert s.calls == []
  s.ui_state.started = True
  s.run(3)
  assert s.fps != FPS
  s.ui_state.started = False
  s.run(1)
  assert s.fps == FPS


def test_error_is_logged_once_and_todays_pacing(mocker):
  s = Sim(mocker, start=0.0).run(3)
  assert s.fps != FPS
  del s.ui_state.sm["roadCameraState"]
  s.phase.update(s.ui_state)
  s.phase.update(s.ui_state)
  assert s.fps == FPS
  s.log.exception.assert_called_once()


def test_log_once_a_minute(mocker):
  s = Sim(mocker, draw=jitter).run(2400)
  assert s.log.info.call_count == 2
  print(s.log.info.call_args.args[0])
  assert "without a camera frame 0" in s.log.info.call_args.args[0]


@pytest.mark.parametrize("tici, fps, used", [(True, 20, True), (True, 60, False), (False, 20, False)])
def test_ui_uses_it_only_on_the_20_fps_screen_before_the_state_update(mocker, tici, fps, used):
  calls = mocker.Mock()
  for name in ("MainLayout", "MiciMainLayout", "make_renderer_realtime", "use_helper_cores", "pin_renderer", "gc"):
    mocker.patch.object(ui, name)
  mocker.patch.object(ui, "TICI", tici)
  mocker.patch.object(ui, "ui_state", calls.state)
  mocker.patch.object(ui, "CameraPhase", return_value=calls.phase)
  mocker.patch.object(ui, "gui_app", mocker.Mock(target_fps=fps, render=lambda: iter([True, False])))
  ui.main()
  names = [c[0] for c in calls.mock_calls]
  assert names == (["phase.update"] if used else []) + ["state.update"] * 2
