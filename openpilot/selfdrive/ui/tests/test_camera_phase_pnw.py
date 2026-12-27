"""uiphase2pnw: the end of the drawing follows the camera frame. Simulated clock, raylib's wait and camera."""
import random
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.ui import ui
from openpilot.selfdrive.ui.lib import camera_phase
from openpilot.selfdrive.ui.lib.camera_phase import FPS, CameraPhase
from openpilot.system.ui.lib import application

ARRIVAL = 2.1  # ms, camera frame to message, measured
AFTER_DRAW = 2.0  # ms, state update and buffer swap


def in_bad_place(place, camera=50.0):
  """-8 to +4 ms around a camera frame. On its own numbers, not on those of the code."""
  return (place + 8) % camera <= 12


class Sim:
  """Times in ms. raylib: the time from start to start is the target, or the work if that is longer."""

  def __init__(self, mocker, locked=True, start=20.0, camera=50.0, ui_ppm=0.0, draw=lambda i: 19.0, lost=lambda t: False, shift=lambda t: 0.0):
    self.now, self.camera, self.drift, self.draw = 1e6 + start, camera, 1 + ui_ppm * 1e-6, draw
    self.lost, self.shift = lost, shift  # of the camera
    self.fps = FPS
    self.calls, self.places, self.periods, self.i = [], [], [], 0
    self.ui_state = SimpleNamespace(started=True, sm={"narrowRoadCameraState": SimpleNamespace(timestampEof=0)})
    self.phase = CameraPhase() if locked else None
    self.log = mocker.patch.object(camera_phase, "cloudlog")
    self.rl = mocker.patch.object(camera_phase, "rl", mocker.Mock(set_target_fps=self.set_target_fps))
    mocker.patch.object(camera_phase, "time", SimpleNamespace(CLOCK_BOOTTIME=7, CLOCK_MONOTONIC=1, clock_gettime_ns=self.clock))

  def clock(self, clk):
    return int((self.now - {7: 0, 1: 5000}[clk]) * 1e6)  # the device slept 5 s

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
        self.ui_state.sm["narrowRoadCameraState"].timestampEof = int(self.last_frame(self.now - ARRIVAL) * 1e6)
      self.now = max(self.now, start + 1000 / self.fps * self.drift)
      self.periods.append(self.now - start)
      self.i += 1
    return self

  def bad(self, skip=0):
    return sum(in_bad_place(p, self.camera) for p in self.places[skip:]) / len(self.places[skip:])


def jitter(i):  # most drawings about 19 ms, all 15 to 30
  return random.Random(i).triangular(15, 30, 19)


def uniform(i):
  return random.Random(i).uniform(15, 30)


# ppm: the ui's clock against the camera. 2000 ppm = 0.1 ms in each drawing, more than any drive showed
@pytest.mark.parametrize("draw, limit", [(jitter, 0.015), (uniform, 0.05)])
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
  s.ui_state.sm["narrowRoadCameraState"].timestampEof = eof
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


@pytest.mark.parametrize("place, bad", [(-8.1, 0), (-8, 1), (-0.1, 1), (0, 1), (2, 1), (4, 1), (4.1, 0), (32, 0)])
def test_bad_place_counter(mocker, place, bad):
  s = Sim(mocker)
  s.now = 1e6 + 1000 + place
  s.ui_state.sm["narrowRoadCameraState"].timestampEof = int((1e6 + 950) * 1e6)
  s.phase.update(s.ui_state)
  assert (s.phase.locked, s.phase.bad) == (1, bad)
  assert in_bad_place(place) == bad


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
  del s.ui_state.sm["narrowRoadCameraState"]
  s.phase.update(s.ui_state)
  s.phase.update(s.ui_state)
  assert s.fps == FPS
  s.log.exception.assert_called_once()


@pytest.mark.parametrize("log_fails", [False, True])
def test_set_target_fps_fails_ui_goes_on(mocker, capsys, log_fails):
  s = Sim(mocker, start=0.0).run(1)
  s.rl.set_target_fps = mocker.Mock(side_effect=RuntimeError("raylib"))
  if log_fails:
    s.log.exception.side_effect = OSError("log")
  s.run(5)
  assert s.phase.failed
  assert s.rl.set_target_fps.call_count == 2  # the correction and the way back
  assert s.rl.set_trace_log_level.call_args.args == (s.rl.TraceLogLevel.LOG_DEBUG,)
  s.log.exception.assert_called_once()
  assert "RuntimeError" in s.log.exception.call_args.args[0]
  assert ("could not log it" in capsys.readouterr().err) == log_fails


def test_log_fails_still_todays_pacing(mocker, capsys):
  s = Sim(mocker, start=0.0).run(3)
  assert s.fps != FPS
  s.log.exception.side_effect = OSError("log")
  del s.ui_state.sm["narrowRoadCameraState"]
  s.phase.update(s.ui_state)
  assert s.fps == FPS and "could not log it" in capsys.readouterr().err


def test_log_once_a_minute(mocker):
  s = Sim(mocker, draw=jitter).run(2400)
  assert s.log.info.call_count == 2
  line = s.log.info.call_args.args[0]
  print(line)
  assert "no new camera frame 0, wrong age 0" in line and "boot clock ahead by 5000.0 ms" in line
  s.log.warning.assert_not_called()


@pytest.mark.parametrize("wrong_clock", [True, False])
def test_minute_without_a_usable_camera_time_is_a_warning(mocker, wrong_clock):
  s = Sim(mocker, start=20.0, shift=(lambda t: 7000.0) if wrong_clock else (lambda t: 0.0), lost=lambda t: not wrong_clock)
  if wrong_clock:
    clock = s.clock
    camera_phase.time.clock_gettime_ns = lambda clk: clock(clk) - int(9000 * 1e6)
  s.run(1200)
  s.log.info.assert_not_called()
  s.log.warning.assert_called_once()
  line = s.log.warning.call_args.args[0]
  print(line)
  assert ("no new camera frame 1, wrong age 1199, last rejected age -8" if wrong_clock else "no new camera frame 1200, wrong age 0,") in line
  assert s.calls == []


@pytest.mark.parametrize("device, offscreen, paced", [("tizi", False, 20), ("tizi", True, 0), ("mici", False, 0)])
def test_paced_fps_is_what_raylib_gets(mocker, device, offscreen, paced):
  mocker.patch.object(application, "rl")
  mocker.patch.object(application, "OFFSCREEN", offscreen)
  mocker.patch.object(application, "HARDWARE", mocker.Mock(get_device_type=lambda: device))
  mocker.patch.object(application, "PC", True)
  mocker.patch.object(application.signal, "signal")
  mocker.patch.object(application.atexit, "register")
  mocker.patch.object(application.GuiApplication, "_calculate_auto_scale", return_value=1.0)
  app = application.GuiApplication(100, 100)
  for name in ("_load_fonts", "_patch_text_functions", "_patch_scissor_mode"):
    mocker.patch.object(app, name)
  app.init_window("test", 20)
  application.rl.set_target_fps.assert_called_once_with(paced)
  assert app.paced_fps == paced


@pytest.mark.parametrize("tici, fps, used", [(True, 20, True), (True, 60, False), (True, 0, False), (False, 20, False)])
def test_ui_uses_it_only_on_the_20_fps_screen_before_the_state_update(mocker, tici, fps, used):
  calls = mocker.Mock()
  for name in ("MainLayout", "MiciMainLayout", "make_renderer_realtime", "use_helper_cores", "pin_renderer", "gc"):
    mocker.patch.object(ui, name)
  mocker.patch.object(ui, "COMMA_HARDWARE", tici)
  mocker.patch.object(ui.messaging, "PubMaster")
  mocker.patch.object(ui, "ui_state", calls.state)
  mocker.patch.object(ui, "CameraPhase", return_value=calls.phase)
  mocker.patch.object(ui, "gui_app", mocker.Mock(target_fps=20, paced_fps=fps, render=lambda: iter([(True, 0.05, 0.01), (False, 0.05, 0.01)])))
  ui.main()
  names = [c[0] for c in calls.mock_calls]
  assert names == (["phase.update"] if used else []) + ["state.update"] * 2
