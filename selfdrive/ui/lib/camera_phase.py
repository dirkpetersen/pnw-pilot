"""uiphase2pnw: keeps the end of each onroad drawing away from the start of the driving model and driver monitoring.

All three use the same graphics chip. See docs/pnw/UIPHASE2PNW.md."""
import time

import pyray as rl

from openpilot.common.swaglog import cloudlog

FPS = 20
PERIOD = 1000 / FPS  # ms, also the camera's
# ms from the camera frame (timestampEof) to the end of the drawing. Best is 30 to 38: in the early part, because long drawings end up to 10 ms later
TARGET = 32.0
BAND = 2.0  # ms, no correction inside
BAD = (42.0, 54.0)  # = -8 to +4 ms around the next camera frame
MAX_FRAME_AGE = 300.0  # ms, normal is about 84
LOG_DRAWINGS = 60 * FPS


class CameraPhase:
  """Corrects raylib's own wait with 19 or 21 fps for one drawing (+2.6 or -2.4 ms), so there is no second wait."""

  def __init__(self):
    self.fps = FPS
    self.failed = False
    self._reset_log()

  def _reset_log(self):
    self.locked = self.no_frame = self.bad = 0
    self.err_sum = 0.0

  def _set_fps(self, fps: int) -> None:
    if fps != self.fps:
      # raylib writes a log line for each change. application.py sets LOG_DEBUG
      rl.set_trace_log_level(rl.TraceLogLevel.LOG_WARNING)
      rl.set_target_fps(fps)
      rl.set_trace_log_level(rl.TraceLogLevel.LOG_DEBUG)
      self.fps = fps

  def _next_fps(self, eof_ns: int) -> int:
    # camerad stamps frames with CLOCK_BOOTTIME, which time.monotonic() is not
    age = (time.clock_gettime_ns(time.CLOCK_BOOTTIME) - eof_ns) * 1e-6
    if not 0 <= age < MAX_FRAME_AGE:
      self.no_frame += 1
      return FPS

    err = (age - TARGET + PERIOD / 2) % PERIOD - PERIOD / 2  # > 0: too late
    self.locked += 1
    self.err_sum += err
    self.bad += BAD[0] <= TARGET + err <= BAD[1]
    return FPS + 1 if err > BAND else FPS - 1 if err < -BAND else FPS

  def update(self, ui_state) -> None:
    """Call at the end of each drawing, before raylib waits. Never raises."""
    if self.failed:
      return
    try:
      if not ui_state.started:
        self._set_fps(FPS)
        self._reset_log()
        return

      self._set_fps(self._next_fps(ui_state.sm["roadCameraState"].timestampEof))

      if self.locked + self.no_frame >= LOG_DRAWINGS:
        mean = f"{TARGET + self.err_sum / self.locked:.1f}" if self.locked else "none"
        cloudlog.info(f"ui: drawing ends after the camera frame: mean {mean} ms, in the bad place {self.bad} of {self.locked}, " +
                      f"without a camera frame {self.no_frame}")
        self._reset_log()
    except Exception:
      self.failed = True
      cloudlog.exception("ui: drawing no longer follows the camera, fixed 20 fps until ui restarts")
      rl.set_target_fps(FPS)
      rl.set_trace_log_level(rl.TraceLogLevel.LOG_DEBUG)
