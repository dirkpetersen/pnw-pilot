"""uiphase2pnw: keeps the end of each onroad drawing away from the start of the driving model and driver monitoring.

All three use the same graphics chip. See docs/pnw/UIPHASE2PNW.md."""
import sys
import time
from contextlib import suppress

import raylib_nb as rl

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
    self.last_eof = 0
    self._reset_log()

  def _reset_log(self):
    self.locked = self.no_frame = self.wrong_age = self.bad = 0
    self.err_sum = self.rejected_age = 0.0

  def _set_fps(self, fps: int) -> None:
    if fps != self.fps:
      # raylib writes a log line for each change. application.py sets LOG_DEBUG
      rl.set_trace_log_level(rl.TraceLogLevel.LOG_WARNING)
      try:
        rl.set_target_fps(fps)
      finally:
        rl.set_trace_log_level(rl.TraceLogLevel.LOG_DEBUG)
      self.fps = fps

  def _next_fps(self, eof_ns: int) -> int:
    # camerad stamps frames with CLOCK_BOOTTIME, which time.monotonic() is not
    age = (time.clock_gettime_ns(time.CLOCK_BOOTTIME) - eof_ns) * 1e-6
    new, self.last_eof = eof_ns != self.last_eof, eof_ns
    if not 0 <= age < MAX_FRAME_AGE:
      # frames come, but with a time we cannot use: another clock?
      self.wrong_age += new
      self.no_frame += not new
      self.rejected_age = age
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

      self._set_fps(self._next_fps(ui_state.sm["narrowRoadCameraState"].timestampEof))

      if self.locked + self.no_frame + self.wrong_age >= LOG_DRAWINGS:
        detail = f"no new camera frame {self.no_frame}, wrong age {self.wrong_age}, last rejected age {self.rejected_age:.0f} ms"
        # uiDebug.logMonoTime is CLOCK_MONOTONIC: this makes it comparable with the camera's time in a drive log
        detail += f", boot clock ahead by {(time.clock_gettime_ns(time.CLOCK_BOOTTIME) - time.clock_gettime_ns(time.CLOCK_MONOTONIC)) * 1e-6:.1f} ms"
        if self.locked:
          cloudlog.info(f"ui: drawing ends after the camera frame: mean {TARGET + self.err_sum / self.locked:.1f} ms, " +
                        f"in the bad place {self.bad} of {self.locked}, {detail}")
        else:
          cloudlog.warning(f"ui: drawing does not follow the camera, no usable camera time for a minute: {detail}")
        self._reset_log()
    except Exception:
      self.failed = True
      cleanup = "ok"
      try:
        rl.set_target_fps(FPS)
      except Exception as e:
        cleanup = repr(e)
      try:
        cloudlog.exception(f"ui: drawing no longer follows the camera, fixed 20 fps until ui restarts (set 20 fps: {cleanup})")
      except Exception as e:
        with suppress(Exception):  # the log itself failed, stderr is the last place
          print(f"ui: camera_phase failed and could not log it: {e!r}", file=sys.stderr)
