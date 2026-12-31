#!/usr/bin/env python3
import gc
import os
import sys
import time

from openpilot.cereal import messaging
from openpilot.common.hardware import COMMA_HARDWARE
from openpilot.common.swaglog import cloudlog
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.helper_cores import use_helper_cores
from openpilot.selfdrive.ui.layouts.main import MainLayout
from openpilot.selfdrive.ui.lib.camera_phase import FPS, CameraPhase
from openpilot.selfdrive.ui.mici.layouts.main import MiciMainLayout
from openpilot.selfdrive.ui.ui_state import ui_state

BIG_UI = gui_app.big_ui()
# uicore3pnw: not 0, where the USB controller's interrupt and its network and panda work run: at FIFO 51 we cut the USB network from 900 to 202 Mbit/s.
# 2: sensord, 3: pandad's SPI, 5: jetlink_shadowd, 4-7: controls and models, and offline in power save
RENDER_CORES = {1}
_pin_failed = False


def pin_renderer() -> bool:
  global _pin_failed
  try:
    os.sched_setaffinity(0, RENDER_CORES)
    _pin_failed = False
  except OSError:
    if not _pin_failed:  # the render loop retries on each frame
      cloudlog.exception(f"ui: renderer not pinned to {RENDER_CORES}, stays on {os.sched_getaffinity(0)} (at startup: no realtime priority either)")
    _pin_failed = True
  return not _pin_failed


def make_renderer_realtime() -> None:
  # pin first: at FIFO 51 on cores 0-3 we would delay USB (core 0), sensord (core 2) and the SPI thread of pandad (core 3).
  # RESET_ON_FORK: at our priority a helper could hold us off the CPU with the GPU driver lock held, which stalls the driving model
  if pin_renderer():
    try:
      os.sched_setscheduler(0, os.SCHED_FIFO | os.SCHED_RESET_ON_FORK, os.sched_param(51))
    except OSError:
      cloudlog.exception("ui: realtime priority not set, the renderer runs at normal priority")


def main():
  gc.disable()
  sys.setswitchinterval(0.001)  # a helper thread gives the GIL back to the renderer after 1 ms, not 5
  use_helper_cores()  # inherited by the threads that start with the window and the layouts

  gui_app.init_window("UI")
  if BIG_UI:
    MainLayout()
  else:
    MiciMainLayout()

  if COMMA_HARDWARE:
    make_renderer_realtime()

  # only where raylib itself waits for 20 fps (tizi), so not on mici or OFFSCREEN
  camera_phase = CameraPhase() if COMMA_HARDWARE and gui_app.paced_fps == FPS else None

  pm = messaging.PubMaster(['uiDebug'])
  for should_render, frame_time, cpu_time in gui_app.render():
    extra_start = time.monotonic()
    if should_render and camera_phase is not None:
      camera_phase.update(ui_state)
    ui_state.update()
    if should_render:
      # normally one read and no change: move back if something outside changed our mask
      if COMMA_HARDWARE and os.sched_getaffinity(0) != RENDER_CORES:
        pin_renderer()

      msg = messaging.new_message('uiDebug')
      msg.uiDebug.cpuTimeMillis = (cpu_time + time.monotonic() - extra_start) * 1000
      msg.uiDebug.frameTimeMillis = frame_time * 1000
      pm.send('uiDebug', msg)


if __name__ == "__main__":
  main()
