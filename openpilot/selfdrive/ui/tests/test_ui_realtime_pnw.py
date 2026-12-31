"""uiprio2pnw: only the ui renderer is realtime, pinned to core 1; its helper threads are neither.

Priorities are mocked (they need privileges). Core masks are the real ones of real threads."""
import gc
import os
import queue
import threading

import pytest

from openpilot.selfdrive.ui import ui
from openpilot.selfdrive.ui.lib import prime_state
from openpilot.selfdrive.ui.ui_state import HARDWARE, Device
from openpilot.system.ui.lib import helper_cores
from openpilot.system.ui.lib import wifi_manager
from openpilot.system.ui.lib.wifi_manager import WifiManager

RENDERER, HELPERS = {1}, {0, 1, 2, 3}


def mask_in_new_thread():
  out = []
  t = threading.Thread(target=lambda: out.append(os.sched_getaffinity(0)))
  t.start()
  t.join()
  return out[0]


@pytest.fixture
def device(mocker):
  before, setaffinity = os.sched_getaffinity(0), os.sched_setaffinity
  if not before >= set(range(6)):
    pytest.skip(f"needs cores 0-5 to show that the ui stays off core 5, has {sorted(before)}")
  mocker.patch.object(ui, "_pin_failed", False)
  mocker.patch.object(ui, "COMMA_HARDWARE", True)
  mocker.patch.object(helper_cores, "COMMA_HARDWARE", True)
  mocker.patch.object(ui, "MainLayout")
  mocker.patch.object(ui, "MiciMainLayout")
  mocker.patch.object(ui, "ui_state")
  mocker.patch.object(ui.messaging, "PubMaster")
  d = mocker.Mock(startup=[], frames=[], pins=[], pin_errors=0, on_frame=lambda i: None)
  mocker.patch.object(ui, "cloudlog", d.log)
  mocker.patch.object(helper_cores, "cloudlog", d.log)
  mocker.patch.object(ui.os, "sched_setscheduler", d.setscheduler)

  def set_mask(pid, cores):
    if cores == RENDERER:
      d.pins.append(d.setscheduler.called)
      if len(d.pins) <= d.pin_errors:
        raise OSError(22, "Invalid argument")
    setaffinity(pid, cores)
  mocker.patch.object(ui.os, "sched_setaffinity", set_mask)
  d.setaffinity = setaffinity

  def render():
    for i in range(5):
      d.frames.append(os.sched_getaffinity(0))
      d.on_frame(i)
      yield True, 0.05, 0.01
    d.frames.append(os.sched_getaffinity(0))
  init_window = lambda _: d.startup.extend([mask_in_new_thread(), d.setscheduler.called])  # noqa: E731
  mocker.patch.object(ui, "gui_app", mocker.Mock(init_window=init_window, render=render))
  yield d
  setaffinity(0, before)
  gc.enable()


def test_startup_threads_get_helper_cores_then_renderer_is_pinned_then_realtime(device):
  ui.main()
  assert device.startup == [HELPERS, False]
  device.setscheduler.assert_called_once()
  pid, policy, param = device.setscheduler.call_args.args
  assert (pid, policy, param.sched_priority) == (0, os.SCHED_FIFO | os.SCHED_RESET_ON_FORK, 51)
  assert device.frames == [RENDERER] * 6  # never core 5, never wider
  assert device.pins == [False]  # one pin, before realtime, and no affinity change on a normal frame
  device.log.exception.assert_not_called()


def test_core_is_never_offline_and_has_no_other_pinned_work():
  usb_interrupt, sensord, pandad, power_save = {0}, {2}, {3}, {4, 5, 6, 7}
  assert len(ui.RENDER_CORES) == 1
  assert not ui.RENDER_CORES & (usb_interrupt | sensord | pandad | power_save)


def test_priority_call_fails_still_pinned(device):
  device.setscheduler.side_effect = PermissionError(1, "Operation not permitted")
  ui.main()
  assert device.frames == [RENDERER] * 6
  device.log.exception.assert_called_once()


def test_pin_fails_not_realtime_and_logged_once(device):
  device.pin_errors = 100
  ui.main()
  device.setscheduler.assert_not_called()
  assert len(device.pins) == 6 and device.frames == [HELPERS] * 6
  device.log.exception.assert_called_once()


def test_render_loop_recovers_a_wrong_mask(device):
  device.on_frame = lambda i: device.setaffinity(0, HELPERS) if i == 2 else None
  ui.main()
  assert device.frames == [RENDERER] * 6 and len(device.pins) == 2


def test_new_pin_failure_after_a_recovery_is_logged_again(device):
  device.pin_errors = 1
  assert not ui.pin_renderer() and ui.pin_renderer()
  device.pin_errors = 100
  assert not ui.pin_renderer()
  assert device.log.exception.call_count == 2


def test_late_threads_move_themselves_and_not_the_renderer(device, mocker):
  masks = {}
  bright = threading.Event()

  def set_brightness(b):
    masks.update(brightness=(b, os.sched_getaffinity(0)))
    bright.set()
  mocker.patch.object(HARDWARE, "set_screen_brightness", set_brightness)
  prime = prime_state.PrimeState()
  mocker.patch.object(prime_state, "drop_realtime", lambda: masks.update(prime=os.sched_getaffinity(0)))
  prime.SLEEP_INTERVAL = 0.01
  dev = Device()
  dev._brightness_filter = mocker.Mock(update=lambda b: 42)
  dev._last_brightness = 0
  wifi = mocker.MagicMock(_active=True)
  wifi._scan_lock.__enter__ = lambda _: masks.update(wifi=os.sched_getaffinity(0))
  wifi._wifi_device = None

  device.setaffinity(0, RENDERER)
  dev._start_brightness_thread()
  dev._update_brightness()
  assert bright.wait(5)
  prime.start()
  prime.stop()
  # the queue of the WifiManager runs in one helper thread
  wifi._requests, ran = queue.Queue(), threading.Event()
  WifiManager._update_networks(wifi, block=False)
  wifi._requests.put(ran.set)
  wifi_manager._start_helper(lambda: WifiManager._handle_requests(wifi))
  assert ran.wait(5)
  assert masks == {"brightness": (42, HELPERS), "prime": HELPERS, "wifi": HELPERS}
  WifiManager._update_networks(wifi)  # in the caller's thread: must not widen it
  assert masks["wifi"] == os.sched_getaffinity(0) == RENDERER


def test_helper_core_failure_is_logged(device, mocker):
  mocker.patch.object(helper_cores.os, "sched_setaffinity", side_effect=OSError(22, "Invalid argument"))
  helper_cores.use_helper_cores()
  device.log.exception.assert_called_once()


def test_pc_is_untouched(device, mocker):
  mocker.patch.object(ui, "COMMA_HARDWARE", False)
  mocker.patch.object(helper_cores, "COMMA_HARDWARE", False)
  before = os.sched_getaffinity(0)
  ui.main()
  device.setscheduler.assert_not_called()
  assert not gc.isenabled()  # as before
  assert device.startup[0] == before and device.frames == [before] * 6
