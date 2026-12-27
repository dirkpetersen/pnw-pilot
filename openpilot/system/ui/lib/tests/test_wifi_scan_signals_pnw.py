"""uiprio3pnw: the ui never subscribes to the WiFi scan signals (they stall the renderer). The scan thread reads the network
list while the panel is open. Connection signals always arrive and none is left waiting in a queue."""
import queue
import threading
from collections import deque
from contextlib import contextmanager
from types import SimpleNamespace

import pytest
from jeepney import DBusAddress, MessageType, new_signal

import openpilot.system.ui.lib.wifi_manager as wm_mod
from openpilot.system.ui.lib.wifi_manager import NM_DEVICE_IFACE, NM_SETTINGS_IFACE, NM_SETTINGS_PATH, NM_WIRELESS_IFACE, WifiManager

DEV = "/org/freedesktop/NetworkManager/Devices/3"
SCAN = new_signal(DBusAddress(DEV, interface="org.freedesktop.DBus.Properties"), "PropertiesChanged", "sa{sv}as",
                  (NM_WIRELESS_IFACE, {"AccessPoints": ("ao", ["/ap/1"]), "LastScan": ("x", 1)}, []))
STATE = new_signal(DBusAddress(DEV, interface=NM_DEVICE_IFACE), "StateChanged", "uuu", (100, 90, 0))
NEW = new_signal(DBusAddress(NM_SETTINGS_PATH, interface=NM_SETTINGS_IFACE), "NewConnection", "o", ("/new",))
REMOVED = new_signal(DBusAddress(NM_SETTINGS_PATH, interface=NM_SETTINGS_IFACE), "ConnectionRemoved", "o", ("/old",))


class Bus:
  """The bus and the ui's connection to it. The bus drops what no match rule asks for, the rest costs a parse in the ui."""
  def __init__(self, wm, signals):
    self.wm, self.signals = wm, deque(signals)
    self.matches, self.filters, self.parsed = [], [], []
    self.reply_type = MessageType.method_return
    self.timeouts = 0

  @contextmanager
  def filter(self, rule, bufsize):
    q = deque(maxlen=bufsize)
    self.filters.append((rule, q))
    yield q

  def _receive_one(self):
    while self.signals:
      msg = self.signals.popleft()
      if any(r.matches(msg) for r in self.matches):
        self.parsed.append(msg)
        for r, q in self.filters:
          if r.matches(msg):
            q.append(msg)
        return True
    return False

  def send_and_get_reply(self, msg):
    # like jeepney: signals that arrive before the reply go to the filter queues, the caller is not told
    if self.matches and self.filters:
      while self._receive_one():
        pass
    return SimpleNamespace(header=SimpleNamespace(message_type=self.reply_type))

  def recv_messages(self, timeout):
    if self._receive_one():
      return
    self.timeouts += 1
    if self.timeouts == 3:
      self.wm._exit = True
    raise TimeoutError


@pytest.fixture
def wm(mocker):
  m = WifiManager.__new__(WifiManager)
  m._exit, m._active, m._wifi_device = False, False, DEV
  m._handle_state_change, m._new_connection, m._connection_removed = mocker.Mock(), mocker.Mock(), mocker.Mock()
  yield m
  m._exit = True  # nothing for __del__ to stop


def monitor(wm, mocker, signals, reply_type=MessageType.method_return):
  wm._conn_monitor = bus = Bus(wm, signals)
  bus.reply_type = reply_type

  def add_match(rule):
    bus.matches.append(rule)
    return rule
  mocker.patch.object(wm_mod.message_bus, "AddMatch", add_match)
  wm._monitor_thread()
  return bus


@pytest.mark.parametrize("active", [False, True])
def test_scan_signals_are_never_parsed_and_all_others_are_handled(wm, mocker, active):
  wm._active = active
  bus = monitor(wm, mocker, [SCAN] * 20 + [STATE, NEW] + [SCAN] * 20 + [REMOVED])
  assert bus.parsed == [STATE, NEW, REMOVED]
  wm._handle_state_change.assert_called_once_with(100, 90, 0)
  wm._new_connection.assert_called_once_with("/new")
  wm._connection_removed.assert_called_once_with("/old")


def test_signals_that_arrive_during_a_handler_call_are_not_stranded(wm, mocker):
  wm._handle_state_change.side_effect = lambda *_: wm._conn_monitor.send_and_get_reply(None)
  bus = monitor(wm, mocker, [STATE, NEW, REMOVED])
  assert bus.parsed == [STATE, NEW, REMOVED]
  wm._new_connection.assert_called_once_with("/new")
  wm._connection_removed.assert_called_once_with("/old")


def test_connection_signals_go_before_the_next_state_change_without_a_wait(wm, mocker):
  order = []

  def on_state(*_):
    order.append(("state", wm._conn_monitor.timeouts))
    wm._conn_monitor.send_and_get_reply(None)  # the rest arrives during this call
  wm._handle_state_change.side_effect = on_state
  wm._new_connection.side_effect = lambda _: order.append(("new", wm._conn_monitor.timeouts))
  wm._connection_removed.side_effect = lambda _: order.append(("removed", wm._conn_monitor.timeouts))
  monitor(wm, mocker, [STATE, STATE, STATE, NEW, REMOVED])
  assert order == [("state", 0), ("removed", 0), ("new", 0), ("state", 0), ("state", 0)]


def test_each_failed_subscription_is_logged(wm, mocker):
  log = mocker.patch.object(wm_mod, "cloudlog")
  monitor(wm, mocker, [], reply_type=MessageType.error)
  assert log.error.call_count == 3


def test_monitor_death_is_logged(wm, mocker):
  log = mocker.patch.object(wm_mod, "cloudlog")
  wm._handle_state_change.side_effect = ConnectionResetError
  monitor(wm, mocker, [STATE])
  log.exception.assert_called_once()


@pytest.fixture
def scan(wm, mocker):
  """Runs the scan thread's loop on a fake clock, returns the (time, thing) calls. at: {time: action}"""
  def _scan(seconds, at=None, update=None):
    now, calls, at = [100.0], [], dict(at or {})

    def sleep(dt):
      now[0] += dt
      if now[0] - 100 in at:
        at.pop(now[0] - 100)()
      wm._exit = now[0] - 100 >= seconds

    def update_networks(block=True):
      calls.append((now[0] - 100, "list" if block else "list, own thread"))
      if update is not None and block:
        now[0] += update() or 0
    mocker.patch.object(wm_mod, "time", SimpleNamespace(monotonic=lambda: now[0], sleep=sleep))
    wm._last_network_scan = 0.0
    wm._update_networks = update_networks
    wm._request_scan = lambda: calls.append((now[0] - 100, "scan"))
    wm._init_wifi_state = mocker.Mock()
    wm._network_scanner()
    return calls
  return _scan


def test_closed_panel_does_not_scan_or_read(scan):
  assert scan(30) == []


def test_open_panel_lists_once_at_once_then_after_each_scan(scan, wm):
  calls = scan(13, at={2: lambda: wm.set_active(True)})
  assert calls == [(2, "list, own thread"), (2, "scan"), (7.5, "list"), (7.5, "scan")]


def test_reopened_panel_does_not_read_twice(scan, wm):
  wm._active = True
  calls = scan(21, at={1: lambda: wm.set_active(False), 20: lambda: wm.set_active(True)})
  assert calls == [(0, "list"), (0, "scan"), (20, "list, own thread"), (20, "scan")]


def test_always_active_setup_screen_lists_from_the_start(scan, wm):
  wm._active = True
  assert scan(6) == [(0, "list"), (0, "scan"), (5.5, "list"), (5.5, "scan")]


def test_slow_read_leaves_a_full_period_after_the_scan_request(scan, wm):
  wm._active = True
  assert scan(20, update=lambda: 6) == [(0, "list"), (6, "scan"), (11.5, "list"), (17.5, "scan")]


def test_close_during_the_read_sends_no_scan(scan, wm):
  wm._active = True
  assert scan(10, update=lambda: wm.set_active(False)) == [(0, "list")]


def test_failed_read_is_logged_and_the_scan_thread_goes_on(scan, wm, mocker):
  log = mocker.patch.object(wm_mod, "cloudlog")
  wm._active = True
  calls = scan(6, update=mocker.Mock(side_effect=IndexError))
  assert calls == [(0, "list"), (5.5, "list")] and log.exception.call_count == 2


def test_close_while_waiting_for_the_scan_lock_reads_nothing(wm, mocker):
  class Lock:
    def __enter__(self):
      wm._active = False

    def __exit__(self, *_):
      pass
  wm._active, wm._scan_lock, wm._router_main = True, Lock(), mocker.Mock()
  wm._update_networks()
  wm._router_main.send_and_get_reply.assert_not_called()


@pytest.mark.parametrize("start", [
  lambda wm: wm._init_wifi_state(block=False),
  lambda wm: wm.connect_to_network("x", ""),
  lambda wm: wm.forget_connection("x"),
  lambda wm: wm.activate_connection("x"),
  lambda wm: wm.set_tethering_password("x"),
  lambda wm: wm.set_tethering_active(False),
  lambda wm: wm.set_current_network_metered(wm_mod.MeteredType.NO),
])
def test_requests_of_the_renderer_wait_for_the_request_thread(wm, mocker, start):
  mocker.patch.object(wm_mod, "Params", None)
  mocker.patch.object(WifiManager, "_record_manual_pick")
  thread = mocker.patch.object(wm_mod.threading, "Thread")
  wm._user_epoch, wm._requests = 0, queue.Queue()
  start(wm)
  assert wm._requests.qsize() == 1 and not thread.called


def test_threads_of_the_renderer_use_the_helper_cores(mocker):
  thread = mocker.patch.object(wm_mod.threading, "Thread")
  cores = mocker.patch.object(wm_mod, "use_helper_cores", side_effect=InterruptedError)  # stops before the work
  work = mocker.Mock()
  wm_mod._start_helper(work)
  with pytest.raises(InterruptedError):
    thread.call_args.kwargs["target"]()
  cores.assert_called_once_with()
  work.assert_not_called()


def test_opening_the_panel_reads_off_the_render_thread(wm, mocker):
  readers = []

  def read(_):
    readers.append(1)
    return SimpleNamespace(header=SimpleNamespace(message_type=MessageType.error))  # ends the read here
  wm._scan_lock, wm._router_main = threading.Lock(), SimpleNamespace(send_and_get_reply=read)
  wm._init_wifi_state = mocker.Mock()
  wm._requests = queue.Queue()
  wm.set_active(True)
  assert readers == [], "read on the render thread"
  wm._requests.get_nowait()()
  assert len(readers) == 1
  wm._init_wifi_state.assert_called_once_with(block=False)
