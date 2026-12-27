"""agnos20pnw: qcomgpsd shares the AT port with AGNOS 20's modem.py and the LPA through a flock.
It must not hang without a word when another process keeps that lock, and must say why the modem does not answer."""
import fcntl
import inspect
import os
import sys
import threading

import openpilot.system.qcomgpsd.qcomgpsd as q


WRITABLE_FD = os.open(os.devnull, os.O_WRONLY)


class FakeSerial:
  opened = 0

  def __init__(self, *a, **kw):
    FakeSerial.opened += 1
    self.lines = []
    self.fd = WRITABLE_FD

  def __enter__(self):
    return self

  def __exit__(self, *a):
    return False

  def reset_input_buffer(self):
    pass

  def write(self, data):
    self.lines = [b"+QGPS: 1\r\n", b"OK\r\n"]

  def readline(self):
    return self.lines.pop(0) if self.lines else b""


def _hold_lock(path):
  fd = os.open(path, os.O_CREAT | os.O_RDWR, 0o666)
  fcntl.flock(fd, fcntl.LOCK_EX)
  return fd


def _run_in_thread(fn):
  result = {}

  def target():
    try:
      result["value"] = fn()
    except Exception as e:
      result["error"] = e
  t = threading.Thread(target=target, daemon=True)
  t.start()
  t.join(5)
  assert not t.is_alive(), "at_cmd is still blocked on the AT port lock"
  return result


class TestAtLockTimeout:
  def test_lock_never_released_raises_and_logs(self, tmp_path, monkeypatch):
    lock = str(tmp_path / "modem.lock")
    monkeypatch.setattr(q, "AT_LOCK", lock)
    monkeypatch.setattr(q, "AT_LOCK_TIMEOUT", 0.3)
    monkeypatch.setattr(q, "Serial", FakeSerial)
    errors = []
    monkeypatch.setattr(q.cloudlog, "error", lambda msg, *a, **kw: errors.append(msg))
    FakeSerial.opened = 0
    fd = _hold_lock(lock)
    try:
      result = _run_in_thread(lambda: q.at_cmd.__wrapped__("AT+QGPS?"))  # one try, without the retry wrapper
    finally:
      os.close(fd)
    assert isinstance(result.get("error"), TimeoutError)
    assert FakeSerial.opened == 0, "the port must not be used without the lock"
    assert len(errors) == 1 and "modem.lock" in errors[0]

  def test_lock_released_in_time_is_taken(self, tmp_path, monkeypatch):
    lock = str(tmp_path / "modem.lock")
    monkeypatch.setattr(q, "AT_LOCK", lock)
    monkeypatch.setattr(q, "Serial", FakeSerial)
    fd = _hold_lock(lock)
    threading.Timer(0.2, os.close, args=(fd,)).start()
    result = _run_in_thread(lambda: q.at_cmd.__wrapped__("AT+QGPS?"))
    assert result == {"value": "+QGPS: 1"}


class TestLockAfterUse:
  def test_lock_is_free_after_a_command(self, tmp_path, monkeypatch):
    lock = str(tmp_path / "modem.lock")
    monkeypatch.setattr(q, "AT_LOCK", lock)
    monkeypatch.setattr(q, "Serial", FakeSerial)
    assert q.at_cmd.__wrapped__("AT+QGPS?") == "+QGPS: 1"
    fd = os.open(lock, os.O_RDWR)
    try:
      fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)  # raises BlockingIOError if at_cmd kept it
    finally:
      os.close(fd)
    assert q._at_lock_file is None

  def test_signal_handler_can_send_while_a_command_is_interrupted(self, tmp_path, monkeypatch):
    """cleanup() runs on top of an interrupted at_cmd(); its teardown at_cmd() must not wait on that call's lock."""
    lock = str(tmp_path / "modem.lock")
    monkeypatch.setattr(q, "AT_LOCK", lock)
    monkeypatch.setattr(q, "AT_LOCK_TIMEOUT", 0.3)
    nested = []

    class InterruptedSerial(FakeSerial):
      def write(self, data):
        if not nested:  # the "signal" arrives while the outer command holds the lock
          nested.append(None)
          q.release_interrupted_at_lock()
          nested[0] = q.at_cmd.__wrapped__("AT+QGPSEND")
        super().write(data)
    monkeypatch.setattr(q, "Serial", InterruptedSerial)
    result = _run_in_thread(lambda: q.at_cmd.__wrapped__("AT+QGPS?"))
    assert "error" not in result, result
    assert nested == ["+QGPS: 1"]


class TestErrorRepliesAreLogged:
  def test_error_reply_logged_once_per_change(self, tmp_path, monkeypatch):
    monkeypatch.setattr(q, "AT_LOCK", str(tmp_path / "modem.lock"))
    monkeypatch.setattr(q, "_last_at_error", None)
    replies = []

    class ReplySerial(FakeSerial):
      def write(self, data):
        self.lines = [replies.pop(0)]
    monkeypatch.setattr(q, "Serial", ReplySerial)
    warnings = []
    monkeypatch.setattr(q.cloudlog, "warning", lambda msg, *a, **kw: warnings.append(msg))
    replies.extend([b"+CME ERROR: 505\r\n", b"+CME ERROR: 505\r\n", b"ERROR\r\n", b"OK\r\n", b"ERROR\r\n"])
    for _ in range(5):
      assert q.at_cmd.__wrapped__("AT+QGPS=1") == ""
    assert warnings == ["qcomgpsd: AT+QGPS=1 -> +CME ERROR: 505", "qcomgpsd: AT+QGPS=1 -> ERROR", "qcomgpsd: AT+QGPS=1 -> ERROR"]


class TestXtraTime:
  def _run(self, tmp_path, monkeypatch, reply):
    monkeypatch.setattr(q, "AT_LOCK", str(tmp_path / "modem.lock"))
    monkeypatch.setattr(q, "_last_at_error", None)
    sent = []

    class ReplySerial(FakeSerial):
      def write(self, data):
        sent.append(data)
        self.lines = [reply]
    monkeypatch.setattr(q, "Serial", ReplySerial)
    ok = q.inject_xtra_time(q.at_cmd.__wrapped__)
    assert len(sent) == 1 and sent[0].startswith(b"AT+QGPSXTRATIME=0,")
    return ok

  def test_accepted(self, tmp_path, monkeypatch):
    assert self._run(tmp_path, monkeypatch, b"OK\r\n") is True

  def test_rejected_is_not_reported_as_injected(self, tmp_path, monkeypatch):
    assert self._run(tmp_path, monkeypatch, b"+CME ERROR: 504\r\n") is False


class TestWaitForModemIsLoud:
  def _setup(self, tmp_path, monkeypatch, replies):
    port = tmp_path / "modem_at0"
    port.touch()
    monkeypatch.setattr(q, "AT_PORT", str(port))
    monkeypatch.setattr(q.time, "sleep", lambda s: None)

    def one_try(cmd):
      r = replies.pop(0)
      if isinstance(r, Exception):
        raise r
      return r

    def with_retry(cmd):  # what @retry raises: the real reason is gone
      try:
        return one_try(cmd)
      except Exception:
        raise Exception("at_cmd failed after retry") from None
    with_retry.__wrapped__ = one_try
    monkeypatch.setattr(q, "at_cmd", with_retry)
    logged = []
    monkeypatch.setattr(q.cloudlog, "exception", lambda msg, *a, **kw: logged.append(repr(sys.exc_info()[1])))
    return logged

  def test_each_new_reason_is_logged_with_the_real_error(self, tmp_path, monkeypatch):
    replies = [PermissionError("modem_at0"), PermissionError("modem_at0"), RuntimeError("AT command timeout"), "+QGPS: 0"]
    logged = self._setup(tmp_path, monkeypatch, replies)
    q.wait_for_modem()
    assert replies == []
    assert logged == [repr(PermissionError("modem_at0")), repr(RuntimeError("AT command timeout"))]

  def test_port_missing_is_an_error_after_a_while(self, tmp_path, monkeypatch):
    port = tmp_path / "modem_at0"
    monkeypatch.setattr(q, "AT_PORT", str(port))
    clock = iter(range(0, 1000, 10))  # 10 s per loop
    monkeypatch.setattr(q.time, "monotonic", lambda: next(clock))
    sleeps = []
    monkeypatch.setattr(q.time, "sleep", lambda s: sleeps.append(s) or (len(sleeps) == 12 and port.touch()))
    monkeypatch.setattr(q, "at_cmd", type("R", (), {"__wrapped__": staticmethod(lambda cmd: "+QGPS: 1")}))
    errors = []
    monkeypatch.setattr(q.cloudlog, "error", lambda msg, *a, **kw: errors.append(msg))
    q.wait_for_modem()
    assert len(errors) == 1 and "missing" in errors[0], errors

  def test_reply_without_qgps_is_logged_once(self, tmp_path, monkeypatch):
    replies = ["", "", "+QGPS: 1"]
    self._setup(tmp_path, monkeypatch, replies)
    errors = []
    monkeypatch.setattr(q.cloudlog, "error", lambda msg, *a, **kw: errors.append(msg))
    q.wait_for_modem()
    assert replies == [] and len(errors) == 1 and "without +QGPS" in errors[0]


class TestAtReplyLimits:
  def test_endless_urcs_end_the_command_and_free_the_lock(self, tmp_path, monkeypatch):
    lock = str(tmp_path / "modem.lock")
    monkeypatch.setattr(q, "AT_LOCK", lock)
    monkeypatch.setattr(q, "AT_REPLY_TIMEOUT", 0.2)

    class UrcSerial(FakeSerial):
      def readline(self):
        return b"+CEREG: 1,\"6F01\",\"1A2B3C4\",7\r\n"  # never OK
    monkeypatch.setattr(q, "Serial", UrcSerial)
    result = _run_in_thread(lambda: q.at_cmd.__wrapped__("AT+QGPS?"))
    assert isinstance(result.get("error"), RuntimeError) and "no OK/ERROR" in str(result["error"])
    fd = os.open(lock, os.O_RDWR)
    try:
      fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    finally:
      os.close(fd)

  def test_a_port_that_takes_no_data_ends_the_command_and_frees_the_lock(self, tmp_path, monkeypatch):
    lock = str(tmp_path / "modem.lock")
    monkeypatch.setattr(q, "AT_LOCK", lock)
    monkeypatch.setattr(q, "AT_WRITE_TIMEOUT", 0.2)
    r, w = os.pipe()
    os.set_blocking(w, False)
    try:
      while True:
        os.write(w, b"x" * 65536)
    except BlockingIOError:
      pass  # full: never writable again

    class StuckSerial(FakeSerial):
      def __init__(self, *a, **kw):
        super().__init__()
        self.fd = w

      def write(self, data):
        raise AssertionError("must not write to a port that is not ready")
    monkeypatch.setattr(q, "Serial", StuckSerial)
    result = _run_in_thread(lambda: q.at_cmd.__wrapped__("AT+QGPS?"))
    os.close(r)
    os.close(w)
    assert isinstance(result.get("error"), TimeoutError) and "takes no data" in str(result["error"])
    fd = os.open(lock, os.O_RDWR)
    try:
      fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    finally:
      os.close(fd)

  def test_the_real_serial_class_has_what_at_cmd_uses(self):
    params = inspect.signature(q.Serial.__init__).parameters
    assert {"baudrate", "timeout"} <= set(params)
    for name in ("fd", "reset_input_buffer", "write", "readline", "__enter__", "__exit__"):
      assert hasattr(q.Serial, name), name
