"""agnos20pnw: qcomgpsd shares the AT port with AGNOS 20's modem.py and the LPA through a flock.
It must not hang without a word when another process keeps that lock, and must say why the modem does not answer."""
import fcntl
import os
import threading

import openpilot.system.qcomgpsd.qcomgpsd as q


class FakeSerial:
  opened = 0

  def __init__(self, *a, **kw):
    FakeSerial.opened += 1
    self.lines = []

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


class TestWaitForModemIsLoud:
  def test_failures_are_logged_until_the_modem_answers(self, tmp_path, monkeypatch):
    port = tmp_path / "modem_at0"
    port.touch()
    monkeypatch.setattr(q, "AT_PORT", str(port))
    monkeypatch.setattr(q.time, "sleep", lambda s: None)
    replies = [RuntimeError("no reply"), RuntimeError("no reply"), "+QGPS: 0"]

    def fake_at_cmd(cmd):
      r = replies.pop(0)
      if isinstance(r, Exception):
        raise r
      return r
    monkeypatch.setattr(q, "at_cmd", fake_at_cmd)
    logged = []
    monkeypatch.setattr(q.cloudlog, "exception", lambda msg, *a, **kw: logged.append(msg))
    q.wait_for_modem()
    assert replies == []
    assert len(logged) == 2
