"""agnos20pnw: modem_pnw.py lets AGNOS 20's modem.py dial on packet-domain registration (LTE-only carriers),
and `modem_pnw.py --install` points modem.service at it (from launch_chffrplus.sh, before manager).

A small fake stands in for /usr/comma/modem.py: same names and the same CREG/CGREG queries in _do_searching."""
import os
import subprocess
import sys
import textwrap

import pytest

from openpilot.common.hardware.comma import modem_pnw

FAKE_STOCK = textwrap.dedent('''
  import logging
  from enum import Enum

  class State(Enum):
    INITIALIZING = "INITIALIZING"
    SEARCHING = "SEARCHING"
    CONNECTING = "CONNECTING"

  class Modem:
    def __init__(self):
      self._roaming_allowed = True
      self.S = {"registration": "unknown"}
      self.answers = {}
      self.roaming_param = True

    def _atv(self, cmd, pfx):
      return self.answers.get(cmd)

    @staticmethod
    def _parse_reg(v):
      try:
        return {0: "not_registered", 1: "home", 2: "searching", 3: "denied", 4: "unknown", 5: "roaming"}.get(
          int(v.split(",")[1].strip('"')), "unknown")
      except (ValueError, IndexError):
        return "unknown"

    def _publish_state(self, **kw):
      self.S.update(kw)

    def _searching_idle(self):
      return State.SEARCHING

    def _is_roaming_allowed(self):
      return self.roaming_param

    def _do_searching(self):  # the AGNOS 20.8 logic
      self._roaming_allowed = self._is_roaming_allowed()
      v = self._atv("AT+CREG?", "+CREG:")
      if not v:
        return self._searching_idle()
      reg = self._parse_reg(v)
      greg = self._parse_reg(self._atv("AT+CGREG?", "+CGREG:") or "")
      if reg == "roaming" and not self._roaming_allowed:
        self._publish_state(registration=reg)
        return State.SEARCHING
      if reg in ("home", "roaming") and greg in ("home", "roaming"):
        self._publish_state(registration=reg)
        return State.CONNECTING
      if reg != self.S.get("registration"):
        self._publish_state(registration=reg)
      return self._searching_idle()

  def main():
    # configured in main(), not at import: the worst case for a wrapper that logs before main()
    logging.basicConfig(level=logging.INFO, format="%(levelname)s modem: %(message)s")
    Modem()._do_searching()
    logging.info("route set up for 10.0.0.2")
''')

# the real AGNOS 20.8 modem.py, if this machine has the audit copy (agnos-builder 65b6cbf)
REAL_STOCK = os.path.expanduser("~/mnt/d/TEMP/comma/agnos20/audit/agnos-builder/userspace/root/usr/comma/modem.py")


@pytest.fixture
def stock_path(tmp_path):
  p = tmp_path / "modem.py"
  p.write_text(FAKE_STOCK)
  return str(p)


@pytest.fixture
def stock(stock_path):
  return modem_pnw.load_stock(stock_path)


def idle(m):
  m._searching_idle = lambda: "IDLE"  # see that the decision went through stock's _searching_idle()
  return m


def modem(stock, creg, cgreg, cereg=None, roaming=True, prior="unknown"):
  m = stock.Modem()
  m.roaming_param = roaming
  m._roaming_allowed = roaming
  m.S["registration"] = prior
  m.answers = {"AT+CREG?": creg, "AT+CGREG?": cgreg, "AT+CEREG?": cereg}
  return m


class TestPatchedSearching:
  def test_lte_only_cs_denied_ps_home_connects(self, stock):
    assert modem_pnw.patch(stock)
    m = modem(stock, "2,3", "2,1,\"6F01\",\"1A2B3C4\",7")  # measured 2026-12-20, US Mobile on Verizon
    assert m._do_searching() == stock.State.CONNECTING
    assert m.S["registration"] == "home"

  def test_stock_stays_searching_on_lte_only(self, stock):
    # the bug: unpatched stock never dials on this network
    assert stock.Modem._do_searching(modem(stock, "2,3", "2,1")) == stock.State.SEARCHING

  def test_cs_denied_ps_denied_stays_searching(self, stock):
    assert modem_pnw.patch(stock)
    m = modem(stock, "2,3", "2,3", "0,3")
    assert m._do_searching() == stock.State.SEARCHING
    assert m.S["registration"] == "denied"

  def test_cereg_alone_is_enough(self, stock):
    assert modem_pnw.patch(stock)
    assert modem(stock, "2,3", "2,2", "0,1")._do_searching() == stock.State.CONNECTING

  def test_ps_roaming_not_allowed_waits(self, stock):
    assert modem_pnw.patch(stock)
    m = idle(modem(stock, "2,3", "2,5", roaming=False))
    assert m._do_searching() == "IDLE"
    assert m.S["registration"] == "roaming"

  def test_ps_roaming_allowed_connects(self, stock):
    assert modem_pnw.patch(stock)
    assert modem(stock, "2,3", "2,5", roaming=True)._do_searching() == stock.State.CONNECTING

  @pytest.mark.parametrize("creg,cgreg,cereg", [(None, "2,1", "0,1"), ("2,3", None, None), ("2,3", "2,4", None),
                                                ("2,3", None, "0,4"), ("2,2", "2,2", None)])
  def test_no_at_answer_keeps_prior_registration(self, stock, creg, cgreg, cereg):
    # any PS query unanswered while PS is not registered: no result, the published value stays
    assert modem_pnw.patch(stock)
    m = idle(modem(stock, creg, cgreg, cereg, prior="home"))
    assert m._do_searching() == "IDLE"
    assert m.S["registration"] == "home"

  def test_unregistered_publishes_cereg_over_unknown_cgreg(self, stock):
    # LTE-only dead zone: CGREG unknown, CEREG searching -> "searching" (the LTE guard reads it as no coverage)
    assert modem_pnw.patch(stock)
    m = idle(modem(stock, "2,3", "2,4", "0,2", prior="home"))
    assert m._do_searching() == "IDLE"
    assert m.S["registration"] == "searching"

  def test_unregistered_unknown_cereg_uses_cgreg(self, stock):
    assert modem_pnw.patch(stock)
    m = modem(stock, "2,0", "2,2", "0,4", prior="home")
    assert m._do_searching() == stock.State.SEARCHING
    assert m.S["registration"] == "searching"


# CS registered (home 1 / roaming 5): the patched code must do exactly what stock does (Fable review, round 4)
CS_REGISTERED_ROWS = [  # creg, cgreg, cereg, roaming allowed
  ("2,5", "2,1", "0,1", False),  # CS roaming, PS home, roaming off: stock stays SEARCHING (no new cost exposure)
  ("2,1", "2,5", "0,5", False),  # CS home, PS roaming, roaming off: stock CONNECTING
  ("2,1", "2,1", "0,5", False),
  ("2,1", "2,2", "0,2", False),  # CS home, PS searching: stock publishes "home" and waits
  ("2,5", "2,5", "0,5", True),
  ("2,1", None, None, True),     # CGREG unanswered: stock reads it as not registered
  ("2,5", "2,3", "0,3", True),
]


def run_both(load, row):
  creg, cgreg, cereg, roaming = row
  out = []
  for patched in (False, True):
    mod = load()
    if patched:
      assert modem_pnw.patch(mod)
    m = mod.Modem()
    m._roaming_allowed = roaming
    m._is_roaming_allowed = lambda r=roaming: r
    m.S["registration"] = "unknown"
    answers = {"AT+CREG?": creg, "AT+CGREG?": cgreg, "AT+CEREG?": cereg}
    m._atv = lambda cmd, pfx, a=answers: a.get(cmd)
    m._publish_state = lambda m=m, **kw: m.S.update(kw)
    out.append((m._do_searching().value, m.S["registration"]))
  return out


@pytest.mark.parametrize("row", CS_REGISTERED_ROWS)
def test_cs_registered_is_exactly_stock(stock_path, row):
  stock_res, patched_res = run_both(lambda: modem_pnw.load_stock(stock_path), row)
  assert patched_res == stock_res


@pytest.mark.skipif(not os.path.isfile(REAL_STOCK), reason="no local copy of AGNOS 20.8 modem.py")
@pytest.mark.parametrize("row", CS_REGISTERED_ROWS)
def test_cs_registered_is_exactly_real_stock(row):
  stock_res, patched_res = run_both(lambda: modem_pnw.load_stock(REAL_STOCK), row)
  assert patched_res == stock_res


def test_fake_stock_roaming_rows_as_fable_measured(stock_path):
  # the table in the round-4 review, measured on the real 20.8 modem.py: the fake must agree, or the test above is hollow
  assert run_both(lambda: modem_pnw.load_stock(stock_path), CS_REGISTERED_ROWS[0])[0] == ("SEARCHING", "roaming")
  assert run_both(lambda: modem_pnw.load_stock(stock_path), CS_REGISTERED_ROWS[1])[0] == ("CONNECTING", "home")


class TestStockFallback:
  def test_missing_method_runs_stock(self, stock, capsys):
    del stock.Modem._searching_idle
    orig = stock.Modem._do_searching
    assert not modem_pnw.patch(stock)
    assert stock.Modem._do_searching is orig
    assert "running STOCK modem.py" in capsys.readouterr().err

  def test_changed_searching_runs_stock(self, stock, capsys):
    stock.Modem._do_searching = lambda self: stock.State.SEARCHING  # no CREG/CGREG query any more
    assert not modem_pnw.patch(stock)
    assert "running STOCK modem.py" in capsys.readouterr().err

  def test_missing_state_runs_stock(self, stock, capsys):
    del stock.State
    assert not modem_pnw.patch(stock)
    assert "running STOCK modem.py" in capsys.readouterr().err

  @pytest.mark.parametrize("attr", ["S", "_roaming_allowed"])
  def test_renamed_instance_attribute_runs_stock(self, stock, capsys, attr):
    init = stock.Modem.__init__

    def renamed(self):
      init(self)
      delattr(self, attr)
    stock.Modem.__init__ = renamed
    orig = stock.Modem._do_searching
    assert not modem_pnw.patch(stock)
    assert stock.Modem._do_searching is orig
    assert "running STOCK modem.py" in capsys.readouterr().err

  @pytest.mark.skipif(not os.path.isfile(REAL_STOCK), reason="no local copy of AGNOS 20.8 modem.py")
  def test_real_agnos_modem_py_patches(self):
    assert modem_pnw.patch(modem_pnw.load_stock(REAL_STOCK))


def test_stock_info_logs_survive_the_wrapper(stock_path):
  # a fresh interpreter, no pytest log handler: lte_guard needs modem.py's INFO "route set up for" in the journal
  code = ("import sys; sys.argv = ['modem_pnw.py']; from openpilot.common.hardware.comma import modem_pnw as w; " +
          f"w.STOCK_PATH = {stock_path!r}; w.main()")
  r = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=30)
  assert r.returncode == 0, r.stderr
  assert "modem_pnw: patched _do_searching" in r.stderr
  assert "INFO modem: route set up for 10.0.0.2" in r.stderr


START_LIMIT = ("failed", "failed", "start-limit-hit", "0")
CRASHED = ("activating", "auto-restart", "exit-code", "0")


class FakeSystemd:
  """mkdir/tee/mv act on real files; daemon-reload loads the drop-in; (try-)restart reruns the service.
  `after_restart` is the (ActiveState, SubState, Result, pid) a restart leads to (a crashing wrapper: auto-restart)."""
  RUNNING = ("active", "running", "success", "42")
  PARKED = ("inactive", "dead", "success", "0")

  def __init__(self, dropin, stock="/usr/bin/python3 -u /usr/comma/modem.py"):
    self.dropin, self.calls, self.fail, self.timeout = dropin, [], set(), set()
    self.stock = self.loaded = self.running = stock
    self.state, self.pending = self.RUNNING, []
    self.after_restart = [self.RUNNING]  # one entry per restart; the last one repeats

  def _exec(self):
    try:
      with open(self.dropin) as f:
        return f.read().rsplit("ExecStart=", 1)[1].strip()
    except FileNotFoundError:
      return self.stock

  def _restart(self):
    self.running = self.loaded
    nxt = self.after_restart.pop(0) if len(self.after_restart) > 1 else self.after_restart[0]
    # a list = what successive `systemctl show` calls see (e.g. active at exec, then crashed)
    self.state, self.pending = (nxt[0], list(nxt[1:])) if isinstance(nxt, list) else (nxt, [])

  def run(self, cmd, stdin=None, timeout=10):
    self.calls.append(cmd)
    assert cmd[0] == "sudo", cmd  # everything as root, systemctl show too (PID 1, no D-Bus)
    verb = cmd[2] if cmd[1] == "systemctl" else cmd[1]
    if verb == "show":
      a, sub, res, pid = self.state
      if self.pending:
        self.state = self.pending.pop(0)
      out = f"ExecStart={{ path=/usr/bin/python3 ; argv[]={self.loaded} ; }}\nActiveState={a}\nSubState={sub}\n" + \
            f"Result={res}\nExecMainPID={pid}\n"
      return subprocess.CompletedProcess(cmd, 0, out, "")
    if verb in self.timeout:
      if verb in ("try-restart", "restart"):
        self._restart()  # systemd finishes the job after the caller gave up
      elif verb == "reset-failed" and self.state[0] == "failed":
        self.state = self.PARKED
      raise subprocess.TimeoutExpired(cmd, timeout)
    if verb in self.fail:
      return subprocess.CompletedProcess(cmd, 1, "", "denied")
    if verb == "restart" and self.state[2] == "start-limit-hit":
      return subprocess.CompletedProcess(cmd, 1, "", "Start request repeated too quickly.")
    if verb == "reset-failed" and self.state[0] == "failed":
      self.state = self.PARKED
    if verb == "mkdir":
      os.makedirs(cmd[-1], exist_ok=True)
    elif verb == "tee":
      with open(cmd[2], "w") as f:
        f.write(stdin)
    elif verb == "mv":
      os.replace(cmd[3], cmd[4])
    elif verb == "rm":
      if os.path.exists(cmd[-1]):
        os.remove(cmd[-1])
    elif verb == "daemon-reload":
      self.loaded = self._exec()
    elif verb == "try-restart" and self.state[0] in ("active", "activating", "deactivating"):
      self._restart()
    elif verb == "restart":
      self._restart()
    return subprocess.CompletedProcess(cmd, 0, "", "")


class TestInstall:
  @pytest.fixture
  def env(self, tmp_path, monkeypatch, stock_path):
    wrapper = tmp_path / "op" / "modem_pnw.py"
    wrapper.parent.mkdir()
    wrapper.write_text("")
    dropin = tmp_path / "run" / "modem.service.d" / "pnw.conf"
    marker = tmp_path / "pnw" / "MODEM_DROPIN_FAILED"
    sd = FakeSystemd(str(dropin))
    monkeypatch.setattr(modem_pnw, "_run", sd.run)
    monkeypatch.setattr(modem_pnw, "_cmdline", lambda pid: sd.running.encode())
    monkeypatch.setattr(modem_pnw, "SETTLE_S", 0)
    monkeypatch.setattr(modem_pnw, "WAIT_S", 0)

    def install(stock=stock_path):
      return modem_pnw.install(stock, str(dropin), str(wrapper), str(marker))
    return sd, install, dropin, marker, str(wrapper)

  def test_writes_once_then_no_restart(self, env):
    sd, install, dropin, marker, wrapper = env
    assert install()
    assert f"ExecStart=\nExecStart=/usr/bin/python3 -u {wrapper}\n" in dropin.read_text()
    assert ["sudo", "systemctl", "try-restart", "modem.service"] in sd.calls
    assert wrapper in sd.running
    assert not marker.exists()
    sd.calls.clear()
    assert install()
    assert all(c[2] == "show" for c in sd.calls)  # only the verify: no write, no reload, no restart

  def test_failed_reload_rolls_back_then_next_run_installs(self, env):
    sd, install, dropin, marker, wrapper = env
    sd.fail = {"daemon-reload"}
    assert not install()
    assert marker.exists()
    assert ["sudo", "rm", "-f", str(dropin)] in sd.calls  # rolled back (its own reload failed too: reported)
    sd.fail = set()
    assert install()
    assert wrapper in sd.running
    assert not marker.exists()

  def test_failed_try_restart_is_recovered_by_the_retry(self, env):
    sd, install, dropin, marker, wrapper = env
    sd.fail = {"try-restart"}
    assert install()
    assert wrapper in sd.running and dropin.exists() and not marker.exists()

  def test_failed_retry_restart_rolls_back(self, env):
    sd, install, dropin, marker, wrapper = env
    sd.fail = {"try-restart"}
    real = sd.run
    restarts = []

    def first_restart_fails(cmd, stdin=None, timeout=10):
      if cmd[1:3] == ["systemctl", "restart"] and not restarts:
        restarts.append(cmd)
        sd.calls.append(cmd)
        return subprocess.CompletedProcess(cmd, 1, "", "denied")
      return real(cmd, stdin, timeout)
    modem_pnw._run = first_restart_fails
    assert not install()
    assert not dropin.exists() and wrapper not in sd.running
    assert "back on stock" in marker.read_text()

  def test_start_limit_hit_needs_reset_failed(self, env):
    sd, install, dropin, marker, wrapper = env
    sd.after_restart = [("failed", "failed", "start-limit-hit", "0"), FakeSystemd.RUNNING]
    assert install()  # reset-failed lets the retry restart run
    assert ["sudo", "systemctl", "reset-failed", "modem.service"] in sd.calls
    assert wrapper in sd.running and not marker.exists()

  def test_timeout_that_systemd_finishes_is_not_a_failure(self, env):
    sd, install, dropin, marker, wrapper = env
    sd.timeout = {"try-restart"}
    assert install()
    assert wrapper in sd.running and dropin.exists() and not marker.exists()
    assert ["sudo", "systemctl", "restart", "modem.service"] not in sd.calls  # no retry needed

  def test_late_reset_failed_still_restarts(self, env):
    # reset-failed times out but PID 1 finishes it (failed -> inactive/dead/success): the restart must still run,
    # and that stopped state must not pass as "parked"
    sd, install, dropin, marker, wrapper = env
    sd.after_restart = [START_LIMIT, FakeSystemd.RUNNING]
    sd.timeout = {"reset-failed"}
    assert install()
    assert ["sudo", "systemctl", "restart", "modem.service"] in sd.calls
    assert wrapper in sd.running and sd.state == FakeSystemd.RUNNING

  def test_stopped_after_explicit_restart_is_not_parked(self, env):
    sd, install, dropin, marker, wrapper = env
    sd.after_restart = [START_LIMIT, FakeSystemd.PARKED, FakeSystemd.RUNNING]  # the last one is the rollback's
    assert not install()
    assert "inactive/dead/success" in marker.read_text()
    assert not dropin.exists()

  def test_timeout_then_crash_right_after_exec_is_caught(self, env):
    # stock is slow to stop, try-restart times out; the wrapper shows active at exec, then crashes
    sd, install, dropin, marker, wrapper = env
    sd.timeout = {"try-restart"}
    sd.after_restart = [[FakeSystemd.RUNNING, CRASHED], CRASHED, FakeSystemd.RUNNING]
    assert not install()
    assert "auto-restart" in marker.read_text()
    assert not dropin.exists()

  def test_timeout_that_never_settles_rolls_back(self, env):
    sd, install, dropin, marker, wrapper = env
    sd.timeout = {"try-restart", "restart"}  # the retry and the rollback restart time out too
    sd.after_restart = [("deactivating", "stop-sigterm", "success", "42")]
    assert not install()
    assert "timed out" in marker.read_text()
    assert not dropin.exists()

  def test_restart_that_did_not_happen_fails_loudly(self, env, capsys):
    sd, install, dropin, marker, wrapper = env
    real = sd.run

    def no_restart(cmd, stdin=None, timeout=10):  # systemctl says ok, the old process keeps running
      if "restart" in cmd[2] if cmd[1] == "systemctl" else False:
        sd.calls.append(cmd)
        return subprocess.CompletedProcess(cmd, 0, "", "")
      return real(cmd, stdin, timeout)
    modem_pnw._run = no_restart
    assert not install()
    assert "restart did not happen" in marker.read_text()
    assert "FAILED" in capsys.readouterr().out

  @pytest.mark.parametrize("bad", [("activating", "auto-restart", "exit-code", "0"), ("failed", "failed", "exit-code", "0"),
                                   ("deactivating", "stop-sigterm", "success", "42"), ("active", "running", "success", "0")])
  def test_unhealthy_service_retried_once_then_fails(self, env, bad):
    sd, install, dropin, marker, wrapper = env
    sd.after_restart = [bad]
    assert not install()
    assert sd.calls.count(["sudo", "systemctl", "restart", "modem.service"]) == 2  # the retry, then the rollback
    assert "not running the wrapper" in marker.read_text()
    # rolled back to stock: no drop-in, stock ExecStart loaded and restarted
    assert not dropin.exists()
    assert wrapper not in sd.loaded and wrapper not in sd.running
    assert "back on stock" in marker.read_text()

  def test_unhealthy_service_fixed_by_the_retry(self, env):
    sd, install, dropin, marker, wrapper = env
    sd.after_restart = [("activating", "auto-restart", "exit-code", "0"), FakeSystemd.RUNNING]
    assert install()
    assert not marker.exists()

  def test_failed_service_is_not_already_current(self, env):
    sd, install, dropin, marker, wrapper = env
    assert install()
    sd.state = ("failed", "failed", "exit-code", "0")  # crashed later in the same boot
    sd.calls.clear()
    assert install()
    assert ["sudo", "systemctl", "restart", "modem.service"] in sd.calls
    assert sd.state == FakeSystemd.RUNNING

  def test_parked_service_is_not_started(self, env):
    sd, install, dropin, marker, wrapper = env
    sd.state = FakeSystemd.PARKED
    assert install()
    assert wrapper not in sd.running  # stays stopped; its next start runs the loaded wrapper
    assert wrapper in sd.loaded

  def test_unpatchable_stock_runs_unwrapped(self, env, tmp_path, capsys):
    sd, install, dropin, marker, wrapper = env
    changed = tmp_path / "changed_modem.py"
    changed.write_text(FAKE_STOCK.replace('"AT+CGREG?"', '"AT+CGREG2?"'))
    assert not install(str(changed))
    assert not dropin.exists() and sd.calls == []  # stock keeps running, untouched
    assert "not patchable" in marker.read_text()
    assert "FAILED" in capsys.readouterr().out

  def test_stock_that_does_not_load_runs_unwrapped(self, env, tmp_path):
    sd, install, dropin, marker, wrapper = env
    broken = tmp_path / "broken_modem.py"
    broken.write_text("raise RuntimeError('new AGNOS')\n")
    assert not install(str(broken))
    assert not dropin.exists() and sd.calls == []
    assert "cannot load" in marker.read_text()

  def test_unpatchable_stock_rolls_back_an_earlier_dropin(self, env, tmp_path, stock_path):
    sd, install, dropin, marker, wrapper = env
    assert install()  # installed earlier in this boot
    changed = tmp_path / "changed_modem.py"
    changed.write_text(FAKE_STOCK.replace('"AT+CGREG?"', '"AT+CGREG2?"'))
    assert not install(str(changed))
    assert not dropin.exists()
    assert wrapper not in sd.running
    assert "back on stock" in marker.read_text()

  def test_stock_with_sibling_import_loads(self, env, tmp_path):
    # as `python3 /usr/comma/modem.py` would: a helper next to modem.py is importable
    sd, install, dropin, marker, wrapper = env
    d = tmp_path / "usr_comma"
    d.mkdir()
    (d / "pnw_test_modem_sibling.py").write_text("X = 1\n")
    (d / "modem.py").write_text("import pnw_test_modem_sibling  # noqa\n" + FAKE_STOCK)
    assert install(str(d / "modem.py"))
    assert dropin.exists() and not marker.exists()

  def test_missing_wrapper_writes_no_dropin(self, env):
    sd, install, dropin, marker, wrapper = env
    os.remove(wrapper)
    assert not install()
    assert not dropin.exists() and sd.calls == []
    assert "missing" in marker.read_text()

  def test_not_agnos20_does_nothing(self, env, tmp_path):
    sd, install, dropin, marker, wrapper = env
    assert install(str(tmp_path / "no_modem.py"))
    assert sd.calls == [] and not marker.exists()

  def test_failed_write_stops_and_marks(self, env):
    sd, install, dropin, marker, wrapper = env
    sd.fail = {"tee"}
    assert not install()
    assert not dropin.exists()
    assert "tee" in marker.read_text()
    assert not any("daemon-reload" in c for c in sd.calls)


def test_failed_write_rolls_back_an_older_dropin(tmp_path, monkeypatch, stock_path):
  # an older drop-in (another tree path) is loaded; the new write fails: back to stock, not the stale wrapper
  wrapper = tmp_path / "modem_pnw.py"
  wrapper.write_text("")
  dropin = tmp_path / "run" / "pnw.conf"
  dropin.parent.mkdir()
  dropin.write_text("[Service]\nExecStart=\nExecStart=/usr/bin/python3 -u /old/tree/modem_pnw.py\n")
  marker = tmp_path / "MODEM_DROPIN_FAILED"
  sd = FakeSystemd(str(dropin))
  sd.fail = {"tee"}
  monkeypatch.setattr(modem_pnw, "_run", sd.run)
  assert not modem_pnw.install(stock_path, str(dropin), str(wrapper), str(marker))
  assert not dropin.exists()
  assert "back on stock" in marker.read_text()


def test_vanished_pid_is_unhealthy_not_an_exception(monkeypatch):
  # the main PID exits between `systemctl show` and the /proc read: a reason, so the retry path runs
  out = "ExecStart={ argv[]=/usr/bin/python3 -u /w/modem_pnw.py ; }\nActiveState=active\nSubState=running\n" + \
        "Result=success\nExecMainPID=999999999\n"
  monkeypatch.setattr(modem_pnw, "_run", lambda cmd, stdin=None, timeout=10: subprocess.CompletedProcess(cmd, 0, out, ""))
  assert modem_pnw._cmdline("999999999") == b""
  assert "is not /w/modem_pnw.py" in modem_pnw.check_active("/w/modem_pnw.py")


def test_wrapper_path_is_this_file():
  assert os.path.isfile(modem_pnw.WRAPPER_PATH) and modem_pnw.WRAPPER_PATH.endswith("modem_pnw.py")


def test_load_stock_registers_module(stock_path):
  # as a script run would: code in modem.py that looks itself up in sys.modules (dataclasses, pickle) works
  mod = modem_pnw.load_stock(stock_path)
  assert sys.modules["agnos_modem"] is mod
  assert os.path.dirname(stock_path) in sys.path


def test_manager_logs_boot_failure_markers(tmp_path, monkeypatch):
  from openpilot.system.manager import manager
  errors = []
  monkeypatch.setattr(manager.cloudlog, "error", errors.append)
  present = tmp_path / "MODEM_DROPIN_FAILED"
  present.write_text("try-restart rc=1: denied\n")
  manager.log_boot_failure_markers((str(present), str(tmp_path / "AGNOS_MISMATCH")))
  assert errors == [f"boot failure marker {present}: try-restart rc=1: denied"]
  assert "/data/pnw/MODEM_DROPIN_FAILED" in manager.BOOT_FAILURE_MARKERS and "/data/pnw/AGNOS_MISMATCH" in manager.BOOT_FAILURE_MARKERS
