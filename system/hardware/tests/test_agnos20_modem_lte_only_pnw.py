"""agnos20pnw: modem_pnw.py lets AGNOS 20's modem.py dial on packet-domain registration (LTE-only carriers),
and `modem_pnw.py --install` points modem.service at it (from launch_chffrplus.sh, before manager).

A small fake stands in for /usr/comma/modem.py: same names and the same CREG/CGREG queries in _do_searching."""
import os
import subprocess
import sys
import textwrap

import pytest

from openpilot.system.hardware.tici import modem_pnw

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

    def _do_searching(self):
      reg = self._parse_reg(self._atv("AT+CREG?", "+CREG:") or "")
      greg = self._parse_reg(self._atv("AT+CGREG?", "+CGREG:") or "")
      if reg in ("home", "roaming") and greg in ("home", "roaming"):
        return State.CONNECTING
      return State.SEARCHING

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

  def test_cs_roaming_does_not_veto_home_lte(self, stock):
    # CS is unused for data: a CS roaming partner must not block a home LTE data registration
    assert modem_pnw.patch(stock)
    m = modem(stock, "2,5", "2,1", roaming=False)
    assert m._do_searching() == stock.State.CONNECTING
    assert m.S["registration"] == "home"

  def test_cs_roaming_ps_unregistered_goes_through_idle(self, stock):
    assert modem_pnw.patch(stock)
    m = idle(modem(stock, "2,5", "2,2", "0,2", roaming=False, prior="home"))
    assert m._do_searching() == "IDLE"
    assert m.S["registration"] == "searching"

  @pytest.mark.parametrize("creg,cgreg,cereg", [(None, "2,1", "0,1"), ("2,3", None, None), ("2,3", "2,4", None),
                                                ("2,3", None, "0,4"), ("2,1", "2,2", None)])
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
    m = modem(stock, "2,1", "2,2", "0,4", prior="home")
    assert m._do_searching() == stock.State.SEARCHING
    assert m.S["registration"] == "searching"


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
  code = ("import sys; sys.argv = ['modem_pnw.py']; from openpilot.system.hardware.tici import modem_pnw as w; " +
          f"w.STOCK_PATH = {stock_path!r}; w.main()")
  r = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=30)
  assert r.returncode == 0, r.stderr
  assert "modem_pnw: patched _do_searching" in r.stderr
  assert "INFO modem: route set up for 10.0.0.2" in r.stderr


class FakeSystemd:
  """mkdir/tee/mv act on real files; daemon-reload loads the drop-in; (try-)restart reruns the service.
  `after_restart` is the (ActiveState, SubState, Result, pid) a restart leads to (a crashing wrapper: auto-restart)."""
  RUNNING = ("active", "running", "success", "42")
  PARKED = ("inactive", "dead", "success", "0")

  def __init__(self, dropin, stock="/usr/bin/python3 -u /usr/comma/modem.py"):
    self.dropin, self.calls, self.fail = dropin, [], set()
    self.stock = self.loaded = self.running = stock
    self.state = self.RUNNING
    self.after_restart = [self.RUNNING]  # one entry per restart; the last one repeats

  def _exec(self):
    try:
      with open(self.dropin) as f:
        return f.read().rsplit("ExecStart=", 1)[1].strip()
    except FileNotFoundError:
      return self.stock

  def _restart(self):
    self.running = self.loaded
    self.state = self.after_restart.pop(0) if len(self.after_restart) > 1 else self.after_restart[0]

  def run(self, cmd, stdin=None, timeout=10):
    self.calls.append(cmd)
    assert cmd[0] == "sudo", cmd  # everything as root, systemctl show too (PID 1, no D-Bus)
    verb = cmd[2] if cmd[1] == "systemctl" else cmd[1]
    if verb == "show":
      a, sub, res, pid = self.state
      out = f"ExecStart={{ path=/usr/bin/python3 ; argv[]={self.loaded} ; }}\nActiveState={a}\nSubState={sub}\n" + \
            f"Result={res}\nExecMainPID={pid}\n"
      return subprocess.CompletedProcess(cmd, 0, out, "")
    if verb in self.fail:
      return subprocess.CompletedProcess(cmd, 1, "", "denied")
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

  @pytest.mark.parametrize("step", ["daemon-reload", "try-restart"])
  def test_failure_after_write_is_retried(self, env, step):
    sd, install, dropin, marker, wrapper = env
    sd.fail = {step}
    assert not install()
    assert dropin.exists() and marker.exists()
    sd.fail = set()
    assert install()  # file already current, but the service is not: reload/restart again
    assert wrapper in sd.running
    assert not marker.exists()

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
