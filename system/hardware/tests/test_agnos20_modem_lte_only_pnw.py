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

  def test_ps_roaming_not_allowed_stays_searching(self, stock):
    assert modem_pnw.patch(stock)
    m = modem(stock, "2,3", "2,5", roaming=False)
    assert m._do_searching() == stock.State.SEARCHING
    assert m.S["registration"] == "roaming"

  def test_ps_roaming_allowed_connects(self, stock):
    assert modem_pnw.patch(stock)
    assert modem(stock, "2,3", "2,5", roaming=True)._do_searching() == stock.State.CONNECTING

  @pytest.mark.parametrize("creg,cgreg,cereg", [(None, "2,1", "0,1"), ("2,3", None, None)])
  def test_no_at_answer_keeps_prior_registration(self, stock, creg, cgreg, cereg):
    assert modem_pnw.patch(stock)
    m = modem(stock, creg, cgreg, cereg, prior="searching")
    assert m._do_searching() == stock.State.SEARCHING
    assert m.S["registration"] == "searching"

  def test_unregistered_publishes_cereg_over_unknown_cgreg(self, stock):
    # LTE-only dead zone: CGREG unknown, CEREG searching -> "searching" (the LTE guard reads it as no coverage)
    assert modem_pnw.patch(stock)
    m = modem(stock, "2,3", "2,4", "0,2", prior="home")
    assert m._do_searching() == stock.State.SEARCHING
    assert m.S["registration"] == "searching"

  @pytest.mark.parametrize("cereg", [None, "0,4"])  # no answer, or a real "unknown": CGREG's searching wins
  def test_unregistered_cereg_missing_or_unknown_uses_cgreg(self, stock, cereg):
    assert modem_pnw.patch(stock)
    m = modem(stock, "2,1", "2,2", cereg, prior="home")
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
  """mkdir/tee/mv act on real files; daemon-reload loads the drop-in; try-restart reruns an active service."""
  def __init__(self, dropin, stock="/usr/bin/python3 -u /usr/comma/modem.py", active=True):
    self.dropin, self.calls, self.fail = dropin, [], set()
    self.loaded = self.running = stock
    self.active = active

  def _exec(self):
    try:
      with open(self.dropin) as f:
        return f.read().rsplit("ExecStart=", 1)[1].strip()
    except FileNotFoundError:
      return self.loaded

  def run(self, cmd, stdin=None, timeout=10):
    self.calls.append(cmd)
    rc = 1 if self.fail & set(cmd[1:3]) else 0
    if rc == 0:
      if cmd[1] == "mkdir":
        os.makedirs(cmd[-1], exist_ok=True)
      elif cmd[1] == "tee":
        with open(cmd[2], "w") as f:
          f.write(stdin)
      elif cmd[1] == "mv":
        os.replace(cmd[3], cmd[4])
      elif cmd[2:3] == ["daemon-reload"]:
        self.loaded = self._exec()
      elif cmd[2:3] == ["try-restart"] and self.active:
        self.running = self.loaded
    if cmd[0] == "systemctl":  # show
      out = f"ExecStart={{ path=/usr/bin/python3 ; argv[]={self.loaded} ; }}\nActiveState={'active' if self.active else 'inactive'}\n" + \
            f"ExecMainPID={'42' if self.active else '0'}\n"
      return subprocess.CompletedProcess(cmd, 0, out, "")
    return subprocess.CompletedProcess(cmd, rc, "", "denied" if rc else "")


class TestInstall:
  @pytest.fixture
  def env(self, tmp_path, monkeypatch):
    stock = tmp_path / "modem.py"
    stock.write_text("")
    wrapper = tmp_path / "op" / "modem_pnw.py"
    wrapper.parent.mkdir()
    wrapper.write_text("")
    dropin = tmp_path / "run" / "modem.service.d" / "pnw.conf"
    marker = tmp_path / "pnw" / "MODEM_DROPIN_FAILED"
    sd = FakeSystemd(str(dropin))
    monkeypatch.setattr(modem_pnw, "_run", sd.run)
    monkeypatch.setattr(modem_pnw, "_cmdline", lambda pid: sd.running.encode())

    def install():
      return modem_pnw.install(str(stock), str(dropin), str(wrapper), str(marker))
    return sd, install, dropin, marker, str(wrapper), stock

  def test_writes_once_then_no_restart(self, env):
    sd, install, dropin, marker, wrapper, _ = env
    assert install()
    assert f"ExecStart=\nExecStart=/usr/bin/python3 -u {wrapper}\n" in dropin.read_text()
    assert ["sudo", "systemctl", "try-restart", "modem.service"] in sd.calls
    assert wrapper in sd.running
    assert not marker.exists()
    sd.calls.clear()
    assert install()
    assert all(c[0] == "systemctl" for c in sd.calls)  # only the verify: no write, no reload, no restart

  @pytest.mark.parametrize("step", ["daemon-reload", "try-restart"])
  def test_failure_after_write_is_retried(self, env, step):
    sd, install, dropin, marker, wrapper, _ = env
    sd.fail = {step}
    assert not install()
    assert dropin.exists() and marker.exists()
    sd.fail = set()
    assert install()  # file already current, but the service is not: reload/restart again
    assert ["sudo", "systemctl", "try-restart", "modem.service"] in sd.calls[-3:]
    assert wrapper in sd.running
    assert not marker.exists()

  def test_restart_that_did_not_happen_fails_loudly(self, env, capsys):
    sd, install, dropin, marker, wrapper, _ = env
    sd.run_orig = sd.run

    def no_restart(cmd, stdin=None, timeout=10):  # systemctl says ok, the old process keeps running
      if cmd[2:3] == ["try-restart"]:
        sd.calls.append(cmd)
        return subprocess.CompletedProcess(cmd, 0, "", "")
      return sd.run_orig(cmd, stdin, timeout)
    modem_pnw._run = no_restart
    assert not install()
    assert "restart did not happen" in marker.read_text()
    assert "FAILED" in capsys.readouterr().out

  def test_parked_service_is_not_started(self, env):
    sd, install, dropin, marker, wrapper, _ = env
    sd.active = False
    assert install()
    assert wrapper not in sd.running  # stays stopped; its next start runs the loaded wrapper
    assert wrapper in sd.loaded

  def test_missing_wrapper_writes_no_dropin(self, env):
    sd, install, dropin, marker, wrapper, _ = env
    os.remove(wrapper)
    assert not install()
    assert not dropin.exists() and sd.calls == []
    assert "missing" in marker.read_text()

  def test_not_agnos20_does_nothing(self, env):
    sd, install, dropin, marker, wrapper, stock = env
    os.remove(stock)
    assert install()
    assert sd.calls == [] and not marker.exists()

  def test_failed_write_stops_and_marks(self, env):
    sd, install, dropin, marker, wrapper, _ = env
    sd.fail = {"tee"}
    assert not install()
    assert not dropin.exists()
    assert "tee" in marker.read_text()
    assert not any("daemon-reload" in c for c in sd.calls)


def test_wrapper_path_is_this_file():
  assert os.path.isfile(modem_pnw.WRAPPER_PATH) and modem_pnw.WRAPPER_PATH.endswith("modem_pnw.py")
