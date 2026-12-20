"""agnos20pnw: modem_pnw.py lets AGNOS 20's modem.py dial on packet-domain registration (LTE-only carriers),
and hardware.install_modem_dropin() points modem.service at it.

A small fake stands in for /usr/comma/modem.py: same names and the same CREG/CGREG queries in _do_searching."""
import logging
import os
import subprocess
import textwrap

import pytest

import openpilot.system.hardware.tici.hardware as hw
from openpilot.system.hardware.tici import modem_pnw

FAKE_STOCK = textwrap.dedent('''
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
    pass
''')

# the real AGNOS 20.8 modem.py, if this machine has the audit copy (agnos-builder 65b6cbf)
REAL_STOCK = os.path.expanduser("~/mnt/d/TEMP/comma/agnos20/audit/agnos-builder/userspace/root/usr/comma/modem.py")


@pytest.fixture
def stock(tmp_path):
  p = tmp_path / "modem.py"
  p.write_text(FAKE_STOCK)
  return modem_pnw.load_stock(str(p))


def modem(stock, creg, cgreg, cereg=None, roaming=True):
  m = stock.Modem()
  m.roaming_param = roaming
  m._roaming_allowed = roaming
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

  def test_no_at_answer_is_not_a_result(self, stock):
    assert modem_pnw.patch(stock)
    m = modem(stock, None, "2,1")
    assert m._do_searching() == stock.State.SEARCHING
    assert m.S["registration"] == "unknown"


class TestStockFallback:
  def test_missing_method_runs_stock_with_error(self, stock, caplog):
    del stock.Modem._searching_idle
    orig = stock.Modem._do_searching
    with caplog.at_level(logging.ERROR):
      assert not modem_pnw.patch(stock)
    assert stock.Modem._do_searching is orig
    assert "running STOCK modem.py" in caplog.text

  def test_changed_searching_runs_stock_with_error(self, stock, caplog):
    stock.Modem._do_searching = lambda self: stock.State.SEARCHING  # no CREG/CGREG query any more
    with caplog.at_level(logging.ERROR):
      assert not modem_pnw.patch(stock)
    assert "running STOCK modem.py" in caplog.text

  def test_missing_state_runs_stock_with_error(self, stock, caplog):
    del stock.State
    with caplog.at_level(logging.ERROR):
      assert not modem_pnw.patch(stock)
    assert "running STOCK modem.py" in caplog.text

  @pytest.mark.skipif(not os.path.isfile(REAL_STOCK), reason="no local copy of AGNOS 20.8 modem.py")
  def test_real_agnos_modem_py_patches(self):
    assert modem_pnw.patch(modem_pnw.load_stock(REAL_STOCK))


class TestDropin:
  @pytest.fixture
  def calls(self, monkeypatch):
    calls = []

    def fake_run(cmd, **kw):
      calls.append(cmd)
      if cmd[1] == "mkdir":
        os.makedirs(cmd[-1], exist_ok=True)
      elif cmd[1] == "tee":
        with open(cmd[2], "w") as f:
          f.write(kw["input"])
      return subprocess.CompletedProcess(cmd, 0, "", "")
    monkeypatch.setattr(hw.subprocess, "run", fake_run)
    return calls

  def test_writes_once_and_restarts_only_on_change(self, tmp_path, calls):
    stock = tmp_path / "modem.py"
    stock.write_text("")
    dropin = tmp_path / "run" / "modem.service.d" / "pnw.conf"
    assert hw.install_modem_dropin(str(stock), str(dropin), "/data/openpilot/system/hardware/tici/modem_pnw.py")
    assert "ExecStart=\nExecStart=/usr/bin/python3 -u /data/openpilot/system/hardware/tici/modem_pnw.py\n" in dropin.read_text()
    assert ["sudo", "systemctl", "try-restart", "modem.service"] in calls
    n = len(calls)
    assert not hw.install_modem_dropin(str(stock), str(dropin), "/data/openpilot/system/hardware/tici/modem_pnw.py")
    assert len(calls) == n  # unchanged: no write, no reload, no restart

  def test_not_agnos20_does_nothing(self, tmp_path, calls):
    assert not hw.install_modem_dropin(str(tmp_path / "missing.py"), str(tmp_path / "d.conf"), "/x")
    assert calls == []

  def test_failed_step_stops_and_reports(self, tmp_path, monkeypatch):
    stock = tmp_path / "modem.py"
    stock.write_text("")
    calls = []

    def fail(cmd, **kw):
      calls.append(cmd)
      return subprocess.CompletedProcess(cmd, 1, "", "denied")
    monkeypatch.setattr(hw.subprocess, "run", fail)
    assert not hw.install_modem_dropin(str(stock), str(tmp_path / "d" / "x.conf"), "/x")
    assert len(calls) == 1  # stopped at mkdir, nothing restarted

  def test_wrapper_path_exists(self):
    assert os.path.isfile(hw.MODEM_WRAPPER_PATH)
