"""agnos20pnw: the arbiter's LTE paths on AGNOS 20 (modem.service + pppd on ppp0, no ModemManager / NM "lte").

Fakes: a dict stands in for /dev/shm/modem, canned journal text for `journalctl -u modem`, and `_run` records
the commands the arbiter would run."""
import subprocess

import pytest

import openpilot.system.networkd.network_arbiterd as d
from openpilot.system.networkd.lte_guard import PPP_FAIL_TOKEN, ppp_throttled, signal_from_modem_state

LTE_EXTRA = "servingcell,NOCONN,LTE,FDD,311,480,1A2B3C4,123,5230,13,3,3,6F01,-95,-11,-65,150,40"
CONNECTED = {"state": "CONNECTED", "connected": True, "ip_address": "10.17.1.2", "network_type": "lte",
             "operator": "Verizon ", "signal_strength": 20, "signal_quality": 64, "extra": LTE_EXTRA}

JOURNAL_THROTTLED = "\n".join([
  "12:00:01.000 INFO    modem: starting pppd",
  "12:00:07.000 WARNING modem: PPP fail 1/3, retrying",
  "12:00:13.000 WARNING modem: PPP fail 2/3, retrying",
  "12:00:19.000 WARNING modem: PPP fail 3/3, reconnecting",
])


class TestPure:
  def test_ppp_throttled_needs_three_failures(self):
    assert ppp_throttled(JOURNAL_THROTTLED)
    assert not ppp_throttled("\n".join(JOURNAL_THROTTLED.splitlines()[:3]))
    assert not ppp_throttled("")

  def test_token_matches_modem_py_wording(self):
    # modem.py: logging.warning(f"PPP fail {self._ppp.fails}/{self._ppp.MAX_FAILS}, retrying")
    assert PPP_FAIL_TOKEN in "PPP fail 1/3, retrying"

  def test_lte_signal_from_qeng(self):
    sig = signal_from_modem_state(CONNECTED)
    assert sig == {"access_tech": "lte", "rsrp": -95.0, "rsrq": -11.0, "rssi": -65.0, "snr": 10.0, "bars": 4}

  def test_csq_fallback_when_not_lte(self):
    sig = signal_from_modem_state({**CONNECTED, "network_type": "utran", "extra": "servingcell,NOCONN,WCDMA,310,410"})
    assert sig["access_tech"] == "utran" and sig["rssi"] == -73.0 and sig["rsrp"] is None and sig["bars"] == 4

  @pytest.mark.parametrize("ms", [{}, {**CONNECTED, "extra": "", "signal_strength": 0},
                                  {**CONNECTED, "extra": "", "signal_strength": 99}])
  def test_nothing_usable_is_none(self, ms):
    assert signal_from_modem_state(ms) is None


@pytest.fixture
def ran(monkeypatch):
  calls: list[list[str]] = []
  result = {"rc": 0, "out": "", "err": ""}

  def fake_run(args):
    calls.append(args)
    return subprocess.CompletedProcess(args, result["rc"], result["out"], result["err"])
  monkeypatch.setattr(d, "_run", fake_run)
  calls_result = (calls, result)
  return calls_result


class TestDaemonIO:
  def test_has_ip_from_modem_state(self, monkeypatch):
    monkeypatch.setattr(d, "_modem_state", lambda: CONNECTED)
    assert d._lte_has_ip() is True
    monkeypatch.setattr(d, "_modem_state", lambda: {**CONNECTED, "connected": False, "ip_address": ""})
    assert d._lte_has_ip() is False
    monkeypatch.setattr(d, "_modem_state", dict)
    assert d._lte_has_ip() is False

  def test_throttle_reads_modem_journal(self, ran):
    calls, result = ran
    result["out"] = JOURNAL_THROTTLED
    assert d._lte_throttled_recently() is True
    assert calls[-1][:3] == ["journalctl", "-u", "modem"]

  def test_unreadable_journal_is_logged_not_silent(self, ran, mocker):
    calls, result = ran
    result["rc"] = 1
    log = mocker.patch.object(d, "cloudlog")
    assert d._lte_throttled_recently() is False
    assert log.warning.call_count == 1

  def test_park_and_unpark_use_modem_service(self, ran):
    calls, _ = ran
    d._park_lte()
    d._unpark_lte()
    assert calls == [["sudo", "systemctl", "stop", "modem"], ["sudo", "systemctl", "start", "modem"]]
    assert not any("mmcli" in c or "nmcli" in c for call in calls for c in call)

  def test_failed_park_is_an_error(self, ran, mocker):
    _, result = ran
    result["rc"] = 5
    log = mocker.patch.object(d, "cloudlog")
    d._park_lte()
    assert log.error.call_count == 1

  def test_signal_event_only_on_change(self, monkeypatch, mocker):
    monkeypatch.setattr(d, "_modem_state", lambda: CONNECTED)
    log = mocker.patch.object(d, "cloudlog")
    last = d._log_signal_if_changed(None)
    assert log.event.call_count == 1
    kw = log.event.call_args.kwargs
    assert log.event.call_args.args[0] == "network2xnor_lte_signal"
    assert kw["operator"] == "Verizon" and kw["access_tech"] == "lte" and kw["rsrp"] == -95.0
    assert d._log_signal_if_changed(last) == last and log.event.call_count == 1
    monkeypatch.setattr(d, "_modem_state", lambda: {**CONNECTED, "extra": LTE_EXTRA.replace("-95,", "-105,")})
    d._log_signal_if_changed(last)
    assert log.event.call_count == 2

  def test_no_modem_state_keeps_last(self, monkeypatch, mocker):
    monkeypatch.setattr(d, "_modem_state", dict)
    log = mocker.patch.object(d, "cloudlog")
    assert d._log_signal_if_changed({"x": 1}) == {"x": 1}
    assert log.event.call_count == 0
