"""agnos20pnw: the arbiter's LTE paths on AGNOS 20 (modem.service + pppd on ppp0, no ModemManager / NM "lte").

Fakes: a dict stands in for /dev/shm/modem, canned journal text for `journalctl -u modem`, and `_run` records
the commands the arbiter would run."""
import subprocess

import pytest

import openpilot.system.networkd.network_arbiterd as d
from openpilot.system.networkd.lte_guard import PPP_FAIL_TOKEN, ppp_throttled, signal_from_modem_state

LTE_EXTRA = "servingcell,NOCONN,LTE,FDD,311,480,1A2B3C4,123,5230,13,3,3,6F01,-95,-11,-65,150,40"
CONNECTED = {"state": "CONNECTED", "registration": "home", "connected": True, "ip_address": "10.17.1.2", "network_type": "lte",
             "operator": "Verizon ", "signal_strength": 20, "signal_quality": 64, "extra": LTE_EXTRA}

JOURNAL_THROTTLED = "\n".join([
  "12:00:01.000 INFO    modem: starting pppd",
  "12:00:07.000 WARNING modem: PPP fail 1/3, retrying",
  "12:00:13.000 WARNING modem: PPP fail 2/3, retrying",
  "12:00:19.000 WARNING modem: PPP fail 3/3, reconnecting",
  "12:00:24.000 INFO    modem: SEARCHING -> CONNECTING",
  "12:00:31.000 WARNING modem: PPP fail 1/3, retrying",
])


class TestPure:
  def test_ppp_throttled_needs_a_failure_after_the_redial(self):
    assert ppp_throttled(JOURNAL_THROTTLED)
    # 3 fails is what one lost session (a dead zone) logs
    assert not ppp_throttled("\n".join(JOURNAL_THROTTLED.splitlines()[:5]))
    assert not ppp_throttled("")

  def test_two_dead_zones_with_data_between_are_not_a_throttle(self):
    lost = [f"PPP fail {n}/3, retrying" for n in (1, 2, 3)]
    up = "12:00:30.000 INFO    modem: route set up for 10.17.1.2 via 10.64.64.64"
    assert ppp_throttled("\n".join([*lost, *lost]))
    assert not ppp_throttled("\n".join([*lost, up, *lost]))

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

  def fake_run(args, timeout=None):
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
    assert d._lte_has_ip() is None, "no/unreadable modem state is unknown, not 'no IP'"
    for dropped in ("connected", "ip_address", "registration"):  # hardware.py drops a field of the wrong type
      monkeypatch.setattr(d, "_modem_state", lambda k=dropped: {k2: v for k2, v in CONNECTED.items() if k2 != k})
      assert d._lte_has_ip() is None, f"a state without {dropped} is unknown, not 'no IP'"

  def test_throttle_reads_modem_journal(self, ran):
    calls, result = ran
    result["out"] = JOURNAL_THROTTLED
    assert d._lte_throttled_recently() is True
    assert calls[-1][:4] == ["sudo", "journalctl", "-u", "modem"]  # modem.service logs to the system journal

  def test_unreadable_journal_is_logged_not_silent(self, ran, mocker):
    _calls, result = ran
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


class TestGuardTick:
  """_lte_guard_tick: the arbiter's LTE guard step with real decide_lte_guard and faked modem I/O."""

  @pytest.fixture
  def io(self, monkeypatch, mocker):
    io = {"throttled": True, "has_ip": False, "registration": "home", "start_ok": True, "calls": []}
    monkeypatch.setattr(d, "_lte_throttled_recently", lambda: io["throttled"])
    monkeypatch.setattr(d, "_lte_has_ip", lambda: io["has_ip"])
    monkeypatch.setattr(d, "_modem_state", lambda: {"registration": io["registration"]})
    monkeypatch.setattr(d, "_park_lte", lambda: io["calls"].append("stop") or True)

    def unpark():
      io["calls"].append("start")
      return io["start_ok"]
    monkeypatch.setattr(d, "_unpark_lte", unpark)
    io["log"] = mocker.patch.object(d, "cloudlog")
    return io

  @staticmethod
  def guard():
    return {"parked": False, "until": 0.0, "count": 0, "journal_from": -1000.0, "quiet": False}

  def test_failed_start_stays_parked_and_retries(self, io):
    g = self.guard()
    d._lte_guard_tick(g, 0.0)
    assert io["calls"] == ["stop"] and g["parked"]
    io["start_ok"] = False
    d._lte_guard_tick(g, 31.0)                    # backoff elapsed, start fails
    assert io["calls"] == ["stop", "start"]
    assert g["parked"], "a failed start must not leave the park: nothing else would ever start modem.service"
    assert io["log"].error.call_count == 1
    d._lte_guard_tick(g, 31.0 + d.LTE_UNPARK_RETRY_S)  # retried, still failing
    assert io["calls"] == ["stop", "start", "start"] and g["parked"]
    io["start_ok"] = True
    d._lte_guard_tick(g, 31.0 + 2 * d.LTE_UNPARK_RETRY_S)
    assert io["calls"] == ["stop", "start", "start", "start"] and not g["parked"]

  def test_old_ppp_fail_lines_do_not_repark_after_start(self, io):
    g = self.guard()
    d._lte_guard_tick(g, 0.0)                     # park on 3 "PPP fail"
    d._lte_guard_tick(g, 31.0)                    # start
    assert io["calls"] == ["stop", "start"] and not g["parked"]
    # the journal window still shows the pre-park failures; dialing is still in progress (no IP)
    d._lte_guard_tick(g, 51.0)
    assert io["calls"] == ["stop", "start"], "pre-park journal lines re-parked a fresh dial"
    d._lte_guard_tick(g, d.LTE_JOURNAL_WINDOW_S + 1.0)  # a full window after the stop: these are new failures
    assert io["calls"] == ["stop", "start", "stop"] and g["count"] == 2

  def test_long_park_reads_journal_at_once(self, io):
    g = self.guard()
    d._lte_guard_tick(g, 0.0)
    d._lte_guard_tick(g, 31.0)                    # start
    d._lte_guard_tick(g, 51.0)                    # no IP yet, inside the window: left alone
    d._lte_guard_tick(g, 71.0)                    # throttled again -> park 2 (120 s)
    assert io["calls"] == ["stop", "start", "stop"]
    d._lte_guard_tick(g, 192.0)                   # start; the stop was 121 s ago, so the window is all new lines
    d._lte_guard_tick(g, 212.0)
    assert io["calls"] == ["stop", "start", "stop", "start", "stop"], "a still-throttled modem must re-park on the next tick"

  def test_failed_stop_parks_briefly_then_starts(self, io, monkeypatch):
    # systemctl stop timed out: systemd may still stop the unit, so the guard must start it again later
    monkeypatch.setattr(d, "_park_lte", lambda: io["calls"].append("stop") or False)
    g = self.guard()
    d._lte_guard_tick(g, 0.0)
    assert io["calls"] == ["stop"] and g["parked"] and g["count"] == 0, "a failed stop must not escalate the backoff"
    t = d.LTE_UNPARK_RETRY_S + 1.0
    d._lte_guard_tick(g, t)
    assert io["calls"] == ["stop", "start"] and not g["parked"]
    # the journal still shows the lines from before the stop (and maybe up to the start): not this dial's
    d._lte_guard_tick(g, t + 20.0)
    d._lte_guard_tick(g, t + 40.0)
    assert io["calls"] == ["stop", "start"], "pre-stop lines re-parked the fresh dial after a failed stop"
    d._lte_guard_tick(g, t + d.LTE_JOURNAL_WINDOW_S + 1.0)
    assert io["calls"] == ["stop", "start", "stop"]

  @pytest.mark.parametrize("registration", ["searching", "not_registered", "denied", None])
  def test_dead_zone_does_not_park(self, io, registration):
    # no coverage: pppd fails as often as in a throttle, but there is nothing to wait out
    io["registration"] = registration
    g = self.guard()
    for t in range(0, 600, 20):
      d._lte_guard_tick(g, float(t))
    assert io["calls"] == [] and not g["parked"]

  @pytest.mark.parametrize("registration", ["home", "roaming", "unknown"])
  def test_refused_dials_park(self, io, registration):
    io["registration"] = registration  # "unknown" = modem.py re-initializes between two rounds of refused dials
    g = self.guard()
    d._lte_guard_tick(g, 0.0)
    assert io["calls"] == ["stop"] and g["parked"]

  def test_unreadable_modem_state_never_parks(self, io):
    io["has_ip"] = None
    g = self.guard()
    d._lte_guard_tick(g, 0.0)
    assert io["calls"] == [] and not g["parked"]
    assert io["log"].warning.call_count == 1

  def test_unconfirmed_stop_counts_journal_from_the_recovery_start(self, io, monkeypatch):
    # stop fails, the first recovery start fails too, the second works: lines up to that start are old
    monkeypatch.setattr(d, "_park_lte", lambda: io["calls"].append("stop") or False)
    g = self.guard()
    d._lte_guard_tick(g, 0.0)
    io["start_ok"] = False
    d._lte_guard_tick(g, 21.0)
    io["start_ok"] = True
    d._lte_guard_tick(g, 42.0)
    assert io["calls"] == ["stop", "start", "start"] and not g["parked"]
    d._lte_guard_tick(g, 42.0 + 50.0)
    assert io["calls"] == ["stop", "start", "start"], "lines from before the recovery start re-parked the fresh dial"
    d._lte_guard_tick(g, 42.0 + d.LTE_JOURNAL_WINDOW_S + 1.0)
    assert io["calls"][-1] == "stop"

  def test_exception_in_stop_keeps_a_park(self, io, monkeypatch):
    def boom():
      raise ValueError("undecodable systemctl output")
    monkeypatch.setattr(d, "_park_lte", boom)
    g = self.guard()
    with pytest.raises(ValueError):
      d._lte_guard_tick(g, 0.0)
    assert g["parked"], "systemd may have taken the stop job: the guard must still start the service later"

  def test_exception_in_start_keeps_the_park(self, io, monkeypatch):
    g = self.guard()
    d._lte_guard_tick(g, 0.0)

    def boom():
      raise ValueError("undecodable systemctl output")
    monkeypatch.setattr(d, "_unpark_lte", boom)
    with pytest.raises(ValueError):
      d._lte_guard_tick(g, 31.0)
    assert g["parked"], "an exception during the start left the guard unparked with modem.service stopped"

  def test_healthy_lte_never_touches_modem(self, io):
    io["throttled"], io["has_ip"] = False, True
    g = self.guard()
    for t in range(0, 600, 20):
      d._lte_guard_tick(g, float(t))
    assert io["calls"] == [] and g == self.guard()

  def test_unpark_returns_systemctl_result(self, ran):
    _, result = ran
    assert d._unpark_lte() is True
    result["rc"] = 1
    assert d._unpark_lte() is False


class TestMainExit:
  @pytest.fixture
  def starts(self, monkeypatch):
    calls = []
    monkeypatch.setattr(d, "_unpark_lte", lambda timeout=None: calls.append("start") or True)
    monkeypatch.setattr(d.signal, "signal", lambda sig, h: None)  # keep pytest's own SIGTERM/SIGHUP handling
    return calls

  def test_start_at_daemon_start_and_after_a_parked_exit(self, starts, monkeypatch):
    def loop(g):
      assert starts == ["start"], "modem.service must be started at daemon start (an earlier instance may have parked it)"
      g["parked"] = True
      raise KeyboardInterrupt                      # manager stop
    monkeypatch.setattr(d, "_arbiter_loop", loop)
    with pytest.raises(KeyboardInterrupt):
      d.main()
    assert starts == ["start", "start"], "a park must not outlive the daemon"

  def test_exit_clears_on_priority_network(self, starts, monkeypatch):
    """uploadpref2pnw: nobody keeps the param up to date after this process, so uploads must wait."""
    params = d.Params()

    def loop(g):
      params.put_bool("OnPriorityNetwork", True, block=True)
      raise KeyboardInterrupt
    monkeypatch.setattr(d, "_arbiter_loop", loop)
    with pytest.raises(KeyboardInterrupt):
      d.main()
    assert params.get("OnPriorityNetwork") is False

  def test_sigterm_runs_the_exit_start(self, starts, monkeypatch):
    monkeypatch.setattr(d.signal, "signal", lambda sig, h: handlers.__setitem__(sig, h))
    handlers = {}

    def loop(g):
      g["parked"] = True
      handlers[d.signal.SIGHUP](d.signal.SIGHUP, None)  # tmux kill-session
    monkeypatch.setattr(d, "_arbiter_loop", loop)
    with pytest.raises(SystemExit):
      d.main()
    assert starts == ["start", "start"] and d.signal.SIGTERM in handlers

  def test_exit_start_ignores_further_signals_and_logs_failure(self, monkeypatch, mocker):
    set_to = {}
    monkeypatch.setattr(d.signal, "signal", lambda sig, h: set_to.__setitem__(sig, h))
    results = iter([True, False])               # daemon start works, the exit start fails
    timeouts = []
    monkeypatch.setattr(d, "_unpark_lte", lambda timeout=None: timeouts.append(timeout) or next(results))
    log = mocker.patch.object(d, "cloudlog")

    def loop(g):
      g["parked"] = True
      raise KeyboardInterrupt
    monkeypatch.setattr(d, "_arbiter_loop", loop)
    with pytest.raises(KeyboardInterrupt):
      d.main()
    assert set_to[d.signal.SIGINT] is d.signal.SIG_IGN and set_to[d.signal.SIGTERM] is d.signal.SIG_IGN
    assert log.error.call_count == 1
    assert timeouts[-1] is not None and timeouts[-1] < 5.0, "the exit start must end before manager's SIGKILL"

  def test_exit_during_the_start_up_start_still_starts(self, monkeypatch):
    monkeypatch.setattr(d.signal, "signal", lambda sig, h: None)
    calls = []

    def start(timeout=None):
      calls.append(timeout)
      if len(calls) == 1:
        raise KeyboardInterrupt                   # manager stop while the start-up start runs
      return True
    monkeypatch.setattr(d, "_unpark_lte", start)
    with pytest.raises(KeyboardInterrupt):
      d.main()
    assert len(calls) == 2, "an exit during the start-up start must still start modem.service"

  def test_healthy_lte_skips_the_journal(self, monkeypatch):
    monkeypatch.setattr(d, "_lte_has_ip", lambda: True)
    monkeypatch.setattr(d, "_lte_throttled_recently", lambda: pytest.fail("journal read with LTE up"))
    g = {"parked": False, "until": 0.0, "count": 0, "journal_from": -1000.0, "quiet": False}
    d._lte_guard_tick(g, 0.0)
    assert not g["parked"]

  def test_unparked_exit_does_not_touch_modem(self, starts, monkeypatch):
    def loop(g):
      raise KeyboardInterrupt
    monkeypatch.setattr(d, "_arbiter_loop", loop)
    with pytest.raises(KeyboardInterrupt):
      d.main()
    assert starts == ["start"]


def test_arbiter_restarts_after_a_crash():
  """A killed arbiter (no finally) must come back, so its start-up start brings a parked modem.service up again."""
  from openpilot.system.manager.process_config import managed_processes
  p = managed_processes["network_arbiterd"]
  assert p.restart_if_crash and p.should_run(False, None, None)
