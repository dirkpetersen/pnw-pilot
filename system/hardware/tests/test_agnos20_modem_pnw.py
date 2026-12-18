"""agnos20pnw: the Tici hardware layer reads AGNOS 20's modem state (/dev/shm/modem) instead of ModemManager.

Fakes: a temp JSON file stands in for /dev/shm/modem, a temp route table for /proc/net/route (ppp0 / wlan0)."""
import json
import time

import pytest

import openpilot.common.params as params_mod
import openpilot.system.hardware.tici.hardware as hw
from openpilot.system.hardware import hardwared
from openpilot.system.hardware.base import NetworkType

ROUTE_HEADER = "Iface\tDestination\tGateway\tFlags\tRefCnt\tUse\tMetric\tMask\tMTU\tWindow\tIRTT\n"

# what AGNOS 20.8 modem.py publishes while connected (keys from its INITIAL_STATE)
CONNECTED = {
  "seconds_since_boot": 123.4, "state": "CONNECTED", "connected": True, "ip_address": "10.17.1.2",
  "iccid": "89148000001234567890", "mcc_mnc": "311480", "imei": "861234567890123", "modem_version": "EG25GGBR07A08M2G",
  "signal_strength": 20, "signal_quality": 64, "network_type": "lte", "operator": "Verizon", "band": "LTE BAND 13",
  "channel": 5230, "registration": "home", "temperatures": [31, 33, 30], "tx_bytes": 1000, "rx_bytes": 5000,
  "extra": "servingcell,NOCONN,LTE,FDD,311,480,1A2B3C4,123,5230,13,3,3,6F01,-95,-11,-65,14,40",
}


REAL_ROUTE_IFACE = hw.get_default_route_iface  # the real parser, pointed at the fake route table below


class FakeParams:
  values: dict = {}

  def get(self, key):
    return self.values.get(key)


@pytest.fixture
def tici(tmp_path, monkeypatch):
  state = tmp_path / "modem"
  route = tmp_path / "route"
  route.write_text(ROUTE_HEADER)
  monkeypatch.setattr(hw, "MODEM_STATE_PATH", str(state))
  monkeypatch.setattr(hw, "get_default_route_iface", lambda: REAL_ROUTE_IFACE(str(route)))
  monkeypatch.setattr(params_mod, "Params", FakeParams)
  FakeParams.values = {"GsmMetered": True}
  t = hw.Tici()
  t.state_file, t.route_file = state, route
  return t


def write_state(t, state):
  t.state_file.write_text(json.dumps(state))


def write_routes(t, *routes):
  # (iface, metric) or (iface, metric, mask): mask in /proc/net/route hex, 00000000 = a real default route
  lines = [f"{r[0]}\t00000000\t0101A8C0\t0003\t0\t0\t{r[1]}\t{r[2] if len(r) > 2 else '00000000'}\t0\t0\t0\n" for r in routes]
  t.route_file.write_text(ROUTE_HEADER + "".join(lines))


def fake_nm(monkeypatch, metered, asked=None):
  """NM D-Bus fake: GetDeviceByIpIface(iface) -> a device whose Metered is `metered`."""
  class Dev:
    def Get(self, iface, prop, **kw):
      assert prop == 'Metered'
      return metered

  class Nm:
    def GetDeviceByIpIface(self, iface, **kw):
      if asked is not None:
        asked.append(iface)
      return f"/dev/{iface}"

  class Bus:
    def get_object(self, *a):
      return Dev()

  monkeypatch.setattr(hw.Tici, "nm", property(lambda self: Nm()))
  monkeypatch.setattr(hw.Tici, "bus", property(lambda self: Bus()))


class TestModemState:
  def test_missing_file_is_empty(self, tici):
    assert tici.get_modem_state() == {}

  def test_bad_json_is_empty(self, tici):
    tici.state_file.write_text("{not json")
    assert tici.get_modem_state() == {}

  def test_reads_state(self, tici):
    write_state(tici, CONNECTED)
    assert tici.get_modem_state()["operator"] == "Verizon"


class TestNetworkType:
  def test_wifi_default_route_wins_over_ppp0(self, tici):
    write_state(tici, CONNECTED)
    write_routes(tici, ("ppp0", 1000), ("wlan0", 600))
    assert tici.get_network_type() == NetworkType.wifi

  def test_ppp0_only_is_lte(self, tici):
    write_state(tici, CONNECTED)
    write_routes(tici, ("ppp0", 1000))
    assert tici.get_network_type() == NetworkType.cell4G

  @pytest.mark.parametrize("nt, expected", [("nr", NetworkType.cell5G), ("utran", NetworkType.cell3G), ("gsm", NetworkType.cell2G)])
  def test_cell_generations(self, tici, nt, expected):
    write_state(tici, {**CONNECTED, "network_type": nt})
    write_routes(tici, ("ppp0", 1000))
    assert tici.get_network_type() == expected

  def test_hotspot_uses_modem(self, tici):
    # wlan0 as AP has no default route; the tethering uplink is ppp0 (modem.py's metric 1000 route)
    write_state(tici, CONNECTED)
    write_routes(tici, ("ppp0", 1000))
    assert tici.get_network_type() == NetworkType.cell4G

  def test_stale_connected_state_without_ppp0_route_is_none(self, tici):
    # modem.py hung: its file still says connected, but no route goes over the modem
    write_state(tici, CONNECTED)
    assert tici.get_network_type() == NetworkType.none

  def test_uppercase_generation(self, tici):
    write_state(tici, {**CONNECTED, "network_type": "LTE"})
    write_routes(tici, ("ppp0", 1000))
    assert tici.get_network_type() == NetworkType.cell4G

  def test_not_connected_is_none(self, tici):
    write_state(tici, {**CONNECTED, "connected": False, "state": "SEARCHING"})
    assert tici.get_network_type() == NetworkType.none

  def test_no_modem_state_is_none(self, tici):
    assert tici.get_network_type() == NetworkType.none


class TestCellMetered:
  def test_gsm_metered_on(self, tici):
    write_state(tici, CONNECTED)
    write_routes(tici, ("ppp0", 1000))
    assert tici.get_network_metered(NetworkType.cell4G) is True

  def test_gsm_metered_off(self, tici):
    write_state(tici, CONNECTED)
    write_routes(tici, ("ppp0", 1000))
    FakeParams.values = {"GsmMetered": False}
    assert tici.get_network_metered(NetworkType.cell4G) is False

  def test_unset_param_is_metered(self, tici):
    # an absent fact must never become a cheap link
    write_state(tici, CONNECTED)
    write_routes(tici, ("ppp0", 1000))
    FakeParams.values = {}
    assert tici.get_network_metered(NetworkType.cell4G) is True

  def test_webbing_sim_is_metered_even_if_param_off(self, tici):
    write_state(tici, {**CONNECTED, "iccid": hw.WEBBING_ICCID_PREFIX + "000000000001"})
    write_routes(tici, ("ppp0", 1000))
    FakeParams.values = {"GsmMetered": False}
    assert tici.get_network_metered(NetworkType.cell4G) is True

  def test_cell_never_asks_networkmanager(self, tici, monkeypatch):
    # LTE is outside NM on AGNOS 20; a cell answer must not depend on the NM D-Bus at all
    monkeypatch.setattr(hw.Tici, "nm", property(lambda self: (_ for _ in ()).throw(AssertionError("NM used"))))
    write_state(tici, CONNECTED)
    write_routes(tici, ("ppp0", 1000))
    FakeParams.values = {"GsmMetered": False}
    assert tici.get_network_metered(NetworkType.cell4G) is False


class TestPpp0AlwaysMetered:
  """A live ppp0 default route must never read unmetered, whatever the modem state says (or lacks)."""

  @pytest.mark.parametrize("state", [
    {**CONNECTED, "network_type": "unknown"},  # first poll lost the AT port to the LPA/qcomgpsd
    {**CONNECTED, "network_type": "cdma"},     # a name we do not map
    {},                                        # no modem state at all
  ])
  def test_ppp0_route_is_metered(self, tici, state):
    if state:
      write_state(tici, state)
    write_routes(tici, ("ppp0", 1000))
    nt = tici.get_network_type()
    assert nt == NetworkType.none
    assert tici.get_network_metered(nt) is True

  def test_split_route_is_not_a_default_route(self, tici):
    # a VPN's 0.0.0.0/1 (mask 0x80, little-endian hex) at metric 0 must not hide the ppp0 default route
    write_state(tici, CONNECTED)
    write_routes(tici, ("tailscale0", 0, "00000080"), ("ppp0", 1000))
    nt = tici.get_network_type()
    assert nt == NetworkType.cell4G
    assert tici.get_network_metered(NetworkType.none) is True

  def test_unreadable_route_is_metered_and_logged(self, tici, mocker):
    import openpilot.common.swaglog as swaglog
    log = mocker.patch.object(swaglog, "cloudlog")
    tici.route_file.unlink()
    assert tici.get_network_metered(NetworkType.none) is True
    assert log.exception.call_count == 1

  def test_webbing_unknown_iccid_is_metered(self, tici):
    # no ICCID known: it may be a Webbing SIM, so GsmMetered=off must not make it cheap
    write_state(tici, {**CONNECTED, "iccid": ""})
    write_routes(tici, ("ppp0", 1000))
    FakeParams.values = {"GsmMetered": False}
    assert tici.get_network_metered(NetworkType.cell4G) is True

  def test_wlan_route_after_type_none_asks_nm(self, tici, monkeypatch, mocker):
    # wlan0 took the route after get_network_type() said none: NM decides, here it fails -> metered
    import openpilot.common.swaglog as swaglog
    log = mocker.patch.object(swaglog, "cloudlog")
    monkeypatch.setattr(hw.Tici, "nm", property(lambda self: (_ for _ in ()).throw(RuntimeError("dbus timeout"))))
    write_routes(tici, ("wlan0", 600))
    assert tici.get_network_metered(NetworkType.none) is True
    assert log.warning.call_count == 1

  def test_unknown_route_iface_is_metered(self, tici, mocker):
    # e.g. a VPN /0 route over ppp0, or a USB tether: unknown cost, so metered, and logged
    import openpilot.common.swaglog as swaglog
    log = mocker.patch.object(swaglog, "cloudlog")
    write_routes(tici, ("tun0", 0), ("ppp0", 1000))
    nt = tici.get_network_type()
    assert nt == NetworkType.none
    assert tici.get_network_metered(nt) is True
    assert log.warning.call_count == 1 and "unknown default route" in log.warning.call_args[0][0]

  def test_nm_asked_about_the_route_device(self, tici, monkeypatch):
    # not NM's PrimaryConnection, which can be another link than the one the route uses
    asked = []
    fake_nm(monkeypatch, hw.NMMetered.NM_METERED_YES, asked)
    write_routes(tici, ("wlan1", 600))
    assert tici.get_network_metered(NetworkType.wifi) is True
    assert asked == ["wlan1"]

  def test_cell_type_but_route_now_metered_wifi(self, tici, monkeypatch):
    # get_network_type() saw ppp0, then a metered WiFi took the route: GsmMetered=off must not decide
    fake_nm(monkeypatch, hw.NMMetered.NM_METERED_YES)
    write_state(tici, CONNECTED)
    write_routes(tici, ("wlan0", 600), ("ppp0", 1000))
    FakeParams.values = {"GsmMetered": False}
    assert tici.get_network_metered(NetworkType.cell4G) is True

  def test_cell_type_but_route_gone_is_metered(self, tici):
    write_state(tici, CONNECTED)
    FakeParams.values = {"GsmMetered": False}
    assert tici.get_network_metered(NetworkType.cell4G) is True

  @pytest.mark.parametrize("routes", [(), (("tun0", 0),)])
  def test_wifi_route_gone_is_metered(self, tici, routes):
    # get_network_type() said wifi, then wlan0's route left: no route yet, or an unknown link
    write_routes(tici, *routes)
    assert tici.get_network_metered(NetworkType.wifi) is True

  @pytest.mark.parametrize("metered, expected", [
    (hw.NMMetered.NM_METERED_GUESS_NO, False), (hw.NMMetered.NM_METERED_NO, False),
    (hw.NMMetered.NM_METERED_GUESS_YES, True), (hw.NMMetered.NM_METERED_UNKNOWN, True),
  ])
  def test_nm_metered_values(self, tici, monkeypatch, metered, expected):
    fake_nm(monkeypatch, metered)
    write_routes(tici, ("wlan0", 600))
    assert tici.get_network_metered(NetworkType.wifi) is expected

  def test_unmapped_generation_on_ppp0_is_logged(self, tici, mocker):
    import openpilot.common.swaglog as swaglog
    log = mocker.patch.object(swaglog, "cloudlog")
    write_state(tici, {**CONNECTED, "network_type": "unknown"})
    write_routes(tici, ("ppp0", 1000))
    assert tici.get_network_type() == NetworkType.none
    assert log.warning.call_count == 1

  def test_no_route_none_is_unmetered(self, tici):
    # nothing is up: nothing can cost money, and NM is not asked
    write_state(tici, {**CONNECTED, "connected": False})
    assert tici.get_network_metered(NetworkType.none) is False


class TestWifiMeteredNmFailure:
  def test_nm_failure_is_metered_and_logged(self, tici, monkeypatch, mocker):
    import openpilot.common.swaglog as swaglog
    log = mocker.patch.object(swaglog, "cloudlog")
    monkeypatch.setattr(hw.Tici, "nm", property(lambda self: (_ for _ in ()).throw(RuntimeError("dbus timeout"))))
    write_routes(tici, ("wlan0", 600))
    assert tici.get_network_metered(NetworkType.wifi) is True
    assert log.warning.call_count == 1


class TestModemFields:
  def test_strength_from_signal_quality(self, tici):
    write_state(tici, CONNECTED)
    assert tici.get_network_strength(NetworkType.cell4G) == hw.NetworkStrength.good

  def test_sim_info(self, tici):
    write_state(tici, CONNECTED)
    info = tici.get_sim_info()
    assert info["sim_id"] == CONNECTED["iccid"] and info["sim_state"] == ["READY"] and info["data_connected"] is True
    tici.state_file.unlink()
    assert tici.get_sim_info()["sim_state"] == ["ABSENT"]

  def test_imei_raises_until_known(self, tici):
    with pytest.raises(RuntimeError):
      tici.get_imei(0)
    write_state(tici, CONNECTED)
    assert tici.get_imei(0) == CONNECTED["imei"]
    assert tici.get_imei(1) == ""

  def test_network_info_keeps_0111_extra_layout(self, tici, monkeypatch):
    monkeypatch.setattr(hw.Tici, "get_device_type", lambda self: "tizi")
    monkeypatch.setattr(hw.iwlist, "scan", lambda: None)
    write_state(tici, CONNECTED)
    info = tici.get_network_info()
    assert info["extra"].startswith("NOCONN,LTE,") and info["operator"] == "Verizon" and info["technology"] == "LTE"
    lte = tici.get_networks()["lte"][0]
    assert (lte["mcc"], lte["mnc"], lte["cid"]) == (311, 480, 0x1A2B3C4)

  @pytest.mark.parametrize("override", [
    {"channel": 66786, "band": "LTE BAND 66"},  # AWS-3 EARFCN, above UInt16
    {"channel": 68661, "band": "LTE BAND 71"},  # 600 MHz
    {"channel": None, "operator": None, "band": None, "state": None, "extra": None, "network_type": None},
  ])
  def test_network_info_fits_capnp(self, tici, monkeypatch, override):
    # hardwared assigns this dict to deviceState.networkInfo; a bad value raises there and kills its thread
    from cereal import log
    monkeypatch.setattr(hw.Tici, "get_device_type", lambda self: "tizi")
    write_state(tici, {**CONNECTED, **override})
    info = tici.get_network_info()
    msg = log.Event.new_message()
    msg.init('deviceState')
    msg.deviceState.networkInfo = info
    if isinstance(override.get("channel"), int):
      assert msg.deviceState.networkInfo.channel == 0

  def test_unreadable_state_is_empty_and_logged(self, tici, monkeypatch, mocker):
    import openpilot.common.swaglog as swaglog
    log = mocker.patch.object(swaglog, "cloudlog")
    write_state(tici, CONNECTED)
    def deny(*a, **kw):
      raise PermissionError("denied")
    monkeypatch.setattr("builtins.open", deny)
    assert tici.get_modem_state() == {}
    assert log.error.call_count == 1

  def test_missing_state_is_not_logged_here(self, tici, mocker):
    # hardwared's report_modem_state() logs the missing file once per change, not every reader on every call
    import openpilot.common.swaglog as swaglog
    log = mocker.patch.object(swaglog, "cloudlog")
    assert tici.get_modem_state() == {}
    assert log.error.call_count == 0

  def test_wrong_types_are_dropped_and_logged(self, tici, monkeypatch, mocker):
    import openpilot.common.swaglog as swaglog
    from cereal import log as capnp_log
    log = mocker.patch.object(swaglog, "cloudlog")
    monkeypatch.setattr(hw.Tici, "get_device_type", lambda self: "tizi")
    write_state(tici, {**CONNECTED, "channel": True, "tx_bytes": "bad", "connected": 1, "operator": 7})
    ms = tici.get_modem_state()
    assert not {"channel", "tx_bytes", "connected", "operator"} & ms.keys() and ms["band"] == CONNECTED["band"]
    assert log.error.call_count == 1
    msg = capnp_log.Event.new_message()
    msg.init('deviceState')
    msg.deviceState.networkInfo = tici.get_network_info()
    assert tici.get_modem_data_usage() == (-1, 5000)

  def test_modem_temps_only_numbers(self, tici):
    from cereal import log
    write_state(tici, {**CONNECTED, "temperatures": [31, None, "x", True, 30.5]})
    temps = tici.get_modem_temperatures()
    assert temps == [31, 30.5]
    msg = log.Event.new_message()
    msg.init('deviceState')
    msg.deviceState.modemTempC = temps
    write_state(tici, {**CONNECTED, "temperatures": "31,33"})
    assert tici.get_modem_temperatures() == []

  def test_dropped_modem_temps_are_logged(self, tici, mocker):
    import openpilot.common.swaglog as swaglog
    log = mocker.patch.object(swaglog, "cloudlog")
    write_state(tici, CONNECTED)
    tici.get_modem_temperatures()
    assert log.error.call_count == 0
    write_state(tici, {**CONNECTED, "temperatures": [None, "bad"]})
    assert tici.get_modem_temperatures() == []
    assert log.error.call_count == 1

  def test_reboot_modem_power_cycles_via_lte_sh(self, tici, monkeypatch, mocker):
    # AGNOS 20.8: systemctl restart modem does not power cycle the modem; lte.sh does (upstream e3ede2a5b)
    import openpilot.common.swaglog as swaglog
    log = mocker.patch.object(swaglog, "cloudlog")
    ran = []
    def run(cmd, **kw):
      ran.append(cmd)
      return hw.subprocess.CompletedProcess(cmd, 1, "", "gpio busy")
    monkeypatch.setattr(hw.subprocess, "run", run)
    tici.reboot_modem()
    assert ran == [["/usr/comma/lte/lte.sh", "start"]]
    assert log.error.call_count == 1

  def test_reboot_modem_timeout_is_logged(self, tici, monkeypatch, mocker):
    import subprocess
    import openpilot.common.swaglog as swaglog
    log = mocker.patch.object(swaglog, "cloudlog")
    def hang(*a, **kw):
      assert kw.get("timeout")
      raise subprocess.TimeoutExpired(a[0], kw["timeout"])
    monkeypatch.setattr(hw.subprocess, "run", hang)
    tici.reboot_modem()
    assert log.error.call_count == 1

  def test_null_fields_get_defaults(self, tici):
    write_state(tici, dict.fromkeys(CONNECTED))
    write_routes(tici, ("ppp0", 1000))
    assert tici.get_network_type() == NetworkType.none
    assert tici.get_network_metered(NetworkType.cell4G) is True
    assert tici.get_network_strength(NetworkType.cell4G) == hw.NetworkStrength.poor
    assert tici.get_modem_temperatures() == []
    assert tici.get_modem_data_usage() == (-1, -1)
    assert tici.get_modem_version() is None
    assert tici.get_sim_info()["sim_state"] == ["ABSENT"]

  def test_version_temps_usage(self, tici):
    assert tici.get_modem_version() is None
    assert tici.get_modem_data_usage() == (-1, -1)
    write_state(tici, CONNECTED)
    assert tici.get_modem_version() == CONNECTED["modem_version"]
    assert tici.get_modem_temperatures() == [31, 33, 30]
    assert tici.get_modem_data_usage() == (1000, 5000)


class TestReportModemState:
  def test_logs_only_on_change(self, mocker):
    log = mocker.patch.object(hardwared, "cloudlog")
    ok = hardwared.report_modem_state({}, None)
    assert ok is False and log.error.call_count == 1
    ok = hardwared.report_modem_state({}, ok)
    assert log.error.call_count == 1
    ok = hardwared.report_modem_state(CONNECTED, ok)
    assert ok is True and log.warning.call_count == 1
    hardwared.report_modem_state(CONNECTED, ok)
    assert log.warning.call_count == 1 and log.error.call_count == 1

  def test_present_at_start_is_quiet(self, mocker):
    log = mocker.patch.object(hardwared, "cloudlog")
    assert hardwared.report_modem_state(CONNECTED, None) is True
    assert log.error.call_count == 0 and log.warning.call_count == 0


class TestLpaAtClient:
  """The LPA shares the AT port with AGNOS modem.py: every command must hold /dev/shm/modem.lock."""

  def test_query_holds_modem_lock(self, tmp_path, monkeypatch):
    import fcntl
    import os
    import openpilot.system.hardware.tici.lpa as lpa
    lock = tmp_path / "modem.lock"
    monkeypatch.setattr(lpa, "LOCK_FILE", str(lock))
    held = []

    def lock_held():
      # another process (modem.py uses LOCK_NB) must be locked out right now
      fd = os.open(str(lock), os.O_RDWR)
      try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        return False
      except BlockingIOError:
        return True
      finally:
        os.close(fd)

    opened = []

    class FakeSerial:
      def __init__(self, *a, **kw):
        # the open itself sets termios on the shared tty: it must happen under the lock too
        held.append(("open", lock_held(), kw.get("write_timeout")))
        self.lines = []
        opened.append(self)
        self.closed = False
      def __enter__(self):
        return self
      def __exit__(self, *a):
        self.closed = True
        return False
      def reset_input_buffer(self):
        pass
      def write(self, data):
        held.append(("write", lock_held()))
        self.lines = [b"+CCHO: 3\r\n", b"OK\r\n"]
      def readline(self):
        return self.lines.pop(0) if self.lines else b""

    monkeypatch.setattr(lpa.serial, "Serial", FakeSerial)
    c = lpa.AtClient(lpa.DEFAULT_DEVICE, lpa.DEFAULT_BAUD, 1.0, debug=False)
    assert held == []  # nothing opened before the first command
    assert c.query('AT+CCHO="X"') == ["+CCHO: 3"]
    assert held == [("open", True, 1.0), ("write", True)]
    # the port is closed again: no fd survives a modem.service restart
    assert len(opened) == 1 and opened[0].closed
    # and released afterwards
    fd = os.open(str(lock), os.O_RDWR)
    fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    os.close(fd)

  def test_lock_wait_has_a_time_limit(self, tmp_path, monkeypatch):
    import fcntl
    import os
    import openpilot.system.hardware.tici.lpa as lpa
    lock = tmp_path / "modem.lock"
    monkeypatch.setattr(lpa, "LOCK_FILE", str(lock))
    monkeypatch.setattr(lpa, "LOCK_TIMEOUT_S", 0.2)
    opened = []
    monkeypatch.setattr(lpa.serial, "Serial", lambda *a, **kw: opened.append(1))
    holder = os.open(str(lock), os.O_CREAT | os.O_RDWR)
    fcntl.flock(holder, fcntl.LOCK_EX)  # another process (modem.py) holds the port
    try:
      c = lpa.AtClient(lpa.DEFAULT_DEVICE, lpa.DEFAULT_BAUD, 1.0, debug=False)
      with pytest.raises(TimeoutError, match="held by another process"):
        c.query("AT")
      assert opened == []
    finally:
      os.close(holder)

  def test_endless_urcs_end_the_reply(self, tmp_path, monkeypatch):
    import openpilot.system.hardware.tici.lpa as lpa
    monkeypatch.setattr(lpa, "LOCK_FILE", str(tmp_path / "modem.lock"))
    monkeypatch.setattr(lpa, "REPLY_TIMEOUT_S", 0.2)

    class UrcSerial:
      def __init__(self, *a, **kw):
        pass
      def __enter__(self):
        return self
      def __exit__(self, *a):
        return False
      def reset_input_buffer(self):
        pass
      def write(self, data):
        pass
      def readline(self):
        time.sleep(0.001)
        n.append(1)
        assert len(n) < 5000, "the reply has no time limit"
        return b"+CEREG: 1\r\n"  # never OK
    n = []
    monkeypatch.setattr(lpa.serial, "Serial", UrcSerial)
    c = lpa.AtClient(lpa.DEFAULT_DEVICE, lpa.DEFAULT_BAUD, 1.0, debug=False)
    with pytest.raises(TimeoutError, match="no OK/ERROR"):
      c.query("AT")

  def test_failed_first_open_is_retried(self, monkeypatch):
    import openpilot.system.hardware.tici.lpa as lpa
    calls = []

    class FakeClient:
      def __init__(self, *a, **kw):
        pass
      def open_isdr(self):
        calls.append(1)
        if len(calls) == 1:
          raise lpa.serial.SerialException("modem.service restarting")
      def close(self):
        pass

    monkeypatch.setattr(lpa, "AtClient", FakeClient)
    monkeypatch.setattr(lpa.TiciLPA, "_instance", None)
    monkeypatch.setattr(lpa.atexit, "register", lambda f: None)
    with pytest.raises(lpa.serial.SerialException):
      lpa.TiciLPA()
    lpa.TiciLPA()
    assert len(calls) == 2

  def test_unopenable_port_raises(self, tmp_path, monkeypatch):
    import openpilot.system.hardware.tici.lpa as lpa
    def boom(*a, **kw):
      raise lpa.serial.SerialException("no such port")
    monkeypatch.setattr(lpa.serial, "Serial", boom)
    monkeypatch.setattr(lpa, "LOCK_FILE", str(tmp_path / "modem.lock"))
    c = lpa.AtClient(lpa.DEFAULT_DEVICE, lpa.DEFAULT_BAUD, 1.0, debug=False)
    with pytest.raises(lpa.serial.SerialException):
      c.open_isdr()


class TestQcomgpsdAtLock:
  """qcomgpsd's AT commands must hold the lock AGNOS modem.py takes (it skips its own polls while held)."""

  def test_at_cmd_holds_modem_lock(self, tmp_path, monkeypatch):
    import fcntl
    import os
    import openpilot.system.qcomgpsd.qcomgpsd as q
    lock = tmp_path / "modem.lock"
    monkeypatch.setattr(q, "AT_LOCK", str(lock))
    held = []

    class FakeSerial:
      def __init__(self, *a, **kw):
        self.lines = []
      def __enter__(self):
        return self
      def __exit__(self, *a):
        return False
      def reset_input_buffer(self):
        pass
      def write(self, data):
        fd = os.open(str(lock), os.O_RDWR)
        try:
          fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
          held.append(False)
        except BlockingIOError:
          held.append(True)
        finally:
          os.close(fd)
        self.lines = [b"+QGPS: 1\r\n", b"OK\r\n"]
      def readline(self):
        return self.lines.pop(0) if self.lines else b""

    monkeypatch.setattr(q, "Serial", FakeSerial)
    assert q.at_cmd("AT+QGPS?") == "+QGPS: 1"
    assert held == [True]
