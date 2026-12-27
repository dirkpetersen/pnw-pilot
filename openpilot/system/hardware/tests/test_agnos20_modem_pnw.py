"""agnos20pnw: the Tici hardware layer reads AGNOS 20's modem state (/dev/shm/modem) instead of ModemManager.

Fakes: a temp JSON file stands in for /dev/shm/modem, a temp route table for /proc/net/route (ppp0 / wlan0)."""
import json

import pytest

import openpilot.common.params as params_mod
import openpilot.common.hardware.comma.hardware as hw
from openpilot.system.hardware import hardwared
from openpilot.common.hardware.base import NetworkType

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
  t = hw.HardwareComma()
  t.state_file, t.route_file = state, route
  return t


def write_state(t, state):
  t.state_file.write_text(json.dumps(state))


def write_routes(t, *routes):
  # (iface, metric) or (iface, metric, mask): mask in /proc/net/route hex, 00000000 = a real default route
  lines = [f"{r[0]}\t00000000\t0101A8C0\t0003\t0\t0\t{r[1]}\t{r[2] if len(r) > 2 else '00000000'}\t0\t0\t0\n" for r in routes]
  t.route_file.write_text(ROUTE_HEADER + "".join(lines))


def fake_nm(monkeypatch, metered, asked=None):
  """NM fake: the device that owns iface has this `Metered` value."""
  def device_metered(iface):
    if asked is not None:
      asked.append(iface)
    return metered
  monkeypatch.setattr(hw, "nm_device_metered", device_metered)


def broken_nm(monkeypatch, error):
  def raises(iface):
    raise error
  monkeypatch.setattr(hw, "nm_device_metered", raises)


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
    monkeypatch.setattr(hw, "nm_device_metered", lambda iface: pytest.fail("NM used"))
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
    broken_nm(monkeypatch, RuntimeError("dbus timeout"))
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
    broken_nm(monkeypatch, RuntimeError("dbus timeout"))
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
      tici.get_imei()
    write_state(tici, CONNECTED)
    assert tici.get_imei() == CONNECTED["imei"]

  def test_network_info(self, tici, monkeypatch):
    monkeypatch.setattr(hw.HardwareComma, "get_device_type", lambda self: "tizi")
    write_state(tici, CONNECTED)
    info = tici.get_network_info()
    assert info["extra"] == CONNECTED["extra"] and info["operator"] == "Verizon" and info["technology"] == "LTE"

  @pytest.mark.parametrize("override", [
    {"channel": 66786, "band": "LTE BAND 66"},  # AWS-3 EARFCN, above UInt16
    {"channel": 68661, "band": "LTE BAND 71"},  # 600 MHz
    {"channel": None, "operator": None, "band": None, "state": None, "extra": None, "network_type": None},
  ])
  def test_network_info_fits_capnp(self, tici, monkeypatch, override):
    # hardwared assigns this dict to deviceState.networkInfo; a bad value raises there and kills its thread
    from openpilot.cereal import log
    monkeypatch.setattr(hw.HardwareComma, "get_device_type", lambda self: "tizi")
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
    from openpilot.cereal import log as capnp_log
    log = mocker.patch.object(swaglog, "cloudlog")
    monkeypatch.setattr(hw.HardwareComma, "get_device_type", lambda self: "tizi")
    write_state(tici, {**CONNECTED, "channel": True, "tx_bytes": "bad", "connected": 1, "operator": 7})
    ms = tici.get_modem_state()
    assert not {"channel", "tx_bytes", "connected", "operator"} & ms.keys() and ms["band"] == CONNECTED["band"]
    assert log.error.call_count == 1
    msg = capnp_log.Event.new_message()
    msg.init('deviceState')
    msg.deviceState.networkInfo = tici.get_network_info()
    assert tici.get_modem_data_usage() == (-1, 5000)

  def test_modem_temps_only_numbers(self, tici):
    from openpilot.cereal import log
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

  def test_null_fields_get_defaults(self, tici):
    write_state(tici, dict.fromkeys(CONNECTED))
    write_routes(tici, ("ppp0", 1000))
    assert tici.get_network_type() == NetworkType.none
    assert tici.get_network_metered(NetworkType.cell4G) is True
    assert tici.get_network_strength(NetworkType.cell4G) == hw.NetworkStrength.poor
    assert tici.get_modem_temperatures() == []
    assert tici.get_modem_data_usage() == (-1, -1)
    assert tici.get_sim_info()["sim_state"] == ["ABSENT"]

  def test_version_temps_usage(self, tici):
    assert tici.get_modem_data_usage() == (-1, -1)
    write_state(tici, CONNECTED)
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


class TestLpaLock:
  def test_lpa_holds_the_lock_of_modem_py(self, tmp_path, monkeypatch):
    # the LPA shares the AT port with AGNOS modem.py, which skips its polls while /dev/shm/modem.lock is held
    import fcntl
    import openpilot.common.esim.lpa as lpa
    assert lpa.LOCK_FILE == "/dev/shm/modem.lock"
    lock = tmp_path / "modem.lock"
    monkeypatch.setattr(lpa, "LOCK_FILE", str(lock))
    client = lpa.LPA.__new__(lpa.LPA)
    with client._acquire_lock(), open(lock) as other, pytest.raises(BlockingIOError):
      fcntl.flock(other, fcntl.LOCK_EX | fcntl.LOCK_NB)
    with open(lock) as other:
      fcntl.flock(other, fcntl.LOCK_EX | fcntl.LOCK_NB)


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
      fd = os.open(os.devnull, os.O_WRONLY)  # at_cmd() waits until the port takes data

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
