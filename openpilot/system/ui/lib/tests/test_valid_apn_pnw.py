"""agnos20pnw: GsmApn goes unescaped into AGNOS 20 modem.py's AT+CGDCONT, so the settings UI only stores safe APNs."""
import pytest

from openpilot.system.ui.lib.wifi_manager import valid_apn


@pytest.mark.parametrize("apn", ["fast.t-mobile.com", "vzwinternet", "wholesale", "internet.example_1", "A" * 100])
def test_valid(apn):
  assert valid_apn(apn)


@pytest.mark.parametrize("apn", ["", '"vzwinternet"', 'fast.t-mobile.com"', "a;b", "a b", "apn\r", "A" * 101])
def test_invalid(apn):
  assert not valid_apn(apn)
