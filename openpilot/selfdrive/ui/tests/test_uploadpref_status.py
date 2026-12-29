"""uploadpref2pnw: the Firehose status row says whether drive files may go on this link."""
from types import SimpleNamespace

import pytest

from openpilot.cereal import messaging
from openpilot.selfdrive.ui.mici.layouts.settings import firehose

WAITS = "INACTIVE: waits for a preferred Wi-Fi (one not marked as metered)"


def _status(monkeypatch, network_type, metered, get_bool, uploads=True):
  ds = messaging.new_message('deviceState').deviceState
  ds.networkType, ds.networkMetered = network_type, metered
  monkeypatch.setattr(firehose, "ui_state", SimpleNamespace(sm={"deviceState": ds}))
  layout = SimpleNamespace(_params=SimpleNamespace(get_bool=get_bool, get=lambda k: uploads), RED="red", GREEN="green")
  return firehose.FirehoseLayoutBase._compute_status(layout)


@pytest.mark.parametrize("network_type,metered,preferred,expected", [
  ("none", False, True, ("INACTIVE: not connected", "red")),
  ("wifi", False, True, ("ACTIVE", "green")),
  ("wifi", True, True, ("ACTIVE", "green")),     # NM only guesses "metered": the uploader sends
  ("wifi", False, False, (WAITS, "red")),        # an unmetered phone hotspot that is not in the list
  ("cell4G", True, False, (WAITS, "red")),
  ("cell4G", False, True, (WAITS, "red")),
])
def test_status(monkeypatch, network_type, metered, preferred, expected):
  assert _status(monkeypatch, network_type, metered, lambda k: preferred) == expected


@pytest.mark.parametrize("uploads", [False, None])
def test_uploads_off_is_said(monkeypatch, uploads):
  assert _status(monkeypatch, "wifi", False, lambda k: True, uploads) == ("INACTIVE: Upload My Drives is off", "red")


def test_a_failed_check_is_not_shown_as_active(monkeypatch):
  def fail(k):
    raise RuntimeError("params")
  assert _status(monkeypatch, "wifi", False, fail) == ("UNKNOWN: status check failed", "red")
