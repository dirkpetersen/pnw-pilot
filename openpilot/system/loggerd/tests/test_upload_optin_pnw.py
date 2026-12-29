"""uploadoptin3pnw: nothing of the user leaves the device until "Upload My Drives" is ON. Each path that sends, off, unset, unreadable and on."""
import queue
import threading
import time
from types import SimpleNamespace

import pytest

import openpilot.system.loggerd.uploader as upl
from openpilot.common.params import Params
from openpilot.system.athena import athenad
from openpilot.system.loggerd import deleter
from openpilot.system.loggerd.tests.loggerd_tests_common import UploaderTestCase


class Broken:
  def get(self, key):
    raise OSError("bad disk")


@pytest.mark.parametrize("params, on", [
  (SimpleNamespace(get=lambda k: True), True),
  (SimpleNamespace(get=lambda k: False), False),
  (SimpleNamespace(get=lambda k: None), False),   # missing or empty file
  (Broken(), False),
])
def test_only_a_clear_on_counts_and_it_is_logged_once(monkeypatch, params, on):
  said = []
  monkeypatch.setattr(upl, "_uploads_state", None)
  monkeypatch.setattr(upl, "cloudlog", SimpleNamespace(warning=lambda m: said.append(("warning", m)), error=lambda m: said.append(("error", m))))
  assert [upl.uploads_on(params) for _ in range(3)] == [on] * 3
  assert len(said) == 1
  assert (said[0][0] == "error") == ("unreadable" in said[0][1])


def test_the_default_is_off():
  assert Params().get_default_value("UploadMyDrives") is False


class TestUploaderOptIn(UploaderTestCase):
  def run_main(self, monkeypatch, passes=5):
    """The real main loop on a preferred Wi-Fi with a file of each kind; returns the requests to the server."""
    self.make_file_with_data(self.seg_dir, "qlog.zst")
    self.make_file_with_data(self.seg_dir, "rlog.zst")
    self.make_file_with_data(self.seg_dir, "fcamera.hevc")
    self.make_file_with_data("boot", "0001.zst")
    sent, end, n = [], threading.Event(), [0]

    class Api:
      def __init__(self, dongle_id):
        pass

      def get_token(self):
        return "t"

      def get(self, endpoint, path=None, **kw):
        sent.append(path)
        return SimpleNamespace(status_code=200, text='{"url": "", "headers": {}}')

    real = upl.uploads_on

    def counted(params):
      n[0] += 1
      if n[0] > passes:
        end.set()
      return real(params)
    monkeypatch.setattr(upl, "Api", Api)
    monkeypatch.setattr(upl, "uploads_on", counted)
    monkeypatch.setattr(upl, "_firehose_network_guard", lambda *a: None)
    upl.main(end)
    return sent

  @pytest.mark.parametrize("at_home", [True, False])   # False: only device logs and the locator ping would go
  @pytest.mark.parametrize("value", [False, None])
  def test_off_or_unset_sends_nothing_and_counts_the_files(self, monkeypatch, value, at_home):
    self.params.put_bool("OnPriorityNetwork", at_home, block=True)
    if value is None:
      self.params.remove("UploadMyDrives")
    else:
      self.params.put_bool("UploadMyDrives", value, block=True)
    self.params.remove("UploadsWaiting")
    assert self.run_main(monkeypatch) == []
    time.sleep(0.2)   # the count is written by a thread
    assert self.params.get("UploadsWaiting") == 4

  def test_on_sends_as_before(self, monkeypatch):
    sent = self.run_main(monkeypatch, passes=40)
    assert sent[0] == "locator/ping"
    assert {p.split("/")[-1] for p in sent[1:]} == {"0001.zst", "qlog.zst", "rlog.zst", "fcamera.hevc"}

  def test_switched_off_during_a_loop_does_not_send_the_device_logs(self, monkeypatch):
    end = threading.Event()
    monkeypatch.setattr(upl.UploadLink, "pause_reason", lambda link: (end.set(), upl.UPLOADS_OFF)[1])
    monkeypatch.setattr(upl, "_firehose_network_guard", lambda *a: None)
    for step in ("step", "step_metered"):
      monkeypatch.setattr(upl.Uploader, step, lambda *a, **kw: pytest.fail("sent"))
    upl.main(end)

  def test_a_running_upload_stops_when_it_is_switched_off(self, monkeypatch):
    monkeypatch.setattr(upl, "LINK_CHECK_S", 0.0)
    u = upl.Uploader("0", str(self.seg_dir))
    u.link = upl.UploadLink()
    u._stop_if_link_lost(1)
    self.params.put_bool("UploadMyDrives", False, block=True)
    with pytest.raises(upl.UploadLinkLost, match=upl.UPLOADS_OFF):
      u._stop_if_link_lost(1)

  @pytest.mark.parametrize("cellular", [True, False])
  def test_athena_holds_every_file(self, monkeypatch, cellular):
    """Also a file that connect asked for with allow_cellular, and one that was queued before the switch-off."""
    self.params.put_bool("UploadMyDrives", False, block=True)
    end, held = threading.Event(), []
    monkeypatch.setattr(athenad, "upload_link", upl.UploadLink())
    monkeypatch.setattr(athenad, "upload_queue", queue.PriorityQueue())
    monkeypatch.setattr(athenad, "hold_reason", None)
    monkeypatch.setattr(athenad, "_do_upload", lambda *a: pytest.fail("sent"))
    monkeypatch.setattr(athenad, "retry_upload", lambda *a, **kw: (held.append(athenad.hold_reason), end.set()))
    monkeypatch.setattr(athenad.cloudlog, "exception", lambda m: pytest.fail(m))
    item = athenad.UploadItem(path="_", url="_", headers={}, created_at=int(time.time() * 1000), id="a", allow_cellular=cellular)  # noqa: TID251
    athenad.upload_queue.put_nowait(item)
    athenad.upload_handler(end)
    assert held == [upl.UPLOADS_OFF]
    with pytest.raises(athenad.AbortTransferException):
      athenad.cb(item, 0, 1, 1)

  def test_athena_refuses_a_request_with_the_reason(self, monkeypatch):
    self.params.put_bool("UploadMyDrives", False, block=True)
    monkeypatch.setattr(athenad, "upload_queue", queue.PriorityQueue())
    self.make_file_with_data(self.seg_dir, "qlog.zst")
    with pytest.raises(Exception, match="Upload My Drives"):
      athenad.uploadFileToUrl(f"{self.seg_dir}/qlog.zst", "http://localhost/x", {})
    assert athenad.upload_queue.empty()

  def test_athena_does_not_forward_the_device_log(self, monkeypatch):
    self.params.put_bool("UploadMyDrives", False, block=True)
    end = threading.Event()
    monkeypatch.setattr(athenad, "PC", False)
    monkeypatch.setattr(athenad, "upload_link", upl.UploadLink())
    monkeypatch.setattr(athenad, "get_logs_to_send_sorted", lambda: ["swaglog.1"])
    monkeypatch.setattr(athenad, "LOG_FORWARD_RECHECK_S", 0.01)
    monkeypatch.setattr(athenad, "send_queue_push", lambda *a: pytest.fail("sent"))
    monkeypatch.setattr(athenad.cloudlog, "exception", lambda m: pytest.fail(m))
    threading.Timer(0.3, end.set).start()
    athenad.log_handler(end)

  @pytest.mark.parametrize("value, alerts", [(True, 1), (None, 1), (False, 0)])
  def test_the_loss_alert_is_not_for_someone_who_keeps_uploads_off(self, monkeypatch, value, alerts):
    from openpilot.selfdrive.selfdrived import alertmanager
    from openpilot.selfdrive.car import accdrop_pnw
    shown, records = [], []
    monkeypatch.setattr(alertmanager, "set_offroad_alert", lambda *a, **kw: shown.append(a))
    monkeypatch.setattr(accdrop_pnw, "append_to_ces_log", records.append)
    if value is None:
      self.params.remove("UploadMyDrives")
    else:
      self.params.put_bool("UploadMyDrives", value, block=True)
    deleter.report_unuploaded_loss("seg", ["rlog.zst"], 1, deleter.new_loss_totals())
    assert (len(shown), len(records)) == (alerts, 1)
