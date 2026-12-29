import requests
import threading
import time
import raylib_nb as rl

from openpilot.common.api import api_get
from openpilot.common.params import Params
from openpilot.common.realtime import drop_realtime
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ui.lib.api_helpers import get_token
from openpilot.selfdrive.ui.ui_state import ui_state, device
from openpilot.system.athena.registration import UNREGISTERED_DONGLE_ID
from openpilot.selfdrive.ui.mici.widgets.button import GreyBigButton
from openpilot.system.ui.lib.application import gui_app, FontWeight, TextAlignmentVertical
from openpilot.system.ui.lib.multilang import tr, tr_noop
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.scroller import NavScroller

CARDS = [
  tr_noop("openpilot learns to drive by watching humans, like you, drive."),
  tr_noop("Firehose Mode maximizes your training data uploads to improve openpilot."),
  tr_noop("More data means bigger models, which means better driving."),
  tr_noop("For maximum effectiveness, bring your device inside weekly."),
  tr_noop("Connect it to a good USB-C adapter and Wi-Fi."),
  tr_noop("Firehose Mode also works while you're driving, but only on a Wi-Fi in your list of preferred networks."),
]

class FirehoseLayoutBase(Widget):
  PARAM_KEY = "ApiCache_FirehoseStats"
  GREEN = rl.Color(46, 204, 113, 255)
  RED = rl.Color(231, 76, 60, 255)
  GRAY = rl.Color(68, 68, 68, 255)
  LIGHT_GRAY = rl.Color(228, 228, 228, 255)
  UPDATE_INTERVAL = 30  # seconds

  def __init__(self):
    super().__init__()
    self._params = Params()
    self._session = requests.Session()  # reuse session to reduce SSL handshake overhead
    self._segment_count = self._get_segment_count()

    self._status: tuple[str, rl.Color] | None = None
    self._status_t = 0.0

    self._running = True
    self._update_thread = threading.Thread(target=self._update_loop, daemon=True)
    self._update_thread.start()

  def __del__(self):
    self._running = False
    try:
      if self._update_thread and self._update_thread.is_alive():
        self._update_thread.join(timeout=1.0)
    except Exception:
      pass

  def _get_segment_count(self) -> int:
    stats = self._params.get(self.PARAM_KEY)
    if not stats:
      return 0
    try:
      return int(stats.get("firehose", 0))
    except Exception:
      cloudlog.exception(f"Failed to decode firehose stats: {stats}")
      return 0

  def _get_status(self) -> tuple[str, rl.Color]:
    # uploadgate2pnw2: called more than once per drawn frame, and it reads params: 1 Hz is enough
    now = time.monotonic()
    if self._status is None or now - self._status_t >= 1.0:
      self._status, self._status_t = self._compute_status(), now
    return self._status

  def _compute_status(self) -> tuple[str, rl.Color]:
    # uploadgate2pnw2: report the gate that ACTUALLY runs (uploader.upload_pause_reason), not comma's stock
    # metered-and-connected check: that painted a green "ACTIVE" on links where drive files are in fact held.
    network_type = ui_state.sm["deviceState"].networkType
    if network_type == 0:
      return tr("INACTIVE: not connected"), self.RED

    try:
      from openpilot.system.loggerd.uploader import upload_pause_reason, uploads_on
      if not uploads_on(self._params):
        return tr("INACTIVE: Upload My Drives is off"), self.RED
      if upload_pause_reason(network_type.raw, self._params.get_bool("OnPriorityNetwork")) is not None:
        return tr("INACTIVE: waits for a preferred Wi-Fi (one not marked as metered)"), self.RED
    except Exception:
      # never let the settings panel raise, and never call an unknown state active
      cloudlog.exception("firehose status check failed")
      return tr("UNKNOWN: status check failed"), self.RED
    return tr("ACTIVE"), self.GREEN

  def _fetch_firehose_stats(self):
    try:
      dongle_id = self._params.get("DongleId")
      if not dongle_id or dongle_id == UNREGISTERED_DONGLE_ID:
        return
      identity_token = get_token(dongle_id)
      response = api_get(f"v1/devices/{dongle_id}/firehose_stats", access_token=identity_token, session=self._session)
      if response.status_code == 200:
        data = response.json()
        self._segment_count = data.get("firehose", 0)
        self._params.put(self.PARAM_KEY, data)
    except Exception as e:
      cloudlog.error(f"Failed to fetch firehose stats: {e}")

  def _update_loop(self):
    drop_realtime()
    while self._running:
      if not ui_state.started and device._awake:
        self._fetch_firehose_stats()
      time.sleep(self.UPDATE_INTERVAL)


class SegmentCountCard(GreyBigButton):
  def __init__(self):
    super().__init__(tr("uploaded segments:"), "0")
    self._label.set_font_weight(FontWeight.DISPLAY_REGULAR)
    self._sub_label.set_font_weight(FontWeight.BOLD)
    self._sub_label.set_font_size(64)
    self._sub_label.set_alignment_vertical(TextAlignmentVertical.BOTTOM)
    self._sub_label.set_text_color(rl.WHITE)


class StatusCard(GreyBigButton):
  ICON_SIZE = 32
  ICON_SPACING = 14

  def __init__(self):
    super().__init__("firehose mode", "", gui_app.texture("icons_mici/settings/firehose.png", 52, 62))
    self._check_icon = gui_app.texture("icons_mici/setup/driver_monitoring/dm_check.png", self.ICON_SIZE, self.ICON_SIZE)
    self.active = False

  def _draw_subtitle(self, rect: rl.Rectangle):
    if not self.active:
      super()._draw_subtitle(rect)
      return

    # check to the left of the status text
    offset = self.ICON_SIZE + self.ICON_SPACING
    text_rect = rl.Rectangle(rect.x + offset, rect.y, rect.width - offset, rect.height)
    text_height = self._sub_label.get_content_height(int(text_rect.width))
    icon_y = rect.y + rect.height - (text_height + self.ICON_SIZE) / 2
    rl.draw_texture_v(self._check_icon, rl.Vector2(rect.x, icon_y), rl.Color(255, 255, 255, int(255 * 0.9)))
    super()._draw_subtitle(text_rect)


class FirehoseLayout(NavScroller, FirehoseLayoutBase):
  def __init__(self):
    super().__init__()

    self._status_card = StatusCard()
    self._segments_card = SegmentCountCard()
    self._segments_card.set_visible(lambda: self._segment_count > 0)

    self._scroller.add_widgets([
      self._status_card,
      self._segments_card,
      *[GreyBigButton("", tr(text)) for text in CARDS],
    ])

  def _update_state(self):
    super()._update_state()

    status_text, color = self._get_status()
    self._status_card.active = color is self.GREEN
    if self._status_card.get_value() != status_text:
      self._status_card.set_value(status_text)

    segments_text = f"{self._segment_count:,}"
    if self._segments_card.get_value() != segments_text:
      self._segments_card.set_value(segments_text)
