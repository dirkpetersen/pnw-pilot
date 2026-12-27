"""jlswitch2pnw: the sign "BIG MODEL LOST" (docs/pnw/JLSWITCH2PNW.md). Near black and orange, not red: red says "take over now", and here the
small model goes on. Display only. An openpilot alert, the speed-limit warning and the police banner go before it."""
import time

import raylib_nb as rl

from openpilot.cereal import log
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ui.onroad.hud_renderer import UI_CONFIG
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.jetlink_pnw import adapter as jetlink
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

AlertSize = log.SelfdriveState.AlertSize
REFRESH_S = 0.2
SHOW_S = 4.0          # on the screen; what covers it stops the count
OLD_S = 15.0          # a loss this long ago is not news any more
PERIOD_S = 2 / 3      # the border flashes at 1.5 Hz
W, H, BORDER = 1440, 420, 24   # the place of the police banner
BG = rl.Color(15, 15, 15, 240)
ORANGE = rl.Color(255, 149, 0, 255)
WHITE = rl.Color(255, 255, 255, 255)
TEXTS = {True: ("BIG MODEL LOST", "Small model drives"),
         False: ("PRACTICE: BIG MODEL LOST", "Small model drives as always")}   # by: did the big model drive


class JetlinkLostRenderer(Widget):
  def __init__(self):
    super().__init__()
    self._read_at = -1e9
    self._id = 0               # of the last loss that was seen; its time
    self._left = 0.0           # seconds still to show
    self._started = False      # it was on the screen
    self._drawn_at: float | None = None
    self._texts = TEXTS[False]
    self._logged = ""
    self.covered = False       # set by augmented_road_view: the police banner or the speed-limit warning is up
    self._font = gui_app.font(FontWeight.BOLD)

  def active(self) -> bool:
    return self._left > 0

  def _update_state(self):
    now = time.monotonic()
    if self._left > 0 and now - self._id * 1e-9 > OLD_S + (SHOW_S if self._started else 0.0):   # one that began in time may end
      if not self._started:
        cloudlog.warning("jetlink: the sign for the lost big model was never shown, something else covered it")
      self._left = 0.0
    if now - self._read_at < REFRESH_S:
      return
    self._read_at = now
    try:
      got = jetlink.lost()
      self._logged = ""
    except Exception as e:   # it must not take the UI down
      if repr(e) != self._logged:
        self._logged = repr(e)
        cloudlog.exception("jetlink: the file for a lost big model cannot be read, no sign")
      return
    age = time.monotonic_ns() - got[0] if got is not None else -1   # after lost(): the file can come between two reads of the clock
    if age >= 0 and got[0] != self._id:
      self._id, drove = got
      self._texts = TEXTS[drove]
      self._left = SHOW_S if age <= OLD_S * 1e9 else 0.0   # else from an earlier drive
      self._started, self._drawn_at = False, None

  def _render(self, rect: rl.Rectangle):
    if self._left <= 0:
      return
    if self.covered or ui_state.sm["selfdriveState"].alertSize != AlertSize.none:
      self._drawn_at = None
      return
    self._started = True
    now = time.monotonic()
    if self._drawn_at is not None:
      self._left -= min(now - self._drawn_at, REFRESH_S)
    self._drawn_at = now if self._left > 0 else None
    box = rl.Rectangle(rect.x + (rect.width - W) / 2, rect.y + UI_CONFIG.header_height + 60, W, H)
    rl.draw_rectangle_rounded(box, 0.12, 10, BG)
    if (SHOW_S - self._left) % PERIOD_S < PERIOD_S / 2:
      rl.draw_rectangle_rounded_lines_ex(box, 0.12, 10, BORDER, ORANGE)
    for text, size, y in ((self._texts[0], 150, 165), (self._texts[1], 80, 310)):
      width = measure_text_cached(self._font, text, size).x
      size = int(size * min(1.0, (W - 80) / max(1.0, width)))
      drawn = measure_text_cached(self._font, text, size)
      rl.draw_text_ex(self._font, text, rl.Vector2(box.x + (W - drawn.x) / 2, box.y + y - drawn.y / 2), size, 0, WHITE)
