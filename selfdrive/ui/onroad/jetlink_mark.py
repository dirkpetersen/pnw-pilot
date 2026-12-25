"""jlmark2pnw: a tiny "JL" at the bottom right of the driving screen, with the state of Jetlink (docs/pnw/JETLINK2PNW.md).

It stays in the _MARGIN (40 px) that the CES box, the EverDrive box and the alerts leave free at the bottom, so it needs no
knowledge of them. A full-screen alert is drawn after it and covers it. Display only: it takes no touches."""
import time

import pyray as rl

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.jetlink_pnw import adapter as jetlink
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

REFRESH_S = 1.0
TEXT = "JL"
FONT_SIZE = 24   # the CES box uses 48 and 64
W, H = 44, 30
RIGHT = 48       # inside the round corner of the coloured border, which covers the square corner
BOTTOM = 4
BG = rl.Color(0, 0, 0, 140)   # as the CES box
COLORS = {
  "runs": rl.Color(60, 230, 90, 255),
  "dropped": rl.Color(255, 149, 0, 255),
  "no link": rl.Color(170, 170, 170, 255),
}


class JetlinkMarkRenderer(Widget):
  def __init__(self):
    super().__init__()
    self._read_at = -1e9
    self._color: rl.Color | None = None   # None: draw nothing
    self._logged = ""
    self._font = gui_app.font(FontWeight.BOLD)

  def _update_state(self):
    now = time.monotonic()
    if now - self._read_at < REFRESH_S:
      return
    self._read_at = now
    try:
      state = jetlink.ui_mark(ui_state.params)
      self._color = None if state is None else COLORS[state]
      self._logged = ""   # the same error later is a new one
    except Exception as e:   # any error of the read: it must not take the UI down, and it must not look like "no link"
      self._color = COLORS["dropped"]
      if repr(e) != self._logged:
        self._logged = repr(e)
        cloudlog.exception("jetlink: the state for the JL mark cannot be read")

  def _render(self, rect: rl.Rectangle):
    if self._color is None:
      return
    box = rl.Rectangle(rect.x + rect.width - RIGHT - W, rect.y + rect.height - BOTTOM - H, W, H)
    rl.draw_rectangle_rounded(box, 0.4, 6, BG)
    size = measure_text_cached(self._font, TEXT, FONT_SIZE)
    rl.draw_text_ex(self._font, TEXT, rl.Vector2(box.x + (W - size.x) / 2, box.y + (H - size.y) / 2), FONT_SIZE, 0, self._color)
