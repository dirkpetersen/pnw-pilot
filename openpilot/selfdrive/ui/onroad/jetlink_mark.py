"""jlmark2pnw: a "JL" at the bottom right of the driving screen, with the state of Jetlink (docs/pnw/JETLINK2PNW.md).

The view draws the CES box and the EverDrive box `lift` px higher while the mark is there. An alert leaves only _MARGIN (40 px) free at the bottom:
then the mark is small, and also when a full CES box needs the place. A full-screen alert is drawn after it and covers it. Display only: it takes no touches."""
import time

import raylib_nb as rl

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.jetlink_pnw import adapter as jetlink
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

REFRESH_S = 1.0
DRIVE_REFRESH_S = 0.2   # while there is a mark, as the sign for a loss: the box may not say "drives" into a lane change
HALF_S = 0.5   # bright, then dim: 1 Hz
TEXT = "JL"
FONT_SIZE, W, H, LINE = 48, 88, 60, 5   # all halved while an alert is up
RIGHT = 72       # left of the confidence ball
BOTTOM = 4
LIFT = BOTTOM + H + 6 - 40   # 6 px between it and the boxes, which keep 40 px free themselves
BG = rl.Color(0, 0, 0, 140)   # as the CES box
COLORS = {
  "drives": rl.Color(60, 230, 90, 255),   # filled, see LETTERS
  "runs": rl.Color(0, 85, 35, 255),       # filled too, and clearly darker: connected and ready, but the small model drives now
  "ready": rl.Color(60, 230, 90, 255),    # BLINKS
  "slow": rl.Color(255, 149, 0, 255),     # BLINKS
  "dropped": rl.Color(255, 149, 0, 255),
  "no link": rl.Color(170, 170, 170, 255),
}
BLINKS = ("ready", "slow")
DIM = 0.35   # of its alpha. Never gone: the driver must see that the mark is there
# the letters in a box that is filled with the state's colour. All other states are an outline
LETTERS = {"drives": rl.Color(0, 40, 10, 255), "runs": rl.Color(255, 255, 255, 255)}


class JetlinkMarkRenderer(Widget):
  def __init__(self):
    super().__init__()
    self._read_at = -1e9
    self._every = REFRESH_S
    self._color: rl.Color | None = None   # None: draw nothing
    self.small = False   # set by augmented_road_view: an alert is up
    self.crowded = False   # and: with `lift` the CES box would come up to the wheel button. Then no lift, and the mark is small
    self._drives = False
    self._letters: rl.Color | None = None   # of LETTERS. None: an outline
    self._blinks = False
    self._half = 0       # of the blinking, by the clock
    self._dim = False    # in this half
    self._logged = ""
    self._font = gui_app.font(FontWeight.BOLD)

  @property
  def drives(self) -> bool:
    return self._drives   # only bright green. For the confidence ball, so that the two agree

  @property
  def lift(self) -> int:
    return LIFT if self._color is not None and not self.crowded else 0

  def _update_state(self):
    now = time.monotonic()
    if now - self._read_at < self._every:
      return
    self._read_at = now
    self._drives = self._blinks = False
    self._letters = None
    try:
      state = jetlink.ui_mark(ui_state.params)
      self._color = None if state is None else COLORS[state]
      self._every = DRIVE_REFRESH_S if state is not None else REFRESH_S
      self._drives, self._letters, self._blinks = state == "drives", LETTERS.get(state), state in BLINKS
      self._logged = ""   # the same error later is a new one
    except Exception as e:   # any error of the read: it must not take the UI down, and it must not look like "no link"
      self._color = COLORS["dropped"]
      if repr(e) != self._logged:
        self._logged = repr(e)
        cloudlog.exception("jetlink: the state for the JL mark cannot be read")

  def _render(self, rect: rl.Rectangle):
    if self._color is None:
      return
    # it gets dim only where a dim half begins: a state that jumps cannot make it flash faster
    if (half := int(time.monotonic() // HALF_S)) != self._half:
      self._half, self._dim = half, half % 2 == 1
    self._dim = self._dim and self._blinks
    color = rl.fade(self._color, DIM) if self._dim else self._color
    font_size, w, h, line = (n // 2 if self.small or self.crowded else n for n in (FONT_SIZE, W, H, LINE))
    box = rl.Rectangle(rect.x + rect.width - RIGHT - w, rect.y + rect.height - BOTTOM - h, w, h)
    rl.draw_rectangle_rounded(box, 0.4, 6, BG if self._letters is None else self._color)
    inner = rl.Rectangle(box.x + line, box.y + line, w - 2 * line, h - 2 * line)   # raylib draws the line outside of it
    rl.draw_rectangle_rounded_lines_ex(inner, 0.4, 6, line, color)
    size = measure_text_cached(self._font, TEXT, font_size)
    rl.draw_text_ex(self._font, TEXT, rl.Vector2(box.x + (w - size.x) / 2, box.y + (h - size.y) / 2), font_size, 0, self._letters or color)
