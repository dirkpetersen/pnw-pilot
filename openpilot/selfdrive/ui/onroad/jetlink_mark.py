"""jlmark2pnw: a "JL" at the bottom right of the driving screen, with the state of Jetlink (docs/pnw/JETLINK2PNW.md).

The view draws the CES box and the EverDrive box `lift` px higher. An alert leaves only _MARGIN (40 px) free at the bottom:
then the row is small, and also when a full CES box needs the place. A full-screen alert is drawn after it and covers it. Display only: it takes no touches.

voltmark2pnw: left of it the 12 V supply of the car as the comma measures it, only where the computer is fed from it (the Tesla).

cpumark3pnw: left of those the load of the comma's critical cores, always and in every car (docs/pnw/COREPLAN2PNW.md)."""
import time
from pathlib import Path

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

# voltmark2pnw: the two limits, in V. The colour follows the number on the screen, so 12.2 is still white
VOLTS_ORANGE = 12.2
VOLTS_RED = 11.8
VOLTS_COLOR_RED = rl.Color(255, 70, 70, 255)
VOLTS_AVG_S = 5.0    # time constant of the average
VOLTS_STEP = 0.08    # the average must be this far from the number on the screen to change it. More than half of the last digit, so it cannot jump to and fro
TEXT_GAP, TEXT_PAD = 8, 14   # of the text boxes: to the box on the right, and inside

# cpumark3pnw: "CPU 93% (1)", the highest load of these cores, and how many are over CPU_ORANGE. Not 1 (the screen itself) and not 2 and 3
CPU_CORES = (0, 4, 5, 6, 7)
CPU_SYS = Path("/sys/devices/system/cpu")
CPU_ORANGE, CPU_RED = 90., 95.
CPU_BACK = 2.        # a core counts as over a limit until it is this far under it, so that nothing flickers
CPU_AVG_S = 5.0      # time constant of the average
CPU_STEP = 0.8       # as VOLTS_STEP
CPU_REFRESH_S = 0.5  # as often as deviceState comes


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
    self._volts_on = False   # voltmark2pnw: there is a mark, and the computer is fed from the 12 V of the car
    self._volts_avg: float | None = None
    self._volts_t = 0.0
    self._volts: float | None = None   # on the screen. None: "-- V"
    self._volts_logged = False
    self._cpu_t = -1e9
    self._cpu_avg: list[float] | None = None   # by core, as CPU_CORES
    self._cpu_over: dict[float, set[int]] = {CPU_ORANGE: set(), CPU_RED: set()}
    self._cpu: int | None = None   # on the screen. None: "CPU --"
    self._cpu_logged = False
    self._font = gui_app.font(FontWeight.BOLD)

  @property
  def drives(self) -> bool:
    return self._drives   # only bright green. For the confidence ball, so that the two agree

  @property
  def lift(self) -> int:
    return 0 if self.crowded else LIFT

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
      # "net" is the Tesla. The truck ("usb") feeds the computer from its 120 V
      self._volts_on = state is not None and jetlink.link_kind(ui_state.params) == "net"
      self._drives, self._letters, self._blinks = state == "drives", LETTERS.get(state), state in BLINKS
      self._logged = ""   # the same error later is a new one
    except Exception as e:   # any error of the read: it must not take the UI down, and it must not look like "no link"
      self._color = COLORS["dropped"]
      if repr(e) != self._logged:
        self._logged = repr(e)
        cloudlog.exception("jetlink: the state for the JL mark cannot be read")

  def _update_volts(self, now: float):
    sm = ui_state.sm
    pandas = sm["pandaStates"] if sm.alive["pandaStates"] else []
    volts = pandas[0].voltage / 1000 if len(pandas) else 0.   # only the first, internal panda: the external one reads 4.5 to 23 V
    if volts <= 0:
      self._volts_avg = self._volts = None
      if not self._volts_logged:
        self._volts_logged = True
        cloudlog.warning("jetlink mark: no 12 V value from the panda")
      return
    self._volts_logged = False
    dt, self._volts_t = now - self._volts_t, now
    self._volts_avg = volts if self._volts_avg is None else self._volts_avg + (volts - self._volts_avg) * dt / (VOLTS_AVG_S + dt)
    if self._volts is None or abs(self._volts_avg - self._volts) >= VOLTS_STEP:
      self._volts = round(self._volts_avg, 1)

  def _update_cpu(self, now: float):
    dt = now - self._cpu_t
    if dt < CPU_REFRESH_S:
      return
    self._cpu_t = now
    usage = list(ui_state.sm["deviceState"].cpuUsagePercent) if ui_state.sm.alive["deviceState"] else []
    loads = [usage[core] for core in CPU_CORES if core < len(usage)]
    # hardwared writes the cores that are online, then a 0 for each other one: with one offline, all after it are at a wrong place. An idle core is 0 too
    try:
      online, present = ((CPU_SYS / file).read_text().strip() for file in ("online", "present"))
    except OSError as e:
      online, present = repr(e), ""
    if len(loads) < len(CPU_CORES) or not any(loads) or online != present:
      if not self._cpu_logged:
        self._cpu_logged = True
        cloudlog.warning(f"cpu mark: no value. deviceState {'has ' + str(usage) if usage else 'is old'}, cores online: {online}")
      self._cpu = self._cpu_avg = None
      for cores in self._cpu_over.values():
        cores.clear()
      return
    self._cpu_logged = False
    if self._cpu_avg is None:
      self._cpu_avg = loads
    self._cpu_avg = [avg + (load - avg) * dt / (CPU_AVG_S + dt) for avg, load in zip(self._cpu_avg, loads, strict=True)]
    for limit, over in self._cpu_over.items():
      over.intersection_update({i for i, avg in enumerate(self._cpu_avg) if avg > limit - CPU_BACK})
      over.update(i for i, avg in enumerate(self._cpu_avg) if avg > limit)
    if self._cpu is None or abs(max(self._cpu_avg) - self._cpu) >= CPU_STEP:
      self._cpu = round(max(self._cpu_avg))

  def _render(self, rect: rl.Rectangle):
    small = self.small or self.crowded
    h = H // 2 if small else H
    font_size = FONT_SIZE // 2 if small else FONT_SIZE
    # the boxes from right to left: each is drawn at the left side of the one before
    left = rl.Vector2(rect.x + rect.width - RIGHT, rect.y + rect.height - BOTTOM - h)
    if self._color is not None:
      left.x = self._render_mark(rect, small) - TEXT_GAP
      if self._volts_on:
        self._update_volts(time.monotonic())
        left.x = self._render_volts(left, h, font_size) - TEXT_GAP
    self._update_cpu(time.monotonic())
    self._render_cpu(left, h, font_size)

  def _render_mark(self, rect: rl.Rectangle, small: bool) -> float:
    """Its left side."""
    # it gets dim only where a dim half begins: a state that jumps cannot make it flash faster
    if (half := int(time.monotonic() // HALF_S)) != self._half:
      self._half, self._dim = half, half % 2 == 1
    self._dim = self._dim and self._blinks
    color = rl.fade(self._color, DIM) if self._dim else self._color
    font_size, w, h, line = (n // 2 if small else n for n in (FONT_SIZE, W, H, LINE))
    box = rl.Rectangle(rect.x + rect.width - RIGHT - w, rect.y + rect.height - BOTTOM - h, w, h)
    rl.draw_rectangle_rounded(box, 0.4, 6, BG if self._letters is None else self._color)
    inner = rl.Rectangle(box.x + line, box.y + line, w - 2 * line, h - 2 * line)   # raylib draws the line outside of it
    rl.draw_rectangle_rounded_lines_ex(inner, 0.4, 6, line, color)
    size = measure_text_cached(self._font, TEXT, font_size)
    rl.draw_text_ex(self._font, TEXT, rl.Vector2(box.x + (w - size.x) / 2, box.y + (h - size.y) / 2), font_size, 0, self._letters or color)
    return box.x

  def _render_volts(self, right: rl.Vector2, h: int, font_size: int) -> float:
    if self._volts is None:
      text, color = "-- V", COLORS["no link"]
    else:
      text = f"{self._volts:.1f} V"
      color = VOLTS_COLOR_RED if self._volts < VOLTS_RED else COLORS["dropped"] if self._volts < VOLTS_ORANGE else rl.WHITE
    return self._render_text(text, color, right, h, font_size)

  def _render_cpu(self, right: rl.Vector2, h: int, font_size: int):
    if self._cpu is None:
      text, color = "CPU --", COLORS["no link"]
    else:
      busy = len(self._cpu_over[CPU_ORANGE])
      text = f"CPU {self._cpu}%" + (f" ({busy})" if busy else "")
      color = VOLTS_COLOR_RED if self._cpu_over[CPU_RED] else COLORS["dropped"] if busy else rl.WHITE
    self._render_text(text, color, right, h, font_size)

  def _render_text(self, text: str, color: rl.Color, right: rl.Vector2, h: int, font_size: int) -> float:
    """A box with its upper right corner at `right`. Returns its left side."""
    size = measure_text_cached(self._font, text, font_size)
    w = size.x + 2 * TEXT_PAD
    box = rl.Rectangle(right.x - w, right.y, w, h)
    rl.draw_rectangle_rounded(box, 0.4, 6, BG)
    rl.draw_text_ex(self._font, text, rl.Vector2(box.x + TEXT_PAD, box.y + (h - size.y) / 2), font_size, 0, color)
    return box.x
