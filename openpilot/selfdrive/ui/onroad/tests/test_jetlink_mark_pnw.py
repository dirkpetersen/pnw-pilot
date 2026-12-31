"""jlmark2pnw: the "JL" mark at the bottom right. The real adapter.ui_mark(), heartbeat file and renderers; no window, no fonts."""
import os
from types import SimpleNamespace

import raylib_nb as rl
import pytest

from opendbc.car.structs import car
from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.selfdrive.ui.onroad import alert_renderer, augmented_road_view as view, ces_status, confidence_ball, everdrive_status, jetlink_mark as M
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.jetlink_pnw import adapter as J, net
from openpilot.system.ui.lib.application import gui_app

LIGHTNING = ("ford", "FORD_F_150_LIGHTNING_MK1")
TESLA = ("tesla", "TESLA_MODEL_S_HW3")
DARK, BRIGHT, ORANGE, GREY, BLINK = (M.COLORS[k] for k in ("runs", "drives", "dropped", "no link", "ready"))
RUNS = "the big model runs, 24 ms; 0 frames missed, 0 late, 0 bad"
SLOW = f"{J.SLOW}, connected over USB 3: 22 % late answers in the last 10 s, close other programs on it, 92 ms"
COME_LATE = f"{J.COME_LATE}, connected over the network: 22 % late answers in the last 10 s, the computer needs 20 ms, the comma and the network 24 ms, 44 ms"
READY = f"{J.GETS_READY}, 24 ms"
SCREENS = [rl.Rectangle(30, 30, 2100, 1020), rl.Rectangle(330, 30, 1800, 1020)]   # the content without and with the sidebar


def set_car(params, who):
  params.put("CarParams", car.CarParams.new_message(brand=who[0], carFingerprint=who[1]).to_bytes(), block=True)


@pytest.fixture
def world(tmp_path, monkeypatch):
  """The toggle ON in a Lightning with a good link; the clock of the mark, and its log lines."""
  monkeypatch.setattr(J, "READY", tmp_path / "ready")
  monkeypatch.setattr(J, "DRIVES", tmp_path / "drives")
  monkeypatch.setattr(J, "REFUSED", tmp_path / "refused")
  (tmp_path / "usb").mkdir()
  monkeypatch.setattr(J, "USB_DEVICES", tmp_path / "usb")
  monkeypatch.setattr(J, "CHARGER", tmp_path / "real_type")
  status = SimpleNamespace(reason=None, present=False, port=None, progress=None)
  monkeypatch.setattr(J, "_hooks", SimpleNamespace(status=lambda: status))
  monkeypatch.setattr(type(gui_app), "font", lambda self, weight=None: rl.Font())
  now, lines, params = [100.0], [], Params()
  monkeypatch.setattr(M, "time", SimpleNamespace(monotonic=lambda: now[0]))
  monkeypatch.setattr(M, "cloudlog", SimpleNamespace(exception=lines.append))
  monkeypatch.setattr(ui_state, "params", params)
  params.put_bool("DisableJetlink", False, block=True)
  set_car(params, LIGHTNING)
  J.beat(RUNS)
  J.tell_refused("")
  monkeypatch.setattr(J, "no_computer", lambda: False)
  monkeypatch.setattr(M.JetlinkMarkRenderer, "_render_cpu", lambda *args: None)   # its own tests are at the end
  monkeypatch.setattr(M.JetlinkMarkRenderer, "_update_cpu", lambda *args: None)
  return SimpleNamespace(params=params, now=now, lines=lines, status=status, mark=M.JetlinkMarkRenderer())


def color(w):
  w.now[0] += M.REFRESH_S
  w.mark._update_state()
  return w.mark._color


def test_the_big_model_runs_is_dark_green(world):
  assert color(world) is DARK


def test_the_big_model_drives_is_a_filled_box(world, monkeypatch):
  """jlswitch2pnw: and only while modeld says so, on a live link, with the toggle ON."""
  def box_and_letters():
    color(world)
    calls = []
    rec = SimpleNamespace(Rectangle=rl.Rectangle, Vector2=rl.Vector2, draw_rectangle_rounded=lambda *a: calls.append(a[-1]),
                          draw_text_ex=lambda *a: calls.append(a[-1]), draw_rectangle_rounded_lines_ex=lambda *a: None, fade=rl.fade)
    with monkeypatch.context() as m:
      m.setattr(M, "rl", rec)
      m.setattr(M, "measure_text_cached", lambda font, text, size: rl.Vector2(20, 20))
      world.mark._render(SCREENS[0])
    return calls
  assert box_and_letters() == [DARK, M.LETTERS["runs"]]
  J.tell_drives(True)
  assert J.ui_mark(world.params) == "drives" and box_and_letters() == [BRIGHT, M.LETTERS["drives"]]
  J.tell_drives(False)
  assert box_and_letters() == [DARK, M.LETTERS["runs"]]
  J.tell_drives(True)
  old = J.time.monotonic_ns() - int(J.DRIVES_S * 1e9)
  os.utime(J.DRIVES, ns=(old, old))
  assert box_and_letters() == [DARK, M.LETTERS["runs"]], "its modeld is dead"
  J.tell_drives(True)
  assert box_and_letters() == [BRIGHT, M.LETTERS["drives"]]
  J.tell_drives(True, "start by the small model")
  assert box_and_letters() == [DARK, M.LETTERS["runs"]], "it only steers"
  J.READY.unlink()
  assert box_and_letters() == [M.BG, GREY]
  world.params.put_bool("DisableJetlink", True, block=True)
  assert box_and_letters() == []


def test_the_mark_is_quick(world):
  """Reviews C8, N7: for up to 1 s it said "drives" in a lane change."""
  J.tell_drives(True)
  color(world)
  J.tell_drives(False)
  world.now[0] += .19
  world.mark._update_state()
  assert world.mark.drives
  world.now[0] += .02
  world.mark._update_state()
  assert world.mark.drives is False


def test_a_refusal_is_orange(world):
  J.tell_refused("gave up: too many changes")
  assert color(world) is ORANGE
  J.tell_refused("")
  assert color(world) is DARK


@pytest.mark.parametrize("text", [None, "", "from an old version"])
def test_the_mark_is_not_green_when_nobody_knows_if_the_big_model_may_drive(world, text):
  """Decision to Neon 3: a modeld that could not even write its refusal."""
  J.REFUSED.unlink()
  if text is not None:
    J.REFUSED.write_text(text)
  assert color(world) is ORANGE and world.lines == []


@pytest.mark.parametrize("text", ["not finite, 24 ms; 0 frames missed, 0 late, 1 bad", "no frames, modeld is too late or gave up",
                                  "from another version", ""])
def test_a_link_without_good_answers_is_orange(world, text):
  J.beat(text)
  assert color(world) is ORANGE and world.lines == []


def test_a_stale_heartbeat_or_none_is_grey(world):
  assert color(world) is DARK
  old = J.time.monotonic_ns() - int(J.BEAT_S * 1e9)
  os.utime(J.READY, ns=(old, old))   # the text still says "runs"
  assert color(world) is GREY
  J.READY.unlink()
  assert color(world) is GREY and world.lines == []


def test_toggle_off_another_car_or_no_car_yet_draws_nothing(world):
  set_car(world.params, TESLA)
  assert color(world) is None
  world.params.remove("CarParams")
  assert color(world) is None
  set_car(world.params, LIGHTNING)
  assert color(world) is DARK
  world.params.put_bool("DisableJetlink", True, block=True)
  assert color(world) is None and world.lines == []


def test_an_error_is_orange_and_logged_once(world):
  J.READY.unlink()
  J.READY.mkdir()   # cannot be read, and that is not "no link"
  assert [color(world) for _ in range(3)] == [ORANGE] * 3
  assert len(world.lines) == 1
  J.READY.rmdir()
  J.beat(RUNS)
  assert color(world) is DARK
  J.READY.unlink()
  J.READY.mkdir()
  assert [color(world) for _ in range(3)] == [ORANGE] * 3
  assert len(world.lines) == 2, "the same error after a good read is logged again"


def test_old_text_never_gets_the_time_of_a_new_heartbeat(world, monkeypatch):
  old = J.time.monotonic_ns() - int(J.BEAT_S * 1e9)
  os.utime(J.READY, ns=(old, old))   # an old "runs"
  clock = J.time.monotonic_ns

  def replaced_after_the_read():
    monkeypatch.setattr(J, "time", SimpleNamespace(monotonic_ns=clock))
    J.beat("not finite, 24 ms")
    return clock()
  monkeypatch.setattr(J, "time", SimpleNamespace(monotonic_ns=replaced_after_the_read))
  assert J.ui_mark(world.params) == "no link"
  assert J.ui_mark(world.params) == "dropped", "the new heartbeat was there"


def test_a_stat_error_is_orange_and_logged(world, monkeypatch):
  def broken(fd):
    raise OSError(5, "Input/output error")
  with monkeypatch.context() as m:
    m.setattr(J.os, "fstat", broken)
    with pytest.raises(OSError, match="Input/output"):
      J.ui_mark(world.params)
    assert color(world) is ORANGE and len(world.lines) == 1


def test_the_state_is_read_once_a_second(world, monkeypatch):
  reads = []
  monkeypatch.setattr(J, "ui_mark", reads.append)
  for _ in range(60):   # 3 s at 20 fps
    world.now[0] += 0.05
    world.mark._update_state()
  assert len(reads) == 3


class Recorder:
  """Real raylib, but what is drawn is kept: `boxes`."""
  def __init__(self):
    self.boxes = []

  def __getattr__(self, name):
    if name in ("draw_rectangle_rounded", "draw_rectangle_rec", "draw_rectangle_rounded_lines_ex"):
      return lambda rect, *args: self.boxes.append(rect)
    if name == "draw_circle_gradient":
      return lambda c, r, *args: self.boxes.append(rl.Rectangle(c.x - r, c.y - r, 2 * r, 2 * r))
    return (lambda *args: None) if name.startswith("draw_") else getattr(rl, name)


def drawn(monkeypatch, module, widget, screen):
  rec = Recorder()
  monkeypatch.setattr(module, "rl", rec)
  monkeypatch.setattr(module, "measure_text_cached", lambda font, text, size: rl.Vector2(len(text) * size / 2, size), raising=False)
  widget._render(screen)
  assert rec.boxes
  return rec.boxes


@pytest.mark.parametrize("screen", SCREENS)
def test_the_mark_overlaps_nothing(world, monkeypatch, screen):
  assert world.mark.lift == M.LIFT, "also without a mark: the CPU load is always there"
  color(world)
  world.mark.crowded = True   # a full CES box at a stop: as if there were no mark
  assert world.mark.lift == 0 and drawn(monkeypatch, M, world.mark, screen)[0].height == 30
  world.mark.crowded = False
  [mark, line] = drawn(monkeypatch, M, world.mark, screen)
  assert (mark.width, mark.height) == (88, 60) and rl.check_collision_recs(mark, line)
  boxes = rl.Rectangle(screen.x, screen.y, screen.width, screen.height - world.mark.lift)

  others = []
  ed = everdrive_status.EverDriveStatusRenderer()
  ed._cached_layout, ed._cached_lines = ("10.8kw", 400.0, 350.0), [("10.8kw", 350.0)]
  ed._cached_banner = ("Generator OFF", 400.0, 350.0, rl.WHITE)
  others += drawn(monkeypatch, everdrive_status, ed, boxes)

  for name in ("_cached_layout", "_radar_layout", "_card_layout"):
    for lift in (0.0, ed.stack_height):   # EverDrive hidden, and shown
      ces = ces_status.CesStatusRenderer()
      ces._bottom_offset = lift
      setattr(ces, name, ([], 700.0, 400.0, 100.0, 300.0, 100.0, 300.0) if name == "_card_layout" else ([], 700.0, 200.0, 64, 80))
      box = drawn(monkeypatch, ces_status, ces, boxes)
      assert box[0].height == ces.box_height
      others += box

  ball = confidence_ball.ConfidenceBallRenderer()   # its lowest place
  monkeypatch.setattr(ui_state, "started", True)
  ball._radius = confidence_ball.BIG_RADIUS
  others += drawn(monkeypatch, confidence_ball, ball, screen)

  alerts = alert_renderer.AlertRenderer()
  shown = [alerts._get_alert_rect(screen, size) for size in (alert_renderer.AlertSize.small, alert_renderer.AlertSize.mid)]
  world.mark.small = True
  small = drawn(monkeypatch, M, world.mark, screen)[0]

  assert len(others) == 2 + 6 + 2
  for box, other in [(mark, o) for o in others] + [(small, o) for o in others + shown]:
    assert not rl.check_collision_recs(box, other), (other.x, other.y, other.width, other.height)
  # inside the coloured border, whose inner corner is round (AugmentedRoadView._draw_border)
  r = 0.12 * screen.height / 2
  dx, dy = mark.x + mark.width - (screen.x + screen.width - r), mark.y + mark.height - (screen.y + screen.height - r)
  assert dy > 0 and max(dx, 0) ** 2 + dy ** 2 < r ** 2


@pytest.mark.parametrize("lift, alert", [(0, None), (30, None), (30, "an alert")])
# 588: a normal card at a stop, 712: a full one. 448 and 315: moving, 5 lines, the EverDrive box with 2 lines and the generator banner
@pytest.mark.parametrize("card, stack, crowded", [(588, 125, False), (597, 125, False), (598, 125, True), (712, 125, True),
                                                  (448, 315, True), (448, 190, False)])
def test_the_view_draws_the_mark_before_the_alerts(monkeypatch, lift, alert, card, stack, crowded):
  """A full-screen alert covers it, it does not depend on the CES box, and only the two boxes make room for it."""
  order, bottoms = [], {}

  def drawn_in(rect, name):
    order.append(name)
    bottoms[name] = rect.y + rect.height
  me = object.__new__(view.AugmentedRoadView)
  me.close = lambda: None   # for __del__
  for name in ("model_renderer", "_hud_renderer", "confidence_ball_renderer", "speed_limit_renderer", "everdrive_status_renderer", "ces_status_renderer",
               "jetlink_mark_renderer", "location_services_renderer", "jetlink_lost_renderer", "alert_renderer", "driver_state_renderer"):
    setattr(me, name, SimpleNamespace(render=lambda rect, name=name: drawn_in(rect, name), drives=False, stack_height=stack, box_height=card,
                                      police_drawn=False, lift=lift, warning_active=lambda: False, active=lambda: False))
  for name in ("_switch_stream_if_needed", "_update_calibration", "_draw_border"):
    monkeypatch.setattr(me, name, lambda *args: None, raising=False)
  monkeypatch.setattr(view.CameraView, "_render", lambda self, rect: None)
  monkeypatch.setattr(view, "get_alert", lambda sm: alert)
  monkeypatch.setattr(view, "rl", SimpleNamespace(Rectangle=rl.Rectangle, begin_scissor_mode=lambda *args: None, end_scissor_mode=lambda: None))
  monkeypatch.setattr(ui_state, "started", True)
  me.jetlink_mark_renderer.drives = True
  me._render(rl.Rectangle(0, 0, 2160, 1080))
  assert me.confidence_ball_renderer.big_drives is True, "jlball2pnw: the ball asks the mark"
  assert order.count("jetlink_mark_renderer") == 1 and me.jetlink_mark_renderer.small is (alert is not None) and me.jetlink_mark_renderer.crowded is crowded
  assert {n: 1050 - b for n, b in bottoms.items() if b != 1050} == ({"ces_status_renderer": lift, "everdrive_status_renderer": lift} if lift else {})
  assert order.index("jetlink_mark_renderer") < order.index("alert_renderer")


def shown(w, monkeypatch):
  """What is on the screen at this moment: the colour, "dim" when it is, "filled"."""
  colors = []
  rec = SimpleNamespace(Rectangle=rl.Rectangle, Vector2=rl.Vector2, draw_rectangle_rounded=lambda *a: colors.append(a[-1]), fade=rl.fade,
                        draw_text_ex=lambda *a: colors.append(a[-1]), draw_rectangle_rounded_lines_ex=lambda *a: colors.append(a[-1]))
  with monkeypatch.context() as m:
    m.setattr(M, "rl", rec)
    m.setattr(M, "measure_text_cached", lambda font, text, size: rl.Vector2(20, 20))
    w.mark._update_state()
    w.mark._render(SCREENS[0])
  box, line, letters = colors
  rgb = {(c.r, c.g, c.b): name for name, c in (("green", BLINK), ("dark green", DARK), ("orange", ORANGE), ("grey", GREY))}[line.r, line.g, line.b]
  if box is not M.BG:
    assert box is line and letters is M.LETTERS["runs" if box is DARK else "drives"] and line.a == 255
    return f"{rgb} filled"
  assert (letters.r, letters.g, letters.b, letters.a) == (line.r, line.g, line.b, line.a)
  assert line.a == 255 or 60 < line.a < 120, "dim, not gone"
  return rgb if line.a == 255 else f"{rgb} dim"


def test_the_two_greens_are_easy_to_tell_apart(world):
  """Owner, 2026-12-28. WCAG contrast; 4.5 is its limit for text. And only bright green is "drives" for the confidence ball."""
  def light(c):
    r, g, b = ((x / 12.92 if x <= .04045 else ((x + .055) / 1.055) ** 2.4) for x in (c.r / 255, c.g / 255, c.b / 255))
    return .2126 * r + .7152 * g + .0722 * b

  def contrast(a, b):
    hi, lo = sorted((light(a), light(b)), reverse=True)
    return (hi + .05) / (lo + .05)
  assert contrast(DARK, BRIGHT) > 4.5
  assert all(contrast(M.COLORS[k], letters) > 4.5 for k, letters in M.LETTERS.items())
  assert color(world) is DARK and not world.mark.drives
  J.tell_drives(True)
  assert color(world) is BRIGHT and world.mark.drives


def seconds(w, monkeypatch, n, dt=0.05):
  """At 20 fps."""
  out = []
  for _ in range(round(n / dt)):
    w.now[0] = round(w.now[0] + dt, 6)
    out.append(shown(w, monkeypatch))
  return out


def flashes(looks):
  return sum("dim" in b and "dim" not in a for a, b in zip(looks, looks[1:], strict=False))


STATES = {   # heartbeat, refusal, tell_drives(): what is seen, does it blink
  "in time, lane change, coming back": (RUNS, "", None, "dark green filled", False),
  "too far": (RUNS, J.TOO_FAR, None, "dark green filled", False),
  "too far, slowly": (RUNS, J.SLOW_FAR, None, "dark green filled", False),
  "it only steers": (RUNS, "", "start by the small model", "dark green filled", False),
  "drives": (RUNS, "", "", "green filled", False),
  "drives with a slow computer": (SLOW, "", "", "green filled", False),
  "history": (READY, "", None, "green", True),
  "history after a long loss": (READY, J.NOT_FULL, None, "green", True),
  "slow": (SLOW, "", None, "orange", True),
  "late, a fast computer": (COME_LATE, "", None, "orange", True),
  "late, a fast computer, for long": (COME_LATE, J.LATE, None, "orange", True),
  "slow for long": (SLOW, J.LATE, None, "orange", True),
  "slow, many changes": (SLOW, J.GAVE_UP, None, "orange", True),
  "slow and too far": (SLOW, J.TOO_FAR, None, "orange", True),
  "late, but not by the computer": (RUNS, J.LATE, None, "orange", False),
  "link lost, but answers": (RUNS, "link lost: pulled", None, "orange", False),
  "many changes": (RUNS, J.GAVE_UP, None, "orange", False),
  "many changes, history": (READY, J.GAVE_UP, None, "orange", False),
  "refused for good": (SLOW, "gave up: the choice takes too long", None, "orange", False),
  "modeld is dead": (SLOW, None, None, "orange", False),
  "modeld is dead, history": (READY, None, None, "orange", False),
  "not finite": ("not finite, 24 ms", "", None, "orange", False),
  "no frames": ("no frames, modeld is too late or gave up", "", None, "orange", False),
}


@pytest.mark.parametrize("small", [False, True])
@pytest.mark.parametrize("name", STATES)
def test_each_state_of_the_driving_mode(world, monkeypatch, name, small):
  text, refusal, but, look, blinks = STATES[name]
  world.mark.small = small
  monkeypatch.setattr(J, "DRIVES_S", 60.)
  monkeypatch.setattr(J, "BEAT_S", 60.)
  J.beat(text)
  J.REFUSED.unlink()
  if refusal is not None:
    J.tell_refused(refusal)
  if but is not None:
    J.tell_drives(True, but)
  looks = seconds(world, monkeypatch, 5)
  assert set(looks) == ({look, f"{look} dim"} if blinks else {look}) and world.lines == []
  assert not blinks or flashes(looks) in (4, 5) and 45 <= sum("dim" in x for x in looks) <= 55, "1 Hz, half of the time"


NO_LINK = [
  ({}, {"grey"}),
  *(({"port": "empty", "present": present, "progress": {"stage": "failed"}}, {"grey"}) for present in (False, True)),   # nobody there
  ({"port": "host", "progress": {"stage": "failed"}}, {"orange"}),   # something is there, but USB never came up, or jetlink_shadowd crashed
  ({"progress": {"stage": "failed"}}, {"orange"}),   # the port cannot be read: as no_computer(), not "nobody there"
  ({"port": "host", "progress": {"stage": "connect"}}, {"grey"}),   # it has not answered yet
  ({"progress": {"stage": "build"}}, {"grey"}),    # unplugged in the middle of it
  ({"present": True}, {"grey"}),
  ({"present": True, "port": "empty", "progress": {"stage": "connect"}}, {"grey"}),   # pulled out a second ago
  ({"present": True, "progress": {}}, {"grey"}),
  ({"present": True, "progress": {"stage": "load"}}, {"green", "green dim"}),
  *(({"present": True, "progress": {"stage": stage}}, {"green", "green dim"}) for stage in ("connect", "upload", "build", "warm")),
  *(({"present": True, "progress": {"stage": stage}}, {"orange"}) for stage in ("failed", "stopped", "", None, 7, ["load"], {"load": 1})),
  ({"present": True, "progress": {"frac": 0.5}}, {"orange"}),
  ({"reason": "something was in the USB-C port before the comma was ready for it: unplug it"}, {"orange"}),
]


@pytest.mark.parametrize("old", [False, True])
@pytest.mark.parametrize("status, look", NO_LINK)
def test_without_a_link_jetlinks_own_status_counts(world, monkeypatch, status, look, old):
  if old:
    monkeypatch.setattr(J, "BEAT_S", 0)
  else:
    J.READY.unlink()
  vars(world.status).update(status)
  assert set(seconds(world, monkeypatch, 3)) == look and world.lines == []


@pytest.mark.parametrize("real_type, look", [("USB_DCP\n", "grey"), ("USB_HVDCP_3\n", "grey"), ("USB_PD\n", "orange"), ("USB\n", "orange"), ("", "orange")])
def test_a_plain_charger_in_the_port_is_no_fault(world, monkeypatch, real_type, look):
  J.READY.unlink()
  J.CHARGER.write_text(real_type)
  vars(world.status).update(port="host", progress={"stage": "failed"})
  assert set(seconds(world, monkeypatch, 2)) == {look} and world.lines == []
  world.status.present = True   # USB came up: that is no charger
  seconds(world, monkeypatch, 1)
  assert set(seconds(world, monkeypatch, 2)) == {"orange"}


def test_a_jetlink_that_does_not_load_is_orange(world, monkeypatch):
  J.READY.unlink()
  monkeypatch.setattr(J, "_hooks", SimpleNamespace(status=lambda: None))
  assert set(seconds(world, monkeypatch, 2)) == {"orange"}


def test_an_error_never_blinks(world, monkeypatch):
  J.beat(SLOW)
  assert "orange dim" in seconds(world, monkeypatch, 2)
  monkeypatch.setattr(J, "ui_mark", lambda params: 1 / 0)
  seconds(world, monkeypatch, 1)
  assert set(seconds(world, monkeypatch, 3)) == {"orange"} and len(world.lines) == 1


def test_a_state_that_jumps_flashes_no_faster(world, monkeypatch):
  """5 reads a second with the driving mode, each another state."""
  states = ["ready", "runs", "slow", "drives", "slow", "ready", "drives"]
  monkeypatch.setattr(J, "ui_mark", lambda params: states[int(world.now[0] * 5) % len(states)])
  looks = seconds(world, monkeypatch, 20)
  assert 2 <= flashes(looks) <= 20
  assert "green filled dim" not in looks


def test_when_it_drives_the_mark_is_bright_at_once(world, monkeypatch):
  J.beat(READY)
  J.tell_refused("")
  assert any("dim" in seconds(world, monkeypatch, .05)[0] for _ in range(30)), "stops in the first dim frame"
  J.tell_drives(True)
  assert "green filled" in seconds(world, monkeypatch, M.DRIVE_REFRESH_S + .05)


LOADS = {"present": True, "progress": {"stage": "load"}}


@pytest.mark.parametrize("told, look", [
  ("", {"green", "green dim"}), ("link lost: pulled", {"green", "green dim"}),
  (J.LATE, {"green", "green dim"}), (J.GAVE_UP, {"orange"}), ("gave up: the choice takes too long", {"orange"}),
  ("the choice between the models did not start", {"orange"}), ("dead", {"orange"}), ("garbage", {"orange"}), ("nothing yet", {"green", "green dim"})])
def test_a_computer_that_loads_does_not_hide_a_modeld_that_will_not_drive(world, monkeypatch, told, look):
  """Neon 2. Nothing yet: the start of the first drive, modeld has written no file."""
  J.READY.unlink()
  J.REFUSED.unlink()
  vars(world.status).update(LOADS)
  if told == "dead":
    J.REFUSED.write_text("1 1\n")
  elif told == "garbage":
    J.REFUSED.write_text("garbage")
  elif told != "nothing yet":
    J.tell_refused(told)
  assert set(seconds(world, monkeypatch, 3)) == look
  world.status.present = False
  assert set(seconds(world, monkeypatch, 3)[25:]) == {"grey"}, "no computer is no fault"


@pytest.mark.parametrize("lock", ["adb", "panda", "unreadable"])
@pytest.mark.parametrize("status", [{}, LOADS])
@pytest.mark.parametrize("computer", [True, False])
def test_the_start_lock_is_orange_only_when_a_computer_can_be_there(world, monkeypatch, lock, status, computer):
  """Neon 6: "plug it in" would be the wrong advice. The Status line says why. jltoggle2pnw: Jetlink is on by default, so ADB on a truck without a
  computer is no fault, and neither is a panda in the only port."""
  monkeypatch.setattr(J, "no_computer", lambda: not computer)
  J.READY.unlink()
  vars(world.status).update(status)
  if lock == "adb":
    world.params.put_bool("AdbEnabled", True, block=True)
  elif lock == "panda":
    d = J.USB_DEVICES / "1-1"
    d.mkdir()
    (d / "idVendor").write_text("3801\n")
    (d / "idProduct").write_text("ddcc\n")
  else:
    J.USB_DEVICES.rmdir()
  assert set(seconds(world, monkeypatch, 2)) == {"orange" if computer and lock != "panda" else "grey"} and world.lines == []


@pytest.mark.parametrize("pin, none", [("0", True), ("1", False), ("2", False), ("", False)])
def test_only_an_empty_port_is_no_computer(monkeypatch, tmp_path, pin, none):
  from jetlink.comma import gadget
  monkeypatch.setattr(gadget, "CC_ORIENTATION", tmp_path / "cc")
  if pin:   # else it cannot be read
    (tmp_path / "cc").write_text(pin)
  assert J.no_computer() is none


def test_an_error_at_the_look_at_the_port_is_orange_but_a_panda_stays_grey(world, monkeypatch):
  """Neon: any error, not only a Jetlink that is not there."""
  monkeypatch.setattr(J, "no_computer", lambda: 1 / 0)
  J.READY.unlink()
  world.params.put_bool("AdbEnabled", True, block=True)
  assert set(seconds(world, monkeypatch, 2)) == {"orange"} and len(world.lines) == 1
  monkeypatch.setattr(J, "start_block", lambda *a: f"{J.PANDA_THERE} (3801:ddcc)")
  assert set(seconds(world, monkeypatch, 2)[20:]) == {"grey"} and len(world.lines) == 1


@pytest.mark.parametrize("record, look", [(None, "grey"), ({"stopping": True}, "grey"), ({"stopping": False}, "orange")])
def test_before_the_first_status_of_jetlinkd_it_is_grey(world, monkeypatch, tmp_path, record, look):
  """With Jetlink's real status(). One that was killed without a stop is a fault, also from the drive before."""
  import json
  from jetlink.comma import gadget
  from jetlink.openpilot.warp import Warps
  monkeypatch.setattr(J, "_hooks", None)
  monkeypatch.setattr(Warps, "built", lambda self: True)
  for name in ("STATUS", "GADGET_STATUS", "LENDER_STATUS"):
    monkeypatch.setattr(gadget, name, tmp_path / name)
  if record is not None:
    gadget.STATUS.write_text(json.dumps({"pid": 1, "at": J.time.monotonic() - 60, "error": None, "present": True} | record))
  J.READY.unlink()
  assert set(seconds(world, monkeypatch, 2)) == {look} and world.lines == []


# -- voltmark2pnw: the 12 V supply next to the mark, Tesla only

WHITE, RED, UNKNOWN = rl.WHITE, M.VOLTS_COLOR_RED, ("-- V", M.COLORS["no link"])


@pytest.fixture
def tesla(world, monkeypatch):
  set_car(world.params, TESLA)
  monkeypatch.setattr(net, "find", lambda: "eth1")
  monkeypatch.setattr(M.cloudlog, "warning", world.lines.append, raising=False)
  world.sm = PandaMsg()
  world.sm.mv = [12600, 23000]   # the second one is the external panda
  monkeypatch.setattr(ui_state, "sm", world.sm)
  return world


class PandaMsg:
  """What the real SubMaster gives for pandaStates, from a real message."""
  def __init__(self):
    self.alive = {"pandaStates": True}
    self.mv = []

  def __getitem__(self, name):
    msg = messaging.new_message("pandaStates", len(self.mv))
    for panda, mv in zip(msg.pandaStates, self.mv, strict=True):
      panda.voltage = mv
    return msg.as_reader().pandaStates


def volts(w, monkeypatch, seconds=1., screen=SCREENS[0]):
  """Frames at 20 fps; the text next to the mark in the last one, with its colour."""
  for _ in range(round(seconds * 20)):
    w.now[0] += .05
    w.mark._update_state()
    calls = []
    with monkeypatch.context() as m:
      rec = Recorder()
      rec.draw_text_ex = lambda *args, calls=calls: calls.append(args)
      m.setattr(M, "rl", rec)
      m.setattr(M, "measure_text_cached", lambda font, text, size: rl.Vector2(len(text) * size / 2, size))
      w.mark._render(screen)
    w.boxes = rec.boxes
  w.texts = [(args[1], args[-1]) for args in calls]
  others = [t for t in w.texts if t[0] != "JL"]
  return others[0] if others else None


@pytest.mark.parametrize("mv, text, col", [(13222, "13.2 V", WHITE), (12600, "12.6 V", WHITE), (12200, "12.2 V", WHITE), (12100, "12.1 V", ORANGE),
                                           (11800, "11.8 V", ORANGE), (11700, "11.7 V", RED)])
def test_volts_and_their_colour(tesla, monkeypatch, mv, text, col):
  tesla.sm.mv[0] = mv
  assert volts(tesla, monkeypatch, .05) == (text, col), "at once with the mark"
  assert volts(tesla, monkeypatch) == (text, col) and tesla.lines == []


def test_no_volts_in_the_truck_or_without_the_mark(tesla, monkeypatch):
  assert volts(tesla, monkeypatch) == ("12.6 V", WHITE)
  monkeypatch.setattr(net, "find", lambda: None)
  assert volts(tesla, monkeypatch) is None and tesla.mark._color is None
  monkeypatch.setattr(net, "find", lambda: "eth1")
  assert volts(tesla, monkeypatch) == ("12.6 V", WHITE)
  tesla.params.put_bool("DisableJetlink", True, block=True)
  assert volts(tesla, monkeypatch) is None
  tesla.params.put_bool("DisableJetlink", False, block=True)
  set_car(tesla.params, LIGHTNING)
  assert volts(tesla, monkeypatch) is None and tesla.mark._color is not None
  assert tesla.lines == []


def test_volts_are_averaged_and_do_not_flicker(tesla, monkeypatch):
  assert volts(tesla, monkeypatch) == ("12.6 V", WHITE)
  tesla.sm.mv[0] = 11000   # a short dip, as when a motor starts
  assert volts(tesla, monkeypatch, .2) == ("12.6 V", WHITE)
  tesla.sm.mv[0] = 12600
  volts(tesla, monkeypatch, 30)
  seen = set()
  for i in range(120):   # noise around the change from 12.2 to 12.1
    tesla.sm.mv[0] = 12300 if i % 2 else 12000
    text, _ = volts(tesla, monkeypatch, .5)
    if i >= 60:   # the average has settled
      seen.add(text)
  assert len(seen) == 1, seen
  tesla.sm.mv[0] = 11000   # and it follows a real change
  assert volts(tesla, monkeypatch, 30) == ("11.0 V", RED)


@pytest.mark.parametrize("what", ["stale", "no panda", "zero"])
def test_no_value_is_shown_and_logged_once(tesla, monkeypatch, what):
  assert volts(tesla, monkeypatch) == ("12.6 V", WHITE)
  good = tesla.sm.mv
  if what == "stale":
    tesla.sm.alive["pandaStates"] = False
  else:
    tesla.sm.mv = [] if what == "no panda" else [0, 5000]
  assert volts(tesla, monkeypatch, 3) == UNKNOWN and len(tesla.lines) == 1
  tesla.sm.alive["pandaStates"], tesla.sm.mv = True, [12000]
  assert volts(tesla, monkeypatch, .05) == ("12.0 V", ORANGE), "not averaged with the value of before"
  tesla.sm.mv = good


@pytest.mark.parametrize("screen", SCREENS)
@pytest.mark.parametrize("small", [False, True])
def test_the_volts_are_left_of_the_mark_and_below_the_boxes(tesla, monkeypatch, screen, small):
  tesla.mark.small = small
  volts(tesla, monkeypatch, screen=screen)
  mark, _, box = tesla.boxes
  assert box.x + box.width < mark.x and (box.y, box.height) == (mark.y, mark.height)
  assert box.y >= screen.y + screen.height - 40 - (0 if small else tesla.mark.lift), "the CES and EverDrive boxes and the alerts end above it"
  assert box.x > screen.x + screen.width * .75, "far from the box at the lower left"


def test_the_ui_has_the_message_already():
  assert "pandaStates" in ui_state.sm.data


# -- cpumark3pnw: the load of the critical cores, always

class DeviceMsg:
  """What the real SubMaster gives for deviceState, from a real message."""
  def __init__(self):
    self.alive = {"deviceState": True, "pandaStates": True}
    self.usage = [50, 99, 99, 99, 60, 30, 20, 50]   # 1, 2 and 3 do not count

  def __getitem__(self, name):
    if name == "pandaStates":
      msg = messaging.new_message(name, 1)
      msg.pandaStates[0].voltage = 12600
    else:
      msg = messaging.new_message(name)
      msg.deviceState.cpuUsagePercent = self.usage
    return getattr(msg.as_reader(), name)


@pytest.fixture
def cpu(monkeypatch, tmp_path):
  now, lines = [100.0], []
  for file in ("online", "present"):
    (tmp_path / file).write_text("0-7\n")
  monkeypatch.setattr(M, "CPU_SYS", tmp_path)
  monkeypatch.setattr(M, "cloudlog", SimpleNamespace(warning=lines.append, exception=lines.append))
  monkeypatch.setattr(type(gui_app), "font", lambda self, weight=None: rl.Font())
  monkeypatch.setattr(M, "time", SimpleNamespace(monotonic=lambda: now[0]))
  monkeypatch.setattr(J, "ui_mark", lambda params: None)
  sm = DeviceMsg()
  monkeypatch.setattr(ui_state, "sm", sm)
  return SimpleNamespace(now=now, sm=sm, lines=lines, mark=M.JetlinkMarkRenderer())


def cpu_text(w, monkeypatch, seconds=.05, screen=SCREENS[0]):
  volts(w, monkeypatch, seconds, screen)   # the frames
  return w.texts[-1]


def load(w, **cores):
  w.sm.usage = [50, 99, 99, 99, 60, 30, 20, 50]
  for core, value in cores.items():
    w.sm.usage[int(core[1:])] = value


@pytest.mark.parametrize("cores, text, col", [
  ({}, "CPU 60%", WHITE), ({"c0": 88}, "CPU 88%", WHITE), ({"c4": 90}, "CPU 90%", WHITE), ({"c4": 93}, "CPU 93% (1)", ORANGE),
  ({"c4": 95, "c0": 91}, "CPU 95% (2)", ORANGE), ({"c4": 97, "c0": 91}, "CPU 97% (2)", RED),
  ({"c0": 100, "c4": 100, "c5": 100, "c6": 100, "c7": 100}, "CPU 100% (5)", RED)])
def test_the_highest_critical_core_and_how_many_are_over_90(cpu, monkeypatch, cores, text, col):
  load(cpu, **cores)
  assert cpu_text(cpu, monkeypatch) == (text, col), "at once, also without a mark"


def test_the_load_is_averaged_and_does_not_flicker(cpu, monkeypatch):
  assert cpu_text(cpu, monkeypatch) == ("CPU 60%", WHITE)
  load(cpu, c4=100)
  assert cpu_text(cpu, monkeypatch, 1.)[1] == WHITE, "a short peak"
  assert cpu_text(cpu, monkeypatch, 5.)[0] in [f"CPU {n}%" for n in range(80, 91)], "5 s: about two thirds of the way"
  assert cpu_text(cpu, monkeypatch, 60.) == ("CPU 100% (1)", RED)
  load(cpu, c4=90)
  cpu_text(cpu, monkeypatch, 60.)
  seen = set()
  for i in range(120):   # noise around the orange limit
    load(cpu, c4=94 if i % 2 else 87)
    seen.add(cpu_text(cpu, monkeypatch, .5))
  assert len({col for _, col in seen}) == 1 and len(seen) <= 2, seen
  load(cpu, c4=87)
  assert cpu_text(cpu, monkeypatch, 60.) == ("CPU 87%", WHITE)


def test_an_idle_core_neither_hides_the_others_nor_starts_the_average_again(cpu, monkeypatch):
  """An idle online core rounds to 0 %."""
  load(cpu, c4=93)
  assert cpu_text(cpu, monkeypatch) == ("CPU 93% (1)", ORANGE)
  load(cpu, c4=60, c6=0)
  assert cpu_text(cpu, monkeypatch, .6)[0] in [f"CPU {n}% (1)" for n in range(88, 93)], "still averaged"


@pytest.mark.parametrize("what", ["stale", "all 0", "short", "0-3,5-7", "0-3", "no file"])
def test_no_value_is_grey_and_logged_once(cpu, monkeypatch, what):
  load(cpu, c4=97)
  assert cpu_text(cpu, monkeypatch)[1] == RED and cpu.lines == []
  if what == "stale":
    cpu.sm.alive["deviceState"] = False
  elif what in ("all 0", "short"):
    cpu.sm.usage = [0] * 8 if what == "all 0" else [40, 40, 40, 40]
  elif what == "no file":
    (M.CPU_SYS / "online").unlink()
  else:   # hardwared has the load of core 5 at the place of 4 then
    (M.CPU_SYS / "online").write_text(what + "\n")
  assert cpu_text(cpu, monkeypatch, .6) == ("CPU --", GREY)
  cpu_text(cpu, monkeypatch, 60.)
  assert len(cpu.lines) == 1 and {"stale": "is old", "no file": "FileNotFoundError"}.get(what, "deviceState has") in cpu.lines[0]
  cpu.sm.alive["deviceState"] = True
  (M.CPU_SYS / "online").write_text("0-7\n")
  load(cpu)
  assert cpu_text(cpu, monkeypatch, .6) == ("CPU 60%", WHITE), "not averaged with the time before"
  assert len(cpu.lines) == 1


@pytest.mark.parametrize("screen", SCREENS)
@pytest.mark.parametrize("small", [False, True])
@pytest.mark.parametrize("kind", [None, "usb", "net"])
def test_the_row_from_right_to_left_is_mark_volts_cpu(cpu, monkeypatch, screen, small, kind):
  monkeypatch.setattr(J, "ui_mark", lambda params: kind and "runs")
  monkeypatch.setattr(J, "link_kind", lambda params: kind)
  load(cpu, c4=100)
  cpu.now[0] += M.REFRESH_S
  cpu.mark.small = small
  assert cpu_text(cpu, monkeypatch, screen=screen) == ("CPU 100% (1)", RED)
  assert [text for text, _ in cpu.texts] == {None: [], "usb": ["JL"], "net": ["JL", "12.6 V"]}[kind] + ["CPU 100% (1)"]
  row = [box for box in cpu.boxes if box.height == (30 if small else 60)]
  assert len(row) == len(cpu.texts) and row[0].x + row[0].width == screen.x + screen.width - M.RIGHT
  assert all(b.x + b.width + 8 == a.x and a.y == b.y for a, b in zip(row, row[1:], strict=False))
  assert row[0].y >= screen.y + screen.height - 40 - (0 if small else cpu.mark.lift), "the CES and EverDrive boxes and the alerts end above it"
  assert row[-1].x > screen.x + screen.width / 2


def test_the_ui_has_the_device_state_already():
  assert "deviceState" in ui_state.sm.data
