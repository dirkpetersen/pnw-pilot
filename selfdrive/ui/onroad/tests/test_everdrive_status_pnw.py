"""everdrive2pnw: the one-line EverDrive box in the lower-right corner.

Pure formatting/visibility logic. Nothing here draws: `_render` is never called, no raylib window is
opened and no device is needed.

WHY THE MODULE IS LOADED WITH STUBS RATHER THAN IMPORTED
`everdrive_status.py` imports `openpilot.common.params` (a COMPILED params_pyx), `ui_state` and the
raylib application layer; in an unbuilt worktree those abort the interpreter while loading the capnp
schemas, and on a built tree they would drag a real /dev/shm params store and a real font atlas into
a unit test. So the REAL SOURCE FILE is executed here (a typo or a bad import in it still fails this
module), with only its six leaf dependencies replaced -- and sys.modules is restored immediately
afterwards so nothing leaks into the rest of the suite. What is NOT covered by this choice is stated
plainly: the raylib draw calls in `_render`, and the real font metrics behind `measure_text_cached`.
"""
import collections
import contextlib
import math
import importlib.util
import pathlib
import sys
import types

import pytest

_SRC = pathlib.Path(__file__).resolve().parents[1] / "everdrive_status.py"
assert _SRC.is_file(), f"everdrive_status.py not found at {_SRC}"

_MISSING = object()


class FakeMem:
  """The /dev/shm params store. `payload = None` is a key that was never written -- which is what
  Params.get(..., return_default=True) returns, and the NORMAL state on a truck with no EverDrive."""

  def __init__(self):
    self.payload = None
    self.raises = None
    self.reads = 0

  def get(self, key, return_default=False):
    assert key == "EverDriveStatus", key
    self.reads += 1
    if self.raises is not None:
      raise self.raises
    return self.payload


class FakeUiParams:
  def __init__(self):
    self.disabled = False
    self.raises = None

  def get_bool(self, key):
    assert key == "DisableEverDrive", key
    if self.raises is not None:
      raise self.raises
    return self.disabled


class FakeLog:
  def __init__(self):
    self.calls = []

  def exception(self, *a, **k):
    self.calls.append(("exception", a))

  def error(self, *a, **k):
    self.calls.append(("error", a))

  def warning(self, *a, **k):
    self.calls.append(("warning", a))


MEM = FakeMem()
UI = types.SimpleNamespace(params=FakeUiParams())
LOG = FakeLog()
MEASURED: list[str] = []


def _measure(font, text, fs, spacing=0):
  """Deterministic monotone stand-in for measure_text_cached. NOT the device's font metrics -- the
  real px widths are verified separately against the .fnt files; here only the CALL COUNT and the
  fact that measurement is deferred are under test."""
  MEASURED.append(text)
  return types.SimpleNamespace(x=len(text) * fs * 0.5, y=fs)


def _mod(name, **attrs):
  m = types.ModuleType(name)
  for k, v in attrs.items():
    setattr(m, k, v)
  return m


class _StubWidget:
  def __init__(self):
    self._rect = None


try:
  import pyray as _rl                                        # noqa: F401  (real when available)
  _PYRAY = {}
except Exception:                                            # pragma: no cover - CI without raylib
  _PYRAY = {"pyray": _mod("pyray", Color=collections.namedtuple("Color", "r g b a"),   # r/g/b/a like the real cffi struct
                          Rectangle=lambda *a: a, Vector2=lambda *a: a)}


_STUBS = {
  "openpilot.common.params": _mod("openpilot.common.params", Params=lambda *a, **k: MEM),
  "openpilot.common.swaglog": _mod("openpilot.common.swaglog", cloudlog=LOG),
  "openpilot.selfdrive.ui.ui_state": _mod("openpilot.selfdrive.ui.ui_state", ui_state=UI),
  "openpilot.system.ui.lib.application": _mod(
    "openpilot.system.ui.lib.application",
    gui_app=types.SimpleNamespace(font=lambda w: w),
    FontWeight=types.SimpleNamespace(MEDIUM="Inter-Medium.ttf")),
  "openpilot.system.ui.lib.text_measure": _mod("openpilot.system.ui.lib.text_measure",
                                               measure_text_cached=_measure),
  "openpilot.system.ui.widgets": _mod("openpilot.system.ui.widgets", Widget=_StubWidget),
  **_PYRAY,
}


@contextlib.contextmanager
def _stubbed():
  saved = {k: sys.modules.get(k, _MISSING) for k in _STUBS}
  sys.modules.update(_STUBS)
  try:
    yield
  finally:
    for k, v in saved.items():
      if v is _MISSING:
        sys.modules.pop(k, None)
      else:
        sys.modules[k] = v


_spec = importlib.util.spec_from_file_location("everdrive_status_under_test", _SRC)
ed = importlib.util.module_from_spec(_spec)
with _stubbed():
  _spec.loader.exec_module(ed)


# ---------------------------------------------------------------- fixtures / data

# The MEASURED payload, as the producer publishes it (see ENERGY-RANGE-SIGNALS.md):
#   rangeKm 180.2 is the driver-confirmed dash reading, 112 mi
#   effWhKm 320.0 is VehElEffAvg_No_Dsply, raw 42, constant for the whole 13-minute drive
BASE = {"ts": 0.0, "acKw": 1.4, "acSeen": True, "rangeKm": 180.2, "effWhKm": 320.0,
        "effOk": True, "socPct": 49.99, "vMs": 0.0, "capKwh": 127.0}
# 131 kWh x 49.99 / 95.2 (owner 2026-12-24) -> the "(68.79kwh)" every form carries.
PACK = "(68.79kwh)"
MPH = 1.0 / 2.23694


@pytest.fixture
def now(monkeypatch):
  """One fake wall clock for the widget's staleness check (`ts` is a wall-clock heartbeat)."""
  t = [1_000_000.0]
  monkeypatch.setattr(ed, "time", types.SimpleNamespace(time=lambda: t[0], monotonic=lambda: t[0]))
  return t


def st(now, **over):
  return {**BASE, "ts": now[0], **over}


@pytest.fixture
def widget(now):
  MEM.payload = None
  MEM.raises = None
  MEM.reads = 0
  UI.params.disabled = False
  UI.params.raises = None
  LOG.calls.clear()
  MEASURED.clear()
  return ed.EverDriveStatusRenderer()


def poll(w, payload, disabled=False):
  """One _update_state cycle with the poll interval forced to have elapsed."""
  MEM.payload = payload
  UI.params.disabled = disabled
  w._last_poll = -1e9
  w._update_state()
  return w._cached_layout


# ---------------------------------------------------------------- T8


class TestTheFiveDocumentedOutputs:
  """The exact strings the owner approved (compact shapes, 2026-09-19). Lowercase `kw`/`mi`, no
  space after the colon, comma separators, ASCII `->`."""

  def test_charging_and_moving_projects_the_range(self, widget, now):
    assert widget._build_text(st(now, vMs=62 * MPH)) == "1.4kw,112m(68.79kwh)->117m"

  def test_charging_and_stopped_shows_the_gain_rate(self, widget, now):
    assert widget._build_text(st(now, vMs=0.0)) == "1.4kw,112m(68.79kwh),+2.7m/h"

  def test_acSeen_false_is_not_charging_and_never_a_manufactured_zero(self, widget, now):
    """acSeen False means the EverDrive message has NOT been received, so acKw is a CANParser
    pre-fill. "0.0 kW" would be a fabricated reading presented as a measurement."""
    out = widget._build_text(st(now, acSeen=False, acKw=0.0, vMs=62 * MPH))
    assert out == "--,112m(68.79kwh)"
    # Assert the POWER FIELD specifically, not a bare substring: since 2026-09-20 the line carries a
    # "(NN.NNkwh)" energy term, so "kw" appears in every form and is no longer a proxy for "a power
    # reading was printed". What must never appear is a fabricated 0.0 kW power term.
    assert out.startswith("--,"), out
    assert "0.0kw" not in out and "kw," not in out, out
    # and the guard is on acSeen ALONE, not on the value: a payload claiming power while saying the
    # message was never received is not trustworthy at any magnitude
    assert widget._build_text(st(now, acSeen=False, acKw=1.4, vMs=62 * MPH)) == "--,112m(68.79kwh)"
    assert widget._build_text(st(now, acSeen=False, acKw=1.4, vMs=0.0)) == "--,112m(68.79kwh)"

  def test_a_real_measured_zero_reads_the_same_way_to_the_driver(self, widget, now):
    """Charger unplugged, meter live: a genuine 0 kW. Same form -- "not charging" is the truth in
    both cases -- but it must come from the acKw <= _AC_ZERO_KW branch, not from acSeen."""
    assert widget._build_text(st(now, acSeen=True, acKw=0.0, vMs=62 * MPH)) == "--,112m(68.79kwh)"
    assert widget._build_text(st(now, acSeen=True, acKw=ed._AC_ZERO_KW, vMs=62 * MPH)) == "--,112m(68.79kwh)"
    assert widget._build_text(st(now, acSeen=True, acKw=0.06, vMs=0.0)).startswith("0.1kw,")

  def test_effOk_false_drops_the_projection_and_substitutes_nothing(self, widget, now):
    """effWhKm at its -100 Wh/km encoding floor is "not available". A default efficiency would
    manufacture a confident projection out of a signal we do not have."""
    out = widget._build_text(st(now, effOk=False, effWhKm=-100.0, vMs=62 * MPH))
    assert out == "1.4kw,112m(68.79kwh)"
    assert "->" not in out and "mi/h" not in out
    # and the guard is on effOk ALONE: a payload that says "not usable" while carrying a
    # usable-looking number must still be believed about the flag, not about the number
    assert widget._build_text(st(now, effOk=False, effWhKm=320.0, vMs=62 * MPH)) == "1.4kw,112m(68.79kwh)"
    assert widget._build_text(st(now, effOk=False, effWhKm=320.0, vMs=0.0)) == "1.4kw,112m(68.79kwh)"

  def test_a_stale_ts_hides_the_box(self, widget, now):
    assert widget._build_text(st(now, ts=now[0] - 12.0, vMs=62 * MPH)) is None
    assert widget._build_text(st(now, ts=now[0] - (ed._STALE_S + 0.01))) is None
    assert widget._build_text(st(now, ts=now[0] - (ed._STALE_S - 0.01))) is not None   # boundary control

  def test_every_emitted_character_exists_in_the_device_font_atlas(self, widget, now):
    """process.py builds the atlas from chr(32..126). A unicode arrow or a non-breaking space would
    render as tofu on the car and nowhere else."""
    outs = [widget._build_text(s) for s in (
      st(now, vMs=62 * MPH), st(now, vMs=0.0), st(now, acSeen=False),
      st(now, effOk=False), st(now, rangeKm=0.0), st(now, acKw=99.9, vMs=99 * MPH))]
    for out in outs:
      if out is None:
        continue
      assert all(32 <= ord(c) <= 126 for c in out), repr(out)


  def test_no_plausible_line_reaches_the_width_ceiling(self, widget, now):
    """REPLACED the exemplar-coverage test 2026-09-20, when the box started hugging the text. The
    risk is no longer clipping (the box grows to fit) but WIDTH: past _MAX_BOX_W the box begins
    reaching toward the green driving path. Checked in characters -- the stub measurement is not the
    device font -- across the whole PLAUSIBLE domain: a 9.6 kW L2 charger, the DBC's maximum range,
    and both ends of the efficiency band. The real px ceiling is pinned separately."""
    widest = 35     # chars: the longest shape the formatter can emit, "00.0kw,000m(000.00kwh),+00.0m/h"
    cases = [st(now, **o) for o in (
      {"vMs": 62 * MPH}, {"vMs": 0.0}, {"acSeen": False}, {"effOk": False},
      {"acKw": 9.6, "rangeKm": 409.3, "vMs": 0.0},
      {"acKw": 9.6, "rangeKm": 409.3, "vMs": 99 * MPH},
      {"acKw": 9.6, "rangeKm": 409.3, "effWhKm": 150.0, "vMs": 99 * MPH},
      {"acKw": 9.6, "rangeKm": 409.3, "effWhKm": 1159.9, "vMs": 99 * MPH},
      {"rangeKm": 0.0}, {"rangeKm": None}, {"acKw": 0.0})]
    for s in cases:
      out = widget._build_text(s)
      assert out is not None
      assert len(out) <= widest, f"{out!r} ({len(out)}) is wider than any exemplar ({widest})"

  def test_an_implausible_acKw_drops_the_gain_term_instead_of_clipping(self, widget, now):
    """GAP CLOSED 2026-09-19. This test was originally `test_KNOWN_GAP_...` and asserted the BROKEN
    behaviour (`ED:99.9kw,112mi,+194.0mi/h`, wider than the box) so the gap stayed visible. It is now
    inverted to pin the fix.

    Two independent guards close it, and this one is the second line of defence:
      * the producer bands 0x2A7 to 0..100 A / 0..277 V, so acKw can no longer exceed ~27.7 kW
        (gain <= ~53.8 mi/h, two integer digits, which is what the exemplar reserves);
      * the UI does not TRUST that, because acKw arrives over a mem-param from an aftermarket
        module -- so _GAIN_MAX_MI_H drops the term rather than printing it clipped.
    Showing LESS is honest; a clipped number silently corrupts the whole line, not just its last
    term (Rule 2). The change of form is the visible signal, exactly as it is for the projection."""
    out = widget._build_text(st(now, acKw=99.9, vMs=0.0))
    assert out == "99.9kw,112m(68.79kwh)", "the un-showable gain term must be dropped, not clipped"
    assert len(out) <= 35, "must stay within the longest shape the formatter can emit"


# ---------------------------------------------------------------- T9


class TestGuards:
  def test_a_missing_key_hides_the_box_and_logs_NOTHING(self, widget):
    """Absence is the normal steady state on the Tesla and on a Lightning with no module fitted. An
    alarm there would fire on every drive of one of the two cars, i.e. it would be the bug."""
    assert poll(widget, None) is None
    assert widget.stack_height == 0.0, "the CES box must render exactly where it does today"
    assert LOG.calls == [], f"absence must be silent, got {LOG.calls}"
    assert MEASURED == [], "no text measurement may happen while the box is hidden"

  def test_a_missing_key_backs_the_poll_off_but_never_permanently(self, widget, now):
    assert poll(widget, None) is None
    assert widget._poll_interval == ed._ABSENT_REFRESH_S
    assert widget._cached_layout is None, "no layout work at all while hidden"
    # ... and the charger can still be plugged in mid-drive
    assert poll(widget, st(now, vMs=62 * MPH)) is not None
    assert widget._poll_interval == ed._REFRESH_S
    assert widget._cached_layout is not None and widget.stack_height > 0.0
    # and it goes back to hidden + slow when the module is unplugged again
    assert poll(widget, None) is None
    assert widget._poll_interval == ed._ABSENT_REFRESH_S
    assert widget.stack_height == 0.0

  def test_every_numeric_field_explicitly_None_does_not_crash(self, widget, now):
    """A JSON null sails straight through dict.get(k, default); float(None) raises, and an exception
    in the UI render loop is this fork's documented brick scenario."""
    s = {"ts": now[0], "acKw": None, "acSeen": True, "rangeKm": None, "effWhKm": None,
         "effOk": True, "socPct": None, "vMs": None}
    out = widget._build_text(s)
    assert out == "--,--m", out
    assert "None" not in out and "nan" not in out

  def test_a_non_dict_payload_is_treated_as_absent(self, widget):
    for junk in ("not a dict", 42, [1, 2, 3], b"bytes"):
      assert poll(widget, junk) is None
    assert LOG.calls == []

  def test_a_missing_ts_key_hides_rather_than_showing_dead_numbers(self, widget, now):
    s = st(now)
    del s["ts"]
    assert widget._build_text(s) is None

  def test_range_zero_never_prints_zero_miles(self, widget, now):
    """rangeKm 0 is what a never-received VehElRnge would decode to. "0 mi" of range is a lie the
    driver would act on."""
    for out in (widget._build_text(st(now, rangeKm=0.0, vMs=62 * MPH)),
                widget._build_text(st(now, rangeKm=None, vMs=62 * MPH)),
                widget._build_text(st(now, rangeKm=0.0, acSeen=False))):
      # ",--m" pins the RANGE FIELD exactly. A bare "0m" check is no longer usable: since the kWh
      # term landed, an honest range like "110m" contains "0m" and would false-positive. If range
      # were ever printed as zero it would read ",0m" here, which this assertion excludes.
      assert ",--m" in out, out

  def test_crawling_uses_the_stopped_form_not_a_diverged_projection(self, widget, now):
    """rangeMi * P/(P - acKw) diverges as P approaches acKw. The cutoff is DERIVED from
    _PROJ_HEADROOM, so there is no separate magic mph threshold to drift."""
    for mph in (0.0, 0.5, 1.0, 2.0, 3.0):
      out = widget._build_text(st(now, vMs=mph * MPH))
      assert "->" not in out, f"{mph} mph projected: {out}"
      assert out == "1.4kw,112m(68.79kwh),+2.7m/h"

  def test_the_projection_switches_on_only_once_it_is_credible(self, widget, now):
    """Positive control for the test above: above the cutoff the projection DOES appear, and it
    tightens toward the plain range as speed rises.

    NOTE the cutoff is set by _PROJ_MAX_RATIO (2.0), not by _PROJ_HEADROOM (1.05): proj <= 2*range
    requires P_assumed >= 2*acKw, which is the stricter of the two. Both land on the stopped form,
    so the behaviour is right -- but the _PROJ_HEADROOM comment's "the low-speed cutoff is DERIVED
    from this guard" describes the weaker guard."""
    kwh_per_mi = 320.0 * ed._KM_PER_MI / 1000.0
    v_mph = ed._PROJ_MAX_RATIO * 1.4 / kwh_per_mi            # the speed the clamp actually requires
    assert v_mph > 1.4 * ed._PROJ_HEADROOM / kwh_per_mi      # ... and it is the binding one
    assert "->" not in widget._build_text(st(now, vMs=(v_mph - 0.2) * MPH))
    assert "->" in widget._build_text(st(now, vMs=(v_mph + 0.2) * MPH))
    projected = [int(widget._build_text(st(now, vMs=m * MPH)).split("->")[1].rstrip("mi"))
                 for m in (20, 40, 62, 80)]
    assert projected == sorted(projected, reverse=True) and projected[-1] >= 112

  def test_an_absurd_projection_falls_back_to_the_stopped_form(self, widget, now):
    """_PROJ_MAX_RATIO: a glitched efficiency can squeeze the denominator toward zero while still
    clearing _PROJ_HEADROOM. The change of FORM is the visible failure signal; a 4-digit projection
    would also overflow the fixed-width box.

    UPDATED 2026-09-19 (_GAIN_MAX_MI_H): an efficiency this glitched makes BOTH derived terms
    nonsense, not just the projection -- 3 Wh/km implies a gain of ~290 mi/h. So the fallback now
    goes one step further and drops the gain rate too, leaving ONLY the two measured quantities
    (charger power and the truck's own range). "When the efficiency is untrustworthy, show only what
    was measured" is the stronger and more honest property, so it is what this now asserts.
    The sane-efficiency low-speed case still shows the gain -- see the stopped-form test in T8."""
    out = widget._build_text(st(now, effWhKm=3.0, vMs=60 * MPH))
    assert "->" not in out, "an absurd projection must not print"
    assert not out.endswith("mi/h"), "a gain derived from an absurd efficiency must not print either"
    assert out == "1.4kw,112m(68.79kwh)"

  def test_the_disable_toggle_hides_the_box_and_backs_the_poll_off(self, widget, now):
    assert poll(widget, st(now, vMs=62 * MPH), disabled=True) is None
    assert widget._poll_interval == ed._ABSENT_REFRESH_S
    assert widget.stack_height == 0.0
    assert poll(widget, st(now, vMs=62 * MPH), disabled=False) is not None

  def test_an_unreadable_toggle_defaults_to_SHOWING_and_says_so_once(self, widget, now):
    """A params_keys.h / params_pyx.so mismatch raises UnknownKeyName. Defaulting to hidden would be
    a feature that quietly does nothing."""
    UI.params.raises = RuntimeError("UnknownKeyName: DisableEverDrive")
    for _ in range(5):
      assert poll(widget, st(now, vMs=62 * MPH)) is not None
    UI.params.raises = None
    assert [c for c in LOG.calls if c[0] == "exception"], "a real fault must be logged"
    assert len(LOG.calls) == 1, f"once, not once per poll: {LOG.calls}"

  def test_an_unreadable_status_key_hides_the_box_and_says_so_once(self, widget, now):
    """Distinct from an ABSENT key (which returns None through Params and must stay silent)."""
    MEM.raises = RuntimeError("UnknownKeyName: EverDriveStatus")
    for _ in range(5):
      assert poll(widget, None) is None
    assert len(LOG.calls) == 1 and LOG.calls[0][0] == "exception"

  def test_the_two_read_faults_are_logged_independently(self, widget, now):
    """One shared "already logged" flag would let the second, different failure go unreported."""
    UI.params.raises = RuntimeError("toggle")
    poll(widget, st(now))
    MEM.raises = RuntimeError("status")
    poll(widget, None)
    assert len(LOG.calls) == 2, LOG.calls

  def test_the_box_hugs_the_text_and_the_text_right_edge_never_moves(self, widget, now):
    """REPLACED the exemplar-width test 2026-09-20. The box used to be sized from fixed worst-case
    exemplars so it could not dance; the driver reported that this left 4-5 characters of empty black
    beside the line, so the box now hugs the ACTUAL text.

    That is safe for the reason the exemplars existed: the box is right-anchored and the text is
    right-aligned inside it, so shrinking the box moves only the BACKGROUND's left edge -- the text's
    right edge is invariant. This test pins both halves."""
    seen = []
    for mph, kw in ((62.0, 1.4), (0.0, 1.4), (62.0, 9.6), (35.0, 0.0)):
      text, box_w, text_w = poll(widget, st(now, vMs=mph * MPH, acKw=kw))
      assert box_w == pytest.approx(text_w + 2 * ed._PAD), "the box must hug the text"
      seen.append((box_w, text_w))
    # right edge of the text = (right margin) + _PAD, independent of box_w -- so it cannot move
    right_edges = {round(bw - tw - ed._PAD, 6) for bw, tw in seen}
    assert len(right_edges) == 1, f"the text's right inset must be constant, got {right_edges}"
    assert len({bw for bw, _ in seen}) > 1, "positive control: the box SHOULD resize with the form"

  def test_a_line_wider_than_the_ceiling_is_reported_not_silently_drawn(self, widget, now):
    """Rule 2 tripwire. _MAX_BOX_W is the width at which the box would start reaching toward the
    green driving path. The producer's bands make it unreachable, so tripping it means an input is
    out of band -- it must be logged, and NOT clamped (clamping would hide the fault)."""
    assert ed._MAX_BOX_W == 1000.0
    widget._too_wide_logged = False
    LOG.calls.clear()
    text, box_w, _ = poll(widget, st(now, vMs=62 * MPH))
    assert box_w <= ed._MAX_BOX_W, "this realistic line must NOT trip the ceiling"
    assert not LOG.calls, "and must not log"

    # Now FORCE an over-wide line. No plausible payload can reach the ceiling (the formatter tops out
    # around 32 chars and the stub measures len*fs*0.5), so the only way to exercise the tripwire is
    # to hand _update_state a pathological string directly. Without this, swapping the report for a
    # silent clamp survives the whole suite -- mutation W3 did exactly that.
    widget._too_wide_logged = False
    LOG.calls.clear()
    widget._build_text = lambda _st: "X" * 60
    widget._last_poll = -1e9
    widget._update_state()
    _t, wide_box_w, wide_text_w = widget._cached_layout
    assert wide_box_w > ed._MAX_BOX_W, "the box must NOT be clamped -- clamping hides the fault"
    assert wide_box_w == pytest.approx(wide_text_w + 2 * ed._PAD), "still hugging, not clamped"
    assert [c for c in LOG.calls if "exceeds" in str(c)], "Rule 2: an over-wide line must be LOGGED"

    n = len(LOG.calls)
    widget._last_poll = -1e9
    widget._update_state()
    assert len(LOG.calls) == n, "and logged at most once per session, not every poll"

  def test_the_stack_height_is_exactly_zero_while_hidden(self, widget, now):
    """augmented_road_view subtracts this from the CES box position every frame. Anything other
    than 0.0 while hidden moves an in-use overlay for a box that is not on screen."""
    assert poll(widget, None) is None and widget.stack_height == 0.0
    assert poll(widget, st(now, vMs=62 * MPH)) is not None
    assert widget.stack_height == ed._BOX_H + ed._STACK_GAP
    assert poll(widget, st(now, ts=now[0] - 12.0)) is None and widget.stack_height == 0.0


class TestThePackEnergyTerm:
  """everdrive2pnw (driver req 2026-09-20): "(NN.NNkwh)" beside the range it buys.

  Owner 2026-12-24: 131 kWh at a full charge, where socPct stops at about 95.2 %, and in line with
  socPct below that. The producer's capKwh plays no part."""

  @pytest.mark.parametrize("soc, want", [
    (100.0, "131.00"), (95.4, "131.00"), (95.2, "131.00"), (95.19, "130.99"),
    (85.24, "117.29"), (49.99, "68.79"), (47.12, "64.84"), (0.0, "0.00")])
  def test_131_at_a_full_charge_and_in_line_with_socPct(self, widget, now, soc, want):
    assert widget._build_text(st(now, socPct=soc, vMs=62 * MPH)) == f"1.4kw,112m({want}kwh)->117m"
    two = widget._build_text(st(now, **{**TestTwoLinesWhileCharging.ON, "socPct": soc}))
    assert two.split("\n")[0] == f"10.8kw 27kw {round(float(want))}kwh", two

  @pytest.mark.parametrize("cap", [121.3, 125.96, 130.3, None, float("nan")])
  def test_a_change_of_the_producers_capacity_does_not_move_it(self, widget, now, cap):
    assert widget._build_text(st(now, capKwh=cap, vMs=62 * MPH)) == "1.4kw,112m(68.79kwh)->117m"
    two = widget._build_text(st(now, **{**TestTwoLinesWhileCharging.ON, "capKwh": cap}))
    assert two.startswith("10.8kw 27kw 69kwh\n"), two

  def test_the_term_is_OMITTED_when_socPct_is_missing_never_zero(self, widget, now):
    """Rule 2. "(0.00kwh)" would read as an empty pack to a driver -- the most alarming possible
    lie this box could tell, and it would be pure fabrication from a missing signal."""
    out = widget._build_text(st(now, socPct=None, vMs=62 * MPH))
    assert "kwh" not in out, out
    assert "0.00" not in out, out
    assert out == "1.4kw,112m->117m", out      # the rest of the line is unaffected

  def test_the_term_appears_in_every_form_that_shows_a_range(self, widget, now):
    """Consistency: the driver should not have to wonder why it vanished at a stoplight."""
    assert "(68.79kwh)" in widget._build_text(st(now, vMs=62 * MPH))          # moving
    assert "(68.79kwh)" in widget._build_text(st(now, vMs=0.0))               # stopped
    assert "(68.79kwh)" in widget._build_text(st(now, acSeen=False))          # not charging
    assert "(68.79kwh)" in widget._build_text(st(now, effOk=False))           # no efficiency

  def test_miles_are_abbreviated_m_not_mi(self, widget, now):
    """Driver req 2026-09-20 -- "mi" -> "m" is what bought the width for the kWh term at _FS 48."""
    for out in (widget._build_text(st(now, vMs=62 * MPH)), widget._build_text(st(now, vMs=0.0))):
      assert "mi" not in out, out


class TestTheComputedRangeAtCurrentSpeed:
  """everdrive2pnw (2026-09-20) introduced a measured "@" range from `grossKw`. everdriveinstant2pnw
  (2026-10-31) moved every measured range to the MOVING form (TestTheMovingForm), so these now pin
  that a stopped payload IGNORES grossKw and keeps the truck's own range, exactly as it shipped."""

  # 59.35 kWh at 20 kW and 62 mph -> 183.985 mi, and the projection at 1.4 kW in -> 197.8 mi
  MEAS = {"energyKwh": 59.35, "grossKw": 20.0, "vMs": 62 * MPH}

  @pytest.mark.parametrize("over", [
    {"grossKw": None},                       # stopped / below 10 mph / window not filled
    {"energyKwh": None},                     # socPct or capKwh missing upstream
    {"grossKw": 0.0},                        # would be a division by zero
    {"grossKw": -5.0},                       # would be a NEGATIVE range
    {"energyKwh": 0.0},                      # an empty pack is not a range of zero miles
    {},                                      # since 2026-10-31 a GOOD grossKw is ignored too
  ])
  def test_every_unusable_input_falls_back_to_the_trucks_own_range(self, widget, now, over):
    out = widget._build_text(st(now, **{**self.MEAS, **over}))
    assert out == "1.4kw,112m(68.79kwh)->117m", out
    assert "@" not in out, "a fallback must not be dressed up as a measurement"

  def test_a_stationary_truck_never_prints_a_computed_zero(self, widget, now):
    """Kills mutation U8 (`0.0 < r` -> `0.0 <= r`). At 0 mph the computed range is exactly 0, and
    "@0m" would tell the driver he has no range while the truck sits with a half-full pack. The
    producer already withholds grossKw below ~10 mph, but this box does not get to assume that --
    acKw arrives over a mem-param from an aftermarket module and the whole payload is untrusted."""
    out = widget._build_text(st(now, energyKwh=59.35, grossKw=20.0, vMs=0.0))
    assert "@" not in out and "@0" not in out, out
    assert out == "1.4kw,112m(68.79kwh),+2.7m/h", out

  def test_a_missing_grossKw_key_entirely_is_the_fallback_not_a_crash(self, widget, now):
    """An older producer, or the very first payload of a session, simply has no such key."""
    s = st(now, vMs=62 * MPH)
    assert "grossKw" not in s and "energyKwh" not in s
    assert widget._build_text(s) == "1.4kw,112m(68.79kwh)->117m"

  def test_the_widest_line_this_can_emit_stays_inside_the_ceiling(self, widget, now):
    """Character-count guard (the stub measurement is not the device font; the real px worst case is
    pinned in the _FS comment, measured against the device's own Inter-Medium.fnt). 31 chars is
    '44.4kw,444m(444.44kwh),+44.4m/h' -- every range term is bounded to 3 digits by _RANGE_MAX_MI
    (499, so the projection is <= 998) and the truck's own 254 mi band."""
    widest = 31
    cases = [
      st(now, **self.MEAS),
      st(now, **self.MEAS, acKw=27.7),
      st(now, energyKwh=474.63, grossKw=59.0, vMs=62 * MPH, acKw=27.7, socPct=100.0, capKwh=474.63),
      st(now, energyKwh=59.35, grossKw=15.0, vMs=62 * MPH, acKw=9.6, socPct=100.0, capKwh=474.63),
      st(now, energyKwh=0.5, grossKw=277.7, vMs=10 * MPH, acKw=27.7, socPct=100.0, capKwh=474.63),
      st(now, **self.MEAS, acSeen=False),
    ]
    for s in cases:
      out = widget._build_text(s)
      assert out is not None
      assert len(out) <= widest, f"{out!r} ({len(out)}) is wider than the bounded worst case"
      assert all(32 <= ord(c) <= 126 for c in out), repr(out)   # '@' is 64, in the device atlas



class TestTheMovingForm:
  """everdriveinstant2pnw (owner 2026-10-31): while the producer says `moving`, the line is built from
  the measured pack load and the last-mile energy -- no projection. The load is grossKw (the SoC
  window) since everdrivesoc2pnw (2026-11-02); it was pNowKw (motor 2) before."""

  # 59.35 kWh at 20 kW net and 62 mph -> 184 mi; last mile 0.5 kWh -> 118.7 mi
  # mileEst False: the mile fields in these tests are a fully measured mile unless a test says not.
  MOV = {"moving": True, "vMs": 62 * MPH, "energyKwh": 59.35, "grossKw": 20.0, "acKw": 0.0, "mileEst": False}

  def test_the_first_moving_payload_shows_the_current_load_range_at_once(self, widget, now):
    """THE owner requirement: no wait. No grossKw, no mile yet -- the number is there anyway."""
    assert widget._build_text(st(now, **self.MOV)) == "184m(68.79kwh),1mi:184m"

  def test_before_the_first_mile_the_last_mile_term_repeats_the_instant_one(self, widget, now):
    """Owner 2026-11-01: the shape never changes while driving."""
    assert widget._build_text(st(now, **self.MOV, mileLoadKw=None, mileAcKw=None)) == "184m(68.79kwh),1mi:184m"
    # after it: term 1's formula on the mile mean load, 59.35 / 31 x 62 = 118.7
    assert widget._build_text(st(now, **self.MOV, mileLoadKw=31.0, mileAcKw=0.0)) == "184m(68.79kwh),1mi:119m"

  def test_the_terms_track_their_inputs(self, widget, now):
    """Positive control: constants would not move."""
    out = widget._build_text(st(now, **{**self.MOV, "grossKw": 40.0, "vMs": 31 * MPH}, mileLoadKw=31.0, mileAcKw=0.0))
    assert out == "46m(68.79kwh),1mi:59m", out

  def test_generator_on_puts_the_kw_first_nets_the_charge_and_drops_the_kwh(self, widget, now):
    out = widget._build_text(st(now, **{**self.MOV, "acKw": 1.4, "grossKw": 21.4}, mileLoadKw=20.0, mileAcKw=1.0))
    assert out == "1.4kw,120m,1mi:118m", out          # dash 112 x 21.4 / 20.0; mile 112 x 20 / 19
    assert "kwh" not in out, "the pack kWh is never shown while charging and moving"

  def test_acSeen_false_is_generator_off_whatever_acKw_says(self, widget, now):
    assert widget._build_text(st(now, **{**self.MOV, "acKw": 1.4}, acSeen=False)) == "184m(68.79kwh),1mi:184m"

  @pytest.mark.parametrize("over", [
    {"grossKw": 1.0},                     # coasting: 3680 mi, over the ceiling
    {"energyKwh": None},                 # no pack energy
  ])
  def test_an_unusable_current_load_is_marked_never_bare(self, widget, now, over):
    """Coordinator 2026-11-01: a bare range is always measured. Over the ceiling: the speed estimate;
    no energy: nothing to divide, so the dash range. Both "?"."""
    want = "?112m" if "energyKwh" in over else "?111m"
    out = widget._build_text(st(now, **{**self.MOV, **over}))
    assert out == f"{want}(68.79kwh),1mi:{want}", out
    out = widget._build_text(st(now, **{**self.MOV, **over}, mileLoadKw=31.0, mileAcKw=0.0))
    # with no pack energy the last mile has nothing to divide either
    assert out == (f"{want}(68.79kwh),1mi:--" if "energyKwh" in over else f"{want}(68.79kwh),1mi:119m"), out

  def test_net_charging_while_moving_has_no_finite_range(self, widget, now):
    """9.6 kW in, 5 kW load: the pack is gaining. No "m/h" while moving (owner 2026-11-01)."""
    assert widget._build_text(st(now, **{**self.MOV, "acKw": 9.6, "grossKw": 5.0})) == "9.6kw,>999m,1mi:>999m"

  @pytest.mark.parametrize("mile", [-5.0, 0.0, 2.0])
  def test_an_unusable_last_mile_is_shown_as_dashes_not_a_number(self, widget, now, mile):
    """A mile mean load of regen, zero, or 1840 mi over the ceiling: '1mi:--', never a bent number."""
    out = widget._build_text(st(now, **self.MOV, mileLoadKw=mile, mileAcKw=0.0))
    assert out == "184m(68.79kwh),1mi:--", out

  def test_no_truck_range_falls_back_to_dashes_never_zero(self, widget, now):
    # No measured load and no efficiency: no estimate either, and "?" is never put on "--m".
    out = widget._build_text(st(now, **{**self.MOV, "grossKw": None}, rangeKm=None, effOk=False))
    assert out == "--m(68.79kwh),1mi:--m", out

  def test_stopped_or_parked_is_exactly_the_old_form_and_ignores_the_instant_terms(self, widget, now):
    """moving False (or absent): the kWh is shown and the instant terms play no part."""
    for moving in (False, None):
      s = st(now, **{**self.MOV, "moving": moving, "acKw": 1.4, "vMs": 0.0}, mileLoadKw=31.0, mileAcKw=0.0)
      assert widget._build_text(s) == "1.4kw,112m(68.79kwh),+2.7m/h"
      s = st(now, **{**self.MOV, "moving": moving, "vMs": 0.0})
      assert widget._build_text(s) == "--,112m(68.79kwh)"

  def test_the_stopped_form_ignores_grossKw(self, widget, now):
    """The measured '@' path was removed from the stopped form; grossKw is only used while moving."""
    assert widget._build_text(st(now, energyKwh=59.35, grossKw=20.0, vMs=62 * MPH)) == "1.4kw,112m(68.79kwh)->117m"

  def test_moving_forms_stay_inside_the_stopped_worst_case(self, widget, now):
    """All-max moving payloads. The real-font table at _FS has the px numbers; this is the char guard."""
    cases = [
      st(now, **{**self.MOV, "acKw": 27.7, "grossKw": 27.8, "energyKwh": 474.63}, mileLoadKw=27.8, mileAcKw=0.0),
      st(now, **{**self.MOV, "grossKw": 59.0, "energyKwh": 474.63}, mileLoadKw=59.0, mileAcKw=0.0,
         socPct=100.0, capKwh=474.63),
      st(now, **{**self.MOV, "grossKw": -1.0}, mileLoadKw=-1.0, mileAcKw=0.0, socPct=100.0, capKwh=474.63),
    ]
    for s in cases:
      out = widget._build_text(s)
      assert len(out) <= 31, out
      assert all(32 <= ord(c) <= 126 for c in out), repr(out)


class TestReviewFixes:
  """Gemini 4 Argon review of a9e7ec1e (2026-11-01)."""

  MOV = TestTheMovingForm.MOV

  def test_a_computed_range_under_half_a_mile_never_prints_zero(self, widget, now):
    """0.4 kWh at 40 kW and 20 mph is 0.2 mi: '@0m' is a zero range. Fall back instead."""
    out = widget._build_text(st(now, **{**self.MOV, "energyKwh": 0.4, "grossKw": 40.0, "vMs": 20 * MPH},
                                mileLoadKw=40.0, mileAcKw=0.0))
    assert "@0m" not in out and "1mi:0m" not in out, out
    assert out.startswith("?1m(") and out.endswith(",1mi:--"), out      # estimate 0.4 / 11.5 kW x 20 = 0.7
    # positive control at the boundary: 0.6 mi still prints, as "1"
    assert "1m" in widget._build_text(st(now, **{**self.MOV, "energyKwh": 1.2, "grossKw": 40.0, "vMs": 20 * MPH}))

  def test_generator_off_the_mile_ignores_the_mile_ac_mean(self, widget, now):
    """everdrivemile2pnw: generator off, R2 is energyKwh / mileLoadKw x mph, like term 1 (no AC term)."""
    s = st(now, **self.MOV, mileLoadKw=31.0, mileAcKw=5.0)
    assert widget._build_text(s).endswith(",1mi:119m")
    assert widget._build_text({**s, "acSeen": False}).endswith(",1mi:119m")

  @pytest.mark.parametrize("moving", [True, False])
  def test_a_truck_range_under_half_a_mile_is_dashes_not_zero(self, widget, now, moving):
    out = widget._build_text(st(now, **{**self.MOV, "moving": moving, "grossKw": None, "vMs": 0.0},
                                rangeKm=0.5, acSeen=False))
    assert "--m" in out and ",0m" not in out and not out.startswith("0m"), out


class TestRoundThenBound:
  """Gemini BLOCK on 7ee73b47 (2026-11-01): every printed number is bounded AFTER rounding."""

  MOV = TestTheMovingForm.MOV
  MI_PER_KWH = 1000.0 / (320.0 * 1.60934)

  def test_the_gain_text_rounds_first_then_bounds(self):
    """The BLOCK cases, on the shared helper (the moving form no longer prints a gain at all)."""
    assert ed._gain_text(-0.0) is None and ed._gain_text(0.0) is None, "never '+-0.0' / '+0.0'"
    assert ed._gain_text(0.04) is None and ed._gain_text(0.05) is not None
    assert ed._gain_text(99.96) is None, "rounds to 100.0: three integer digits"
    assert ed._gain_text(99.94) == "+99.9m/h"

  def test_the_stopped_gain_has_the_same_bound(self, widget, now):
    ac = 99.96 / self.MI_PER_KWH
    out = widget._build_text(st(now, acKw=ac, vMs=0.0))
    assert "m/h" not in out, out

  def test_a_range_of_exactly_half_a_mile_never_prints_zero(self, widget, now):
    # r = e / p * mph = 0.5 exactly: format(0.5, ".0f") is "0" (round half to even)
    out = widget._build_text(st(now, **{**self.MOV, "energyKwh": 0.5, "grossKw": 62.0}))
    assert "0m" not in out.split("(")[0] and out.startswith("?1m("), out     # estimate 0.94 mi
    assert widget._build_text(st(now, rangeKm=0.5 * 1.60934, vMs=0.0, acSeen=False)).startswith("--,--m")

  @pytest.mark.parametrize("field", ["grossKw", "energyKwh", "acKw", "mileLoadKw", "mileAcKw", "rangeKm", "vMs", "socPct"])
  def test_an_infinite_or_nan_field_never_crashes(self, widget, now, field):
    for bad in (float("inf"), float("-inf"), float("nan")):
      out = widget._build_text(st(now, **{**self.MOV, "acKw": 1.4, "mileLoadKw": 31.0, "mileAcKw": 0.0, field: bad}))
      assert out is not None and "inf" not in out and "nan" not in out, out

  def test_a_computed_overflow_never_crashes(self, widget, now):
    """Finite inputs can still overflow: 59 kWh / 1e-320 kW is inf, and round(inf) raises."""
    out = widget._build_text(st(now, **{**self.MOV, "grossKw": 1e-320, "mileLoadKw": 1e-320, "mileAcKw": 0.0}))
    assert out == "?111m(68.79kwh),1mi:--", out


class TestPresenceIsAReading:
  """Review of 63557d96 (2026-11-01): a present but non-finite or non-numeric value is no reading."""

  MOV = TestTheMovingForm.MOV

  @pytest.mark.parametrize("bad", [None, float("nan"), float("inf"), float("-inf"), "bad", -5.0, -1.5e308, 100.1, 163.83])
  def test_a_bad_soc_omits_the_kwh_never_zero(self, widget, now, bad):
    assert widget._build_text(st(now, vMs=0.0, socPct=bad)) == "1.4kw,112m,+2.7m/h"
    assert widget._build_text(st(now, **{**self.MOV, "socPct": bad})) == "184m,1mi:184m"
    two = widget._build_text(st(now, **{**TestTwoLinesWhileCharging.ON, "socPct": bad}))
    assert two == "10.8kw 27kw\n227m 1mi:227m d:187m", two

  def test_a_negative_zero_soc_has_no_minus_sign(self, widget, now):
    assert "(0.00kwh)" in widget._build_text(st(now, vMs=0.0, socPct=-0.0))

  @pytest.mark.parametrize("bad", [float("nan"), float("inf"), "bad"])
  def test_a_bad_grossKw_is_no_measured_load_not_zero_load(self, widget, now, bad):
    # no reading -> the speed estimate, marked "?": 112 x 33.13 / 23.13 = 160
    assert widget._build_text(st(now, **{**self.MOV, "acKw": 10.0, "grossKw": bad})) == \
      "10.0kw,?160m,1mi:?160m"

  @pytest.mark.parametrize("bad", [float("nan"), float("inf"), "bad"])
  def test_a_bad_mileLoadKw_is_no_mile_yet(self, widget, now, bad):
    out = widget._build_text(st(now, **self.MOV, mileLoadKw=bad, mileAcKw=0.0))
    assert out == "184m(68.79kwh),1mi:184m", out          # no mile yet: the instant term


class TestGeneratorOnAlwaysThreeTerms:
  """Owner 2026-11-01: moving with the generator on is ALWAYS "<kw>kw,<R1>,1mi:<R2>"."""

  MOV = TestTheMovingForm.MOV
  DASH = 180.2 / 1.60934                                       # BASE rangeKm, 111.97 mi

  def _on(self, widget, now, **over):
    return widget._build_text(st(now, **{**self.MOV, "acKw": 10.8, **over}))

  def test_the_owners_example_141_mi_30_kw_10_8_kw_is_220(self, widget, now):
    assert self._on(widget, now, grossKw=30.0, rangeKm=141.0 * 1.60934) == "10.8kw,220m,1mi:220m"
    assert round(141.0 * 30.0 / 19.2) == 220

  def test_R1_needs_no_capacity(self, widget, now):
    out = self._on(widget, now, grossKw=30.0, energyKwh=None, capKwh=None, socPct=None, rangeKm=141.0 * 1.60934)
    assert out == "10.8kw,220m,1mi:220m", out

  @pytest.mark.parametrize("p_now", [10.8, 5.0, -20.0])
  def test_the_generator_covering_the_load_is_over_999(self, widget, now, p_now):
    assert self._on(widget, now, grossKw=p_now) == "10.8kw,>999m,1mi:>999m"

  def test_no_measured_load_is_the_speed_estimate_marked(self, widget, now):
    assert self._on(widget, now, grossKw=None) == "10.8kw,?166m,1mi:?166m"     # 112 x 33.13 / 22.33

  def test_before_the_first_mile_R2_repeats_R1(self, widget, now):
    assert self._on(widget, now, grossKw=15.0) == "10.8kw,400m,1mi:400m"

  def test_a_mile_whose_mean_load_the_charge_covers_is_over_999(self, widget, now):
    assert self._on(widget, now, grossKw=30.0, mileLoadKw=10.0, mileAcKw=10.8) == "10.8kw,175m,1mi:>999m"

  def test_a_computable_mile_is_its_own_range(self, widget, now):
    # dash 111.97 x 25 / (25 - 10.8) = 197.1
    assert self._on(widget, now, grossKw=30.0, mileLoadKw=25.0, mileAcKw=10.8) == "10.8kw,175m,1mi:197m"

  def test_the_mile_needs_no_capacity_either(self, widget, now):
    assert self._on(widget, now, grossKw=30.0, mileLoadKw=25.0, mileAcKw=10.8, energyKwh=None) == "10.8kw,175m,1mi:197m"

  def test_over_999_on_either_term(self, widget, now):
    assert self._on(widget, now, grossKw=11.0) == "10.8kw,>999m,1mi:>999m"       # 112 x 11 / 0.2
    assert self._on(widget, now, grossKw=30.0, mileLoadKw=11.0, mileAcKw=10.8) == "10.8kw,175m,1mi:>999m"

  def test_the_999_bound_is_on_the_rounded_value(self, widget, now):
    for target, want in ((999.4, "999m"), (999.6, ">999m")):
      p = 10.8 * target / (target - self.DASH)
      assert self._on(widget, now, grossKw=p).startswith(f"10.8kw,{want},"), target

  def test_no_dash_range_is_the_only_dashes(self, widget, now):
    assert self._on(widget, now, grossKw=30.0, rangeKm=None) == "10.8kw,--m,1mi:--m"
    assert self._on(widget, now, grossKw=30.0, rangeKm=None, mileLoadKw=25.0, mileAcKw=10.8) == "10.8kw,--m,1mi:--m"

  def test_the_form_is_always_three_terms(self, widget, now):
    import re
    shape = re.compile(r"^\d+\.\dkw,\??(\d+|>999|--)m,1mi:\??(\d+|>999|--)m$")
    for p_now in (None, -20.0, 0.0, 5.0, 10.8, 10.81, 11.0, 15.0, 30.0, 200.0, float("nan")):
      for mile in ({}, {"mileLoadKw": 25.0, "mileAcKw": 10.8}, {"mileLoadKw": 5.0, "mileAcKw": 10.8},
                   {"mileLoadKw": -5.0, "mileAcKw": 0.0}, {"mileLoadKw": 25.0, "energyKwh": None}):
        out = self._on(widget, now, grossKw=p_now, **mile)
        assert shape.match(out), out

  def test_no_moving_payload_ever_renders_m_per_h(self, widget, now):
    """Owner 2026-11-01: no m/h numbers while driving, generator on or off."""
    for ac in (0.0, 0.06, 1.4, 10.8, 27.7, 60.0):
      for p_now in (None, -50.0, -5.0, 0.0, 0.03, 1.0, 1.4, 5.0, 10.8, 30.0):
        for mile in ({}, {"mileLoadKw": 25.0, "mileAcKw": 10.8}, {"mileLoadKw": 5.0, "mileAcKw": 10.8},
                     {"mileLoadKw": -5.0, "mileAcKw": 0.0}, {"mileLoadKw": 31.0, "mileAcKw": 0.0}):
          for acseen in (True, False):
            out = widget._build_text(st(now, **{**self.MOV, "acKw": ac, "grossKw": p_now}, acSeen=acseen, **mile))
            assert "m/h" not in out, out

  def test_generator_off_a_mile_with_charge_in_it_is_still_the_load_figure(self, widget, now):
    """The charge was on for part of the mile and is off now: R2 is the load figure, no ">999m"."""
    out = widget._build_text(st(now, **self.MOV, mileLoadKw=31.0, mileAcKw=10.8))
    assert out == "184m(68.79kwh),1mi:119m", out

  def test_the_widest_form_stays_inside_the_char_bound(self, widget, now):
    out = self._on(widget, now, acKw=27.7, grossKw=27.7, mileLoadKw=27.7, mileAcKw=27.7)
    assert out == "27.7kw,>999m,1mi:>999m" and len(out) <= 31, out

  def test_stopped_forms_keep_their_gain(self, widget, now):
    assert widget._build_text(st(now, acKw=1.4, vMs=0.0)) == "1.4kw,112m(68.79kwh),+2.7m/h"


class TestEstimateMarker:
  """Owner 2026-11-01: no "@" anywhere; a leading "?" on every figure NOT from the measured grossKw.
  BASE: 320 Wh/km at 62 mph (99.78 km/h) = 31.93 kW + 1.2 kW accessories = 33.13 kW estimated."""

  MOV = TestTheMovingForm.MOV
  P_EST = 320.0 / 1000.0 * (62.0 / 2.23694 * 3.6) + 1.2

  def test_the_estimate_mirrors_the_producer_accessory_load(self):
    assert ed._P_ACC_KW == 1.2, "change everdrive_pnw.P_ACC_KW (opendbc) together with this"

  def test_no_grossKw_is_the_speed_estimate_with_a_question_mark(self, widget, now):
    out = widget._build_text(st(now, **{**self.MOV, "grossKw": None}))
    assert out == f"?{round(59.35 / self.P_EST * 62)}m(68.79kwh),1mi:?111m", out
    assert self.P_EST == pytest.approx(33.13, abs=0.01)
    assert widget._build_text(st(now, **{**self.MOV, "acKw": 10.8, "grossKw": None})) == \
      f"10.8kw,?{round(112 * self.P_EST / (self.P_EST - 10.8))}m,1mi:?166m"

  def test_the_question_mark_drops_as_soon_as_grossKw_is_published(self, widget, now):
    assert widget._build_text(st(now, **self.MOV)) == "184m(68.79kwh),1mi:184m"
    assert widget._build_text(st(now, **{**self.MOV, "acKw": 10.8, "grossKw": 30.0})) == "10.8kw,175m,1mi:175m"

  def test_over_999_without_a_question_mark_only_from_a_measured_load(self, widget, now):
    assert widget._build_text(st(now, **{**self.MOV, "acKw": 10.8, "grossKw": 10.0})) == "10.8kw,>999m,1mi:>999m"

  def test_an_estimate_at_or_under_the_charge_is_question_over_999(self, widget, now):
    out = widget._build_text(st(now, **{**self.MOV, "acKw": 40.0, "grossKw": None}))
    assert out == "40.0kw,?>999m,1mi:?>999m", out

  def test_a_missing_reading_never_prints_a_bare_over_999(self, widget, now):
    for ac in (0.0, 5.0, 33.0, 40.0, 60.0):
      for mile in ({}, {"mileLoadKw": 5.0, "mileAcKw": 10.8, "mileEst": True}, {"mileLoadKw": 30.0, "mileEst": True}):
        for eff in (True, False):
          out = widget._build_text(st(now, **{**self.MOV, "acKw": ac, "grossKw": None, **mile}, effOk=eff))
          assert ">999m" not in out.replace("?>999m", ""), out

  def test_a_fully_measured_mile_has_no_question_mark(self, widget, now):
    out = widget._build_text(st(now, **{**self.MOV, "acKw": 10.8, "grossKw": 30.0}, mileLoadKw=25.0, mileAcKw=10.8))
    assert out == "10.8kw,175m,1mi:197m", out

  def test_a_partly_estimated_mile_has_a_question_mark(self, widget, now):
    out = widget._build_text(st(now, **{**self.MOV, "acKw": 10.8, "grossKw": 30.0, "mileEst": True},
                                mileLoadKw=25.0, mileAcKw=10.8))
    assert out == "10.8kw,175m,1mi:?197m", out
    out = widget._build_text(st(now, **{**self.MOV, "mileEst": True}, mileLoadKw=31.0, mileAcKw=0.0))
    assert out == "184m(68.79kwh),1mi:?119m", out
    out = widget._build_text(st(now, **{**self.MOV, "acKw": 10.8, "grossKw": 30.0, "mileEst": True},
                                mileLoadKw=10.0, mileAcKw=10.8))
    assert out == "10.8kw,175m,1mi:?>999m", out

  @pytest.mark.parametrize("p_now", [-5.0, 0.0])
  def test_generator_off_regen_or_coasting_is_the_speed_estimate_not_the_bare_dash_range(self, widget, now, p_now):
    """Coordinator 2026-11-01: the bare dash range would look like a measured range."""
    assert widget._build_text(st(now, **{**self.MOV, "grossKw": p_now})) == "?111m(68.79kwh),1mi:?111m"
    out = widget._build_text(st(now, **{**self.MOV, "grossKw": p_now}, mileLoadKw=31.0, mileAcKw=0.0))
    assert out == "?111m(68.79kwh),1mi:119m", out           # the mile itself was measured
    out = widget._build_text(st(now, **{**self.MOV, "grossKw": p_now}, effOk=False))
    assert out == "?112m(68.79kwh),1mi:?112m", out          # no estimate either: the dash range, still "?"

  def test_sweep_a_bare_generator_off_range_is_always_a_live_plausible_measurement(self, widget, now):
    """Coordinator 2026-11-01: bare (no "?") first term only when grossKw is published and the measured range
    energyKwh / grossKw x mph rounds into 1..499."""
    n = bare = 0
    for p_now in (None, float("nan"), -50.0, -5.0, 0.0, 0.01, 0.5, 1.0, 2.36, 2.4, 5.0, 20.0, 62.0, 200.0, 1e4):
      for e in (None, 0.0, 0.4, 0.5, 1.2, 59.35, 120.0):
        for eff in (True, False):
          for rng_km in (None, 180.2):
            out = widget._build_text(st(now, **{**self.MOV, "grossKw": p_now, "energyKwh": e}, effOk=eff,
                                        rangeKm=rng_km))
            first = out.split("(")[0].split(",")[0]
            measured = None
            if p_now is not None and p_now == p_now and p_now > 0 and e:
              measured = round(e / p_now * 62.0)
            if not first.startswith("?") and first != "--m":
              bare += 1
              assert measured is not None and 1 <= measured <= 499 and first == f"{measured}m", (p_now, e, out)
            n += 1
    assert n == 15 * 7 * 2 * 2 and bare > 0, "positive control: some bare ranges must exist"

  def test_generator_on_a_measured_load_under_the_charge_is_still_measured(self, widget, now):
    assert widget._build_text(st(now, **{**self.MOV, "acKw": 10.8, "grossKw": -5.0})) == "10.8kw,>999m,1mi:>999m"

  def test_a_mile_from_an_older_producer_without_mileEst_is_not_called_measured(self, widget, now):
    mov = {k: v for k, v in self.MOV.items() if k != "mileEst"}
    out = widget._build_text(st(now, **mov, mileLoadKw=31.0, mileAcKw=0.0))
    assert out == "184m(68.79kwh),1mi:?119m", out

  def test_before_the_first_mile_the_term_carries_the_instant_question_mark(self, widget, now):
    out = widget._build_text(st(now, **{**self.MOV, "grossKw": None, "mileEst": None}))
    assert out == "?111m(68.79kwh),1mi:?111m", out

  def test_no_at_sign_and_no_m_per_h_in_any_moving_form(self, widget, now):
    n = 0
    for ac in (0.0, 1.4, 10.8, 40.0):
      for p_now in (None, -5.0, 0.0, 5.0, 10.8, 30.0, float("nan")):
        for mile in ({}, {"mileLoadKw": 31.0, "mileAcKw": 0.0}, {"mileLoadKw": 5.0, "mileAcKw": 10.8},
                     {"mileLoadKw": 25.0, "mileAcKw": 10.8}):
          for mile_est in (True, False, None):
            for eff in (True, False):
              out = widget._build_text(st(now, **{**self.MOV, "acKw": ac, "grossKw": p_now, "mileEst": mile_est},
                                          effOk=eff, **mile))
              assert "@" not in out and "m/h" not in out and "?--" not in out, out
              n += 1
    assert n == 4 * 7 * 4 * 3 * 2

  def test_no_at_sign_in_any_stopped_form(self, widget, now):
    for ac in (0.0, 1.4, 10.8):
      for v in (0.0, 2.0):
        out = widget._build_text(st(now, acKw=ac, vMs=v))
        assert "@" not in out, out


class TestNoBareFigureUnlessMeasured:
  """Gemini SHIP-WITH-FIXES on b7ec8dbb56 (2026-11-01): while moving, a figure without "?" is always a
  measured one, on EVERY term, generator on or off. The expected measured figures are rebuilt here
  from the inputs; the printed bound helpers (_miles, _range_text) have their own tests."""

  MOV = TestTheMovingForm.MOV

  @staticmethod
  def _live(x):
    return isinstance(x, float) and math.isfinite(x)

  def test_sweep_every_bare_figure_is_a_measurement(self, widget, now):
    n = bare = 0
    mph = 62.0
    for ac in (0.0, 10.8, 40.0):
      for p_now in (None, float("nan"), -5.0, 0.0, 1.0, 10.8, 20.0, 30.0, 200.0):
        for e in (None, 0.2, 59.35):
          for mile in (None, (31.0, 0.0), (25.0, 10.8), (5.0, 10.8), (-5.0, 0.0), (2.0, 0.0), (1e-6, 0.0)):
            for mile_est in (True, False, None):
              for eff in (True, False):
                for rng_km in (None, 180.2):
                  over = {"acKw": ac, "grossKw": p_now, "energyKwh": e, "mileEst": mile_est}
                  if mile is not None:
                    over.update(mileLoadKw=mile[0], mileAcKw=mile[1])
                  out = widget._build_text(st(now, **{**self.MOV, **over}, effOk=eff, rangeKm=rng_km))
                  n += 1
                  charging = ac > 0.05
                  if charging:
                    _, r1, r2 = out.split(",")
                  else:
                    r1, r2 = out.split("(")[0], out.split(",1mi:")[1]
                    r1 = r1.split(",")[0]
                  r2 = r2.removeprefix("1mi:")
                  live = self._live(p_now)
                  dash = None if rng_km is None else rng_km / 1.60934
                  # the measured first term, or None when it cannot be measured
                  if charging:
                    m1 = None
                    if live and dash is not None:
                      m1 = ed._OVER_RANGE if p_now <= ac else ed._range_text(dash * p_now / (p_now - ac))
                  else:
                    m1 = None
                    if live and p_now > 0 and e:
                      m = round(e / p_now * mph)
                      m1 = f"{m}m" if 1 <= m <= 499 else None
                  # the measured mile figure, or None
                  m2 = None
                  if mile is not None and mile_est is False:
                    ld, mac = mile
                    if charging:
                      if dash is not None:
                        m2 = ed._OVER_RANGE if ld <= mac else ed._range_text(dash * ld / (ld - mac))
                    elif ld > 0 and e:
                      m = round(e / ld * mph)
                      m2 = f"{m}m" if 1 <= m <= 499 else None
                  case = (ac, p_now, e, mile, mile_est, eff, rng_km, out)
                  if not r1.startswith(("?", "--")):
                    bare += 1
                    assert r1 == m1, case
                  if not r2.startswith(("?", "--")):
                    bare += 1
                    # before the first mile the term repeats a measured first term; after it, the mile's own
                    assert (r2 == m2) if mile is not None else (r2 == r1 == m1), case
    assert n == 3 * 9 * 3 * 7 * 3 * 2 * 2 and bare > 1000, (n, bare)


class TestTheSocLoad:
  """everdrivesoc2pnw (owner 2026-11-02): the moving load is grossKw from the SoC window; the speed
  estimate stands in, marked "?", until that window has filled."""

  MOV = TestTheMovingForm.MOV
  DASH_KM = 177.6 * 1.60934
  TODAY = {"moving": True, "vMs": 54 * MPH, "acKw": 10.75, "rangeKm": DASH_KM, "grossKw": 22.3, "mileEst": False}

  def test_the_2026_11_02_highway_case(self, widget, now):
    """Dash 177.6 mi, 22.3 kW load, 10.75 kW in: 177.6 x 22.3 / 11.55 = 342.9 -> 343, measured."""
    out = widget._build_text(st(now, **self.TODAY))
    assert out == "10.8kw,343m,1mi:343m", out

  def test_window_not_filled_is_the_speed_estimate_marked(self, widget, now):
    """320 Wh/km at 54 mph + 1.2 kW = 29.0 kW -> 177.6 x 29.0 / 18.26 = 282, with "?"."""
    out = widget._build_text(st(now, **{**self.TODAY, "grossKw": None}))
    assert out == "10.8kw,?282m,1mi:?282m", out

  @pytest.mark.parametrize("gross", [10.75, 5.8, -3.0])
  def test_a_measured_load_at_or_under_the_charge_is_a_bare_over_999(self, widget, now, gross):
    out = widget._build_text(st(now, **{**self.TODAY, "grossKw": gross}))
    assert out == "10.8kw,>999m,1mi:>999m", out

  def test_generator_off_a_negative_measured_load_is_regen_and_uses_the_estimate(self, widget, now):
    out = widget._build_text(st(now, **{**self.MOV, "grossKw": -15.0}))
    assert out == "?111m(68.79kwh),1mi:?111m", out

  def test_a_steady_load_gives_the_same_figure_on_both_terms(self, widget, now):
    """everdrivemile2pnw: R2 is the mean of R1 over the mile, so a steady load gives R2 == R1."""
    mile = {"mileLoadKw": 22.3, "mileAcKw": 10.75}
    assert widget._build_text(st(now, **self.TODAY, **mile)) == "10.8kw,343m,1mi:343m"
    out = widget._build_text(st(now, **{**self.TODAY, "mileEst": True}, **mile))
    assert out == "10.8kw,343m,1mi:?343m", out
    off = st(now, **self.MOV, mileLoadKw=20.0, mileAcKw=0.0)
    assert widget._build_text(off) == "184m(68.79kwh),1mi:184m"

  def test_r1_swinging_220_to_240_gives_r2_about_230(self, widget, now):
    """Owner 2026-11-02: if the first number moved between 220 and 240, the mile figure is about 230."""
    lo, hi = 2365.0 / 42.4, 2580.0 / 62.4                       # loads that give R1 = 220 and 240
    r1 = [widget._build_text(st(now, **{**self.TODAY, "grossKw": g})).split(",")[1] for g in (lo, hi)]
    assert r1 == ["220m", "240m"], r1
    out = widget._build_text(st(now, **self.TODAY, mileLoadKw=(lo + hi) / 2.0, mileAcKw=10.75))
    r2 = int(out.split("1mi:")[1].removesuffix("m"))
    assert 225 <= r2 <= 235, out

  def test_the_generator_turned_on_mid_mile(self, widget, now):
    """Half the mile without the generator: the mile mean AC is half, so R2 is between the
    no-generator dash range and R1. 177.6 x 22.3 / (22.3 - 5.375) = 234."""
    out = widget._build_text(st(now, **self.TODAY, mileLoadKw=22.3, mileAcKw=5.375))
    assert out == "10.8kw,343m,1mi:234m", out

  def test_pNowKw_from_an_older_producer_is_ignored(self, widget, now):
    """The motor-2 key is gone; a stale payload carrying it must not be read as a measured load."""
    out = widget._build_text(st(now, **{**self.TODAY, "grossKw": None, "pNowKw": 30.0}))
    assert out == "10.8kw,?282m,1mi:?282m", out


class TestGeneratorState:
  """everdrivegen2pnw (owner 2026-11-02): yellow kW while "on", orange-red "GEN 0kw!" while "idle", and a
  5 s banner on each change between off / idle / on."""

  MOV = TestTheMovingForm.MOV
  ON = {"genState": "on", "acKw": 10.8, "acV": 234.0}
  IDLE = {"genState": "idle", "acKw": 0.0, "acV": 234.0}
  OFF = {"genState": "off", "acKw": 0.0, "acV": 0.0}

  def test_idle_replaces_the_kw_term_moving_without_the_kwh(self, widget, now):
    out = widget._build_text(st(now, **{**self.MOV, **self.IDLE}))
    assert out == "GEN 0kw!,184m,1mi:184m", out
    out = widget._build_text(st(now, **{**self.MOV, **self.IDLE, "grossKw": None}))
    assert out == "GEN 0kw!,?111m,1mi:?111m", out

  def test_idle_replaces_the_kw_term_stopped(self, widget, now):
    assert widget._build_text(st(now, **self.IDLE, vMs=0.0)) == "GEN 0kw!,112m(68.79kwh)"
    # a trickle under 0.5 kW while idle is not a supply: no projection, no gain rate
    assert widget._build_text(st(now, **{**self.IDLE, "acKw": 0.3}, vMs=0.0)) == "GEN 0kw!,112m(68.79kwh)"

  def test_colours_of_the_first_term(self, widget, now):
    poll(widget, st(now, **{**self.MOV, **self.ON}))
    n, _w, color = widget._cached_head
    assert widget._cached_layout[0][:n] == "10.8kw" and color is ed._C.YELLOW
    poll(widget, st(now, **{**self.MOV, **self.IDLE}))
    n, _w, color = widget._cached_head
    assert widget._cached_layout[0][:n] == "GEN 0kw!" and color is ed._C.ORANGE_RED
    poll(widget, st(now, **{**self.MOV, **self.OFF}))
    assert widget._cached_head is None, "generator off: all white"

  def test_an_older_producer_without_genState_is_the_old_white_line(self, widget, now):
    poll(widget, st(now, **{**self.MOV, "acKw": 10.8}))
    assert widget._cached_head is None and widget._cached_banner is None
    assert widget._cached_layout[0].startswith("10.8kw,")

  def test_the_first_state_of_a_session_shows_no_banner(self, widget, now):
    poll(widget, st(now, **{**self.MOV, **self.ON}))
    assert widget._cached_banner is None

  def test_a_banner_shows_for_5_s_once_per_change(self, widget, now):
    poll(widget, st(now, **{**self.MOV, **self.OFF}))
    poll(widget, st(now, **{**self.MOV, **self.ON}))
    assert widget._cached_banner[0] == "Generator ON 10.8 kW" and widget._cached_banner[3] is ed._C.YELLOW
    two = ed._BOX_H + ed._LINE_H                         # moving + charging: the two-line box
    assert widget.stack_height == two + ed._STACK_GAP + ed._BOX_H + ed._STACK_GAP, "CES lifted over the banner"
    t0 = now[0]
    for dt in (1.0, 2.5, 4.9):
      now[0] = t0 + dt
      poll(widget, st(now, **{**self.MOV, **self.ON, "acKw": 3.2}))
      assert widget._cached_banner is not None and widget._cached_banner[0] == "Generator ON 3.2 kW"
    now[0] = t0 + 5.1
    poll(widget, st(now, **{**self.MOV, **self.ON}))
    assert widget._cached_banner is None, "gone after 5 s, and the same state does not restart it"
    assert widget.stack_height == two + ed._STACK_GAP

  @pytest.mark.parametrize("a,b,text,color", [
    ("on", "idle", "Generator: NO POWER", "ORANGE_RED"),
    ("idle", "off", "Generator OFF", "WHITE"),
    ("off", "idle", "Generator: NO POWER", "ORANGE_RED"),
    ("idle", "on", "Generator ON 10.8 kW", "YELLOW"),
    ("on", "off", "Generator OFF", "WHITE"),
  ])
  def test_every_change_has_its_banner(self, widget, now, a, b, text, color):
    states = {"on": self.ON, "idle": self.IDLE, "off": self.OFF}
    poll(widget, st(now, **{**self.MOV, **states[a]}))
    poll(widget, st(now, **{**self.MOV, **states[b]}))
    assert widget._cached_banner[0] == text and widget._cached_banner[3] is getattr(ed._C, color)

  def test_voltage_at_once_is_on_with_its_banner_at_the_first_frame(self, widget, now):
    """Owner 2026-11-02: the producer says "on" at the first frame with voltage (~0.3 kW then)."""
    poll(widget, st(now, **{**self.MOV, **self.OFF}))
    poll(widget, st(now, **{**self.MOV, **self.ON, "acKw": 0.3}))
    assert widget._cached_banner[0] == "Generator ON 0.3 kW" and widget._cached_banner[3] is ed._C.YELLOW
    n, _w, color = widget._cached_head
    assert widget._cached_layout[0][:n] == "0.3kw" and color is ed._C.YELLOW

  def test_on_at_a_measured_zero_still_shows_the_kw_term(self, widget, now):
    """genState "on" with 0.0 kW (voltage, no current yet) is the generator on, not "--"."""
    out = widget._build_text(st(now, **{**self.MOV, **self.ON, "acKw": 0.0}))
    assert out.startswith("0.0kw,"), out
    assert widget._build_text(st(now, **{**self.MOV, **self.OFF})).startswith("184m("), "off at 0 kW stays off"

  def test_a_stale_payload_feeds_no_banner(self, widget, now):
    """Gemini 2026-11-02: staleness is checked BEFORE the state is tracked."""
    poll(widget, st(now, **{**self.MOV, **self.OFF}))
    stale = {**st(now, **{**self.MOV, **self.ON}), "ts": now[0] - ed._STALE_S - 1.0}
    assert poll(widget, stale) is None and widget._cached_banner is None
    poll(widget, st(now, **{**self.MOV, **self.OFF}))
    assert widget._cached_banner is None, "no false 'Generator OFF' after a hidden gap"
    poll(widget, st(now, **{**self.MOV, **self.ON}))
    assert widget._cached_banner[0] == "Generator ON 10.8 kW", "positive control: a fresh change shows"

  def test_hiding_ends_a_running_banner(self, widget, now):
    poll(widget, st(now, **{**self.MOV, **self.OFF}))
    poll(widget, st(now, **{**self.MOV, **self.ON}))
    poll(widget, {**st(now, **{**self.MOV, **self.ON}), "ts": now[0] - ed._STALE_S - 1.0})
    poll(widget, st(now, **{**self.MOV, **self.ON}))
    assert widget._cached_banner is None

  def test_the_disable_toggle_resets_the_state(self, widget, now):
    poll(widget, st(now, **{**self.MOV, **self.OFF}))
    poll(widget, st(now, **{**self.MOV, **self.OFF}), disabled=True)
    poll(widget, st(now, **{**self.MOV, **self.ON}))
    assert widget._cached_banner is None, "the first state after the box was hidden is not a change"

  def test_acSeen_false_has_no_generator_state(self, widget, now):
    """Gemini 2026-11-02: no "GEN 0kw!", no colour and no banner without a real 0x2A7 reading."""
    poll(widget, st(now, **{**self.MOV, **self.OFF}))
    poll(widget, st(now, **{**self.MOV, **self.IDLE}, acSeen=False))
    assert not widget._cached_layout[0].startswith("GEN"), widget._cached_layout
    assert widget._cached_head is None and widget._cached_banner is None
    poll(widget, st(now, **{**self.MOV, **self.ON}, acSeen=False))
    assert widget._cached_head is None and widget._cached_banner is None
    assert widget._cached_layout[0].startswith("184m("), "not charging without acSeen"

  def test_idle_and_on_colours_are_clearly_apart(self):
    """Owner 2026-11-02: yellow for on, a clearly different orange-red for idle."""
    y, o = ed._C.YELLOW, ed._C.ORANGE_RED   # the real raylib Color is a cffi struct: read its fields, do not slice it
    assert (y.r, y.g, y.b) == (255, 220, 0) and (o.r, o.g, o.b) == (255, 110, 40)

  def test_inert_without_an_everdrive(self, widget, now):
    """Tesla / no module: no key, so no banner, no head, no measurement -- and the module appearing
    later is a first sighting, not a change."""
    for _ in range(3):
      assert poll(widget, None) is None
    assert widget._cached_banner is None and widget._cached_head is None and MEASURED == []
    assert widget.stack_height == 0.0 and LOG.calls == []
    poll(widget, st(now, **{**self.MOV, **self.ON}))
    assert widget._cached_banner is None
    poll(widget, None)                                   # module gone again
    poll(widget, st(now, **{**self.MOV, **self.OFF}))
    assert widget._cached_banner is None, "a state after the key was absent is not a change"

  def test_width_sweep_of_every_generator_form(self, widget, now):
    """Char guard (the real px are in the table at _GEN_IDLE_TERM): no idle or on form is wider than
    the stopped worst case, and the moving idle form never carries the (kwh)."""
    n = 0
    for gen in (self.ON, self.IDLE, self.OFF):
      for moving in (True, False):
        for p in (None, -5.0, 1.0, 20.0, 59.0):
          for mile in ({}, {"mileLoadKw": 59.0, "mileAcKw": 0.0}, {"mileLoadKw": 5.0, "mileAcKw": 27.7}):
            s = st(now, **{**self.MOV, **gen, "moving": moving, "grossKw": p, "energyKwh": 474.63,
                           "vMs": (62 if moving else 0) * MPH}, socPct=100.0, capKwh=474.63, **mile)
            out = widget._build_text(s)
            assert all(len(ln) <= 31 and all(32 <= ord(c) <= 126 for c in ln) for ln in out.split("\n")), out
            if gen is self.IDLE and moving:
              assert "kwh" not in out and out.startswith("GEN 0kw!,"), out
            n += 1
    assert n == 3 * 2 * 5 * 3
    for b in ("Generator ON 27.7 kW", "Generator: NO POWER", "Generator OFF"):
      assert len(b) <= 20


class TestTwoLinesWhileCharging:
  """everdrivetwoline2pnw (owner 2026-11-02): moving, genState "on" and current flowing -> two lines,
  terms separated by SPACES: "<acKw>kw <P>kw <kWh>kwh" / "<instant> 1mi:<SoC mile> d:<dash x current P>".
  Everything else is unchanged, with commas."""

  MOV = TestTheMovingForm.MOV
  # dash 111.97 mi, 62 mph, 59.35 kWh, 27 kW measured load, 10.8 kW in
  ON = {**TestTheMovingForm.MOV, "genState": "on", "acKw": 10.8, "grossKw": 27.0}

  def _lines(self, widget, now, **over):
    return widget._build_text(st(now, **{**self.ON, **over})).split("\n")

  def test_two_lines_in_order(self, widget, now):
    l1, l2 = self._lines(widget, now)
    assert l1 == "10.8kw 27kw 69kwh", l1
    inst = round(59.35 / (27.0 - 10.8) * 62.0)              # 227
    d = round(180.2 / 1.60934 * 27.0 / (27.0 - 10.8))        # dash x P / (P - A), current P
    assert l2 == f"{inst}m 1mi:{inst}m d:{d}m", l2

  def test_colours_yellow_kw_then_white(self, widget, now):
    poll(widget, st(now, **self.ON))
    n, _w, color = widget._cached_head
    lines = [ln for ln, _w in widget._cached_lines]
    assert len(lines) == 2 and lines[0][:n] == "10.8kw" and color is ed._C.YELLOW
    assert widget._cached_box_h == ed._BOX_H + ed._LINE_H
    assert widget.stack_height == ed._BOX_H + ed._LINE_H + ed._STACK_GAP

  def test_steady_load_1mi_equals_instant(self, widget, now):
    net = (27.0 - 10.8) / 62.0                               # producer mileNetKwh at a steady 62 mph
    _l1, l2 = self._lines(widget, now, mileNetKwh=net, mileLoadKw=27.0, mileAcKw=10.8)
    inst, mile, _d = l2.split(" ")
    assert mile == f"1mi:{inst}", l2

  def test_d_is_dash_times_the_current_load_not_the_mile_average(self, widget, now):
    """Owner 2026-11-03: "d:" = dash x P / (P - acKw) with the CURRENT P; the mile means play no part.
    It is the first number of the one-line charging form for the same input."""
    dash = 180.2 / 1.60934
    want = f"d:{round(dash * 27.0 / (27.0 - 10.8))}m"
    for mile in ({}, {"mileLoadKw": 15.0, "mileAcKw": 10.8, "mileNetKwh": 0.2}):
      _l1, l2 = self._lines(widget, now, **mile)
      assert l2.split(" ")[2] == want, (mile, l2)
    old = widget._build_text(st(now, **{**self.ON, "genState": None}))    # the one-line charging form
    assert want == "d:" + old.split(",")[1], (old, want)
    _l1, l2 = self._lines(widget, now, grossKw=30.0)
    assert l2.split(" ")[2] == f"d:{round(dash * 30.0 / (30.0 - 10.8))}m", "it follows the current P"

  def test_d_with_the_estimate_carries_the_mark(self, widget, now):
    p_est = 320.0 / 1000.0 * (62.0 / 2.23694 * 3.6) + 1.2
    _l1, l2 = self._lines(widget, now, grossKw=None)
    assert l2.split(" ")[2] == f"d:?{round(180.2 / 1.60934 * p_est / (p_est - 10.8))}m", l2

  def test_the_soc_mile_is_energy_over_net_per_mile(self, widget, now):
    _l1, l2 = self._lines(widget, now, mileNetKwh=0.25, mileLoadKw=27.0, mileAcKw=10.8)
    assert l2.split(" ")[1] == f"1mi:{round(59.35 / 0.25)}m", l2

  def test_an_estimated_load_marks_the_load_and_both_soc_ranges(self, widget, now):
    l1, l2 = self._lines(widget, now, grossKw=None, mileNetKwh=0.2, mileEst=True)
    p_est = 320.0 / 1000.0 * (62.0 / 2.23694 * 3.6) + 1.2
    assert l1 == f"10.8kw ?{round(p_est)}kw 69kwh", l1
    inst, mile, d1 = l2.split(" ")
    assert inst == f"?{round(59.35 / (p_est - 10.8) * 62.0)}m" and mile == f"1mi:?{round(59.35 / 0.2)}m", l2
    assert d1.startswith("d:?"), l2

  def test_before_the_first_mile_1mi_repeats_the_instant_with_its_mark(self, widget, now):
    _l1, l2 = self._lines(widget, now, grossKw=None, mileEst=None)
    inst, mile, _d = l2.split(" ")
    assert inst.startswith("?") and mile == f"1mi:{inst}", l2

  @pytest.mark.parametrize("gross", [27.0, None])
  def test_over_999_is_always_plain(self, widget, now, gross):
    """Owner: "if any of them reaches >999 just use that number": no "?" on ">999m", measured or not."""
    _l1, l2 = self._lines(widget, now, acKw=40.0, grossKw=gross if gross is None else 30.0,
                          mileNetKwh=-0.1, mileLoadKw=30.0, mileAcKw=40.0, mileEst=True)
    assert l2 == ">999m 1mi:>999m d:>999m", l2
    _l1, l2 = self._lines(widget, now, grossKw=10.81, mileNetKwh=1e-5, mileLoadKw=10.81, mileAcKw=10.8, mileEst=True)
    assert l2 == ">999m 1mi:>999m d:>999m", l2              # over 999 by size, not by sign

  def test_no_energy_drops_the_kwh_and_the_soc_ranges_show_dashes(self, widget, now):
    l1, l2 = self._lines(widget, now, socPct=None, energyKwh=None, mileNetKwh=0.2)
    assert l1 == "10.8kw 27kw" and l2.startswith("--m 1mi:--m d:"), (l1, l2)

  @pytest.mark.parametrize("field", ["grossKw", "energyKwh", "mileNetKwh", "acKw", "vMs", "socPct"])
  def test_non_finite_inputs_never_crash_or_print_inf(self, widget, now, field):
    for bad in (float("inf"), float("-inf"), float("nan"), "bad", None):
      out = widget._build_text(st(now, **{**self.ON, "mileNetKwh": 0.2, field: bad}))
      assert out is not None and "inf" not in out and "nan" not in out, out

  def test_single_line_everywhere_else(self, widget, now):
    """Regression: generator off, idle, on at 0.0 kW (start moment), stopped and parked are one line,
    exactly as before, with commas."""
    assert widget._build_text(st(now, **{**self.ON, "acKw": 0.0})) == "0.0kw,112m,1mi:112m"
    assert widget._build_text(st(now, **{**self.ON, "genState": "off", "acKw": 0.0})) == "136m(68.79kwh),1mi:136m"
    assert widget._build_text(st(now, **{**self.ON, "genState": "idle", "acKw": 0.0})) == "GEN 0kw!,136m,1mi:136m"
    assert widget._build_text(st(now, **{**self.ON, "moving": False, "vMs": 0.0})) == "10.8kw,112m(68.79kwh),+21.0m/h"
    assert widget._build_text(st(now, **{**self.ON, "acSeen": False})) == "136m(68.79kwh),1mi:136m"

  def test_both_lines_stay_inside_the_width_bound(self, widget, now):
    """Char guard; the real px are in the table at _GEN_IDLE_TERM (worst line 2: 879 px box)."""
    for ac in (0.06, 10.8, 27.7):
      for p in (None, -250.0, 5.0, 30.0, 278.0):
        for net in (None, -1.0, 1e-6, 0.2):
          out = widget._build_text(st(now, **{**self.ON, "acKw": ac, "grossKw": p, "energyKwh": 474.63,
                                              "mileNetKwh": net, "mileLoadKw": 30.0, "mileAcKw": ac}))
          lines = out.split("\n")
          assert len(lines) == 2 and all(len(ln) <= 28 and "," not in ln for ln in lines), out
