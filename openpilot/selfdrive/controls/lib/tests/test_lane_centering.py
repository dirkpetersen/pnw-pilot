"""
Tests for the Lane Centering correction rate-of-change cap (`correction_roc`).

Scope is deliberately narrow: these cover the per-tick growth limiter added in lcroc2pnw and the
safety-envelope guarantees around it. They do NOT attempt to re-test the whole StarPilot port.

The model messages are hand-built stubs, not real cereal messages -- LaneCenteringController only
ever reads attributes off `model_v2`, so a small duck-typed object exercises the exact same code
path without needing a msgq/cereal fixture.
"""

import json
import numpy as np
import pytest

from openpilot.cereal import messaging
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib import lane_centering as lc
from openpilot.selfdrive.controls.lib.lane_centering import DEFAULT_TUNING, LaneCenteringController


class _Line:
  def __init__(self, y: float, n: int = 40):
    self.x = np.arange(n, dtype=float)   # 0 .. n-1 m, strictly increasing
    self.y = np.full(n, y, dtype=float)


class _Position:
  def __init__(self, y: float, y_std: float, n: int = 40):
    self.x = np.arange(n, dtype=float)
    self.y = np.full(n, y, dtype=float)
    self.yStd = np.full(n, y_std, dtype=float)


class _Meta:
  laneChangeState = 0  # log.LaneChangeState.off


class _Model:
  """A modelV2 stub with confident, plausible lane lines placed symmetrically about `lane_center`."""

  def __init__(self, lane_center: float = 0.0, model_y: float = 0.0, width: float = 3.6,
               prob: float = 0.99, std: float = 0.05, path_std: float = 1.0):
    self.laneLines = [_Line(lane_center - width), _Line(lane_center - width / 2.0),
                      _Line(lane_center + width / 2.0), _Line(lane_center + width)]
    self.laneLineProbs = [prob] * 4
    self.laneLineStds = [std] * 4
    # path_std defaults ABOVE e2e_max_path_std (0.35) so the E2E veto stays out of these tests.
    self.position = _Position(model_y, path_std)
    self.meta = _Meta()


V_EGO = 20.0            # m/s -- above min_v_ego, inside the lookahead band
FULL = DEFAULT_TUNING["max_raw_correction"] * DEFAULT_TUNING["max_gain"]   # 0.0012 1/m
STEP = DEFAULT_TUNING["correction_roc"] * DT_CTRL                          # 9.0e-6 1/m per tick


def _ctl(tmp_path, monkeypatch, tuning: dict | None = None) -> LaneCenteringController:
  """Controller pointed at a temp tuning file, so tests never touch the real /data/pnw one."""
  path = tmp_path / "lanecenter_tuning.json"
  if tuning is not None:
    path.write_text(json.dumps(tuning))
  monkeypatch.setattr(lc, "TUNING_PATH", str(path))
  return LaneCenteringController()


def _run(ctl, model, n: int, v_ego: float = V_EGO) -> float:
  out = 0.0
  for _ in range(n):
    out = ctl.update(0.0, model, v_ego, True, True, True, False)
  return out


# --- the limiter itself -----------------------------------------------------------------------

def test_growth_is_capped_at_one_roc_step_per_tick(tmp_path, monkeypatch):
  """A cold start into a full-scale target must move by at most one ROC step per tick."""
  ctl = _ctl(tmp_path, monkeypatch)
  # lane center 2 m to the right of the model path -> error far past the deadband -> target pinned
  # at +FULL by max_raw_correction. Unfiltered, the first tick would be alpha*FULL = 2.96e-5.
  model = _Model(lane_center=2.0, model_y=0.0)
  prev = 0.0
  for _ in range(200):
    ctl.update(0.0, model, V_EGO, True, True, True, False)
    assert ctl._correction - prev <= STEP + 1e-15, "correction grew faster than correction_roc"
    prev = ctl._correction
  assert prev > 0.0


def test_confidence_flip_at_curve_exit_does_not_snap(tmp_path, monkeypatch):
  """The driver-reported case: correction released through a curve, lane lines re-acquired at the
  exit with a full-scale error. The re-application must be paced, not front-loaded."""
  ctl = _ctl(tmp_path, monkeypatch)
  good = _Model(lane_center=2.0, model_y=0.0)
  # Low-confidence tick(s): probs below min_lane_prob -> the "lowconf" release path.
  bad = _Model(lane_center=2.0, model_y=0.0, prob=0.1)

  _run(ctl, bad, 50)
  assert ctl._correction == pytest.approx(0.0, abs=1e-9)

  before = ctl._correction
  ctl.update(0.0, good, V_EGO, True, True, True, False)
  assert ctl._correction - before <= STEP + 1e-15


def test_limiter_paces_but_still_converges(tmp_path, monkeypatch):
  """The cap must delay the correction, never prevent it from reaching its target."""
  ctl = _ctl(tmp_path, monkeypatch)
  model = _Model(lane_center=2.0, model_y=0.0)
  _run(ctl, model, 1000)
  assert ctl._correction == pytest.approx(FULL, rel=1e-3)


def test_steady_state_is_bit_identical_to_the_unlimited_filter(tmp_path, monkeypatch):
  """Once converged (a straight, or a steady curve), the limiter must be doing NOTHING. Proven by
  running a second controller whose limiter is stubbed out and asserting the two agree bit for bit
  every tick -- not by re-deriving the expected value, and not by the weaker "the step was small"
  claim (a frozen correction would satisfy that too)."""
  ctl = _ctl(tmp_path, monkeypatch)
  ref = _ctl(tmp_path, monkeypatch)
  # `ref` is the pre-change controller: same code, limiter neutered by an unreachable ROC.
  ref._roc_limited_ticks = 0
  monkeypatch.setattr(ref, "_refresh_tuning", lambda: None)
  ref._tuning = dict(DEFAULT_TUNING, correction_roc=1e9)

  # A small center error, well inside the linear range (raw << max_raw_correction), so the target
  # genuinely tracks the geometry instead of sitting pinned at the clamp.
  model = _Model(lane_center=0.20, model_y=0.0)
  _run(ctl, model, 2000)
  _run(ref, model, 2000)
  settled = ctl._correction
  assert 0.0 < settled < FULL, f"fixture is not in the linear range: {settled}"

  clips_after_warmup = ctl._roc_limited_ticks
  # Small, continuous target motion -- the regime the limiter must stay out of.
  moved = False
  for lane_center in (0.20, 0.21, 0.22, 0.21, 0.20):
    m = _Model(lane_center=lane_center, model_y=0.0)
    for _ in range(20):
      prev = ctl._correction
      out = ctl.update(0.0, m, V_EGO, True, True, True, False)
      ref_out = ref.update(0.0, m, V_EGO, True, True, True, False)
      assert out == pytest.approx(ref_out, abs=1e-12), \
        "limiter altered the output during steady-state tracking"
      if ctl._correction != prev:
        moved = True
  assert moved, "the correction never moved -- this test would pass against a frozen controller"
  assert ctl._roc_limited_ticks == clips_after_warmup, "the cap clipped a steady-state tick"


def test_sign_flip_is_bounded_through_zero(tmp_path, monkeypatch):
  """The single biggest per-tick jump this limiter exists to bound: a converged correction whose
  target flips to the opposite full-scale value. A magnitude-only growth test would classify the
  zero-crossing tick as a "shrink" and let it through at ~6.6x the cap."""
  ctl = _ctl(tmp_path, monkeypatch)
  _run(ctl, _Model(lane_center=2.0, model_y=0.0), 2000)
  assert ctl._correction == pytest.approx(FULL, rel=1e-3)

  flipped = _Model(lane_center=-2.0, model_y=0.0)
  crossed = False
  for _ in range(600):
    prev = ctl._correction
    ctl.update(0.0, flipped, V_EGO, True, True, True, False)
    if prev > 0.0 >= ctl._correction or prev < 0.0 <= ctl._correction:
      crossed = True
      assert abs(ctl._correction - prev) <= STEP + 1e-15, \
        "the zero-crossing tick moved faster than one ROC step"
    if abs(ctl._correction) > abs(prev):
      assert abs(ctl._correction) - abs(prev) <= STEP + 1e-15, "growth exceeded one ROC step"
  assert crossed, "the correction never crossed zero -- fixture did not exercise the flip"
  assert ctl._correction == pytest.approx(-FULL, rel=1e-3), "the flip never completed"


def test_limiter_never_reverses_a_de_authorizing_step(tmp_path, monkeypatch):
  """Belt and braces on the growth-only rule: across a long shrink the limited controller must
  never hold MORE authority than the unlimited one would at the same tick."""
  ctl = _ctl(tmp_path, monkeypatch)
  ref = _ctl(tmp_path, monkeypatch)
  monkeypatch.setattr(ref, "_refresh_tuning", lambda: None)
  ref._tuning = dict(DEFAULT_TUNING, correction_roc=1e9)

  strong = _Model(lane_center=2.0, model_y=0.0)
  _run(ctl, strong, 2000)
  _run(ref, strong, 2000)
  centered = _Model(lane_center=0.0, model_y=0.0)   # target back inside the deadband -> 0
  for _ in range(400):
    ctl.update(0.0, centered, V_EGO, True, True, True, False)
    ref.update(0.0, centered, V_EGO, True, True, True, False)
    assert abs(ctl._correction) <= abs(ref._correction) + 1e-15, \
      "the limiter held more authority than the unlimited filter would have"


def test_shrinking_correction_is_not_slowed(tmp_path, monkeypatch):
  """Growth-only: reducing authority must never be paced. With the target back at zero the
  correction must decay at the exponential filter's own rate, faster than one ROC step per tick."""
  ctl = _ctl(tmp_path, monkeypatch)
  _run(ctl, _Model(lane_center=2.0, model_y=0.0), 2000)
  assert ctl._correction == pytest.approx(FULL, rel=1e-3)

  # Perfectly centered lane -> error inside the deadband -> valid tick with target 0.
  centered = _Model(lane_center=0.0, model_y=0.0)
  prev = ctl._correction
  ctl.update(0.0, centered, V_EGO, True, True, True, False)
  drop = prev - ctl._correction
  assert drop > STEP, "the limiter slowed a de-authorizing step"
  expected_alpha = 1.0 - np.exp(-DT_CTRL / DEFAULT_TUNING["smooth_tau"])
  assert drop == pytest.approx(expected_alpha * prev, rel=1e-6)


def test_release_paths_stay_instantaneous_relative_to_the_cap(tmp_path, monkeypatch):
  """Signal / low-confidence releases and reset() bypass the growth cap entirely."""
  ctl = _ctl(tmp_path, monkeypatch)
  model = _Model(lane_center=2.0, model_y=0.0)
  _run(ctl, model, 2000)
  held = ctl._correction

  # turn signal -> smooth release at signal_release_tau, unimpeded by the growth cap
  ctl.update(0.0, model, V_EGO, True, True, True, True)
  assert held - ctl._correction > STEP

  _run(ctl, model, 2000)
  ctl.reset()
  assert ctl._correction == 0.0


# --- safety-envelope guarantees ---------------------------------------------------------------

def test_json_cannot_disable_the_limiter(tmp_path, monkeypatch):
  """A JSON edit far outside the envelope (or a NaN) must clamp back into _CLAMPS, and even the
  envelope ceiling must still bind on a full-scale flip."""
  lo, hi = lc._CLAMPS["correction_roc"]
  for attempt in (1e9, 0.0, -5.0, "nonsense", None, float("nan")):
    ctl = _ctl(tmp_path, monkeypatch, {"correction_roc": attempt})
    ctl.update(0.0, _Model(), V_EGO, True, True, True, False)
    assert lo <= ctl._tuning["correction_roc"] <= hi

  # At the ceiling, one tick of a cold start must still be capped below the unlimited filter step.
  ctl = _ctl(tmp_path, monkeypatch, {"correction_roc": hi})
  ctl.update(0.0, _Model(lane_center=2.0, model_y=0.0), V_EGO, True, True, True, False)
  alpha = 1.0 - np.exp(-DT_CTRL / DEFAULT_TUNING["smooth_tau"])
  assert ctl._correction <= hi * DT_CTRL + 1e-15
  assert ctl._correction < alpha * FULL, "at the envelope ceiling the limiter no longer binds"


def test_correction_never_exceeds_the_existing_hard_ceiling(tmp_path, monkeypatch):
  """The pre-existing authority bound is untouched: the limiter only ever paces toward it."""
  ctl = _ctl(tmp_path, monkeypatch)
  model = _Model(lane_center=3.0, model_y=0.0)  # error way past anything reachable
  _run(ctl, model, 5000)
  assert abs(ctl._correction) <= FULL + 1e-12


def test_default_roc_matches_its_documented_derivation(tmp_path, monkeypatch):
  """Pins the derivation in lane_centering.py's use-site comment, so a future edit to the default
  can't quietly drift away from the arithmetic that justifies it."""
  roc = DEFAULT_TUNING["correction_roc"]
  lo, hi = lc._CLAMPS["correction_roc"]
  assert roc == 0.0009
  assert lo <= roc <= hi
  # Same fractional pacing as BluePilot af4bc410c9: ~2.7 s to traverse the full correction span.
  assert (2.0 * FULL) / roc == pytest.approx(2.7, abs=0.15)
  # And it must actually bind: one tick of it is well under the exponential filter's own largest
  # single-tick step when re-applying a full-scale correction from zero.
  alpha = 1.0 - np.exp(-DT_CTRL / DEFAULT_TUNING["smooth_tau"])
  assert roc * DT_CTRL < 0.5 * alpha * FULL


def test_limit_counter_is_telemetry_only_and_counts_real_clips(tmp_path, monkeypatch):
  """`limN` must count exactly the ticks the cap clipped, be exposed on status, and never be read
  back by control logic (it is not reset by reset(), which control state always is)."""
  ctl = _ctl(tmp_path, monkeypatch)
  assert ctl.status["limN"] == 0

  ctl.update(0.0, _Model(lane_center=2.0, model_y=0.0), V_EGO, True, True, True, False)
  assert ctl._roc_limited_ticks == 1
  assert ctl.status["limN"] == 1

  # A gated-out tick must not count.
  ctl.update(0.0, _Model(), 0.0, True, True, True, False)   # below min_v_ego
  assert ctl._roc_limited_ticks == 1

  # reset() zeroes control state but must NOT zero the odometer.
  before = ctl._roc_limited_ticks
  ctl.reset()
  assert ctl._correction == 0.0
  assert ctl._roc_limited_ticks == before


# --- lcramp2pnw: speed-scheduled authority -----------------------------------------------------
# BluePilot ramps lane centering 0 -> full between 9 and 15 m/s; we had a hard on/off at min_v_ego
# (5.0) with FULL authority immediately above it. The driver report is "after a slow tight curve the
# Tesla is definitely over steering", and 5-15 m/s is exactly the band where they de-authorize and we
# did not. The ramp can only ever REDUCE authority: it is 1.0 at and above authority_ramp_full.

RS = DEFAULT_TUNING["authority_ramp_start"]   # 9.0 m/s
RF = DEFAULT_TUNING["authority_ramp_full"]    # 15.0 m/s


def test_highway_authority_is_completely_unchanged(tmp_path, monkeypatch):
  """The whole ramp must be inert above authority_ramp_full -- this change is not allowed to alter
  behavior at the speeds the car spends most of its time at."""
  for v in (RF, RF + 0.01, 20.0, 35.0):
    ctl = _ctl(tmp_path, monkeypatch)
    assert ctl._speed_authority(v, DEFAULT_TUNING) == 1.0, f"authority scaled at {v} m/s"


def test_below_the_ramp_start_the_correction_is_fully_suppressed(tmp_path, monkeypatch):
  """Between min_v_ego (5.0) and authority_ramp_start (9.0) we used to apply FULL authority."""
  ctl = _ctl(tmp_path, monkeypatch)
  model = _Model(lane_center=0.5)
  out = _run(ctl, model, 400, v_ego=RS - 0.5)
  assert out == pytest.approx(0.0, abs=1e-12), "correction applied below the ramp start"
  assert ctl._speed_authority(RS - 0.5, DEFAULT_TUNING) == 0.0


def test_the_ramp_is_linear_and_monotonic_across_the_band(tmp_path, monkeypatch):
  ctl = _ctl(tmp_path, monkeypatch)
  mid = ctl._speed_authority((RS + RF) / 2.0, DEFAULT_TUNING)
  assert mid == pytest.approx(0.5, abs=1e-9), "midpoint of the ramp is not half authority"
  prev = -1.0
  for v in np.linspace(RS - 1.0, RF + 1.0, 40):
    a = ctl._speed_authority(v, DEFAULT_TUNING)
    assert 0.0 <= a <= 1.0
    assert a >= prev - 1e-12, "authority is not monotonic in speed"
    prev = a


def test_slow_curve_authority_is_strictly_less_than_it_used_to_be(tmp_path, monkeypatch):
  """THE point of the change: at 11 m/s (~25 mph, a slow tight curve) the applied correction must be
  materially smaller than the un-ramped behavior, which is what `max_gain` alone would give."""
  v = 11.0
  ctl = _ctl(tmp_path, monkeypatch)
  ramped = _run(ctl, _Model(lane_center=0.5), 1200, v_ego=v)
  flat = _ctl(tmp_path, monkeypatch, {**DEFAULT_TUNING, "authority_ramp_start": 2.0,
                                      "authority_ramp_full": 2.5})   # ramp effectively disabled
  unramped = _run(flat, _Model(lane_center=0.5), 1200, v_ego=v)
  assert abs(ramped) < abs(unramped), "the ramp did not reduce authority in the slow band"
  assert abs(ramped) == pytest.approx(abs(unramped) / 3.0, rel=0.05), "expected 1/3 authority at 11 m/s"


def test_json_cannot_invert_or_collapse_the_ramp(tmp_path, monkeypatch):
  """An inverted or zero-width band would divide by zero, or read as 'full authority everywhere' --
  the UN-safe direction. The sanitizer must fall back to BOTH defaults, not to either supplied end."""
  for bad in ({"authority_ramp_start": 20.0, "authority_ramp_full": 10.0},
              {"authority_ramp_start": 12.0, "authority_ramp_full": 12.0}):
    ctl = _ctl(tmp_path, monkeypatch, {**DEFAULT_TUNING, **bad})
    ctl.update(0.0, _Model(), V_EGO, True, True, True, False)
    assert ctl._tuning["authority_ramp_start"] == RS
    assert ctl._tuning["authority_ramp_full"] == RF


def test_min_v_ego_still_gates_first(tmp_path, monkeypatch):
  """The ramp shapes the region ABOVE min_v_ego; it must not resurrect the correction below it."""
  ctl = _ctl(tmp_path, monkeypatch, {**DEFAULT_TUNING, "authority_ramp_start": 2.0,
                                     "authority_ramp_full": 3.0})
  out = _run(ctl, _Model(lane_center=0.5), 200, v_ego=DEFAULT_TUNING["min_v_ego"] - 0.5)
  assert out == pytest.approx(0.0, abs=1e-12)
  assert ctl.status["gate"] == "slow"


def test_speed_authority_is_published_for_telemetry(tmp_path, monkeypatch):
  ctl = _ctl(tmp_path, monkeypatch)
  ctl.update(0.0, _Model(lane_center=0.3), 12.0, True, True, True, False)
  assert ctl.status["spdA"] == pytest.approx(0.5, abs=1e-3), "spdA does not reflect the ramp"


def test_a_telemetry_failure_is_logged_once_and_does_not_change_the_correction(tmp_path, monkeypatch):
  good = _run(_ctl(tmp_path, monkeypatch), _Model(lane_center=0.3), 50, v_ego=25.)
  logged = []
  monkeypatch.setattr(lc.cloudlog, "exception", lambda m, *a: logged.append(m))
  monkeypatch.setattr(lc, "_tele_float", lambda x: 1 / 0)
  assert _run(_ctl(tmp_path, monkeypatch), _Model(lane_center=0.3), 50, v_ego=25.) == good != 0.
  assert len(logged) == 1


# --- lanebig2pnw: values of one car, a deleted file, and the big model -------------------------

LIGHTNING = {"e2e_authority": 0.5, "min_lane_width": 2.3, "max_raw_correction": 0.0025, "authority_ramp_start": 16.0, "authority_ramp_full": 20.0}


def _bend(offset, course=0.0, curvature=0.0, width=2.9, path_y=0.0):
  """The truck `offset` m right of the centre, at `course` rad to the right, in a bend (+ = right). The small model's path has its own idea."""
  m = _Model(width=width, path_std=0.05)
  for i, side in ((1, -0.5), (2, 0.5)):
    x = m.laneLines[i].x
    m.laneLines[i].y = side * width - offset - course * x + curvature * x ** 2 / 2
  m.position.y = np.full(40, path_y)
  return m


def test_only_the_lightning_has_its_own_values():
  from opendbc.car import structs
  from openpilot.selfdrive.controls.lib.pnw_vehicle import PnwVehicle
  assert PnwVehicle(structs.CarParams(brand="ford", carFingerprint="FORD_F_150_LIGHTNING_MK1")).lane_centering_tuning == LIGHTNING
  for other in (structs.CarParams(brand="tesla", carFingerprint="TESLA_MODEL_S_HW3"), structs.CarParams(brand="ford", carFingerprint="FORD_F_150_MK14"), None):
    assert PnwVehicle(other).lane_centering_tuning == {}
  assert LaneCenteringController({})._tuning == LaneCenteringController()._tuning == DEFAULT_TUNING
  assert LaneCenteringController(LIGHTNING)._tuning == DEFAULT_TUNING | LIGHTNING, "inside the envelope"


def test_the_file_wins_and_a_deleted_file_goes_back_live(tmp_path, monkeypatch):
  now = [100.0]
  monkeypatch.setattr(lc.time, "monotonic", lambda: now[0])
  ctl = _ctl(tmp_path, monkeypatch, {"e2e_authority": 0.0, "max_gain": 0.2})
  ctl._defaults = ctl._tuning = DEFAULT_TUNING | LIGHTNING
  ctl._refresh_tuning()
  assert ctl._tuning == DEFAULT_TUNING | LIGHTNING | {"e2e_authority": 0.0, "max_gain": 0.2}
  (tmp_path / "lanecenter_tuning.json").unlink()
  logs = []
  monkeypatch.setattr(lc.cloudlog, "warning", lambda text, *a, **k: logs.append(text))
  for _ in range(3):
    now[0] += 1.1
    ctl._refresh_tuning()
  assert ctl._tuning == DEFAULT_TUNING | LIGHTNING and len(logs) == 1


def test_only_a_missing_file_is_a_deleted_file(tmp_path, monkeypatch):
  now, errors = [100.0], []
  monkeypatch.setattr(lc.time, "monotonic", lambda: now[0])
  monkeypatch.setattr(lc.cloudlog, "error", lambda text, *a, **k: errors.append(text))
  path, real = tmp_path / "lanecenter_tuning.json", lc.os.path.getmtime
  ctl = _ctl(tmp_path, monkeypatch, {"max_gain": 0.2})

  def refresh(times=2):
    for _ in range(times):
      now[0] += 1.1
      ctl._refresh_tuning()
    return ctl._tuning["max_gain"]

  def broken(_):
    raise PermissionError(13, "no")

  assert refresh() == 0.2 and errors == []
  for n in (1, 2):   # the second fault is logged too: the file was good in between
    monkeypatch.setattr(lc.os.path, "getmtime", broken)
    assert refresh() == 0.2 and len(errors) == n
    monkeypatch.setattr(lc.os.path, "getmtime", real)
    assert refresh() == 0.2
  errors.clear()
  for n in (1, 2):   # the same fault in a new file
    path.write_text("")
    lc.os.utime(path, (n, n))
    refresh()
    assert len(errors) == n
    path.unlink()
    assert refresh() == DEFAULT_TUNING["max_gain"]


@pytest.mark.parametrize("fingerprint, brand, mine", [("FORD_F_150_LIGHTNING_MK1", "ford", "lanecenter_tuning.lightning.json"),
                                                      ("TESLA_MODEL_S_HW3", "tesla", "lanecenter_tuning.json")])
def test_each_car_reads_only_its_own_file(tmp_path, monkeypatch, fingerprint, brand, mine):
  from opendbc.car import structs
  from openpilot.selfdrive.controls.lib.pnw_vehicle import PnwVehicle
  veh = PnwVehicle(structs.CarParams(brand=brand, carFingerprint=fingerprint))
  now = [100.0]
  monkeypatch.setattr(lc.time, "monotonic", lambda: now[0])
  ctl = LaneCenteringController(veh.lane_centering_tuning, veh.lane_centering_file)
  assert ctl._path == "/data/pnw/" + mine
  ctl._path = str(tmp_path / mine)
  for name in ("lanecenter_tuning.json", "lanecenter_tuning.lightning.json"):
    (tmp_path / name).write_text(json.dumps({"max_gain": 0.2 if name == mine else 0.1}))
  ctl._refresh_tuning()
  assert ctl._tuning["max_gain"] == 0.2
  (tmp_path / mine).unlink()
  now[0] += 1.1
  ctl._refresh_tuning()
  assert ctl._tuning == ctl._defaults, "the file of the other car is still there"


@pytest.mark.parametrize("k, err", [
  (dict(offset=0.4), -0.32), (dict(offset=-0.4), 0.32), (dict(offset=0.4, curvature=0.0018), -0.32), (dict(offset=-0.4, curvature=-0.0018), 0.32),
  (dict(offset=0.4, course=-0.016), 0.0), (dict(offset=0.0, course=0.016), -0.24), (dict(offset=0.05, curvature=0.0018), 0.0)])
def test_with_the_big_model_the_error_is_place_and_course(tmp_path, monkeypatch, k, err):
  """20 m/s: 20 m ahead. m, + = the centre is right of where the truck goes, less 0.08 m deadband. The small model's path does not count."""
  ctl = _ctl(tmp_path, monkeypatch, {"e2e_authority": 0.0})
  for path_y in (0.0, 1.0, -1.0):
    ctl.update(0.001, _bend(path_y=path_y, **k), V_EGO, True, True, True, False, True)
    assert ctl.status["gate"] == "ok" and ctl.status["err"] == pytest.approx(err, abs=1e-6)


def test_the_small_model_alone_is_as_before(tmp_path, monkeypatch):
  ctl = _ctl(tmp_path, monkeypatch, {"e2e_authority": 0.0})
  a = ctl.update(0.001, _bend(0.4, path_y=-0.4), V_EGO, True, True, True, False)
  assert a == 0.001 and ctl.status["err"] == 0.0, "its path goes to the centre"
  ctl.update(0.001, _bend(0.4), V_EGO, True, True, True, False, False)
  assert ctl.status["err"] == pytest.approx(-0.32)


def test_lines_that_do_not_reach_the_truck_give_no_error(tmp_path, monkeypatch):
  m = _bend(0.4)
  for line in m.laneLines[1:3]:
    line.x, line.y = line.x[1:], line.y[1:]
  ctl = _ctl(tmp_path, monkeypatch)
  ctl.update(0.001, m, V_EGO, True, True, True, False)
  assert ctl.status["gate"] == "ok"
  ctl.update(0.001, m, V_EGO, True, True, True, False, True)
  assert ctl.status["gate"] == "lowconf"


def _drive(tuning, big, bend, wish, seconds=45.0, v=26.0, pull=6e-4, truck_lag=0.7, delay=0.25):
  """A model that cuts a bend (3 to 28 s) to `wish` m from the centre and pulls the truck there. Returns the times and the truck's place, + = right.
  truck_lag + delay = 0.95 s: a truck that answers slowly."""
  ctl = LaneCenteringController(tuning)
  y = course = k = 0.0
  queue, out, x = [0.0] * int(delay / DT_CTRL), [], np.arange(40.0)
  m = _bend(0.0)
  for i in range(int(seconds / DT_CTRL)):
    t = i * DT_CTRL
    part = float(np.clip((t - 3) / 2, 0, 1) * np.clip((28 - t) / 2, 0, 1))
    if i % 5 == 0:
      m = _bend(y, course)
      m.position.y = -0.4 * course * x - 0.17 * y * np.clip(x / v, 0, 1)   # as recorded: follows 0.4 of the course, comes back 17 % of the offset
    ahead = course + v * (k - bend * part) * 0.3
    want = bend * part - pull * (y + v * course * 0.3 - wish * part) - 0.048 * ahead
    queue.append(ctl.update(want, m, v, True, True, True, False, big))
    k += (queue.pop(0) - k) * DT_CTRL / truck_lag
    course += v * (k - bend * part) * DT_CTRL
    y += v * course * DT_CTRL
    out.append((t, y))
  return np.array(out).T


@pytest.mark.parametrize("bend, wish", [(0.00175, 0.78), (-0.0016, -0.5)])
def test_closed_loop_slow_truck(monkeypatch, tmp_path, bend, wish):
  """It must hold the truck nearer to the centre in the bend, and not swing more after it than before this change."""
  monkeypatch.setattr(lc, "TUNING_PATH", str(tmp_path / "none"))
  side = np.sign(bend)
  t, old = _drive({}, False, bend, wish)
  t, new = _drive(LIGHTNING, True, bend, wish)
  in_bend = (t > 15) & (t < 27)
  assert np.mean(side * new[in_bend]) < 0.9 * np.mean(side * old[in_bend])
  assert np.abs(new).max() < 0.9 * np.abs(old).max() and np.max(-side * new[t > 28]) < 0.15, "farthest from the centre, and past it after the bend"
  assert np.ptp(new[t > 40]) < 0.05, "it settles"


# --- cheapcore3pnw: the arrays are built once per model message -------------------------------

def _raw(ctl, model, v_ego):
  ctl.status = ctl._new_status()
  return ctl._raw_correction(model, v_ego, 0.0, 1.0, ctl._tuning), ctl.status


def test_every_message_gives_the_result_of_a_new_controller(tmp_path, monkeypatch):
  """Good and bad messages in a row, each at more than one speed. Each model is freed after its turn, so later ones get its id()."""
  ctl, rng, ids, results = _ctl(tmp_path, monkeypatch), np.random.default_rng(0), set(), set()
  for i in range(300):
    model = _Model(lane_center=rng.uniform(-1, 1), model_y=rng.uniform(-1, 1), path_std=rng.uniform(0, 0.6))
    if i % 7 == 1:
      model.laneLines[2].y[5] = np.nan
    if i % 7 == 3:
      model.position.yStd = model.position.yStd[:-1]
    if i % 7 == 5:
      del model.position.yStd
    if i % 11 == 1:
      del model.laneLines[1].y
    for v_ego in rng.uniform(5, 38, 3):
      got = _raw(ctl, model, v_ego)
      assert got == _raw(LaneCenteringController(), model, v_ego), i
      results.add(got[0])
    ids.add(id(model))
    del model
  assert len(ids) < 300, "no id was used again, so this test did not test that"
  assert len(results) > 300 and (False, 0.0) in results


def test_arrays_are_built_once_per_message(tmp_path, monkeypatch):
  ctl = _ctl(tmp_path, monkeypatch)
  a, b = _Model(lane_center=0.3, path_std=0.1), _Model(lane_center=0.3, path_std=0.1)   # equal content
  first = _raw(ctl, a, 20.0)
  path, std = ctl._path_arrays, ctl._std_array
  assert _raw(ctl, a, 25.0) != first, "the speed part runs in every cycle"
  assert ctl._path_arrays is path and ctl._std_array is std
  assert _raw(ctl, b, 20.0) == first
  assert ctl._path_arrays is not path and ctl._std_array is not None and ctl._path_model is b and ctl._std_model is b


def test_a_received_message_is_one_object_until_the_next(tmp_path, monkeypatch):
  """What the cache needs from SubMaster: the same object in every cycle without a new message, another one with it."""
  sm = messaging.SubMaster(["modelV2"])
  sm.update_msgs(0., [messaging.new_message("modelV2").as_reader()])
  model = sm["modelV2"]
  sm.update_msgs(0., [])
  assert sm["modelV2"] is model
  sm.update_msgs(0., [messaging.new_message("modelV2").as_reader()])
  assert sm["modelV2"] is not model
