"""stophold2pnw: the planner's stop release is debounced 0.1 s (sunnypilot b12d75706a). A stop is never delayed."""
import openpilot.selfdrive.controls.lib.longitudinal_planner as lp_module
from openpilot.selfdrive.controls.lib.stop_hold import RELEASE_DEBOUNCE_FRAMES, StopHold
from openpilot.selfdrive.controls.lib.tests import stopgo_sim


def test_short_release_held():
  hold = StopHold()
  for frames in range(1, RELEASE_DEBOUNCE_FRAMES):
    assert hold.update(True)
    assert all(hold.update(False) for _ in range(frames))


def test_release_after_debounce():
  hold = StopHold()
  hold.update(True)
  out = [hold.update(False) for _ in range(RELEASE_DEBOUNCE_FRAMES + 2)]
  assert all(out[:RELEASE_DEBOUNCE_FRAMES - 1]) and not any(out[RELEASE_DEBOUNCE_FRAMES - 1:])


def test_stop_passes_at_once_and_no_stop_is_not_raised():
  hold = StopHold()
  assert not any(hold.update(False) for _ in range(3))
  assert hold.update(True)


def test_planner_output_is_debounced(monkeypatch):
  # the REAL planner: script the combined stop decision as stop, one-frame drop, stop, then a real release
  script = iter([True, False, True] + [False] * 10)
  real = lp_module.combine_stop_plan

  def scripted(*args):
    a, _, e2e_binds = real(*args)
    return a, next(script), e2e_binds
  monkeypatch.setattr(lp_module, "combine_stop_plan", scripted)
  rows, _ = stopgo_sim.run({'lead': lambda t, x: {'x': 50.0, 'v': 0.0, 'present': False},
                            'e2e_acc': lambda t, v, d: 0.0}, handoff_on=False, T=0.6)
  out = [row[5] for row in rows]  # plan_stop, one row per 20 Hz planner frame
  # frames: stop, drop, stop, then release. The one-frame drop is held; the release is held one frame and goes on the
  # RELEASE_DEBOUNCE_FRAMES-th (2nd) frame without a stop
  assert out[:4] == [True, True, True, True]
  assert not any(out[4:])
