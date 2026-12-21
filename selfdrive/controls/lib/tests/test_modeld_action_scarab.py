import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.selfdrive.modeld.modeld import check_finite, get_action_from_model


def _action(lat_accel, accel, v_ego):
  out = {'action': np.array([[lat_accel, accel, 0., 0.]], dtype=np.float32)}
  return get_action_from_model(out, log.ModelDataV2.Action(), 0.3, 0.4, v_ego)


@pytest.mark.parametrize("v_ego, expected", [(1.0, 1.0 / 2.5**2), (2.5, 1.0 / 2.5**2), (10.0, 1.0 / 10.0**2)])
def test_curvature_from_action_head_uses_2p5_floor(v_ego, expected):
  # scarab2pnw: openpilot 1.0 divides the model's lateral accel by max(2.5, v)^2
  assert _action(1.0, 0.0, v_ego).desiredCurvature == pytest.approx(expected)


def test_should_stop_from_action_head():
  assert _action(0.0, 0.0, 0.1).shouldStop
  assert not _action(0.0, 0.5, 0.1).shouldStop
  assert not _action(0.0, 0.0, 1.0).shouldStop


def test_non_finite_model_output_raises():
  check_finite(np.zeros(8, dtype=np.float32))
  for bad in (np.nan, np.inf):
    out = np.zeros(8, dtype=np.float32)
    out[3] = bad
    with pytest.raises(RuntimeError, match="not finite"):
      check_finite(out)


def test_run_checks_the_model_output():
  # scarab2pnw: run() must call check_finite; a bare ModelState (no pkl) with fake parts, NaN in the output.
  from types import SimpleNamespace
  from openpilot.selfdrive.modeld.modeld import ModelState
  m = ModelState.__new__(ModelState)
  m.vision_input_names = []
  m.npy = {k: np.zeros(2, dtype=np.float32) for k in ('desire', 'traffic_convention', 'action_t')}
  m.prev_desire = np.zeros(2, dtype=np.float32)
  m.copy_inputs = m.run_model = lambda **kw: None
  m.run_warp = lambda **kw: None
  m.warp_inputs, m.input_queues, m.outputs, m.state_pairs = {}, {}, {}, {}
  m.copy_outputs = lambda: SimpleNamespace(numpy=lambda: np.full((1, 8), np.nan, dtype=np.float32))
  m.parser = SimpleNamespace(parse_outputs=lambda d: pytest.fail("parsed a non-finite model output"))
  m.output_slices = {}
  inputs = {'desire_pulse': np.zeros(2, dtype=np.float32), 'traffic_convention': np.zeros(2), 'action_t': np.zeros(2)}
  with pytest.raises(RuntimeError, match="not finite"):
    m.run({}, {}, inputs)
