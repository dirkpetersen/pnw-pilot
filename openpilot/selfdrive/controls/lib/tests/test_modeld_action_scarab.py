from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.selfdrive.modeld.helpers import EPISODE_WINDOW, MAX_EPISODES, MAX_NONFINITE_FRAMES, MAX_TOTAL_NONFINITE, \
  MAX_UNSETTLED_FRAMES, SETTLE_FRAMES, NonFiniteGuard
from openpilot.selfdrive.modeld.modeld import ModelState, check_meta_slices, get_action_from_model, invalid_copies, publish_fresh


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


GOOD, BAD = np.zeros(2, dtype=np.float32), np.array([0., np.nan], dtype=np.float32)


def test_guard_drops_bad_frames_and_raises_on_a_run():
  g = NonFiniteGuard('test')
  assert g.ok(GOOD) and g.count == 0
  assert not g.ok(BAD) and not g.ok(GOOD, np.array([np.inf])) and g.count == 2
  assert g.ok(GOOD) and g.count == 0 and g.total == 2
  for _ in range(MAX_NONFINITE_FRAMES - 3):
    assert not g.ok(BAD)
  with pytest.raises(RuntimeError, match=f"not finite for {MAX_NONFINITE_FRAMES} of the last"):
    g.ok(BAD)  # the 20th bad frame within the window


def test_guard_raises_on_a_nan_that_comes_and_goes():
  g = NonFiniteGuard('test')
  with pytest.raises(RuntimeError, match="not finite"):
    for i in range(2 * MAX_NONFINITE_FRAMES):
      g.ok(BAD if i % 2 else GOOD)  # every other frame bad: never two in a row
  assert g.total == MAX_NONFINITE_FRAMES and g.count == 1


def test_guard_forgets_bad_frames_older_than_the_window():
  g = NonFiniteGuard('test')
  for _ in range(2):
    for _ in range(MAX_NONFINITE_FRAMES - 1):
      g.ok(BAD)
    for _ in range(EPISODE_WINDOW):
      g.ok(GOOD)
  assert g.total == 2 * (MAX_NONFINITE_FRAMES - 1)  # never 20 within 100, 1 episode per minute: no raise


def _episodes(g, n, gap):
  for _ in range(n):
    g.ok(BAD)
    for _ in range(gap):
      g.ok(GOOD)


def test_guard_raises_on_three_episodes_within_a_minute():
  g = NonFiniteGuard('test')
  _episodes(g, 2, 40)  # a NaN every 2 s: 1 bad frame in 41, far below the 20 in 100 rule
  with pytest.raises(RuntimeError, match="3 episodes within"):
    g.ok(BAD)


def test_guard_raises_on_too_many_episodes_in_a_drive():
  g = NonFiniteGuard('test')
  _episodes(g, MAX_EPISODES - 1, EPISODE_WINDOW // 2)  # 2 per minute, never 3
  with pytest.raises(RuntimeError, match=f"{MAX_EPISODES} this drive"):
    g.ok(BAD)


@pytest.mark.parametrize("period", [6, 10, 20])
def test_guard_raises_on_a_nan_every_few_frames(period):
  # under the 20-in-100 rate, and one long episode: only "never settles" catches it
  g = NonFiniteGuard('test')
  with pytest.raises(RuntimeError, match="not settled for"):
    for i in range(10 * MAX_UNSETTLED_FRAMES):
      g.ok(BAD if i % period == 0 else GOOD)
  assert g.frame == MAX_UNSETTLED_FRAMES and g.episodes == 1


def test_one_in_ten_for_three_minutes_then_one_clean_second_has_raised():
  g = NonFiniteGuard('test')
  frames = [BAD if i % 10 == 0 else GOOD for i in range(3 * 60 * 20)] + [GOOD] * SETTLE_FRAMES
  with pytest.raises(RuntimeError):
    for f in frames:
      g.ok(f)
  assert g.frame < len(frames)  # raised long before the clean second could make it valid again


def test_guard_caps_bad_frames_per_drive(monkeypatch):
  import openpilot.selfdrive.modeld.helpers as helpers
  monkeypatch.setattr(helpers, "MAX_EPISODES", 10 ** 6)  # only the total cap is left
  monkeypatch.setattr(helpers, "MAX_EPISODES_IN_WINDOW", 10 ** 6)
  g = NonFiniteGuard('test')
  with pytest.raises(RuntimeError, match=f"{MAX_TOTAL_NONFINITE} frames this drive"):
    for _ in range(MAX_TOTAL_NONFINITE // (MAX_NONFINITE_FRAMES - 1) + 1):  # bounded: a missing cap fails, not hangs
      for _ in range(MAX_NONFINITE_FRAMES - 1):
        g.ok(BAD)
      for _ in range(EPISODE_WINDOW):
        g.ok(GOOD)


def test_bad_frames_before_settling_are_one_episode():
  g = NonFiniteGuard('test')
  for _ in range(5):
    g.ok(BAD)
    for _ in range(SETTLE_FRAMES - 2):
      g.ok(GOOD)
  assert g.episodes == 1 and not g.settled  # still one episode, and never valid in between


def test_fresh_output_only_when_settled():
  g = NonFiniteGuard('test')
  out = {'parsed': True}
  assert publish_fresh(out, g) and not publish_fresh(None, g)
  g.ok(BAD)
  for i in range(SETTLE_FRAMES):
    g.ok(GOOD)
    assert publish_fresh(out, g) == (i == SETTLE_FRAMES - 1), i  # the 20th good frame in a row is published


def _bare_model(output):
  """A ModelState without a pkl: fake model parts, real NPY tensors for the recurrent state."""
  from tinygrad.tensor import Tensor
  m = ModelState.__new__(ModelState)
  m.chestnut = False
  m.vision_input_names = []
  m.npy = {k: np.zeros(2, dtype=np.float32) for k in ('desire', 'traffic_convention', 'action_t')}
  m.prev_desire = np.ones(2, dtype=np.float32)
  m.copy_inputs = m.run_model = lambda **kw: None
  m.run_warp = lambda **kw: None
  m.warp_inputs = {}
  m.input_shapes = {'state_feat_q': ((2, 3), np.dtype(np.float32))}
  m.state_pairs = {'state_feat_q': 'next_state_feat_q'}
  m.float_states = ['next_state_feat_q']
  m.input_queues = {'state_feat_q': Tensor(np.full((2, 3), 7, dtype=np.float32), device='NPY').realize()}
  m.outputs = {'next_state_feat_q': Tensor(np.full((2, 3), 8, dtype=np.float32), device='NPY').realize()}
  m.out = output
  m.copy_outputs = lambda: SimpleNamespace(numpy=lambda: m.out[np.newaxis])
  m.parser = SimpleNamespace(parse_outputs=lambda d: {'parsed': True})
  m.output_slices = {}
  m.nonfinite = NonFiniteGuard('modeld')
  return m


def _inputs():
  return {'desire_pulse': np.zeros(2, dtype=np.float32), 'traffic_convention': np.zeros(2), 'action_t': np.zeros(2)}


def test_run_drops_a_bad_frame_resets_state_and_recovers():
  m = _bare_model(np.array([0., np.nan, 0.], dtype=np.float32))
  assert m.run({}, {}, _inputs()) is None
  assert not m.input_queues['state_feat_q'].numpy().any() and not m.outputs['next_state_feat_q'].numpy().any()
  m.out = np.zeros(3, dtype=np.float32)
  assert m.run({}, {}, _inputs()) == {'parsed': True}
  assert m.nonfinite.count == 0


def test_a_good_frame_hands_its_state_on_and_a_bad_one_does_not():
  m = _bare_model(np.zeros(3, dtype=np.float32))
  old, new = m.input_queues['state_feat_q'], m.outputs['next_state_feat_q']
  m.run({}, {}, _inputs())
  assert m.input_queues['state_feat_q'] is new and m.outputs['next_state_feat_q'] is old
  m.out = np.full(3, np.nan, dtype=np.float32)
  assert m.run({}, {}, _inputs()) is None and not m.input_queues['state_feat_q'].numpy().any()


def test_reset_does_not_make_a_held_desire_a_new_pulse():
  m = _bare_model(np.zeros(3, dtype=np.float32))
  m.prev_desire = np.zeros(2, dtype=np.float32)
  held = _inputs()
  held['desire_pulse'][1] = 1.0  # a lane change in progress: the desire is held
  m.run({}, {}, {**held, 'desire_pulse': held['desire_pulse'].copy()})  # rising edge: pulse
  assert m.npy['desire'][1] == 1.0
  m.out = np.array([0., np.nan, 0.], dtype=np.float32)
  assert m.run({}, {}, {**held, 'desire_pulse': held['desire_pulse'].copy()}) is None  # reset
  m.out = np.zeros(3, dtype=np.float32)
  m.run({}, {}, {**held, 'desire_pulse': held['desire_pulse'].copy()})
  assert m.npy['desire'][1] == 0.0  # no second pulse after the reset


def test_run_checks_the_recurrent_state():
  from tinygrad.tensor import Tensor
  m = _bare_model(np.zeros(3, dtype=np.float32))
  m.outputs['next_state_feat_q'] = Tensor(np.full((2, 3), np.nan, dtype=np.float32), device='NPY').realize()
  assert m.run({}, {}, _inputs()) is None


def test_run_raises_after_a_run_of_bad_frames():
  m = _bare_model(np.full(3, np.inf, dtype=np.float32))
  for _ in range(MAX_NONFINITE_FRAMES - 1):
    assert m.run({}, {}, _inputs()) is None
  with pytest.raises(RuntimeError, match="not finite"):
    m.run({}, {}, _inputs())


def test_invalid_copies_keep_the_last_good_content():
  from openpilot.cereal import messaging
  good = messaging.new_message('modelV2')
  good.modelV2.frameId = 42
  out = invalid_copies({'modelV2': good, 'cameraOdometry': messaging.new_message('cameraOdometry')})
  assert set(out) == {'modelV2', 'cameraOdometry'}
  assert all(not msg.valid for msg in out.values())
  assert out['modelV2'].modelV2.frameId == 42


def test_nothing_is_sent_before_the_first_good_frame():
  assert invalid_copies({}) == {}  # a default message has empty lists (calibrationd indexes them)


def _dm_slices():
  sizes = {'wheel_on_right': 1} | {f'{k}_{sfx}': 1 for sfx in ('lhd', 'rhd') for k in (
    'face_prob', 'left_eye_prob', 'right_eye_prob', 'left_blink_prob', 'right_blink_prob', 'sunglasses_prob',
    'using_phone_prob', 'sleep_prob')} | {'face_descs_lhd': 12, 'face_descs_rhd': 12}
  slices, i = {}, 0
  for k, n in sizes.items():
    slices[k], i = slice(i, i + n), i + n
  return slices, i


def test_dm_nan_output_is_published_invalid_not_as_data():
  from openpilot.selfdrive.modeld.dmonitoringmodeld import model_packet
  slices, n = _dm_slices()
  g = NonFiniteGuard('dmonitoringmodeld')
  good = model_packet(np.zeros(n, dtype=np.float32), slices, g, 5, 0, 0.0, 0.0)
  assert good.valid and good.driverStateV2.leftDriverData.faceProb == pytest.approx(0.5)
  out = np.zeros(n, dtype=np.float32)
  out[slices['using_phone_prob_lhd']] = np.nan
  bad = model_packet(out, slices, g, 6, 0, 0.0, 0.0)
  assert not bad.valid and bad.driverStateV2.frameId == 6
  assert bad.driverStateV2.leftDriverData.phoneProb == 0.0  # default, not NaN


def test_dm_periodic_nan_keeps_the_output_invalid_not_flapping():
  from openpilot.selfdrive.modeld.dmonitoringmodeld import model_packet
  slices, n = _dm_slices()
  g = NonFiniteGuard('dmonitoringmodeld')
  good, bad = np.zeros(n, dtype=np.float32), np.full(n, np.nan, dtype=np.float32)
  valid = [model_packet(bad if i % 6 == 0 else good, slices, g, i, 0, 0.0, 0.0).valid for i in range(60)]
  assert not any(valid)  # 17 bad in 100: under the rate rule, but never valid in between (selfdrived soft-disables)
  with pytest.raises(RuntimeError, match="not settled for"):  # and it raises after ~5 s
    for i in range(60, 200):
      model_packet(bad if i % 6 == 0 else good, slices, g, i, 0, 0.0, 0.0)


def test_meta_slices_full_for_scarab_and_short_meta_raises():
  check_meta_slices({'meta': slice(800, 855)})  # Scarab's meta (55 values)
  with pytest.raises(RuntimeError, match="GAS_PRESS has 3 values"):
    check_meta_slices({'meta': slice(800, 843)})
  with pytest.raises(RuntimeError, match="no 'meta'"):
    check_meta_slices({})
