"""lead2pnw: the long MPC uses the model's predicted lead accel (commaai 783741475), PESSIMISTIC ONLY: at every horizon point
the lead obstacle is the nearer of the fused (model + radar residual) and the radar-only trajectory.

Unit tests pin each branch of LongitudinalMpc.process_lead / update and the planner gates (stock ACC, dead or invalid modelV2,
the Disable Model Lead Prediction toggle). The closed-loop tests compare FUSED with RADAR-only on the same maneuver, with the
radard Track as the radar: the cases of the Fable and Carbon reviews of 115fc055a (a model that wrongly says the lead speeds up,
a steady positive model bias, a lead that brakes after a biased period, aggressive and standard gaps, set speed above the lead).
"""
from collections import defaultdict

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib import long_mpc
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, STOP_DISTANCE, T_IDXS, get_T_FOLLOW, \
                                                                          get_stopped_equivalence_factor
from openpilot.selfdrive.controls.radard import _LEAD_ACCEL_TAU, RADAR_TO_CAMERA
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.test.longitudinal_maneuvers.maneuver import Maneuver
from openpilot.selfdrive.test.longitudinal_maneuvers import plant as plant_mod
from openpilot.selfdrive.test.longitudinal_maneuvers.plant import Plant

P = log.LongitudinalPersonality
LEAD_T = np.asarray(ModelConstants.LEAD_T_IDXS)
GAP_TOL = 0.5  # m: the fused min gap may be this much below radar-only (plant noise), never more


def radar_lead(d_rel=40., v_lead=20., a_lead=0., model_prob=1.0, status=True, y_rel=0., v_ego=20., track_id=-1, v_rel=None):
  """v_ego: the wheel speed radard used, so vRel = vLead - v_ego. v_rel: a raw vRel that differs from the (filtered) vLead."""
  lead = log.RadarState.LeadData.new_message()
  lead.dRel, lead.vLead, lead.aLeadK, lead.aLeadTau, lead.yRel = d_rel, v_lead, a_lead, _LEAD_ACCEL_TAU, y_rel
  lead.vRel, lead.radarTrackId = v_lead - v_ego if v_rel is None else v_rel, track_id
  lead.modelProb, lead.present = model_prob, status
  return lead


def model_v2(a=(0.,) * 6, n_leads=3, prob=1.0, d=40., v=20., y=0., v_ego=20.):
  """leadsV3 of one car at distance d (radar frame), lateral y (radar sign), speed v, with accel prediction a.
  v and v_ego (velocity.x, None = absent) are in the model's speed frame."""
  msg = log.ModelDataV2.new_message()
  if v_ego is not None:
    msg.init('velocity').x = [float(v_ego)] * len(ModelConstants.T_IDXS)
  for ml in msg.init('leadsV3', n_leads):
    ml.prob = prob
    ml.t = ModelConstants.LEAD_T_IDXS
    ml.x = [float(d + RADAR_TO_CAMERA + v * t) for t in LEAD_T]
    ml.y = [float(-y)] * len(LEAD_T)
    ml.v = [float(v)] * len(LEAD_T)
    ml.a = [float(x) for x in a]
  return msg


def obstacle(xv):
  return xv[:, 0] + get_stopped_equivalence_factor(xv[:, 1])


@pytest.fixture(scope="module")
def mpc():
  m = LongitudinalMpc()
  m.set_cur_state(20., 0.)
  return m


def fused(mpc, a, lead, **model_kw):
  """one tick of the model path for lead slot 0, from a fresh slot filter"""
  mpc.model_a_filt[0] = None
  model_kw = {"d": lead.dRel, "v": lead.vLead, "y": lead.yRel} | model_kw
  return mpc.process_lead(mpc._model_lead_accel(model_v2(a=a, **model_kw), 0, lead), lead)


class TestProcessLead:
  def test_no_model_is_the_old_radar_extrapolation(self, mpc):
    a = -1.5 * np.exp(-_LEAD_ACCEL_TAU * T_IDXS**2 / 2.)
    np.testing.assert_allclose(mpc.process_lead(None, radar_lead(a_lead=-1.5)), mpc.integrate_lead(40., 20., a))

  def test_low_radard_model_prob_is_radar_only(self, mpc):
    lead = radar_lead(model_prob=0.5)
    np.testing.assert_array_equal(fused(mpc, (-3.,) * 6, lead), mpc.process_lead(None, lead))

  def test_low_model_head_prob_is_radar_only(self, mpc):
    # radard holds modelProb > 0.5 for a few frames after the model loses the lead; the head's own prob decides
    lead = radar_lead(model_prob=0.95)
    np.testing.assert_array_equal(fused(mpc, (-3.,) * 6, lead, prob=0.03), mpc.process_lead(None, lead))

  def test_model_braking_lowers_the_lead_trajectory(self, mpc):
    lead = radar_lead()
    f = fused(mpc, (0., -2., -2., -2., -2., -2.), lead)
    radar = mpc.process_lead(None, lead)
    assert f[-1, 1] < radar[-1, 1] - 5.  # the model sees the lead brake; radar (a=0) does not
    assert f[0, 1] == pytest.approx(radar[0, 1], abs=0.5)  # the start stays on the radar measurement

  @pytest.mark.parametrize("a", [(0.,) + (2.,) * 5, (-4.,) + (2.,) * 5, (6.,) * 6], ids=["+2", "brake-then-+2", "+6"])
  def test_an_optimistic_model_changes_nothing(self, mpc, a):
    lead = radar_lead(a_lead=a[0] if a[0] < 0 else 0.)
    np.testing.assert_array_equal(fused(mpc, a, lead), mpc.process_lead(None, lead))

  def test_never_less_pessimistic_than_radar_only(self, mpc):
    rng = np.random.default_rng(0)
    for _ in range(300):
      lead = radar_lead(d_rel=rng.uniform(2., 120.), v_lead=rng.uniform(0., 35.), a_lead=rng.uniform(-6., 3.))
      f = fused(mpc, rng.uniform(-10., 10., 6), lead)
      assert np.all(obstacle(f) <= obstacle(mpc.process_lead(None, lead)) + 1e-9)

  def test_model_accel_is_clipped_before_the_radar_residual(self, mpc):
    # model +6 now, -3 later, radar 0: the residual starts from the CLIPPED +2 (commaai 783741475). Unclipped, the residual
    # is -6 and the lead is predicted to slow faster (v at T_IDXS[7] 8.3 m/s instead of 10.9 m/s).
    assert fused(mpc, (6.,) + (-3.,) * 5, radar_lead())[7, 1] > 9.5


class TestSameCar:
  """Carbon (261ad0ce): the model lead must be the radar lead's car, else a cut-in or an adjacent-lane car could make the
  MPC brake for a car that is not in front (phantom braking)."""
  @pytest.mark.parametrize("model_kw", [{"d": 55.}, {"y": 3.6}, {"v": 12.}], ids=["farther", "adjacent lane", "slower"])
  def test_other_car_is_radar_only_and_logged(self, mpc, model_kw, mocker):
    warn = mocker.patch.object(long_mpc.cloudlog, 'warning')
    mpc.other_car_cnt = [0, 0]
    lead = radar_lead(d_rel=40., v_lead=20.)
    np.testing.assert_array_equal(fused(mpc, (-3.5,) * 6, lead, **model_kw), mpc.process_lead(None, lead))
    assert warn.call_count == 1 and "is not the radar lead" in warn.call_args.args[0]

  def test_lead_swap_with_a_stale_radar_frame(self, mpc, mocker):
    # plannerd sees model frame k (close car A gone, far braking car B) with radar frame k-1 (car A at 25 m)
    mocker.patch.object(long_mpc.cloudlog, 'warning')
    lead = radar_lead(d_rel=25., v_lead=28.)
    np.testing.assert_array_equal(fused(mpc, (-4.,) * 6, lead, d=85., v=22.), mpc.process_lead(None, lead))

  @pytest.mark.parametrize("model_kw", [{"d": 43.}, {"y": 1.0}, {"v": 21.5}], ids=["d", "y", "v"])
  def test_small_measurement_differences_still_fuse(self, mpc, model_kw):
    lead = radar_lead(d_rel=40., v_lead=20.)
    assert fused(mpc, (-3.,) * 6, lead, **model_kw)[-1, 1] < mpc.process_lead(None, lead)[-1, 1] - 5.

  def test_speed_is_compared_in_one_frame(self, mpc):
    # Carbon (fcbfe354) finding 3: wheel speed 30, model ego speed 27.8 (7 % scale error), lead braking. The model sees the
    # lead at 12.8 in its frame, radar(d) at 15.6 in the wheel frame: the same car (relative speed -15.0 vs -14.4).
    lead = radar_lead(d_rel=40., v_lead=15.6, v_ego=30.)
    assert fused(mpc, (-4.,) * 6, lead, v=12.8, v_ego=27.8)[-1, 1] < mpc.process_lead(None, lead)[-1, 1] - 5.

  def test_high_closing_speed_with_a_scale_error_still_fuses(self, mpc):
    # Carbon (ea1837ca) finding 2: ego 34, model ego 31.28 (8 %), lead braking through 2.0 (model 1.84): vRel -32.0 vs -29.44.
    # The scale error grows with |vRel|, so a tolerance of 0.15 * vLead (2.5 m/s floor here) dropped the fusion mid-brake.
    lead = radar_lead(d_rel=40., v_lead=2., v_ego=34.)
    assert fused(mpc, (-4.,) * 6, lead, v=1.84, v_ego=31.28)[-1, 1] < mpc.process_lead(None, lead)[-1, 1] - 1.


class TestLeadSwap:
  """Carbon (fcbfe354) finding 4: a new lead car must not inherit the previous car's low-passed model accel."""
  @staticmethod
  def accel_after_swap(mpc, lead_b, **model_kw):
    mpc.model_a_filt[0] = None
    lead_a = radar_lead(d_rel=35., v_lead=22., track_id=10 if lead_b.radarTrackId >= 0 else -1)
    for _ in range(20):  # 1 s behind braking car A
      mpc._model_lead_accel(model_v2(a=(-4.,) * 6, d=35., v=22.), 0, lead_a)
    # the model sees car B's raw speed (radard's vRel comes from it), model ego speed 20
    return mpc._model_lead_accel(model_v2(a=(0.,) * 6, d=lead_b.dRel, v=20. + lead_b.vRel, **model_kw), 0, lead_b)

  # Carbon (ea1837ca) finding 1: on a vision lead radard's VisionLeadFilter lags vLead (22.5 -> 24.0) while the raw vRel steps
  # +8.4; and a lane change swaps the lead sideways (yRel +1.3 -> -1.3) with small d and v steps.
  @pytest.mark.parametrize("lead_b", [radar_lead(d_rel=38., v_lead=25., track_id=24), radar_lead(d_rel=47., v_lead=22.),
                                      radar_lead(d_rel=39., v_lead=24., v_rel=10.4), radar_lead(d_rel=39., v_lead=24., y_rel=-2.1)],
                           ids=["new track id", "vision d jump", "vision raw vRel jump, filtered vLead lags", "vision y jump"])
  def test_swap_restarts_the_filter(self, mpc, lead_b):
    np.testing.assert_array_equal(self.accel_after_swap(mpc, lead_b, y=lead_b.yRel), np.zeros(6))

  @pytest.mark.parametrize("track_id", [10, -1])
  def test_same_car_keeps_the_filter(self, mpc, track_id):
    assert self.accel_after_swap(mpc, radar_lead(d_rel=35.5, v_lead=22., track_id=track_id)).max() < -3.

  def test_reset_restarts_the_filter(self):
    m = LongitudinalMpc()
    m.model_a_filt[0] = np.full(6, -4.)
    m.lead_prev[0] = (10, 35., 0., 2.)
    m.reset()
    assert m.model_a_filt[0] is None and m.lead_prev[0] is None


class TestJitter:
  def test_alternating_model_jitter_is_averaged_out(self, mpc):
    # Carbon (261ad0ce): +-0.5 m/s^2 frame-to-frame model noise; the pessimistic min must not turn it into a closer obstacle
    lead = radar_lead(d_rel=50., v_lead=30.)
    mpc.model_a_filt[0] = None
    for k in range(60):
      j = 0.5 if k % 2 else -0.5
      a = mpc._model_lead_accel(model_v2(a=(0.,) + (j,) * 5, d=50., v=30.), 0, lead)
    out = mpc.process_lead(a, lead)
    assert np.all(obstacle(out) >= obstacle(mpc.process_lead(None, lead)) - 3.)  # unfiltered: about 72 m closer at 10 s

  def test_a_sustained_model_brake_passes_the_filter(self, mpc):
    lead = radar_lead()
    mpc.model_a_filt[0] = None
    for _ in range(20):  # 1 s
      a = mpc._model_lead_accel(model_v2(a=(0.,) + (-3.,) * 5), 0, lead)
    assert a[1] < -2.9


class TestFcw:
  def test_fcw_from_a_model_that_sees_the_lead_brake(self):
    # radar sees a steady lead 12 m ahead at 10 m/s with ego at 20 m/s; the model sees it stop. FCW must count it.
    def crash_cnt(model):
      m = LongitudinalMpc()
      m.set_cur_state(20., 0.)
      rs = log.RadarState.new_message()
      rs.leadOne = radar_lead(d_rel=12., v_lead=10., model_prob=0.95)
      for _ in range(4):
        m.update(rs, 20., model_v2=model)
      return m.crash_cnt
    brake = model_v2(a=(0.,) + (-10.,) * 5, d=12., v=10.)
    assert crash_cnt(brake) >= crash_cnt(None)
    assert crash_cnt(brake) > 2


class TestModelLeadGuard:
  @pytest.mark.parametrize("msg", [model_v2(n_leads=0), model_v2(a=(0., float('nan'), 0., 0., 0., 0.)), model_v2(a=(0., 0.)),
                                   model_v2(prob=float('nan')), model_v2(v_ego=None), model_v2(v_ego=float('nan'))],
                           ids=["no leads", "nan accel", "short accel", "nan prob", "no ego speed", "nan ego speed"])
  def test_unusable_model_lead_is_radar_only_and_logged(self, msg, mocker):
    m = LongitudinalMpc()
    err = mocker.patch.object(long_mpc.cloudlog, 'error')
    assert m._usable_model_lead(msg, 0) is None
    assert err.call_count == 1 and m.bad_model_lead_cnt == [1, 0]

  @pytest.mark.parametrize("field", ["x", "y", "v"])
  def test_nan_position_or_speed_is_unusable(self, field, mocker):
    msg = model_v2()
    setattr(msg.leadsV3[0], field, [float('nan')] * 6)
    mocker.patch.object(long_mpc.cloudlog, 'error')
    assert LongitudinalMpc()._usable_model_lead(msg, 0) is None

  def test_wrong_time_axis_is_unusable(self, mocker):
    msg = model_v2()
    msg.leadsV3[0].t = [0., 1., 2., 3., 4., 5.]
    mocker.patch.object(long_mpc.cloudlog, 'error')
    assert LongitudinalMpc()._usable_model_lead(msg, 0) is None

  def test_each_lead_slot_logs_its_own_first_failure(self, mocker):
    m = LongitudinalMpc()
    err = mocker.patch.object(long_mpc.cloudlog, 'error')
    bad = model_v2(n_leads=0)
    m._usable_model_lead(bad, 0)
    m._usable_model_lead(bad, 1)
    assert err.call_count == 2 and "leadsV3[1]" in err.call_args_list[1].args[0]

  def test_good_model_lead_is_used(self, mpc):
    assert mpc._usable_model_lead(model_v2(), 1) is not None
    assert mpc._usable_model_lead(None, 0) is None


class TestPlannerGate:
  @staticmethod
  def model_v2_passed(mocker, op_long=True, alive=True, valid=True, disabled=False, service='modelV2'):
    Params().put_bool("DisableModelLeadPrediction", disabled, block=True)
    try:
      plant = Plant(lead_relevancy=True, speed=20., distance_lead=40.)
      plant.planner.CP.openpilotLongitudinalControl = op_long
      upd = mocker.patch.object(plant.planner.mpc, 'update', wraps=plant.planner.mpc.update)
      for attr, ok in (("alive", alive), ("valid", valid)):
        mocker.patch.object(plant_mod._PlantSubMaster, attr, property(lambda sm, ok=ok: defaultdict(bool, {**dict.fromkeys(sm, True),
                                                                                                     service: ok})))
      plant.step(20., 1.0, 25., model_lead=(np.full(6, 20.), np.zeros(6)))
    finally:
      Params().put_bool("DisableModelLeadPrediction", False, block=True)
    return upd.call_args.kwargs['model_v2'], plant.planner

  @pytest.mark.parametrize("op_long", [True, False])
  def test_model_lead_only_with_openpilot_longitudinal(self, op_long, mocker):
    got, _ = self.model_v2_passed(mocker, op_long=op_long)
    assert (got is not None) == op_long

  @pytest.mark.parametrize("service", ["modelV2", "radarState"])
  @pytest.mark.parametrize("alive,valid", [(False, True), (True, False)])
  def test_dead_or_invalid_model_is_radar_only_and_logged(self, alive, valid, service, mocker):
    err = mocker.patch('openpilot.selfdrive.controls.lib.longitudinal_planner.cloudlog.error')
    got, planner = self.model_v2_passed(mocker, alive=alive, valid=valid, service=service)
    assert got is None and planner.model_lead_ok is False
    assert any("dead or invalid" in c.args[0] for c in err.call_args_list)

  def test_toggle_on_is_radar_only(self, mocker):
    got, planner = self.model_v2_passed(mocker, disabled=True)
    assert got is None and planner.model_lead_disabled is True

  def test_toggle_default_is_off(self):
    assert Params().get("DisableModelLeadPrediction", return_default=True) is False


# ---- closed loop: FUSED vs RADAR-only on the same maneuver ----

def run(model=None, model_fn=None, **kw):
  """(min gap, logs). model = (speeds, breakpoints) of the model's lead (seen up to 10 s ahead); None and no model_fn = radar only."""
  if model is not None:
    kw.update(model_speed_lead_values=model[0], model_breakpoints=model[1])
  man = Maneuver("x", lead_relevancy=True, radar_track=True, model_lead_fn=model_fn, **kw)
  _valid, logs = man.evaluate()
  return logs[:, 6].min(), logs


def assert_fused_not_worse(model=None, model_fn=None, t_from=0., **kw):
  fused_gap, f_logs = run(model, model_fn, **kw)
  radar_gap, r_logs = run(**kw)
  m = f_logs[:, 0] >= t_from
  fused_gap, radar_gap = f_logs[m, 6].min(), r_logs[m, 6].min()
  assert fused_gap >= radar_gap - GAP_TOL, f"fused min gap {fused_gap:.2f} m, radar-only {radar_gap:.2f} m"
  return f_logs, r_logs


def follow(pers, v0, t_end, speeds, bps, dcruise=5.):
  return dict(personality=pers, duration=t_end, initial_speed=v0, initial_distance_lead=get_T_FOLLOW(pers) * v0 + STOP_DISTANCE,
              cruise_values=[v0 + dcruise] * len(bps), speed_lead_values=speeds, breakpoints=bps)


# Fable sim5: steady follow at the personality's gap, set speed 5 m/s above the lead, the lead brakes at T0; the model is right
# until T0 and then says the lead ACCELERATES (upstream fused: collision where radar-only stops with 3.6 m).
@pytest.mark.parametrize("pers", [P.aggressive, P.standard, P.relaxed])
@pytest.mark.parametrize("v0,decel", [(30., 3.5), (30., 3.), (15., 3.5)])
@pytest.mark.parametrize("model_a", [1., 2.])
def test_wrong_model_speeds_up_while_the_lead_brakes(pers, v0, decel, model_a):
  T0 = 30.
  t_stop = T0 + v0 / decel
  assert_fused_not_worse(model=([v0, v0, v0 + model_a * (v0 / decel + 25.)], [0., T0, t_stop + 25.]),
                         **follow(pers, v0, t_stop + 10., [v0, v0, 0.], [0., T0, t_stop]))


# Fable sim2: steady following with a constant positive model bias must not shorten the gap (upstream: 49.5 m -> 26 m at +2).
@pytest.mark.parametrize("pers", [P.aggressive, P.standard])
@pytest.mark.parametrize("v0", [15., 30.])
@pytest.mark.parametrize("bias", [0.5, 1., 2.])
def test_steady_positive_model_bias_keeps_the_gap(pers, v0, bias):
  t_end = 60.
  f_logs, r_logs = assert_fused_not_worse(model=([v0, v0 + bias * (t_end + 15.)], [0., t_end + 15.]),
                                          **follow(pers, v0, t_end, [v0, v0], [0., t_end]))
  assert f_logs[-1, 6] >= r_logs[-1, 6] - GAP_TOL


# Fable sim2 second part: the biased steady state, then the lead brakes to a stop.
@pytest.mark.parametrize("v0,decel", [(30., 3.), (30., 3.5), (15., 3.5)])
@pytest.mark.parametrize("bias", [0.5, 1., 2.])
def test_lead_brakes_after_a_biased_model_period(v0, decel, bias):
  t1 = 30. + v0 / decel
  t_end = t1 + 10.
  assert_fused_not_worse(model=([v0, v0 + bias * (t_end + 15.)], [0., t_end + 15.]), t_from=30.,
                         **follow(P.standard, v0, t_end, [v0, v0, 0., 0.], [0., 30., t1, t_end]))


# Carbon (261ad0ce): zero-mean 20 Hz model jitter on a correct model must not add braking or open the gap vs radar-only.
# Measured Scarab frame-to-frame |da| of leadsV3[0].a: p95 0.04 (highway) to 0.16 m/s^2 (urban), so +-0.5 is 3x the worst p95.
# At +-1.0 (6x the worst p95) the residual ripple after the filter opens the steady gap by about 1.4 m (the safe side) and
# brakes at most about 0.11 m/s^2, so there only "no shorter gap" and braking within 0.15 m/s^2 are asserted.
@pytest.mark.parametrize("pers", [P.aggressive, P.standard])
@pytest.mark.parametrize("amp", [0.25, 0.5, 1.0])
def test_zero_mean_model_jitter_changes_nothing(pers, amp):
  v0 = 30.

  def fn(t):
    j = amp if round(t / 0.05) % 2 else -amp
    return np.full(6, v0), np.array([0.] + [j] * 5)
  f_logs, r_logs = assert_fused_not_worse(model_fn=fn, **follow(pers, v0, 40., [v0, v0], [0., 40.]))
  if amp <= 0.5:
    assert abs(f_logs[-1, 6] - r_logs[-1, 6]) < 1.0, f"steady gap fused {f_logs[-1, 6]:.1f} m, radar-only {r_logs[-1, 6]:.1f} m"
  assert f_logs[:, 5].min() >= r_logs[:, 5].min() - (0.1 if amp <= 0.5 else 0.15), "jitter added braking"


# Fable (261ad0ce6) finding 1: a model that WRONGLY says the lead brakes (lead at a constant speed). The min rule turns every
# negative model error into braking, so the size is pinned here. Measured at the time of writing, standard gap, set speed +5
# (peak decel / speed lost): -2 for 2 s: -0.94 / 1.90 at 30 m/s; -3 for 2 s: -1.39 / 2.82; -10 for 5 frames: -0.32 / 0.50
# (-2.03 / 2.89 without the -4 clip, -3.50 / 3.8 also without the 0.3 s filter). No FCW in any case.
@pytest.mark.parametrize("v0", [15., 30.])
@pytest.mark.parametrize("model_a,pulse,a_min,v_loss", [(-2., 2., -1.1, 2.2), (-3., 2., -1.6, 3.2), (-10., 0.25, -0.5, 0.8)],
                         ids=["-2 for 2 s", "-3 for 2 s", "-10 for 5 frames"])
def test_wrongly_pessimistic_model_is_bounded(v0, model_a, pulse, a_min, v_loss, mocker):
  T0 = 30.

  def fn(t):
    a = np.full(6, model_a if T0 <= t < T0 + pulse else 0.)
    a[0] = 0.
    return np.full(6, v0), a
  step = mocker.spy(Plant, 'step')
  _, logs = run(model_fn=fn, **follow(P.standard, v0, 50., [v0, v0], [0., 50.]))
  m = logs[:, 0] >= T0
  assert logs[m, 5].min() >= a_min, f"peak decel {logs[m, 5].min():.2f} m/s^2"
  assert v0 - logs[m, 3].min() <= v_loss, f"speed lost {v0 - logs[m, 3].min():.2f} m/s"
  assert not any(r['fcw'] for r in step.spy_return_list)


def test_model_lead_accel_low_clip(mpc):
  lead = radar_lead()
  mpc.model_a_filt[0] = None
  assert mpc._model_lead_accel(model_v2(a=(0.,) + (-10.,) * 5), 0, lead).min() == long_mpc.MIN_MODEL_LEAD_ACCEL == -4.


# Carbon: zero radar residual. At the brake moment the model sees the decel NOW (a[0] = a_lead) but says +2 after that.
@pytest.mark.parametrize("pers", [P.aggressive, P.standard])
@pytest.mark.parametrize("v0,decel", [(20., 3.5), (30., 3.5), (30., 5.)])
def test_model_sees_the_brake_now_but_predicts_a_release(pers, v0, decel):
  T0, t_stop = 15., 15. + v0 / decel

  def fn(t):
    if not T0 <= t < t_stop:
      return None  # no model lead outside the brake event (prob 0): only the release prediction is under test
    a = np.array([-decel] + [2.] * 5)
    v_now = v0 - decel * (t - T0)
    return np.maximum(0., v_now + np.r_[0., np.cumsum(np.diff(LEAD_T) * a[1:])]), a
  assert_fused_not_worse(model_fn=fn, **follow(pers, v0, t_stop + 10., [v0, v0, 0.], [0., T0, t_stop]))


# A model that sees the brake (constant decel from the brake moment) brakes no later than radar-only (the radar Track lags).
@pytest.mark.parametrize("pers", [P.aggressive, P.standard])
@pytest.mark.parametrize("v0,decel", [(20., 3.), (30., 3.5)])
def test_a_model_that_sees_the_brake_brakes_no_later(pers, v0, decel):
  T0, t_stop = 15., 15. + v0 / decel

  def fn(t):
    a_now = -decel if T0 <= t < t_stop else 0.
    v_now = v0 - decel * float(np.clip(t - T0, 0., t_stop - T0))
    v = np.maximum(0., v_now + a_now * LEAD_T)
    return v, np.where(v > 0., a_now, 0.)
  f_logs, r_logs = assert_fused_not_worse(model_fn=fn, **follow(pers, v0, t_stop + 10., [v0, v0, 0.], [0., T0, t_stop]))

  def first_brake(logs):
    m = (logs[:, 0] >= T0) & (logs[:, 5] < -0.5)
    return logs[m, 0][0]
  assert first_brake(f_logs) <= first_brake(r_logs) + 1e-6


# commaai 783741475 adversarial maneuvers (no crash with a WRONG model), kept from the first port.
def adversarial_maneuvers(personality):
  kw = dict(personality=personality, lead_relevancy=True, radar_track=True)
  out = []
  for v0, d0, duration in ((30., 200., 25.), (15., 70., 20.), (8., 25., 18.)):
    for model_a in (2., 4.):
      out.append(Maneuver(f"approach stopped lead ({v0:g}m/s from {d0:g}m), model wrongly +{model_a:g}", duration=duration,
                          initial_speed=v0, initial_distance_lead=d0, speed_lead_values=[0., 0.], breakpoints=[0., duration],
                          cruise_values=[v0, v0], model_speed_lead_values=[0., model_a * (duration + 15.)],
                          model_breakpoints=[0., duration + 15.], **kw))
  for d0 in (STOP_DISTANCE, 4.):
    out.append(Maneuver(f"stopped behind a lead that does not go ({d0:g}m), model wrongly +4", duration=20., initial_speed=0.,
                        initial_distance_lead=d0, speed_lead_values=[0., 0.], breakpoints=[0., 20.],
                        model_speed_lead_values=[0., 4. * 35.], model_breakpoints=[0., 35.], **kw))
  for v0, v_lead, d0 in ((10., 5., 12.), (20., 15., 21.), (30., 25., 30.)):
    out.append(Maneuver(f"slower cut-in ({v0:g} to {v_lead:g}m/s at {d0:g}m), model wrongly +4", duration=40., initial_speed=v0,
                        cruise_values=[v0, v0], initial_distance_lead=d0, speed_lead_values=[v_lead, v_lead], breakpoints=[0., 40.],
                        model_speed_lead_values=[v_lead, v_lead + 4. * 55.], model_breakpoints=[0., 55.], **kw))
  return out


@pytest.mark.parametrize("personality", [P.relaxed, P.standard, P.aggressive])
def test_wrong_model_does_not_crash(personality, subtests):
  for man in adversarial_maneuvers(personality):
    with subtests.test(title=man.title):
      valid, logs = man.evaluate()
      assert valid, f"{man.title}: min gap {logs[:, 6].min():.2f} m"


def test_default_maneuver_has_no_model_lead(mocker):
  """Carbon/Fable finding: the old maneuver suite must test the radar reaction, not an oracle model that sees 10 s ahead."""
  man = Maneuver("x", duration=0.2, initial_speed=20., lead_relevancy=True, initial_distance_lead=40., speed_lead_values=[20., 0.],
                 breakpoints=[0., 0.1])
  spy = mocker.spy(LongitudinalMpc, 'process_lead')
  man.evaluate()
  assert spy.call_count > 0 and all(c.args[1] is None or c.args[1].prob == 0.0 for c in spy.call_args_list)
