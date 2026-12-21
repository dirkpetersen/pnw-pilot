"""lead2pnw: the long MPC uses the model's predicted lead accel, with radar fallback (commaai 783741475 + ab4d9a7b5 + 0a3796ccf).

Unit tests pin each branch of LongitudinalMpc.process_lead / update and the planner gate (stock ACC stays radar-only).
The closed-loop tests are the upstream adversarial maneuvers (a WRONG model must not cause a crash), on the pnw plant.
"""
import numpy as np
import pytest

from cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib import long_mpc
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, STOP_DISTANCE, T_IDXS
from openpilot.selfdrive.controls.radard import _LEAD_ACCEL_TAU
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.test.longitudinal_maneuvers.maneuver import Maneuver


def radar_lead(d_rel=40., v_lead=20., a_lead=0., model_prob=1.0, status=True):
  lead = log.RadarState.LeadData.new_message()
  lead.dRel, lead.vLead, lead.aLeadK, lead.aLeadTau = d_rel, v_lead, a_lead, _LEAD_ACCEL_TAU
  lead.modelProb, lead.status = model_prob, status
  return lead


def model_v2(a=(0.,) * 6, n_leads=3):
  msg = log.ModelDataV2.new_message()
  for ml in msg.init('leadsV3', n_leads):
    ml.t = ModelConstants.LEAD_T_IDXS
    ml.a = [float(x) for x in a]
  return msg


@pytest.fixture(scope="module")
def mpc():
  m = LongitudinalMpc()
  m.set_cur_state(20., 0.)
  return m


def radar_only(mpc, lead):
  return mpc.process_lead(None, lead)


class TestProcessLead:
  def test_no_model_is_the_old_radar_extrapolation(self, mpc):
    lead = radar_lead(a_lead=-1.5)
    a = -1.5 * np.exp(-_LEAD_ACCEL_TAU * T_IDXS**2 / 2.)
    np.testing.assert_allclose(radar_only(mpc, lead), mpc.integrate_lead(40., 20., a))

  def test_low_model_prob_is_radar_only(self, mpc):
    lead = radar_lead(model_prob=0.5)
    np.testing.assert_array_equal(mpc.process_lead(model_v2(a=(-3.,) * 6).leadsV3[0], lead), radar_only(mpc, lead))

  def test_model_braking_lowers_the_lead_trajectory(self, mpc):
    lead = radar_lead()
    fused = mpc.process_lead(model_v2(a=(0., -2., -2., -2., -2., -2.)).leadsV3[0], lead)
    radar = radar_only(mpc, lead)
    assert fused[-1, 1] < radar[-1, 1] - 5.  # the model sees the lead brake; radar (a=0) does not
    assert fused[0, 1] == pytest.approx(radar[0, 1], abs=0.5)  # the start stays on the radar measurement

  def test_wrong_model_accel_is_clipped(self, mpc):
    lead = radar_lead()
    fused = mpc.process_lead(model_v2(a=(0.,) + (6.,) * 5).leadsV3[0], lead)
    v_max = 20. + long_mpc.CLIP_MODEL_LEAD_ACCEL * T_IDXS
    assert np.all(fused[:, 1] <= v_max + 1e-6)

  def test_model_accel_is_clipped_before_the_radar_residual(self, mpc):
    # model says +6 now and later, radar measures 0: the residual must start from the CLIPPED +2, so the lead
    # gains about 16 m/s in 10 s. Unclipped, the residual starts from +6 and the lead gains about 19 m/s.
    fused = mpc.process_lead(model_v2(a=(6.,) * 6).leadsV3[0], radar_lead())
    assert fused[-1, 1] - 20. < 17.5

  def test_hard_braking_falls_back_to_the_pessimistic_radar_trajectory(self, mpc):
    # stopped lead 12 m ahead at 20 m/s: radar needs hard braking, so a model that says "lead drives off" is ignored
    lead = radar_lead(d_rel=12., v_lead=0.)
    fused = mpc.process_lead(model_v2(a=(2.,) * 6).leadsV3[0], lead)
    radar = radar_only(mpc, lead)
    np.testing.assert_allclose(fused, radar)

  def test_fallback_also_works_from_a_standstill(self):
    # 0a3796ccf: the old a_req form was 0 at v_ego = 0 and never fell back while stopped
    m = LongitudinalMpc()
    m.set_cur_state(0., 0.)
    lead = radar_lead(d_rel=STOP_DISTANCE - 1., v_lead=0.)
    np.testing.assert_allclose(m.process_lead(model_v2(a=(2.,) * 6).leadsV3[0], lead), m.process_lead(None, lead))

  def test_fallback_uses_the_measured_lead_decel(self, mpc, mocker):
    # ab4d9a7b5: a lead braking harder than ACCEL_MIN must count with its own decel in the fallback check
    lead = radar_lead(d_rel=50., v_lead=20., a_lead=-8.)
    f = mocker.patch.object(long_mpc, 'get_stopped_equivalence_factor', wraps=long_mpc.get_stopped_equivalence_factor)
    mpc.process_lead(model_v2(a=(-8.,) + (2.,) * 5).leadsV3[0], lead)
    assert f.call_args_list[0].kwargs['brake'] == pytest.approx(8.)


class TestModelLeadGuard:
  @pytest.mark.parametrize("msg", [model_v2(n_leads=0), model_v2(a=(0., float('nan'), 0., 0., 0., 0.)), model_v2(a=(0., 0.))],
                           ids=["no leads", "nan accel", "short accel"])
  def test_unusable_model_lead_is_radar_only_and_logged(self, msg, mocker):
    m = LongitudinalMpc()
    err = mocker.patch.object(long_mpc.cloudlog, 'error')
    assert m._usable_model_lead(msg, 0) is None
    assert err.call_count == 1 and m.bad_model_lead_cnt == 1

  def test_good_model_lead_is_used(self, mpc):
    assert mpc._usable_model_lead(model_v2(), 1) is not None
    assert mpc._usable_model_lead(None, 0) is None


class TestPlannerGate:
  @pytest.mark.parametrize("op_long", [True, False])
  def test_model_lead_only_with_openpilot_longitudinal(self, op_long, mocker):
    from openpilot.selfdrive.test.longitudinal_maneuvers.plant import Plant
    plant = Plant(lead_relevancy=True, speed=20., distance_lead=40.)
    plant.planner.CP.openpilotLongitudinalControl = op_long
    upd = mocker.patch.object(plant.planner.mpc, 'update', wraps=plant.planner.mpc.update)
    plant.step(20., 1.0, 25., model_lead=(np.full(6, 20.), np.zeros(6)))
    got = upd.call_args.kwargs['model_v2']
    assert (got is not None) == op_long


# commaai 783741475 + ab4d9a7b5 adversarial maneuvers: the model is WRONG (says the lead drives away); the car must not crash.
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
  for v0, d0, decel in ((20., 35., 3.), (30., 50., 3.5), (30., 80., 5.)):
    for model_a in (0., 2.):
      t_stop = 15. + v0 / decel
      out.append(Maneuver(f"following {v0:g}m/s, lead brakes -{decel:g}, model wrongly {model_a:+g}", duration=t_stop + 10.,
                          initial_speed=v0, cruise_values=[v0, v0, v0], initial_distance_lead=d0, speed_lead_values=[v0, v0, 0.],
                          breakpoints=[0., 15., t_stop], model_speed_lead_values=[v0, v0, v0 + model_a * (v0 / decel + 25.)],
                          model_breakpoints=[0., 15., t_stop + 25.], **kw))
  for v0, v_lead, d0 in ((10., 5., 12.), (20., 15., 21.), (30., 25., 30.)):
    out.append(Maneuver(f"slower cut-in ({v0:g} to {v_lead:g}m/s at {d0:g}m), model wrongly +4", duration=40., initial_speed=v0,
                        cruise_values=[v0, v0], initial_distance_lead=d0, speed_lead_values=[v_lead, v_lead], breakpoints=[0., 40.],
                        model_speed_lead_values=[v_lead, v_lead + 4. * 55.], model_breakpoints=[0., 55.], **kw))
  return out


@pytest.mark.parametrize("personality", [log.LongitudinalPersonality.relaxed, log.LongitudinalPersonality.standard,
                                         log.LongitudinalPersonality.aggressive])
def test_wrong_model_does_not_crash(personality, subtests):
  for man in adversarial_maneuvers(personality):
    with subtests.test(title=man.title):
      valid, logs = man.evaluate()
      assert valid, f"{man.title}: min gap {logs[:, 6].min():.2f} m"


def test_dt_matches_the_model_rate():
  assert DT_MDL == pytest.approx(0.05)  # the harness model accel is a backward difference over one model step
