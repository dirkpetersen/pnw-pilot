"""wheelnoise2pnw: the smoothed P term of longcontrol on the Lightning (docs/pnw/WHEELNOISE2PNW.md)."""
import collections
import json
import time
from types import SimpleNamespace as NS

import numpy as np
import pytest

from opendbc.car.car_helpers import interfaces
from openpilot.common.params import Params
from openpilot.common.pid import PIDController
from openpilot.common.realtime import DT_CTRL, DT_MDL
from openpilot.selfdrive.controls import controlsd
from openpilot.selfdrive.controls.lib import longcontrol as L
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.lib.tests.test_coopsteer_pnw import _ces_cls, _stub_after_read_map
from openpilot.selfdrive.test.longitudinal_maneuvers import maneuver
from openpilot.selfdrive.test.longitudinal_maneuvers.plant import Plant

LIGHTNING, MACH_E, TESLA = "FORD_F_150_LIGHTNING_MK1", "FORD_MUSTANG_MACH_E_MK1", "TESLA_MODEL_S_HW3"
LIM = (-3.5, 2.0)


def make_cp(car=LIGHTNING, op_long=True):
  cp = interfaces[car].get_non_essential_params(car)
  cp.openpilotLongitudinalControl = op_long
  return cp


def cs(a_ego, v=20., standstill=False):
  return NS(vEgo=v, aEgo=a_ego, brakePressed=False, cruiseState=NS(standstill=standstill))


def signals(n=3000, seed=0):
  """plan and aEgo: the plan goes over the whole range, aEgo follows it 0.2 s late with the ripple of the truck (0.25 m/s^2)"""
  rng = np.random.default_rng(seed)
  plan = np.interp(np.arange(n), np.arange(0, n, 100), rng.uniform(-1.5, 1., n // 100))
  return plan, np.roll(plan, 20) + rng.normal(0., 0.25, n)


class Today:
  """P, I and feedforward as they were before wheelnoise2pnw, in the pid state"""
  def __init__(self, cp):
    t = cp.longitudinalTuning
    self.pid = PIDController((t.kpBP, t.kpV), (t.kiBP, t.kiV), rate=1 / DT_CTRL, neg_limit=LIM[0], pos_limit=LIM[1])

  def update(self, a_target, a_ego, v=20.):
    return self.pid.update(a_target - a_ego, speed=v, feedforward=a_target)


def run(lc, plan, a_ego):
  return np.array([lc.update(True, cs(a), p, False, LIM) for p, a in zip(plan, a_ego, strict=True)])


@pytest.mark.parametrize("car,op_long", [(TESLA, True), (MACH_E, True), (LIGHTNING, False)])
def test_other_cars_are_bit_identical(car, op_long):
  cp, (plan, a_ego) = make_cp(car, op_long), signals()
  lc, today = LongControl(cp), Today(cp)
  assert not lc.smooth_p
  assert np.array_equal(run(lc, plan, a_ego), [today.update(p, a) for p, a in zip(plan, a_ego, strict=True)])
  assert lc.error_lp is None


def test_the_lightning_without_kp_does_not_run_the_filter():
  cp = make_cp()
  cp.longitudinalTuning.kpV = [0.]
  assert LongControl(make_cp()).smooth_p and not LongControl(cp).smooth_p


def test_toggle_on_is_bit_identical_to_today():
  cp, (plan, a_ego) = make_cp(), signals()
  lc, today = LongControl(cp), Today(cp)
  lc.smooth_p_on, lc.smooth_p_mix = False, 0.
  assert np.array_equal(run(lc, plan, a_ego), [today.update(p, a) for p, a in zip(plan, a_ego, strict=True)])
  assert lc.error_lp is not None, "the filter keeps running, so that the toggle switches without a step"


def test_braking_is_bit_identical_to_today_with_the_same_i_and_nothing_else_changes():
  """every frame against today's controller with the same I before it: equal at a_target <= -0.5, filtered P above -0.2, blend between"""
  cp, (plan, a_ego) = make_cp(), signals(20000)
  lc, today = LongControl(cp), Today(cp)
  lp, kp, n = None, cp.longitudinalTuning.kpV[0], collections.Counter()
  for p, a in zip(plan, a_ego, strict=True):
    today.pid.i = lc.pid.i
    want = today.update(p, a)
    got = lc.update(True, cs(a), p, False, LIM)
    e = p - a
    lp = e if lp is None else lp + (e - lp) * DT_CTRL / (0.5 + DT_CTRL)
    if p <= -0.5:
      assert got == want and lc.pid.p == today.pid.p and lc.pid.i == today.pid.i
      n['brake'] += 1
    else:
      share = min((p + 0.5) / 0.3, 1.)
      assert got == pytest.approx(want + kp * share * (lp - e), abs=1e-9)
      assert lc.pid.p == pytest.approx(kp * (e + share * (lp - e)), abs=1e-9)
      n['full' if share == 1. else 'blend'] += 1
    assert lc.pid.i == pytest.approx(today.pid.i, abs=1e-12) and lc.pid.f == p and lc.p_raw == today.pid.p
  assert min(n['brake'], n['blend'], n['full']) > 1000


def test_the_anti_windup_sees_the_real_command():
  """at the limit the I term must not grow: the command is clipped with the P in use, not with today's"""
  lc = LongControl(make_cp())
  run(lc, [1.9] * 100, [1.0] * 100)   # filtered error 0.9
  i = lc.pid.i
  assert lc.update(True, cs(1.89), 1.9, False, LIM) == LIM[1]   # today's P is about 0, the P in use 0.18
  assert lc.pid.i == i


def test_emergency_is_not_one_frame_later():
  cp = make_cp()
  lc, today = LongControl(cp), Today(cp)
  run(lc, [0.5] * 300, [0.5 + 0.3 * np.sin(k / 5) for k in range(300)])
  today.pid.i = lc.pid.i
  assert abs(0.2 * (lc.error_lp - 3.5)) > 0.5, "the filter alone would hold back much of the P"
  assert lc.update(True, cs(0.5), -3., False, LIM) == today.update(-3., 0.5) == LIM[0]
  lc.reset(), run(lc, [0.5] * 300, [0.2] * 300)
  today.pid.i = lc.pid.i
  assert lc.update(True, cs(0.5), -1.5, False, LIM) == today.update(-1.5, 0.5) > LIM[0], "and not hidden by the limit"


def test_no_step_at_each_entry_into_pid():
  cp = make_cp()
  cp.startingState = True
  for before in (LongCtrlState.off, LongCtrlState.stopping, LongCtrlState.starting):
    lc = LongControl(cp)
    run(lc, [1.] * 200, [0.] * 200)   # an old error in the filter
    if before == LongCtrlState.off:
      lc.update(False, cs(0.), 1., False, LIM)
      cp.startingState = False
    elif before == LongCtrlState.stopping:
      lc.update(True, cs(0.), 1., True, LIM)
      cp.startingState = False
    else:
      cp.startingState = True
      lc.update(True, cs(0.), 1., True, LIM)
      lc.update(True, cs(0., v=0.), 1., False, LIM)
    assert lc.long_control_state == before and lc.error_lp is None
    today = Today(cp)
    assert lc.update(True, cs(0.7), 0.1, False, LIM) == today.update(0.1, 0.7)
    assert lc.long_control_state == LongCtrlState.pid and lc.error_lp == pytest.approx(-0.6)


def test_reset_from_controlsd_resets_the_filter():
  lc = LongControl(make_cp())
  run(lc, [1.] * 50, [0.] * 50)
  lc.reset()
  assert lc.error_lp is None and lc.p_raw == 0.


@pytest.mark.parametrize("bad", [float('nan'), float('inf')])
@pytest.mark.parametrize("which", ["a_target", "aEgo"])
def test_a_value_that_is_not_finite_does_not_stay_in_the_filter(monkeypatch, bad, which):
  logged = []
  monkeypatch.setattr(L.cloudlog, "error", logged.append)
  lc = LongControl(make_cp())
  for episode in (1, 2):
    run(lc, [0.5] * 100, [0.] * 100)
    for _ in range(5):
      lc.update(True, cs(bad if which == "aEgo" else 0.), bad if which == "a_target" else 0.5, False, LIM)
      assert lc.error_lp is None
    assert len(logged) == episode, "once per episode"
    lc.update(True, cs(0.3), 0.5, False, LIM)
    assert lc.error_lp == pytest.approx(0.2) and lc.pid.p == pytest.approx(0.04)
  assert "wheelnoise2pnw" in logged[0]


def test_the_toggle_switches_without_a_step():
  """a constant difference between the filtered and the present error (0.25 m/s^2 of P): the command moves over 1 s"""
  lc = LongControl(make_cp())
  run(lc, [0.] * 10, [0.] * 10)
  for on, end in ((False, 0.), (True, 1.), (False, 0.)):
    lc.smooth_p_on = on
    deltas = []
    for _ in range(100):
      lc.error_lp = 1.25   # hold the filter
      lc.update(True, cs(0.), 0., False, LIM)
      deltas.append(lc.pid.p - lc.p_raw)
    assert np.abs(np.diff(deltas)).max() < 0.003 and lc.smooth_p_mix == pytest.approx(end)
    assert abs(deltas[50] - deltas[0]) > 0.1


# ---- closed loop -------------------------------------------------------------------------------------------------------------------

class TruckPlanner:
  """The real planner, then the real LongControl at 100 Hz and the truck (0.2 s delay, gain 0.98, noise on aEgo). For Plant this is
  the planner: Plant takes output_a_target as the acceleration of the car."""
  def __init__(self, v0, smooth, noise, seed):
    self.p, self.lc = LongitudinalPlanner(make_cp(), init_v=v0), LongControl(make_cp())
    self.lc.smooth_p_on, self.lc.smooth_p_mix = smooth, float(smooth)
    self.rng, self.noise = np.random.default_rng(seed), noise
    self.queue = collections.deque([0.] * 20, maxlen=20)
    self.a, self.output_a_target, self.output_should_stop, self.fcw = 0., 0., False, False

  def update(self, sm):
    sm['carState'].aEgo = float(self.a + self.rng.normal(0., self.noise))
    self.p.update(sm)
    accel = []
    for k in range(round(DT_MDL / DT_CTRL)):
      self.a = 0.98 * self.queue[0]
      accel.append(self.a)
      v = max(0., sm['carState'].vEgo + self.a * k * DT_CTRL)
      self.queue.append(self.lc.update(True, cs(self.a + self.rng.normal(0., self.noise), v), self.p.output_a_target,
                                       self.p.output_should_stop, LIM))
    self.output_a_target = float(np.mean(accel))


def drive(monkeypatch, smooth, noise, decel, seed=0):
  class TruckPlant(Plant):
    def __init__(self, *a, **k):
      super().__init__(*a, **k)
      self.planner = TruckPlanner(self.speed, smooth, noise, seed)
  monkeypatch.setattr(maneuver, "Plant", TruckPlant)
  man = maneuver.Maneuver("lead brakes hard", duration=25. + 20. / decel, initial_speed=20., lead_relevancy=True, initial_distance_lead=35.,
                          speed_lead_values=[20., 20., 0.], breakpoints=[0., 10., 10. + 20. / decel])
  valid, out = man.evaluate()
  assert valid and out[-1, 3] < 0.1, "stopped without a crash"
  return out


@pytest.mark.parametrize("decel", [3., 5.])
@pytest.mark.parametrize("noise", [0., 0.27])
def test_a_lead_that_brakes_hard_stops_the_truck_at_the_same_distance(monkeypatch, decel, noise):
  today, smooth = drive(monkeypatch, False, noise, decel), drive(monkeypatch, True, noise, decel)
  print(f"decel {decel} noise {noise}: gap at the stop {today[-1, 6]:.3f} / {smooth[-1, 6]:.3f} m, smallest {today[:, 6].min():.3f} / {smooth[:, 6].min():.3f}")
  assert not np.array_equal(today, smooth)
  assert smooth[-1, 6] == pytest.approx(today[-1, 6], abs=0.1)
  assert smooth[:, 6].min() > today[:, 6].min() - 0.1


def test_the_smoothing_makes_the_command_calmer_in_closed_loop():
  """a steady plan with the noise of the truck: at least 40 % less ripple in the command"""
  ripple = []
  for smooth in (False, True):
    lc, rng, queue = LongControl(make_cp()), np.random.default_rng(1), collections.deque([0.] * 20, maxlen=20)
    lc.smooth_p_on, lc.smooth_p_mix = smooth, float(smooth)
    cmd = []
    for w in np.convolve(rng.normal(0., 1., 6000), np.ones(20) / 20, 'same') * 1.2:   # 0.27 m/s^2 rms, slow like the real one
      queue.append(lc.update(True, cs(0.98 * queue[0] + w), 0., False, LIM))
      cmd.append(queue[-1])
    ripple.append(np.std((cmd - np.convolve(cmd, np.ones(150) / 150, 'same'))[500:-500]))   # shorter than 1.5 s
  assert ripple[1] < 0.6 * ripple[0]


# ---- toggle and telemetry -----------------------------------------------------------------------------------------------------------

def make_controls(params):
  c = object.__new__(controlsd.Controls)
  c.params, c.LoC, c._smooth_p_frame, c._smooth_p_err_logged = params, LongControl(make_cp()), 0, False
  return c


def test_controlsd_reads_the_toggle_live_at_1_hz():
  params, reads = Params(), []
  assert params.get("DisableSmoothSpeedControl", return_default=True) is False, "default: the smoothing runs"
  c = make_controls(NS(get=lambda *a, **k: (reads.append(a), params.get(*a, **k))[1]))
  for value in (True, False):
    params.put_bool("DisableSmoothSpeedControl", value)
    for _ in range(100):
      c._read_smooth_p_on()
    assert c.LoC.smooth_p_on is not value
  assert len(reads) == 2


def test_an_unreadable_toggle_keeps_the_last_value_and_says_so_once(monkeypatch):
  logged = []
  monkeypatch.setattr(controlsd.cloudlog, "exception", logged.append)
  value = {"v": None}
  c = make_controls(NS(get=lambda *a, **k: value["v"]))
  for v, on, n in ((None, True, 1), (True, False, 1), (None, False, 2), (None, False, 2)):
    value["v"] = v
    for _ in range(100):
      c._read_smooth_p_on()
    assert c.LoC.smooth_p_on is on and len(logged) == n


@pytest.mark.parametrize("broken", ["missing", "empty"])
def test_a_missing_or_empty_toggle_file_keeps_the_choice_of_the_driver(monkeypatch, broken):
  """with the real Params: the registered default must not switch the smoothing on again"""
  logged, params = [], Params()
  monkeypatch.setattr(controlsd.cloudlog, "exception", logged.append)
  params.put_bool("DisableSmoothSpeedControl", True)
  c = make_controls(params)
  c._read_smooth_p_on()
  assert c.LoC.smooth_p_on is False and not logged
  if broken == "missing":
    params.remove("DisableSmoothSpeedControl")
  else:
    open(params.get_param_path("DisableSmoothSpeedControl"), "w").close()
  for _ in range(300):
    c._read_smooth_p_on()
  assert c.LoC.smooth_p_on is False and len(logged) == 1


@pytest.mark.parametrize("a_target,a_ego", [(float('nan'), 0.), (0.5, float('inf')), (0.5, float('-inf'))])
def test_the_telemetry_is_valid_json_with_a_value_that_is_not_finite(a_target, a_ego):
  lc = LongControl(make_cp())
  lc.update(True, cs(0.), 0.5, False, LIM)
  assert json.loads(json.dumps(lc.smooth_p_tele(), allow_nan=False))["lpRaw"] == pytest.approx(0.1)
  lc.update(True, cs(a_ego), a_target, False, LIM)
  tele = json.loads(json.dumps(lc.smooth_p_tele(), allow_nan=False))
  assert tele["lpRaw"] is None and tele["lpUsed"] is None and tele["lpOn"] is True


def test_the_stamp_is_never_in_the_future():
  lc = LongControl(make_cp())
  for _ in range(5000):
    mono = json.loads(json.dumps(lc.smooth_p_tele()))["lpMono"]
    assert 0. <= time.monotonic() - mono < 1.


def test_the_toggle_acts_at_once_while_the_controller_is_off():
  lc = LongControl(make_cp())
  for on in (False, True):
    lc.smooth_p_on = on
    lc.update(False, cs(0.), 0., False, LIM)
    assert lc.smooth_p_mix == float(on)


def test_toggle_state_and_both_p_reach_ces_events():
  """through the real _read_map; both records take the whole fragment"""
  tele = {"lpOn": True, "lpRaw": -0.0612, "lpUsed": 0.0123}
  g = _stub_after_read_map(json.loads(json.dumps({"angErr": 0., **tele})))
  assert g._long_p_tele == tele
  assert _stub_after_read_map({"angErr": 0.})._long_p_tele == dict.fromkeys(tele), "another car: None, not 0"
  import inspect
  assert '"_long_p_tele"' in inspect.getsource(_ces_cls()._event_record) and '"_long_p_tele"' in inspect.getsource(_ces_cls()._steer_log_step)
  assert set(LongControl(make_cp()).smooth_p_tele()) == set(tele) | {"lpMono"}, "the names that controlsd writes"
  src = inspect.getsource(controlsd.Controls.state_control)
  assert src.index("self._read_smooth_p_on()") < src.index("self.LoC.update(")
  assert src.index("steer_limit_status.update(self.LoC.smooth_p_tele())") < src.index('put_nonblocking("SteerLimitStatus"')
