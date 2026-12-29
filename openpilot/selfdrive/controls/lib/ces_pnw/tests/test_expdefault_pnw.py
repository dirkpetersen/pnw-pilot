"""expdefault3pnw: with openpilot speed control a drive starts in Experimental, once per ignition; a tap holds for that drive."""
from types import SimpleNamespace as NS

import pytest

from openpilot.common.params import ParamKeyFlag, Params
from openpilot.selfdrive.controls.lib import pnw_vehicle as pv
from openpilot.selfdrive.controls.lib.ces_pnw import ces_pnw as m
from openpilot.selfdrive.controls.lib.ces_pnw import ces_pnw_constants as C
from openpilot.selfdrive.controls.lib.ces_pnw.tests.test_curvelead2pnw import FakeCP, _model
from openpilot.selfdrive.test.longitudinal_maneuvers.plant import Plant

TESLA, LIGHTNING = ("TESLA_MODEL_S_HW3", "tesla"), ("FORD_F_150_LIGHTNING_MK1", "ford")


@pytest.fixture
def params(tmp_path):
  p = Params(str(tmp_path))
  p.put("CESMode", C.CES_MODE_STANDARD, block=True)
  C._ces_mode_hold_st.clear()
  manager_start(p)
  return p


def manager_start(p):
  p.clear_all(ParamKeyFlag.CLEAR_ON_MANAGER_START)
  for k in p.all_keys():   # as manager_init: a default here would look like a tap
    default = p.get_default_value(k)
    if default is not None and p.get(k) is None:
      p.put(k, default, block=True)


def ignition_on(p):
  p.clear_all(ParamKeyFlag.CLEAR_ON_IGNITION_ON)


def tap(p, button):
  p.put("CESButtonState", button, block=True)


class Drive:
  """selfdrived's CESController of one drive, fed with an open road at 70 mph, where automatic is in Chill."""
  def __init__(self, monkeypatch, tmp_path, params, car=TESLA, op_long=True):
    monkeypatch.setattr(pv, "CURVE_CONFIG_PATH", str(tmp_path / "absent.json"))
    monkeypatch.setattr(pv, "RAIN_CONFIG_PATH", str(tmp_path / "absent-rain.json"))
    self.ces = m.CESController(FakeCP(*car, op_long), params=params)
    self.ces.mem_params = NS(get=lambda *a, **k: None, put=lambda *a, **k: None)
    self.ces._append_event = lambda rec: None
    self.icbm, self.brain = [], []
    monkeypatch.setattr(self.ces, "_icbm_step", lambda sig, active: self.icbm.append(active))
    monkeypatch.setattr(self.ces, "_curve_brain_step", lambda sig, now: self.brain.append(sig is not None))

  def step(self, ticks=1):
    """The answers of each tick. The params are read at the first one and then every 100."""
    v = 31.0
    orz, vx, px, ts = _model(v, 1e9, 0.0)
    model = NS(orientationRate=NS(z=orz, t=ts), velocity=NS(x=vx), position=NS(x=px), action=NS(shouldStop=False), meta=NS(laneChangeState=0))
    sm = {"radarState": NS(leadOne=NS(present=False, vLead=0.0, dRel=0.0, aLeadK=0.0, vLeadK=0.0)), "modelV2": model,
          "carControl": NS(orientationNED=[0.0, 0.0, 0.0]),
          "deviceMotion": NS(angularVelocityDevice=NS(x=0.0, y=0.0, z=0.0, valid=True)),
          "controlsState": NS(desiredCurvature=0.0, lateralControlState=NS(which=lambda: "angleState", angleState=NS(saturated=False)))}
    cs = NS(vEgo=v, aEgo=0.0, gasPressed=False, brakePressed=False, leftBlinker=False, rightBlinker=False, vCruise=112.0, standstill=False,
            steeringAngleDeg=0.0, steeringPressed=False, leftBlindspot=False, rightBlindspot=False,
            cruiseState=NS(speed=v, enabled=True), yawRate=0.0, steeringTorque=0.0)
    return [self.ces.experimental_request(cs, sm) for _ in range(ticks)]


@pytest.mark.parametrize("car", [TESLA, LIGHTNING])
def test_a_drive_starts_in_experimental_from_the_first_frame(monkeypatch, tmp_path, params, car):
  d = Drive(monkeypatch, tmp_path, params, car)
  assert all(d.step(250)) and d.ces._button == C.BTN_EXP
  assert params.get("CESButtonState") is None, "nobody writes the start value"


@pytest.mark.parametrize("button", [C.BTN_CES, C.BTN_CHILL])
def test_an_early_tap_counts_for_this_drive_and_not_for_the_next(monkeypatch, tmp_path, params, button):
  ignition_on(params)
  tap(params, button)   # before selfdrived runs
  assert not any(Drive(monkeypatch, tmp_path, params).step(250))
  assert not any(Drive(monkeypatch, tmp_path, params).step(250)), "openpilot restarted with the ignition on: the same drive"
  ignition_on(params)   # the comma stayed on
  assert all(Drive(monkeypatch, tmp_path, params).step())


def test_a_tap_while_driving_is_taken(monkeypatch, tmp_path, params):
  d = Drive(monkeypatch, tmp_path, params)
  assert all(d.step(100))
  tap(params, C.BTN_CHILL)
  assert not any(d.step(100))


def test_the_opt_out_starts_in_automatic_and_experimental_can_be_tapped(monkeypatch, tmp_path, params):
  params.put_bool("StartInAutomaticMode", True, block=True)
  d = Drive(monkeypatch, tmp_path, params)
  assert not any(d.step(100)) and d.ces._button == C.BTN_CES
  tap(params, C.BTN_EXP)
  assert all(d.step(100))


@pytest.mark.parametrize("left", [None, C.BTN_CES, C.BTN_EXP])   # EXP: openpilot speed control was switched off with the ignition on
@pytest.mark.parametrize("opt_out", [False, True])
def test_stock_acc_stays_in_automatic_and_icbm_runs(monkeypatch, tmp_path, params, left, opt_out):
  params.put_bool("StartInAutomaticMode", opt_out, block=True)
  if left is not None:
    tap(params, left)
  d = Drive(monkeypatch, tmp_path, params, LIGHTNING, op_long=False)
  assert not any(d.step(5))
  assert d.ces._button == C.BTN_CES and d.icbm == [True] * 5


def test_chill_still_stops_icbm_with_stock_acc(monkeypatch, tmp_path, params):
  tap(params, C.BTN_CHILL)
  d = Drive(monkeypatch, tmp_path, params, LIGHTNING, op_long=False)
  d.step(5)
  assert d.icbm == [False] * 5


def test_ces_off_requests_nothing(monkeypatch, tmp_path, params):
  params.put("CESMode", C.CES_MODE_OFF, block=True)
  assert not any(Drive(monkeypatch, tmp_path, params).step(5))


def test_the_curve_database_runs_in_forced_experimental(monkeypatch, tmp_path, params):
  d = Drive(monkeypatch, tmp_path, params)
  d.step(5)
  assert d.ces._curve_brain is not None and d.brain == [True] * 5


def test_the_status_in_forced_experimental_is_new_and_has_no_old_reason(monkeypatch, tmp_path, params):
  """The box shows CESStatus. The state machine of automatic stands still in forced Experimental, with the last status that it had."""
  clock = [5000.0]
  monkeypatch.setattr(m, "time", NS(monotonic=lambda: clock[0], time=lambda: clock[0]))
  tap(params, C.BTN_CES)
  d = Drive(monkeypatch, tmp_path, params)
  sent = []
  d.ces.mem_params.put = lambda k, v: sent.append(dict(v)) if k == "CESStatus" else None
  d.step()
  monkeypatch.setattr(d.ces._sm, "status", lambda: "stopLatch")
  tap(params, C.BTN_EXP)
  for _ in range(200):
    clock[0] += 0.01
    d.step()
  last = sent[-1]
  assert last["button"] == C.BTN_EXP and last["mode"] == "experimental" and last["reason"] == "chill"
  assert clock[0] - last["ts"] < 0.25 and last["vEgo"] == 31.0


@pytest.mark.parametrize("e2e", [False, True])
@pytest.mark.parametrize("source", ["vtsc", "speedadjust"])
def test_a_lowered_speed_holds_in_both_modes(monkeypatch, source, e2e):
  """VTSC (camera, map, curve DB) and the speed limit rules lower the MPC's cruise speed, and Experimental only takes a lower plan than that."""
  plant = Plant(speed=30.0, e2e=e2e)
  monkeypatch.setattr(getattr(plant.planner, source), "cap", lambda *a, **k: 20.0)
  for _ in range(int(40 * plant.rate)):
    plant.step(v_cruise=30.0)
  assert plant.speed == pytest.approx(20.0, abs=0.5)
