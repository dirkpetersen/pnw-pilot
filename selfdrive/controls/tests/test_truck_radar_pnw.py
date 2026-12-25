"""truckradar2pnw: Ford's lead object (0x3D7) as one liveTracks point in the real RadarD, with a real SubMaster. radarState stays
camera only; the truck leads carry the object where it is the camera's lead, for the planner's second plan."""
from types import SimpleNamespace

import numpy as np
import pytest

from cereal import car, messaging
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls import radard
from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc
from openpilot.selfdrive.controls.lib.pnw_vehicle import PnwVehicle
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA, RadarD

CAMERA_D = 40.0


class Drive:
  def __init__(self, truck_radar=True):
    self.sm = messaging.SubMaster(['modelV2', 'carState', 'liveTracks'], poll='modelV2')
    self.rd, self.t = RadarD(0.0, truck_radar), 1.0

  def tick(self, n=1, d=CAMERA_D + 1.0, y=0.0, v=18.0, points=True, lost=False, v_ego=20.0, camera_v=18.0, camera_d=CAMERA_D, prob=0.9):
    for _ in range(n):
      model = messaging.new_message('modelV2', valid=True)
      model.modelV2.velocity.x = [v_ego] * 33
      for ld in model.modelV2.init('leadsV3', 2):
        ld.prob = prob
        ld.x, ld.y, ld.v, ld.a = [camera_d + RADAR_TO_CAMERA] * 6, [0.0] * 6, [camera_v] * 6, [0.0] * 6
        ld.xStd, ld.yStd, ld.vStd = [1.0] * 6, [1.0] * 6, [1.0] * 6
      cs = messaging.new_message('carState', valid=True)
      cs.carState.vEgo = v_ego
      lt = messaging.new_message('liveTracks', valid=True)   # card: no error flag -> valid, also when the message is lost
      if lost:
        lt.liveTracks.init('points', 1)[0].measured = False   # what opendbc's LeadObjectRadar sends, all other fields 0
      elif points:
        pt = lt.liveTracks.init('points', 1)[0]
        pt.trackId, pt.dRel, pt.yRel, pt.vRel, pt.measured = 3, d, y, v - v_ego, True
      self.sm.update_msgs(self.t, [model.as_reader(), cs.as_reader(), lt.as_reader()])
      self.t += DT_MDL
      self.rd.update(self.sm, self.sm['liveTracks'])
    return SimpleNamespace(**self.rd.truck_leads[0]) if self.rd.truck_radar else self.rd.radar_state.leadOne

  def published(self):
    sent = {}
    self.rd.publish(type("PM", (), {"send": lambda _, s, m: sent.update({s: m})})())
    return sent


@pytest.fixture(autouse=True)
def toggle():
  Params().put_bool("DisableTruckRadar", False)
  yield
  Params().put_bool("DisableTruckRadar", False)


def test_the_radar_object_backs_the_camera_lead():
  dr = Drive()
  lead = dr.tick(3)
  assert lead.status and lead.radar and lead.modelProb == pytest.approx(0.9)
  sent = dr.published()
  pnw = sent['radarStatePnw'].radarStatePnw
  assert pnw.truckRadar == "used" and [ld.radar for ld in pnw.truckLeads] == [True, True]


def test_radar_state_stays_exactly_the_camera_only_state():
  a, b = Drive(), Drive(truck_radar=False)
  for i in range(60):
    kw = {"camera_v": 18.0 - 0.1 * i, "v": 17.0 - 0.1 * i, "v_ego": 20.0 - 0.3 * i}
    a.tick(**kw)
    b.tick(points=False, **kw)
    assert a.rd.radar_state.leadOne.to_dict() == b.rd.radar_state.leadOne.to_dict()
    assert a.rd.radar_state.leadTwo.to_dict() == b.rd.radar_state.leadTwo.to_dict()


def test_the_radar_lead_keeps_the_slow_part_of_the_cameras_caution():
  """Never nearer to the car ahead than with the camera, over time; camera noise is gone; a braking lead comes at once."""
  dr = Drive()
  first = dr.tick(d=CAMERA_D + 2.0, v=19.0)
  assert (first.dRel, first.vLead) == (pytest.approx(CAMERA_D), pytest.approx(18.0, abs=0.05))   # starts at the camera lead: no step
  noisy = [dr.tick(d=CAMERA_D + 2.0, v=19.0, camera_v=18.0 + s, camera_d=CAMERA_D + s) for s in (1.0, -1.0) * 50]
  assert np.ptp([ld.dRel for ld in noisy[20:]]) < 0.1 and np.mean([ld.dRel for ld in noisy[20:]]) == pytest.approx(CAMERA_D, abs=0.1)
  before = noisy[-1].vLead
  assert dr.tick(d=CAMERA_D + 2.0, v=17.0).vLead == pytest.approx(before - 2.0, abs=0.1)


def test_a_nearer_slower_object_is_taken_over_smoothly_from_the_camera_lead():
  dr = Drive()
  first = dr.tick(d=CAMERA_D - 3.0, v=16.0)
  assert (first.dRel, first.vLead) == (pytest.approx(CAMERA_D, abs=0.2), pytest.approx(18.0, abs=0.2))   # no step
  lead = dr.tick(120, d=CAMERA_D - 3.0, v=16.0)
  assert (lead.dRel, lead.vLead) == (pytest.approx(CAMERA_D - 3.0, abs=0.05), pytest.approx(16.0, abs=0.05))


def test_a_new_object_that_reads_zero_speed_first_never_makes_the_lead_faster_than_the_camera():
  """0x3D7 has no opening speed: the speed of a new object starts at 0 when the car ahead pulls away from a stop."""
  dr = Drive()
  first = dr.tick(v=0.0, v_ego=0.5, camera_v=1.5)
  assert first.vLead == pytest.approx(1.5, abs=0.15)
  assert dr.tick(v=1.6, v_ego=0.5, camera_v=1.6).vLead <= 1.65


@pytest.mark.parametrize("kw", [
  {"y": 2.5},                       # beside the lane of the camera lead
  {"d": CAMERA_D * 0.7},            # another distance
  {"v": 0.0, "camera_v": 8.0},      # a standing thing for a moving camera lead: the false brake of 12-09
  {"d": CAMERA_D + 4.5},            # the next car: it must not hide a car that cuts in (09-24 18:52)
])
def test_an_object_that_is_not_the_camera_lead_is_not_used(kw):
  dr = Drive()
  lead = dr.tick(3, **kw)
  assert lead.status and not lead.radar and lead.dRel == pytest.approx(CAMERA_D)
  assert dr.rd.truck_radar_state == "notCamera"


def test_a_standing_car_that_the_camera_sees_standing_is_used():
  assert Drive().tick(3, v=0.2, camera_v=2.0).radar


@pytest.mark.parametrize("v_ego", [3.0, 20.0])
def test_a_radar_object_never_makes_a_lead_alone(v_ego):
  """radard's rule under 4 m/s (any radar point ahead within 25 m) stays for the other cars only."""
  kw = {"prob": 0.1, "d": 8.0, "v": 0.0, "v_ego": v_ego}
  assert not Drive().tick(40, **kw).status
  if v_ego < 4.0:
    assert Drive(truck_radar=False).tick(40, **kw).status


@pytest.mark.parametrize("gone, state", [({"lost": True}, "lost"), ({"points": False}, "noObject")])
def test_the_camera_lead_takes_over_in_the_same_tick(gone, state):
  dr = Drive()
  assert dr.tick(20).radar
  lead = dr.tick(**gone)
  assert lead.status and not lead.radar and lead.dRel == pytest.approx(CAMERA_D)
  sent = dr.published()
  assert sent['radarStatePnw'].radarStatePnw.truckRadar == state
  assert sent['radarState'].valid and not sent['radarStatePnw'].radarStatePnw.visionOnly   # no commIssue, no radar alert
  assert dr.tick().radar


def test_the_radar_corrects_the_distance_and_the_speed_of_the_camera():
  assert Drive().tick(3, d=CAMERA_D - 8.0, v=24.0).radar      # nearer: it cannot hide the camera lead
  assert Drive().tick(3, d=CAMERA_D + 3.5, v=24.0).radar


def test_distance_noise_of_the_camera_does_not_switch_the_lead():
  dr = Drive()
  dr.tick(3)
  assert dr.tick(d=CAMERA_D + 5.0).radar         # in use: 15 %
  assert not dr.tick(d=CAMERA_D + 7.0).radar     # a car cuts in: the camera lead, at once
  assert not dr.tick(d=CAMERA_D + 5.0).radar     # not in use: 10 %
  assert dr.tick(d=CAMERA_D + 3.5).radar


def test_the_lost_marker_is_never_a_track():
  dr = Drive()
  lead = dr.tick(5, lost=True, camera_d=1.0, v_ego=2.0, camera_v=2.0)   # the marker has distance 0: it must not pass for a near car
  assert not dr.rd.tracks and not lead.radar and dr.rd.truck_radar_state == "lost"


def test_an_object_at_a_lead_the_camera_is_not_sure_of_makes_no_lead():
  lead = Drive().tick(20, prob=0.1)
  assert not lead.status and not lead.radar


def test_the_toggle_works_without_a_restart(monkeypatch):
  clock = [100.0]
  monkeypatch.setattr(radard.time, "monotonic", lambda: clock[0])
  assert Params().get_default_value("DisableTruckRadar") is False
  dr = Drive()
  assert dr.tick(3).radar
  Params().put_bool("DisableTruckRadar", True)
  clock[0] += 1.1
  assert not dr.tick().radar and dr.rd.truck_radar_state == "off"
  Params().put_bool("DisableTruckRadar", False)
  clock[0] += 1.1
  assert dr.tick().radar


@pytest.mark.parametrize("last", [False, True])
def test_an_unreadable_toggle_keeps_the_last_value_and_is_logged(monkeypatch, last):
  clock, logged = [100.0], []
  monkeypatch.setattr(radard.time, "monotonic", lambda: clock[0])
  monkeypatch.setattr(radard.cloudlog, "exception", logged.append)
  Params().put_bool("DisableTruckRadar", last)
  dr = Drive()
  dr.tick()
  monkeypatch.setattr(dr.rd, "_params", type("P", (), {"get": lambda *a: None})())
  for _ in range(30):
    clock[0] += 1.1
    assert dr.tick().radar is not last
  assert len(logged) == 1 and "DisableTruckRadar" in logged[0]


def test_other_cars_read_no_toggle_and_publish_no_state():
  dr = Drive(truck_radar=False)
  assert dr.rd._params is None
  assert dr.tick(3, y=2.5).radar                 # the Tesla's match is unchanged: no side check
  assert dr.published()['radarStatePnw'].radarStatePnw.truckRadar == ""


@pytest.mark.parametrize("fp, brand, op_long, want", [
  ("FORD_F_150_LIGHTNING_MK1", "ford", True, True), ("FORD_F_150_LIGHTNING_MK1", "ford", False, False),
  ("FORD_F_150_MK14", "ford", True, False), ("TESLA_MODEL_S_HW3", "tesla", True, False)])
def test_capability_is_the_same_in_both_layers(fp, brand, op_long, want):
  from opendbc.car.pnw_vehicle import PnwVehicle as OpendbcPnwVehicle
  cp = car.CarParams.new_message(carFingerprint=fp, brand=brand, openpilotLongitudinalControl=op_long)
  assert PnwVehicle(cp).truck_radar is want and OpendbcPnwVehicle(cp).truck_radar is want


class TestTwoPlans:
  """The plan with the truck radar against the plan of a planner without it, on the same messages."""
  def drive(self, camera_d, camera_v, radar_d, radar_v, v_ego=25.0, n=80, state="used", alive=True, op_long=True, control="pid"):
    cp = car.CarParams.new_message(carFingerprint="FORD_F_150_LIGHTNING_MK1", brand="ford", openpilotLongitudinalControl=op_long,
                                   steerRatio=17.0, wheelbase=3.69, mass=2948.0, radarUnavailable=True)
    def lead(d, v):
      return {"status": True, "dRel": d, "vRel": v - v_ego, "vLead": v, "aLeadTau": 0.3, "modelProb": 0.95}
    planners = {q: lp.LongitudinalPlanner(cp.as_reader(), init_v=v_ego) for q in ("today", "new")}
    if planners["today"].truck_radar is not None:
      planners["today"].truck_radar = None
    out = []
    for _ in range(n):
      class SM(dict):
        logMonoTime = dict.fromkeys(("modelV2", "radarState"), 1)
        frame = 1
      sm = SM({k: getattr(messaging.new_message(k), k) for k in
               ("carControl", "carState", "controlsState", "liveParameters", "radarState", "modelV2", "selfdriveState", "mapdOut", "radarStatePnw")})
      sm.alive = dict.fromkeys(sm, True) | {"mapdOut": False, "radarStatePnw": alive}
      sm.valid = dict.fromkeys(sm, True)
      sm.updated, sm.recv_frame = dict.fromkeys(sm, True), dict.fromkeys(sm, 1)
      sm["carState"].vEgo, sm["carState"].vCruise = v_ego, 120.0
      sm["controlsState"].longControlState = control
      sm["modelV2"].meta.disengagePredictions.gasPressProbs = [1.0] * 6
      sm["radarState"].leadOne = sm["radarState"].leadTwo = lead(camera_d, camera_v)
      sm["radarStatePnw"].truckRadar = state
      sm["radarStatePnw"].truckLeads = [lead(radar_d, radar_v) | {"radar": True}] * 2
      for p in planners.values():
        p.update(sm)
      out.append((planners["today"].output_a_target, planners["new"].output_a_target))
    return np.array(out), planners["new"]

  def test_firm_camera_braking_is_never_later_or_weaker(self):
    a, _ = self.drive(35.0, 18.0, 45.0, 25.0)
    firm = a[:, 0] < lp.CAMERA_WINS[1]
    assert firm.sum() > 20 and (a[firm, 1] <= a[firm, 0]).all()

  def test_a_harder_radar_brakes_harder(self):
    a, _ = self.drive(60.0, 24.0, 40.0, 19.0)
    assert a[:, 1].min() < a[:, 0].min() - 0.3

  def test_a_harder_radar_brakes_harder_also_while_the_camera_brakes_firmly(self):
    a, _ = self.drive(45.0, 20.0, 40.0, 17.0)
    firm = a[:, 0] < lp.CAMERA_WINS[1]
    assert firm.sum() > 20 and a[:, 1].min() < a[:, 0].min() - 0.3

  def test_the_second_plan_does_not_wind_up_while_openpilot_does_not_control_the_speed(self):
    _, planner = self.drive(20.0, 10.0, 20.0, 10.0, control="off")
    assert planner.truck_radar.a == pytest.approx(planner.a_desired, abs=1e-3)

  def test_light_camera_braking_follows_the_radar(self):
    a, _ = self.drive(45.0, 24.2, 47.0, 25.0)
    assert lp.CAMERA_WINS[1] < a[:, 0].min() < -0.03 and a[-1, 1] > a[-1, 0] + 0.03

  @pytest.mark.parametrize("kw", [{"state": "off"}, {"alive": False}])
  def test_without_the_radar_the_plan_is_exactly_todays(self, kw, monkeypatch):
    logged = []
    monkeypatch.setattr(lp.cloudlog, "error", lambda m, *a, **k: logged.append(m))
    a, _ = self.drive(45.0, 24.0, 20.0, 15.0, **kw)
    assert (a[:, 0] == a[:, 1]).all()
    assert len([m for m in logged if "radarStatePnw" in m]) == (0 if "state" in kw else 1)

  @pytest.mark.parametrize("failure", ["solver", "nan"])
  def test_a_failed_second_solve_gives_exactly_todays_plan_is_logged_and_recovers(self, failure, monkeypatch):
    logged, real, n = [], LongitudinalMpc.run, [0]
    monkeypatch.setattr(lp.cloudlog, "error", lambda m, *a, **k: logged.append(m))
    def run(mpc):
      real(mpc)
      if getattr(mpc, "second", False):
        n[0] += 1
        if n[0] <= 40:
          if failure == "solver":
            mpc.reset()   # what run() does when solution_status is not 0
          else:
            mpc.a_solution[:] = np.nan
    monkeypatch.setattr(LongitudinalMpc, "run", run)
    init = lp.TruckRadarPlan.__init__
    monkeypatch.setattr(lp.TruckRadarPlan, "__init__", lambda plan, *a: (init(plan, *a), setattr(plan.mpc, "second", True))[0])
    a, _ = self.drive(60.0, 24.0, 40.0, 19.0)
    assert (a[:40, 0] == a[:40, 1]).all()
    assert len([m for m in logged if "second plan failed" in m]) == 1
    assert np.isfinite(a).all() and a[60:, 1].min() < a[60:, 0].min() - 0.3   # the radar plan works again

  def test_stock_acc_has_no_second_plan(self):
    assert self.drive(45.0, 24.0, 20.0, 15.0, n=1, op_long=False)[1].truck_radar is None
