"""truckradar2pnw: Ford's lead object (0x3D7) as one liveTracks point in the real RadarD, with a real SubMaster. It backs a
lead that the camera sees too; it never makes a lead alone; the camera lead takes over at once when it is gone."""
import pytest

from cereal import car, messaging
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls import radard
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
      lt.liveTracks.leadObjectLost = lost
      if points and not lost:
        pt = lt.liveTracks.init('points', 1)[0]
        pt.trackId, pt.dRel, pt.yRel, pt.vRel, pt.measured = 3, d, y, v - v_ego, True
      self.sm.update_msgs(self.t, [model.as_reader(), cs.as_reader(), lt.as_reader()])
      self.t += DT_MDL
      self.rd.update(self.sm, self.sm['liveTracks'])
    return self.rd.radar_state.leadOne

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
  assert lead.status and lead.radar and lead.dRel == pytest.approx(CAMERA_D + 1.0)
  assert lead.modelProb == pytest.approx(0.9)
  sent = dr.published()
  assert sent['radarStatePnw'].radarStatePnw.truckRadar == "used" and sent['radarState'].radarState.leadTwo.radar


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


@pytest.mark.parametrize("gone", [{"lost": True}, {"points": False}, {"y": 2.5}])
def test_after_the_radar_the_camera_lead_is_exactly_the_camera_only_lead(gone):
  """The filter of the camera lead runs on under the radar lead: no new start, no later braking after a switch."""
  a, b = Drive(), Drive()
  Params().put_bool("DisableTruckRadar", True)
  b.tick()                                       # b reads the toggle ON: camera only
  Params().put_bool("DisableTruckRadar", False)
  b.rd._truck_radar_read_t = 1e12
  a.tick()
  for i in range(40):                            # the camera lead brakes with 2 m/s2
    kw = {"camera_v": 18.0 - 0.1 * i, "v": 18.0 - 0.1 * i}
    assert a.tick(**kw).radar and not b.tick(**kw).radar
  assert a.tick(**{**kw, **gone}).to_dict() == b.tick(**{**kw, **gone}).to_dict()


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
