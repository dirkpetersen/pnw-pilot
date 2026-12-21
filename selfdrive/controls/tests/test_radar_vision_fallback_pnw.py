"""radarvision2pnw: a radar that reports a fault (e.g. sensorBlocked in snow) puts radard on vision-only leads until the
radar is healthy again for RADAR_RECOVER_S. canError does NOT (selfdrived disengages on it, as before).
Drives the real RadarD.update with a fake SubMaster: one model lead at 30 m and one radar point that matches it."""

import pytest

from cereal import car, log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls import radard
from openpilot.selfdrive.controls.radard import RADAR_RECOVER_S, RadarD, radar_fallback_reasons


class FakeSM(dict):
  def __init__(self):
    model = log.ModelDataV2.new_message()
    model.velocity.x = [20.0] * 33
    leads = model.init('leadsV3', 2)
    for ld in leads:
      ld.prob = 0.9
      ld.x, ld.y, ld.v, ld.a = [30.0] * 6, [0.0] * 6, [20.0] * 6, [0.0] * 6
      ld.xStd, ld.yStd, ld.vStd = [1.0] * 6, [1.0] * 6, [1.0] * 6
    super().__init__(modelV2=model.as_reader(), carState=car.CarState.new_message(vEgo=20.0).as_reader())
    self.seen = {'modelV2': True}
    self.logMonoTime = {'modelV2': 1, 'carState': 1, 'liveTracks': 1}
    self.recv_frame = {'carState': 0}

  def all_checks(self):
    return True


def radar_data(**errors):
  rr = car.RadarData.new_message()
  pt = rr.init('points', 1)[0]
  pt.trackId, pt.dRel, pt.yRel, pt.vRel, pt.measured = 7, 30.0 - radard.RADAR_TO_CAMERA, 0.0, 0.0, True
  for k, v in errors.items():
    setattr(rr.errors, k, v)
  return rr


@pytest.fixture
def rd():
  return RadarD()


def step(rd, sm, n=1, **errors):
  for _ in range(n):
    sm.recv_frame['carState'] += 1
    rd.update(sm, radar_data(**errors))
  return rd.radar_state.leadOne


def test_healthy_radar_uses_the_radar_track(rd):
  lead = step(rd, FakeSM(), 3)
  assert lead.status and lead.radar and lead.radarTrackId == 7
  assert not rd.vision_only


@pytest.mark.parametrize("flag", ["radarFault", "radarUnavailableTemporary", "wrongConfig"])
def test_a_faulted_radar_gives_a_vision_only_lead(rd, flag):
  sm = FakeSM()
  step(rd, sm, 3)
  lead = step(rd, sm, **{flag: True})
  assert rd.vision_only
  assert lead.status and not lead.radar and lead.radarTrackId == -1
  assert lead.dRel == pytest.approx(30.0 - radard.RADAR_TO_CAMERA)   # the model's lead, not dropped


def test_can_error_keeps_the_radar(rd):
  lead = step(rd, FakeSM(), 3, canError=True, radarFault=True)
  assert not rd.vision_only and lead.radar


def test_recovery_waits_for_the_debounce_and_a_flap_restarts_it(rd):
  sm = FakeSM()
  step(rd, sm, 5, radarFault=True)
  hold = int(round(RADAR_RECOVER_S / DT_MDL))
  assert not step(rd, sm, hold - 1).radar          # healthy, but still inside the hold
  assert not step(rd, sm, radarFault=True).radar    # flaps back: the hold starts over
  assert not step(rd, sm, hold - 1).radar
  lead = step(rd, sm)                                # a full RADAR_RECOVER_S healthy
  assert not rd.vision_only and lead.radar


def test_transitions_are_logged(rd, monkeypatch):
  events = []
  monkeypatch.setattr(radard.cloudlog, "event", lambda name, **kw: events.append((name, kw)))
  sm = FakeSM()
  step(rd, sm, 3, radarFault=True)
  step(rd, sm, int(round(RADAR_RECOVER_S / DT_MDL)))
  assert [(n, kw["on"]) for n, kw in events] == [("radar_vision_fallback", True), ("radar_vision_fallback", False)]
  assert events[0][1]["reasons"] == ["radarFault"]


def test_reasons_predicate():
  e = car.RadarData.Error
  assert radar_fallback_reasons(e.new_message()) == []
  assert radar_fallback_reasons(e.new_message(radarFault=True, radarUnavailableTemporary=True)) == \
    ["radarFault", "radarUnavailableTemporary"]
  assert radar_fallback_reasons(e.new_message(canError=True, radarFault=True)) == []
