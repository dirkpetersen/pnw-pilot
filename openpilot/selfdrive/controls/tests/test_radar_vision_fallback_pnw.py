"""radarvision2pnw: a radar that reports a fault (e.g. sensorBlocked in snow) puts radard on vision-only leads until the
radar is healthy again for RADAR_RECOVER_S. canError does NOT (selfdrived disengages on it, as before).
Drives the real RadarD.update with a REAL SubMaster (real alive/freq/valid checks), fed radarTracks exactly as card.py
builds it (valid = no error flag), one model lead at 30 m and one radar point that matches it."""
import numpy as np
import pytest

from opendbc.car.structs import car
from openpilot.cereal import log, messaging
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls import radard
from openpilot.selfdrive.controls.radard import RADAR_RECOVER_S, RadarD, radar_fallback_reasons

HOLD = int(round(RADAR_RECOVER_S / DT_MDL))


class Feed:
  """One radard tick = one modelV2 + carState + radarTracks, 50 ms apart, through SubMaster.update_msgs."""
  def __init__(self):
    self.sm = radard.make_sm()
    self.t = 1.0

  def tick(self, rd, v_rel=0.0, bad=None, next_lane=False, v_ego=20.0, model_v=20.0, near=False,
           missing=(), cs_valid=True, n_leads=2, bad_slots=(0, 1), big=False, small=None, sent_for=0, **errors):
    model = messaging.new_message('modelV2', valid=True)
    model.modelV2.big, model.modelV2.frameId = big, 7
    own = messaging.new_message('customReserved6', valid=True)   # small: (prob, x, v) of the small model's first lead
    own.customReserved6.frameId = 7 + sent_for
    if small is not None:
      prob, x, v = small
      own.customReserved6.smallSpeed = [v_ego] * 33
      own.customReserved6.smallLeads = [prob, x, 0., v, 0., 1., 1., 1.] + [0., 100., 0., 20., 0., 1., 1., 1.]
    model.modelV2.velocity.x = [model_v] * 33
    for i, ld in enumerate(model.modelV2.init('leadsV3', n_leads)):
      ld.prob = 0.9
      ld.x, ld.y, ld.v, ld.a = [30.0] * 6, [0.0] * 6, [20.0] * 6, [0.0] * 6
      ld.xStd, ld.yStd, ld.vStd = [1.0] * 6, [1.0] * 6, [1.0] * 6
      for k, v in (bad or {}).items() if i in bad_slots else ():
        setattr(ld, k, v if k == "prob" else [] if v is None else [v] * 6)
    cs = messaging.new_message('carState', valid=cs_valid)
    cs.carState.vEgo = v_ego
    lt = messaging.new_message('radarTracks')
    pts = lt.radarTracks.init('points', 1 + next_lane)
    pt = pts[-1]
    pt.trackId, pt.dRel, pt.yRel, pt.vRel = 7, 30.0 - radard.RADAR_TO_CAMERA, 0.0, v_rel
    if near:   # inside the 25 m of the low speed rule
      pt.dRel = 10.0
    if next_lane:   # radard sees this slower car first
      pts[0].trackId, pts[0].dRel, pts[0].yRel, pts[0].vRel = 1, 25.0, -3.6, -8.0
    for k, v in errors.items():
      setattr(lt.radarTracks.errors, k, v)
    lt.valid = not any(lt.radarTracks.errors.to_dict().values())   # card.py, verbatim
    msgs = {'customReserved6': own, 'modelV2': model, 'carState': cs, 'radarTracks': lt}
    self.sm.update_msgs(self.t, [m.as_reader() for s, m in msgs.items() if s not in missing])
    self.t += DT_MDL
    rd.update(self.sm, self.sm['radarTracks'])
    return rd.radar_state.leadOne


@pytest.fixture
def rd():
  return RadarD()


def run(rd, feed, n=1, **kw):
  for _ in range(n):
    lead = feed.tick(rd, **kw)
  return lead


class PM:
  def __init__(self):
    self.sent = {}

  def send(self, s, msg):
    self.sent[s] = msg


def published(rd):
  pm = PM()
  rd.publish(pm)
  return pm.sent['radarState'], pm.sent['radarStatePnw']


def test_healthy_radar_uses_the_radar_track(rd):
  lead = run(rd, Feed(), 5)
  assert lead.present and lead.radar and lead.radarTrackId == 7
  rs, pnw = published(rd)
  assert rs.valid and not pnw.radarStatePnw.visionOnly


@pytest.mark.parametrize("flag", ["radarFault", "radarUnavailableTemporary", "wrongConfig"])
def test_a_faulted_radar_gives_a_valid_vision_only_lead(rd, flag):
  feed = Feed()
  run(rd, feed, 5)
  lead = run(rd, feed, **{flag: True})
  assert lead.present and not lead.radar and lead.radarTrackId == -1
  assert lead.dRel == pytest.approx(30.0 - radard.RADAR_TO_CAMERA)   # the model's lead, not dropped
  rs, pnw = published(rd)
  assert rs.valid, "radarTracks is invalid on a radar fault; radarState must stay valid (else commIssue, no chevron)"
  assert pnw.valid and pnw.radarStatePnw.visionOnly and list(pnw.radarStatePnw.reasons) == [flag]


def test_can_error_keeps_the_radar_and_still_invalidates(rd):
  feed = Feed()
  run(rd, feed, 5)
  lead = run(rd, feed, canError=True, radarFault=True)
  assert not rd.vision_only and lead.radar
  rs, pnw = published(rd)
  assert not rs.valid and not pnw.radarStatePnw.visionOnly


def test_recovery_waits_for_the_debounce_and_a_flap_restarts_it(rd):
  feed = Feed()
  run(rd, feed, 5, radarFault=True)
  assert not run(rd, feed, HOLD - 1).radar               # healthy, but still inside the hold
  assert published(rd)[1].radarStatePnw.visionOnly       # ... and radarStatePnw says so the whole time
  assert not run(rd, feed, radarFault=True).radar         # flaps back: the hold starts over
  assert not run(rd, feed, HOLD - 1).radar
  lead = run(rd, feed)                                    # a full RADAR_RECOVER_S healthy
  assert not rd.vision_only and lead.radar
  assert not published(rd)[1].radarStatePnw.visionOnly


def test_can_error_inside_an_episode_is_not_recovery(rd):
  feed = Feed()
  run(rd, feed, 3, radarFault=True)
  run(rd, feed, HOLD + 5, canError=True)
  assert rd.vision_only


def test_faulted_points_never_reach_the_track_filters(rd):
  feed = Feed()
  run(rd, feed, 5)
  run(rd, feed, 20, v_rel=60.0, radarFault=True)          # bogus +60 m/s from the faulted radar
  assert rd.tracks == {}
  lead = run(rd, feed, HOLD)                               # clean reports through the hold
  assert lead.radar and abs(lead.aLeadK) < 0.1 and lead.vLead == pytest.approx(20.0, abs=0.1)


def test_transitions_are_logged(rd, monkeypatch):
  events = []
  monkeypatch.setattr(radard.cloudlog, "event", lambda name, **kw: events.append((name, kw)))
  feed = Feed()
  run(rd, feed, 3, radarFault=True)
  run(rd, feed, HOLD)
  assert [(n, kw["on"]) for n, kw in events] == [("radar_vision_fallback", True), ("radar_vision_fallback", False)]
  assert events[0][1]["reasons"] == ["radarFault"]


def test_reasons_predicate():
  e = car.RadarData.Error
  assert radar_fallback_reasons(e.new_message()) == []
  assert radar_fallback_reasons(e.new_message(radarFault=True, radarUnavailableTemporary=True)) == \
    ["radarFault", "radarUnavailableTemporary"]
  assert radar_fallback_reasons(e.new_message(canError=True, radarFault=True)) == []


def test_vision_only_state_falls_back_to_raw_flags_when_radarstatepnw_is_dead(monkeypatch):
  logs = []
  monkeypatch.setattr(radard.cloudlog, "error", lambda *a, **k: logs.append(a))
  monkeypatch.setattr(radard, "_raw_fallback_logged", False)
  rs = log.RadarState.new_message()
  rs.radarErrors.radarFault = True

  class SM(dict):
    alive = {'radarStatePnw': False, 'radarState': True}
  sm = SM(radarState=rs)
  assert radard.vision_only_state(sm) == (True, ["radarFault"])
  assert radard.vision_only_state(sm) == (True, ["radarFault"])
  assert len(logs) == 1   # said once, not per tick


BAD = [float("nan"), float("inf"), float("-inf")]


@pytest.fixture
def said(monkeypatch):
  radard.log_bad_lead.cache_clear()
  logs = []
  monkeypatch.setattr(radard.cloudlog, "error", lambda m, *a, **k: logs.append(m) if "NaN" in m else None)
  yield logs
  radard.log_bad_lead.cache_clear()


def finite(lead):
  return all(np.isfinite(getattr(lead, k)) for k in ("dRel", "yRel", "vRel", "vLead", "vLeadK", "aLeadK", "aLeadTau", "modelProb"))


@pytest.mark.parametrize("field,bad", [(f, b) for f in ("x", "y", "v", "a", "xStd", "yStd", "vStd", "prob") for b in BAD + [None]   # None: empty
                                       if (f, b) != ("prob", None)])
@pytest.mark.parametrize("radar", [True, False], ids=["radar", "vision"])
@pytest.mark.parametrize("warm", [True, False], ids=["warm", "first frame"])
def test_a_bad_model_lead_costs_only_its_own_frame(rd, said, warm, radar, field, bad):
  """With a radar: the car in the next lane, which is first in the list, is never taken for the lead."""
  feed, kw = Feed(), {"next_lane": True} if radar else {"radarFault": True}
  if warm:
    before = run(rd, feed, 40, **kw)
    assert before.present and before.radar == radar
  lead = feed.tick(rd, bad={field: bad}, **kw)
  assert finite(lead) and not lead.present
  lead = feed.tick(rd, **kw)
  assert lead.present and finite(lead) and lead.radarTrackId == (7 if radar else -1) and lead.vLead == pytest.approx(20.0, abs=1e-3)
  if warm:
    assert lead.vLeadK == pytest.approx(before.vLeadK, abs=1e-3) and lead.modelProb == pytest.approx(before.modelProb)
  feed.tick(rd, bad={field: bad}, **kw)
  assert len(said) == 2, "once for each of the two leads, not in every frame"


def test_a_refused_frame_does_not_change_the_filters(said):
  def speed_after(refused):
    rd, feed = RadarD(), Feed()
    run(rd, feed, 40, radarFault=True)
    run(rd, feed, 2, bad={"v": 23.0}, radarFault=True)   # the filter is on its way from 20 to 23
    if refused:
      feed.tick(rd, bad={"x": float("nan"), "v": 5.0}, radarFault=True)   # v alone looks good
    return feed.tick(rd, bad={"v": 23.0}, radarFault=True).vLeadK
  assert 20.0 < speed_after(False) < 23.0 and speed_after(True) == speed_after(False)


@pytest.mark.parametrize("bad", BAD)
def test_the_low_speed_radar_lead_does_not_need_the_model(rd, said, bad):
  feed = Feed()
  for _ in range(3):
    lead = feed.tick(rd, bad={"x": bad}, v_ego=2.0, v_rel=0.0, near=True)
  assert lead.present and lead.radar and lead.radarTrackId == 7


@pytest.mark.parametrize("bad", BAD)
def test_a_bad_model_speed_falls_back_to_the_speed_of_the_car(rd, said, bad):
  lead = run(rd, Feed(), 3, model_v=bad, radarFault=True)
  assert lead.present and lead.vRel == pytest.approx(0.0) and lead.vLead == pytest.approx(20.0)
  assert len(said) == 1


@pytest.mark.parametrize("bad", BAD)
@pytest.mark.parametrize("radar", [True, False], ids=["radar", "vision"])
def test_a_bad_speed_of_the_car_does_not_stay_in_the_leads(rd, said, radar, bad):
  feed, kw = Feed(), {} if radar else {"radarFault": True}
  before = run(rd, feed, 40, **kw)
  for v_ego in (bad, bad, 20.0, bad, 20.0):
    lead = feed.tick(rd, v_ego=v_ego, **kw)
    assert lead.present and finite(lead) and lead.vLeadK == pytest.approx(before.vLeadK, abs=1e-3)
    assert rd.radar_state_valid == (v_ego == 20.0), "selfdrived must see the fault"
  assert len(said) == 2, "once for each bad period"


@pytest.mark.parametrize("bad", BAD)
@pytest.mark.parametrize("radar", [True, False], ids=["radar", "vision"])
@pytest.mark.parametrize("delay", [0.0, 0.1])   # 0.1: radard uses the speed of 2 frames ago
def test_a_bad_speed_of_the_car_at_the_start_gives_no_lead(said, delay, radar, bad):
  rd, feed, kw = RadarD(delay), Feed(), {} if radar else {"radarFault": True}
  for _ in range(2):
    lead = feed.tick(rd, v_ego=bad, near=True, **kw)   # near: at 0 m/s the low speed rule would take this point
    assert not lead.present and rd.tracks == {} and not rd.radar_state_valid
  for _ in range(5):
    lead = feed.tick(rd, **kw)
    assert lead.present and rd.radar_state_valid
    assert lead.vLeadK == pytest.approx(20.0, abs=1e-3) and lead.aLeadK == pytest.approx(0.0, abs=1e-3)


@pytest.mark.parametrize("streaks,comes_back", [([1], True), ([radard.BAD_LEAD_RESET_N - 1] * 2, True), ([radard.BAD_LEAD_RESET_N], False)])
def test_a_lead_that_went_away_during_a_long_bad_streak_does_not_come_back(rd, said, streaks, comes_back):
  feed = Feed()
  for n in streaks:   # a good frame between two streaks starts the count again
    run(rd, feed, 40, radarFault=True)
    run(rd, feed, n, bad={"x": float("nan")}, radarFault=True)
  assert (rd.slots[False].vision_filters[0].kf is not None) == comes_back
  assert feed.tick(rd, bad={"prob": 0.0}, radarFault=True).present == comes_back   # the filter lets a good lead fade, as before
  assert feed.tick(rd, radarFault=True).present


@pytest.mark.parametrize("first", [{}, {"v_ego": float("nan")}, {"v_ego": 0.0, "cs_valid": False}], ids=["good", "nan", "zero, not valid"])
@pytest.mark.parametrize("missing", [(), ("carState",), ("modelV2",), ("radarTracks",), ("carState", "modelV2"), ("carState", "radarTracks"),
                                     ("modelV2", "radarTracks")], ids=lambda m: "+".join(m) + " late")
@pytest.mark.parametrize("radar", [True, False], ids=["radar", "vision"])
@pytest.mark.parametrize("delay", [0.0, 0.1])
def test_no_start_order_makes_a_stopped_car(said, delay, radar, missing, first):
  """The car and the lead drive 7 m/s, so the 8 m/s jump rule of the vision filter does not repair a start from 0. All that comes first is
  without a lead or with the right one, and radarState is not valid before all three services are there."""
  rd, feed = RadarD(delay), Feed()
  v = {"v_ego": 7.0} | ({} if radar else {"radarFault": True})
  for kw, n in ((v | first | {"missing": missing}, 3 if missing else 0), (v | first, 3), (v, 20)):
    for _ in range(n):
      lead = feed.tick(rd, **kw)
      assert finite(lead) and all(t.vLead == pytest.approx(7.0) for t in rd.tracks.values())
      assert not lead.present or (lead.vLeadK == pytest.approx(7.0, abs=1e-3) and lead.aLeadK == pytest.approx(0.0, abs=1e-3))
      assert kw == v or not rd.radar_state_valid
  assert lead.present and lead.radar == radar and rd.radar_state_valid


@pytest.mark.parametrize("bad", [{"x": None}, {"v": float("nan")}, {"prob": float("inf")}], ids=["empty", "nan", "prob"])
@pytest.mark.parametrize("slots", [(0,), (1,), (0, 1)])
@pytest.mark.parametrize("kw", [{}, {"radarFault": True}], ids=["radar", "vision"])
def test_a_long_bad_streak_makes_radarstate_invalid(rd, said, kw, slots, bad):
  feed = Feed()
  run(rd, feed, 5, **kw)
  for _ in range(2):   # the second time is logged too
    said.clear()
    for n in range(1, 2 * radard.BAD_LEAD_RESET_N):
      feed.tick(rd, bad=bad, bad_slots=slots, **kw)
      assert rd.radar_state_valid == (n < radard.BAD_LEAD_RESET_N), "a short glitch does not disturb the driver"
    assert len([m for m in said if "radarState is invalid" in m]) == len(slots)
    assert feed.tick(rd, **kw).present and rd.radar_state_valid


@pytest.mark.parametrize("n_leads", [0, 1])
def test_a_short_lead_list_is_no_bad_lead(rd, said, n_leads):
  feed = Feed()
  run(rd, feed, 5)
  run(rd, feed, 2 * radard.BAD_LEAD_RESET_N, n_leads=n_leads)
  assert rd.radar_state_valid and said == []


@pytest.mark.parametrize("first", [True, False])
def test_the_leads_follow_the_model_that_fills_modelv2(first):
  """bigdrive3pnw. At a change a car that the new model does not see is gone at once: its numbers are only a place where it would put one. And a car that
  only the new one sees is there at once. Without a change the filter is as before."""
  feed, rd, gone = Feed(), RadarD(), {"prob": 0., "x": 4.}
  assert run(rd, feed, 5, big=first).present
  assert run(rd, feed, big=first, bad=gone).present, "the filter of one model holds its lead for some frames"
  feed, rd = Feed(), RadarD()
  run(rd, feed, 5, big=first)
  assert not run(rd, feed, big=not first, bad=gone).present
  assert run(rd, feed, big=first).present, "back"
  feed, rd = Feed(), RadarD()
  run(rd, feed, 40, big=first, bad=gone)
  assert run(rd, feed, big=not first).present


def test_the_same_car_at_a_change_gives_no_jump():
  feed, rd = Feed(), RadarD()
  for i in range(60):
    lead = run(rd, feed, radarFault=True, big=i % 7 > 2, bad={"x": 30. + (.5 if i % 7 > 2 else 0.)})
    if i > 20:
      assert lead.present and abs(lead.vRel) < 1.5 and lead.aLeadK > -1., i


GONE, SEEN = {"prob": 0., "x": 4.}, (.9, 30., 20.)


@pytest.mark.parametrize("radar", [True, False])
def test_the_small_models_lead_beside_the_big_modelv2(radar):
  """bigdrive3pnw: a car that only the small model sees is in radarStatePnw, with the radar's own numbers where there is a radar that sees it."""
  rd, feed, kw = RadarD(), Feed(), {} if radar else {"radarFault": True}
  assert not run(rd, feed, 5, big=True, bad=GONE, small=SEEN, **kw).present
  one, two = published(rd)[1].radarStatePnw.smallOne, published(rd)[1].radarStatePnw.smallTwo
  assert one.present and one.radar is radar and one.radarTrackId == (7 if radar else -1) and not two.present
  assert one.dRel == pytest.approx(30. - radard.RADAR_TO_CAMERA) and one.vLead == pytest.approx(20.) and one.modelProb == pytest.approx(.9)
  assert run(rd, feed, big=True, small=(0., 30., 20.), **kw) is not None and published(rd)[1].radarStatePnw.smallOne.present, "its own filter holds it"
  run(rd, feed, 20, big=True, small=(0., 30., 20.), **kw)
  assert not published(rd)[1].radarStatePnw.smallOne.present


def test_a_change_of_the_model_keeps_the_small_models_lead():
  rd, feed = RadarD(), Feed()
  assert run(rd, feed, 5, radarFault=True).present
  for i in range(30):
    big = i % 10 < 5
    lead = run(rd, feed, big=big, radarFault=True, small=SEEN, bad=GONE if big else None)
    assert (published(rd)[1].radarStatePnw.smallOne if big else lead).present, i
  run(rd, feed, 5, big=True, radarFault=True, small=SEEN, bad=GONE)
  assert run(rd, feed, radarFault=True, bad=dict(prob=0.)).present, "its filter went on: a frame without the car does not let go of it"


@pytest.mark.parametrize("kw", [dict(small=None), dict(sent_for=-1), dict(sent_for=2), dict(missing=("customReserved6",)), dict(big=False)])
def test_no_lead_of_the_small_model_when_it_is_not_known(kw):
  rd = RadarD()
  run(rd, Feed(), 5, **dict(big=True, small=SEEN) | kw)
  rs, pnw = published(rd)
  assert rs.valid and not pnw.radarStatePnw.smallOne.present and rs.radarState.leadOne.present


def test_the_next_message_can_be_here_already():
  rd = RadarD()
  run(rd, Feed(), 5, big=True, small=SEEN, sent_for=1)
  assert published(rd)[1].radarStatePnw.smallOne.present


def test_a_small_lead_that_is_not_a_number_is_none_and_the_big_models_stays():
  rd = RadarD()
  assert run(rd, Feed(), 15, big=True, small=(.9, float("nan"), 20.)).present
  rs, pnw = published(rd)
  assert rs.valid and not pnw.radarStatePnw.smallOne.present


def test_the_same_lead_gives_the_same_numbers_from_both_models():
  rd = RadarD()
  feed = Feed()
  for _ in range(20):
    lead = run(rd, feed, big=True, small=SEEN, radarFault=True)
  one = published(rd)[1].radarStatePnw.smallOne
  assert {k: getattr(one, k) for k in one.schema.fields} == pytest.approx({k: getattr(lead, k) for k in one.schema.fields}, abs=1e-6)
