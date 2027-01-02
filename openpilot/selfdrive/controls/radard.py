#!/usr/bin/env python3
import math
import numpy as np
from collections import deque
from functools import cache
from types import SimpleNamespace
from typing import Any

import capnp
from openpilot.cereal import messaging, log
from opendbc.car.structs import car
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL, Priority, config_realtime_process
from openpilot.common.swaglog import cloudlog
from openpilot.common.simple_kalman import KF1D


# Default lead acceleration decay set to 50% at 1s
_LEAD_ACCEL_TAU = 1.5

# radar tracks
SPEED, ACCEL = 0, 1     # Kalman filter states enum

# stationary qualification parameters
V_EGO_STATIONARY = 4.   # no stationary object flag below this speed

RADAR_TO_CAMERA = 1.52  # RADAR is ~ 1.5m ahead from center of mesh frame
BAD_LEAD_RESET_N = round(0.5 / DT_MDL)   # frames

LEAD_FIELDS = ("x", "y", "v", "a", "xStd", "yStd", "vStd")   # what is used of a model lead, beside prob. Also the order in CustomReserved6.smallLeads

# radarvision2pnw: a radar that says it is faulted (blocked by snow, temporarily unavailable, wrong config) makes radard
# drop its tracks for lead selection and use the vision-only path, until the radar is healthy this long (no flapping).
RADAR_RECOVER_S = 2.0


def radar_fallback_reasons(errors) -> list[str]:
  """radarvision2pnw: the RadarData.Error flags that put radard on vision-only leads; [] = use the radar.
  canError is NOT a reason: a CAN fault keeps today's behaviour (selfdrived disengages on it)."""
  if errors.canError:
    return []
  return [k for k in ("radarFault", "radarUnavailableTemporary", "wrongConfig") if getattr(errors, k)]


_raw_fallback_logged = False


def vision_only_state(sm) -> tuple[bool, list[str]]:
  """radarvision2pnw: (vision-only, reasons) for a consumer of radard (selfdrived, UI). The DEBOUNCED radarStatePnw when
  it is alive; else the raw radarState flags (no recovery hold), logged once per switch, so a dead radarStatePnw never
  reads as healthy radar."""
  global _raw_fallback_logged
  alive = sm.alive['radarStatePnw']
  broken = sm.alive['radarState'] and not alive   # radard publishes both each tick: one without the other is a fault
  if broken != _raw_fallback_logged:
    _raw_fallback_logged = broken
    if broken:
      cloudlog.error("radarvision2pnw: radarState alive but radarStatePnw not -- vision-only state from the raw radar flags " +
                     "(no recovery hold)")
    else:
      cloudlog.warning("radarvision2pnw: radarStatePnw alive again")
  if alive:
    rs = sm['radarStatePnw']
    return rs.visionOnly, list(rs.reasons)
  reasons = radar_fallback_reasons(sm['radarState'].radarErrors) if sm.alive['radarState'] else []
  return bool(reasons), reasons


class KalmanParams:
  def __init__(self, dt: float):
    # Lead Kalman Filter params, calculating K from A, C, Q, R requires the control library.
    # hardcoding a lookup table to compute K for values of radar_ts between 0.01s and 0.2s
    assert dt > .01 and dt < .2, "Radar time step must be between .01s and 0.2s"
    self.A = [[1.0, dt], [0.0, 1.0]]
    self.C = [1.0, 0.0]
    #Q = np.matrix([[10., 0.0], [0.0, 100.]])
    #R = 1e3
    #K = np.matrix([[ 0.05705578], [ 0.03073241]])
    dts = [i * 0.01 for i in range(1, 21)]
    K0 = [0.12287673, 0.14556536, 0.16522756, 0.18281627, 0.1988689,  0.21372394,
          0.22761098, 0.24069424, 0.253096,   0.26491023, 0.27621103, 0.28705801,
          0.29750003, 0.30757767, 0.31732515, 0.32677158, 0.33594201, 0.34485814,
          0.35353899, 0.36200124]
    K1 = [0.29666309, 0.29330885, 0.29042818, 0.28787125, 0.28555364, 0.28342219,
          0.28144091, 0.27958406, 0.27783249, 0.27617149, 0.27458948, 0.27307714,
          0.27162685, 0.27023228, 0.26888809, 0.26758976, 0.26633338, 0.26511557,
          0.26393339, 0.26278425]
    self.K = [[np.interp(dt, dts, K0)], [np.interp(dt, dts, K1)]]


class Track:
  def __init__(self, identifier: int, v_lead: float, kalman_params: KalmanParams):
    self.identifier = identifier
    self.cnt = 0
    self.aLeadTau = FirstOrderFilter(_LEAD_ACCEL_TAU, 0.45, DT_MDL)
    self.K_A = kalman_params.A
    self.K_C = kalman_params.C
    self.K_K = kalman_params.K
    self.kf = KF1D([[v_lead], [0.0]], self.K_A, self.K_C, self.K_K)

  def update(self, d_rel: float, y_rel: float, v_rel: float, v_lead: float):
    # relative values, copy
    self.dRel = d_rel   # LONG_DIST
    self.yRel = y_rel   # -LAT_DIST
    self.vRel = v_rel   # REL_SPEED
    self.vLead = v_lead

    # computed velocity and accelerations
    if self.cnt > 0:
      self.kf.update(self.vLead)

    self.vLeadK = float(self.kf.x[SPEED][0])
    self.aLeadK = float(self.kf.x[ACCEL][0])

    # Learn if constant acceleration
    if abs(self.aLeadK) < 0.5:
      self.aLeadTau.x = _LEAD_ACCEL_TAU
    else:
      self.aLeadTau.update(0.0)

    self.cnt += 1

  def get_RadarState(self, model_prob: float = 0.0):
    return {
      "dRel": float(self.dRel),
      "yRel": float(self.yRel),
      "vRel": float(self.vRel),
      "vLead": float(self.vLead),
      "vLeadK": float(self.vLeadK),
      "aLeadK": float(self.aLeadK),
      "aLeadTau": float(self.aLeadTau.x),
      "present": True,
      "modelProb": model_prob,
      "radar": True,
      "radarTrackId": self.identifier,
    }

  def potential_low_speed_lead(self, v_ego: float):
    # stop for stuff in front of you and low speed, even without model confirmation
    # Radar points closer than 0.75, are almost always glitches on toyota radars
    return abs(self.yRel) < 1.0 and (v_ego < V_EGO_STATIONARY) and (0.75 < self.dRel < 25)

  def __str__(self):
    ret = f"x: {self.dRel:4.1f}  y: {self.yRel:4.1f}  v: {self.vRel:4.1f}  a: {self.aLeadK:4.1f}"
    return ret


@cache   # one line for each `what`, not one per frame
def log_bad_lead(what: str) -> None:
  cloudlog.error(f"radard: NaN, inf or no value in the {what} (logged once)")


def model_lead_ok(lead: capnp._DynamicStructReader) -> bool:
  """Every number that is used of this model lead is there and finite. A NaN would match the first radar track, whatever its lane, and stay in the filters."""
  lists = (getattr(lead, k) for k in LEAD_FIELDS)
  return math.isfinite(lead.prob) and all(len(v) > 0 and math.isfinite(v[0]) for v in lists)


class VisionLeadFilter:
  """radarless2pnw: Kalman-filters the vision-only lead's vLead/aLeadK, mirroring Track's own
  radar-track filtering, so a radarless car (CarParams.radarUnavailable -- e.g. the Ford Lightning)
  doesn't feed raw per-frame model noise straight into the MPC. get_safe_obstacle_distance's
  v/COMFORT_BRAKE term amplifies vLead noise into a much larger obstacle-distance swing at highway
  speed, so smoothing THIS field is the actual lever -- dRel is deliberately left raw (filtering
  distance would delay braking response to a genuinely closing lead). One instance per lead SLOT
  (one/two, held by RadarD); get_lead() calls reset() whenever this slot isn't the one supplying the
  published lead this tick (radar took over, or there's no lead at all) so state never smears across
  two different cars. Not car-specific: it only ever activates on the vision-only fallback path
  (track is None), which for a radar-equipped car is just a dropout safety net."""
  # a lead SWAP (a different car cutting in) looks like a step change in v_lead that the filter must
  # not smooth over across ~1s -- reset outright past this jump instead of dragging toward it.
  _SWAP_JUMP_MS = 8.0

  def __init__(self, kalman_params: KalmanParams):
    self._kalman_params = kalman_params
    self.kf: KF1D | None = None
    self.aLeadTau = FirstOrderFilter(_LEAD_ACCEL_TAU, 0.45, DT_MDL)

  def reset(self) -> None:
    self.kf = None

  def update(self, v_lead: float) -> tuple[float, float, float]:
    kp = self._kalman_params
    if self.kf is None or abs(v_lead - self.kf.x[SPEED][0]) > self._SWAP_JUMP_MS:
      self.kf = KF1D([[v_lead], [0.0]], kp.A, kp.C, kp.K)
    else:
      self.kf.update(v_lead)
    v_lead_k = float(self.kf.x[SPEED][0])
    a_lead_k = float(self.kf.x[ACCEL][0])
    # Learn if constant acceleration (same rule as Track.update)
    if abs(a_lead_k) < 0.5:
      self.aLeadTau.x = _LEAD_ACCEL_TAU
    else:
      self.aLeadTau.update(0.0)
    return v_lead_k, a_lead_k, float(self.aLeadTau.x)


def laplacian_pdf(x: float, mu: float, b: float):
  b = max(b, 1e-4)
  return math.exp(-abs(x-mu)/b)


def match_vision_to_track(v_ego: float, lead: capnp._DynamicStructReader, tracks: dict[int, Track]):
  offset_vision_dist = lead.x[0] - RADAR_TO_CAMERA

  def prob(c):
    prob_d = laplacian_pdf(c.dRel, offset_vision_dist, lead.xStd[0])
    prob_y = laplacian_pdf(c.yRel, -lead.y[0], lead.yStd[0])
    prob_v = laplacian_pdf(c.vRel + v_ego, lead.v[0], lead.vStd[0])

    # This isn't exactly right, but it's a good heuristic
    return prob_d * prob_y * prob_v

  track = max(tracks.values(), key=prob)

  # if no 'sane' match is found return -1
  # stationary radar points can be false positives
  dist_sane = abs(track.dRel - offset_vision_dist) < max([(offset_vision_dist)*.25, 5.0])
  vel_sane = (abs(track.vRel + v_ego - lead.v[0]) < 10) or (v_ego + track.vRel > 3)
  if dist_sane and vel_sane:
    return track
  else:
    return None


def get_RadarState_from_vision(lead_msg: capnp._DynamicStructReader, v_ego: float, model_v_ego: float,
                                lead_prob: float, vision_filter: "VisionLeadFilter | None" = None):
  lead_v_rel_pred = lead_msg.v[0] - model_v_ego
  v_lead_raw = v_ego + lead_v_rel_pred
  if vision_filter is not None:
    v_lead_out, a_lead_out, a_lead_tau_out = vision_filter.update(v_lead_raw)
  else:
    v_lead_out, a_lead_out, a_lead_tau_out = v_lead_raw, float(lead_msg.a[0]), 0.3
  return {
    "dRel": float(lead_msg.x[0] - RADAR_TO_CAMERA),
    "yRel": float(-lead_msg.y[0]),
    "vRel": float(lead_v_rel_pred),
    "vLead": float(v_lead_out),
    "vLeadK": float(v_lead_out),
    "aLeadK": float(a_lead_out),
    "aLeadTau": float(a_lead_tau_out),
    "modelProb": float(lead_prob),
    "present": True,
    "radar": False,
    "radarTrackId": -1,
  }


def get_lead(v_ego: float, ready: bool, tracks: dict[int, Track], lead_msg: capnp._DynamicStructReader,
             model_v_ego: float, lead_prob: float, low_speed_override: bool = True,
             vision_filter: "VisionLeadFilter | None" = None) -> dict[str, Any]:
  # Determine leads, this is where the essential logic happens
  if len(tracks) > 0 and ready and lead_prob > .5:
    track = match_vision_to_track(v_ego, lead_msg, tracks)
  else:
    track = None

  lead_dict = {'present': False}
  vision_lead_active = False
  if track is not None:
    lead_dict = track.get_RadarState(lead_prob)
  elif (track is None) and ready and (lead_prob > .5):
    lead_dict = get_RadarState_from_vision(lead_msg, v_ego, model_v_ego, lead_prob, vision_filter)
    vision_lead_active = True
  if vision_filter is not None and not vision_lead_active:
    # radarless2pnw: this slot isn't being supplied by the vision-only path this tick (radar took
    # over, or there's no lead at all) -- reset so stale filter state can't leak into a future lead.
    vision_filter.reset()

  if low_speed_override:
    low_speed_tracks = [c for c in tracks.values() if c.potential_low_speed_lead(v_ego)]
    if len(low_speed_tracks) > 0:
      closest_track = min(low_speed_tracks, key=lambda c: c.dRel)

      # Only choose new track if it is actually closer than the previous one
      if (not lead_dict['present']) or (closest_track.dRel < lead_dict['dRel']):
        lead_dict = closest_track.get_RadarState()

  return lead_dict


class LeadSlots:
  """The state of the two leads of one driving model."""
  def __init__(self, kalman_params: KalmanParams):
    self.prob_filters = [FirstOrderFilter(0.0, 0.2, DT_MDL) for _ in range(2)]
    # radarless2pnw: one persistent vision-lead filter per lead slot (one/two)
    self.vision_filters = [VisionLeadFilter(kalman_params) for _ in range(2)]
    self.bad_n = [0, 0]   # bad model leads in a row


def small_leads(sm) -> tuple[list, float] | None:
  """bigdrive3pnw: the small model's leads (as modelV2.leadsV3, at 0 s only) and its speed, while modelV2 is the big model's. None: not known.
  modeld sends them right before each modelV2, so the next ones can be here already."""
  s = sm['customReserved6']
  if not sm.valid['customReserved6'] or not 0 <= s.frameId - sm['modelV2'].frameId <= 1 or len(s.smallLeads) != 2 * (1 + len(LEAD_FIELDS)) or \
     not len(s.smallSpeed):
    return None
  x, n = list(s.smallLeads), 1 + len(LEAD_FIELDS)
  return [SimpleNamespace(prob=x[i], **{k: [v] for k, v in zip(LEAD_FIELDS, x[i + 1:i + n], strict=True)}) for i in (0, n)], s.smallSpeed[0]


class RadarD:
  def __init__(self, delay: float = 0.0):
    self.tracks: dict[int, Track] = {}
    self.kalman_params = KalmanParams(DT_MDL)
    # bigdrive3pnw. big: modelV2 is the big model's. Each model has its own lead state, so the small one's leads go on over every change
    self.big = False
    self.slots = {big: LeadSlots(self.kalman_params) for big in (False, True)}
    self.small: list[dict[str, Any]] = [{'present': False}] * 2   # while the big one fills modelV2: for the planner

    self.v_ego = 0.0
    self.v_ego_ok, self.v_ego_seen = True, False   # the newest carState.vEgo is finite; there was a finite one in a valid carState
    self.v_ego_hist: deque[float] = deque(maxlen=int(round(delay / DT_MDL))+1)
    self.last_v_ego_frame = -1

    self.radar_state: capnp._DynamicStructBuilder | None = None
    self.radar_state_valid = False

    self.ready = False

    # radarvision2pnw: vision-only lead state (see radar_fallback_reasons) + healthy-tick count toward recovery
    self.vision_only = False
    self.vision_reasons: list[str] = []   # every fault flag seen in this vision-only episode
    self._radar_ok_n = 0
    self._vision_only_n = 0

  def _update_vision_only(self, errors) -> list[str]:
    """Returns this tick's raw fault reasons. canError during an episode is not "healthy": it holds vision-only."""
    reasons = radar_fallback_reasons(errors)
    if reasons:
      self._radar_ok_n = 0
      if not self.vision_only:
        self.vision_only = True
        self._vision_only_n = 0
        self.vision_reasons = []
        cloudlog.event("radar_vision_fallback", on=True, reasons=reasons, error=True)
      self.vision_reasons += [r for r in reasons if r not in self.vision_reasons]
    elif self.vision_only and errors.canError:
      self._radar_ok_n = 0
    elif self.vision_only:
      self._radar_ok_n += 1
      if self._radar_ok_n * DT_MDL >= RADAR_RECOVER_S:
        self.vision_only = False
        cloudlog.event("radar_vision_fallback", on=False, duration_s=round(self._vision_only_n * DT_MDL, 1))
    if self.vision_only:
      self._vision_only_n += 1
    return reasons

  def update(self, sm: messaging.SubMaster, rr: car.RadarData):
    if sm.recv_frame['carState'] != self.last_v_ego_frame:
      v_ego_was_ok, self.v_ego_ok = self.v_ego_ok, math.isfinite(sm['carState'].vEgo)
      if self.v_ego_ok:
        self.v_ego = sm['carState'].vEgo
        self.v_ego_seen |= sm.valid['carState']   # not before the first message, nor while card waits for the speed from CAN (0.0)
      elif v_ego_was_ok:
        cloudlog.error("radard: carState.vEgo is NaN or inf: radarState is invalid, the lead filters keep the last speed")
      if self.v_ego_seen:
        self.v_ego_hist.append(self.v_ego)
      self.last_v_ego_frame = sm.recv_frame['carState']
    self.ready = sm.seen['modelV2'] and self.v_ego_seen   # without a speed there is no lead: 0.0 would make every car ahead a stopped one

    # radarvision2pnw: a faulted radar's points never enter the Track filters (they would carry bogus vLead/aLead into
    # the recovery); the tracks start fresh from the first healthy report and warm up during the recovery hold.
    reasons = self._update_vision_only(rr.errors)
    if reasons or (self.vision_only and rr.errors.canError) or not self.v_ego_seen:
      ar_pts = {}
    else:
      ar_pts = {pt.trackId: [pt.dRel, pt.yRel, pt.vRel] for pt in rr.points}

    # *** remove missing points from meta data ***
    for ids in list(self.tracks.keys()):
      if ids not in ar_pts:
        self.tracks.pop(ids, None)

    # *** compute the tracks ***
    for ids in ar_pts:
      rpt = ar_pts[ids]

      # align v_ego by a fixed time to align it with the radar measurement
      v_lead = rpt[2] + self.v_ego_hist[0]

      # create the track if it doesn't exist or it's a new track
      if ids not in self.tracks:
        self.tracks[ids] = Track(ids, v_lead, self.kalman_params)
      self.tracks[ids].update(rpt[0], rpt[1], rpt[2], v_lead)

    # *** publish radarState ***
    # radarvision2pnw: card marks radarTracks invalid on ANY radar error. For a fallback reason radard does not use the
    # tracks, so that invalid flag must not invalidate radarState (it would be commIssue + no lead chevron).
    # canError (reasons == []) still invalidates exactly as before.
    others = [s for s in sm.services if s != 'radarTracks']   # customReserved6 is ignored: never sent without Jetlink
    self.radar_state_valid = self.v_ego_ok and sm.all_alive() and sm.all_freq_ok() and sm.all_valid(others) and \
                             (sm.valid['radarTracks'] or bool(reasons))
    self.radar_state = log.RadarState.new_message()
    self.radar_state.mdMonoTime = sm.logMonoTime['modelV2']
    self.radar_state.radarErrors = rr.errors
    # radarvision2pnw: through the recovery hold too, the leads are vision-only (lead.radar=False); radarStatePnw says so
    lead_tracks = {} if self.vision_only else self.tracks

    model = sm['modelV2']
    if model.big and not self.big:
      self.slots[True] = LeadSlots(self.kalman_params)   # its own probability counts at once
    self.big, self.small = model.big, [{'present': False}] * 2
    if self.big:
      small = small_leads(sm)
      if small is None:   # what it saw before says nothing when it is back
        self.slots[False] = LeadSlots(self.kalman_params)
      else:
        self.small, _ = self._leads(self.slots[False], *small, lead_tracks, low_speed_override=False)   # radarState has that one
    if len(model.leadsV3) > 1:
      (self.radar_state.leadOne, self.radar_state.leadTwo), blind = self._leads(
        self.slots[self.big], model.leadsV3, model.velocity.x[0] if len(model.velocity.x) else self.v_ego, lead_tracks)
      if blind:
        self.radar_state_valid = False   # blind for this long must be loud: commIssue

  def _leads(self, slots: LeadSlots, leads_v3, model_v_ego: float, lead_tracks: dict[int, Track],
             low_speed_override: bool = True) -> tuple[list[dict[str, Any]], bool]:
    """The two leads of one model, and True when one of its leads is bad for BAD_LEAD_RESET_N frames."""
    if not math.isfinite(model_v_ego):
      log_bad_lead("speed of the model: the speed of the car is used")
      model_v_ego = self.v_ego
    leads, blind = [], False
    for i in range(2):
      prob_filter, vision_filter = slots.prob_filters[i], slots.vision_filters[i]
      if model_lead_ok(leads_v3[i]):
        slots.bad_n[i] = 0
        # Asymmetric filter on lead prob to keep lead when uncertain
        lead_prob = leads_v3[i].prob
        if lead_prob > prob_filter.x:
          prob_filter.x = lead_prob
        else:
          prob_filter.update(lead_prob)
        lead_prob = prob_filter.x
      else:
        # No model lead in this frame, also no radar track matched to it. The filters keep their state, so it is back with the next good
        # frame. One frame without a lead eases the braking by 0.2 m/s^2 at most; a held lead could be a car that is gone.
        log_bad_lead(f"lead {i}: no model lead in such a frame")
        slots.bad_n[i] += 1
        if slots.bad_n[i] >= BAD_LEAD_RESET_N:   # too long: a lead that is gone by now must not come back from the filters
          prob_filter.x = 0.0
          vision_filter.reset()
          blind = True
          if slots.bad_n[i] == BAD_LEAD_RESET_N:
            cloudlog.error(f"radard: lead {i} of a model is NaN, inf or empty for {BAD_LEAD_RESET_N} frames: no such lead, and radarState is invalid " +
                           "when that model drives")
        lead_prob, vision_filter = 0.0, None
      leads.append(get_lead(self.v_ego, self.ready, lead_tracks, leads_v3[i], model_v_ego, lead_prob, low_speed_override=low_speed_override and i == 0,
                            vision_filter=vision_filter))
    return leads, blind

  def publish(self, pm: messaging.PubMaster):
    assert self.radar_state is not None

    radar_msg = messaging.new_message("radarState")
    radar_msg.valid = self.radar_state_valid
    radar_msg.radarState = self.radar_state
    pm.send("radarState", radar_msg)

    pnw_msg = messaging.new_message("radarStatePnw")
    pnw_msg.valid = self.radar_state_valid
    pnw_msg.radarStatePnw.visionOnly = self.vision_only
    pnw_msg.radarStatePnw.reasons = self.vision_reasons if self.vision_only else []
    pnw_msg.radarStatePnw.smallOne, pnw_msg.radarStatePnw.smallTwo = self.small
    pm.send("radarStatePnw", pnw_msg)


def make_sm() -> messaging.SubMaster:
  small = ['customReserved6']   # bigdrive3pnw: the small model's leads beside the big modelV2
  return messaging.SubMaster(['modelV2', 'carState', 'radarTracks'] + small, poll='modelV2', ignore_alive=small, ignore_avg_freq=small, ignore_valid=small)


# fuses camera and radar data for best lead detection
def main() -> None:
  config_realtime_process(5, Priority.CTRL_LOW)  # plancore3pnw: as plannerd, away from camerad

  # wait for stats about the car to come in from controls
  cloudlog.info("radard is waiting for CarParams")
  CP = messaging.log_from_bytes(Params().get("CarParams", block=True), car.CarParams)
  cloudlog.info("radard got CarParams")

  # *** setup messaging
  sm = make_sm()
  pm = messaging.PubMaster(['radarState', 'radarStatePnw'])  # radarvision2pnw

  RD = RadarD(CP.radarDelay)

  while 1:
    sm.update()

    RD.update(sm, sm['radarTracks'])
    RD.publish(pm)


if __name__ == "__main__":
  main()
