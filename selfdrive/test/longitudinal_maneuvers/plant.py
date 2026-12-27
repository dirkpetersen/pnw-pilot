#!/usr/bin/env python3
import collections
import time
import numpy as np

from cereal import log
import cereal.messaging as messaging
from openpilot.common.realtime import Ratekeeper, DT_MDL
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.radard import _LEAD_ACCEL_TAU, KalmanParams, RADAR_TO_CAMERA, Track


class _PlantSubMaster(dict):
  """A dict that also answers `.alive` and `.valid`, like the SubMaster the planner expects.

  Deliberately a dict SUBCLASS so every existing `sm['carState']` access in the planner keeps
  working unchanged. `alive`/`valid` report True for exactly the keys this harness publishes, which
  is the honest answer -- the harness synthesises each one every step.
  """

  # True for every key the harness publishes, FALSE (not KeyError) for anything else. That is what a
  # real SubMaster reports for a subscribed service it has not received -- e.g. `mapdOut`, which this
  # harness does not synthesise, so tightfollow2pnw's `sm.alive['mapdOut']` correctly reads False and
  # the planner takes its no-map path. Returning a plain dict here instead raises KeyError and turns
  # "no map data" into a crash, which is the opposite of the fail-open the feature was written with.
  @property
  def alive(self) -> dict[str, bool]:
    return collections.defaultdict(bool, {k: True for k in self})

  @property
  def valid(self) -> dict[str, bool]:
    return collections.defaultdict(bool, {k: True for k in self})

  freq_ok = valid  # ssaactive2pnw reads it
  seen = valid  # jlball2pnw
  updated = valid  # autostartcam2pnw

  def __getitem__(self, key):
    # A missing key here would otherwise be a KeyError deep inside the planner. Say which key, and
    # say that it is the HARNESS that does not publish it -- not the planner that is wrong.
    try:
      return super().__getitem__(key)
    except KeyError:
      raise KeyError(f"{key!r} is not published by the longitudinal plant harness; add it to the sm "
                     f"dict in plant.py rather than making the planner tolerate its absence") from None


class Plant:
  messaging_initialized = False

  def __init__(self, lead_relevancy=False, speed=0.0, distance_lead=2.0,
               enabled=True, only_lead2=False, only_radar=False, e2e=False, personality=0, force_decel=False, radar_track=False):
    self.rate = 1. / DT_MDL

    if not Plant.messaging_initialized:
      Plant.radar = messaging.pub_sock('radarState')
      Plant.controls_state = messaging.pub_sock('controlsState')
      Plant.selfdrive_state = messaging.pub_sock('selfdriveState')
      Plant.car_state = messaging.pub_sock('carState')
      Plant.plan = messaging.sub_sock('longitudinalPlan')
      Plant.messaging_initialized = True

    self.v_lead_prev = 0.0
    # lead2pnw: radar_track=True filters the lead with radard's Track (aLeadK, learned aLeadTau), as commaai 783741475's
    # harness. Opt-in: its Kalman lag delays a resume by ~0.3 s, which the strict ensure_start check of the old maneuvers rejects.
    self.radar_track = radar_track
    self.track = None

    self.distance = 0.
    self.speed = speed
    self.should_stop = False
    self.acceleration = 0.0

    # lead car
    self.lead_relevancy = lead_relevancy
    self.distance_lead = distance_lead
    self.enabled = enabled
    self.only_lead2 = only_lead2
    self.only_radar = only_radar
    self.e2e = e2e
    self.personality = personality
    self.force_decel = force_decel

    self.rk = Ratekeeper(self.rate, print_delay_threshold=100.0)
    self.ts = 1. / self.rate
    time.sleep(0.1)
    self.sm = messaging.SubMaster(['longitudinalPlan'])

    from opendbc.car.honda.values import CAR
    from opendbc.car.honda.interface import CarInterface

    self.planner = LongitudinalPlanner(CarInterface.get_non_essential_params(CAR.HONDA_CIVIC), init_v=self.speed)

  @property
  def current_time(self):
    return float(self.rk.frame) / self.rate

  def step(self, v_lead=0.0, prob_lead=1.0, v_cruise=50., pitch=0.0, prob_throttle=1.0, model_lead=None):
    # ******** publish a fake model going straight and fake calibration ********
    # note that this is worst case for MPC, since model will delay long mpc by one time step
    radar = messaging.new_message('radarState')
    control = messaging.new_message('controlsState')
    ss = messaging.new_message('selfdriveState')
    car_state = messaging.new_message('carState')
    lp = messaging.new_message('liveParameters')
    car_control = messaging.new_message('carControl')
    model = messaging.new_message('modelV2')
    a_lead = (v_lead - self.v_lead_prev)/self.ts
    self.v_lead_prev = v_lead

    if self.lead_relevancy:
      d_rel = np.maximum(0., self.distance_lead - self.distance)
      v_rel = v_lead - self.speed
      if self.only_radar:
        status = True
      elif prob_lead > .5:
        status = True
      else:
        status = False
    else:
      d_rel = 200.
      v_rel = 0.
      prob_lead = 0.0
      status = False

    lead = log.RadarState.LeadData.new_message()
    lead.dRel = float(d_rel)
    lead.yRel = 0.0
    lead.vRel = float(v_rel)
    lead.aRel = float(a_lead - self.acceleration)
    lead.vLead = float(v_lead)
    if self.radar_track:
      if self.track is None:
        self.track = Track(0, float(v_lead), KalmanParams(DT_MDL))
      self.track.update(float(d_rel), 0.0, float(v_rel), float(v_lead), 1.0)
      lead.vLeadK = self.track.vLeadK
      lead.aLeadK = self.track.aLeadK
      lead.aLeadTau = float(self.track.aLeadTau.x)
    else:
      lead.vLeadK = float(v_lead)
      lead.aLeadK = float(a_lead)
      # TODO use real radard logic for this
      lead.aLeadTau = float(_LEAD_ACCEL_TAU)
    lead.status = status
    lead.modelProb = 0.0 if self.only_radar else float(prob_lead)  # lead2pnw: a radar-only lead has no model prob
    if not self.only_lead2:
      radar.radarState.leadOne = lead
    radar.radarState.leadTwo = lead

    # Simulate model predicting slightly faster speed
    # this is to ensure lead policy is effective when model
    # does not predict slowdown in e2e mode
    position = log.XYZTData.new_message()
    position.x = [float(x) for x in (self.speed + 0.5) * np.array(ModelConstants.T_IDXS)]
    model.modelV2.position = position
    model.modelV2.action.desiredAcceleration = float(self.acceleration + 0.1)
    velocity = log.XYZTData.new_message()
    velocity.x = [float(x) for x in (self.speed + 0.5) * np.ones_like(ModelConstants.T_IDXS)]
    velocity.x[0] = float(self.speed) # always start at current speed
    model.modelV2.velocity = velocity
    acceleration = log.XYZTData.new_message()
    acceleration.x = [float(x) for x in np.zeros_like(ModelConstants.T_IDXS)]
    model.modelV2.acceleration = acceleration
    model.modelV2.meta.disengagePredictions.gasPressProbs = [float(prob_throttle) for _ in range(6)]

    # lead2pnw: the model's lead trajectory, (v, a) at ModelConstants.LEAD_T_IDXS, as commaai 783741475 does in its harness.
    # None = no model lead (leadsV3 with prob 0, so the MPC uses radar alone): the old maneuvers keep testing the radar
    # reaction. The model never sees a radar-only lead (only_radar).
    model_prob = 0.0 if model_lead is None else float(prob_lead)
    model_v, model_a = model_lead if model_lead is not None else (np.full(len(ModelConstants.LEAD_T_IDXS), v_lead), np.zeros(6))
    # the model sees the lead's speed NOW (so it is the same car as the radar lead); only its prediction can be wrong
    model_v = np.maximum(0., np.asarray(model_v, dtype=float) - model_v[0] + v_lead)
    model_x = d_rel + RADAR_TO_CAMERA + np.cumsum(np.diff(ModelConstants.LEAD_T_IDXS, prepend=0.) * np.asarray(model_v))
    for j, ml in enumerate(model.modelV2.init('leadsV3', len(ModelConstants.LEAD_T_OFFSETS))):
      ml.prob = 0.0 if self.only_radar or (self.only_lead2 and j != 1) else model_prob
      ml.probTime = ModelConstants.LEAD_T_OFFSETS[j]
      ml.t = ModelConstants.LEAD_T_IDXS
      ml.x = [float(x) for x in model_x]
      ml.y = [0.0] * len(ModelConstants.LEAD_T_IDXS)
      ml.v = [float(v) for v in model_v]
      ml.a = [float(a) for a in model_a]

    control.controlsState.longControlState = LongCtrlState.pid if self.enabled else LongCtrlState.off
    ss.selfdriveState.experimentalMode = self.e2e
    ss.selfdriveState.personality = self.personality
    control.controlsState.forceDecel = self.force_decel
    car_state.carState.vEgo = float(self.speed)
    car_state.carState.standstill = bool(self.speed < 0.01)
    car_state.carState.vCruise = float(v_cruise * 3.6)
    car_control.carControl.orientationNED = [0., float(pitch), 0.]

    # ******** get controlsState messages for plotting ***
    sm = {'radarState': radar.radarState,
          'carState': car_state.carState,
          'carControl': car_control.carControl,
          'controlsState': control.controlsState,
          'selfdriveState': ss.selfdriveState,
          'liveParameters': lp.liveParameters,
          'modelV2': model.modelV2}
    # The planner is handed a plain dict here, but pnw code reads SubMaster's `alive`/`valid` maps on
    # it -- longitudinal_planner.py:222 `sm.alive['mapdOut']` (tightfollow2pnw) and :132
    # `sm.valid['carState']` (leadlossgate2pnw). A dict has neither, so every one of the 18
    # test_following_distance variants died with `AttributeError: 'dict' object has no attribute
    # 'alive'` -- i.e. the test that validates our own follow distance had been dead since those
    # features landed, and it read as an upstream harness problem.
    #
    # Give the dict the two maps rather than teaching the planner to cope without a SubMaster: this
    # is a test harness, and the planner's assumption is correct in production. Every key present in
    # `sm` is alive and valid; anything absent is neither, which is what a real SubMaster would say.
    sm = _PlantSubMaster(sm)
    self.planner.update(sm)
    self.acceleration = self.planner.output_a_target
    if self.planner.output_should_stop:
      self.acceleration = min(-0.5, self.acceleration)
    self.speed = self.speed + self.acceleration * self.ts
    self.should_stop = self.planner.output_should_stop
    fcw = self.planner.fcw
    self.distance_lead = self.distance_lead + v_lead * self.ts

    # ******** run the car ********
    #print(self.distance, speed)
    if self.speed <= 0:
      self.speed = 0
      self.acceleration = 0
    self.distance = self.distance + self.speed * self.ts

    # *** radar model ***
    if self.lead_relevancy:
      d_rel = np.maximum(0., self.distance_lead - self.distance)
      v_rel = v_lead - self.speed
    else:
      d_rel = 200.
      v_rel = 0.

    # print at 5hz
    # if (self.rk.frame % (self.rate // 5)) == 0:
    #   print("%2.2f sec   %6.2f m  %6.2f m/s  %6.2f m/s2   lead_rel: %6.2f m  %6.2f m/s"
    #         % (self.current_time, self.distance, self.speed, self.acceleration, d_rel, v_rel))


    # ******** update prevs ********
    self.rk.monitor_time()

    return {
      "distance": self.distance,
      "speed": self.speed,
      "acceleration": self.acceleration,
      "should_stop": self.should_stop,
      "distance_lead": self.distance_lead,
      "fcw": fcw,
    }

# simple engage in standalone mode
def plant_thread():
  plant = Plant()
  while 1:
    plant.step()


if __name__ == "__main__":
  plant_thread()
