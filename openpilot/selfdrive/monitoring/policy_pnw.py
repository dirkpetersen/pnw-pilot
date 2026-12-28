"""The driver monitoring of 3devpnw (0.11.1), owner decision 2026-12-27: exactly that behaviour, on the messages of 0.11.3.

This is selfdrive/monitoring/helpers.py of 3devpnw 9e057355b. It does NOT build on upstream's policy.py on purpose: a merge there must not
change our numbers or rules. Only the output differs: get_state_packet fills the 0.11.3 message, and selfdrived makes the events from it.
Proof against the old code: test_dm_golden_pnw.py. The numbers belong to the old camera model (modeld/models/dmonitoring_model.onnx, 3e7b31df).
"""
from math import atan2, radians
import numpy as np

from openpilot.cereal import log
from opendbc.car.structs import car
import openpilot.cereal.messaging as messaging
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.common.realtime import DT_DMON
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params, UnknownKeyName
from openpilot.common.stat_live import RunningStatFilter
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.monitoring.dm_config import load_dm_timeouts, TIER_DEFAULTS
from openpilot.common.transformations.camera import DEVICE_CAMERAS

EventName = log.OnroadEvent.EventName
MonitoringPolicy = log.DriverMonitoringState.MonitoringPolicy

# ******************************************************************************************
#  NOTE: To fork maintainers.
#  Disabling or nerfing safety features will get you and your users banned from our servers.
#  We recommend that you do not change these numbers from the defaults.
# ******************************************************************************************

class PnwDriverMonitorSettings:
  def __init__(self):
    self._DT_DMON = DT_DMON
    # ref (page15-16): https://eur-lex.europa.eu/legal-content/EN/TXT/PDF/?uri=CELEX:42018X1947&rid=2
    self._AWARENESS_TIME = 30. # passive wheeltouch total timeout
    self._AWARENESS_PRE_TIME_TILL_TERMINAL = 15.
    self._AWARENESS_PROMPT_TIME_TILL_TERMINAL = 6.
    self._DISTRACTED_TIME = 11. # active monitoring total timeout
    self._DISTRACTED_PRE_TIME_TILL_TERMINAL = 8.
    self._DISTRACTED_PROMPT_TIME_TILL_TERMINAL = 6.

    self._FACE_THRESHOLD = 0.7
    self._EYE_THRESHOLD = 0.65
    self._SG_THRESHOLD = 0.9
    self._BLINK_THRESHOLD = 0.865
    # BluePilot: phone threshold raised 0.5 -> 0.6 to reduce false positives
    self._PHONE_THRESH = 0.6
    # End BluePilot
    # sleep2pnw: ported from commaai 5ae0da0e4/f14f4ca60 (threshold) and ad0171a72 (lockout). sleepProb is the sigmoid
    # of the DM model's sleep_prob_{lhd,rhd} slice (0..1). 0.5 is commaai's value for its newer model; on our model an
    # awake driver reads max 0.025 over 10 laptop log segments. Sleep has its OWN counter with the strict stock timers
    # (_DISTRACTED_TIME 11 s, green at 3 s, orange at 5 s); DmMode and dm.json never stretch it.
    self._SLEEP_THRESH = 0.5
    self._EXCESSIVE_SLEEP_ALERT_LOCKOUT_COUNT = 15  # sleep green alerts before engagement is blocked until ignition cycle
    self._SLEEP_ALERT_1_CNT_COOLDOWN = int(20. / self._DT_DMON)  # one count per 20 s at most

    self._POSE_PITCH_THRESHOLD = 0.3133
    self._POSE_PITCH_THRESHOLD_SLACK = 0.3237
    self._POSE_PITCH_THRESHOLD_STRICT = self._POSE_PITCH_THRESHOLD
    self._POSE_YAW_THRESHOLD = 0.4020
    self._POSE_YAW_THRESHOLD_SLACK = 0.5042
    self._POSE_YAW_THRESHOLD_STRICT = self._POSE_YAW_THRESHOLD
    # dmturn2pnw: ported from commaai 5dcaf3bef. Above 30 deg steering, allow part of the head yaw into the turn.
    self._POSE_YAW_MIN_STEER_DEG = 30
    self._POSE_YAW_STEER_FACTOR = 0.15
    self._POSE_YAW_STEER_MAX_OFFSET = 0.3927
    self._PITCH_NATURAL_OFFSET = 0.011 # initial value before offset is learned
    self._PITCH_NATURAL_THRESHOLD = 0.449
    self._YAW_NATURAL_OFFSET = 0.075 # initial value before offset is learned
    self._PITCH_NATURAL_VAR = 3*0.01
    self._YAW_NATURAL_VAR = 3*0.05
    self._PITCH_MAX_OFFSET = 0.124
    self._PITCH_MIN_OFFSET = -0.0881
    self._YAW_MAX_OFFSET = 0.289
    self._YAW_MIN_OFFSET = -0.0246

    self._DCAM_UNCERTAIN_ALERT_THRESHOLD = 0.1
    self._DCAM_UNCERTAIN_ALERT_COUNT = int(60  / self._DT_DMON)
    # PNW glare: reset the "DM camera uncertain" nag after 2 s of clear vision instead of 20 s (ports
    # commaai 4ecbdb0d7a). Diagnostic-only, but stops the offroad nag flapping on transient side-sun.
    self._DCAM_UNCERTAIN_RESET_COUNT = int(2   / self._DT_DMON)
    # PNW glare (2026-07-06, I-82 westbound low sun): side/back sunlight washes the DM image so pose std
    # spikes -> the model is judged "uncertain" -> monitoring drops OUT of the relaxed dual-counter ACTIVE
    # mode into the stock PASSIVE wheel-touch mode within 10 s (the "DM going mad" the driver reports).
    # The relaxed tier timeouts only apply in active mode, so glare bypasses them entirely. Two knobs
    # keep it in active mode through a glare burst (docs/GLARE.md Layer C band-aid; safety tradeoff noted
    # there): tolerate noisier pose before counting a frame "high std", and wait 3x longer before the
    # passive fallback. faceProb cutoff (0.7) left alone — lowering it is the riskiest (masks real
    # inattention on a fully washed-out face).
    self._POSESTD_THRESHOLD = 0.45  # was 0.3 — tolerate more pose uncertainty under glare
    self._HI_STD_FALLBACK_TIME = int(30  / self._DT_DMON)  # was 10s — wait 30s of sustained uncertainty before wheel-touch fallback
    # PNW glare round 2 (2026-07-06 log review, routes 92/93): the pose-std knobs above WORK (hiStdCount
    # ~0 all hour) but face loss has ZERO debounce — one frame of faceProb<=0.7 (direct side sun washes it
    # to 0.27-0.45) flips DM to passive wheel-touch mode instantly (faceLost% == passive% frame-for-frame
    # in every segment). Grace window: a face lost for less than this (after having been seen) is treated
    # as still present for MODE/decay purposes only — distraction detection still requires a real face.
    # Safety tradeoff accepted by the driver ("less aggressive, if in doubt"); see docs/GLARE.md.
    self._FACE_LOST_GRACE_TIME = int(30 / self._DT_DMON)   # glare burst tolerance before passive fallback
    self._DISTRACTED_FILTER_TS = 0.25  # 0.6Hz

    self._POSE_CALIB_MIN_SPEED = 13  # 30 mph
    self._POSE_OFFSET_MIN_COUNT = int(60 / self._DT_DMON)  # valid data counts before calibration completes, 1min cumulative
    self._POSE_OFFSET_MAX_COUNT = int(360 / self._DT_DMON)  # stop deweighting new data after 6 min, aka "short term memory"

    self._WHEELPOS_CALIB_MIN_SPEED = 11
    self._WHEELPOS_THRESHOLD = 0.5
    self._WHEELPOS_FILTER_MIN_COUNT = int(15 / self._DT_DMON) # allow 15 seconds to converge wheel side
    self._WHEELPOS_DATA_AVG = 0.03
    self._WHEELPOS_DATA_VAR = 3*5.5e-5
    self._WHEELPOS_MAX_COUNT = -1

    self._RECOVERY_FACTOR_MAX = 5.  # relative to minus step change
    self._RECOVERY_FACTOR_MIN = 1.25  # relative to minus step change

    # BluePilot: terminal alert lockout raised 3 -> 10 (cumulative duration unchanged at 30s)
    self._MAX_TERMINAL_ALERTS = 10  # not allowed to engage after this many terminal alerts
    self._MAX_TERMINAL_DURATION = int(30 / self._DT_DMON)  # not allowed to engage after 30s of terminal alerts
    # End BluePilot

    # PNW: dual-counter DM (pose + phone counters, snap-back recovery). The TIMEOUT MAGNITUDES do
    # not live here: strict defaults come from selfdrive/monitoring/dm_config.py and any personal
    # loosening lives only in the device-local /data/pnw/dm.json (dm-variable; see docs/pnw/DM-VARIABLE.md).
    # Only the pre/prompt lead times and the recovery debounce are in-source:
    self._POSE_DISTRACTED_PRE_TIME_TILL_TERMINAL = 60.       # green at 60s before terminal
    self._POSE_DISTRACTED_PROMPT_TIME_TILL_TERMINAL = 30.    # orange at 30s before terminal
    self._PHONE_DISTRACTED_PRE_TIME_TILL_TERMINAL = 120.     # green at 120s before terminal
    self._PHONE_DISTRACTED_PROMPT_TIME_TILL_TERMINAL = 60.   # orange at 60s before terminal
    self._RECOVERY_DEBOUNCE_FRAMES = int(2.0 / self._DT_DMON)  # 2s of non-distraction → snap to 1.0
    # End BluePilot

class DistractedType:

  NOT_DISTRACTED = 0
  DISTRACTED_POSE = 1 << 0
  DISTRACTED_BLINK = 1 << 1
  DISTRACTED_PHONE = 1 << 2
  DISTRACTED_SLEEP = 1 << 3  # sleep2pnw

class SleepEvidence:  # sleep2pnw: what one driverStateV2 frame says about sleep
  UNKNOWN = 0  # no face, high pose std, or no data: the sleep counter holds
  AWAKE = 1    # face seen, low pose std, valid sleepProb at or below the threshold
  ASLEEP = 2   # face seen, low pose std, sleepProb above the threshold; or sleepProb invalid (any face state)

DM_ALERT_LEVEL = {
  EventName.driverDistracted1: 1, EventName.driverUnresponsive1: 1,
  EventName.driverDistracted2: 2, EventName.driverUnresponsive2: 2,
  EventName.driverDistracted3: 3, EventName.driverUnresponsive3: 3,
}
SLEEP_ALERT = {1: EventName.driverDistracted1, 2: EventName.driverDistracted2, 3: EventName.driverDistracted3}

class DriverPose:
  def __init__(self, settings):
    pitch_filter_raw_priors = (settings._PITCH_NATURAL_OFFSET, settings._PITCH_NATURAL_VAR, 2)
    yaw_filter_raw_priors = (settings._YAW_NATURAL_OFFSET, settings._YAW_NATURAL_VAR, 2)
    self.yaw = 0.
    self.pitch = 0.
    self.roll = 0.
    self.yaw_std = 0.
    self.pitch_std = 0.
    self.roll_std = 0.
    self.pitch_offseter = RunningStatFilter(raw_priors=pitch_filter_raw_priors, max_trackable=settings._POSE_OFFSET_MAX_COUNT)
    self.yaw_offseter = RunningStatFilter(raw_priors=yaw_filter_raw_priors, max_trackable=settings._POSE_OFFSET_MAX_COUNT)
    self.calibrated = False
    self.low_std = True
    self.cfactor_pitch = 1.
    self.cfactor_yaw = 1.
    self.steer_yaw_offset = 0.  # dmturn2pnw

class DriverProb:
  def __init__(self, raw_priors, max_trackable):
    self.prob = 0.
    self.prob_offseter = RunningStatFilter(raw_priors=raw_priors, max_trackable=max_trackable)
    self.prob_calibrated = False

class DriverBlink:
  def __init__(self):
    self.left = 0.
    self.right = 0.


# model output refers to center of undistorted+leveled image
EFL = 598.0 # focal length in K
cam = DEVICE_CAMERAS[("tici", "ar0231")] # corrected image has same size as raw
W, H = (cam.cabin.width, cam.cabin.height)  # corrected image has same size as raw

def face_orientation_from_net(angles_desc, pos_desc, rpy_calib):
  # the output of these angles are in device frame
  # so from driver's perspective, pitch is up and yaw is right

  pitch_net, yaw_net, roll_net = angles_desc

  face_pixel_position = ((pos_desc[0]+0.5)*W, (pos_desc[1]+0.5)*H)
  yaw_focal_angle = atan2(face_pixel_position[0] - W//2, EFL)
  pitch_focal_angle = atan2(face_pixel_position[1] - H//2, EFL)

  pitch = pitch_net + pitch_focal_angle
  yaw = -yaw_net + yaw_focal_angle

  # no calib for roll
  pitch -= rpy_calib[1]
  yaw -= rpy_calib[2]
  return roll_net, pitch, yaw


def to_percent(v):
  return 0 if v != v else int(min(max(v * 100., 0.), 100.))  # NaN reads as 0


class PnwDriverMonitoring:
  def __init__(self, rhd_saved=False, settings=None, always_on=False):
    # init policy settings
    self.settings = settings if settings is not None else PnwDriverMonitorSettings()

    # init driver status
    wheelpos_filter_raw_priors = (self.settings._WHEELPOS_DATA_AVG, self.settings._WHEELPOS_DATA_VAR, 2)
    self.wheelpos = DriverProb(raw_priors=wheelpos_filter_raw_priors, max_trackable=self.settings._WHEELPOS_MAX_COUNT)
    self.pose = DriverPose(settings=self.settings)
    self.blink = DriverBlink()
    self.phone_prob = 0.
    self.sleep_prob = 0.  # sleep2pnw
    self.sleep_prob_invalid_cnt = 0

    self.always_on = always_on
    self.distracted_types = []
    self.driver_distracted = False
    self.driver_distraction_filter = FirstOrderFilter(0., self.settings._DISTRACTED_FILTER_TS, self.settings._DT_DMON)
    self.wheel_on_right = False
    self.wheel_on_right_last = None
    self.wheel_on_right_default = rhd_saved
    self.face_detected = False
    # PNW glare: face-loss grace. Starts EXPIRED (no face seen yet this drive -> no free grace window);
    # arms only after a face has actually been detected. face_detected_deb is face_detected debounced by
    # the grace and is what mode-switching/awareness-decay consume; raw face_detected still gates all
    # distraction detection and pose calibration.
    self.face_lost_cnt = self.settings._FACE_LOST_GRACE_TIME + 1
    self.face_detected_deb = False
    self.terminal_alert_cnt = 0
    self.terminal_time = 0
    self.step_change = 0.
    self.active_monitoring_mode = True
    self.is_model_uncertain = False
    self.hi_stds = 0
    self.threshold_pre = self.settings._DISTRACTED_PRE_TIME_TILL_TERMINAL / self.settings._DISTRACTED_TIME
    self.threshold_prompt = self.settings._DISTRACTED_PROMPT_TIME_TILL_TERMINAL / self.settings._DISTRACTED_TIME
    self.dcam_uncertain_cnt = 0
    self.dcam_uncertain_alerted = False # once per drive, selfdrived shows the offroad alert
    self.dcam_reset_cnt = 0

    self.params = Params()
    self.too_distracted = self.params.get_bool("DriverTooDistracted")

    # PNW: dual-counter state (decay steps + pre/prompt thresholds are set by DmMode, see below)
    self.awareness_pose = 1.
    self.awareness_phone = 1.
    self._pose_clear_frames = 0
    self._phone_clear_frames = 0
    # sleep2pnw: sleep counter, fixed strict timers (not part of _apply_dm_timeouts on purpose)
    s = self.settings
    self.awareness_sleep = 1.
    self._sleep_step = s._DT_DMON / s._DISTRACTED_TIME
    self._sleep_threshold_pre = s._DISTRACTED_PRE_TIME_TILL_TERMINAL / s._DISTRACTED_TIME
    self._sleep_threshold_prompt = s._DISTRACTED_PROMPT_TIME_TILL_TERMINAL / s._DISTRACTED_TIME
    self.sleep_alert_1_cnt = 0
    self.sleep_alert_1_cnt_cooldown = 0
    self.sleep_lvl = 0
    self.sleep_evidence = SleepEvidence.UNKNOWN
    self._sleep_awake_frames = 0
    self._sleep_brake_ack = False  # brake pressed during a red sleep alert, after the last ASLEEP frame
    self.sleep_active = False  # the sleep counter ran this frame (engaged, or always-on in a driving gear)
    self.demo = False          # Driver View preview: the sleep counter does not run (no lockout, no telemetry)
    # DisableSleepDetection (opt-out, set by dmonitoringd): the counter still runs for dmSleep telemetry, but sleep makes
    # no alert, no forceDecel, no tooDistracted and no lockout
    self.sleep_disabled = False
    self.driver_interacting = False  # only for the message

    # dmroad2pnw: 3-way driver-monitoring timeout selector (param DmMode). _apply_dm_timeouts() derives
    # the pose/phone decay steps + pre/prompt thresholds from the effective timeout; only the ACTIVE
    # dual-counter path consumes them, so passive wheel-touch and every GLARE knob are left untouched.
    #   0=Off      -> Default: standard timeouts everywhere (fork recovery rules still apply) (_DISTRACTED_TIME)
    #   1=Highway  -> highway tier timeouts on freeway|divided-2-lane, Default timeouts elsewhere (90 s hold)
    #   2=Relaxed  -> relaxed tier timeouts everywhere
    # The tier timeout MAGNITUDES are not in this source: strict defaults live in dm_config.py and
    # personal values come only from the device-local /data/pnw/dm.json (dm-variable).
    self.mem_params = Params("/dev/shm/params")
    self._ROAD_HOLD_FRAMES = int(90. / self.settings._DT_DMON)   # keep last road verdict 90 s through map dropouts
    self._DM_REFRESH_FRAMES = int(1.0 / self.settings._DT_DMON)  # re-read mode/road ~1 Hz, not every frame
    self._dm_refresh_cnt = self._DM_REFRESH_FRAMES               # force a read on the first cycle
    self._road_relaxed = False
    self._road_hold_frames = self._ROAD_HOLD_FRAMES              # start expired -> strict until a definite verdict
    self._read_failed: set[str] = set()
    self._dm_mode = self._read_dm_mode()
    # dm-variable: timeout tiers from /data/pnw/dm.json (see docs/pnw/DM-VARIABLE.md). One read at process
    # start resolves (a) the JSON 'mode' tier — an explicit opt-in that takes precedence over the
    # DmMode param, with its highway variant road-gated exactly like DmMode=1 — and (b) the timeout
    # values every relaxed regime uses (strict dm_config defaults when the file is absent; relaxed
    # values beyond the defaults require relaxed.enabled). load_dm_timeouts never raises, but a DM
    # crash is a safety event so guard anyway.
    try:
      _dm_cfg = load_dm_timeouts(warn=cloudlog.warning)
    except Exception:
      cloudlog.exception("dm-variable: tier config load failed, using strict defaults")
      _dm_cfg = {"tier": None, "highway": TIER_DEFAULTS["highway"], "relaxed": TIER_DEFAULTS["relaxed"]}
    self._dm_tier = _dm_cfg["tier"]
    self._dm_highway_t = _dm_cfg["highway"]
    self._dm_relaxed_t = _dm_cfg["relaxed"]
    if self._dm_tier is not None:
      cloudlog.warning(f"dm-variable: JSON tier active: {self._dm_tier[0]} pose={self._dm_tier[1]:g}s phone={self._dm_tier[2]:g}s")
    self._apply_dm_timeouts()
    # End BluePilot

    self._reset_awareness()
    self._set_timers(active_monitoring=True)
    self._reset_events()

  def _reset_awareness(self):
    self.awareness = 1.
    self.awareness_active = 1.
    self.awareness_passive = 1.
    # BluePilot: reset dual counters
    self.awareness_pose = 1.
    self.awareness_phone = 1.
    self._pose_clear_frames = 0
    self._phone_clear_frames = 0
    # End BluePilot

  def _reset_events(self):
    self.current_events = Events()

  def _set_timers(self, active_monitoring):
    if self.active_monitoring_mode and self.awareness <= self.threshold_prompt:
      if active_monitoring:
        self.step_change = self.settings._DT_DMON / self.settings._DISTRACTED_TIME
      else:
        self.step_change = 0.
      return  # no exploit after orange alert
    elif self.awareness <= 0.:
      return

    if active_monitoring:
      # when falling back from passive mode to active mode, reset awareness to avoid false alert
      if not self.active_monitoring_mode:
        self.awareness_passive = self.awareness
        self.awareness = self.awareness_active

      self.threshold_pre = self.settings._DISTRACTED_PRE_TIME_TILL_TERMINAL / self.settings._DISTRACTED_TIME
      self.threshold_prompt = self.settings._DISTRACTED_PROMPT_TIME_TILL_TERMINAL / self.settings._DISTRACTED_TIME
      self.step_change = self.settings._DT_DMON / self.settings._DISTRACTED_TIME
      self.active_monitoring_mode = True
    else:
      if self.active_monitoring_mode:
        self.awareness_active = self.awareness
        self.awareness = self.awareness_passive

      self.threshold_pre = self.settings._AWARENESS_PRE_TIME_TILL_TERMINAL / self.settings._AWARENESS_TIME
      self.threshold_prompt = self.settings._AWARENESS_PROMPT_TIME_TILL_TERMINAL / self.settings._AWARENESS_TIME
      self.step_change = self.settings._DT_DMON / self.settings._AWARENESS_TIME
      self.active_monitoring_mode = False

  def _set_policy(self, brake_disengage_prob, car_speed):
    bp = brake_disengage_prob
    k1 = max(-0.00156*((car_speed-16)**2)+0.6, 0.2)
    bp_normal = max(min(bp / k1, 0.5),0)
    self.pose.cfactor_pitch = np.interp(bp_normal, [0, 0.5],
                                           [self.settings._POSE_PITCH_THRESHOLD_SLACK,
                                            self.settings._POSE_PITCH_THRESHOLD_STRICT]) / self.settings._POSE_PITCH_THRESHOLD
    self.pose.cfactor_yaw = np.interp(bp_normal, [0, 0.5],
                                           [self.settings._POSE_YAW_THRESHOLD_SLACK,
                                            self.settings._POSE_YAW_THRESHOLD_STRICT]) / self.settings._POSE_YAW_THRESHOLD

  def _get_distracted_types(self):
    distracted_types = []

    if not self.pose.calibrated:
      pitch_error = self.pose.pitch - self.settings._PITCH_NATURAL_OFFSET
      yaw_error = self.pose.yaw - self.settings._YAW_NATURAL_OFFSET
    else:
      pitch_error = self.pose.pitch - min(max(self.pose.pitch_offseter.filtered_stat.mean(),
                                                       self.settings._PITCH_MIN_OFFSET), self.settings._PITCH_MAX_OFFSET)
      yaw_error = self.pose.yaw - min(max(self.pose.yaw_offseter.filtered_stat.mean(),
                                                    self.settings._YAW_MIN_OFFSET), self.settings._YAW_MAX_OFFSET)
    pitch_error = 0 if pitch_error > 0 else abs(pitch_error) # no positive pitch limit
    # dmturn2pnw: ported from commaai 5dcaf3bef; the steering allowance only applies toward the turn
    if yaw_error * self.pose.steer_yaw_offset > 0:
      yaw_error = max(abs(yaw_error) - min(abs(self.pose.steer_yaw_offset), self.settings._POSE_YAW_STEER_MAX_OFFSET), 0.)
    else:
      yaw_error = abs(yaw_error)

    pitch_threshold = self.settings._POSE_PITCH_THRESHOLD * self.pose.cfactor_pitch if self.pose.calibrated else self.settings._PITCH_NATURAL_THRESHOLD
    yaw_threshold = self.settings._POSE_YAW_THRESHOLD * self.pose.cfactor_yaw

    if pitch_error > pitch_threshold or yaw_error > yaw_threshold:
      distracted_types.append(DistractedType.DISTRACTED_POSE)

    if (self.blink.left + self.blink.right)*0.5 > self.settings._BLINK_THRESHOLD:
      distracted_types.append(DistractedType.DISTRACTED_BLINK)

    if self.phone_prob > self.settings._PHONE_THRESH:
      distracted_types.append(DistractedType.DISTRACTED_PHONE)

    if self.sleep_prob > self.settings._SLEEP_THRESH and not self.sleep_disabled:
      distracted_types.append(DistractedType.DISTRACTED_SLEEP)

    return distracted_types

  def _apply_dm_timeouts(self):
    # dmroad2pnw: map (DmMode, road verdict) -> effective pose/phone timeout, then recompute the decay
    # step and pre/prompt thresholds. Counters are normalized 0..1 fractions that persist across a regime
    # change, so switching (e.g. freeway->city, or relaxed->off) only changes the rate/thresholds — the
    # worst case on a downshift is an immediate orange PROMPT, never a jump straight to terminal lockout.
    s = self.settings
    # pre/prompt lead times (green/orange before terminal) are the same for both relaxed regimes
    pose_pre, pose_prompt   = s._POSE_DISTRACTED_PRE_TIME_TILL_TERMINAL,  s._POSE_DISTRACTED_PROMPT_TIME_TILL_TERMINAL
    phone_pre, phone_prompt = s._PHONE_DISTRACTED_PRE_TIME_TILL_TERMINAL, s._PHONE_DISTRACTED_PROMPT_TIME_TILL_TERMINAL
    # Effective (pose_t, phone_t): the tier values come from dm_config (strict defaults unless the
    # device-local dm.json says otherwise). The JSON 'mode' tier takes precedence over DmMode; its
    # highway variant is road-gated exactly like DmMode=1 (freeway|divided-2-lane, 90 s hold), and
    # off a qualifying road it falls to the Default timeouts — never through to a looser DmMode regime.
    tier_t = None
    if self._dm_tier is not None:                         # dm-variable: explicit JSON tier opt-in
      name, pose_j, phone_j = self._dm_tier
      if name == "relaxed" or (name == "highway" and self._road_relaxed):
        tier_t = (pose_j, phone_j)
    elif self._dm_mode == 2:                              # Relaxed everywhere
      tier_t = self._dm_relaxed_t
    elif self._dm_mode == 1 and self._road_relaxed:       # Highway, on a qualifying road
      tier_t = self._dm_highway_t
    if tier_t is not None:
      pose_t, phone_t = tier_t
      # lead times capped so short timeouts keep a sane green/orange progression (pre <= t/2, prompt <= t/4)
      pose_pre,  pose_prompt  = min(pose_pre,  pose_t / 2.),  min(pose_prompt,  pose_t / 4.)
      phone_pre, phone_prompt = min(phone_pre, phone_t / 2.), min(phone_prompt, phone_t / 4.)
    else:                                                 # Off / off a qualifying road -> Default timeouts
      pose_t = phone_t = s._DISTRACTED_TIME
      pose_pre = phone_pre = s._DISTRACTED_PRE_TIME_TILL_TERMINAL
      pose_prompt = phone_prompt = s._DISTRACTED_PROMPT_TIME_TILL_TERMINAL
    self._pose_step  = s._DT_DMON / pose_t
    self._phone_step = s._DT_DMON / phone_t
    self._pose_threshold_pre     = pose_pre    / pose_t
    self._pose_threshold_prompt  = pose_prompt / pose_t
    self._phone_threshold_pre    = phone_pre   / phone_t
    self._phone_threshold_prompt = phone_prompt / phone_t

  def _log_read_error(self, what):
    if what not in self._read_failed:
      self._read_failed.add(what)
      cloudlog.exception(f"dmroad2pnw: {what} cannot be read, driver monitoring uses the standard limits")

  def _read_dm_mode(self) -> int:
    try:
      return int(self.params.get("DmMode", return_default=True) or 0)
    except (UnknownKeyName, ValueError, TypeError):
      self._log_read_error("DmMode")
      return 0

  def _refresh_dm_mode(self):
    # dmroad2pnw: throttled (~1 Hz) re-read of the DmMode selector + mapd road class, with a 90 s hold on
    # the last definite road verdict so brief map/GPS dropouts (tunnels, unmapped stretches) don't yank
    # the timeout strict at speed. Cheap tmpfs reads; recompute only when the effective regime changes.
    self._dm_refresh_cnt += 1
    if self._dm_refresh_cnt < self._DM_REFRESH_FRAMES:
      return
    self._dm_refresh_cnt = 0

    mode = self._read_dm_mode()

    road_relaxed = self._road_relaxed
    # road class matters in DmMode Highway AND for the JSON highway tier (same gate for both)
    json_highway = self._dm_tier is not None and self._dm_tier[0] == "highway"
    if mode == 1 or json_highway:
      try:
        ctx = self.mem_params.get("RoadContext", return_default=True) or ""
        one_way = (self.mem_params.get("MapOneWay", return_default=True) or "") == "1"
        lanes = int(self.mem_params.get("MapLanes", return_default=True) or 0)
      except (UnknownKeyName, ValueError, TypeError):
        # keys not yet registered (running before the params_pyx.so rebuild) or malformed ->
        # treat as unknown road so the 90 s hold falls strict; never crashes the DM loop.
        self._log_read_error("road class")
        ctx, one_way, lanes = "", False, 0
      divided_multilane = one_way and lanes >= 2
      if ctx == "freeway" or divided_multilane:
        road_relaxed = True
        self._road_hold_frames = 0
      elif ctx == "city":
        road_relaxed = False
        self._road_hold_frames = 0
      else:  # unknown / no map -> hold the last verdict up to 90 s, then fall strict
        self._road_hold_frames += self._DM_REFRESH_FRAMES
        if self._road_hold_frames >= self._ROAD_HOLD_FRAMES:
          road_relaxed = False

    if mode != self._dm_mode or road_relaxed != self._road_relaxed:
      self._dm_mode = mode
      self._road_relaxed = road_relaxed
      self._apply_dm_timeouts()

  def _update_states(self, driver_state, cal_rpy, car_speed, op_engaged, standstill, demo_mode=False, steering_angle_deg=0.):
    self.sleep_evidence = SleepEvidence.UNKNOWN  # sleep2pnw: set below only when this frame says something
    rhd_pred = driver_state.wheelOnRightProb
    # calibrates only when there's movement and either face detected
    if car_speed > self.settings._WHEELPOS_CALIB_MIN_SPEED and (driver_state.leftDriverData.faceProb > self.settings._FACE_THRESHOLD or
                                          driver_state.rightDriverData.faceProb > self.settings._FACE_THRESHOLD):
      self.wheelpos.prob_offseter.push_and_update(rhd_pred)

    self.wheelpos.prob_calibrated = self.wheelpos.prob_offseter.filtered_stat.n > self.settings._WHEELPOS_FILTER_MIN_COUNT

    if self.wheelpos.prob_calibrated or demo_mode:
      self.wheel_on_right = self.wheelpos.prob_offseter.filtered_stat.M > self.settings._WHEELPOS_THRESHOLD
    else:
      self.wheel_on_right = self.wheel_on_right_default # use default/saved if calibration is unfinished
    # make sure no switching when engaged
    if op_engaged and self.wheel_on_right_last is not None and self.wheel_on_right_last != self.wheel_on_right and not demo_mode:
      self.wheel_on_right = self.wheel_on_right_last
    driver_data = driver_state.rightDriverData if self.wheel_on_right else driver_state.leftDriverData
    if not all(len(x) > 0 for x in (driver_data.faceOrientation, driver_data.facePosition,
                                    driver_data.faceOrientationStd, driver_data.facePositionStd)):
      return

    self.face_detected = driver_data.faceProb > self.settings._FACE_THRESHOLD
    self.pose.roll, self.pose.pitch, self.pose.yaw = face_orientation_from_net(driver_data.faceOrientation, driver_data.facePosition, cal_rpy)
    steer_d = max(abs(steering_angle_deg) - self.settings._POSE_YAW_MIN_STEER_DEG, 0.)
    self.pose.steer_yaw_offset = radians(steer_d) * -np.sign(steering_angle_deg) * self.settings._POSE_YAW_STEER_FACTOR
    if self.wheel_on_right:
      self.pose.yaw *= -1
      self.pose.steer_yaw_offset *= -1
    self.wheel_on_right_last = self.wheel_on_right
    self.pose.pitch_std = driver_data.faceOrientationStd[0]
    self.pose.yaw_std = driver_data.faceOrientationStd[1]
    model_std_max = max(self.pose.pitch_std, self.pose.yaw_std)
    self.pose.low_std = model_std_max < self.settings._POSESTD_THRESHOLD
    self.blink.left = driver_data.leftBlinkProb * (driver_data.leftEyeProb > self.settings._EYE_THRESHOLD) \
                      * (driver_data.sunglassesProb < self.settings._SG_THRESHOLD)
    self.blink.right = driver_data.rightBlinkProb * (driver_data.rightEyeProb > self.settings._EYE_THRESHOLD) \
                      * (driver_data.sunglassesProb < self.settings._SG_THRESHOLD)
    self.phone_prob = driver_data.phoneProb
    self.sleep_prob = driver_data.sleepProb
    if not (0. <= self.sleep_prob <= 1.):  # NaN fails this too
      # sleep2pnw Rule 2: a broken sleep output (also an all-NaN model output, where faceProb is NaN too) must never
      # read as "awake": it counts as asleep without the face/std condition, and is logged
      if self.sleep_prob_invalid_cnt % int(10. / self.settings._DT_DMON) == 0:
        cloudlog.error(f"sleep2pnw: invalid sleepProb {self.sleep_prob!r} (count {self.sleep_prob_invalid_cnt}), treating as asleep")
      self.sleep_prob_invalid_cnt += 1
      self.sleep_prob = 1.
      self.sleep_evidence = SleepEvidence.ASLEEP
    elif self.face_detected and self.pose.low_std:
      self.sleep_evidence = SleepEvidence.ASLEEP if self.sleep_prob > self.settings._SLEEP_THRESH else SleepEvidence.AWAKE

    self.distracted_types = self._get_distracted_types()
    self.driver_distracted = (DistractedType.DISTRACTED_PHONE in self.distracted_types
                              or DistractedType.DISTRACTED_POSE in self.distracted_types
                              or DistractedType.DISTRACTED_BLINK in self.distracted_types
                              or DistractedType.DISTRACTED_SLEEP in self.distracted_types) \
                              and driver_data.faceProb > self.settings._FACE_THRESHOLD and self.pose.low_std
    self.driver_distraction_filter.update(self.driver_distracted)

    # update offseter
    # only update when driver is actively driving the car above a certain speed
    if self.face_detected and car_speed > self.settings._POSE_CALIB_MIN_SPEED and self.pose.low_std and (not op_engaged or not self.driver_distracted):
      self.pose.pitch_offseter.push_and_update(self.pose.pitch)
      self.pose.yaw_offseter.push_and_update(self.pose.yaw)

    self.pose.calibrated = self.pose.pitch_offseter.filtered_stat.n > self.settings._POSE_OFFSET_MIN_COUNT and \
                           self.pose.yaw_offseter.filtered_stat.n > self.settings._POSE_OFFSET_MIN_COUNT

    if self.face_detected and not self.driver_distracted:
      if model_std_max > self.settings._DCAM_UNCERTAIN_ALERT_THRESHOLD:
        if not standstill:
          self.dcam_uncertain_cnt += 1
          self.dcam_reset_cnt = 0
      else:
        self.dcam_reset_cnt += 1
        if self.dcam_reset_cnt > self.settings._DCAM_UNCERTAIN_RESET_COUNT:
          self.dcam_uncertain_cnt = 0

    # PNW glare: debounce face LOSS with a grace window (see _FACE_LOST_GRACE_TIME). Direct side sun
    # washes faceProb to ~0.3-0.45 for seconds at a time; without this, ONE sub-threshold frame dropped
    # DM to passive wheel-touch mode ("touch steering wheel" while attentive, 2026-07-06 logs).
    if self.face_detected:
      self.face_lost_cnt = 0
    else:
      self.face_lost_cnt += 1
    self.face_detected_deb = self.face_detected or self.face_lost_cnt <= self.settings._FACE_LOST_GRACE_TIME

    self.is_model_uncertain = self.hi_stds > self.settings._HI_STD_FALLBACK_TIME
    self._set_timers(self.face_detected_deb and not self.is_model_uncertain)
    if self.face_detected and not self.pose.low_std and not self.driver_distracted:
      self.hi_stds += 1
    elif self.face_detected and self.pose.low_std:
      self.hi_stds = 0

  def _update_events(self, driver_engaged, op_engaged, standstill, wrong_gear, car_speed, long_enabled=None, brake_pressed=False):
    # long_enabled: selfdriveState.enabled; op_engaged also counts MADS steering alone. None = same as op_engaged.
    self._reset_events()
    self.driver_interacting = bool(driver_engaged)
    if not self.demo:  # dmpreview2pnw: the camera preview counts nothing and locks nothing
      self._update_distraction_events(driver_engaged, op_engaged, standstill, wrong_gear, car_speed)
    # sleep2pnw: the sleep counter runs after, on its own, in active AND passive mode; no early return above skips it
    self._update_sleep(driver_engaged, op_engaged, standstill, self.always_on and not wrong_gear,
                       op_engaged if long_enabled is None else long_enabled, brake_pressed)

  def _update_sleep(self, driver_engaged, op_engaged, standstill, always_on_valid, long_enabled=True, brake_pressed=False):
    # sleep2pnw: ported policy of commaai 5ae0da0e4/f14f4ca60/ad0171a72, on its own counter with the strict stock timers.
    # Decay on ASLEEP frames, and also on frames with no evidence (face lost, high std) once sleep has reached green:
    # a sleeping head that drops out of view must not stop the countdown. Recover ONLY after 2 s of continuous AWAKE
    # evidence; HOLD on every other frame.
    # A wheel/pedal touch clears it only with that same 2 s of awake evidence, never with no face.
    # Red under MADS: the brake ends cruise but MADS keeps steering, so DM stays engaged; a brake press during red (after
    # the last ASLEEP frame) counts as the touch, so a driver who brakes and is seen awake for 2 s clears it.
    # DisableSleepDetection: the counter does not run at all (no state that fires when it is turned back off); the
    # dmSleep telemetry still logs the raw evidence because sleep_active stays True.
    self.sleep_alert_1_cnt_cooldown = max(self.sleep_alert_1_cnt_cooldown - 1, 0)
    # Driver View (demo) fakes "engaged in Drive"; it must not latch the lockout or write telemetry while parked.
    # Always-on, disengaged, sleep red: reset, like the stock "disengage resets only on red if always on".
    self.sleep_active = (op_engaged or always_on_valid) and not self.demo
    if not self.sleep_active or self.sleep_disabled or (always_on_valid and not op_engaged and self.awareness_sleep <= 0.):
      self.awareness_sleep = 1.
      self._sleep_awake_frames = 0
      self._sleep_brake_ack = False
      self.sleep_lvl = 0
      return
    s = self.settings
    self._sleep_awake_frames = self._sleep_awake_frames + 1 if self.sleep_evidence == SleepEvidence.AWAKE else 0
    awake_held = self._sleep_awake_frames >= s._RECOVERY_DEBOUNCE_FRAMES
    awareness_prev = self.awareness_sleep
    if self.awareness_sleep > 0. or self.sleep_evidence == SleepEvidence.ASLEEP:
      self._sleep_brake_ack = False
    elif brake_pressed:
      self._sleep_brake_ack = True
    asleep = self.sleep_evidence == SleepEvidence.ASLEEP or \
             (self.sleep_evidence == SleepEvidence.UNKNOWN and self.sleep_lvl >= 1)
    if asleep:
      reaching_pre = self.awareness_sleep - self._sleep_step <= self._sleep_threshold_pre
      always_on_red_exempt = always_on_valid and not op_engaged and (self.awareness_sleep - self._sleep_step <= 0)
      # at standstill it holds at green (commaai policy); an orange/red sleep alert is never lifted by a stop
      if not ((standstill and reaching_pre) or always_on_red_exempt):
        self.awareness_sleep = max(self.awareness_sleep - self._sleep_step, -0.1)
    elif awake_held:
      if driver_engaged or self._sleep_brake_ack:
        self.awareness_sleep = 1.
        self._sleep_brake_ack = False
      elif self.awareness_sleep > 0.:  # red stays until a touch (or brake) while awake, or a disengage
        self.awareness_sleep = min(self.awareness_sleep + ((s._RECOVERY_FACTOR_MAX - s._RECOVERY_FACTOR_MIN) *
                                   (1. - self.awareness_sleep) + s._RECOVERY_FACTOR_MIN) * self._sleep_step, 1.)

    a = self.awareness_sleep
    lvl = 3 if a <= 0. else 2 if a <= self._sleep_threshold_prompt else 1 if a <= self._sleep_threshold_pre else 0
    # count each new sleep green alert (commaai ad0171a72: alert 1 onset, 20 s cooldown)
    if lvl >= 1 and self.sleep_lvl == 0 and self.sleep_alert_1_cnt_cooldown == 0:
      self.sleep_alert_1_cnt = min(self.sleep_alert_1_cnt + 1, s._EXCESSIVE_SLEEP_ALERT_LOCKOUT_COUNT)
      self.sleep_alert_1_cnt_cooldown = s._SLEEP_ALERT_1_CNT_COOLDOWN
      cloudlog.warning(f"sleep2pnw: sleep alert {self.sleep_alert_1_cnt}/{s._EXCESSIVE_SLEEP_ALERT_LOCKOUT_COUNT}")
    self.sleep_lvl = lvl
    # No engagement while a sleep alert is orange or red: always-on (stock does the same for the other counter), and
    # while MADS steers alone (selfdriveState.enabled False), so neither RES/SET nor madsresume2pnw can re-engage cruise.
    if (self.always_on or not long_enabled) and self.awareness_sleep <= self._sleep_threshold_prompt and \
       EventName.tooDistracted not in self.current_events.names:
      self.current_events.add(EventName.tooDistracted)
    if lvl == 0:
      return

    names = self.current_events.names
    other_lvl = max((DM_ALERT_LEVEL.get(n, 0) for n in names), default=0)
    if lvl <= other_lvl:
      return  # the distraction path already shows an alert at least this severe (and counted it)
    if lvl == 3:
      self.terminal_time += 1
      if awareness_prev > 0.:
        self.terminal_alert_cnt += 1
    keep = [n for n in names if n not in DM_ALERT_LEVEL]
    self._reset_events()
    for n in keep:
      self.current_events.add(n)
    self.current_events.add(SLEEP_ALERT[lvl])

  def _update_distraction_events(self, driver_engaged, op_engaged, standstill, wrong_gear, car_speed):
    # sleep2pnw: ported from commaai ad0171a72, too many sleep alerts block engagement until the next ignition cycle
    if self.sleep_alert_1_cnt >= self.settings._EXCESSIVE_SLEEP_ALERT_LOCKOUT_COUNT:
      if not self.too_distracted:
        self.params.put_bool("DriverTooDistracted", True)
        cloudlog.error(f"sleep2pnw: {self.sleep_alert_1_cnt} sleep alerts, engagement blocked until ignition cycle")
      self.too_distracted = True
    # Block engaging until ignition cycle after max number or time of distractions
    if self.terminal_alert_cnt >= self.settings._MAX_TERMINAL_ALERTS or \
       self.terminal_time >= self.settings._MAX_TERMINAL_DURATION:
      if not self.too_distracted:
        self.params.put_bool("DriverTooDistracted", True)
      self.too_distracted = True

    # Always-on distraction lockout is temporary
    if self.too_distracted or (self.always_on and self.awareness <= self.threshold_prompt):
      self.current_events.add(EventName.tooDistracted)

    always_on_valid = self.always_on and not wrong_gear
    if (driver_engaged and self.awareness > 0 and not self.active_monitoring_mode) or \
       (not always_on_valid and not op_engaged) or \
       (always_on_valid and not op_engaged and self.awareness <= 0):
      # always reset on disengage with normal mode; disengage resets only on red if always on
      self._reset_awareness()
      return

    awareness_prev = self.awareness

    # BluePilot: dual-counter active-mode logic ─────────────────────────────────
    #   pose+blink: tier pose timeout (dm_config strict default / device-local dm.json), snap-back to 1.0 after 2 s clear
    #   cell phone: tier phone timeout, snap-back to 1.0 after 2 s clear
    # Active mode = model can see driver. Passive mode (face lost, model uncertain)
    # falls through to the unchanged single-counter wheel-touch logic below.
    if self.active_monitoring_mode:
      if driver_engaged:
        self._reset_awareness()
        return

      pose_distracted_this_frame = (
        (DistractedType.DISTRACTED_POSE in self.distracted_types
         or DistractedType.DISTRACTED_BLINK in self.distracted_types)
        and self.face_detected and self.pose.low_std
      )
      phone_distracted_this_frame = (
        DistractedType.DISTRACTED_PHONE in self.distracted_types
        and self.face_detected and self.pose.low_std
      )

      pose_reaching_pre  = self.awareness_pose  - self._pose_step  <= self._pose_threshold_pre
      phone_reaching_pre = self.awareness_phone - self._phone_step <= self._phone_threshold_pre
      pose_standstill_exempt  = standstill and pose_reaching_pre
      phone_standstill_exempt = standstill and phone_reaching_pre
      pose_always_on_red_exempt  = always_on_valid and not op_engaged and (self.awareness_pose  - self._pose_step  <= 0)
      phone_always_on_red_exempt = always_on_valid and not op_engaged and (self.awareness_phone - self._phone_step <= 0)

      # dmstop2pnw: ported from commaai 19d56f685. At standstill a pose/phone counter that is not red is lifted back
      # to the green threshold, so an orange alert goes away when the car stops. Never applied to the sleep counter.
      def _standstill_lift(awareness, step, t_pre):
        return max(awareness, t_pre + step) if awareness > 0. else awareness

      # lifted whether or not the driver is still distracted in this frame (looking back at the road at a stop too)
      if standstill:
        self.awareness_pose = _standstill_lift(self.awareness_pose, self._pose_step, self._pose_threshold_pre)
        self.awareness_phone = _standstill_lift(self.awareness_phone, self._phone_step, self._phone_threshold_pre)

      # POSE counter: decay if distracted, snap-back to 1.0 after debounced clear
      if pose_distracted_this_frame:
        if not (pose_standstill_exempt or pose_always_on_red_exempt):
          self.awareness_pose = max(self.awareness_pose - self._pose_step, -0.1)
        self._pose_clear_frames = 0
      else:
        self._pose_clear_frames += 1
        if self._pose_clear_frames >= self.settings._RECOVERY_DEBOUNCE_FRAMES:
          self.awareness_pose = 1.

      # PHONE counter: decay if distracted, snap-back to 1.0 after debounced clear
      if phone_distracted_this_frame:
        if not (phone_standstill_exempt or phone_always_on_red_exempt):
          self.awareness_phone = max(self.awareness_phone - self._phone_step, -0.1)
        self._phone_clear_frames = 0
      else:
        self._phone_clear_frames += 1
        if self._phone_clear_frames >= self.settings._RECOVERY_DEBOUNCE_FRAMES:
          self.awareness_phone = 1.

      # Combined awareness for UI/state compatibility
      self.awareness = min(self.awareness_pose, self.awareness_phone)

      # PNW glare: recover the PASSIVE counter while fully attentive in active mode. Stock keeps
      # awareness_passive frozen here (this branch returns early), so under flapping glare it only ever
      # ratchets DOWN — 2026-07-06 logs show minAwareness 0.71 -> 0.32 -> 0.19 across three consecutive
      # glare-burst segments, each burst resuming the "touch wheel" countdown where the last left off.
      # Full recovery takes _AWARENESS_TIME (30 s) of attentive active driving.
      if self.awareness >= 1.:
        self.awareness_passive = min(self.awareness_passive + self.settings._DT_DMON / self.settings._AWARENESS_TIME, 1.)

      # Classify each counter, emit the more-severe alert
      def _level(awareness, t_pre, t_prompt):
        return 3 if awareness <= 0 else 2 if awareness <= t_prompt else 1 if awareness <= t_pre else 0
      pose_lvl  = _level(self.awareness_pose,  self._pose_threshold_pre,  self._pose_threshold_prompt)
      phone_lvl = _level(self.awareness_phone, self._phone_threshold_pre, self._phone_threshold_prompt)
      alert_lvl = max(pose_lvl, phone_lvl)

      if alert_lvl == 3:
        self.terminal_time += 1
        if awareness_prev > 0.:
          self.terminal_alert_cnt += 1

      if alert_lvl:
        self.current_events.add((EventName.driverDistracted1, EventName.driverDistracted2, EventName.driverDistracted3)[alert_lvl - 1])

      if self.dcam_uncertain_cnt > self.settings._DCAM_UNCERTAIN_ALERT_COUNT and not self.dcam_uncertain_alerted:
        self.dcam_uncertain_alerted = True
      return
    # End BluePilot ─────────────────────────────────────────────────────────────

    # dmstop2pnw: ported from commaai 5dcaf3bef + 19d56f685. At standstill the counter holds at green, and an
    # orange alert recovers (goes away) when the car stops. The always-on low-speed exemption is gone (upstream too).
    _reaching_pre = self.awareness - self.step_change <= self.threshold_pre
    _reaching_terminal = self.awareness - self.step_change <= 0
    standstill_orange_exemption = standstill and _reaching_pre
    always_on_red_exemption = always_on_valid and not op_engaged and _reaching_terminal

    if self.awareness > 0 and \
       ((self.driver_distraction_filter.x < 0.37 and self.face_detected and self.pose.low_std) or standstill_orange_exemption):
      if driver_engaged:
        self._reset_awareness()
        return
      # only restore awareness when paying attention and alert is not red
      self.awareness = min(self.awareness + ((self.settings._RECOVERY_FACTOR_MAX-self.settings._RECOVERY_FACTOR_MIN)*
                                             (1.-self.awareness)+self.settings._RECOVERY_FACTOR_MIN)*self.step_change, 1.)
      if self.awareness == 1.:
        self.awareness_passive = min(self.awareness_passive + self.step_change, 1.)
      # don't display alert banner when awareness is recovering and has cleared orange
      if self.awareness > self.threshold_prompt:
        return

    certainly_distracted = self.driver_distraction_filter.x > 0.63 and self.driver_distracted and self.face_detected
    # PNW glare: decay on the DEBOUNCED face flag — a face inside the grace window doesn't count down
    maybe_distracted = self.hi_stds > self.settings._HI_STD_FALLBACK_TIME or not self.face_detected_deb

    if certainly_distracted or maybe_distracted:
      # should always be counting if distracted unless at standstill and reaching green
      # also will not be reaching 0 if DM is active when not engaged
      if not (standstill_orange_exemption or always_on_red_exemption):
        self.awareness = max(self.awareness - self.step_change, -0.1)

    alert = None
    if self.awareness <= 0.:
      # terminal red alert: disengagement required
      alert = EventName.driverDistracted3 if self.active_monitoring_mode else EventName.driverUnresponsive3
      self.terminal_time += 1
      if awareness_prev > 0.:
        self.terminal_alert_cnt += 1
    elif self.awareness <= self.threshold_prompt:
      # prompt orange alert
      alert = EventName.driverDistracted2 if self.active_monitoring_mode else EventName.driverUnresponsive2
    elif self.awareness <= self.threshold_pre:
      # pre green alert
      alert = EventName.driverDistracted1 if self.active_monitoring_mode else EventName.driverUnresponsive1

    if alert is not None:
      self.current_events.add(alert)

    if self.dcam_uncertain_cnt > self.settings._DCAM_UNCERTAIN_ALERT_COUNT and not self.dcam_uncertain_alerted:
      self.dcam_uncertain_alerted = True


  def sleep_status(self) -> str:
    """sleep2pnw: one line for the DisableSleepDetection settings row (dmonitoringd writes it to SleepDetectionStatus)."""
    # the "on"/"off" prefix is the setting (the settings row checks it); a lockout from any cause is always shown
    if self.too_distracted:
      return f"{'off' if self.sleep_disabled else 'on'}, engagement blocked by driver monitoring until the next ignition cycle"
    if self.sleep_disabled:
      return "off, sleep is only logged"
    return f"on, {self.sleep_alert_1_cnt} of {self.settings._EXCESSIVE_SLEEP_ALERT_LOCKOUT_COUNT} sleep alerts this drive"

  def get_state_packet(self, valid=True):
    # The 0.11.3 message; selfdrived makes the same events from it that 3devpnw sent in the message itself.
    dat = messaging.new_message('driverMonitoringState', valid=valid)
    dm = dat.driverMonitoringState
    s = self.settings
    names = self.current_events.names
    alert = next((n for n in names if n in DM_ALERT_LEVEL), None)
    # a sleep alert asks for attention, also while the wheel touch rules are active
    sleep_alert_in_passive = not self.active_monitoring_mode and alert in SLEEP_ALERT.values()
    active = self.active_monitoring_mode or sleep_alert_in_passive

    dm.lockout = self.too_distracted
    dm.lockoutUntilRestart = self.too_distracted  # never by time, only the next ignition clears it
    dm.alwaysOnLockout = EventName.tooDistracted in names and not self.too_distracted
    dm.alert3Count = min(self.terminal_alert_cnt, 127)
    dm.sleepAlert1Count = self.sleep_alert_1_cnt
    # 3devpnw: awarenessStatus < 0 (the minimum with the sleep counter), so the slow down starts with the red alert, not 5 s later
    dm.noResponseForceDecel = bool(min(self.awareness, self.awareness_sleep) < 0.)
    dm.alwaysOn = self.always_on
    dm.alertLevel = DM_ALERT_LEVEL.get(alert, 0)
    dm.activePolicy = MonitoringPolicy.vision if active else MonitoringPolicy.wheeltouch
    dm.isRHD = bool(self.wheel_on_right)
    dm.rhdCalibration.calibratedPercent = to_percent(self.wheelpos.prob_offseter.filtered_stat.n / s._WHEELPOS_FILTER_MIN_COUNT)
    dm.rhdCalibration.offset = self.wheelpos.prob_offseter.filtered_stat.M

    v, w = dm.visionPolicyState, dm.wheeltouchPolicyState
    shown = to_percent(min(self.awareness, self.awareness_sleep))
    v.awarenessPercent = shown if self.active_monitoring_mode else to_percent(self.awareness_active)
    v.awarenessStep = self.step_change if self.active_monitoring_mode else 0.
    # attentive_now() must not read "vision, not distracted" as an attentive driver during such a sleep alert
    v.isDistracted = bool(self.driver_distracted or sleep_alert_in_passive)
    v.distractedTypes.pose = DistractedType.DISTRACTED_POSE in self.distracted_types
    v.distractedTypes.eye = DistractedType.DISTRACTED_BLINK in self.distracted_types
    v.distractedTypes.phone = DistractedType.DISTRACTED_PHONE in self.distracted_types
    v.distractedTypes.sleep = DistractedType.DISTRACTED_SLEEP in self.distracted_types
    v.faceDetected = bool(self.face_detected)
    v.pose.pitch = float(self.pose.pitch)
    v.pose.yaw = float(self.pose.yaw)
    v.pose.calibrated = bool(self.pose.calibrated)
    for calib, offseter in ((v.pose.pitchCalib, self.pose.pitch_offseter), (v.pose.yawCalib, self.pose.yaw_offseter)):
      calib.calibratedPercent = to_percent(offseter.filtered_stat.n / s._POSE_OFFSET_MIN_COUNT)
      calib.offset = offseter.filtered_stat.mean()
    v.pose.uncertainty = max(self.pose.pitch_std, self.pose.yaw_std)
    v.wheeltouchFallbackPercent = to_percent(self.hi_stds / s._HI_STD_FALLBACK_TIME)
    # selfdrived shows the offroad alert at 100
    v.uncertainOffroadAlertPercent = 100 if self.dcam_uncertain_alerted else min(to_percent(self.dcam_uncertain_cnt / s._DCAM_UNCERTAIN_ALERT_COUNT), 99)

    w.awarenessPercent = to_percent(self.awareness_passive) if self.active_monitoring_mode else shown
    w.awarenessStep = 0. if self.active_monitoring_mode else self.step_change
    w.driverInteracting = self.driver_interacting
    return dat

  def _op_engaged(self, sm):
    mads = sm['madsState']
    return sm['selfdriveState'].enabled or (mads.available and mads.lateralOnly)

  def run_step(self, sm, demo=False):
    self.demo = demo
    if demo:
      highway_speed = 30
      enabled = True
      long_enabled = True
      wrong_gear = False
      standstill = False
      driver_engaged = False
      brake_pressed = False
      brake_disengage_prob = 1.0
      rpyCalib = [0., 0., 0.]
    else:
      highway_speed = sm['carState'].vEgo
      # madsop2pnw: openpilot is 'engaged' for monitoring purposes whenever it is STEERING, which
      # includes MADS holding lateral alone after a brake press. Reading selfdriveState.enabled
      # alone would switch driver monitoring off exactly while the car steers itself.
      long_enabled = sm['selfdriveState'].enabled
      enabled = self._op_engaged(sm)
      wrong_gear = sm['carState'].gearShifter not in (car.CarState.GearShifter.drive, car.CarState.GearShifter.low)
      standstill = sm['carState'].standstill
      driver_engaged = sm['carState'].steeringPressed or sm['carState'].gasPressed
      brake_pressed = sm['carState'].brakePressed
      brake_disengage_prob = sm['modelV2'].meta.disengagePredictions.brakeDisengageProbs[0] # brake disengage prob in next 2s
      rpyCalib = sm['extrinsicsCalibration'].rpyCalib
    self._set_policy(
      brake_disengage_prob=brake_disengage_prob,
      car_speed=highway_speed,
    )

    # dmroad2pnw: pick up the DmMode selector + road class (throttled ~1 Hz) before decaying counters
    self._refresh_dm_mode()

    # Parse data from dmonitoringmodeld
    self._update_states(
      driver_state=sm['driverStateV2'],
      cal_rpy=rpyCalib,
      car_speed=highway_speed,
      op_engaged=enabled,
      standstill=standstill,
      demo_mode=demo,
      steering_angle_deg=0. if demo else sm['carState'].steeringAngleDeg,
    )

    # Update distraction events
    self._update_events(
      driver_engaged=driver_engaged,
      op_engaged=enabled,
      standstill=standstill,
      wrong_gear=wrong_gear,
      car_speed=highway_speed,
      long_enabled=long_enabled,
      brake_pressed=brake_pressed,
    )
