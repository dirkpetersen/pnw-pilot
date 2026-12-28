"""port0113: our driver monitoring behaviour as one layer on the upstream policy (policy.py).

Detection (face, pose, eyes, phone, sleep thresholds) and the lockouts are upstream's: those numbers belong to its model.
Ours, as on 3devpnw:
- time limits: vision 3/5/11 s, wheel touch 15/24/30 s, and the DmMode / dm.json tiers (dm_config.py)
- while the driver is seen: separate counters for looking away (pose, eyes) and for the phone. 2 s of attention or a touch clears them
- a lost face or an uncertain model has to last 30 s before the wheel touch policy takes over (low sun)
- sleep has its own counter with the strict limits in every tier
- steering without cruise (MADS) is monitored like full engagement
"""
from openpilot.common.params import Params, UnknownKeyName
from openpilot.common.realtime import DT_DMON
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.monitoring.dm_config import load_dm_timeouts, TIER_DEFAULTS
from openpilot.selfdrive.monitoring.policy import AlertLevel, DriverMonitoring, DRIVER_MONITOR_SETTINGS, MonitoringPolicy, to_percent


class PnwDriverMonitorSettings(DRIVER_MONITOR_SETTINGS):
  def __init__(self):
    super().__init__()
    self._VISION_POLICY_ALERT_1_TIMEOUT = 3.
    self._VISION_POLICY_ALERT_2_TIMEOUT = 5.
    self._VISION_POLICY_ALERT_3_TIMEOUT = 11.
    self._WHEELTOUCH_POLICY_ALERT_1_TIMEOUT = 15.
    self._WHEELTOUCH_POLICY_ALERT_2_TIMEOUT = 24.
    self._WHEELTOUCH_POLICY_ALERT_3_TIMEOUT = 30.
    self._HI_STD_FALLBACK_TIME = int(30 / DT_DMON)
    self._FACE_LOST_GRACE_TIME = int(30 / DT_DMON)
    self._RECOVERY_DEBOUNCE_FRAMES = int(2. / DT_DMON)
    # longest lead of alert 1 and 2 before alert 3 on a longer tier
    self._POSE_MAX_LEADS = (60., 30.)
    self._PHONE_MAX_LEADS = (120., 60.)


class SleepEvidence:  # what one driverStateV2 frame says about sleep
  UNKNOWN = 0  # no face, high pose std, or no data: the sleep counter holds
  AWAKE = 1    # face seen, low pose std, valid sleepProb at or below the threshold
  ASLEEP = 2   # face seen, low pose std, sleepProb above the threshold; or sleepProb invalid (any face state)


class AwarenessCounter:
  """1 = fresh, <= 0 = alert 3. The awareness is a fraction, so a new time limit changes only the speed and the thresholds."""
  def __init__(self, debounce_frames: int):
    self.debounce_frames = debounce_frames
    self.reset()

  def reset(self):
    self.awareness = 1.
    self.clear_frames = 0

  def set_timeouts(self, total: float, lead_1: float, lead_2: float):
    self.step = DT_DMON / total
    self.threshold_1 = lead_1 / total
    self.threshold_2 = lead_2 / total

  @property
  def level(self) -> int:
    if self.awareness <= 0.:
      return 3
    return 2 if self.awareness <= self.threshold_2 else 1 if self.awareness <= self.threshold_1 else 0

  def update(self, distracted: bool, lowspeed: bool, never_red: bool):
    reaching_1 = self.awareness - self.step <= self.threshold_1
    reaching_3 = self.awareness - self.step <= 0.
    # stopping takes an alert away, except alert 3
    if lowspeed and self.awareness > 0.:
      self.awareness = max(self.awareness, self.threshold_1 + self.step)
    if distracted:
      self.clear_frames = 0
      if not ((lowspeed and reaching_1) or (never_red and reaching_3)):
        self.awareness = max(self.awareness - self.step, -0.1)
    else:
      self.clear_frames += 1
      if self.clear_frames >= self.debounce_frames:
        self.awareness = 1.


class PnwDriverMonitoring(DriverMonitoring):
  def __init__(self, rhd_saved=False, settings=None, always_on=False):
    # super().__init__ calls _reset_awareness and _set_policy, which need these
    s = settings if settings is not None else PnwDriverMonitorSettings()
    self.pose_counter = AwarenessCounter(s._RECOVERY_DEBOUNCE_FRAMES)
    self.phone_counter = AwarenessCounter(s._RECOVERY_DEBOUNCE_FRAMES)
    self.face_lost_cnt = s._FACE_LOST_GRACE_TIME + 1  # no free grace before a face was seen
    super().__init__(rhd_saved=rhd_saved, settings=s, always_on=always_on)

    # sleep: always the strict limits, never a tier
    self.sleep_counter = AwarenessCounter(s._RECOVERY_DEBOUNCE_FRAMES)
    self.sleep_counter.set_timeouts(*self._strict_timeouts())
    self.sleep_lvl = 0
    self.sleep_shown = False  # the sleep counter sets the alert of this frame
    self.sleep_evidence = SleepEvidence.UNKNOWN
    self.sleep_prob_invalid_cnt = 0
    self._sleep_brake_ack = False  # brake pressed during a red sleep alert, after the last ASLEEP frame
    self.sleep_active = False  # the sleep counter ran this frame (engaged, or always-on in a driving gear)
    self.sleep_disabled = False  # DisableSleepDetection, set by dmonitoringd: no sleep alert, only the dmSleep log

    self.demo = False  # Driver View preview: the sleep counter does not run
    self.long_enabled = None  # selfdriveState.enabled; None = same as op_engaged
    self.brake_pressed = False

    # DmMode: 0 = standard limits, 1 = highway tier on a freeway or divided road, 2 = relaxed tier everywhere
    self.params = Params()
    self.mem_params = Params("/dev/shm/params")
    self._ROAD_HOLD_FRAMES = int(90. / DT_DMON)   # keep the last road verdict through a map dropout
    self._DM_REFRESH_FRAMES = int(1.0 / DT_DMON)
    self._dm_refresh_cnt = self._DM_REFRESH_FRAMES
    self._road_relaxed = False
    self._road_hold_frames = self._ROAD_HOLD_FRAMES
    self._read_failed: set[str] = set()
    self._dm_mode = self._read_dm_mode()
    try:
      cfg = load_dm_timeouts(warn=cloudlog.warning)
    except Exception:
      cloudlog.exception("dm-variable: tier config load failed, using strict defaults")
      cfg = {"tier": None, "highway": TIER_DEFAULTS["highway"], "relaxed": TIER_DEFAULTS["relaxed"]}
    self._dm_tier = cfg["tier"]  # an explicit tier in dm.json goes before DmMode
    self._dm_highway_t = cfg["highway"]
    self._dm_relaxed_t = cfg["relaxed"]
    if self._dm_tier is not None:
      cloudlog.warning(f"dm-variable: JSON tier active: {self._dm_tier[0]} pose={self._dm_tier[1]:g}s phone={self._dm_tier[2]:g}s")
    self._apply_dm_timeouts()

  # ---- time limits ----

  def _strict_timeouts(self):
    s = self.settings
    total = s._VISION_POLICY_ALERT_3_TIMEOUT
    return total, total - s._VISION_POLICY_ALERT_1_TIMEOUT, total - s._VISION_POLICY_ALERT_2_TIMEOUT

  def _apply_dm_timeouts(self):
    tier = None
    if self._dm_tier is not None:
      name, pose_t, phone_t = self._dm_tier
      if name == "relaxed" or (name == "highway" and self._road_relaxed):
        tier = (pose_t, phone_t)
    elif self._dm_mode == 2:
      tier = self._dm_relaxed_t
    elif self._dm_mode == 1 and self._road_relaxed:
      tier = self._dm_highway_t

    s = self.settings
    for i, (counter, max_leads) in enumerate(((self.pose_counter, s._POSE_MAX_LEADS), (self.phone_counter, s._PHONE_MAX_LEADS))):
      if tier is None:
        counter.set_timeouts(*self._strict_timeouts())
      else:
        counter.set_timeouts(tier[i], min(max_leads[0], tier[i] / 2.), min(max_leads[1], tier[i] / 4.))

  def _read_error(self, what: str):
    if what not in self._read_failed:
      self._read_failed.add(what)
      cloudlog.exception(f"dmroad2pnw: {what} cannot be read, driver monitoring uses the standard limits")

  def _read_dm_mode(self) -> int:
    try:
      return int(self.params.get("DmMode", return_default=True) or 0)
    except (UnknownKeyName, ValueError, TypeError):
      self._read_error("DmMode")
      return 0

  def _refresh_dm_mode(self):
    self._dm_refresh_cnt += 1
    if self._dm_refresh_cnt < self._DM_REFRESH_FRAMES:
      return
    self._dm_refresh_cnt = 0

    mode = self._read_dm_mode()
    road_relaxed = self._road_relaxed
    if mode == 1 or (self._dm_tier is not None and self._dm_tier[0] == "highway"):
      try:
        ctx = self.mem_params.get("RoadContext", return_default=True) or ""
        one_way = (self.mem_params.get("MapOneWay", return_default=True) or "") == "1"
        lanes = int(self.mem_params.get("MapLanes", return_default=True) or 0)
      except (UnknownKeyName, ValueError, TypeError):
        self._read_error("road class")
        ctx, one_way, lanes = "", False, 0
      if ctx == "freeway" or (one_way and lanes >= 2):
        road_relaxed = True
        self._road_hold_frames = 0
      elif ctx == "city":
        road_relaxed = False
        self._road_hold_frames = 0
      else:  # unknown road: hold the last verdict up to 90 s, then strict
        self._road_hold_frames += self._DM_REFRESH_FRAMES
        if self._road_hold_frames >= self._ROAD_HOLD_FRAMES:
          road_relaxed = False

    if mode != self._dm_mode or road_relaxed != self._road_relaxed:
      self._dm_mode = mode
      self._road_relaxed = road_relaxed
      self._apply_dm_timeouts()

  # ---- hooks into the upstream policy ----

  def _reset_awareness(self):
    super()._reset_awareness()
    self.pose_counter.reset()
    self.phone_counter.reset()

  def _set_policy(self, target_policy):
    self.face_lost_cnt = 0 if self.face_detected else self.face_lost_cnt + 1
    if not self.is_model_uncertain and self.face_lost_cnt <= self.settings._FACE_LOST_GRACE_TIME:
      target_policy = MonitoringPolicy.vision
    super()._set_policy(target_policy)

  def _get_distracted_types(self):
    # called for each frame with data, after the face, pose and sleep values of the frame are set
    if not (0. <= self.sleep_prob <= 1.):  # NaN too: a broken output must never read as "awake"
      if self.sleep_prob_invalid_cnt % int(10. / DT_DMON) == 0:
        cloudlog.error(f"sleep2pnw: invalid sleepProb {self.sleep_prob!r} (count {self.sleep_prob_invalid_cnt}), treating as asleep")
      self.sleep_prob_invalid_cnt += 1
      self.sleep_prob = 1.
      self.sleep_evidence = SleepEvidence.ASLEEP
    elif self.face_detected and self.pose.low_std:
      self.sleep_evidence = SleepEvidence.ASLEEP if self.sleep_prob > self.settings._SLEEP_THRESH else SleepEvidence.AWAKE
    super()._get_distracted_types()
    if self.sleep_disabled:
      self.distracted_types['sleep'] = False

  def _update_states(self, *args, **kwargs):
    self.sleep_evidence = SleepEvidence.UNKNOWN
    super()._update_states(*args, **kwargs)

  def _update_events(self, driver_engaged, op_engaged, lowspeed, wrong_gear):
    if self.sleep_disabled:
      self.always_on_sleep_filter.reset()
    always_on_valid = self.always_on and not wrong_gear
    if self.demo:  # dmpreview2pnw: the camera preview counts nothing and locks nothing, but a lockout still shows
      self.alert_level = AlertLevel.none
      self._update_sleep(driver_engaged, op_engaged, lowspeed, always_on_valid)
      return
    if self.active_policy == MonitoringPolicy.vision:
      self._update_vision_events(driver_engaged, op_engaged, lowspeed, always_on_valid)
    else:
      super()._update_events(driver_engaged, op_engaged, lowspeed, wrong_gear)
    self._update_sleep(driver_engaged, op_engaged, lowspeed, always_on_valid)

  def _update_vision_events(self, driver_engaged, op_engaged, lowspeed, always_on_valid):
    self.always_on_sleep_filter.update_warning(True)
    self.sleep_alert_1_cnt_cooldown = max(self.sleep_alert_1_cnt_cooldown - 1, 0)
    self.alert_level = AlertLevel.none
    self.driver_interacting = driver_engaged
    self._update_lockout()

    if driver_engaged or (not op_engaged and (not always_on_valid or self.awareness <= 0.)):
      self._reset_awareness()
      return

    awareness_prev = self.awareness
    seen = self.face_detected and self.pose.low_std
    never_red = always_on_valid and not op_engaged
    self.pose_counter.update(seen and (self.distracted_types['pose'] or self.distracted_types['eye']), lowspeed, never_red)
    self.phone_counter.update(seen and self.distracted_types['phone'], lowspeed, never_red)
    self.awareness = min(self.pose_counter.awareness, self.phone_counter.awareness)
    if self.awareness >= 1.:
      # an attentive driver gets the wheel touch time back, else short low sun periods add up
      self.last_wheeltouch_awareness = min(self.last_wheeltouch_awareness + DT_DMON / self.settings._WHEELTOUCH_POLICY_ALERT_3_TIMEOUT, 1.)

    self.alert_level = max(self.pose_counter.level, self.phone_counter.level)
    if self.alert_level == AlertLevel.three:
      self._count_alert_3(awareness_prev)

  def _update_sleep(self, driver_engaged, op_engaged, lowspeed, always_on_valid):
    # Counts down on ASLEEP frames, and from alert 1 on also on frames with no evidence: a sleeping head that drops out of
    # view must not stop it. Recovers only after 2 s of continuous AWAKE evidence, a touch clears it only then too.
    # Red while MADS steers alone: a brake press after the last ASLEEP frame counts as that touch.
    s, c = self.settings, self.sleep_counter
    self.sleep_shown = False
    self.sleep_active = (op_engaged or always_on_valid) and not self.demo
    if not self.sleep_active or self.sleep_disabled or (not op_engaged and c.awareness <= 0.):
      c.reset()
      self._sleep_brake_ack = False
      self.sleep_lvl = 0
      return

    c.clear_frames = c.clear_frames + 1 if self.sleep_evidence == SleepEvidence.AWAKE else 0
    awareness_prev = c.awareness
    if c.awareness > 0. or self.sleep_evidence == SleepEvidence.ASLEEP:
      self._sleep_brake_ack = False
    elif self.brake_pressed:
      self._sleep_brake_ack = True

    if self.sleep_evidence == SleepEvidence.ASLEEP or (self.sleep_evidence == SleepEvidence.UNKNOWN and self.sleep_lvl >= 1):
      # at low speed it stops before alert 1, but a stop never takes an alert away. Not engaged: never red
      hold = lowspeed and c.awareness - c.step <= c.threshold_1
      if not (hold or (not op_engaged and c.awareness - c.step <= 0.)):
        c.awareness = max(c.awareness - c.step, -0.1)
    elif c.clear_frames >= c.debounce_frames:
      if driver_engaged or self._sleep_brake_ack:
        c.awareness = 1.
        self._sleep_brake_ack = False
      elif c.awareness > 0.:  # red stays until a touch or brake while awake, or a disengage
        c.awareness = min(c.awareness + ((s._TIMEOUT_RECOVERY_FACTOR_MAX - s._TIMEOUT_RECOVERY_FACTOR_MIN) * (1. - c.awareness) +
                                         s._TIMEOUT_RECOVERY_FACTOR_MIN) * c.step, 1.)

    lvl = c.level
    if lvl >= 1 and self.sleep_lvl == 0 and self.sleep_alert_1_cnt_cooldown == 0:
      self.sleep_alert_1_cnt = min(self.sleep_alert_1_cnt + 1, s._EXCESSIVE_SLEEP_ALERT_LOCKOUT_COUNT)
      self.sleep_alert_1_cnt_cooldown = int(s._SLEEP_ALERT_1_CNT_COOLDOWN / DT_DMON)
      cloudlog.warning(f"sleep2pnw: sleep alert {self.sleep_alert_1_cnt}/{s._EXCESSIVE_SLEEP_ALERT_LOCKOUT_COUNT}")
      if self.sleep_alert_1_cnt >= s._EXCESSIVE_SLEEP_ALERT_LOCKOUT_COUNT and not self.lockout_active:
        cloudlog.error(f"sleep2pnw: {self.sleep_alert_1_cnt} sleep alerts, engagement blocked until ignition cycle")
        self.lockout_active = True
    self.sleep_lvl = lvl

    if lvl > self.alert_level:  # else the distraction path already shows (and counted) an alert at least this severe
      self.sleep_shown = True
      self.alert_level = lvl
      if lvl == AlertLevel.three:
        self._count_alert_3(awareness_prev)

  # ---- output ----

  def sleep_status(self) -> str:
    """One line for the DisableSleepDetection settings row (it checks the on/off prefix)."""
    state = "off" if self.sleep_disabled else "on"
    if self.sleep_alert_1_cnt >= self.settings._EXCESSIVE_SLEEP_ALERT_LOCKOUT_COUNT:
      return f"{state}, engagement blocked by driver monitoring until the next ignition cycle"
    if self.lockout_active:
      return f"{state}, engagement blocked by driver monitoring for some minutes"
    if self.sleep_disabled:
      return "off, sleep is only logged"
    return f"on, {self.sleep_alert_1_cnt} of {self.settings._EXCESSIVE_SLEEP_ALERT_LOCKOUT_COUNT} sleep alerts this drive"

  def get_state_packet(self, valid=True):
    dat = super().get_state_packet(valid=valid)
    dm = dat.driverMonitoringState
    # red slows the car down at once, as in 3devpnw, not after upstream's 5 s of no response
    dm.noResponseForceDecel = dm.noResponseForceDecel or self.alert_level == AlertLevel.three
    # no engagement during a sleep alert 2 or 3: with always-on, and while MADS steers alone (RES/SET, madsresume2pnw)
    if (self.always_on or self.long_enabled is False) and self.sleep_lvl >= AlertLevel.two:
      dm.alwaysOnLockout = True
    if self.sleep_shown:
      dm.activePolicy = MonitoringPolicy.vision  # "pay attention", a touch alone does not clear it
    if self.active_policy == MonitoringPolicy.vision:
      dm.visionPolicyState.awarenessPercent = to_percent(min(self.awareness, self.sleep_counter.awareness))
    return dat

  def _op_engaged(self, sm):
    # MADS steering alone counts as engaged, else nobody monitors the driver while the car steers itself
    mads = sm['madsState']
    return sm['selfdriveState'].enabled or (mads.available and mads.lateralOnly)

  def run_step(self, sm, demo=False):
    self.demo = demo
    self.long_enabled = demo or sm['selfdriveState'].enabled
    self.brake_pressed = not demo and sm['carState'].brakePressed
    self._refresh_dm_mode()
    super().run_step(sm, demo=demo)
