#!/usr/bin/env python3
import math
import time
import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from opendbc.car.structs import car
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import get_T_FOLLOW  # tightfollow2pnw v2
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop
from openpilot.selfdrive.controls.lib.vtsc_pnw.vtsc_controller import VISION_FIELDS, VTSCController  # vtsc
from openpilot.selfdrive.controls.lib.vtsc_pnw.vtsc_pnw import small_path  # bigdrive3pnw
from openpilot.selfdrive.controls.lib.speedadjust_pnw.speedadjust_controller import SpeedAdjustController  # speedadjust2pnw
from openpilot.selfdrive.controls.lib.pnw_vehicle import PnwVehicle, TruckGap, _TRUCK_GAP_LOST_S, note_fail  # standstillsoft2pnw
from openpilot.selfdrive.controls.lib.leadloss_pnw import LeadLossHoldShadow  # leadloss2pnw (shadow)
from openpilot.selfdrive.controls.lib.stopgo_pnw import MIN_MODEL_PROB, StopGoHandoff, WouldStart, combine_stop_plan  # stopgo2pnw
from openpilot.selfdrive.controls.lib.autostart_pnw import AutoStart, go_plan  # autostart2pnw
from openpilot.selfdrive.controls.lib.fullstop_pnw import FullStop  # fullstop3pnw
from openpilot.selfdrive.controls.lib.usshold_pnw import SonarHold  # usshold3pnw
from openpilot.selfdrive.controls.lib.stop_hold import StopHold  # stophold2pnw
from openpilot.selfdrive.controls.lib.stopnear_pnw import CAMERA_TO_FRONT, DRIVES_V, NEARER_CAR, NearCar, StopNear, Tuning  # stopnear2pnw
from openpilot.selfdrive.controls.lib.followgap_pnw import SMALL_CAP, FollowGap  # followgap2pnw
from openpilot.selfdrive.controls.lib.tesladial_pnw import DialGap  # tesladial2pnw
from openpilot.selfdrive.controls.lib.setspeed_shadow_pnw import SetSpeedShadow  # ssashadow2pnw / ssaactive2pnw
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog

# port0113, how this planner differs from upstream's (docs/pnw/PLANNER0113.md):
#   Chill (ExperimentalMode off) = the MPC alone, Experimental = the lower of the MPC and the model, as upstream does it
#   (upstream's CurveSpeed is off for our two cars).
#   The cruise speed is an obstacle in the MPC (long_mpc.py) and the acceleration limits below stay: Chill, Set Speed Assist and our lowered
#   speeds (curves, posted limits, police) are tuned with them. Upstream's own cruise limit (0.5 m/s^2) and its AccelBoost are not used.

# long2pnw (2026-06-28): brisker free-flow / on-ramp-merge acceleration. Stock [1.6,1.2,0.8,0.6] capped
# accel at ~0.82 m/s^2 (0.08 g) at 55 mph -> timid merges (driver had to use the pedal). Raised the mid/high
# bands -> ~1.2 m/s^2 (0.12 g) at 55 mph, peak 1.5 (0.15 g), still below the ~0.2 g comfort knee and within
# ACCEL_MAX=2.0 / panda tesla_legacy max_accel=2. Standstill band (0-10 m/s) unchanged. The MPC still takes
# the most-conservative of lead/curve/free trajectories, so a higher free-flow ceiling can't drive into a
# lead or curve. Gemini-endorsed. (Coast-dip after a gas override = separate future hold-off, not this.)
#
# long2pnw ITER 2 (2026-07-07): the [.,.,1.2,0.9] tune above was live for the 2026-07-05 (US-12) and
# 2026-07-06 (I-84/I-5) drives and STILL wasn't enough — of highway gas-overrides >55 mph, 60% (freeway)
# to 73% (2-lane) had vEgo BELOW vSet and only ~0-1% exceeded it: the driver was pedaling to close the
# gap to an already-set cruise speed because op ramps up too gently (see drives/2026-07-0{5,6}/*/DRIVE_REPORT.md).
# So lift ONLY the highway region (25 & 40 m/s bands) again: 1.2->1.4 (0.14 g) at 56 mph, 0.9->1.2 (0.12 g)
# at 89 mph. Still under the 0.2 g knee and ACCEL_MAX. Straight-road only: limit_accel_in_turns() clamps
# this AFTER get_max_accel() (line ~130), and VTSC only lowers the target speed, so curve braking is untouched.
A_CRUISE_MAX_VALS = [1.6, 1.5, 1.4, 1.2]
A_CRUISE_MAX_BP = [0., 10.0, 25., 40.]
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]
ALLOW_THROTTLE_THRESHOLD = 0.4
MIN_ALLOW_THROTTLE_SPEED = 2.5

# mapd2pnw: reject a mapd suggested speed below this (m/s, ~4.5 mph) as garbage/glitch — mapd only
# emits suggestedSpeed > 0 when confident, but this floors out near-zero noise from capping cruise.
MIN_MAPD_SUGGESTED_SPEED = 2.0

# leadlossr2pnw (Rule 2): a failing lead-loss shadow detector is logged -- the first failure at once, then
# at most one log line per this many seconds (plannerd runs at 20 Hz, so an unthrottled log would flood).
LEADLOSS_ERR_LOG_S = 60.0

# stopgo2pnw (Rule 2): a failing hand-off gate or status publish is logged -- the first failure at once, then at most one line per this many s.
STOPGO_ERR_LOG_S = 60.0
FORD_DEAD_S = 5.0   # autostart2pnw: s of a dead or invalid carStatePnw before the log line
START_RAMP = 2.0   # m/s3, stopnear2pnw
STOPNEAR_MAX_STEER = 45.   # deg, stopnear2pnw: a curve of about 80 m, 0.6 m to the side in 10 m. The model's path often ends before the car
STOPGO_PUB_S = 0.2   # StopGoStatus publish throttle (ces_events reads it at ~1 Hz)
TRUCK_GAP_READ_TICKS = 4   # fordgap2pnw: the truck's gap setting is read every 4th planner tick (5 Hz)

# Lookup table for turns
_A_TOTAL_MAX_V = [1.7, 3.2]
_A_TOTAL_MAX_BP = [20., 40.]

def get_max_accel(v_ego):
  return np.interp(v_ego, A_CRUISE_MAX_BP, A_CRUISE_MAX_VALS)

def get_coast_accel(pitch):
  return np.sin(pitch) * -5.65 - 0.3  # fitted from data using xx/projects/allow_throttle/compute_coast_accel.py

def limit_accel_in_turns(v_ego, angle_steers, a_target, CP, curvature=None):
  """
  This function returns a limited long acceleration allowed, depending on the existing lateral acceleration
  this should avoid accelerating when losing the target in turns
  """
  # turnlimit3pnw: curvature is the VehicleModel's, from the measured steering angle. None = without understeer, too high on a fast road
  # (1.5 times on the Lightning at 70 mph)
  if curvature is None:
    curvature = angle_steers * CV.DEG_TO_RAD / (CP.steerRatio * CP.wheelbase)
  a_total_max = np.interp(v_ego, _A_TOTAL_MAX_BP, _A_TOTAL_MAX_V)
  a_y = v_ego ** 2 * curvature
  a_x_allowed = math.sqrt(max(a_total_max ** 2 - a_y ** 2, 0.))

  return [a_target[0], min(a_target[1], a_x_allowed)]


class LongitudinalPlanner:
  def __init__(self, CP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    self.fcw = False
    self.dt = dt
    self.allow_throttle = True
    self.vtsc = VTSCController(CP)   # vtsc: curve speed control, default OFF (behavior-neutral)
    self.veh = PnwVehicle(CP)   # standstillsoft2pnw: Lightning gentle standstill-launch accel cap (Tesla -> inf)
    self.curve_speed = CurveSpeed(dt)   # upstream: at most -0.5 m/s^2 on the model's candidate before a sharp curve. Off with veh.own_curve_speed
    self.mode_known = True   # port0113: last state of the selfdriveStatePnw gate, to log its transitions
    self.turn_curvature_ok = True   # turnlimit3pnw: last state of the controlsState.curvature gate, to log its transitions
    self.model_lead_ok = True  # lead2pnw: last state of the modelV2 alive/valid gate, to log its transitions
    # lead2pnw: opt-out toggle "Disable Model Lead Prediction", re-read at 1 Hz (no restart). A failed read keeps the
    # last value (default False = the feature runs) and is logged.
    self.model_lead_disabled = False
    self._model_lead_read_t = -1e9
    self._model_lead_err_t = -1e9
    try:
      from openpilot.common.params import Params as _Pp
      self._params = _Pp()
    except Exception:
      cloudlog.exception("lead2pnw: cannot open params -- DisableModelLeadPrediction is not read, model lead prediction stays ON")
      self._params = None
    # speedadjust2pnw: limit-drop + police cruise cap, default OFF. fordtsr2pnw: told by capability whether the car's own
    # traffic-sign camera limit may be weighed against the map limit.
    self.speedadjust = SpeedAdjustController(CP, sign_limit=self.veh.camera_speed_limit, sign_gaps_only=self.veh.speed_limit_gaps_only)
    self.leadloss = LeadLossHoldShadow()   # leadloss2pnw: SHADOW-only lead-dropout detector (logs, never actuates)
    self._leadloss_err_t = None   # leadlossr2pnw: monotonic time of the last logged detector failure (None = never)
    self._leadloss_err_n = 0      # leadlossr2pnw: detector failures since that log line
    self.stopgo = StopGoHandoff()   # stopgo2pnw: lead-pulling-away-from-a-stop hand-off of the stop decision to the MPC
    self.would_start = WouldStart()   # stopgotruck2pnw: log only, a car without a radar
    # autostart2pnw: None without openpilot longitudinal. With the truck's gap setting near_car below holds behind a lost car
    self.autostart = AutoStart(lost_hold=not self.veh.truck_gap) if self.veh.auto_start else None
    self.autostart_on: bool | None = None   # opt-OUT toggle DisableAutoStart, read at 1 Hz. None = not readable = off
    self._autostart_read_t = -1e9
    self._autostart_err_t = -1e9
    self._autostart_fail_t = -1e9   # its own throttle, so no other log hides a failure
    self._ford_dead_s = 0.0
    self.full_stop = FullStop() if self.veh.op_long else None   # fullstop3pnw
    self.full_stop_on: bool | None = None   # opt-OUT toggle DisableFullStop, read at 1 Hz. None = not readable = off
    self._full_stop_read_t = self._full_stop_err_t = self._full_stop_fail_t = -1e9
    self.sonar = SonarHold() if self.veh.front_sonar else None   # usshold3pnw: None on every other car
    self._sonar_fail_t = -1e9
    self.stopnear_tuning = Tuning()   # /data/pnw/stopnear.json
    self.stopnear = StopNear(self.dt, self.stopnear_tuning) if self.veh.truck_gap else None   # stopnear2pnw: None on every other car
    self._stopnear_logged = False
    self.near_car = None if self.stopnear is None else NearCar(self.dt)
    self._near_car_err_t = -math.inf
    self.stop_closer: bool | None = None   # not the opt-OUT toggle KeepSafeStopDistance, read at 1 Hz. None = not readable = off
    self._stop_closer_read_t = self._stop_closer_err_t = -1e9
    self.follow = FollowGap(self.dt) if self.veh.truck_gap else None   # followgap2pnw: None on every other car
    self.ssa = SetSpeedShadow(self.dt)   # Set Speed Assist: logs on every car, lifts only where openpilot controls the speed
    self.ssa_on: bool | None = None   # ssaactive2pnw: opt-OUT toggle DisableSetSpeedAssist, re-read at 1 Hz (no restart). None = not readable = no lift
    self._ssa_read_t = -1e9
    self._ssa_err_t = -1e9
    self._stopgo_err_t = None       # monotonic time of the last logged stopgo failure (None = never)
    self._stopgo_pub_t = -1e9
    try:
      from openpilot.common.params import Params as _P
      self._stopgo_mem = _P("/dev/shm/params")
    except Exception:
      cloudlog.exception("stopgo2pnw: cannot open the mem-param store -- StopGoStatus telemetry will NOT be recorded, " +
                         "and on the Lightning with openpilot longitudinal the truck's gap setting cannot be read (fordgap2pnw)")
      self._stopgo_mem = None

    self.truck_gap = TruckGap(time.monotonic())   # fordgap2pnw: the truck's own gap setting (1 to 4)
    self._truck_gap_tick = 0
    self.dial = DialGap() if self.veh.dial_gap else None   # tesladial2pnw: None on every other car
    self._truck_gap_enabled = False          # enabled at the last tick
    self._truck_gap_park_t = -math.inf       # last read in Park
    self._truck_gap_fault: str | None = None  # how this loss was logged: "info" (Park) or "error"
    self.t_follow: float | None = None     # the T_FOLLOW given to the MPC, for the log

    self.a_desired = init_a
    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.prev_accel_clip = [ACCEL_MIN, ACCEL_MAX]
    self.output_a_target = 0.0
    self._v_ego_good, self._v_ego_err_t = init_v, -1e9
    self.output_should_stop = False
    self.stop_hold = StopHold()  # stophold2pnw: debounced stop release (stop_hold.py)

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def _experimental(self, sm) -> tuple[bool, bool]:
    """port0113: (Experimental, known). selfdrived sends the mode in selfdriveStatePnw. Not known = Experimental, so the model's braking and
    its stops count, but nothing of ours that speeds the car up may run."""
    known = bool(sm.alive['selfdriveStatePnw'] and sm.valid['selfdriveStatePnw'])
    if known != self.mode_known and (known or sm.alive['selfdriveState']):   # both come from selfdrived: only one missing is a fault
      self.mode_known = known
      if known:
        cloudlog.warning("port0113: selfdriveStatePnw usable again")
      else:
        cloudlog.error("port0113: selfdriveStatePnw dead or invalid, Chill or Experimental not known: the plan keeps the model's limits, " +
                       "no Set Speed Assist, no auto start, no near stop, no steady following")
    return bool(sm['selfdriveStatePnw'].experimentalMode) if known else True, known

  def _leadloss_shadow_step(self, sm, v_ego):
    """leadloss2pnw: SHADOW lead-dropout detector -- logs a `lead_loss_hold_shadow` event when a close,
    closing, confident lead suddenly vanishes (the radar-less-Lightning-in-a-curve dropout). Log-only, never
    touches control, and must NEVER raise into the planner, even on a bad message.

    leadlossr2pnw (Rule 2): the failure path used to be `except Exception: pass`, so a broken detector would
    have silently stopped the very telemetry the lead-loss-hold decision is based on. It now logs: the first
    failure immediately (with traceback), then at most one line per LEADLOSS_ERR_LOG_S, each carrying how many
    failures happened since the previous line."""
    try:
      # leadlossgate2pnw: sm.valid['carState'] is the carState message's own valid flag -- False on the frozen-carState /
      # canBusMissing segments that produced 3 of the reviewed shadow events
      self.leadloss.update(sm['radarState'].leadOne, v_ego, sm['carState'].aEgo, sm.valid['carState'])
    except Exception:
      self._leadloss_err_n += 1
      now = time.monotonic()
      if self._leadloss_err_t is None or now - self._leadloss_err_t >= LEADLOSS_ERR_LOG_S:
        cloudlog.exception("leadloss2pnw: shadow detector FAILED -- planner unaffected, but lead_loss_hold_shadow telemetry " +
                           f"is NOT being recorded ({self._leadloss_err_n} failure(s) since the last log)")
        self._leadloss_err_t = now
        self._leadloss_err_n = 0

  def _stopgo_log_err(self, what):
    now = time.monotonic()
    if self._stopgo_err_t is None or now - self._stopgo_err_t >= STOPGO_ERR_LOG_S:
      cloudlog.exception(f"stopgo2pnw: {what} FAILED -- hand-off OFF this tick (today's e2e stop stays authoritative)")
      self._stopgo_err_t = now

  def _stopgo_step(self, sm, v_ego, reset_state, force_slow_decel, experimental=True, e2e_accel=0.0) -> bool:
    """stopgo2pnw: True = hand the stop decision to the MPC this tick. Fail-closed: any exception is logged and means False.
    Without a radar always False: the gate runs only for the log (stopgotruck2pnw)."""
    try:
      # the planner's own PnwVehicle is a different instance from VTSC's: it needs its own (throttled, never-raising) curve.json reload for the switch
      self.veh.refresh_curve_brain_cfg(log_event=False)
      radar = not self.CP.radarUnavailable
      lead_usable = sm.alive['radarState'] and (radar or (sm.valid['radarState'] and sm.valid['modelV2']))   # camera only: a frozen model frame is no lead
      lead = sm['radarState'].leadOne if lead_usable else None
      on = self.stopgo.update(
        enabled=self.veh.stop_go_handoff and self.CP.openpilotLongitudinalControl, active=not reset_state, v_ego=v_ego,
        lead=lead, radar_expected=radar,
        driver_braking=bool(sm['carState'].brakePressed), force_decel=bool(force_slow_decel), dt=self.dt,
        driver_gas=bool(sm['carState'].gasPressed), e2e_accel=float(e2e_accel), experimental=bool(experimental))
      if not radar:
        model_stop = bool(sm['modelV2'].action.shouldStop) if sm.valid['modelV2'] else None
        self.would_start.step(on, v_ego, lead, model_stop, bool(sm['carState'].gasPressed),
                              time.time(), time.monotonic())  # noqa: TID251 -- wall clock, to find the stop in the logs
      return on and radar
    except Exception:
      self.stopgo.active = False
      self._stopgo_log_err("hand-off gate")
      return False

  def _auto_start_on(self) -> bool:
    # autostart2pnw: it moves the car, so unreadable = off until it is readable again. The bytes on disk: get_bool() reads a damaged file as False = run
    now = time.monotonic()
    if now - self._autostart_read_t >= 1.0:
      self._autostart_read_t = now
      try:
        with open(self._params.get_param_path("DisableAutoStart"), "rb") as f:
          on = {b"0": True, b"1": False}[f.read(2)]
        if on is not self.autostart_on:
          cloudlog.warning(f"autostart2pnw: auto start on = {on}")
        self.autostart_on = on
      except Exception:
        self.autostart_on = None
        if now - self._autostart_err_t >= 60.:
          self._autostart_err_t = now
          cloudlog.exception("autostart2pnw: DisableAutoStart unreadable, auto start is off until it can be read")
    return bool(self.autostart_on)

  def _full_stop_on(self) -> bool:
    # fullstop3pnw: it moves the car, so unreadable = off. The bytes on disk, as in _auto_start_on
    now = time.monotonic()
    if now - self._full_stop_read_t >= 1.0:
      self._full_stop_read_t = now
      try:
        with open(self._params.get_param_path("DisableFullStop"), "rb") as f:
          on = {b"0": True, b"1": False}[f.read(2)]
        if on is not self.full_stop_on:
          cloudlog.warning(f"fullstop3pnw: full stop on = {on}")
        self.full_stop_on = on
      except Exception:
        self.full_stop_on = None
        if now - self._full_stop_err_t >= 60.:
          self._full_stop_err_t = now
          cloudlog.exception("fullstop3pnw: DisableFullStop unreadable, no full stop until it can be read")
    return bool(self.full_stop_on)

  def _full_stop_step(self, sm, v_ego, active, a_plan, plan_stop, a_mpc) -> tuple[float, bool]:
    """fullstop3pnw: (accel, shouldStop) in place of the plan's. An exception is logged and means the plan's, and nothing more at this stop."""
    if self.full_stop is None:
      return a_plan, plan_stop
    try:
      on = self._full_stop_on()
      active = active and on and all(sm.alive[s] and sm.valid[s] for s in ('modelV2', 'radarState', 'carState', 'controlsState', 'selfdriveState'))
      if not active:
        return self.full_stop.off(a_plan, plan_stop, v_ego)
      CS, lead = sm['carState'], sm['radarState'].leadOne
      # a point that only the radar sees is often no car at an empty crossing
      lead_d = lead.dRel if lead.present and lead.modelProb >= MIN_MODEL_PROB else math.inf
      return self.full_stop.step(bool(CS.gasPressed or CS.brakePressed), v_ego, CS.steeringAngleDeg, lead_d, sm['modelV2'].action.desiredAcceleration,
                                 plan_stop, float(np.min(self._path_ends(sm))), a_plan, a_mpc, float(self.output_a_target), self.dt)
    except Exception:
      self.full_stop = FullStop()
      if time.monotonic() - self._full_stop_fail_t >= 60.:
        self._full_stop_fail_t = time.monotonic()
        cloudlog.exception("fullstop3pnw: step FAILED, no full stop at this stop")
      return a_plan, plan_stop

  def _sonar_step(self, sm, v_ego, active) -> None:
    """usshold3pnw: is something close in front while we stand. An exception is logged and means no hold."""
    if self.sonar is None:
      return
    try:
      d = sm['carStatePnw'].frontSonar if sm.alive['carStatePnw'] and sm.valid['carStatePnw'] else math.nan
      lead = sm['radarState'].leadOne if sm.alive['radarState'] and sm.valid['radarState'] else None
      self.sonar.step(active and not sm['carState'].gasPressed, v_ego, d, lead, self.dt)
    except Exception:
      self.sonar = SonarHold()
      if time.monotonic() - self._sonar_fail_t >= 60.:
        self._sonar_fail_t = time.monotonic()
        cloudlog.exception("usshold3pnw: step FAILED, the front sensors hold no start")

  @staticmethod
  def _small_leads(sm) -> list:
    """bigdrive3pnw: the small model's leads that are there while radarState has the big one's. Every rule that brakes for a lead looks at them too."""
    radar = sm['radarStatePnw']   # radard sends it right after radarState. Never sent: none are present
    return [radar.smallOne, radar.smallTwo]

  @staticmethod
  def _path_ends(sm) -> list[float]:
    """m, the path ends of the models that must agree: modelV2's, and the small one's while modelV2 is the big one's: either of them can hold a stop.
    In a start by the small model only its own. NaN = not known."""
    model = sm['modelV2']
    end = float(model.position.x[-1]) if len(model.position.x) else math.nan
    if not (model.big and sm.seen['customReserved6']):
      return [end]
    s = sm['customReserved6']
    if s.frameId != model.frameId or not sm.valid['customReserved6']:
      return [end, math.nan]
    small = float(s.smallX[-1]) if len(s.smallX) else math.nan
    return [end, small] if s.big else [small]

  def _autostart_step(self, sm, v_ego, active, force_slow_decel, a_model, a_mpc, stop_mpc, near=False) -> float | None:
    """autostart2pnw, the least accel of a running GO, None = no GO (always without openpilot longitudinal). Any exception is logged and means None.
    near: the near stop runs (the MPC sees the car farther away than it is) or a close car is lost: no GO, as with a stale message."""
    if self.autostart is None:
      return None
    try:
      on = self._auto_start_on()   # also when not active: the row and the log show the live state while parked
      model, CS, lead = sm['modelV2'], sm['carState'], sm['radarState'].leadOne
      stale = not math.isfinite(v_ego) or not all(sm.alive[s] and sm.valid[s] for s in ('modelV2', 'radarState', 'carState', 'controlsState', 'selfdriveState'))
      event = None
      if not stale:
        ends = self._path_ends(sm)
        end_x = float(np.min(ends))   # one that is not known (NaN) = no open path
        event = self.autostart.event(self.dt, v_ego, bool(CS.gasPressed), bool(model.action.shouldStop), end_x, lead,
                                     source=None if math.isnan(end_x) else len(ends))
      ford, obstacle = math.nan, False
      has_ford = self.veh.ford_lead_object   # on another car nothing of Ford's holds a start
      ford_msg = not has_ford or (sm.alive['carStatePnw'] and sm.valid['carStatePnw'])   # card always sends it. Without it: no start
      if has_ford and ford_msg:
        ford, obstacle = sm['carStatePnw'].fordLeadDist, sm['carStatePnw'].fordObstacle
        self._ford_dead_s = 0.0
      elif not ford_msg and on and active:   # not in Park or while charging, where the camera sleeps
        self._ford_dead_s += self.dt
        if FORD_DEAD_S <= self._ford_dead_s < FORD_DEAD_S + self.dt:
          cloudlog.error(f"autostart2pnw: carStatePnw alive={sm.alive['carStatePnw']} valid={sm.valid['carStatePnw']} for {FORD_DEAD_S:.0f} s: no auto start")
      # with a radar, both must see it, as in stopgo_pnw. Else it can be a point that is no car (modelProb 0), and the camera's own place, up to 5 m
      # nearer for one tick, looks like another car and ends the GO (Tesla, 2026-12-21 08:24:40). Without a radar this changes nothing
      seen = not stale and lead.present and lead.modelProb >= MIN_MODEL_PROB and (lead.radar or self.CP.radarUnavailable)
      cam = (lead.dRel, lead.vLead, lead.yRel, sm.updated['radarState']) if seen else (math.nan, math.nan, math.nan, False)
      return self.autostart.step(active and on, stale or near, v_ego, event, ford_msg, ford, obstacle, cam, bool(CS.brakePressed),
                                 bool(CS.gasPressed), bool(force_slow_decel), a_model, a_mpc, bool(stop_mpc), self.dt,
                                 sonar=self.sonar is not None and self.sonar.near)
    except Exception:
      self.autostart.error()
      if time.monotonic() - self._autostart_fail_t >= STOPGO_ERR_LOG_S:
        self._autostart_fail_t = time.monotonic()
        cloudlog.exception("autostart2pnw: step FAILED, no auto start this tick")
      return None

  def _stop_closer_on(self) -> bool:
    # stopnear2pnw: on by default, but it lets the truck roll nearer, so unreadable = off. The bytes on disk, as in _auto_start_on
    now = time.monotonic()
    if now - self._stop_closer_read_t >= 1.0:
      self._stop_closer_read_t = now
      try:
        with open(self._params.get_param_path("KeepSafeStopDistance"), "rb") as f:
          on = {b"0": True, b"1": False}[f.read(2)]
        if on is not self.stop_closer:
          cloudlog.warning(f"stopnear2pnw: stop closer on = {on}")
        self.stop_closer = on
      except Exception:
        self.stop_closer = None
        if now - self._stop_closer_err_t >= 60.:
          self._stop_closer_err_t = now
          cloudlog.exception("stopnear2pnw: KeepSafeStopDistance unreadable, no near stop until it can be read")
    return bool(self.stop_closer)

  def _near_car_step(self, sm, v_ego, active, near) -> bool:
    """stopnear2pnw: True = the car of the near stop is lost, and nothing shows that it left: the plan may not go above a stop. After _stopnear_step."""
    if self.near_car is None:
      return False
    fast = DRIVES_V < v_ego < math.inf
    if not active or sm['carState'].gasPressed or fast:   # not in the try below: this always ends it
      self.near_car.end("off" if not active else "speed" if fast else "gas")
      return False
    try:
      radar_ok, ford_ok = (sm.alive[s] and sm.valid[s] for s in ('radarState', 'carStatePnw'))
      lead = sm['radarState'].leadOne if radar_ok else log.RadarState.LeadData.new_message()
      return self.near_car.step(near, v_ego, lead, sm['carStatePnw'].fordLeadDist if ford_ok else math.nan, self._path_y(sm, lead),
                                bool(sm.updated['radarState']), self.output_a_target)
    except Exception:
      if time.monotonic() - self._near_car_err_t >= 60.:
        self._near_car_err_t = time.monotonic()
        cloudlog.exception("stopnear2pnw: near car step FAILED, the car of a near stop counts as lost")
      return self.near_car.error()

  @staticmethod
  def _path_y(sm, lead) -> float:
    """m, the model's path beside the lead."""
    path = sm['modelV2'].position
    return float(np.interp(lead.dRel + CAMERA_TO_FRONT, path.x, path.y)) if len(path.x) else math.nan

  def _stopnear_step(self, sm, v_ego, active) -> bool:
    """stopnear2pnw: True = self.stopnear.a is the plan, and the MPC sees the car self.stopnear.nearer m farther.
    An exception is logged and means False for the rest of the drive."""
    if self.stopnear is None or self.stopnear.why == "error":
      return False
    if not self._stop_closer_on():
      why = "toggleUnreadable" if self.stop_closer is None else "toggle"
      if self.stopnear.why != why:
        if self.stopnear.on:
          cloudlog.event("stop_near", on=False, why=why, v_ego=round(v_ego, 2))
        self.stopnear = StopNear(self.dt, self.stopnear_tuning)   # nothing is kept
        self.stopnear.why = why
      return False
    try:
      CS, radar, model = sm['carState'], sm['radarState'], sm['modelV2']
      ford_msg = sm.alive['carStatePnw'] and sm.valid['carStatePnw']   # card always sends it on this car
      # not while auto start runs: its floor would override the stop of this. Not behind the next car while its own car is lost
      active = active and (self.autostart is None or self.autostart.path is None) and not self.near_car.hold
      turns = (CS.leftBlinker or CS.rightBlinker or not abs(CS.steeringAngleDeg) <= STOPNEAR_MAX_STEER or
               model.meta.laneChangeState != log.LaneChangeState.off)
      driver = CS.gasPressed or CS.brakePressed or turns
      ok = active and sm['selfdriveState'].state == log.SelfdriveState.OpenpilotState.enabled and not driver and all(
        sm.alive[s] and sm.valid[s] for s in ('radarState', 'carState', 'modelV2', 'controlsState', 'selfdriveState'))
      ok = ok and not any(q.present and q.dRel < radar.leadOne.dRel - NEARER_CAR for q in self._small_leads(sm))   # another car, for one of the models
      if ok and not ford_msg and not self._stopnear_logged:
        self._stopnear_logged = True
        cloudlog.error(f"stopnear2pnw: carStatePnw alive={sm.alive['carStatePnw']} valid={sm.valid['carStatePnw']}: no near stop")
      ford, obstacle = (sm['carStatePnw'].fordLeadDist, sm['carStatePnw'].fordObstacle) if ford_msg else (None, False)
      danger = bool(obstacle or CS.stockAeb or CS.stockFcw or model.meta.hardBrakePredicted or self.mpc.crash_cnt)   # crash_cnt 3 = fcw
      near = self.stopnear.step(ok, self.truck_gap.last if self.truck_gap_ok else None, v_ego, radar.leadOne, radar.leadTwo, ford, danger,
                                self._path_y(sm, radar.leadOne), self._path_ends(sm), model.action.desiredAcceleration)
      if near:
        self.stopnear.a = self.stopnear.accel(v_ego, radar.leadOne, self.truck_gap.last, float(self.output_a_target))
      return near
    except Exception:
      cloudlog.exception("stopnear2pnw: step FAILED, no near stop until the next drive")
      self.stopnear.why, self.stopnear.on, self.stopnear.nearer = "error", False, 0.0
      return False

  def _follow_step(self, sm, v_ego, v_cruise, capped, active, a_model, a_old) -> float | None:
    """followgap2pnw: the plan in place of min(model, MPC), None = that plan. An exception is logged and means None for the rest of the drive."""
    if self.follow is None or self.follow.why == "error":
      return None
    try:
      CS, radar, model, ss = sm['carState'], sm['radarState'], sm['modelV2'], sm['selfdriveState']
      active = active and ss.state == log.SelfdriveState.OpenpilotState.enabled and not (CS.gasPressed or CS.brakePressed) and all(
        sm.alive[s] and sm.valid[s] for s in ('radarState', 'carState', 'modelV2', 'controlsState', 'selfdriveState'))
      danger = bool(CS.stockAeb or CS.stockFcw or model.meta.hardBrakePredicted or model.action.shouldStop or self.mpc.crash_cnt)   # crash_cnt 3 = fcw
      path_y = float(np.interp(radar.leadOne.dRel + CAMERA_TO_FRONT, model.position.x, model.position.y)) if len(model.position.x) else math.nan
      # jlmerge2pnw: the small model brakes harder than the big one: then its braking counts, as in Set Speed Assist
      if sm.alive['customReserved6'] and sm.valid['customReserved6'] and math.isfinite(a_model):
        jl = sm['customReserved6']
        if jl.big and jl.frameId == model.frameId and math.isfinite(jl.cutSmall):
          a_model = min(a_model, jl.cutSmall)
      return self.follow.step(bool(self.follow.enabled), active, danger, float(v_ego), float(v_cruise), capped,
                              (radar.leadOne, radar.leadTwo, *(q for q in self._small_leads(sm) if q.present)),   # the nearest counts
                              path_y, self.t_follow, a_model, float(self.output_a_target), float(a_old))
    except Exception:
      cloudlog.exception("followgap2pnw: step FAILED, no steady following until the next drive")
      self.follow.fail()
      return None

  def _dial_step(self, sm, baseline, active) -> float | None:
    """tesladial2pnw: the T of the Tesla's distance dial, None = the personality's. An exception is logged and means None for the rest of the drive."""
    try:
      pos = sm['carStatePnw'].gapSetting if sm.alive['carStatePnw'] and sm.valid['carStatePnw'] else 0
      return self.dial.step(pos, baseline, self.dt, active)
    except Exception:
      cloudlog.exception("tesladial2pnw: step FAILED, the personality sets the time gap until the next drive")
      self.dial = None
      return None

  def _stopgo_publish(self, sm, mpc_a, mpc_stop, e2e_stop):
    """Per-tick forensics for ces_events (ces_pnw cherry-picks these keys from the StopGoStatus mem-param -- add a key here, add it to
    STOPGO_TELE_KEYS there, or it evaporates)."""
    if self._stopgo_mem is None:
      return
    now = time.monotonic()
    if now - self._stopgo_pub_t < STOPGO_PUB_S:
      return
    self._stopgo_pub_t = now
    log_only = self.CP.radarUnavailable
    try:
      self._stopgo_mem.put("StopGoStatus", {
        "eng": bool(sm['selfdriveState'].enabled), "lAct": bool(sm['carControl'].longActive), "e2eStop": bool(e2e_stop),
        "mpcA": round(float(mpc_a), 3), "mpcStop": bool(mpc_stop), "stopHand": bool(self.stopgo.active and not log_only),
        "stopHandWhy": ("log only: " if log_only else "") + self.stopgo.why, "wouldStart": self.would_start.last,
        "auto": None if self.autostart is None else self.autostart.status() | {"on": self.autostart_on, "mono": now},
        "ssa": self.ssa.status(), "gapSet": self.truck_gap.last if self.dial is None else self.dial.last,
        "gapOk": self.truck_gap_ok if self.dial is None else self.dial.ok,
        "gapT": None if self.t_follow is None else round(float(self.t_follow), 2),
        "stopNear": None if self.stopnear is None else self.stopnear.status() | {"hold": self.near_car.hold},
        "fullStop": None if self.full_stop is None else self.full_stop.status() | {"on": self.full_stop_on},
        "sonar": None if self.sonar is None else self.sonar.status(),
        "follow": None if self.follow is None else self.follow.status()})
    except Exception:
      self._stopgo_log_err("StopGoStatus publish")

  @property
  def truck_gap_ok(self) -> bool | None:
    """fordgap2pnw: False = the truck's setting is unknown, None = none seen yet (start, or another car)."""
    return False if self.truck_gap.unknown else None if self.truck_gap.last is None else True

  def _read_truck_gap(self, enabled: bool, parked: bool, at_once: bool) -> int | None:
    """fordgap2pnw: the gap setting in force, read at 5 Hz (at_once: now); None on every other car. Every change is logged.
    In Park the camera can sleep (charging with the ignition on): no value is a fault only after _TRUCK_GAP_LOST_S out of Park."""
    if not self.veh.truck_gap:
      return None
    self._truck_gap_tick += 1
    gap = self.truck_gap
    if self._truck_gap_tick % TRUCK_GAP_READ_TICKS != 1 and not at_once:
      return gap.setting
    before = (gap.last, gap.unknown)
    gap.read(self._stopgo_mem, started=enabled)
    now = time.monotonic()
    if parked:
      self._truck_gap_park_t = now
    if gap.unknown:
      fault = "error" if now - self._truck_gap_park_t >= _TRUCK_GAP_LOST_S else "info"
      if self._truck_gap_fault not in (fault, "error"):
        self._truck_gap_fault = fault
        text = f"fordgap2pnw: gap setting unknown, no valid value from the truck (last one: {gap.last}), using setting {gap.setting}"
        if fault == "error":
          cloudlog.error(text)
        else:
          cloudlog.info(f"{text}; in Park or just out of it, no fault yet")
    else:
      self._truck_gap_fault = None
      if (gap.last, gap.unknown) != before:
        cloudlog.warning(f"fordgap2pnw: truck gap setting {gap.last} (was {f'unknown, last one {before[0]}' if before[1] else before[0]})")
    return gap.setting

  def _model_lead_disabled_now(self) -> bool:
    # lead2pnw: a read failure keeps the LAST value, not the default (TOGGLE-CONVENTIONS step 5 says default): a
    # troubleshooting switch the driver turned ON must stay ON (same as DisableFordConvenience). Logged every 60 s.
    now = time.monotonic()
    if self._params is not None and now - self._model_lead_read_t >= 1.0:
      self._model_lead_read_t = now
      try:
        v = self._params.get_bool("DisableModelLeadPrediction")
        if v != self.model_lead_disabled:
          cloudlog.warning(f"lead2pnw: Disable Model Lead Prediction = {v}")
        self.model_lead_disabled = v
      except Exception:
        if now - self._model_lead_err_t >= 60.:
          self._model_lead_err_t = now
          cloudlog.exception(f"lead2pnw: DisableModelLeadPrediction unreadable, keeping {self.model_lead_disabled}")
    return self.model_lead_disabled

  def _set_speed_assist_on(self) -> bool:
    # ssaactive2pnw: it speeds the car up, so unreadable = no lift until it is readable again. Logged every 60 s.
    if not self.CP.openpilotLongitudinalControl:
      return False
    now = time.monotonic()
    if now - self._ssa_read_t >= 1.0:
      self._ssa_read_t = now
      try:
        off = self._params.get("DisableSetSpeedAssist")   # not get_bool: that reads an unreadable file as False = run
        if off is None:
          raise OSError("empty or unreadable")   # manager writes the default at every start
        on = not off
        if on is not self.ssa_on:
          cloudlog.warning(f"ssaactive2pnw: Set Speed Assist on = {on}")
        self.ssa_on = on
      except Exception:
        self.ssa_on = None
        if now - self._ssa_err_t >= 60.:
          self._ssa_err_t = now
          cloudlog.exception("ssaactive2pnw: DisableSetSpeedAssist unreadable, Set Speed Assist is off until it can be read")
    return bool(self.ssa_on)

  def update(self, sm):
    if len(sm['carControl'].orientationNED) == 3:
      accel_coast = get_coast_accel(sm['carControl'].orientationNED[1])
    else:
      accel_coast = ACCEL_MAX

    v_ego = v_ego_raw = sm['carState'].vEgo
    if math.isfinite(v_ego):
      self._v_ego_good = v_ego
    else:   # else NaN stays in prev_accel_clip for good, and the stop hold ends. The rules below that check it themselves get the raw value
      v_ego = self._v_ego_good
      if time.monotonic() - self._v_ego_err_t >= 60.:
        self._v_ego_err_t = time.monotonic()
        cloudlog.error(f"longitudinal_planner: vEgo is {v_ego_raw}, the last good one ({v_ego:.2f} m/s) counts and the plan does not accelerate")

    self._leadloss_shadow_step(sm, v_ego)

    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    # speedanchor2pnw (F2): keep the driver's raw, PRE-VTSC cruise set around — speedadjust needs it to
    # anchor its limit-drop ratio / seed its cap slew off the driver's actual intent, not a value VTSC
    # has already curve-reduced (see the SpeedAdjustController.cap() docstring for the full rationale).
    v_cruise_set = v_cruise

    # vtsc: lower the cruise target for an upcoming curve (default OFF -> returns v_cruise unchanged).
    # SAFETY (Gemini-reviewed): enforce in the WIRING that VTSC can only ever REDUCE v_cruise and can
    # never inject NaN/negative — don't trust the core's contract. A bad cap could otherwise make the
    # car accelerate (cap > set speed) or brake violently / crash the MPC (negative / NaN).
    cap_v = self.vtsc.cap(sm, v_cruise, v_ego)
    if cap_v is not None and not math.isnan(cap_v):
      v_cruise = max(0.0, min(v_cruise, float(cap_v)))

    # speedadjust2pnw: auto speed reduction for a lower posted limit / police ahead (default OFF ->
    # returns v_cruise unchanged). SAME wiring-enforced REDUCE-ONLY + NaN guard as VTSC above — never
    # trust the core's contract: a bad cap must not accelerate the car or inject NaN into the MPC.
    # speedanchor2pnw (F2): pass v_cruise_set (pre-VTSC) SEPARATELY from v_cruise (the VTSC-reduced
    # effective ceiling) — anchor/seed off the driver's raw set, but stay reduce-only bounded against
    # the effective ceiling below, same as before. speedanchor2pnw (F_uninit): also pass
    # v_cruise_initialized so speedadjust skips anchoring/seeding off the V_CRUISE_UNSET sentinel.
    cap_sa = self.speedadjust.cap(sm, v_cruise_set, v_cruise, v_ego, v_cruise_initialized)
    if cap_sa is not None and not math.isnan(cap_sa):
      v_cruise = max(0.0, min(v_cruise, float(cap_sa)))

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off
    force_slow_decel = sm['controlsState'].forceDecel

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    reset_state = reset_state or not v_cruise_initialized

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    accel_clip = [ACCEL_MIN, get_max_accel(v_ego)]
    steer_angle_without_offset = sm['carState'].steeringAngleDeg - sm['vehicleParameters'].angleOffsetDeg
    curvature = sm['controlsState'].curvature
    curvature_ok = bool(sm.alive['controlsState'] and sm.valid['controlsState'] and math.isfinite(curvature))
    if curvature_ok != self.turn_curvature_ok:
      self.turn_curvature_ok = curvature_ok
      if curvature_ok:
        cloudlog.warning("turnlimit3pnw: controlsState.curvature usable again for the turn limit")
      else:
        cloudlog.error("turnlimit3pnw: controlsState dead or invalid or its curvature not finite, turn limit from the steering angle without understeer")
    accel_clip = limit_accel_in_turns(v_ego, steer_angle_without_offset, accel_clip, self.CP, curvature if curvature_ok else None)

    # standstillsoft2pnw: gentle the accel CEILING out of a standstill so a follow-launch behind a
    # departing lead is a soft ramp, not a ~2.0 m/s^2 lurch (the red-light "lurch forward" fix). REDUCE-
    # ONLY on the ceiling (min) so it can never raise the accel limit / speed the car up; braking bound
    # accel_clip[0] is untouched. Lightning-only — the Tesla path returns +inf (min leaves it unchanged).
    if self.stopnear is not None:
      self.stopnear_tuning.read(time.monotonic())
    start_accel = self.stopnear_tuning.v["start_accel"]
    accel_clip[1] = min(accel_clip[1], self.veh.gentle_launch_accel(v_ego, start_accel))

    if reset_state:
      self.v_desired_filter.x = v_ego
      # Clip aEgo to cruise limits to prevent large accelerations when becoming active
      self.a_desired = np.clip(sm['carState'].aEgo, accel_clip[0], accel_clip[1])
      self.curve_speed.reset()

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))
    throttle_probs = sm['modelV2'].meta.disengagePredictions.gasPressProbs
    throttle_prob = throttle_probs[1] if len(throttle_probs) > 1 else 1.0
    # Don't clip at low speeds since throttle_prob doesn't account for creep
    self.allow_throttle = throttle_prob > ALLOW_THROTTLE_THRESHOLD or v_ego <= MIN_ALLOW_THROTTLE_SPEED

    if not self.allow_throttle:
      clipped_accel_coast = max(accel_coast, accel_clip[0])
      clipped_accel_coast_interp = np.interp(v_ego, [MIN_ALLOW_THROTTLE_SPEED, MIN_ALLOW_THROTTLE_SPEED*2], [accel_clip[1], clipped_accel_coast])
      accel_clip[1] = min(accel_clip[1], clipped_accel_coast_interp)

    # mapd2pnw: cap cruise to the official pfeiferj mapd suggested speed (speed-limit + map/vision
    # curve control). Inert by default — suggestedSpeed is 0 unless the user enables a mapd control
    # in MapdSettings (all default OFF). Only ever REDUCES v_cruise, only when openpilot controls
    # longitudinal. Guards: alive (NOT just valid — a crashed mapd leaves a stale 'valid' last message)
    # and a low floor to reject near-zero garbage. The MPC bounds the resulting decel rate, and this
    # composes with VTSC (both only lower the speed → the minimum wins).
    if self.CP.openpilotLongitudinalControl and sm.alive['mapdOut'] and sm.valid['mapdOut']:
      mapd_suggested = sm['mapdOut'].suggestedSpeed
      if MIN_MAPD_SUGGESTED_SPEED < mapd_suggested < v_cruise:
        v_cruise = mapd_suggested

    if force_slow_decel:
      v_cruise = 0.0

    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.a_desired)
    else:   # upstream 0d57eadd7: with stock ACC the plan starts at the measured motion
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
    personality = sm['selfdriveState'].personality
    # fordgap2pnw: on the Lightning with openpilot longitudinal the truck's gap setting gives the T for every personality.
    enabled = bool(sm['selfdriveState'].enabled)
    # SET: read the setting now and start at its T, also when it changed just before
    just_set = enabled and not self._truck_gap_enabled
    self._truck_gap_enabled = enabled
    parked = sm.alive['carState'] and sm['carState'].gearShifter == car.CarState.GearShifter.park
    if self.follow is not None:
      self.follow.read(self._params)   # before its gaps are used, and also after an error of the rule
    t_follow_override = self.veh.truck_gap_t_follow(
      self._read_truck_gap(enabled, parked, at_once=just_set), v_ego,
      dt=self.dt,
      # enabled, not longActive: a short gas press must not let a new setting jump
      active=enabled and not just_set,
      gaps=self.follow.gaps if self.follow is not None else None,
    )
    if self.dial is not None:
      t_follow_override = self._dial_step(sm, get_T_FOLLOW(personality), enabled and not just_set)
    self.t_follow = get_T_FOLLOW(personality) if t_follow_override is None else t_follow_override
    # fordgap2pnw: a T below Standard's always gets Aggressive's fast reaction, as upstream pairs them. Truck gap 1 with the slow
    # reaction ended 2 m closer behind a hard-braking lead than today. The same for position 1 of the Tesla's dial.
    fast = self.t_follow < get_T_FOLLOW(log.LongitudinalPersonality.standard)
    experimental, mode_known = self._experimental(sm)
    near = self._stopnear_step(sm, v_ego_raw, self.CP.openpilotLongitudinalControl and experimental and mode_known and not (reset_state or force_slow_decel))
    # else the plan brakes for its own speed. In the simulation the truck was up to 0.5 m/s faster on a downhill, and stopped 2 ft nearer
    if near and v_ego > self.v_desired_filter.x:
      self.v_desired_filter.x = float(v_ego)
      self.mpc.set_cur_state(self.v_desired_filter.x, self.a_desired)
    hold = self._near_car_step(sm, v_ego_raw, self.CP.openpilotLongitudinalControl and not reset_state, near)
    # near: the cost on a change of its acceleration would keep the braking until the truck stands, 1 to 3 m too early
    self.mpc.set_weights(prev_accel_constraint and not near, personality=log.LongitudinalPersonality.aggressive if fast else personality)
    # lead2pnw: the model lead accel trajectory only with openpilot longitudinal; stock ACC stays radar-only (commaai 783741475).
    # A dead or invalid modelV2 is never fused (radar-only), and each switch is logged.
    model_v2 = None
    if self.CP.openpilotLongitudinalControl and not self._model_lead_disabled_now():
      # Carbon (261ad0ce): a stalled radard leaves a frozen radarState; never fuse live model leads onto it
      model_ok = bool(sm.alive['modelV2'] and sm.valid['modelV2'] and sm.alive['radarState'] and sm.valid['radarState'])
      if model_ok != self.model_lead_ok:
        if model_ok:
          cloudlog.warning("lead2pnw: modelV2 and radarState usable again, MPC lead trajectory model + radar")
        else:
          cloudlog.error("lead2pnw: modelV2 or radarState dead or invalid, MPC lead trajectory radar-only")
        self.model_lead_ok = model_ok
      model_v2 = sm['modelV2'] if model_ok else None
    self.mpc.update(sm['radarState'], v_cruise, personality=sm['selfdriveState'].personality,
                     t_follow_override=t_follow_override, model_v2=model_v2, nearer=0.0 if self.stopnear is None else self.stopnear.nearer,
                     small=self._small_leads(sm))

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Interpolate 0.05 seconds and save as starting point for next iteration
    a_prev = self.a_desired
    self.a_desired = float(np.interp(self.dt, CONTROL_N_T_IDX, self.a_desired_trajectory))
    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.a_desired + a_prev) / 2.0

    action_t =  self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    if self.veh.long_tuning is None:
      output_should_stop_mpc = should_stop(v_ego, output_a_target_mpc)
    else:   # as in 0.11.1: from the planned speed, with the car's own limit
      output_should_stop_mpc = bool(self.v_desired_trajectory[0] < self.veh.long_tuning.v_ego_stopping and output_a_target_mpc < 0.1)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration
    a_e2e_curve = output_a_target_e2e
    if not self.veh.own_curve_speed:
      a_e2e_curve += self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll, small_path(sm)[0])
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    # stopgo2pnw: while a lead is demonstrably pulling away from a standstill the MPC's stop decision replaces the e2e veto (stopgo_pnw);
    # handoff False is exactly the stock combine.
    handoff = self._stopgo_step(sm, v_ego_raw, reset_state, force_slow_decel, experimental and mode_known, output_a_target_e2e)
    # ssaactive2pnw: Set Speed Assist lifts the model's candidate only, so the MPC (lead, every speed cap) and the clips below still bound it.
    # 0.0 when disabled or with stock ACC: the candidate is then the model's own value, untouched.
    long_active = self.CP.openpilotLongitudinalControl and not reset_state
    lift = self.ssa.lift_step(sm, active=long_active and experimental and mode_known and not handoff, on=self._set_speed_assist_on(), v_target=v_cruise,
                              a_model=a_e2e_curve, a_mpc=output_a_target_mpc)
    a_e2e = a_e2e_curve + lift if lift > 0. else a_e2e_curve
    output_a_target, plan_stop, e2e_binds = combine_stop_plan(experimental and not near, handoff, a_e2e,
                                                                 bool(output_should_stop_e2e), output_a_target_mpc, bool(output_should_stop_mpc))
    if near:   # not the lead plan's: that spreads the last metres over its 10 s, and the truck crawls (2026-12-28)
      output_a_target = self.stopnear.a
      plan_stop = v_ego < self.veh.long_tuning.v_ego_stopping
      self.v_desired_filter.x, self.a_desired = float(v_ego), output_a_target   # as with follow below
    # followgap2pnw: the Lightning only
    capped = v_cruise < v_cruise_set - SMALL_CAP
    follow = self._follow_step(sm, v_ego_raw, v_cruise, capped, long_active and experimental and mode_known and not (near or hold or force_slow_decel),
                               output_a_target_e2e, output_a_target)
    if follow is not None:
      output_a_target, e2e_binds = follow, False
      # the MPC starts from what the truck does, not from its own plan that nobody drives: for the collision warning, and no jump when it takes over
      self.v_desired_filter.x, self.a_desired = float(v_ego), follow
    self._sonar_step(sm, v_ego_raw, long_active)
    # autostart2pnw: every car with openpilot longitudinal
    floor = self._autostart_step(sm, v_ego_raw, long_active and experimental and mode_known, force_slow_decel, output_a_target_e2e,
                                 output_a_target_mpc, output_should_stop_mpc, near or hold)
    # the ramp begins when the car is let go: LongControl holds it until the stop is over (Ford's stop mode ends some ticks after our go)
    held = sm['controlsState'].longControlState in (LongCtrlState.off, LongCtrlState.stopping)
    if floor is not None:
      if self.veh.gentle_launch:   # the launch ceiling below makes the ramp
        floor = max(floor, start_accel)
      elif not held:   # autostartall3pnw: the same ramp for the floor alone. What the model or the MPC wants by itself stays as it is
        floor = min(max(floor, self.output_a_target + START_RAMP * self.dt), start_accel)
      output_a_target, plan_stop, e2e_binds = go_plan(floor, a_e2e, output_a_target_mpc, bool(output_should_stop_mpc))
    if hold:
      a_hold = self.near_car.accel(v_ego)
      e2e_binds = e2e_binds and output_a_target <= a_hold
      # under vEgoStopping only: LongControl's stopping state brakes with a slow ramp
      output_a_target, plan_stop = min(output_a_target, a_hold), plan_stop or v_ego < self.veh.long_tuning.v_ego_stopping
    # fullstop3pnw: last, so it sees the whole plan. A GO or a near stop is behind a car or at a green light: not ours
    a_before = output_a_target
    output_a_target, plan_stop = self._full_stop_step(sm, v_ego_raw, long_active and experimental and mode_known and floor is None and not (near or hold),
                                                      output_a_target, plan_stop, output_a_target_mpc)
    if self.sonar is not None:   # usshold3pnw: after everything that can start the car
      output_a_target, plan_stop = self.sonar.plan(output_a_target, plan_stop)
    e2e_binds = e2e_binds and output_a_target == a_before
    # stophold2pnw: ported from sunnypilot b12d75706a. After the stopgo combine, so a hand-off release is debounced too.
    self.output_should_stop = self.stop_hold.update(plan_stop)
    if e2e_binds:
      self.mpc.source = LongitudinalPlanSource.e2e

    for idx in range(2):
      accel_clip[idx] = np.clip(accel_clip[idx], self.prev_accel_clip[idx] - 0.05, self.prev_accel_clip[idx] + 0.05)
    launch = self.veh.gentle_launch_accel(v_ego)
    ramp = launch if held else max(launch, self.output_a_target + START_RAMP * self.dt)
    self.output_a_target = np.clip(output_a_target, accel_clip[0], accel_clip[1])
    # standstillsoft2pnw: the accel_clip[1] jerk-limiter (±0.05/cycle, loop above) lags during a ROLLING
    # near-stop -> launch — the truck crawls to ~1-2 mph and op-long launches before the ceiling has
    # ramped down from its cruising value, letting a firm ~1.3-1.7 m/s^2 launch slip through (the red-
    # light "jolt forward" the driver had to brake to stop; rlog seg 0000014e--...--80). The line-166
    # cap on accel_clip[1] only bites from a *dead* stop (where it converged to launch_accel). Re-apply
    # the gentle launch ceiling DIRECTLY on the output so it binds on the first cycle. Reduce-only (min);
    # the ceiling is always >= launch_accel (0.6) so braking is never touched; Tesla path returns +inf.
    # stopnear2pnw: up to start_accel, but above the old ceiling only by START_RAMP a tick, so that the start is quicker and not a step
    self.output_a_target = min(self.output_a_target, self.veh.gentle_launch_accel(v_ego, start_accel), ramp)
    if not math.isfinite(v_ego_raw):
      self.output_a_target = min(self.output_a_target, 0.0)
    self.prev_accel_clip = accel_clip

    # ssashadow2pnw: last, after every output is final. Log-only: nothing here is read back into this plan
    self.ssa.step(sm, long_active=long_active, a_mpc=output_a_target_mpc, a_out=self.output_a_target, a_max=accel_clip[1])
    self._stopgo_publish(sm, output_a_target_mpc, output_should_stop_mpc, output_should_stop_e2e)

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    # upstream: every service of plannerd's SubMaster. Ours (selfdriveStatePnw, mapdOut, carStatePnw, customReserved6 and 7) are in its ignore lists
    plan_send.valid = sm.all_checks()

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present or any(q.present for q in self._small_leads(sm))
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True
    longitudinalPlan.allowThrottle = bool(self.allow_throttle)

    pm.send('longitudinalPlan', plan_send)

    # vtsc: log the curve-speed-control decision so drives are analyzable (recorded in qlog/rlog)
    # SAFETY (Gemini-reviewed): defensive .get() — a missing key here would KeyError and crash
    # plannerd. msg may be partially populated at startup or when VTSC is OFF.
    vtsc_send = messaging.new_message('vtscState')
    vtsc_send.valid = plan_send.valid
    vs = vtsc_send.vtscState
    m = self.vtsc.msg
    vs.enabled = bool(m.get("enabled", False))
    vs.active = bool(m.get("active", False))
    vs.state = str(m.get("state", "idle"))
    vs.vCruise = float(m.get("vCruise", 0.0))
    vs.vTarget = float(m.get("vTarget", 0.0))
    vs.vEgo = float(m.get("vEgo", 0.0))
    vs.apexDist = float(m.get("apexDist", -1.0))
    vs.apexCurvature = float(m.get("apexCurvature", 0.0))
    vs.vCurveSafe = float(m.get("vCurveSafe", 0.0))
    vs.timeToApex = float(m.get("timeToApex", -1.0))
    try:
      for field in VISION_FIELDS:   # bigcurve3pnw
        setattr(vs, field, self.vtsc.vision[field])
    except Exception:   # only for the log: it may not end plannerd
      note_fail("vtsc", "the two models' curve speeds for vtscState")
    pm.send('vtscState', vtsc_send)
