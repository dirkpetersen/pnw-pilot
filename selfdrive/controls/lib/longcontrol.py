import math
import time

import numpy as np
from cereal import car
from openpilot.common.realtime import DT_CTRL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N
from openpilot.common.pid import PIDController
from openpilot.selfdrive.controls.lib.pnw_vehicle import PnwVehicle
from openpilot.selfdrive.modeld.constants import ModelConstants

CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]

# wheelnoise2pnw: aEgo comes from the wheels and is noisy, and P passes that noise to the brakes. See docs/pnw/WHEELNOISE2PNW.md
SMOOTH_P_TAU = 0.5          # s, low pass on the error of the P term
SMOOTH_P_A = (-0.5, -0.2)   # m/s^2, a_target: today's P at and below the first, the smoothed P at and above the second
SMOOTH_P_SWITCH_S = 1.0     # s, a change of the toggle moves the P term over this time

LongCtrlState = car.CarControl.Actuators.LongControlState


def long_control_state_trans(CP, active, long_control_state, v_ego,
                             should_stop, brake_pressed, cruise_standstill):
  stopping_condition = should_stop
  starting_condition = (not should_stop and
                        not cruise_standstill and
                        not brake_pressed)
  started_condition = v_ego > CP.vEgoStarting

  if not active:
    long_control_state = LongCtrlState.off

  else:
    if long_control_state == LongCtrlState.off:
      if not starting_condition:
        long_control_state = LongCtrlState.stopping
      else:
        if starting_condition and CP.startingState:
          long_control_state = LongCtrlState.starting
        else:
          long_control_state = LongCtrlState.pid

    elif long_control_state == LongCtrlState.stopping:
      if starting_condition and CP.startingState:
        long_control_state = LongCtrlState.starting
      elif starting_condition:
        long_control_state = LongCtrlState.pid

    elif long_control_state in [LongCtrlState.starting, LongCtrlState.pid]:
      if stopping_condition:
        long_control_state = LongCtrlState.stopping
      elif started_condition:
        long_control_state = LongCtrlState.pid
  return long_control_state

class LongControl:
  def __init__(self, CP):
    self.CP = CP
    self.long_control_state = LongCtrlState.off
    self.pid = PIDController((CP.longitudinalTuning.kpBP, CP.longitudinalTuning.kpV),
                             (CP.longitudinalTuning.kiBP, CP.longitudinalTuning.kiV),
                             rate=1 / DT_CTRL)
    self.last_output_accel = 0.0

    # wheelnoise2pnw. smooth_p_on is the toggle, controlsd sets it at about 1 Hz
    self.smooth_p = PnwVehicle(CP).smooth_long_p and any(CP.longitudinalTuning.kpV)
    self.smooth_p_on = True
    self.smooth_p_mix = 1.0       # the toggle, moved slowly: 0 = today's P, 1 = smoothed
    self.error_lp: float | None = None   # None = take the present error in the next pid frame
    self.p_raw = 0.0              # today's P, for the log. pid.p is the P in use
    self._bad_logged = False

  def reset(self):
    self.pid.reset()
    self.error_lp = None
    self.p_raw = 0.0

  def _smooth_p_delta(self, error, a_target, v_ego):
    """wheelnoise2pnw: what to add to today's P. Exactly 0 at a_target <= SMOOTH_P_A[0]. The filter runs in every pid frame."""
    if not math.isfinite(error):
      self.error_lp = None
      if not self._bad_logged:
        cloudlog.error(f"wheelnoise2pnw: a_target {a_target} or aEgo not finite, P is not smoothed until it is")
        self._bad_logged = True
      return 0.0
    self._bad_logged = False

    if self.error_lp is None:
      self.error_lp = error
    self.error_lp += (error - self.error_lp) * DT_CTRL / (SMOOTH_P_TAU + DT_CTRL)
    self.pid.speed = v_ego   # k_p is looked up at this speed
    return float(self.pid.k_p * (self.error_lp - error) * self.smooth_p_mix * np.interp(a_target, SMOOTH_P_A, (0., 1.)))

  def smooth_p_tele(self) -> dict:
    """wheelnoise2pnw: for SteerLimitStatus. None = not finite, which is no valid JSON. lpMono: the settings row must know how old this is."""
    raw, used = (round(float(p), 4) if math.isfinite(p) else None for p in (self.p_raw, self.pid.p))
    return {"lpOn": bool(self.smooth_p_on), "lpRaw": raw, "lpUsed": used, "lpMono": time.monotonic()}   # not rounded: never in the future

  def update(self, active, CS, a_target, should_stop, accel_limits):
    """Update longitudinal control. This updates the state machine and runs a PID loop"""
    self.smooth_p_mix += float(np.clip(self.smooth_p_on - self.smooth_p_mix, -DT_CTRL / SMOOTH_P_SWITCH_S, DT_CTRL / SMOOTH_P_SWITCH_S))
    self.pid.neg_limit = accel_limits[0]
    self.pid.pos_limit = accel_limits[1]

    self.long_control_state = long_control_state_trans(self.CP, active, self.long_control_state, CS.vEgo,
                                                       should_stop, CS.brakePressed,
                                                       CS.cruiseState.standstill)
    if self.long_control_state == LongCtrlState.off:
      self.reset()
      self.smooth_p_mix = float(self.smooth_p_on)   # nothing is controlled, so nothing can step
      output_accel = 0.

    elif self.long_control_state == LongCtrlState.stopping:
      output_accel = self.last_output_accel
      if output_accel > self.CP.stopAccel:
        output_accel = min(output_accel, 0.0)
        output_accel -= self.CP.stoppingDecelRate * DT_CTRL
      self.reset()

    elif self.long_control_state == LongCtrlState.starting:
      output_accel = self.CP.startAccel
      self.reset()

    else:  # LongCtrlState.pid
      error = a_target - CS.aEgo
      # the delta goes in with the feedforward, so the limits and the anti-windup see the real command
      delta = self._smooth_p_delta(error, a_target, CS.vEgo) if self.smooth_p else 0.0
      output_accel = self.pid.update(error, speed=CS.vEgo,
                                     feedforward=a_target + delta if delta else a_target)
      self.p_raw = self.pid.p
      self.pid.p, self.pid.f = self.p_raw + delta, a_target   # for the log only: update() computes both new

    self.last_output_accel = np.clip(output_accel, accel_limits[0], accel_limits[1])
    return self.last_output_accel
