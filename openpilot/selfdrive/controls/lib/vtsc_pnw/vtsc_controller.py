"""
VTSC Phase 2 — live controller for the longitudinal planner.

`VTSCController.cap(sm, v_cruise, v_ego)` returns a possibly-lowered cruise speed (m/s) so the planner
MPC slows for an upcoming curve. Rides the CES master selector (`CESMode`: 0=Off, 1=Light->GENTLE
tune, 2=Standard->DEFAULT tune; default Off) + openpilotLongitudinalControl; returns v_cruise
unchanged when disabled -> behavior-neutral. NEVER raises speed above v_cruise.

Apex state machine (driver feedback, drive #4):
  - the instant a curve is detected -> an immediate >=1 mph cut (CONFIDENCE_CUT) so the driver feels VTSC
    engage right away. ces-i90-2pnw: this now fires for EVERY real bend (apex curvature >= CUE_MIN_CURVATURE,
    ~5 deg / R~2300 m), not only curves that need real slowing -> a guaranteed small cue at the start of
    each curve; gentle bends get just the >=1 mph dip (held through, then released), sharper curves brake more;
  - BRAKE while the apex is clearly ahead (tta > HOLD_TTA_S): slow to reach curve-safe speed BEFORE the
    apex (firmer if needed — pre-apex braking is flexible);
  - HOLD when close/uncertain (APEX_TTA_S < tta <= HOLD_TTA_S): maintain, NEVER reduce further;
  - RELEASE at the apex (tta <= APEX_TTA_S, or the path straightens): accelerate back to cruise.
We never reduce speed at or after the apex.

Logging: publishes the decision as a `vtscState` cereal message every cycle (recorded in qlog/rlog so
drives are analyzable) AND a `VTSCStatus` JSON to /dev/shm/params for the live on-screen overlay.

Runs inside plannerd (20 Hz / DT_MDL). Uses a MEASURED loop dt for the rate-limiter (don't assume a
fixed rate — that was the CES 5x bug). Pure curve/curvature math lives in vtsc_pnw.py.
"""
import math
import json
import time

from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.vtsc_pnw import vtsc_constants as C
from openpilot.selfdrive.controls.lib.vtsc_pnw.vtsc_pnw import (
  polyline_curvature,
  model_curve_state, brake_cap_for_apex, apply_limits,
  big_path,                                                     # bigcurve3pnw
  most_binding_map_curve, notch_reference, twisty_section_cap, required_decel,   # sharpcurve2pnw
  apex_turn_direction,                                          # descentcurve2pnw
  ww_map_need)                                                  # wheelweight2pnw stage 2
from openpilot.selfdrive.controls.lib.ces_pnw import ces_pnw_constants as CES
from openpilot.selfdrive.controls.lib.ces_pnw.ces_pnw import icbm_passed_points   # vtscpass2pnw: the ONE passed-point geometry
from openpilot.selfdrive.controls.lib.ces_pnw.curve_brain import (   # curvebrain2b2pnw; dbfirst2pnw: parse_coverage
  parse_entry as parse_curve_brain_entry, parse_coverage, parse_ww)
from openpilot.selfdrive.controls.lib.pnw_vehicle import PnwVehicle, curve_file_sig, load_vtsc_big_path, note_fail   # curveslow-lightning
from openpilot.selfdrive.controls.lib.ww_price_pnw import offset_speed, raven_clamp_vm   # wheelweight2pnw stage 2

# twistyr2pnw (Rule 2): a failing twisty-descent cap is logged -- the first failure at once, then at most one line per
# this many seconds (cap() runs at 20 Hz), each counting the failures since the previous line.
# foldlog2pnw: the map-curve fold (_fold_map_curve) logs on the same interval, with its own first-failure/count state.
# rule2fixes2pnw: so does the apex turn-direction read (apex_turn_direction), again with its own state.
TWISTY_ERR_LOG_S = 60.0
# bigcurve3pnw: VTSCController.vision, the fields of vtscState that are named like this
VISION_OFF = {"visionActs": False, "visionSource": "", "visionWhy": "", "capSmall": math.nan, "capBig": math.nan, "bigAge": math.nan}
VISION_FIELDS = tuple(VISION_OFF)


def _fin(x, nd: int, default: float = 0.0) -> float:
  """Round, substituting `default` for NaN/Inf. See the note at the call sites in overlay_payload()."""
  try:
    v = float(x)
  except (TypeError, ValueError):
    return default
  return round(v, nd) if math.isfinite(v) else default


class VTSCController:
  def __init__(self, CP, params=None):
    import platform
    from openpilot.common.params import Params
    self.CP = CP
    self.params = params or Params()
    try:   # in-memory store for the UI overlay (same channel CES uses)
      self.mem_params = Params("/dev/shm/params") if platform.system() != "Darwin" else self.params
    except Exception:
      note_fail("vtsc", "the mem-param store (no map curves, no curve brain, no overlay)")
      self.mem_params = None
    self._long_ok = bool(getattr(CP, 'openpilotLongitudinalControl', False))
    # curveslow-lightning: per-car curve-speed penalty (Lightning enters curves slower; Tesla -> 0.0)
    self.veh = PnwVehicle(CP)
    # light-ces-gentle: the tune is now USER-SELECTED via CESMode (1=Light -> GENTLE_PROFILE, soft
    # decel + slow recovery so a series of curves doesn't sawtooth; 2=Standard -> DEFAULT_PROFILE),
    # NOT gated on carFingerprint. _read_enabled() re-selects the tune when the mode changes.
    self._mode = CES.CES_MODE_OFF
    self.tune = dict(C.DEFAULT_PROFILE)
    self._enabled = False
    self._enable_err_t = None  # silentexc2pnw: monotonic time of the last logged _read_enabled failure (None = never)
    self._enable_err_n = 0     # silentexc2pnw: _read_enabled failures since that log line
    self._rain_err_t = None    # silentexc3pnw: monotonic time of the last logged RainMode read/push failure (None = never)
    self._rain_err_n = 0       # silentexc3pnw: RainMode read/push failures since that log line
    # ces-i90-2pnw (MTSC): optional pfeiferj map curve fold, gated by VtscMapCurves (default OFF)
    self._map_curves = False
    # curvefloor2pnw telemetry — initialised here (not just in cap()) so the fold is inspectable and
    # safe to call standalone; _finish() reads them on every tick including the disabled early-return.
    self._tele_map_raw = self._tele_map_eff = self._tele_map_d = 0.0
    self._tele_map_floored = False
    self._tele_map_ref = 0.0     # vtscnotch2pnw telemetry: the notch reference of this tick's fold (0.0 = no fold)
    self._tele_dbf = ("", "", None)   # dbfirst2pnw: (mapSrc, mapCov, mapCap15) of this tick's fold; per tick, like the rest
    self._tele_vis_k = self._tele_vis_d = self._tele_vis_v = 0.0
    self._tele_curve_win = "none"
    self._tele_rsn_map = self._tele_rsn_vis = -1.0
    # vtscfloor2pnw release-later state / telemetry (vtscRelDefer)
    self._rel_hist: list = []       # (monotonic t, v_curve, camera speed or inf) over the last REL_DEFER_WINDOW_S
    self._rel_prev_win = "none"
    self._rel_win_t = -1e9          # monotonic time the binding source last switched
    self._rel_defer_t0 = None       # start of this curve's deferral (bounded by REL_DEFER_MAX_S)
    self._rel_defer_capped = False
    self._rel_latched = False
    self._tele_rel_defer = ""
    # mapcurv2pnw: curvature MEASURED from the map polyline. TELEMETRY ONLY -- feeds nothing.
    self._tele_mapk = self._tele_mapk_d = 0.0
    self._tele_mapk_v = 0.0
    self._tele_mapk_n = 0           # triplets passing the spacing gate: 0 = UNMEASURABLE, not straight
    self._tele_mapk_ahead = True    # measured point in front of us (mapd also publishes nodes behind)
    self._map_targets: list = []
    self._cur_bearing = None
    # vtscpass2pnw: the passed-point mask's last verdict (change-only log) + its own failure state
    self._passed_state = None
    self._passed_err_t = None
    self._passed_err_n = 0
    # vtscpass2pnw: carControl.longActive read failures (own rate-limited log state)
    self._la_err_t = None
    self._la_err_n = 0
    self._tele_hold_env = ""   # vtschold2pnw: "" / env / speed -- how the apex hold lowered its frozen cap this tick (see cap())
    self._hold_env_logged = False  # vtschold2pnw: the change-only log line of this hold episode was written
    self._hold_away = 0        # vtscpass2pnw: consecutive cycles the apex has been clearly moving away while in hold
    self._speed_limit = 0.0    # m/s posted limit (mapd bridge); the VTSC cap is FLOORED here on a highway
    self._is_freeway = False   # RoadContext == 'freeway' — only floor-at-limit on highways (driver rule 2026-07-01)
    self._floor_err_t = None   # silentexc3pnw: monotonic time of the last logged MapSpeedLimit/RoadContext read failure
    self._floor_err_n = 0      # silentexc3pnw: failed floor-input reads since that log line
    self._cur_lat = self._cur_lon = None
    self._map_read_err_t = None  # silentexc2pnw: monotonic time of the last logged MapTargetVelocities read failure
    self._map_read_err_n = 0     # silentexc2pnw: failed MapTargetVelocities reads since that log line
    self._gps_err_t = None       # silentexc2pnw: ...the same for a LastGPSPositionPnw read that FAILED (a missing fix is not one)
    self._gps_err_n = 0
    # vtscgpsage2pnw: TELEMETRY ONLY -- nothing on the control path reads these three.
    self._gps_fix_ts = None      # LastGPSPositionPnw "fix_ts" of the position held (monotonic s); None = no position / no fix_ts
    self._fix_ts_err_t = None    # monotonic time of the last logged unusable fix_ts (None = never)
    self._fix_ts_err_n = 0       # unusable fix_ts reads since that log line
    self._tele_gps_age = None    # gpsAge for this tick (s); None = the map fold uses no position with a fix time
    self._state = "idle"      # idle | brake | hold | release
    self._applied = None      # current applied cap (m/s); None = none
    self._notch_nan_logged = False
    self._notch_held = None   # vtscnotch2pnw: the map-notch reference held through a curve episode (see _notch_ref)
    # sharpcurve2pnw: per-cycle effective decels. Normal commanded decel is capped to EV regen authority
    # (REGEN_A_DECEL ~0.2 g) -> the slowdown is coast/regen, no friction braking. A SHARP curve that regen
    # alone can't make before its entrance raises the rate-limit ceiling to SHARP_A_DECEL_MAX (last resort).
    self._a_decel = C.A_DECEL       # envelope decel (plan shape)
    self._a_decel_max = C.REGEN_A_DECEL  # rate-limit ceiling (regen-only by default)
    self._below = 0           # consecutive cycles a far curve is present (debounce into brake)
    self._clear = 0           # consecutive cycles no curve (debounce release -> idle)
    self._last_t = None       # monotonic stamp of last cap() call (real dt)
    self._last_read = -1e9    # monotonic stamp of last param read
    self._tele_last = 0.0     # monotonic stamp of last overlay publish
    self._overlay_err_t = None  # silentexc2pnw: monotonic time of the last logged VTSCStatus publish failure (None = never)
    self._overlay_err_n = 0     # silentexc2pnw: failed VTSCStatus publishes since that log line
    # vtsctele2pnw: penalty components actually applied this cycle, for the VTSCStatus overlay feed
    # (-> ces_events tick). Display/logging only — never read back into control.
    self._tele_pen = 0.0      # Lightning curve penalty applied (m/s; 0.0 = none / non-Lightning)
    self._tele_pitch = None   # road pitch used (rad, carControl.orientationNED[1]; None = no reading)
    self._tele_dir = ""       # apex turn direction: "L" / "R" / "" (no real bend)
    self._engaged = False     # for engage/clear logging
    self._twisty_err_t = None  # twistyr2pnw: monotonic time of the last logged twisty-cap failure (None = never)
    self._twisty_err_n = 0     # twistyr2pnw: twisty-cap failures since that log line
    self._fold_err_t = None    # foldlog2pnw: monotonic time of the last logged map-curve fold failure (None = never)
    self._fold_err_n = 0       # foldlog2pnw: map-curve fold failures since that log line
    self._tele_map_err = ""    # foldlog2pnw: exception type name when THIS tick's map-curve fold failed; "" = it did not
    self._dir_err_t = None     # rule2fixes2pnw: monotonic time of the last logged turn-direction failure (None = never)
    self._dir_err_n = 0        # rule2fixes2pnw: turn-direction failures since that log line
    # curvebrain2b2pnw: the shared curve brain's need (CurveBrain mem-param), consumed lower-only on the Raven. State is
    # inert on every car without PnwVehicle.curve_brain_vtsc (the Lightning): nothing below is read or published there.
    self._cb_read_t = -1e9     # monotonic time of the last CurveBrain read
    self._cb_entry = None      # the last parsed entry (dict) or None
    self._cb_problem = "absent"  # why there is no usable entry: absent / bad / stale / noNeed / None (a usable entry)
    self._cb_age = None        # age (s) of the entry at its last read
    self._cb_stale_n = 0       # entries ignored as stale since start
    self._cb_bad_n = 0         # entries ignored as malformed since start
    self._cb_err_t = None      # monotonic time of the last logged CurveBrain read/apply failure
    self._cb_err_n = 0
    self._cb_applied = None    # the brain term's own rate-limited cap (m/s); None = not acting
    self._cb_ign_t = None      # monotonic time of the last logged "entry ignored" line
    self._cb_ign_n = 0         # entries ignored (stale / bad) since that line
    self._cb_raise_logged = False
    self._cb_cov = None        # dbfirst2pnw: the last parsed coverage map {(lat, lon): 1|0} (None = no usable coverage) ...
    self._cb_cov_why = "absent"  # ... and why there is none: absent / stale / mode / bad / "ok"
    self._dbf_state = None     # dbfirst2pnw: (avail, why, limit known) last logged, so the verdict logs on CHANGE only
    self._tele_cb = self._cb_tele_blank()
    # noaccelcurve2pnw (Raven): no acceleration toward the set speed while a close curve is uncomfortable at it. See _no_accel_curve.
    self._nc_hold = None       # the car's speed when the current hold started (m/s); None = not holding
    self._nc_cap = None        # the term's own cap: the held cap, then easing up at A_RELAX after the hold; None = not acting
    self._nc_why = None        # the last state logged (change-only): off / noInput / clear / hold / err
    self._tele_nc = (None, None)   # (ncOn, ncHold) for this tick; (None, None) on a car without the capability
    # wheelweight2pnw stage 2 (Raven): mapd curves toward the side the learned angle offset points to are priced so the angle they need
    # fits under the car-side clamp after the offset (ww_price_pnw). selfdrived's off_side and the offset ride in the CurveBrain entry.
    self._ww_vm = None
    if self.veh.wheel_weight_detect:
      try:
        self._ww_vm = raven_clamp_vm()
      except Exception:
        cloudlog.exception("VTSC: wheel-weight vehicle model FAILED to build -- mapd curves are NOT offset-priced this drive")
    self._cb_ww, self._cb_ww_why = None, "absent"
    self._ww_applied = None    # the term's own rate-limited cap (m/s); None = not acting
    self._ww_state = None      # (why, side) last logged, change-only
    self._tele_ww = (None, None, None)   # (wwMapPrice, wwMapDir, wwMapUse) for this tick
    # bigcurve3pnw: the big driving model's path in place of modelV2's, which is always the small model's. See _vision
    self._big_mode = load_vtsc_big_path()
    self._big_sig = curve_file_sig()
    self._big_held = None      # the last curve of the big model: (curvature, distance now, speed, direction); None = it saw none, or it is over
    self._big_curve = None     # the same of this tick, for the log
    self._big_logged, self._big_log_t = None, -1e9
    self.vision = dict(VISION_OFF)
    # last decision, for the logged vtscState message (read by the planner)
    self.msg = dict(enabled=False, active=False, state="idle", vCruise=0.0, vTarget=0.0,
                    vEgo=0.0, apexDist=-1.0, apexCurvature=0.0, vCurveSafe=0.0, timeToApex=-1.0)

  def enabled(self) -> bool:
    return self._enabled

  def _read_enabled(self, now: float) -> None:
    if now - self._last_read >= 1.0:                       # ~1 Hz
      self._last_read = now
      if (sig := curve_file_sig()) != self._big_sig:   # bigcurve3pnw: the switch works without a restart
        was, self._big_sig, self._big_mode = self._big_mode, sig, load_vtsc_big_path()
        cloudlog.warning(f"VTSC: curve.json has changed, vtsc_big_path {was} -> {self._big_mode}")
      try:
        # VTSC rides the CES master selector (CESMode): non-Off -> VTSC on. The mode also picks the
        # tune: Light -> GENTLE_PROFILE (anti-sawtooth), Standard -> DEFAULT_PROFILE. On ANY car.
        # silentexc3pnw: logs its own read failures. cesmodehold2pnw: holds the last good mode through a failed read for
        # CES.CES_MODE_HOLD_S (plannerd's own state), then falls back.
        self._mode = CES.read_ces_mode(self.params, who="VTSC")
        # rain2pnw: push the live wet-weather tier into the capability view (applies on EVERY car).
        # Isolated try — a RainMode read hiccup must NEVER fall through to the outer except that
        # disables VTSC (curve control is not rain's dependant); worst case rain stays at its last tier.
        try:
          self.veh.set_rain_tier(self.params.get("RainMode", return_default=True))
        except Exception as e:
          # silentexc3pnw (Rule 2): was `except Exception: pass`. Fallback unchanged: the capability view keeps its last
          # rain tier (0 = None until a push succeeds), so a failure right after the driver changes RainMode silently keeps
          # the old wet-weather margin in VTSC's curve targets and freeway floor. An unset RainMode reads its "0"
          # default, and set_rain_tier() maps None / garbage to 0 itself, so neither reaches here; UnknownKeyName on a
          # params_keys.h / params_pyx.so mismatch or a code defect does. Logged in the twistyr2pnw style, own state.
          self._rain_err_n += 1
          if self._rain_err_t is None or now - self._rain_err_t >= TWISTY_ERR_LOG_S:
            cloudlog.exception(f"VTSC: RainMode unreadable ({type(e).__name__}) -- the rain tier stays at its last value " +
                               f"while this lasts ({self._rain_err_n} failure(s) since the last log)")
            self._rain_err_t = now
            self._rain_err_n = 0
        # curvebrain2b2pnw: hot-reload curve.json's tesla section (the owner's kill switch: "shadow"/"off" -> here within
        # ~1 s). Never raises; a no-op on the Lightning. Its own try so a failure can never take VTSC's enable read down.
        try:
          self.veh.refresh_curve_brain_cfg(now)
        except Exception as e:
          self._note_cb_err(now, e, "curve.json hot-reload")
        self._enabled = self._long_ok and CES.ces_enabled(self._mode)
        self.tune = dict(C.GENTLE_PROFILE) if CES.ces_is_gentle(self._mode) else dict(C.DEFAULT_PROFILE)
        # ces-i90-2pnw (MTSC): fold map curves only when VTSC is enabled AND opted-in via the param
        self._map_curves = self._enabled and bool(self.params.get_bool("VtscMapCurves"))
        if self._map_curves:
          self._read_map()
        else:
          self._map_targets = []
        # speed-limit floor inputs (driver rule 2026-07-01): posted limit + road context from the mapd bridge
        # mem params (same source as the map curves). Applied in cap(); 0 / non-freeway -> no floor.
        try:
          sl = self.mem_params.get("MapSpeedLimit", return_default=True) if self.mem_params else None
          self._speed_limit = float(sl) if sl is not None else 0.0
          ctx = self.mem_params.get("RoadContext", return_default=True) if self.mem_params else None
          ctx = ctx.decode() if isinstance(ctx, bytes) else (ctx or "")
          self._is_freeway = (ctx == "freeway")
        except Exception as e:
          # silentexc3pnw (Rule 2): was a silent `except Exception:`. Fallback unchanged: no limit and not a freeway, so
          # NO freeway floor at the posted limit -- VTSC may then brake a freeway curve below the limit (the I-90
          # over-brake class), on both op-long cars. The read runs whether or not VTSC is enabled, so it also logs where
          # VTSC is off (stock ACC, CESMode Off) -- the read failure is real either way. An unset key is not a failure
          # (MapSpeedLimit None -> 0.0, RoadContext None -> "", no exception). What raises: UnknownKeyName on a
          # params_keys.h / params_pyx.so mismatch, float() of a non-numeric limit, or RoadContext bytes that are not
          # UTF-8. Logged in the twistyr2pnw style with its own state; this try already sits inside _read_enabled's own
          # except.
          self._speed_limit, self._is_freeway = 0.0, False
          self._floor_err_n += 1
          if self._floor_err_t is None or now - self._floor_err_t >= TWISTY_ERR_LOG_S:
            cloudlog.exception(f"VTSC: MapSpeedLimit/RoadContext unreadable ({type(e).__name__}) -- NO freeway floor at " +
                               "the posted limit while this lasts: an enabled VTSC may brake freeway curves below the " +
                               f"limit ({self._floor_err_n} failure(s) since the last log)")
            self._floor_err_t = now
            self._floor_err_n = 0
      except Exception as e:
        # silentexc2pnw (Rule 2): this was a bare `except Exception:`, so a read error switched VTSC off with no trace --
        # no VTSC curve slowdown (vision or map) on an op-long car, which looks exactly like CESMode=Off. The
        # fallback is unchanged (VTSC off, no map curves until a read succeeds, ~1 s later); it is now logged in the
        # twistyr2pnw style: first failure at once, then at most one line per TWISTY_ERR_LOG_S with the count since the
        # previous line. What reaches here in practice is an UnknownKeyName from get_bool("VtscMapCurves") on a
        # params_keys.h / params_pyx.so mismatch, or a code defect (the other reads have their own excepts). Caught
        # broadly: plannerd is restart_if_crash=False, so an escaping exception disengages both cars with no re-engage.
        self._enabled = False
        self._map_curves = False
        self._enable_err_n += 1
        if self._enable_err_t is None or now - self._enable_err_t >= TWISTY_ERR_LOG_S:
          cloudlog.exception(f"VTSC: enable/mode read FAILED ({type(e).__name__}) -- VTSC is OFF, NO curve slowdowns " +
                             f"while this lasts ({self._enable_err_n} failure(s) since the last log)")
          self._enable_err_t = now
          self._enable_err_n = 0

  def _reset(self):
    self._state = "idle"
    self._applied = None
    self._cb_applied = None     # the brain term's own state must not outlive a CES-off / model-loss gap
    self._nc_hold = self._nc_cap = None   # noaccelcurve2pnw: the same for the no-acceleration hold and its release ramp
    self._ww_applied = None   # wheelweight2pnw stage 2: the same for the wheel-weight term's rate-limited cap
    self._big_held = None     # bigcurve3pnw: the same for a curve that the big model saw
    self._below = 0
    self._clear = 0

  def _read_map(self):
    """ces-i90-2pnw (MTSC): refresh the pfeiferj map curve inputs (MapTargetVelocities + GPS) from the
    /dev/shm mem params — the SAME source CES reads. Any failure -> no map curve (vision still works)."""
    if self.mem_params is None:
      self._map_targets = []
      return
    # silentexc2pnw (Rule 2): both reads below ended in a silent `except Exception:`, so a failure switched map-curve
    # anticipation off with no trace. Fallbacks unchanged (no map points / no position -> no map curve, vision still
    # works; retried by the ~1 Hz read); each failure is now logged in the twistyr2pnw style with its own state: first
    # failure at once, then at most one line per TWISTY_ERR_LOG_S with the count since the previous line. Caught
    # broadly: plannerd is restart_if_crash=False. A malformed JSON MapTargetVelocities does not raise here (Params
    # returns None for it and warns itself); an UnknownKeyName from a params_keys.h / params_pyx.so mismatch does.
    try:
      self._map_targets = self.mem_params.get("MapTargetVelocities", return_default=True) or []
    except Exception as e:
      self._map_targets = []
      self._map_read_err_n += 1
      now = time.monotonic()
      if self._map_read_err_t is None or now - self._map_read_err_t >= TWISTY_ERR_LOG_S:
        cloudlog.exception(f"VTSC: MapTargetVelocities read FAILED ({type(e).__name__}) -- NO map curves, only the " +
                           f"vision curve cap can slow for curves ({self._map_read_err_n} failure(s) since the last log)")
        self._map_read_err_t = now
        self._map_read_err_n = 0
    self._gps_fix_ts = None      # vtscgpsage2pnw: set below only with THIS read's position, so it never outlives it
    try:
      pos = self.mem_params.get("LastGPSPositionPnw", return_default=True)
      if pos is None:
        # No fix yet: NORMAL, not a failure -- mapd_configd writes LastGPSPositionPnw only with a fix. Same no-position
        # result as before (it used to arrive via a TypeError on None["latitude"]), and deliberately not logged.
        self._cur_lat = self._cur_lon = None
        self._cur_bearing = None
      else:
        if isinstance(pos, (bytes, str)):
          pos = json.loads(pos)
        self._cur_lat = float(pos["latitude"])
        self._cur_lon = float(pos["longitude"])
        brg = pos.get("bearing")
        self._cur_bearing = float(brg) if brg is not None else None
        # vtscgpsage2pnw (TELEMETRY ONLY): the fix time behind gpsAge -- the same `fix_ts` ces_pnw reads for
        # icbmGpsAge (mapd_configd: monotonic time the fix was valid). Absent = no fix time (as in ces_pnw), not
        # logged. Its own try: a bad fix_ts must cost only the telemetry, never the position the fold uses (ces_pnw's
        # single try would drop the position -- a behaviour change here). Caught broadly: plannerd is
        # restart_if_crash=False. What raises: float() of a non-number, an integer too large for a float, NaN/Inf.
        fts = pos.get("fix_ts")
        if fts is not None:
          try:
            fts = float(fts)
            if not math.isfinite(fts):
              raise ValueError(f"non-finite fix_ts {fts}")
            self._gps_fix_ts = fts
          except Exception as e:
            self._fix_ts_err_n += 1
            now = time.monotonic()
            if self._fix_ts_err_t is None or now - self._fix_ts_err_t >= TWISTY_ERR_LOG_S:
              cloudlog.exception(f"VTSC: LastGPSPositionPnw fix_ts unusable ({type(e).__name__}) -- gpsAge telemetry reads " +
                                 "null while this lasts; the position is still used for map curves " +
                                 f"({self._fix_ts_err_n} failure(s) since the last log)")
              self._fix_ts_err_t = now
              self._fix_ts_err_n = 0
    except Exception as e:
      self._cur_lat = self._cur_lon = None
      self._cur_bearing = None
      self._gps_err_n += 1
      now = time.monotonic()
      if self._gps_err_t is None or now - self._gps_err_t >= TWISTY_ERR_LOG_S:
        cloudlog.exception(f"VTSC: LastGPSPositionPnw unreadable ({type(e).__name__}) -- no position, NO map curves " +
                           f"while this lasts ({self._gps_err_n} failure(s) since the last log)")
        self._gps_err_t = now
        self._gps_err_n = 0

  def _rel_note(self, now, v_curve) -> None:
    """vtscfloor2pnw release-later: keep the winning-source and target history every cycle (a fall is only visible over time)."""
    win = self._tele_curve_win
    if win != self._rel_prev_win:
      if self._rel_prev_win != "none" and win != "none":
        self._rel_win_t = now
      self._rel_prev_win = win
    vc = float(v_curve) if math.isfinite(v_curve) else float('inf')
    self._rel_hist = [h for h in self._rel_hist if now - h[0] <= C.REL_DEFER_WINDOW_S]
    vis = float(self._tele_vis_v) if math.isfinite(self._tele_vis_v) else 0.0
    self._rel_hist.append((now, vc, vis if vis > 0.0 else float('inf')))

  def _release_freeze(self, now, has_curve, v_curve, v_ego) -> str:
    """vtscfloor2pnw release-later: called ONLY while the state machine is in `release`. Returns why the cap must stay FROZEN this
    cycle instead of climbing back to cruise ("" = climb as today). The state machine itself is untouched -- every transition, in
    particular the re-arm to BRAKE for a new curve, runs exactly as today -- so the cap can never be higher than today's: a frozen
    cap is <= the climbing one, and apply_limits() is monotone in the applied cap. Raven only (PnwVehicle.vtsc_release_later).
      starts:   the target that binds (< 1.3 x vEgo; a near-straight camera target is noise) fell > REL_DEFER_FALL_EPS within
                REL_DEFER_WINDOW_S ("falling"), or the binding source just switched ("switch": the apex distance collapses).
                A curve EXIT (flat / rising target) never starts it.
      continues while falling / switched / vEgo > 1.10 x the fresh camera speed ("fast"), so the label is never blank while held.
      bounded:  REL_DEFER_MAX_S per curve (the whole freeze), then it climbs as today; logged."""
    vc = float(v_curve) if math.isfinite(v_curve) else float('inf')
    if not (self.veh.vtsc_release_later and has_curve and math.isfinite(vc) and vc < 1.3 * v_ego):
      self._rel_latched = False
      return ""
    vis = self._tele_vis_v
    vis_ok = math.isfinite(vis) and vis > 0.0
    fresh = min(vc, vis) if vis_ok else vc
    # the CAMERA's own target is what must be tightening (Olympia 20:32:50: the map floor sat at 75 while the camera rose 81 -> 120)
    vmax = max(h[2] for h in self._rel_hist if math.isfinite(h[2])) if vis_ok else float('inf')
    vmin = min(h[2] for h in self._rel_hist)
    falling = vis_ok and math.isfinite(vmax) and vis < vmax - C.REL_DEFER_FALL_EPS
    rising = vis_ok and vis > vmin + C.REL_DEFER_FALL_EPS
    switched = now - self._rel_win_t < C.REL_DEFER_WINDOW_S and vis_ok and not rising and vis < 1.1 * v_ego
    fast = v_ego > fresh * (1.0 + C.RELEASE_SPEED_MARGIN)
    why = "falling" if falling else ("switch" if switched else ("fast" if (self._rel_latched and fast and not rising) else ""))
    if not why:
      self._rel_latched = False
      return ""
    if self._rel_defer_t0 is None:
      self._rel_defer_t0 = now
      cloudlog.info("VTSC release DEFERRED (%s): target %.1f m/s, vEgo %.1f", why, vc, v_ego)
    if now - self._rel_defer_t0 > C.REL_DEFER_MAX_S:
      if not self._rel_defer_capped:
        self._rel_defer_capped = True
        cloudlog.warning("VTSC release deferral hit its %.1f s bound (%s) -- climbing as before", C.REL_DEFER_MAX_S, why)
      self._rel_latched = False
      return ""
    self._rel_latched = True
    return why

  def _cruise_enabled(self, sm, now) -> bool:
    """vtscpass2pnw: is openpilot's cruise ON (carControl.enabled)? Deliberately NOT longActive: that is also False while the driver's
    accelerator overrides openpilot, and a gas-override lift-off close to an apex must keep the cap that was ready (Fable F1). An
    unreadable value is treated as ENABLED, i.e. today's behaviour (nothing is cleared), and logged loudly (rate limited): the
    stale-latch guard below is then OFF and the log says so."""
    try:
      return bool(sm['carControl'].enabled)
    except Exception as e:
      self._la_err_n += 1
      if self._la_err_t is None or now - self._la_err_t >= TWISTY_ERR_LOG_S:
        cloudlog.exception(f"VTSC: carControl.enabled unreadable ({type(e).__name__}) -- assuming cruise IS on, so a cap " +
                           f"latched while the driver drove is NOT cleared on re-engage ({self._la_err_n} failure(s) since the last log)")
        self._la_err_t = now
        self._la_err_n = 0
      return True

  def _drop_latched(self) -> None:
    """vtscpass2pnw: cruise is off (the driver drives), so nothing VTSC latched may survive
    to apply on the next engage. cap() runs every planner cycle whether or not openpilot is engaged, and a `hold` reached while the
    owner drove a curve by hand froze `_applied` at 35 mph and applied it the moment the stalk re-engaged him at 54 mph (2026-09-29
    22:49:48, 54 -> 40 mph). Called every cruise-off cycle, so the first engaged cycle always starts from idle, no cap and no freeze --
    which IS the engage-edge reset. The state machine's latches are cleared (the release-later freeze with them, see below) and so is the
    curve brain's slew state (else it eases up at A_RELAX during the manual curve and a stalk re-engage applies it); the release history
    is only observation. Logged only when a state / freeze is actually dropped (change-only by nature: once cleared there is nothing more
    to drop -- `_applied` is deliberately not a trigger: the twisty descent trim moves it every cycle and would log at 20 Hz)."""
    stale = self._state != "idle" or self._rel_latched or self._rel_defer_t0 is not None
    if stale:
      cloudlog.info("VTSC: cruise off -- dropped state=%s applied=%s (it must not apply after re-engage)",
                    self._state, "none" if self._applied is None else f"{self._applied:.1f} m/s")
    self._state = "idle"
    self._applied = None
    self._below = 0
    self._clear = 0
    self._hold_away = 0
    self._cb_applied = None
    self._nc_hold = self._nc_cap = None   # noaccelcurve2pnw: a hold (or its release ramp) from before the driver drove must not apply after re-engage
    self._ww_applied = None   # wheelweight2pnw stage 2: the same for the wheel-weight term's rate-limited cap
    self._big_held = None     # bigcurve3pnw: the same for a curve that the big model saw
    # the release-later freeze (_rel_defer_t0 / _rel_defer_capped / _rel_latched) needs no line here: cap() clears it on every cycle whose
    # state is not `release`, and the state is idle from here (test_the_release_freeze_state_is_cleared_too pins the outcome)

  def _ahead_points(self, v_ego):
    """vtscpass2pnw: the map path points the car has NOT already driven past -- what the map fold may bind on. mapd publishes its current
    way from the way's first node, so a curve just driven stays in MapTargetVelocities, and the fold's distance is an unsigned haversine:
    on the I-5 loop ramp (2026-09-29 22:44:49) a node 165-171 deg BEHIND the car cut the cap 84 -> 42 mph. The passed test is
    ces_pnw.icbm_passed_points, the geometry ICBM's behind-gate has run on since behindgate2pnw (two independent readings must agree: behind
    the heading AND before the car along mapd's own path, 5 m tolerance) -- one geometry, not two -- on the position the fold itself uses.
    When it cannot tell (under 5 m/s, no heading, path not on our road, ...) or fails, every point is returned = today's behaviour; that
    is logged when the verdict CHANGES, with the reason (Rule 2), an exception loudly (rate limited). Never raises into cap()."""
    try:
      mask, why = icbm_passed_points(self._map_targets, self._cur_lat, self._cur_lon, self._cur_bearing, v_ego)
    except Exception as e:
      mask, why = None, "error"
      self._passed_err_n += 1
      now = time.monotonic()
      if self._passed_err_t is None or now - self._passed_err_t >= TWISTY_ERR_LOG_S:
        cloudlog.exception(f"VTSC: passed-point mask FAILED ({type(e).__name__}) -- map points behind the car are NOT " +
                           f"excluded while this lasts ({self._passed_err_n} failure(s) since the last log)")
        self._passed_err_t = now
        self._passed_err_n = 0
    state = ("unknown", why) if mask is None else ("passed" if any(mask) else "clear", "ok")
    if state != self._passed_state:
      cloudlog.info("VTSC map path passed-point mask: %s (%s)%s", state[0], state[1],
                    "" if mask is None else f" {sum(mask)}/{len(mask)} points already passed")
      self._passed_state = state
    if mask is None:
      return self._map_targets
    return [p for p, gone in zip(self._map_targets, mask, strict=True) if not gone]

  def _notch_ref(self, v_set, v_ego):
    """vtscnotch2pnw: the speed the map-curve minimum-slowdown notch is measured from (see vtsc_pnw.notch_reference). While the state machine
    is idle it follows min(set, vEgo) live. Once a curve episode is under way (brake / hold / release) it can only RISE (to at most the
    set speed): measured live all the way, the notch would chase the car down as VTSC slows it (vEgo falls -> notch falls -> the cap falls ->
    vEgo falls...), and replayed on the 2026-09-30 bends a bend taken at set == vEgo went 81 -> 67 mph. Reset to live whenever the machine
    is idle again, so every episode starts from what the car is doing then. vEgo >= set -> the set speed, as before. Raven only."""
    if not math.isfinite(v_ego) and not self._notch_nan_logged:
      self._notch_nan_logged = True
      cloudlog.error(f"VTSC: non-finite vEgo ({v_ego}) in the map notch -- using the set speed (today's notch) for it")
    live = notch_reference(v_set, v_ego, self.veh.vtsc_notch_from_vego)
    if self._state == "idle" or self._notch_held is None:
      self._notch_held = live
    else:
      self._notch_held = min(v_set, max(self._notch_held, live))
    return self._notch_held

  def _db_first_inputs(self):
    """dbfirst2pnw (Raven, curve.json tesla.vtsc_db_first, default ON): (db_cov, uncov_cap) for most_binding_map_curve, or
    (None, None) = TODAY's fold, byte-identical. db_cov is the curve brain's coverage of mapd's path ({(lat, lon): 1 covered | 0 not});
    it exists only while the brain ACTS (mode lower/raise in both processes) and its entry is fresh. uncov_cap = UNCOVERED_CURVE_LIMIT_RATIO x
    the posted limit (m/s), None while no limit is known (the flat notch then stays on uncovered
    points). Every way of NOT having coverage keeps the notch and is logged when it CHANGES (Rule 2); an exception loudly.
    The posted limit is the one at the CAR (MapSpeedLimit), not at the curve. Never raises."""
    if not self.veh.vtsc_db_first:
      return None, None
    try:
      now = time.monotonic()
      if self.veh.curve_brain in ("lower", "raise"):
        self._read_brain(now)
        cov, why = self._cb_cov, self._cb_cov_why
      else:
        cov, why = None, "mode:" + str(self.veh.curve_brain)
      limit = float(self._speed_limit)
      cap = limit * C.UNCOVERED_CURVE_LIMIT_RATIO if (math.isfinite(limit) and limit > 0.0) else None
      n_unrel = 0 if cov is None else sum(1 for c in cov.values() if c == 2)
      state = (cov is not None, why, cap is not None, n_unrel > 0)
      if state != self._dbf_state:
        if cov is None:
          # "absent" / "mode:..." are the brain's own gates (no row-bearing road, shadow mode, nothing published yet): normal, said once at info.
          # "stale" / "bad" mean a published entry could not be used: warning.
          (cloudlog.warning if why in ("stale", "bad") else cloudlog.info)(
            "VTSC db-first: NO curve-DB coverage (%s) -- the flat OSM map notch applies as before", why)
        else:
          cloudlog.info("VTSC db-first: coverage of %d path points from the curve brain (%d covered but UNRELIABLE: lower-bound row, notch stays); " +
                        "posted limit %s", len(cov), n_unrel,
                        "unknown -- uncovered points keep the flat notch" if cap is None else f"{limit:.1f} m/s -> uncovered-curve cap {cap:.1f} m/s")
        self._dbf_state = state
      if cov is None:
        return None, None
      return cov, cap
    except Exception as e:
      self._note_cb_err(time.monotonic(), e, "db-first inputs")
      return None, None

  def _gentle_curve(self, v_set, pitch):
    """gentlecurve3pnw (Lightning): the `gentle` rule of most_binding_map_curve for this tick, None = the notch as before. Never slower than
    the notch minus its penalty, never closer to the set speed than CONFIDENCE_CUT."""
    limit = self._speed_limit
    if not (self.veh.vtsc_gentle_curve and self._is_freeway and limit >= C.GENTLE_CURVE_MIN_LIMIT):
      return None
    v = min(limit * C.GENTLE_CURVE_LIMIT_RATIO, v_set - C.CONFIDENCE_CUT)

    def net(v_curve):
      return v_curve - self.veh.curve_speed_penalty_ms(v_curve, pitch_rad=pitch)
    if v <= net(v_set - C.MAP_MIN_SLOWDOWN):
      return None
    return limit * C.GENTLE_CURVE_RAW_RATIO, v, net

  def _vision(self, sm, v_ego, dt, now, small):
    """bigcurve3pnw: the curve that the camera sees, (curvature, distance, speed, turn direction or None = from modelV2). `small` is modelV2's and is
    returned as it is unless curve.json's vtsc_big_path is "act". While the big model drives, its own path gives the curve. When that model or its
    answer is lost, its last curve stays, counted down by the distance driven to its apex, so the state machine lets go of it as of any curve. The
    small model's curve takes over at once when it asks for the lower speed. All limits come later. Never raises."""
    out = (*small, None)
    self.vision, self._big_curve = dict(VISION_OFF), None
    if self._big_mode == "off":
      self._big_held = None
      return out
    def cap(curve):
      return brake_cap_for_apex(curve[2], curve[1], v_ego, self.tune['A_DECEL'])
    try:
      path, why, age = big_path(sm, v_ego)
      source = "small"
      if path is not None:
        big = (*model_curve_state(path, math.inf, self.tune['A_LAT_TARGET']), apex_turn_direction(path))   # the set speed is not used
        self._big_held = big if big[1] >= 0. else None
        source = "big"
      elif (big := self._big_held) is not None:
        big = (big[0], big[1] - v_ego * dt, *big[2:])
        if big[1] <= 0.:
          big = None
        elif cap(big) < cap(out):
          source = "hold"
        self._big_held = big
      self._big_curve = big
      self.vision = {"visionActs": self._big_mode == "act", "visionSource": source, "visionWhy": why, "bigAge": math.nan if age is None else age,
                     "capSmall": self._or_nan(cap(out)), "capBig": math.nan if big is None else self._or_nan(cap(big))}
      if (source, why) != self._big_logged and now - self._big_log_t >= 10.0:   # at a change, and not more often than this when it flickers
        normal = why in ("", "noJetlink", "smallDrives") and source != "hold"
        (cloudlog.info if normal else cloudlog.warning)(f"VTSC: the camera curve is from {source} ({self._big_mode}), big model: {why or 'used'}, age {age} s")
        self._big_logged, self._big_log_t = (source, why), now
      return big if source != "small" and self._big_mode == "act" else out
    except Exception:
      note_fail("vtsc", "the big model's path: the curve speed comes from the small model")
      self._big_held = None
      self.vision = {**VISION_OFF, "visionActs": self._big_mode == "act", "visionSource": "small", "visionWhy": "error"}
      return out

  @staticmethod
  def _or_nan(x):
    return float(x) if math.isfinite(x) else math.nan

  def _fold_map_curve(self, k_apex, d_apex, v_curve, v_cruise_set, v_ego, horizon_m, pitch=None):
    """ces-i90-2pnw (MTSC) + sharpcurve2pnw: fold the upcoming MAP curve into the curve picture, using
    whichever of vision / map is MORE BINDING (needs the lower speed NOW via the decel envelope). Now
    scans the FULL available horizon (mapd's ~500 m) and picks the most-binding curve by envelope, not
    nearest — so a blind sharp curve is seen ~6 s earlier than the old v_ego*12 s reach. Returns
    (k, d, v, is_sharp_map): is_sharp_map flags a genuinely sharp MAP curve (for the last-resort firmer
    rate-limit). The chosen curve feeds the SAME decel-limited + V_MIN-floored state machine.

    All thresholds/clamps use the driver's true SET speed (v_cruise_set), NOT a twisty-trimmed working
    cruise — otherwise a lowered base would dismiss a real sharp curve as 'trivial' (it must still brake).
    The MTSC scale (driver: mapd targets ran ~10 mph slow) + clamp are applied INSIDE the selection so the
    chosen curve matches the value used here."""
    self._tele_map_floored = False               # per-fold, so the flag never survives a stale tick
    # waysel2pnw: deliberately does NOT reset _tele_curve_win here. It did, and that was a real defect:
    # with VtscMapCurves=1 (default ON, the deployed Tesla config) cap() ALWAYS enters this fold, and
    # both early returns below (exception, no qualifying map curve) leave without setting a winner --
    # so every vision-authored cap logged "none", which is the overwhelmingly common case and exactly
    # the case the field exists to name. The caller sets "vis" before calling; only a map win overrides.
    self._tele_rsn_map = self._tele_rsn_vis = -1.0
    # vtscnotch2pnw: ONLY the minimum-slowdown notch and the gate below are measured from the speed the car is doing (min(set, vEgo),
    # held through the episode: _notch_ref; Raven, kill switch curve.json tesla.vtsc_notch_vego). The clamp min(tv*scale, set) and every
    # other threshold stay on the true SET speed, which is what the paragraph above is protecting. vEgo >= set -> notch_ref == set,
    # byte-identical to before.
    notch_ref = self._notch_ref(v_cruise_set, v_ego)
    try:
      pts = self._ahead_points(v_ego)
      db_cov, uncov_cap = self._db_first_inputs()   # (None, None) when the switch is off
      gentle = self._gentle_curve(v_cruise_set, pitch)
      info = {} if (db_cov is not None or gentle is not None) else None
      mv, md, sharp, mv_raw, floored = most_binding_map_curve(
        pts, self._cur_lat, self._cur_lon, v_ego, horizon_m, self.tune['A_DECEL'],
        C.APEX_FINISH_S, C.SHARP_CURVE_V, C.MAP_SPEED_SCALE, v_cruise_set, C.MAP_MIN_SLOWDOWN,
        self._speed_limit if (self._is_freeway and self._speed_limit > 0.0) else 0.0, notch_ref=notch_ref,
        db_cov=db_cov, uncov_cap=uncov_cap, info=info, gentle=gentle)
    except Exception as e:
      # foldlog2pnw (Rule 2): this was a bare `except Exception: return`, so a failure silently switched map-curve
      # anticipation off and left only the vision cap. The fallback is unchanged -- no map curve, vision's picture
      # passes through exactly as on a tick with no map curve -- but it is now logged in the twistyr2pnw style (first
      # failure at once, then at most one line per TWISTY_ERR_LOG_S, counting the failures since the previous line)
      # and named in the mapErr telemetry, which ces_pnw copies into ces_events. The helper skips bad points itself,
      # so what escapes in practice is a TypeError (a non-list MapTargetVelocities) or an OverflowError (an integer
      # too large for a float). Caught broadly for the reason twistyr2pnw's Fable review gave: plannerd is
      # restart_if_crash=False, so an escaping exception would disengage both cars with no re-engage.
      self._tele_map_err = type(e).__name__
      self._tele_dbf = ("", "", None)   # dbfirst2pnw: a failed fold reports no db-first verdict, like the rest of its telemetry
      self._fold_err_n += 1
      now = time.monotonic()
      if self._fold_err_t is None or now - self._fold_err_t >= TWISTY_ERR_LOG_S:
        cloudlog.exception(f"VTSC: map-curve fold FAILED ({type(e).__name__}) -- map curve anticipation is OFF, only " +
                           f"the vision curve cap can slow for curves ({self._fold_err_n} failure(s) since the last log)")
        self._fold_err_t = now
        self._fold_err_n = 0
      return k_apex, d_apex, v_curve, False
    self._tele_map_raw, self._tele_map_eff, self._tele_map_d = mv_raw, mv, md
    self._tele_map_floored = bool(floored)
    self._tele_map_ref = float(notch_ref)         # vtscnotch2pnw: only by a fold that ran, like the rest of the map telemetry
    if info is not None:                          # dbfirst2pnw telemetry: which rule decided the map curve this tick
      self._tele_dbf = (info.get("src", ""), info.get("cov", ""), round(float(uncov_cap), 2) if uncov_cap is not None else None)
    # curvefloor2pnw: the minimum-slowdown floor is applied PER-POINT inside most_binding_map_curve,
    # before the decel envelope -- doing it here, after selection, was provably suppressed by ordinary
    # multi-point map data (a gentle near node clamps to the set speed, ties on envelope, wins on
    # proximity, and its high raw target then blocks the floor). See that function for the full note.
    # only a real map curve meaningfully below the SET speed counts (ignore GPS noise / trivial targets)
    # dbfirst2pnw: a point the posted-limit cap bound is meant to be a real (if mild) slowdown, so it passes at CONFIDENCE_CUT; every other
    # point (and every tick with the switch off) is judged at MAP_MIN_SLOWDOWN, as before.
    min_sd = C.CONFIDENCE_CUT if (info is not None and info.get("capped")) else C.MAP_MIN_SLOWDOWN
    if not (0.0 < mv < v_cruise_set - min_sd + 1e-6) or md <= 0.0:
      return k_apex, d_apex, v_curve, False
    is_gentle = info is not None and info["src"] == "gentle"
    v_vis = gentle[2](v_curve) if is_gentle else v_curve        # only the camera curve loses the penalty then: compare it after that
    rsn_vis = brake_cap_for_apex(v_vis, d_apex, v_ego, self.tune['A_DECEL']) if d_apex >= 0.0 else float('inf')
    rsn_map = brake_cap_for_apex(mv, md, v_ego, self.tune['A_DECEL'])
    # waysel2pnw telemetry: record WHICH source won and by how much. Without this the log shows a cap
    # but not its author -- the I-5 Tumwater over-slow (2026-09-03) had to be attributed by matching
    # vtscCap against mapEff by eye. rsn* are the decel-envelope values the choice is actually made on.
    self._tele_rsn_map = float(rsn_map) if rsn_map != float('inf') else -1.0
    self._tele_rsn_vis = float(rsn_vis) if rsn_vis != float('inf') else -1.0
    if rsn_map < rsn_vis:                       # map curve is the more binding -> use it
      k_map = (self.tune['A_LAT_TARGET'] / (mv * mv)) if mv > 0.0 else 0.0   # equiv curvature, logging only
      self._tele_curve_win = "map"
      self._gentle_won = is_gentle
      return k_map, md, mv, sharp
    self._tele_curve_win = "vis"
    return k_apex, d_apex, v_curve, False

  def cap(self, sm, v_cruise: float, v_ego: float) -> float:
    """Return the VTSC-capped cruise speed (m/s). v_cruise when disabled / no curve. Safe: <= v_cruise."""
    now = time.monotonic()
    self._read_enabled(now)
    dt = min(max((now - self._last_t) if self._last_t is not None else DT_MDL, 1e-3), 0.5)
    self._last_t = now
    # curvefloor2pnw: reset BEFORE the early returns below -- otherwise a disabled tick (or a modelV2
    # exception) republishes the previous enabled tick's map/vision values next to enabled=False.
    self._tele_map_raw = self._tele_map_eff = self._tele_map_d = 0.0
    self._tele_map_floored = False
    self._tele_map_ref = 0.0     # vtscnotch2pnw telemetry: the notch reference of this tick's fold (0.0 = no fold)
    self._tele_dbf = ("", "", None)   # dbfirst2pnw: per tick, like the rest
    self._tele_vis_k = self._tele_vis_d = self._tele_vis_v = 0.0
    self._tele_curve_win = "none"
    self._tele_rsn_map = self._tele_rsn_vis = -1.0
    self._tele_rel_defer = ""       # vtscfloor2pnw release-later: per tick, like the rest
    self._tele_hold_env = ""        # vtschold2pnw: per tick, like the rest (set only inside the hold branch)
    self._tele_map_err = ""         # foldlog2pnw: per tick, so a recovered fold stops reporting the failure
    self._tele_cb = self._cb_tele_blank()   # curvebrain2b2pnw: per tick, like the rest
    self._tele_nc = (None, None)            # noaccelcurve2pnw: per tick, like the rest
    self._tele_ww = (None, None, None)      # wheelweight2pnw stage 2: per tick, like the rest
    self.vision, self._big_curve = dict(VISION_OFF), None   # bigcurve3pnw: per tick, like the rest
    # vtscgpsage2pnw: TELEMETRY ONLY. Age (s) of the GPS fix the map fold uses on this tick: time.monotonic() minus
    # LastGPSPositionPnw "fix_ts", the clock and timestamp ces_pnw's icbm_project_position uses for icbmGpsAge. Negative
    # (a fix_ts ahead of this clock) is reported as it is. None when the fold uses no position: map curves off or VTSC
    # disabled (the held position is not refreshed then), no fix, or no usable fix_ts. Computed before the early returns.
    self._tele_gps_age = (now - self._gps_fix_ts) if (self._map_curves and self._gps_fix_ts is not None) else None
    # mapcurv2pnw: curvature MEASURED from the map polyline. TELEMETRY ONLY -- feeds nothing.
    self._tele_mapk = self._tele_mapk_d = 0.0
    self._tele_mapk_v = 0.0
    self._tele_mapk_n = 0           # triplets passing the spacing gate: 0 = UNMEASURABLE, not straight
    self._tele_mapk_ahead = True    # measured point in front of us (mapd also publishes nodes behind)

    if not self._enabled:
      self._reset()
      if self._engaged:
        cloudlog.info("VTSC disabled -> no cap")
        self._engaged = False
      return self._finish(v_cruise, v_cruise, v_ego, 0.0, -1.0, float('inf'), now)

    try:
      model = sm['modelV2']
    except Exception:
      note_fail("vtsc", "modelV2: NO curve slowdown")
      self._cb_applied = None
      self._ww_applied = None   # wheelweight2pnw stage 2
      return self._finish(v_cruise, v_cruise, v_ego, 0.0, -1.0, float('inf'), now)

    # sharpcurve2pnw: keep the driver's SET speed for display; the state machine works against a possibly
    # twisty-trimmed working cruise. Read road pitch (carControl.orientationNED[1], rad; <0 = downhill).
    v_cruise_set = v_cruise
    pitch = None
    try:
      ned = sm['carControl'].orientationNED
      if len(ned) == 3:
        pitch = float(ned[1])
    except Exception:
      note_fail("vtsc", "carControl.orientationNED")
      pitch = None
    # vtsctele2pnw: reset per-cycle telemetry; pitch is recorded whether or not a curve binds
    self._tele_pen = 0.0
    self._tele_pitch = pitch
    self._tele_dir = ""

    # mapcurv2pnw (TELEMETRY ONLY, 2026-08-18): measure curvature from the map POLYLINE and record
    # what it WOULD advise, so a drive can be replayed against the three reference cases before any
    # of this is allowed to touch control. mapd's velocity field cannot tell a real 409 m curve from
    # a sweeper the driver takes at 85 mph (both land in the same 24-27 m/s band); the coordinates in
    # the same message can.
    # CORRECTED IN REVIEW -- this is NOT ungated: _read_enabled() clears _map_targets whenever
    # VtscMapCurves is off or VTSC is disabled, and cap() early-returns before here when CES is off.
    # So the measurement exists only with CESMode>0 AND op-long AND VtscMapCurves=1. That holds in the
    # deployed Tesla config so data flows on I-5, but coverage is narrower than "every tick".
    if self._map_targets:
      self._tele_mapk, self._tele_mapk_d, mapk_v, self._tele_mapk_n, self._tele_mapk_ahead = \
        polyline_curvature(self._map_targets, self._cur_lat, self._cur_lon, C.MAP_SOURCE_HORIZON_M,
                           self.tune['A_LAT_TARGET'], self._cur_bearing)
      # isfinite, not `== inf`: NaN != inf, so a NaN would have sailed into the JSON-serialised
      # /dev/shm dict and Python's json emits a bare NaN, which strict consumers reject.
      self._tele_mapk_v = float(mapk_v) if math.isfinite(mapk_v) else 0.0

    k_apex, d_apex, v_curve, big_dir = self._vision(sm, v_ego, dt, now, model_curve_state(model, v_cruise, self.tune['A_LAT_TARGET']))
    # vision's own verdict, BEFORE any map fold -- the "independent safety net" claim is only
    # checkable if what vision actually saw is recorded.
    self._tele_vis_k, self._tele_vis_d = float(k_apex), float(d_apex)
    self._tele_vis_v = 0.0 if v_curve == float('inf') else float(v_curve)
    # waysel2pnw: vision is the author unless the map fold below outbids it. Setting it here (not only
    # inside the fold) keeps the field honest when there is no map data at all -- otherwise a
    # vision-only cap would log curveWin="none" and read as "nobody asked for this".
    # Gated on d_apex >= 0: without it a dead-straight road (no apex, v_curve = inf) logged "vis"
    # beside a null cap, claiming an author for a cap that never happened.
    if d_apex >= 0.0:
      self._tele_curve_win = "vis"
    sharp_map = False
    self._gentle_won = False                    # gentlecurve3pnw: True = the curve of this tick takes no curve penalty
    if self._map_curves:                        # ces-i90-2pnw (MTSC) + sharpcurve2pnw
      horizon_m = C.MAP_SOURCE_HORIZON_M        # scan the FULL ~500 m mapd publishes (envelope gates binding)
      # most-binding upcoming map curve over the FULL horizon (earlier detection of blind sharp curves).
      # Thresholds use the true SET speed, so a real curve isn't dismissed by the twisty trim below.
      k_apex, d_apex, v_curve, sharp_map = self._fold_map_curve(k_apex, d_apex, v_curve, v_cruise_set, v_ego, horizon_m, pitch)
      # twisty-section base trim (descent-only): hold a LOWER base cruise through a winding DOWNHILL so we
      # don't re-accelerate to full set between blind curves. Only ever lowers the working cruise.
      # twistyr2pnw (Rule 2): this was `except Exception: pass`, so a failure silently dropped the trim. The fallback is
      # unchanged -- the working cruise stays untrimmed and the rest of cap() runs -- but it is now logged. Caught are
      # the malformed-map-data errors. The helper already skips bad points itself (KeyError/TypeError/ValueError), so
      # in practice what escapes is a TypeError (a non-list MapTargetVelocities) or an OverflowError (an out-of-range
      # number); ValueError is caught as the same family.
      # Fable: catch broadly. plannerd is restart_if_crash=False, so an escaping exception would end longitudinal
      # planning (processNotRunning -> disengage, no re-engage) on both cars until a manager restart. The loud
      # rate-limited log, with the exception type, is what keeps this from being silent.
      try:
        v_cruise = twisty_section_cap(self._map_targets, self._cur_lat, self._cur_lon,
                                      v_cruise, v_ego, horizon_m, pitch)
      except Exception as e:
        self._twisty_err_n += 1
        if self._twisty_err_t is None or now - self._twisty_err_t >= TWISTY_ERR_LOG_S:
          cloudlog.exception(f"VTSC: twisty-descent cap FAILED ({type(e).__name__}) -- the base cruise is NOT being " +
                             f"trimmed through winding descents ({self._twisty_err_n} failure(s) since the last log)")
          self._twisty_err_t = now
          self._twisty_err_n = 0

    # curveslow-lightning: per-car curve-speed penalty. v_curve is now the finalized curve-safe speed
    # (vision, or the more-binding map fold). On the Lightning, lower it (weaker EPS -> enter slower);
    # Tesla/other cars -> penalty 0.0 -> byte-unchanged. Only when a real curve BINDS (finite v_curve);
    # the no-curve inf case is left alone. Floored at V_MIN, and it only ever lowers -> stays <= cruise.
    # descentcurve2pnw: the penalty now also sees road pitch (descent guard — downhill scales it up)
    # and the apex turn direction (left-curve factor). Both computed ONLY on the Lightning; the Tesla
    # never runs any of this block (behavior + cycle cost identical).
    # vtsctele2pnw: apex turn direction — telemetry on every car, and the Lightning left-factor
    # input below. Only computed when a curve candidate exists (zero extra work on straights;
    # a pure walk of the model-path points when it runs). Superset of the old Lightning-only gate,
    # so the penalty path sees the identical is_left it always did.
    turn_dir = 0
    if d_apex >= 0.0 or v_curve != float('inf'):
      # rule2fixes2pnw (Rule 2): was a silent `except Exception: turn_dir = 0`. Fallback unchanged (0 = straight/unknown:
      # no left-curve factor, telemetry dir ""); it runs on the Tesla too. Now logged, first failure at once, then at
      # most one line per TWISTY_ERR_LOG_S with the count since the previous line (cap() runs at 20 Hz).
      try:
        turn_dir = apex_turn_direction(model) if big_dir is None else big_dir
      except Exception as e:
        turn_dir = 0
        self._dir_err_n += 1
        if self._dir_err_t is None or now - self._dir_err_t >= TWISTY_ERR_LOG_S:
          cloudlog.exception(f"VTSC: apex turn direction FAILED ({type(e).__name__}) -- treated as straight/unknown, " +
                             f"no left-curve factor ({self._dir_err_n} failure(s) since the last log)")
          self._dir_err_t = now
          self._dir_err_n = 0
      self._tele_dir = "L" if turn_dir > 0 else ("R" if turn_dir < 0 else "")
    if v_curve != float('inf') and self.veh.lightning_curve_slow and not self._gentle_won:   # gentlecurve3pnw: no penalty on a made-up target
      is_left = turn_dir > 0
      penalty = self.veh.curve_speed_penalty_ms(v_curve, pitch_rad=pitch, is_left=is_left)
      self._tele_pen = float(penalty)
      if penalty > 0.0:
        v_curve = max(v_curve - penalty, C.V_MIN)

    # rain2pnw: driver-selected wet-weather curve margin. UNLIKE the Lightning EPS penalty above, rain
    # cuts grip on EVERY car, so this applies to BOTH the Tesla and the Lightning (same reduction —
    # driver directive 2026-07-12). Additive on top of each car's base curve-safe speed; only when a
    # real curve binds (finite v_curve); reduce-only, floored at V_MIN so it can never invert.
    if v_curve != float('inf'):
      rain_pen = self.veh.rain_penalty_ms()
      if rain_pen > 0.0:
        v_curve = max(v_curve - rain_pen, C.V_MIN)

    # sharpcurve2pnw: NORMAL commanded decel = EV regen authority -> coast/regen, no friction braking
    # (driver: "on the freeway braking should almost never be required"). A genuinely SHARP map curve that
    # regen alone can't reach before its ENTRANCE (apex minus the finish lead) raises the ceiling to
    # SHARP_A_DECEL_MAX (last resort). Measured to the entrance, not the apex, since that's where we must
    # already be at curve-safe speed.
    self._a_decel = self.tune['A_DECEL']
    self._a_decel_max = min(self.tune['A_DECEL_MAX'], C.REGEN_A_DECEL)
    d_entrance = max(d_apex - v_ego * C.APEX_FINISH_S, 1.0)
    if sharp_map and d_apex > 0.0 and required_decel(v_ego, v_curve, d_entrance) > C.REGEN_A_DECEL:
      self._a_decel_max = max(self._a_decel_max, C.SHARP_A_DECEL_MAX)
    # descentcurve2pnw (Lightning only): overspeed-into-curve escalation. On a descent gravity eats
    # the regen budget, so the truck can arrive ABOVE the applied cap with the curve entrance closing
    # (the 2026-07-11 18:12 washout: 77 mph vs cap 71, "accelerating downhill into the curve").
    # When BOTH (a) v_ego exceeds the applied cap by the overspeed margin AND (b) the binding curve
    # entrance needs more than regen decel, reuse the EXISTING sharp-curve friction ceiling
    # (SHARP_A_DECEL_MAX — no new decel ceiling). Tesla: whole clause gated off (byte-unchanged).
    if (self.veh.lightning_curve_slow and d_apex > 0.0 and v_curve != float('inf')
        and self._applied is not None
        and v_ego > min(v_cruise_set, self._applied) + self.veh.overspeed_margin_ms
        and required_decel(v_ego, v_curve, d_entrance) > C.REGEN_A_DECEL):
      self._a_decel_max = max(self._a_decel_max, C.SHARP_A_DECEL_MAX)
    # ces-i90-2pnw: a curve "counts" if it BINDS (curve-safe speed below cruise -> real braking) OR is a
    # mild bend past CUE_MIN_CURVATURE (~5 deg / R~2300 m). The mild-bend case never needs real slowing, so
    # the state machine below only applies the CONFIDENCE_CUT (>=1 mph) engage dip then releases -> a
    # guaranteed small "I see the curve" cue on EVERY real bend, automatic, no toggle.
    has_curve = d_apex >= 0.0 and (v_curve < v_cruise - 0.1 or k_apex >= C.CUE_MIN_CURVATURE)
    tta = (d_apex / max(v_ego, 1.0)) if has_curve else float('inf')
    # drive #5: have we actually slowed to ~curve-safe speed? gates HOLD/RELEASE below so VTSC keeps
    # braking while still materially too fast, and never accelerates out of a curve before reaching safe.
    at_safe = (not has_curve) or v_curve <= 0.0 or v_ego <= v_curve * (1.0 + C.RELEASE_SPEED_MARGIN)

    if not self._cruise_enabled(sm, now):
      self._drop_latched()              # vtscpass2pnw: nothing latched while the driver drove may apply on re-engage

    if self._applied is None:
      self._applied = v_cruise

    self._rel_note(now, v_curve)                    # vtscfloor2pnw release-later history (every cycle)

    # ---- state machine: brake before apex, hold when unsure, release+accelerate at apex ----
    if self._state == "idle":
      target = v_cruise
      self._below = self._below + 1 if (has_curve and tta > C.HOLD_TTA_S) else 0
      if self._below >= C.CURVE_MIN_POINTS:
        self._state = "brake"
        self._applied = min(self._applied, v_cruise - C.CONFIDENCE_CUT)   # instant >=1mph cut on detect

    if self._state == "brake":
      if not has_curve:
        self._state = "release"
      elif tta <= C.APEX_TTA_S:
        # at the apex: never brake here. accelerate out only if we've slowed enough; else HOLD (no accel).
        self._state = "release" if at_safe else "hold"
      elif tta <= C.HOLD_TTA_S and at_safe:
        self._state = "hold"                       # close AND already at safe speed -> maintain
      else:
        # apex still ahead, OR still too fast inside the hold window -> keep reducing toward curve-safe
        cap = brake_cap_for_apex(v_curve, d_apex, v_ego, self._a_decel)
        # never above cruise-CONFIDENCE_CUT (keep the engage cut), floored at V_MIN
        target = max(min(cap, v_cruise - C.CONFIDENCE_CUT), C.V_MIN)

    if self._state == "hold":
      target = self._applied                       # freeze: never reduce further, never accelerate yet
      # vtschold2pnw (Raven, curve.json tesla.vtsc_hold_envelope): the freeze must not hold the cap ABOVE what a curve needs. Today a hold
      # entered for a near apex (or on a harmless map node, with the cap far above the car) keeps applied frozen while a deeper curve
      # approaches; the exit needs tta > HOLD_TTA_S + margin for 3 cycles, and the rate-limited brake ramp then starts late and
      # arrives up to ~4 m/s too fast (closed-loop fuzz). So while the binding curve is still AHEAD of the apex window (tta > APEX_TTA_S:
      # never a fresh brake AT the apex, as before): above its safe speed (not at_safe) the held cap follows the brake envelope exactly
      # as the brake state would; at safe speed it is lowered only to the car's own speed, so the hold never brakes the car (it still
      # may not re-accelerate it) but the cap stops trailing far above it. min(): the held cap only ever goes DOWN -- never above today's.
      if self.veh.vtsc_hold_envelope and has_curve and tta > C.APEX_TTA_S:
        env = max(min(brake_cap_for_apex(v_curve, d_apex, v_ego, self._a_decel), v_cruise - C.CONFIDENCE_CUT), C.V_MIN)
        held = max(env, v_ego) if at_safe else env
        if held <= target:                         # binding (or just reached): label it; a cap already below `held` is left alone
          self._tele_hold_env = "speed" if (at_safe and env < v_ego) else "env"
          if held < target and not self._hold_env_logged:
            self._hold_env_logged = True
            cloudlog.info("VTSC hold lowers its cap (%s): applied %.1f -> %.1f m/s, vEgo %.1f, curve %.1f m/s at %.0f m (tta %.1f s)",
                          self._tele_hold_env, self._applied, held, v_ego, v_curve, d_apex, tta)
          target = held
      if not has_curve or (tta <= C.APEX_TTA_S and at_safe):
        self._state = "release"                    # only accelerate out once we've actually slowed
      elif tta > C.HOLD_TTA_S + C.HOLD_EXIT_MARGIN_S:
        # vtscpass2pnw: the apex is clearly moving AWAY (or was never close): a hold cannot latch on it. Debounced (margin + cycles) so a
        # vision apex hovering at HOLD_TTA_S cannot flap hold<->brake and lift the cap (Fable F4)
        self._hold_away += 1
        if self._hold_away >= C.HOLD_EXIT_CYCLES:
          self._state = "brake"
      else:
        self._hold_away = 0
    if self._state != "hold":
      self._hold_away = 0
      self._tele_hold_env = ""
      self._hold_env_logged = False

    if self._state != "release":
      self._rel_defer_t0 = None                    # the curve is over / braking re-armed: a new one gets a fresh bound (a one-cycle
      #                                              has_curve flicker inside release must NOT refill the budget)
      self._rel_defer_capped = False
      self._rel_latched = False

    if self._state == "release":
      target = v_cruise                            # accelerate back to cruise set speed
      self._clear = self._clear + 1 if not has_curve else 0
      # a genuinely NEW curve far ahead re-arms braking
      self._below = self._below + 1 if (has_curve and tta > C.HOLD_TTA_S) else 0
      if self._below >= C.CURVE_MIN_POINTS:
        self._state = "brake"
        self._clear = 0
        self._applied = min(self._applied, v_cruise - C.CONFIDENCE_CUT)
      elif self._clear >= C.CLEAR_CYCLES:
        self._state = "idle"
        self._below = 0
      if self._state == "release":
        # vtscfloor2pnw release-later: hold the cap where it is instead of accelerating while the target is still tightening
        self._tele_rel_defer = self._release_freeze(now, has_curve, v_curve, v_ego)
        if self._tele_rel_defer:
          target = self._applied

    # safety rate-limit (bounded decel down to A_DECEL_MAX, ease up at A_RELAX). HOLD target==applied -> no move.
    self._applied = apply_limits(self._applied, target, v_cruise, dt, self._a_decel_max, self.tune['A_RELAX'])
    capped = min(v_cruise, self._applied)
    # curvebrain2b2pnw: the shared curve brain's DB need, LOWER-ONLY, after VTSC's own state machine and before the
    # posted-limit floor below (so the floor still bounds it: T2 never crosses the freeway floor).
    capped = self._apply_brain(now, dt, v_cruise, v_ego, capped)
    capped = self._no_accel_curve(v_cruise_set, v_ego, capped, dt)   # noaccelcurve2pnw: lower-only, before the floor like the brain
    capped = self._apply_ww(now, dt, v_cruise, v_ego, capped)        # wheelweight2pnw stage 2: lower-only, before the floor like the brain

    # SPEED-LIMIT FLOOR (driver rule 2026-07-01): on a HIGHWAY, never trim below the posted limit — only from
    # the set speed DOWN TOWARD the limit. This bounds the downside (worst case = the limit, never the old deep
    # over-slow), which is what makes the lower A_LAT_TARGET safe. Off-highway / no limit data -> no floor
    # (V_MIN still applies). A curve genuinely too tight for the limit is then the driver's to handle.
    if self._is_freeway and self._speed_limit > 0.0:
      # curveslow-lightning floor fix (2026-07-11 evening passes): the floor was erasing the
      # Lightning penalty on posted-limit sweepers — caps pinned at exactly the 65 mph limit
      # (29.1 m/s) through all 13 takeovers while the penalized v_curve sat ~4.5 m/s lower.
      # The Lightning may trim BELOW the posted limit by its own penalty (weaker EPS needs it);
      # the Tesla's penalty is 0.0 so its DRY floor stays exactly at the posted limit (driver rule
      # 2026-07-01 unchanged for the Tesla).
      # rain2pnw (Gemini review 2026-07-12): the rain margin must ALSO lower this floor, or a curve
      # posted at/near the limit snaps right back up to the limit and the driver's wet-weather
      # setting is silently erased on freeways (worst on the Tesla, whose base penalty is 0). rain
      # is car-agnostic, so both cars may trim below the limit by the selected rain margin (only
      # when a curve is actually pulling the cap down — straight-line cruise stays at the limit).
      floor_v = max(self._speed_limit - self.veh.curve_speed_penalty_ms(self._speed_limit)
                    - self.veh.rain_penalty_ms(), C.V_MIN)
      capped = min(v_cruise, max(capped, floor_v))

    engaged = capped < v_cruise_set - 0.5
    if engaged != self._engaged:
      cloudlog.info("VTSC %s [%s]: cap=%.1f cruise=%.1f vEgo=%.1f apex=%.0fm tta=%.1fs",
                    "ENGAGE" if engaged else "clear", self._state, capped, v_cruise_set, v_ego, d_apex, tta)
      self._engaged = engaged
    return self._finish(capped, v_cruise_set, v_ego, k_apex, d_apex, v_curve, now)

  @staticmethod
  def _cb_tele_blank() -> dict:
    return {"cbUse": None, "cbAge": None, "cbWould": None, "cbWouldV": None, "vtscPre": None, "cbCap": None, "cbMode": None}

  def _note_cb_err(self, now, e, what) -> None:
    self._cb_err_n += 1
    if self._cb_err_t is None or now - self._cb_err_t >= TWISTY_ERR_LOG_S:
      cloudlog.exception(f"VTSC: curve brain {what} FAILED ({type(e).__name__}) -- the brain term is OFF for this tick, " +
                         f"VTSC runs exactly as before ({self._cb_err_n} failure(s) since the last log)")
      self._cb_err_t = now
      self._cb_err_n = 0

  def _read_brain(self, now) -> None:
    """Read + validate the CurveBrain param (<= ~20 Hz). Sets _cb_entry / _cb_problem / _cb_age. An entry that is stale
    or malformed is ignored AND counted (Rule 2): it never acts."""
    if now - self._cb_read_t < 0.05:
      return
    self._cb_read_t = now
    raw = None
    try:
      raw = self.mem_params.get("CurveBrain", return_default=True) if self.mem_params is not None else None
      entry, problem, age = parse_curve_brain_entry(raw, now)
    except Exception as e:
      entry, problem, age = None, "bad", None
      self._note_cb_err(now, e, "read")
    if problem == "stale":
      self._cb_stale_n += 1
    elif problem == "bad":
      self._cb_bad_n += 1
    if problem in ("stale", "bad"):
      # Rule 2: an ignored entry is counted (cbStaleN / cbBadN, cbUse) AND said, once a minute, with the consequence. "absent"
      # (selfdrived has not published yet) and "noNeed" (a live heartbeat, nothing ahead) are the normal cases and are not.
      self._cb_ign_n += 1
      if self._cb_ign_t is None or now - self._cb_ign_t >= TWISTY_ERR_LOG_S:
        cloudlog.error(f"VTSC: curve brain entry ignored ({problem}, age {age if age is None else round(age, 2)} s) -- the brain " +
                       f"term is INACTIVE, VTSC runs exactly as before ({self._cb_ign_n} ignored since the last log)")
        self._cb_ign_t, self._cb_ign_n = now, 0
    self._cb_entry, self._cb_problem, self._cb_age = entry, problem, age
    self._cb_ww, self._cb_ww_why = parse_ww(raw, now) if getattr(self, "_ww_vm", None) is not None else (None, "off")   # wheelweight2pnw stage 2
    if self.veh.vtsc_db_first:                    # dbfirst2pnw: the same raw read; never raises (a malformed entry is a "bad" verdict)
      self._cb_cov, self._cb_cov_why = parse_coverage(raw, now)
    else:
      self._cb_cov, self._cb_cov_why = None, "off"

  def _apply_brain(self, now, dt, v_cruise, v_ego, capped) -> float:
    """curvebrain2b2pnw T1/T2 (design s5.2): returns `capped`, LOWERED only when the brain's DB need binds and the mode
    is acting. Never above `capped`. Never raises: any failure is logged and costs only the brain term.

    Mode (curve.json tesla.curve_brain, hot-reloaded): "off" nothing read; "shadow" computes what it WOULD do (cbWould*)
    and changes nothing; "lower" applies it; "raise" is treated as "lower" (T3, the raise stage, is NOT built -- said once
    in the log). The brain (selfdrived) publishes its own view of the mode in every entry and VTSC acts only if BOTH agree,
    so either process seeing "shadow"/"off" stops the effect.

    The term: the need is priced at the Tesla's own target (A = min(cfg, lat_accel_target(v) - 0.3, steering ceiling),
    in selfdrived), the distance is dead-reckoned by the entry's age, rain lowers it as it lowers every curve speed,
    V_MIN floors it, and the cap follows VTSC's own decel envelope (brake_cap_for_apex with A_DECEL, finishing
    APEX_FINISH_S before the row) through its own rate limiter (regen-only decel, A_RELAX up) -- a separate term, not
    VTSC's apex state machine, because a DB row is a STRETCH [anchor - 25 m, anchor + 150 m] whose k is the PEAK over
    it, not an apex, and the machine's "release before the apex" would accelerate into the middle of it. What the term
    actually does: the need is held while an anchor still within ~40 m of the car carries that peak k (rows are keyed
    every 25 m, so overlapping rows chain along a curve); once the car is past the last such anchor the row stops
    matching and the term releases at A_RELAX -- i.e. right after the tightest point, NOT after the extent's +150 m.
    Its effective reach ahead is about 350 m of mapd's 500 m path (the rest is the branch test's 150 m of look-past)."""
    if not self.veh.curve_brain_vtsc:
      return capped
    try:
      mode = self.veh.curve_brain
      self._tele_cb["cbMode"] = mode
      if mode == "raise" and not self._cb_raise_logged:
        self._cb_raise_logged = True
        cloudlog.error("VTSC: curve_brain mode 'raise' requested but the raise stage (T3) is NOT built -- behaving as 'lower'")
      if mode == "off":
        self._cb_applied = None
        self._tele_cb["cbUse"] = "off"
        return capped
      self._read_brain(now)
      self._tele_cb["cbAge"] = round(self._cb_age, 2) if self._cb_age is not None else None
      self._tele_cb["vtscPre"] = round(float(capped), 2)
      acting = mode in ("lower", "raise")
      e = self._cb_entry
      if e is None or e.get("v") is None:
        # no usable need: stale / bad / absent are problems (counted, shown); noNeed is the normal "nothing ahead"
        self._tele_cb["cbUse"] = ("shadow" if not acting else "none") if self._cb_problem == "noNeed" else self._cb_problem
        target = float("inf")
      else:
        age = self._cb_age or 0.0
        d_now = max(e["d"] - v_ego * age, 0.0)
        v_need = max(e["v"] - self.veh.rain_penalty_ms(), C.V_MIN)
        env = brake_cap_for_apex(v_need, d_now, v_ego, self.tune["A_DECEL"])
        target = env
        would = env < capped - 0.05
        self._tele_cb["cbWould"] = bool(would)
        self._tele_cb["cbWouldV"] = round(float(env), 2)
        acting = acting and e["mode"] in ("lower", "raise")     # both processes must agree the switch is on
        self._tele_cb["cbUse"] = "shadow" if not acting else ("lower" if would else "none")
      if not acting:
        self._cb_applied = None                                # the kill switch is immediate, not eased
        return capped
      a_max = min(self.tune["A_DECEL_MAX"], C.REGEN_A_DECEL)
      prev = v_cruise if self._cb_applied is None else self._cb_applied
      self._cb_applied = apply_limits(prev, min(target, v_cruise), v_cruise, dt, a_max, self.tune["A_RELAX"])
      self._tele_cb["cbCap"] = round(float(self._cb_applied), 2)
      out = min(capped, self._cb_applied)
      if out < capped - 0.05:
        self._tele_curve_win = "brain"
      return out
    except Exception as ex:
      self._cb_applied = None
      self._note_cb_err(now, ex, "apply")
      return capped

  def _apply_ww(self, now, dt, v_cruise, v_ego, capped) -> float:
    """wheelweight2pnw stage 2 (Raven): returns `capped`, LOWERED only, while the learned angle offset points left/right (selfdrived's
    off_side) and a mapd curve ahead bends toward that side: the curve is priced at ww_price_pnw.offset_speed and the cap follows VTSC's
    decel envelope through its own rate limiter, like the brain term. Curves bending away, a straight polyline, and no detection:
    unchanged. The (side, offset) rides on the CurveBrain entry, so the brain's switch (curve.json tesla.curve_brain) is this term's switch too:
    it acts only in lower/raise. Every change of state is logged with the reason (Rule 2); an exception is logged and makes the term inactive."""
    if getattr(self, "_ww_vm", None) is None:     # getattr: permissive test stubs are built without it
      return capped
    why, side, out = "none", None, capped
    try:
      if self.veh.curve_brain not in ("lower", "raise"):
        self._cb_ww, self._cb_ww_why = None, "brain:" + str(self.veh.curve_brain)   # the off switch never reads the param (the brain's rule)
      else:
        self._read_brain(now)
      if self._cb_ww is None:
        why = self._cb_ww_why                      # absent = no weight detected (normal); stale / bad = the entry is unusable
      else:
        side, off = self._cb_ww
        need = ww_map_need(self._map_targets, self._cur_lat, self._cur_lon, self._cur_bearing, C.MAP_SOURCE_HORIZON_M, side,
                           lambda k: offset_speed(self._ww_vm, k, off), v_ego, self.tune["A_DECEL"])
        target = float("inf") if need is None else need[2]
        a_max = min(self.tune["A_DECEL_MAX"], C.REGEN_A_DECEL)
        prev = v_cruise if self._ww_applied is None else self._ww_applied
        self._ww_applied = apply_limits(prev, min(target, v_cruise), v_cruise, dt, a_max, self.tune["A_RELAX"])
        out = min(capped, self._ww_applied)
        why = "noCurve" if need is None else "curve"
        if need is not None:
          self._tele_ww = (round(need[0], 2), side, bool(out < capped - 0.05))
        if out < capped - 0.05:
          self._tele_curve_win = "ww"
    except Exception as ex:
      why, out = "err", capped
      if self._ww_state is None or self._ww_state[0] != "err":
        cloudlog.exception(f"VTSC: wheel-weight curve price FAILED ({type(ex).__name__}) -- the term is OFF while this lasts, VTSC runs as before")
    if self._cb_ww is None or why == "err":
      self._ww_applied = None                      # nothing detected (or a failure): the term stops at once, like the brain's kill switch
    if (why, side) != self._ww_state:
      (cloudlog.warning if why in ("stale", "bad") else cloudlog.info)(
        "VTSC wheel-weight price: %s (angle offset side %s)", why, side)
      self._ww_state = (why, side)
    return out

  def _no_accel_curve(self, v_set, v_ego, capped, dt) -> float:
    """noaccelcurve2pnw (owner-approved 2026-10-26; drive 2026-10-26 20:09 PT: the lead left and the Raven went 72 -> 88 mph toward set 90 into
    a left curve that VTSC and the brain priced above the set speed). Returns `capped`, LOWERED only, never below the car's own speed:
    while a curve within NO_ACCEL_CURVE_AHEAD_M is uncomfortable at the SET speed (set^2 x k > A_LAT_TARGET, k = the sharpest of the curve
    brain's row and mapd's polyline within that distance), the cap is max(v_comf, v_hold): v_comf = sqrt(A_LAT_TARGET / k), the curve's own
    comfortable speed, and v_hold = max(the car's speed when the hold started, the car's speed now). So the car accelerates up to v_comf and
    no further (drive 2026-10-27 Corvallis: holding at the car's speed kept it at 41 mph in a 55 on bends that allow 53 to 65 mph); this term
    never brakes, any braking still comes from VTSC / the brain. When no such curve is ahead (past, or
    comfortable) the term's cap eases back up at A_RELAX from the held value (VTSC's own release rate), so the curve exit is not a sudden surge.

    Inputs: the curve brain's fresh entry (only while the brain acts, read by _apply_brain this tick; a heartbeat with no row counts as "looked,
    nothing ahead") and mapd's path polyline measured over NO_ACCEL_CURVE_AHEAD_M only (a sharper curve further on must not hide a near one).
    Neither usable -> inactive ("noInput"). Every state change is a cloudlog line with the reason (Rule 2); an exception is logged and makes the
    feature inactive. The opt-out switch and an exception stop the term at once (a kill switch is not eased). Raven only
    (PnwVehicle.vtsc_no_accel_curve)."""
    if not self.veh.curve_brain_vtsc:
      return capped
    out, why, mapk_n = capped, "off", 0
    try:
      if self.veh.vtsc_no_accel_curve:
        ks, seen = [], False
        e = self._cb_entry
        if self.veh.curve_brain in ("lower", "raise") and e is not None and e.get("mode") in ("lower", "raise"):
          k = e.get("k")
          if e.get("v") is None:
            seen = True                                    # a live heartbeat: the DB has no row ahead
          elif isinstance(k, (int, float)) and not isinstance(k, bool) and math.isfinite(k) and k > 0.0:
            seen = True
            if e["d"] - v_ego * (self._cb_age or 0.0) <= C.NO_ACCEL_CURVE_AHEAD_M:
              ks.append(float(k))
        if self._map_targets:
          # its own measurement over the near window: mapK is the maximum over the whole ~500 m horizon (Gemini 2026-10-27)
          mk, _, _, mapk_n, m_ahead = polyline_curvature(self._map_targets, self._cur_lat, self._cur_lon, C.NO_ACCEL_CURVE_AHEAD_M,
                                                        self.tune['A_LAT_TARGET'], self._cur_bearing)
          if mapk_n > 0 and math.isfinite(mk):             # n == 0: the geometry was not measurable, which is not "straight"
            seen = True
            if m_ahead:
              ks.append(float(mk))
        if not (seen and math.isfinite(v_set) and math.isfinite(v_ego)):
          why = "noInput"
        elif ks and v_set * v_set * max(ks) > self.tune['A_LAT_TARGET']:
          why = "hold"
          if self._nc_hold is None:
            self._nc_hold = v_ego
          # the car may accelerate up to the curve's own comfortable speed, and is never asked to go below its own speed
          self._nc_cap = max(math.sqrt(self.tune['A_LAT_TARGET'] / max(ks)), self._nc_hold, v_ego)
        else:
          why = "clear"
      # the term's OWN cap (never the other terms' lower one: the brain's kill switch must not be eased), never below vEgo
      if why == "hold":
        out = min(capped, self._nc_cap)
      elif why != "off" and self._nc_cap is not None and self._nc_cap < capped - 0.05:
        self._nc_cap = max(apply_limits(self._nc_cap, capped, capped, dt, a_relax=self.tune['A_RELAX']), v_ego)   # ease up from the held cap
        out = min(capped, self._nc_cap)
      else:
        self._nc_cap = None
    except Exception as ex:
      out, why, self._nc_cap = capped, "err", None
      if self._nc_why != "err":
        cloudlog.exception(f"VTSC: no-accel-curve check FAILED ({type(ex).__name__}) -- the feature is OFF while this lasts, VTSC runs as before")
    if why != "hold":
      self._nc_hold = None
    if why != self._nc_why:
      # info, also for noInput: it is the normal state at start and on every road without curve data (a failure is the exception above).
      # %s, not %.1f: this line is outside the try, and a non-number must not raise out of cap() (plannerd is restart_if_crash=False)
      cloudlog.info("VTSC no-accel-curve: %s -> %s (set %s m/s, vEgo %s, hold %s; brain mode %s entry %s, mapd triplets in %s m: %s)",
                    self._nc_why, why, v_set, v_ego, self._nc_hold, self.veh.curve_brain, self._cb_problem or "ok", C.NO_ACCEL_CURVE_AHEAD_M,
                    mapk_n)
      self._nc_why = why
    self._tele_nc = (why, None if self._nc_cap is None else round(float(self._nc_cap), 2))
    return out

  def _finish(self, capped, v_cruise, v_ego, k_apex, d_apex, v_curve, now):
    active = capped < v_cruise - 0.5
    vcs = 0.0 if v_curve == float('inf') else float(v_curve)
    tta = (d_apex / v_ego) if (d_apex >= 0.0 and v_ego > 0.1) else -1.0
    self.msg = dict(mapRaw=float(getattr(self, '_tele_map_raw', 0.0)),
                    mapEff=float(getattr(self, '_tele_map_eff', 0.0)),
                    mapD=float(getattr(self, '_tele_map_d', 0.0)),
                    mapFloored=bool(getattr(self, '_tele_map_floored', False)),
                    visK=float(getattr(self, '_tele_vis_k', 0.0)),
                    visD=float(getattr(self, '_tele_vis_d', 0.0)),
                    visV=float(getattr(self, '_tele_vis_v', 0.0)),
                    curveWin=str(getattr(self, '_tele_curve_win', 'none')),
                    rsnMap=float(getattr(self, '_tele_rsn_map', -1.0)),
                    rsnVis=float(getattr(self, '_tele_rsn_vis', -1.0)),
                    enabled=bool(self._enabled), active=bool(active), state=self._state,
                    vCruise=float(v_cruise), vTarget=float(capped), vEgo=float(v_ego),
                    apexDist=float(d_apex), apexCurvature=float(k_apex), vCurveSafe=vcs,
                    timeToApex=float(tta))
    self._publish_overlay(now)
    return capped

  def _publish_overlay(self, now: float) -> None:
    """Publish a tiny VTSCStatus snapshot to /dev/shm/params (~5 Hz) for the on-screen overlay."""
    if self.mem_params is None or now - self._tele_last < 0.2:
      return
    self._tele_last = now
    try:
      self.mem_params.put("VTSCStatus", self.overlay_payload())
    except Exception as e:
      # silentexc2pnw (Rule 2): was `except Exception: pass`. Telemetry only -- the UI overlay and ces_pnw's telemetry
      # columns are VTSCStatus's only readers -- but a failing publish left the overlay and every VTSC column in
      # ces_events frozen at the last good snapshot (or empty), which reads as real data. Fallback unchanged (this
      # snapshot is dropped, the next is tried ~0.2 s later); now logged in the twistyr2pnw style. No ces_events flag:
      # the flag would have to ride on this very channel. What raises: the put (UnknownKeyName on a params_keys.h /
      # params_pyx.so mismatch, a non-serialisable value) or overlay_payload() itself.
      self._overlay_err_n += 1
      if self._overlay_err_t is None or now - self._overlay_err_t >= TWISTY_ERR_LOG_S:
        cloudlog.exception(f"VTSC: VTSCStatus publish FAILED ({type(e).__name__}) -- the overlay and the ces_events " +
                           "VTSC columns are STALE or empty (telemetry only, control unaffected) " +
                           f"({self._overlay_err_n} failure(s) since the last log)")
        self._overlay_err_t = now
        self._overlay_err_n = 0

  def overlay_payload(self) -> dict:
    """The VTSCStatus snapshot. Split out from _publish_overlay so a test can assert this dict's keys
    cover ces_pnw's cherry-pick list WITHOUT a device or a live Params. That contract has now silently
    broken three times (62a51a4772, satele2pnw's polKey, waysel2pnw): a field is added, the cherry-pick
    list is not updated -- or, as in waysel2pnw, the field is added to self.msg, which feeds the cereal
    publisher's fixed whitelist rather than this /dev/shm channel. Either way it publishes nothing and
    the ces_events column reads null, which looks exactly like 'the feature did not trigger'."""
    return {
        "enabled": self.msg["enabled"], "engaged": self.msg["active"], "state": self.msg["state"],
        "cap": round(self.msg["vTarget"], 1), "vCruise": round(self.msg["vCruise"], 1),
        # vtsctele2pnw: penalty components actually applied (ces_events picks these up per tick)
        "pen": round(float(self._tele_pen), 2),
        "pitch": round(float(self._tele_pitch), 4) if self._tele_pitch is not None else None,
        "dir": self._tele_dir,
        # curvefloor2pnw: WHY each path did or didn't bind. Without these on THIS channel the fields
        # never left the process (the cereal publisher copies a fixed whitelist and VtscState has no
        # such members), so the fix's own effectiveness would have been unobservable in any log.
        "mapRaw": round(float(self._tele_map_raw), 1),
        "mapEff": round(float(self._tele_map_eff), 1),
        # silentexc2pnw: null when the fold found no map curve. The fold stores inf then, which json writes as a bare
        # `Infinity` -- not valid JSON -- into VTSCStatus and, via ces_pnw, every ces_events record (4506 of 8633 on
        # 2026-09-03, VtscMapCurves=1). A finite distance (incl. the 0.0 of a tick with no fold) is written as before.
        "mapD": round(float(self._tele_map_d), 0) if math.isfinite(self._tele_map_d) else None,
        "mapFlr": bool(self._tele_map_floored),
        # dbfirst2pnw: which rule decided the map curve this tick -- mapSrc "db" (curve DB covers it: no OSM fold) / "cap15" (uncovered: posted-limit
        # cap) / "notch" (today's flat notch: limit or coverage unknown, or the covering row is unreliable) / "osm" (a real OSM curve,
        # unchanged) / "gentle" (gentlecurve3pnw, Lightning: 1.10 x the posted limit; it set the cap when curveWin is "map") /
        # "" (not evaluated); mapCov "1" covered / "0" not / "u" covered but the row is unreliable (lower bound) / "r" driven, row
        # refused / "b" driven, branch never recorded / "?" unknown;
        # mapCap15 the cap speed (m/s), null = no limit known.
        # getattr: permissive test stubs build the payload without the state.
        "mapSrc": getattr(self, "_tele_dbf", ("", "", None))[0], "mapCov": getattr(self, "_tele_dbf", ("", "", None))[1],
        "mapCap15": getattr(self, "_tele_dbf", ("", "", None))[2],
        "mapRef": round(float(getattr(self, "_tele_map_ref", 0.0)), 2),   # vtscnotch2pnw: the held notch reference (m/s); = set speed when the switch is off
        # mapcurv2pnw: measured map curvature + what it would advise (m/s). Telemetry only.
        "mapK": round(float(self._tele_mapk), 5),
        "mapKD": round(float(self._tele_mapk_d), 0),
        "mapKV": round(float(self._tele_mapk_v), 1),
        "mapKN": int(self._tele_mapk_n),
        "mapKAhead": bool(self._tele_mapk_ahead),
        # waysel2pnw: these MUST go on THIS dict, not self.msg. self.msg feeds the cereal publisher,
        # which copies a fixed whitelist that has no such members; /dev/shm VTSCStatus is the only
        # channel ces_pnw reads. Adding them to self.msg alone (as the first cut did) published
        # nothing and the ces_events fields all read null -- verified live on 2026-09-03.
        # _fin(): a NaN here serialises as a bare `NaN` token -- not valid JSON -- and because the
        # publish is wrapped in a bare except, that would lose the WHOLE snapshot for the tick, not
        # just the one field. mapKV above already guards for the same reason.
        "curveWin": str(self._tele_curve_win),
        # foldlog2pnw: "" normally; the exception type name on a tick whose map-curve fold failed (cloudlog has the
        # traceback). curveWin still names the source that authored the cap, which on such a tick is never "map".
        "mapErr": str(self._tele_map_err),
        # vtscgpsage2pnw: seconds since the fix time of the position the map fold used this tick, 0.1 s; null = no such
        # position (see cap()). Measurement only -- the evidence for a future freshness check.
        "gpsAge": round(self._tele_gps_age, 1) if self._tele_gps_age is not None else None,
        # vtscfloor2pnw release-later: why the cap is frozen instead of climbing ("" = not). getattr: permissive test stubs build
        # the payload without the state (like _tele_cb below).
        "vtscRelDefer": str(getattr(self, "_tele_rel_defer", "")),
        # vtschold2pnw: how the apex hold lowered its frozen cap this tick ("" = frozen as before; env = followed the brake envelope;
        # speed = lowered to the car's own speed). getattr for the same reason as above.
        "vtscHoldEnv": str(getattr(self, "_tele_hold_env", "")),
        "rsnMap": _fin(self._tele_rsn_map, 2),
        "rsnVis": _fin(self._tele_rsn_vis, 2),
        "apexCurvature": _fin(self.msg.get("apexCurvature", 0.0), 5),
        "apexDist": _fin(self.msg.get("apexDist", 0.0), 0),
        "vCurveSafe": _fin(self.msg.get("vCurveSafe", 0.0), 1),
        # timeToApex has been computed and thrown away since this file was written -- it was in
        # self.msg but never on this channel, so ces_pnw could never see it. It is the "did we brake
        # too early?" signal, which is the whole question the Tumwater over-slow raised.
        "timeToApex": _fin(self.msg.get("timeToApex", -1.0), 2, -1.0),
        "visK": round(float(self._tele_vis_k), 5),
        "visD": round(float(self._tele_vis_d), 0),
        "visV": round(float(self._tele_vis_v), 1),
        # curvebrain2b2pnw: the Tesla VTSC's use of the shared curve brain (null on a car without the capability).
        # getattr: permissive test stubs build the payload without the state.
        **{k: getattr(self, "_tele_cb", self._cb_tele_blank()).get(k) for k in ("cbUse", "cbAge", "cbWould", "cbWouldV",
                                                                                   "vtscPre", "cbCap", "cbMode")},
        "cbStaleN": int(getattr(self, "_cb_stale_n", 0)), "cbBadN": int(getattr(self, "_cb_bad_n", 0)),
        # noaccelcurve2pnw: ncOn = the state (off / noInput / clear / hold / err; null on a car without the capability); ncHold = the cap the
        # hold applied (m/s), null when not holding. getattr for the same reason as above.
        "ncOn": getattr(self, "_tele_nc", (None, None))[0], "ncHold": getattr(self, "_tele_nc", (None, None))[1],
        # wheelweight2pnw stage 2: the binding mapd curve's offset price (m/s), its side, and whether it lowered the cap; null when not
        # priced. getattr for the same reason as above.
        **dict(zip(("wwMapPrice", "wwMapDir", "wwMapUse"), getattr(self, "_tele_ww", (None, None, None)), strict=True)),
        **self._vision_payload(),   # bigcurve3pnw
      }

  def _vision_payload(self) -> dict:
    """bigcurve3pnw, for ces_events: the same as in vtscState, and the big model's curve. null = no curve, or not known."""
    vision = getattr(self, "vision", VISION_OFF)   # getattr: as above
    k, d, v, _ = getattr(self, "_big_curve", None) or (None,) * 4
    def num(x, nd):
      return None if x is None or not math.isfinite(x) else round(x, nd)
    return {"bigMode": getattr(self, "_big_mode", "off"), "bigSrc": vision["visionSource"], "bigWhy": vision["visionWhy"],
            **{key: num(vision[key], 2) for key in ("bigAge", "capSmall", "capBig")}, "bigK": num(k, 5), "bigD": num(d, 0), "bigV": num(v, 1)}
