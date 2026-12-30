#!/usr/bin/env python3
import os
import time
import threading

import openpilot.cereal.messaging as messaging

from openpilot.cereal import log
from opendbc.car.structs import car

from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog, ForwardingHandler

from opendbc.car import DT_CTRL, structs
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.car.can_definitions import CanData, CanRecvCallable, CanSendCallable
from opendbc.car.carlog import carlog
from opendbc.car.fw_versions import ObdCallback
from opendbc.car.car_helpers import get_car, interfaces
from opendbc.car.interfaces import CarInterfaceBase, RadarInterfaceBase
from openpilot.selfdrive.pandad import can_capnp_to_list, can_list_to_can_capnp
from openpilot.selfdrive.car.cruise import VCruiseHelper
from openpilot.selfdrive.car.gear_park import GearParkWriter
from openpilot.selfdrive.controls.lib.pnw_vehicle import PnwVehicle

REPLAY = "REPLAY" in os.environ

EventName = log.OnroadEvent.EventName

# forward
carlog.addHandler(ForwardingHandler(cloudlog))


def obd_callback(params: Params) -> ObdCallback:
  def set_obd_multiplexing(obd_multiplexing: bool):
    if params.get_bool("ObdMultiplexingEnabled") != obd_multiplexing:
      cloudlog.warning(f"Setting OBD multiplexing to {obd_multiplexing}")
      params.remove("ObdMultiplexingChanged")
      params.put_bool("ObdMultiplexingEnabled", obd_multiplexing, block=True)
      params.get_bool("ObdMultiplexingChanged", block=True)
      cloudlog.warning("OBD multiplexing set successfully")
  return set_obd_multiplexing


def can_comm_callbacks(logcan: messaging.SubSocket, sendcan: messaging.PubSocket) -> tuple[CanRecvCallable, CanSendCallable]:
  def can_recv(wait_for_one: bool = False) -> list[list[CanData]]:
    """
    wait_for_one: wait the normal logcan socket timeout for a CAN packet, may return empty list if nothing comes

    Returns: CAN packets comprised of CanData objects for easy access
    """
    ret = []
    for can in messaging.drain_sock(logcan, wait_for_one=wait_for_one):
      ret.append([CanData(msg.address, msg.dat, msg.src) for msg in can.can])
    return ret

  def can_send(msgs: list[CanData]) -> None:
    sendcan.send(can_list_to_can_capnp(msgs, msgtype='sendcan'))

  return can_recv, can_send


# calswap2pnw: the 4 learned, CAR-SPECIFIC params the manual "Reset Calibration" button clears
# (device.py). Camera extrinsics + learned steering/torque/vehicle geometry — all wrong after the
# device moves to a different car, which drives "weird" until openpilot slowly re-learns.
_CALIBRATION_PARAMS = ("CalibrationParams", "LiveTorqueParameters", "LiveParametersV2", "LiveDelay")


def car_changed_for_recal(stored_car: str, cur_car: str, brand: str, fp_fixed: bool) -> bool:
  """calswap2pnw: True iff we should force a full recalibration — a real, RELIABLE fingerprint that
  differs from the car the current calibration was recorded for. Never on mock / empty / fixed-source
  (the unreliable fleet-VIN fallback — a bad one must not wipe a good calibration, per the poisoned-
  cache incident) / an empty stored tag (first boot or same car). Pure — unit-tested.

  Discriminator = carFingerprint (the car MODEL), chosen deliberately over carVin (Gemini 2026-07-13
  flagged that VIN uniquely IDs the physical car). This device's fleet is exactly one Tesla Raven +
  one Ford Lightning — DIFFERENT models, so the fingerprint distinguishes them perfectly, and VIN is
  rejected precisely because its sporadic empty/flaky reads would spuriously wipe calibration on the
  SAME car every reboot (the exact churn the driver said they do NOT want). Two cars of the SAME
  model are intentionally treated as one: identical mounting geometry means one calibration is
  correct for both, so not distinguishing them is RIGHT, not a gap (driver 2026-07-13)."""
  if brand == "mock" or not cur_car or fp_fixed:
    return False
  return bool(stored_car) and stored_car != cur_car


def car_swapped_for_oplong(stored_car: str, cur_car: str, brand: str) -> bool:
  """oplongpersist2pnw (req 3b, Fix 1): True iff this is a real, different-car swap for the PURPOSE
  of resetting op-long — deliberately BROADER than car_changed_for_recal(): this test does NOT
  exclude a fixed-source (fleet-VIN fallback) fingerprint (no fp_fixed parameter at all). The
  calibration wipe above must stay fp_fixed-EXCLUDED (a flaky fingerprint must never destructively
  wipe a good calibration — the poisoned-cache incident); the op-long reset is the FAIL-SAFE
  direction instead (worst case the driver has to re-enable it), so it must still fire even when only
  an unreliable VIN read distinguishes the swap (e.g. a sleepy-bus power-up right after a
  Tesla->Lightning swap, where only the VIN fallback resolves and fp_fixed=True) — skipping it there
  would leave the newly-swapped car driving op-long ON on the OLD car's stale calibration, defeating
  the whole feature. Still excludes mock / empty-current / same-car, same as car_changed_for_recal.
  Pure — unit-tested."""
  if brand == "mock" or not cur_car:
    return False
  return bool(stored_car) and stored_car != cur_car


class Car:
  CI: CarInterfaceBase
  RI: RadarInterfaceBase
  CP: car.CarParams

  def __init__(self, CI=None, RI=None) -> None:
    self.can_sock = messaging.sub_sock('can', timeout=20)
    # capnpfork2pnw: onroadEventsPnw is read ONLY by the accdrop logger (the fork's own event names). card's gates are
    # scoped to carControl, so it adds no check.
    self.sm = messaging.SubMaster(['pandaStates', 'carControl', 'onroadEvents', 'onroadEventsPnw'])
    self.pm = messaging.PubMaster(['sendcan', 'carState', 'carParams', 'carOutput', 'radarTracks', 'carStatePnw'])

    self.can_rcv_cum_timeout_counter = 0

    self.CC_prev = car.CarControl.new_message()
    self.CS_prev = car.CarState.new_message()
    self.initialized_prev = False

    self.last_actuators_output = structs.CarControl.Actuators()

    self.params = Params()

    # uploadgate2pnw: seed GearPark False at startup so a stale True from a previous session (e.g. hard
    # power cut while parked) can't leave a gate open during a drive that never touches Park.
    # parknorec2pnw: seeded HERE, before the CAN wait and fingerprinting, not after them. GearPark now
    # stops loggerd, and a card that crash-loops or hangs in fingerprinting must not leave a stale True
    # holding the recorder off for a whole drive. Ordering with later writes is safe: one Params
    # instance, one FIFO async writer (common/params.cc putNonBlocking): never write GearPark with block=True.
    self._gear_park = GearParkWriter()
    self.params.put_bool("GearPark", False)

    self.can_callbacks = can_comm_callbacks(self.can_sock, self.pm.sock['sendcan'])

    is_release = self.params.get_bool("IsReleaseBranch")

    if CI is None:
      # wait for one pandaState and one CAN packet
      print("Waiting for CAN messages...")
      while True:
        can = messaging.recv_one_retry(self.can_sock)
        if len(can.can) > 0:
          break

      alpha_long_allowed = self.params.get_bool("AlphaLongitudinalEnabled")
      num_pandas = len(messaging.recv_one_retry(self.sm.sock['pandaStates']).pandaStates)

      cached_params = None
      cached_params_raw = self.params.get("CarParamsCache")
      if cached_params_raw is not None:
        with car.CarParams.from_bytes(cached_params_raw) as _cached_params:
          cached_params = _cached_params

      self.CI = get_car(*self.can_callbacks, obd_callback(self.params), alpha_long_allowed, is_release, cached_params, num_pandas=num_pandas)
      self.RI = interfaces[self.CI.CP.carFingerprint].RadarInterface(self.CI.CP)
      self.CP = self.CI.CP

      # continue onto next fingerprinting step in pandad
      self.params.put_bool("FirmwareQueryDone", True, block=True)
    else:
      assert RI is not None
      self.CI, self.CP = CI, CI.CP
      self.RI = RI

    # mads2pnw: alternativeExperience was hardcoded to 0 here, which meant NO alternative-experience
    # bit could ever reach the panda. It is now computed once, at car-init, from the capability view
    # + the driver toggle. IMPORTANT: pandad pushes this value to the panda (USB 0xdf) and the panda
    # latches the MADS bits into its state machine only when the safety mode is (re)set, so the
    # toggle is BOOT-TIME, not live -- flipping it mid-drive changes nothing until the next reboot.
    # selfdrived cross-checks pandaState.alternativeExperience against this value and raises
    # controlsMismatch if they ever disagree.
    self.CP.alternativeExperience = self._alternative_experience()
    openpilot_enabled_toggle = self.params.get_bool("OpenpilotEnabledToggle")
    controller_available = self.CI.CC is not None and openpilot_enabled_toggle and not self.CP.dashcamOnly
    self.CP.passive = not controller_available or self.CP.dashcamOnly
    if self.CP.passive:
      safety_config = structs.CarParams.SafetyConfig()
      safety_config.safetyModel = structs.CarParams.SafetyModel.noOutput
      self.CP.safetyConfigs = [safety_config]

    if self.CP.secOcRequired:
      # Copy user key if available
      try:
        with open("/cache/params/SecOCKey") as f:
          user_key = f.readline().strip()
          if len(user_key) == 32:
            self.params.put("SecOCKey", user_key, block=True)
      except Exception:
        pass

      secoc_key = self.params.get("SecOCKey")
      if secoc_key is not None:
        saved_secoc_key = bytes.fromhex(secoc_key.strip())
        if len(saved_secoc_key) == 16:
          self.CP.secOcKeyAvailable = True
          self.CI.CS.secoc_key = saved_secoc_key
          if controller_available:
            self.CI.CC.secoc_key = saved_secoc_key
        else:
          cloudlog.warning("Saved SecOC key is invalid")

    # calswap2pnw: force a full recalibration when the device is moved to a DIFFERENT car (driver
    # report 2026-07-13: the truck drove weird after a Tesla->Lightning swap until a manual Reset
    # Calibration). MUST run BEFORE the CarParams put below: calibrationd / paramsd / torqued block
    # on CarParams, so clearing the learned params here means they unblock and read the fresh (clean)
    # state with NO restart — race-free. Mirrors the manual Reset button exactly.
    self._maybe_reset_calibration_on_car_change()

    # Write CarParams for controls and radard (current session — may be MOCK, which just runs passive)
    cp_bytes = self.CP.to_bytes()
    self.params.put("CarParams", cp_bytes, block=True)

    # fingerprint2pnw (re-port of the testing-era fingerprint2xnor fix): a MOCK fingerprint is a
    # flaky / no-car read (e.g. the FW query racing a transitional boot while the car wakes). On this
    # shared Tesla+Lightning device BOTH cars are supported, so MOCK is never a genuine "unsupported
    # car" — and letting it overwrite the persistent/cache CarParams makes the OFFROAD UI show
    # "dashcam" (cached MOCK has dashcamOnly) and strips the FW cache the next boot relies on
    # (happened 2026-07-10 right after a deploy reboot). Never persist MOCK over a previously-good
    # fingerprint; a real fingerprint updates everything normally.
    if self.CP.brand != "mock":
      # Write previous route's CarParams (only when we have a real new fingerprint)
      prev_cp = self.params.get("CarParamsPersistent")
      if prev_cp is not None:
        self.params.put("CarParamsPrevRoute", prev_cp, block=True)
      self.params.put("CarParamsPersistent", cp_bytes, block=True)
      # fpcache2pnw (2026-07-11 poisoned-cache incident): a fixed-source fingerprint (the fleet-VIN
      # fallback) means the FW set we hold ALREADY failed match_fw_to_car — that's the only way the
      # fallback fires. Caching it poisons the fast-path: a sleepy-bus 10-entry FW set was cached
      # under a Lightning label, every later card restart re-failed the match on it, and the fleet
      # fallback is gated `and not cached` (device-swap guard) -> the whole session fell to
      # MOCK/dashcam even with the truck fully on. Only cache FW/CAN-matched fingerprints;
      # CarParamsPersistent (UI/display) still updates above.
      if self.CP.fingerprintSource != structs.CarParams.FingerprintSource.fixed:
        self.params.put("CarParamsCache", cp_bytes, block=True)

    self.v_cruise_helper = VCruiseHelper(self.CP)

    # accdroplog2pnw: LOGGING ONLY -- one ces_events record per stock-ACC state change (accdrop_pnw.py).
    # Built only where PnwVehicle lists messages to watch (today the Lightning; the Tesla gets None).
    self._accdrop = None
    self._accdrop_sends: list = []
    self._accdrop_err = 0
    try:
      _veh = PnwVehicle(self.CP)
      if _veh.acc_drop_status_msgs:
        from openpilot.selfdrive.car.accdrop_pnw import AccDropLogger
        self._accdrop = AccDropLogger(self.CI.can_parsers, _veh.acc_drop_status_msgs, _veh.acc_drop_trace, self.CI.CC,
                                      rocker=_veh.wheel_rocker)
    except Exception:
      cloudlog.exception("accdroplog2pnw: logger construction FAILED -- ACC dropouts on this drive will NOT be explained")

    # pscmlimlog2pnw: LOGGING ONLY -- one ces_events record per change of the PSCM's lateral-limit report (pscmlim_pnw.py).
    self._pscmlim = self._pscm_limit_logger()
    self._pscmlim_err = 0
    self._dial_gap = PnwVehicle(self.CP).dial_gap       # tesladial2pnw: only this car's gap_setting goes into carStatePnw
    self._cspnw_err = 0   # pscmtakecontrol2pnw: carStatePnw send failures (its own counter, so neither log hides the other)

    # teslastalk2pnw: LOGGING ONLY -- one ces_events record per change of the Raven's EPS-refusal verdict (epsref_pnw.py).
    # The verdict itself (and the alert) is opendbc carstate's; this only records it.
    self._epsref = None
    self._epsref_err = 0
    try:
      if PnwVehicle(self.CP).eps_refusal_alert:
        from openpilot.selfdrive.car.epsref_pnw import EpsRefusalLogger
        self._epsref = EpsRefusalLogger()
    except Exception:
      cloudlog.exception("teslastalk2pnw: EPS-refusal logger construction FAILED -- refusals on this drive will NOT be logged")

    # gearparkcan2pnw: on a car whose gear decodes `unknown` until its frame arrives, let GearPark confirm
    # Park from the gear message's own parser when another bus makes canValid False (selfdrive/car/gear_park.py).
    try:
      _veh = PnwVehicle(self.CP)
      if _veh.gear_unknown_until_seen:
        self._gear_park.attach_gear_source(self.CI.can_parsers[_veh.gear_source_bus])
    except Exception:
      cloudlog.exception("gearparkcan2pnw: gear source not attached -- Park needs valid CAN, so a quiet-CAN charge keeps recording")

    self.is_metric = self.params.get_bool("IsMetric")
    self.initial_cruise_speed = self.params.get("InitialCruiseSpeedKph", return_default=True)

    # card is driven by can recv, expected at 100Hz
    self.rk = Ratekeeper(100, print_delay_threshold=None)

  def _alternative_experience(self) -> int:
    """mads2pnw: the alternative_experience bitfield handed to the panda.

    Starts at 0 (upstream behaviour, and what this returned before mads2pnw -- it was hardcoded).
    The only bits this fork ever sets are the MADS ones, and they require ALL of:

      * PnwVehicle says this car has the mads_lateral capability (today: the F-150 Lightning --
        it runs stock ACC, so steering is all openpilot does for it and a brake tap takes away
        everything -- and, since teslamads2pnw, the Tesla Raven's internal panda). Capability view,
        never a fingerprint test in feature code.
      * PandaMadsSafety says the panda CURRENTLY FLASHED carries the controls_allowed_lateral
        safety build. Default OFF, set by hand as part of the flash procedure -- there is no
        honest runtime probe (docs/pnw/MADS2PNW.md explains why). Without it we send 0, i.e. the
        stock panda contract, so a stock panda and openpilot never disagree.

    Polarity, deliberately inverted (same idiom as DisableLaneCentering / NoFordAngleSteering):
      DisengageOnBrake OFF (the shipping default) -> REMAIN_ACTIVE: neither policy bit is set, so
        the panda keeps controls_allowed_lateral latched through a brake press while still
        clearing controls_allowed. This is the behaviour the owner asked for.
      DisengageOnBrake ON -> DISENGAGE: the panda drops lateral on the brake rising edge, i.e.
        stock behaviour.
    PAUSE exists in the safety code and is deliberately NOT exposed.
    """
    alt_exp = ALTERNATIVE_EXPERIENCE.DEFAULT

    if not PnwVehicle(self.CP).mads_lateral:
      return alt_exp
    if not self.params.get_bool("PandaMadsSafety"):
      return alt_exp

    alt_exp |= ALTERNATIVE_EXPERIENCE.ENABLE_MADS
    if self.params.get_bool("DisengageOnBrake"):
      alt_exp |= ALTERNATIVE_EXPERIENCE.MADS_DISENGAGE_LATERAL_ON_BRAKE

    return alt_exp

  def _maybe_reset_calibration_on_car_change(self) -> None:
    """calswap2pnw: if this real fingerprint differs from the car the current calibration belongs to,
    clear the learned car-specific params so openpilot recalibrates cleanly on the new car. Also
    records the current car tag (seeds it on first boot without resetting). Fully defensive — a
    param hiccup here must never break card startup.

    oplongpersist2pnw (req 3b): the SAME car-change event also resets op-long (AlphaLongitudinalEnabled)
    to stock ACC for the newly-swapped car, UNLESS that car's op-long is NATIVE (the Tesla — never
    touched, never cycled; op-long isn't a per-session opt-in there in the first place). This pairs
    with req 3a (system/manager/manager.py no longer force-resets AlphaLongitudinalEnabled on every
    boot): op-long now persists across a SAME-car reboot, so a real car swap is the only remaining
    reset trigger, and it must land here (the one place that already reliably detects a swap) rather
    than at every boot.

    Fix 1 (Fable, MEDIUM): the op-long reset runs under car_swapped_for_oplong(), DECOUPLED from the
    calibration wipe's car_changed_for_recal() gate — the op-long test is deliberately BROADER, it
    does NOT exclude a fixed-source (fleet-VIN) fingerprint. The calibration wipe stays fp_fixed-
    excluded (destructive; a flaky fingerprint must never wipe a good calibration — poisoned-cache
    incident), but op-long reset is the FAIL-SAFE direction (worst case the driver re-enables it), so
    it must still fire on a swap detected only via the unreliable VIN fallback — otherwise a sleepy-
    bus power-up right after a Tesla->Lightning swap (only a VIN read resolves -> fp_fixed=True ->
    car_changed_for_recal() is False) would leave the Lightning driving op-long ON on the Tesla's
    stale calibration, defeating this feature. See car_swapped_for_oplong()'s docstring for the full
    rationale. Convergence still holds even though CalibrationCar is NOT updated under fp_fixed (that
    stays not-fp_fixed-gated below): after the OnroadCycleRequested cycle re-fingerprints, the new
    session's self.CP.openpilotLongitudinalControl reads False (get_car() now sees the just-written
    AlphaLongitudinalEnabled=False) regardless of whether that re-fingerprint again resolves fixed —
    the `and self.CP.openpilotLongitudinalControl` gate below is then False on the second pass, so no
    second cycle fires even if car_swapped_for_oplong() itself would still evaluate True (stored tag
    unchanged under fp_fixed).

    Ordering trap this must solve: self.CP was already fixed at fingerprint time — get_car() in
    __init__ (called BEFORE this method) reads the PERSISTED AlphaLongitudinalEnabled and bakes it
    into self.CP.openpilotLongitudinalControl for this whole process lifetime. So if a Lightning was
    left with op-long ON and the device is then swapped onto it, self.CP.openpilotLongitudinalControl
    is ALREADY True for THIS session's card process — merely writing the param False here would only
    take effect NEXT boot, leaving op-long ON on the freshly-swapped (and freshly-uncalibrated) car
    for the whole current drive. Fix: mirror developer.py::_on_alpha_long_enabled's own mechanism —
    set OnroadCycleRequested=True alongside the param write. hardwared.py
    (system/hardware/hardwared.py) consumes it: OnroadCycleRequested forces not_onroad_cycle=False for
    ONROAD_CYCLE_TIME, which drops should_start and cycles deviceState.started, so manager_thread's
    ensure_running() restarts the ONROAD process set (including this card process) and it re-runs
    get_car() against the now-False param — all within the SAME power-up, no reboot needed. No
    re-trigger loop: see the Fix 1 convergence note above (holds whether or not CalibrationCar itself
    got updated on this pass). Only cycle when op-long was ACTUALLY on for the new car
    (self.CP.openpilotLongitudinalControl) — a swap onto an already-stock-ACC car needs no reload.

    Finding 4 (INFO/future, no code change): if the fleet ever gains a SECOND native-op-long car
    (op_long_native True on both old and new), `not PnwVehicle(self.CP).op_long_native` still
    correctly skips the reset for it — but if a future native car's swap partner is non-native, the
    non-native side's swap-in still cycles it (wasteful, not wrong: it's a real reset, not a loop).
    See also the INFO note at the `needs_reset` line below re: a hypothetical future non-Tesla native
    car under persistent fp_fixed.

    Fix B (Gemini F2, SHOULD-FIX, review pass 3): a failed reset must not be a PERMANENT skip. If the
    AlphaLongitudinalEnabled write itself raises, `oplong_reset_ok` (set just below) goes False,
    which gates the CalibrationCar advance at the bottom of this method — CalibrationCar stays stale,
    so the NEXT boot re-detects this same "swap" (car_swapped_for_oplong is still stored != cur) and
    retries both the calibration wipe (idempotent/harmless if already wiped) and the op-long reset,
    converging once the write actually succeeds. Without this, a raised write would still let
    CalibrationCar advance normally, permanently hiding the swap from car_swapped_for_oplong() and
    leaving the swapped car driving op-long ON forever with no retry path (fail-UNSAFE). A failure in
    the SEPARATE OnroadCycleRequested write does NOT set the flag — AlphaLongitudinalEnabled is
    already durably False by then, so the next boot is safe regardless and a retry would just be an
    unneeded extra recalibration.

    Fully defensive throughout — a param hiccup must never break card startup; the op-long branch
    logs (Fix 2, Fable LOW) instead of silently swallowing, since unlike the calibration cleanup
    (best-effort, no safety property), a lost op-long reset silently keeps op-long ON on a
    freshly-swapped car — see the except block below for the partial-failure mode this covers."""
    cur_car = str(getattr(self.CP, 'carFingerprint', '') or '')
    fp_fixed = self.CP.fingerprintSource == structs.CarParams.FingerprintSource.fixed
    brand = str(self.CP.brand or '')
    try:
      stored = self.params.get("CalibrationCar")
      stored_car = stored.decode() if isinstance(stored, bytes) else (stored or "")
    except Exception:
      cloudlog.exception("card: failed to read CalibrationCar -- a car swap is not detected on this start")
      stored_car = ""

    if car_changed_for_recal(stored_car, cur_car, brand, fp_fixed):
      cloudlog.warning(f"card: car changed {stored_car!r} -> {cur_car!r} — forcing recalibration")
      for k in _CALIBRATION_PARAMS:
        try:
          self.params.remove(k)
        except Exception:
          cloudlog.exception(f"card: failed to clear {k} on car change -- the new car starts with the old car's value")

    # oplongpersist2pnw (req 3b, Fix 1): separate, broader swap test — see the docstring above.
    # Fix B (Gemini F2, SHOULD-FIX, review pass 3): oplong_reset_ok tracks whether a NEEDED reset
    # actually landed. Default True: either no reset was needed at all (no swap detected, the new
    # car is native, or op-long was already off for it), or the reset was attempted and its
    # load-bearing write succeeded. Only the DETERMINE-AND-WRITE-AlphaLongitudinalEnabled step
    # (constructing PnwVehicle, reading the capability, and the param write itself) sets it False on
    # failure — a failure in the SEPARATE OnroadCycleRequested write does NOT, because
    # AlphaLongitudinalEnabled is already durably False by that point, so the next boot fingerprints
    # with op-long OFF regardless (safe) and does not need a retry. See the CalibrationCar gate below
    # for why this flag exists: without it, a raised AlphaLongitudinalEnabled write would still let
    # CalibrationCar advance (its own gate is unrelated), so stored_car would flip to cur_car and
    # car_swapped_for_oplong() would never see this swap again — the reset would be silently skipped
    # FOREVER, leaving the swapped car driving op-long ON permanently (fail-UNSAFE, not fail-safe).
    oplong_reset_ok = True
    if car_swapped_for_oplong(stored_car, cur_car, brand):
      try:
        # INFO (Gemini, review pass 3, no code change): a future radar-equipped Ford would get
        # openpilotLongitudinalControl=True unconditionally while op_long_native stays tesla-only
        # (pnw_vehicle.py) -- that car would then cycle-loop under a persistent fp_fixed swap. Not in
        # today's fleet; if the fleet grows, op_long_native should mean "op-long not alpha-param-
        # gated" rather than brand == "tesla".
        needs_reset = not PnwVehicle(self.CP).op_long_native and self.CP.openpilotLongitudinalControl
        if needs_reset:
          cloudlog.warning("card: car changed with op-long ON — resetting to stock ACC + requesting onroad cycle")
          self.params.put_bool("AlphaLongitudinalEnabled", False, block=True)
      except Exception:
        # Fix 2 (Fable LOW): logged, not silently swallowed — this guards the whole safety behavior,
        # unlike the sibling calibration-cleanup excepts above (best-effort cleanup only).
        oplong_reset_ok = False
        cloudlog.exception("card: failed to reset AlphaLongitudinalEnabled on car change — will retry next boot")
      else:
        if needs_reset:
          try:
            self.params.put_bool("OnroadCycleRequested", True, block=True)
          except Exception:
            # AlphaLongitudinalEnabled already landed False above -- next boot is safe regardless
            # (Fix B note above), so this does NOT flip oplong_reset_ok / block CalibrationCar.
            # Partial-failure mode: op-long stays ON for THIS session only (self.CP was already
            # baked at fingerprint time) and self-heals next boot when get_car() re-reads the now-
            # False param — acceptable, and now at least logged instead of silent.
            cloudlog.exception("card: failed to request OnroadCycleRequested on car change")

    # oplongpersist2pnw / calswap2pnw: tag the car this calibration now belongs to — but only on a
    # real, reliable fingerprint, only when it changed (avoids churning the param every boot), AND
    # only when a needed op-long reset actually landed (Fix B — see oplong_reset_ok above). First
    # boot: stored empty -> no reset above, just record the current car so the NEXT swap is detected.
    #
    # ACCEPT (Fable Finding 2 / Gemini Finding 3, review pass 3, deliberately NOT fixed): under
    # recurring sleepy-bus fp_fixed boots, CalibrationCar never advances either (its own `not
    # fp_fixed` gate, independent of oplong_reset_ok), so op-long re-resets on every such boot if the
    # driver had re-enabled it. This is FAIL-SAFE and bounded (a real reset each time, not a runaway
    # loop), consistent with this design's stated trade-off (op-long reset intentionally trusts the
    # unreliable VIN fallback less than "leave it alone" would) — left as-is on purpose. If a future
    # report says "op-long keeps turning itself off", this accepted trade-off is why.
    if brand != "mock" and cur_car and not fp_fixed and stored_car != cur_car and oplong_reset_ok:
      try:
        self.params.put("CalibrationCar", cur_car)
      except Exception:
        cloudlog.exception("card: failed to record CalibrationCar -- a car swap is detected again next boot")

  def state_update(self) -> tuple[car.CarState, structs.RadarDataT | None]:
    """carState update loop, driven by can"""

    can_strs = messaging.drain_sock_raw(self.can_sock, wait_for_one=True)
    can_list = can_capnp_to_list(can_strs)

    # Update carState from CAN
    CS = self.CI.update(can_list)

    # Update radar tracks from CAN
    RD: structs.RadarDataT | None = self.RI.update(can_list)

    self.sm.update(0)

    can_rcv_valid = len(can_strs) > 0

    # Check for CAN timeout
    if not can_rcv_valid:
      self.can_rcv_cum_timeout_counter += 1

    if can_rcv_valid and REPLAY:
      self.can_log_mono_time = messaging.log_from_bytes(can_strs[0]).logMonoTime

    self.v_cruise_helper.update_v_cruise(CS, self.sm['carControl'].enabled, self.is_metric)
    if self.sm['carControl'].enabled and not self.CC_prev.enabled:
      # Use CarState w/ buttons from the step selfdrived enables on
      self.v_cruise_helper.initialize_v_cruise(self.CS_prev, self.initial_cruise_speed)

    # TODO: mirror the carState.cruiseState struct?
    CS.vCruise = float(self.v_cruise_helper.v_cruise_kph)
    CS.vCruiseCluster = float(self.v_cruise_helper.v_cruise_cluster_kph)

    return CS, RD

  def state_publish(self, CS: car.CarState, RD: structs.RadarDataT | None):
    """carState and carParams publish loop"""

    # carParams - logged every 50 seconds (> 1 per segment)
    if self.sm.frame % int(50. / DT_CTRL) == 0:
      cp_send = messaging.new_message('carParams')
      cp_send.valid = True
      cp_send.carParams = self.CP
      self.pm.send('carParams', cp_send)

    # publish new carOutput
    co_send = messaging.new_message('carOutput')
    co_send.valid = self.sm.all_checks(['carControl'])
    co_send.carOutput.actuatorsOutput = self.last_actuators_output
    self.pm.send('carOutput', co_send)

    # kick off controlsd step while we actuate the latest carControl packet
    cs_send = messaging.new_message('carState')
    cs_send.valid = CS.canValid
    cs_send.carState = CS
    cs_send.carState.canErrorCounter = self.can_rcv_cum_timeout_counter
    cs_send.carState.cumLagMs = -self.rk.remaining * 1000.
    self.pm.send('carState', cs_send)

    # uploadgate2pnw: publish "gear is in Park" as a tiny CHANGE-ONLY param so background processes
    # (uploader) can gate on it WITHOUT subscribing to the 100 Hz carState stream (lesson 2026-07-13:
    # extra msgq readers in the uploader caused a commIssue cascade). ~2-4 writes per drive.
    # Car-agnostic (gearShifter is a standard CarState field on every brand).
    # parknorec2pnw: only a VALID read may SET it, but a decoded non-Park gear CLEARS it even on invalid
    # CAN -- GearPark now stops loggerd, so it must never stay True into a drive. gearparkcan2pnw: on a
    # gear_unknown_until_seen car a valid gear-source parser may stand in for canValid when setting it.
    # Rules + why in selfdrive/car/gear_park.py.
    gear_park = self._gear_park.update(CS.gearShifter, CS.canValid, time.monotonic())
    if gear_park is not None:
      self.params.put_bool("GearPark", gear_park)

    if RD is not None:
      tracks_msg = messaging.new_message('radarTracks')
      # only CAN errors are invalid like carState, selfdrived handles the radar's own errors
      tracks_msg.valid = not RD.errors.canError
      tracks_msg.radarTracks = RD
      self.pm.send('radarTracks', tracks_msg)

  def controls_update(self, CS: car.CarState, CC: car.CarControl):
    """control update loop, driven by carControl"""

    if not self.initialized_prev:
      # Initialize CarInterface, once controls are ready
      # TODO: this can make us miss at least a few cycles when doing an ECU knockout
      self.CI.init(self.CP, *self.can_callbacks)
      # signal pandad to switch to car safety mode
      self.params.put_bool("ControlsReady", True)

    if self.sm.all_alive(['carControl']):
      # send car controls over can
      now_nanos = self.can_log_mono_time if REPLAY else int(time.monotonic() * 1e9)
      self.last_actuators_output, can_sends = self.CI.apply(CC, now_nanos)
      self.pm.send('sendcan', can_list_to_can_capnp(can_sends, msgtype='sendcan', valid=CS.canValid))
      self._accdrop_sends = can_sends  # accdroplog2pnw: read (never modified) by the logger in step()

      self.CC_prev = CC

  def step(self):
    CS, RD = self.state_update()

    self.state_publish(CS, RD)

    initialized = (not any(e.name == EventName.selfdriveInitializing for e in self.sm['onroadEvents']) and
                   self.sm.seen['onroadEvents'])
    if not self.CP.passive and initialized:
      self.controls_update(CS, self.sm['carControl'])

    self.initialized_prev = initialized
    self.CS_prev = CS

    # accdroplog2pnw: after sendcan went out, so logging can never delay actuation this tick
    if self._accdrop is not None:
      try:
        self._accdrop.update(CS, self.sm, self._accdrop_sends, time.monotonic())
      except Exception:
        self._accdrop_err += 1
        if self._accdrop_err == 1 or self._accdrop_err % 6000 == 0:
          cloudlog.exception(f"accdroplog2pnw: update FAILED ({self._accdrop_err} ticks) -- ACC dropout logging is DARK")
      self._accdrop_sends = []

    # pscmlimlog2pnw: also after sendcan. None on every car PnwVehicle names no message for (the Tesla).
    # carStatePnw goes out on every car: it also has the fork's facts of the Tesla and of the other Fords.
    self._send_car_state_pnw(CS, self._pscmlim is not None and self._log_pscm_limit(CS))

    # teslastalk2pnw: after sendcan, like the loggers above. None on every car but the Raven.
    if self._epsref is not None:
      try:
        _cs = self.CI.CS
        self._epsref.update(_cs.eps_refused, _cs.eac_status_raw, _cs.eac_error_raw, self.sm['carControl'], CS)
      except Exception:
        self._epsref_err += 1
        if self._epsref_err == 1 or self._epsref_err % 6000 == 0:
          cloudlog.exception(f"teslastalk2pnw: EPS-refusal logging FAILED ({self._epsref_err} ticks) -- refusals are DARK in ces_events")

  def _pscm_limit_logger(self):
    """pscmlimlog2pnw: the PSCM lateral-limit logger, or None where PnwVehicle names no message (every car but the
    Lightning). A construction failure is logged and leaves the logger off; it never stops card."""
    try:
      report = PnwVehicle(self.CP).pscm_limit_report
      if not report:
        return None
      from openpilot.selfdrive.car.pscmlim_pnw import PscmLimitLogger
      return PscmLimitLogger(self.CI.can_parsers, report, self.CI.CC)
    except Exception:
      cloudlog.exception("pscmlimlog2pnw: logger construction FAILED -- PSCM lateral-limit reports on this drive will NOT be logged")
      return None

  def _send_car_state_pnw(self, CS, fresh: bool) -> None:
    """The fork's own car facts, beside carState, every tick on every car (upstream's CarState has no fields for them).
    valid is False when carState is not valid. The values come from opendbc's CarState object; a car that does not decode one
    has the default of CarStateBase (unavailable / unknown / NaN).
    pscmtakecontrol2pnw: pscmLatCtlLimSeen is False when the decode did not run this tick (fresh False) or there is no
    logger, so a stale or frozen value is never published as live (Carbon 0149c694 #4), and the other fields do not depend
    on it; selfdrived needs both and logs it."""
    try:
      msg = messaging.new_message('carStatePnw', valid=CS.canValid)
      val = self._pscmlim.value if fresh else None
      msg.carStatePnw.pscmLatCtlLimSeen = val is not None
      msg.carStatePnw.pscmLatCtlLim = 0 if val is None else val
      msg.carStatePnw.fordLeadDist = self.CI.CS.lead_object_dist   # autostart2pnw
      msg.carStatePnw.fordObstacle = self.CI.CS.lead_obstacle
      msg.carStatePnw.frontSonar = self.CI.CS.front_sonar   # usshold3pnw
      msg.carStatePnw.teslaAutopilot = self.CI.CS.tesla_autopilot   # fsdguard2pnw
      msg.carStatePnw.speedClusterUnit = self.CI.CS.speed_cluster_unit   # truckdecode2pnw
      msg.carStatePnw.speedLimitSign = self.CI.CS.speed_limit_sign   # fordtsr2pnw
      msg.carStatePnw.speedLimitSignStatus = self.CI.CS.speed_limit_sign_status
      msg.carStatePnw.gapSetting = (self.CI.CS.gap_setting or 0) if self._dial_gap else 0   # tesladial2pnw. The Lightning's gap is in FordLatStatus
      self.pm.send('carStatePnw', msg)
    except Exception:
      # never into card; selfdrived logs the dead service too (its Take Control check goes dark)
      self._cspnw_err += 1
      if self._cspnw_err == 1 or self._cspnw_err % 6000 == 0:
        cloudlog.exception(f"pscmtakecontrol2pnw: carStatePnw send FAILED ({self._cspnw_err} ticks) -- PSCM-limit Take Control, " +
                         "auto start, the FSD guard, the sign speed limit, the distance dial and the front sensors are DARK")

  def _log_pscm_limit(self, CS) -> bool:
    """pscmlimlog2pnw: one logger tick; True if it ran. An exception is logged (first, then every 6000 ticks) and never
    escapes into card."""
    try:
      self._pscmlim.update(CS, self.sm['carControl'], time.monotonic())
      return True
    except Exception:
      self._pscmlim_err += 1
      if self._pscmlim_err == 1 or self._pscmlim_err % 6000 == 0:
        cloudlog.exception(f"pscmlimlog2pnw: update FAILED ({self._pscmlim_err} ticks) -- PSCM lateral-limit logging is DARK")
      return False

  def params_thread(self, evt):
    while not evt.is_set():
      self.is_metric = self.params.get_bool("IsMetric")
      self.initial_cruise_speed = self.params.get("InitialCruiseSpeedKph", return_default=True)
      time.sleep(0.1)

  def card_thread(self):
    e = threading.Event()
    t = threading.Thread(target=self.params_thread, args=(e, ))
    try:
      t.start()
      while True:
        self.step()
        self.rk.monitor_time()
    finally:
      e.set()
      t.join()


def main():
  # pnw: a card crash is otherwise invisible (manager discards child stderr and does not
  # restart crashed processes) — record any fatal exception to swaglog before dying.
  try:
    config_realtime_process(4, Priority.CTRL_HIGH)
    Car().card_thread()
  except Exception:
    cloudlog.exception("card: fatal crash")
    raise


if __name__ == "__main__":
  main()
