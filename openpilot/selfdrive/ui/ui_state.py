import numpy as np
import time
import threading
from collections.abc import Callable
from enum import Enum
from openpilot.cereal import messaging, log
from opendbc.car.structs import car
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params
from openpilot.common.realtime import drop_realtime
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.pnw_vehicle import PnwVehicle
from openpilot.selfdrive.ui.lib.in_control import LAST_STATE_COUNTS, in_control
from openpilot.selfdrive.ui.lib.prime_state import PrimeState
from openpilot.selfdrive.ui.lib.notifications import Notifications
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.helper_cores import use_helper_cores
from openpilot.common.hardware import HARDWARE, PC
from openpilot.common.hardware.usb import cable_connected, get_usb_state, is_chestnut_usb_id, usb_host_connected
from openpilot.selfdrive.modeld.helpers import chestnut_compiled
from openpilot.selfdrive.selfdrived.alertmanager import OFFROAD_ALERTS

BACKLIGHT_OFFROAD = 65 if HARDWARE.get_device_type() == "mici" else 50
BACKLIGHT_MIN = 30  # the lowest backlight the display shows properly
# auto brightness goes below the backlight's floor by dimming the UI, down to 40% black
BRIGHTNESS_MIN = BACKLIGHT_MIN * 0.6 if HARDWARE.get_device_type() == "mici" else BACKLIGHT_MIN
PARAM_UPDATE_TIME = 1 / 5.0


class UIStatus(Enum):
  DISENGAGED = "disengaged"
  ENGAGED = "engaged"
  OVERRIDE = "override"


class ChestnutState(Enum):
  DISCONNECTED = "disconnected"
  UNCOMPILED = "uncompiled"
  READY = "ready"
  LOADING = "loading"
  ACTIVE = "active"
  FAILED = "failed"


class UIState:
  _instance: 'UIState | None' = None

  def __new__(cls):
    if cls._instance is None:
      cls._instance = super().__new__(cls)
      cls._instance._initialize()
    return cls._instance

  def _initialize(self):
    self.params = Params()
    self.sm = messaging.SubMaster(
      [
        "modelV2",
        "controlsState",
        "onroadEvents",
        "extrinsicsCalibration",
        "radarState",
        "radarStatePnw",  # radarvision2pnw: debounced vision-only state for the lower-right box
        "deviceState",
        "pandaStates",
        "carParams",
        "driverMonitoringState",
        "carState",
        "driverStateV2",
        "narrowRoadCameraState",
        "wideRoadCameraState",
        "managerState",
        "selfdriveState",
        "longitudinalPlan",
        "gpsLocationExternal",
        "gpsLocation",
        "navInstruction",
        "carOutput",
        "carControl",
        "vehicleParameters",
        "testJoystick",
        "rawAudioData",
        "mapdOut",  # mapd2pnw: official mapd OSM speed limits + road name for the on-road display/warning
        "madsState",  # madsop2pnw: MADS is holding lateral alone -- must not paint "disengaged"
        "selfdriveStatePnw",  # port0113: experimentalMode, which upstream's selfdriveState has only as a deprecated field
        "customReserved6",  # jlball2pnw: the big model's confidence for the ball. Not there with Jetlink disabled, nothing checks that it is alive
      ]
    )

    self.prime_state = PrimeState()
    self.notifications = Notifications()

    # UI Status tracking
    self.status: UIStatus = UIStatus.DISENGAGED
    self._started_frame: int = 0
    self.started_time: float = 0.0
    self._engaged_prev: bool = False
    self._started_prev: bool = False

    # Core state variables
    self.is_metric: bool = self.params.get_bool("IsMetric")
    self.initial_cruise_speed: int = self.params.get("InitialCruiseSpeedKph", return_default=True)
    self.show_speed_limit: bool = not self.params.get_bool("NoSpeedLimitDisplay")  # mapd2xnor / toggles-invert2pnw (opt-out, default OFF = shown)
    self.show_road_name: bool = self.params.get_bool("ShowRoadName")      # mapd2xnor
    self.is_release = self.params.get_bool("IsReleaseBranch")
    self.always_on_dm: bool = self.params.get_bool("AlwaysOnDM")
    self.navigation_enabled: bool = self.params.get_bool("NavigationEnabled")
    self.nav_destination_set: bool = self.params.get("NavDestination") is not None
    self.chestnut_present: bool = False
    self.chestnut_compiled: bool = chestnut_compiled()
    self.chestnut_active: bool | None = None
    self.chestnut_loading: bool = False
    self.chestnut_alert: bool = False
    self.usb_connected: bool = False
    self.usb_connected_ts: float | None = None
    self.usb_disconnected_ts: float | None = None
    self.usb_unknown: bool = False
    self.chestnut_state = ChestnutState.DISCONNECTED
    self.started: bool = False
    self.ignition: bool = False
    self.recording_audio: bool = False
    self.panda_type: log.PandaState.PandaType = log.PandaState.PandaType.unknown
    self.personality: log.LongitudinalPersonality = log.LongitudinalPersonality.standard
    self.has_longitudinal_control: bool = False
    self.personality_param: int = log.LongitudinalPersonality.standard
    self.is_body: bool | None = False
    # oplongexp2pnw (F5): PnwVehicle(CP).op_long_native computed ONCE here (update_params, ~5 Hz max)
    # and cached -- callers that need it per-tap/per-frame (e.g. exp_button.py's mouse-release
    # handler) should read this instead of constructing a fresh PnwVehicle() themselves, which does
    # file I/O (curve.json/rain.json) on every construction.
    self.op_long_native: bool = False
    self._caps_cp_bytes: bytes | None = None   # the CarParams that the two capabilities here were made from
    self.icbm_display_ceiling: bool = False   # uimax2pnw: PnwVehicle capability, set in update_params
    self.CP: car.CarParams | None = None
    self.light_sensor: float = -1.0

    self._params_thread: threading.Thread | None = None

    # Callbacks
    self._offroad_transition_callbacks: list[Callable[[], None]] = []
    self._engaged_transition_callbacks: list[Callable[[], None]] = []
    self._on_body_changed_callbacks: list[Callable[[], None]] = []

  def add_offroad_transition_callback(self, callback: Callable[[], None]):
    self._offroad_transition_callbacks.append(callback)

  def add_engaged_transition_callback(self, callback: Callable[[], None]):
    self._engaged_transition_callbacks.append(callback)

  def add_on_body_changed_callbacks(self, callback: Callable[[], None]):
    self._on_body_changed_callbacks.append(callback)

  @property
  def engaged(self) -> bool:
    return self.started and self.sm["selfdriveState"].enabled

  @property
  def in_control(self) -> bool:
    """engaged, or steering only (MADS): nothing may restart openpilot or the comma now. Not `started`: that needs the ignition line, which
    can flicker while openpilot steers. A selfdrived that is silent (ended, crashed) holds the lock for LAST_STATE_COUNTS, not forever."""
    return in_control(self.sm) and time.monotonic() - self.sm.recv_time["selfdriveState"] < LAST_STATE_COUNTS

  def may_restart(self, what: str) -> bool:
    """asked at the tap or the confirm of a button that restarts, reboots or removes openpilot"""
    if self.in_control:
      cloudlog.warning(f"ui: {what} refused: openpilot or MADS is in control")
    return not self.in_control

  def is_onroad(self) -> bool:
    return self.started

  def is_offroad(self) -> bool:
    return not self.started

  def received_since_started(self, service: str) -> bool:
    return self.sm.recv_frame[service] > self._started_frame

  def update(self) -> None:
    self.prime_state.start()  # start thread after manager forks ui
    self.notifications.start()
    if self._params_thread is None:
      self._params_thread = threading.Thread(target=self._params_refresh_worker, daemon=True)
      self._params_thread.start()

    self.sm.update(0)
    self._update_state()
    self._update_status()
    self._update_chestnut_state()
    device.update()

  def _params_refresh_worker(self):
    use_helper_cores()
    drop_realtime()
    failed = False
    while True:
      try:
        self.update_params()
        failed = False
      except Exception:   # it tries again: a dead thread would keep the settings and the car of now until the UI restarts
        if not failed:
          cloudlog.exception("ui: params not read, the old values stay")
        failed = True
      time.sleep(PARAM_UPDATE_TIME)

  def _update_state(self) -> None:
    # Handle panda states updates
    if self.sm.updated["pandaStates"]:
      panda_states = self.sm["pandaStates"]

      if len(panda_states) > 0:
        # Get panda type from first panda
        self.panda_type = panda_states[0].pandaType
        # Check ignition status across all pandas
        if self.panda_type != log.PandaState.PandaType.unknown:
          self.ignition = any(state.ignitionLine or state.ignitionCan for state in panda_states)
    elif not self.sm.alive["pandaStates"]:
      self.panda_type = log.PandaState.PandaType.unknown

    # Handle wide road camera state updates
    if self.sm.updated["wideRoadCameraState"]:
      cam_state = self.sm["wideRoadCameraState"]
      self.light_sensor = max(100.0 - cam_state.exposureValPercent, 0.0)
    elif not self.sm.alive["wideRoadCameraState"] or not self.sm.valid["wideRoadCameraState"]:
      self.light_sensor = -1

    # Update started state
    self.started = self.sm["deviceState"].started and self.ignition

    # Update body state
    if self.CP is not None and self.is_body != self.CP.notCar:
      self.is_body = self.CP.notCar
      for callback in self._on_body_changed_callbacks:
        callback()

  def _update_status(self) -> None:
    if self.started and self.sm.updated["selfdriveState"]:
      ss = self.sm["selfdriveState"]
      state = ss.state

      # madsop2pnw: openpilot's own engagement is gone but MADS is still steering. Paint the
      # OVERRIDE (grey) state, never DISENGAGED -- a car that is steering itself must never show a
      # UI that says openpilot is off. Guarded on `available` so this is dead code on every car
      # without the flashed MADS panda, and falls through to the stock branch below.
      mads = self.sm["madsState"]
      if mads.available and mads.lateralOnly:
        self.status = UIStatus.OVERRIDE
      elif state in (log.SelfdriveState.OpenpilotState.preEnabled, log.SelfdriveState.OpenpilotState.overriding):
        self.status = UIStatus.OVERRIDE
      else:
        self.status = UIStatus.ENGAGED if ss.enabled else UIStatus.DISENGAGED

    # Check for engagement state changes
    if self.engaged != self._engaged_prev:
      for callback in self._engaged_transition_callbacks:
        callback()
      self._engaged_prev = self.engaged

    # Handle onroad/offroad transition
    if self.started != self._started_prev or self.sm.frame == 1:
      self.status = UIStatus.DISENGAGED
      if self.started:
        self._started_frame = self.sm.frame
        self.started_time = time.monotonic()
        self.chestnut_present = self.sm["deviceState"].chestnutPresent or (self.chestnut_compiled and self.usb_connected and not usb_host_connected())

      for callback in self._offroad_transition_callbacks:
        callback()

      self._started_prev = self.started

  def _update_chestnut_state(self) -> None:
    detected = self.sm["deviceState"].chestnutPresent
    if not self.started:
      self.chestnut_present = detected
      self.chestnut_state = (ChestnutState.FAILED if self.chestnut_alert else
                             ChestnutState.READY if detected and self.chestnut_compiled else
                             ChestnutState.UNCOMPILED if detected else ChestnutState.DISCONNECTED)
      return

    model_seen = self.received_since_started("modelV2")
    if not self.chestnut_present:
      self.chestnut_state = ChestnutState.DISCONNECTED
    elif not self.chestnut_compiled:
      self.chestnut_state = ChestnutState.UNCOMPILED
    elif self.chestnut_loading or not model_seen:
      self.chestnut_state = ChestnutState.LOADING
    elif self.chestnut_state == ChestnutState.FAILED or not detected or (model_seen and (not self.sm.alive["modelV2"] or not self.sm["modelV2"].big)):
      self.chestnut_state = ChestnutState.FAILED
    elif self.chestnut_active is False:
      self.chestnut_state = ChestnutState.FAILED
    else:
      self.chestnut_state = ChestnutState.ACTIVE

  def update_params(self) -> None:
    # For slower operations
    # Update longitudinal control state
    CP_bytes = self.params.get("CarParamsPersistent")
    if CP_bytes is not None:
      CP = messaging.log_from_bytes(CP_bytes, car.CarParams)
      # oplongfix2pnw (docs/pnw/op-long-features.md §6): native op-long (e.g. Tesla) must win
      # regardless of alphaLongitudinalAvailable. The Tesla sets BOTH openpilotLongitudinalControl
      # =True AND alphaLongitudinalAvailable=True unconditionally (opendbc's tesla
      # _get_params_sx), so checking alphaLongitudinalAvailable first (the pre-fix order) wrongly
      # put the Tesla on the alpha branch and made has_longitudinal_control mirror
      # AlphaLongitudinalEnabled -- degrading the exp-button/CES capability (lost forced-Experimental)
      # whenever that param read False. op_long_native is a per-platform constant, not session
      # state, so a bare PnwVehicle(CP) (no live_op_long) is correct here. oplongexp2pnw (F5):
      # cache it on self so other UI code (exp_button.py's per-tap handler) doesn't have to
      # construct its own PnwVehicle() -- that does file I/O (curve.json/rain.json) on every call.
      # Only for a new CarParams: update_params runs 5 times a second.
      if CP_bytes != self._caps_cp_bytes:
        veh = PnwVehicle(CP)
        self.op_long_native = veh.op_long_native
        self.icbm_display_ceiling = veh.icbm_display_ceiling   # uimax2pnw
        self._caps_cp_bytes = CP_bytes
      self.CP = CP   # after its capabilities: PnwVehicle reads files, and the render thread may not see the new car with the old ones
      if self.op_long_native:
        self.has_longitudinal_control = True
      elif self.CP.alphaLongitudinalAvailable:
        self.has_longitudinal_control = self.params.get_bool("AlphaLongitudinalEnabled")
      else:
        self.has_longitudinal_control = self.CP.openpilotLongitudinalControl

    self.show_speed_limit = not self.params.get_bool("NoSpeedLimitDisplay")  # mapd2pnw / toggles-invert2pnw (opt-out, default OFF = shown)
    self.show_road_name = self.params.get_bool("ShowRoadName")      # mapd2pnw
    self.recording_audio = self.params.get_bool("RecordAudio") and self.started
    self.is_metric = self.params.get_bool("IsMetric")
    self.initial_cruise_speed = self.params.get("InitialCruiseSpeedKph", return_default=True)
    self.always_on_dm = self.params.get_bool("AlwaysOnDM")
    self.personality_param = self.params.get("LongitudinalPersonality", return_default=True)
    self.navigation_enabled = self.params.get_bool("NavigationEnabled")
    self.nav_destination_set = self.params.get("NavDestination") is not None
    self.chestnut_active = self.params.get("ChestnutActive")
    self.chestnut_loading = self.params.get_bool("ChestnutLoading")
    self.chestnut_alert = any(self.params.get(k) is not None for k, a in OFFROAD_ALERTS.items() if k.startswith("Offroad_Chestnut") and a["severity"] >= 0)
    now = time.monotonic()
    if cable_connected():
      self.usb_disconnected_ts = None
      if not self.usb_connected:
        self.usb_connected = True
        self.usb_connected_ts = now
        self.usb_unknown = False
      elif self.usb_connected_ts is not None and now - self.usb_connected_ts > 10.:
        self.usb_unknown = not any(is_chestnut_usb_id(d["vendorId"], d["productId"], True) for d in get_usb_state())
        self.usb_connected_ts = None
    elif self.usb_connected:
      if self.usb_disconnected_ts is None:
        self.usb_disconnected_ts = now
      elif now - self.usb_disconnected_ts > PARAM_UPDATE_TIME:
        self.usb_connected = False
        self.usb_connected_ts = None
        self.usb_unknown = False


class Device:
  def __init__(self):
    self._ignition = False
    self._interaction_time: float = -1
    self._override_interactive_timeout: int | None = None
    self._interactive_timeout_callbacks: list[Callable] = []
    self._prev_timed_out = False
    self._awake: bool = True

    self._offroad_brightness: int = BACKLIGHT_OFFROAD
    self._last_brightness: int = 0
    self._brightness_filter = FirstOrderFilter(BACKLIGHT_OFFROAD, 10.00, 1 / gui_app.target_fps)
    self._brightness_thread: threading.Thread | None = None
    self._brightness_event = threading.Event()
    self._brightness_target: int = 0

  @property
  def awake(self) -> bool:
    return self._awake

  def set_override_interactive_timeout(self, timeout: int | None) -> None:
    # Override the interactive timeout duration temporarily
    self._override_interactive_timeout = timeout
    self._reset_interactive_timeout()

  @property
  def interactive_timeout(self) -> int:
    if self._override_interactive_timeout is not None:
      return self._override_interactive_timeout

    ignition_timeout = 10 if gui_app.big_ui() else 5
    return ignition_timeout if ui_state.ignition else 30

  def _reset_interactive_timeout(self) -> None:
    self._interaction_time = time.monotonic() + self.interactive_timeout

  def add_interactive_timeout_callback(self, callback: Callable):
    self._interactive_timeout_callbacks.append(callback)

  def update(self):
    self._start_brightness_thread()  # start thread after manager forks ui

    # do initial reset
    if self._interaction_time <= 0:
      self._reset_interactive_timeout()

    self._update_brightness()
    self._update_wakefulness()

  def _start_brightness_thread(self):
    if self._brightness_thread is None or not self._brightness_thread.is_alive():
      self._brightness_thread = threading.Thread(target=self._brightness_worker, daemon=True)
      self._brightness_thread.start()

  def _brightness_worker(self):
    use_helper_cores()
    drop_realtime()
    while True:
      self._brightness_event.wait()
      self._brightness_event.clear()
      HARDWARE.set_screen_brightness(self._brightness_target)

  def set_offroad_brightness(self, brightness: int | None):
    if brightness is None:
      brightness = BACKLIGHT_OFFROAD
    self._offroad_brightness = min(max(brightness, 0), 100)

  def _update_brightness(self):
    clipped_brightness = self._offroad_brightness

    if ui_state.started and ui_state.light_sensor >= 0:
      clipped_brightness = ui_state.light_sensor

      # CIE 1931 - https://www.photonstophotos.net/GeneralTopics/Exposure/Psychometric_Lightness_and_Gamma.htm
      if clipped_brightness <= 8:
        clipped_brightness = clipped_brightness / 903.3
      else:
        clipped_brightness = ((clipped_brightness + 16.0) / 116.0) ** 3.0

      clipped_brightness = float(np.interp(clipped_brightness, [0, 1], [BRIGHTNESS_MIN, 100]))

    brightness = self._brightness_filter.update(clipped_brightness)
    gui_app.set_dim(1 - brightness / BACKLIGHT_MIN)
    brightness = round(max(brightness, BACKLIGHT_MIN))
    if not self._awake:
      brightness = 0

    if brightness != self._last_brightness:
      self._brightness_target = brightness
      self._brightness_event.set()
      self._last_brightness = brightness

  def _update_wakefulness(self):
    # Handle interactive timeout
    ignition_just_turned_off = not ui_state.ignition and self._ignition
    self._ignition = ui_state.ignition

    if ignition_just_turned_off or any(ev.left_down for ev in gui_app.mouse_events):
      self._reset_interactive_timeout()

    interaction_timeout = time.monotonic() > self._interaction_time
    if interaction_timeout and not self._prev_timed_out:
      for callback in self._interactive_timeout_callbacks:
        callback()
    self._prev_timed_out = interaction_timeout

    self._set_awake(ui_state.ignition or not interaction_timeout or PC)

  def _set_awake(self, on: bool):
    if on != self._awake:
      self._awake = on
      cloudlog.debug(f"setting display power {int(on)}")
      HARDWARE.set_display_power(on)
      gui_app.set_should_render(on)


# Global instance
ui_state = UIState()
device = Device()
