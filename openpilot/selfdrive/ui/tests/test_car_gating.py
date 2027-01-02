"""toggles2pnw phase 2: car-specific toggles are GREYED on the other car (never hidden), by PnwVehicle capability, display
only, and EVERY row stays enabled when the car is unknown (no last-known CarParams).

TogglesLayout needs a raylib window to construct, so `_update_toggles` is run unbound against a stand-in `self` whose toggles are
recording fakes; `car_gate` (pure) is tested directly with real PnwVehicle objects built from minimal CarParams stand-ins."""
from types import SimpleNamespace

import inspect
import pytest

from openpilot.selfdrive.controls.lib.pnw_vehicle import PnwVehicle
from openpilot.selfdrive.ui.layouts.settings import toggles as T
from openpilot.selfdrive.ui.ui_state import ui_state

LIGHTNING = "FORD_F_150_LIGHTNING_MK1"
TESLA = "TESLA_MODEL_S_HW3"


def cp(fp, brand, flags=0):
  return SimpleNamespace(carFingerprint=fp, brand=brand, flags=flags, openpilotLongitudinalControl=False, alphaLongitudinalAvailable=False)


CARS = {"lightning": cp(LIGHTNING, "ford", flags=1), "tesla": cp(TESLA, "tesla"), "none": None,  # flags 1 = FordFlags.CANFD
        "mock": cp("MOCK", "mock"), "empty": cp("", ""), "can_ford": cp("FORD_ESCAPE_MK4", "ford")}
# param -> the cars on which it is OPERABLE when the car is known
OPERABLE_ON = {
  "DisableCoopSteer": {"tesla"},
  "TeslaCommaOverridesFsd": {"tesla"},
  "NoFordAngleSteering": {"lightning"},
  "DisableFordSignSpeedLimit": {"lightning", "tesla"},  # teslalimit2pnw
  "DisableEverDrive": {"lightning"},
  "DisableFordConvenience": {"lightning"},  # owner 2026-12-28: no exception any more
  "DisableMapdCarGps": {"lightning", "tesla"},  # teslagps2pnw
  "DisableSharpTurnHandsAlert": {"lightning"},
  "NudgeForLaneChange": {"lightning", "tesla"},
  "DisengageOnBrake": {"lightning", "tesla"},
  "DisableModelLeadPrediction": set(),  # lead2pnw: needs openpilot longitudinal, which the stand-in CPs here do not have
  "StartInAutomaticMode": set(),  # expdefault3pnw: needs openpilot longitudinal too
  "DisableGasSpeedHold": set(),  # gashold2pnw: needs openpilot longitudinal, which the stand-in CPs here do not have
  "DisableSetSpeedAssist": set(),  # ssaactive2pnw: needs openpilot longitudinal, which the stand-in CPs here do not have
  "DisableSmoothSpeedControl": set(),  # wheelnoise2pnw: needs openpilot longitudinal, which the stand-in CPs here do not have
  "DisableFordSmootherBrakeLights": set(),  # brakelamp2pnw: needs openpilot longitudinal, which the stand-in CPs here do not have
  "DisableAutoStart": set(),  # autostart2pnw: needs openpilot longitudinal, which the stand-in CPs here do not have
  "DisableFullStop": set(),  # fullstop3pnw: needs openpilot longitudinal too
  "DisableSteadyFollowing": set(),  # followgap2pnw: needs openpilot longitudinal too
  "KeepSafeStopDistance": set(),  # stopnear2pnw: needs openpilot longitudinal, which the stand-in CPs here do not have
  "DisableJetlink": {"lightning", "tesla"},  # teslanet3pnw: over USB in the truck, over a network adapter in the Tesla
  "AllowFordLkaFallback": {"lightning"},  # lkafwd2pnw: CAN FD Fords; greyed on a CAN Ford and the Tesla
  "DisableFordLaneChangeDisplay": {"lightning"},  # lanechgui2pnw: Lightning only, not every CAN FD Ford
}


@pytest.mark.parametrize("param", sorted(OPERABLE_ON))
@pytest.mark.parametrize("car", sorted(CARS))
def test_car_gate_table(param, car):
  ok, reason = T.car_gate(PnwVehicle(CARS[car]), param)
  if car in ("none", "mock", "empty"):          # unknown car: everything enabled, nothing greyed
    assert (ok, reason) == (True, None)
  elif car in OPERABLE_ON[param]:
    assert (ok, reason) == (True, None)
  else:
    assert ok is False and reason and "only" in reason


def test_table_covers_exactly_the_car_specific_toggles_and_each_has_a_reason():
  assert set(T.CAR_GATED) == set(OPERABLE_ON)
  assert all(isinstance(r, str) and "only" in r for _, r in T.CAR_GATED.values())


def test_a_param_outside_the_table_is_never_gated():
  assert T.car_gate(PnwVehicle(CARS["tesla"]), "DisableLaneCentering") == (True, None)


class _Item:
  def __init__(self):
    self._enabled, self.state = True, False
    self.action_item = self

  @property
  def enabled(self):   # as ItemAction has it: a function is asked each time
    return bool(self._enabled() if callable(self._enabled) else self._enabled)

  def set_enabled(self, v):
    self._enabled = v

  def set_state(self, v):
    self.state = bool(v)

  def get_state(self):
    return self.state


class _Params:
  def __init__(self, vals=None):
    self.vals, self.writes = vals or {}, []

  def get_bool(self, k):
    return bool(self.vals.get(k, False))

  def put_bool(self, k, v, block=False):
    self.writes.append((k, v))
    self.vals[k] = v


def run_update(monkeypatch, car, stored=None, op_long=False):
  monkeypatch.setattr(ui_state, "update_params", lambda: None)
  monkeypatch.setattr(ui_state, "CP", CARS[car], raising=False)
  monkeypatch.setattr(ui_state, "has_longitudinal_control", op_long, raising=False)
  params = _Params(stored)
  names = list(OPERABLE_ON) + ["DisableLaneCentering", "RefreshLocationMap"]
  toggles = {n: _Item() for n in names}
  toggles["CESMode"], toggles["AutoSpeedReduce"] = _Item(), _Item()
  me = SimpleNamespace(_params=params, _toggles=toggles, _toggle_defs=dict.fromkeys(names, (None, None, None, False)),
                       _locked_toggles=set(), _long_personality_setting=_Item(), _grey_reason={},
                       _ford_bit_text={"AllowFordLkaFallback": (0.0, ("active", "active"))})
  monkeypatch.setattr(type(ui_state), "engaged", property(lambda s: False), raising=False)
  T.TogglesLayout._update_toggles(me)
  return me, params


@pytest.mark.parametrize("car", ["tesla", "lightning", "can_ford"])
def test_update_toggles_greys_never_hides_and_never_writes(monkeypatch, car):
  stored = {"DisableCoopSteer": True, "TeslaCommaOverridesFsd": True,
            "DisableEverDrive": True, "DisableFordSignSpeedLimit": True, "DisableMapdCarGps": True, "DisableFordConvenience": True,
            "DisableSharpTurnHandsAlert": True, "FordAngleLateral": False, "AllowFordLkaFallback": True,
            "DisableFordLaneChangeDisplay": True, "DisableJetlink": True}
  monkeypatch.setattr(ui_state, "sm", ui_sm())   # parked: Jetlink's switch is locked while the comma's state is unknown
  me, params = run_update(monkeypatch, car, dict(stored))
  for param, cars in OPERABLE_ON.items():
    assert param in me._toggles, "greyed means present, never removed"
    if param in ("DisableCoopSteer", "TeslaCommaOverridesFsd", "DisableEverDrive", "DisableFordSignSpeedLimit", "DisableMapdCarGps",
                 "DisableSharpTurnHandsAlert", "DisableModelLeadPrediction", "AllowFordLkaFallback", "DisableGasSpeedHold",
                 "DisableSetSpeedAssist", "DisableSmoothSpeedControl", "DisableFordSmootherBrakeLights", "DisableAutoStart", "DisableFordLaneChangeDisplay",
                 "DisableJetlink", "KeepSafeStopDistance", "DisableSteadyFollowing", "StartInAutomaticMode", "DisableFordConvenience",
                 "DisableFullStop"):
      assert me._toggles[param].enabled == (car in cars), param
    assert (me._grey_reason[param] is None) == (car in cars), param
    if car not in cars:
      assert "only" in me._grey_reason[param]
  assert params.writes == [], "greying is display only: the stored params are never written"
  assert me._ford_bit_text == {}, "the live state is read again: the car may have changed"
  for k in ("DisableCoopSteer", "TeslaCommaOverridesFsd", "DisableEverDrive", "DisableFordSignSpeedLimit", "DisableMapdCarGps",
            "DisableFordConvenience", "DisableSharpTurnHandsAlert", "AllowFordLkaFallback", "DisableFordLaneChangeDisplay",
            "DisableJetlink"):
    assert params.vals[k] is True


@pytest.mark.parametrize("car", ["none", "mock", "empty"])
def test_unknown_car_leaves_everything_enabled_and_unforced(monkeypatch, car):
  me, params = run_update(monkeypatch, car)
  for param in ("DisableCoopSteer", "TeslaCommaOverridesFsd", "DisableEverDrive", "DisableFordSignSpeedLimit", "DisableFordConvenience",
                "NoFordAngleSteering", "NudgeForLaneChange", "DisableFordLaneChangeDisplay"):
    assert me._toggles[param].enabled is True, param
  assert me._toggles["NoFordAngleSteering"].state is False, "an unknown car must not paint 'no angle steering' ON"
  assert me._toggles["NudgeForLaneChange"].state is False
  assert all(v is None for v in me._grey_reason.values())
  assert params.writes == []


def test_known_other_car_keeps_the_existing_forced_display(monkeypatch):
  """Unchanged by phase 2: on the Tesla the angle-steering row is greyed and painted ON (display only)."""
  me, params = run_update(monkeypatch, "tesla")
  assert me._toggles["NoFordAngleSteering"].enabled is False and me._toggles["NoFordAngleSteering"].state is True
  assert params.writes == []


def ui_sm(started=True, dead=(), op=False, mads=False, gear="park", standstill=True):
  alive = {s: started and s not in dead for s in ("carState", "selfdriveState", "madsState")} | {"deviceState": "deviceState" not in dead}
  return type("SM", (dict,), {"alive": alive})(deviceState=SimpleNamespace(started=started), selfdriveState=SimpleNamespace(enabled=op),
                                              madsState=SimpleNamespace(enabled=mads), carState=SimpleNamespace(gearShifter=GEARS[gear], standstill=standstill))


GEARS = {name: getattr(T.car.CarState.GearShifter, name) for name in ("park", "drive", "neutral", "unknown")}


@pytest.mark.parametrize("state", [False, True])
@pytest.mark.parametrize("now, why", [
  ({}, None), ({"started": False}, None), ({"op": True}, "in control"), ({"mads": True}, "in control"), ({"gear": "drive"}, "not in Park"),
  ({"gear": "neutral"}, "not in Park"), ({"gear": "unknown"}, "not in Park"), ({"dead": ("carState",)}, "not known"),
  ({"dead": ("selfdriveState",)}, "not known"), ({"dead": ("madsState",)}, "not known"), ({"standstill": False}, "moving"),
  ({"started": False, "dead": ("deviceState",)}, "not known")])   # the ui has just started, in a drive: `started` still reads False
def test_jetlink_restarts_openpilot_only_in_park_with_nothing_in_control(monkeypatch, now, why, state):
  """jetlink2pnw: the row is grey live, with the panel open, and a tap that gets through anyway changes nothing."""
  sm = ui_sm()
  monkeypatch.setattr(ui_state, "sm", sm)
  param = "DisableJetlink"
  me, params = run_update(monkeypatch, "lightning", {param: not state})
  item = me._toggles[param]
  item.state = state   # the tap
  assert item.enabled is True and me._grey_reason[param] is None
  monkeypatch.setattr(ui_state, "sm", ui_sm(**now))   # after the panel was opened
  assert item.enabled is (why is None)
  me._toggle_defs[param] = (None, None, None, True)
  T.TogglesLayout._toggle_callback(me, state, param)
  if why is None:
    assert params.writes == [(param, state), ("OnroadCycleRequested", True)], "at once, no dialog"
    assert me._jetlink_read_at == -1e9, "the status line is read again at once"
  else:
    assert params.writes == [] and item.state is not state
    assert why in T.jetlink_restart_block(ui_state.sm)


def test_any_error_of_jetlink_leaves_the_ui_alive_and_is_logged_once(monkeypatch):
  lines = []
  monkeypatch.setattr(T, "cloudlog", SimpleNamespace(exception=lines.append))

  def broken(started, params):
    raise ValueError("half a record")
  monkeypatch.setattr(T.jetlink, "ui_text", broken)
  me = SimpleNamespace(_jetlink_read_at=-1e9, _jetlink_text_v="", _params=None)
  for _ in range(3):
    assert "half a record" in T.TogglesLayout._jetlink_text(me)
    me._jetlink_read_at = -1e9
  assert len(lines) == 1


def test_jetlink_has_one_row_with_its_status(monkeypatch):
  import raylib_nb as rl
  from openpilot.system.ui.lib.application import gui_app
  monkeypatch.setattr(type(gui_app), "font", lambda self, weight=None: rl.Font())   # no window
  monkeypatch.setattr(type(gui_app), "texture", lambda self, *args, **kw: rl.Texture())
  layout = T.TogglesLayout()
  assert [p for p in layout._toggle_defs if "Jetlink" in p] == ["DisableJetlink"] and layout._toggle_defs["DisableJetlink"][0]() == "Disable Jetlink"
  assert all("\n\nStatus: " in layout._toggles[p].description for p in ("KeepSafeStopDistance", "DisableSteadyFollowing"))
  text = layout._toggles["DisableJetlink"].description
  assert text.count("will restart openpilot") == 1 and "Status: " in text
  assert text.startswith(T.DESCRIPTIONS["DisableJetlink"]), "the key that is translated"


def test_grey_reason_reaches_the_description():
  me = SimpleNamespace(_grey_reason={"DisableCoopSteer": "Tesla Model S HW3 only"})
  assert "Tesla Model S HW3 only" in T.TogglesLayout._grey_suffix(me, "DisableCoopSteer")
  assert T.TogglesLayout._grey_suffix(me, "DisableEverDrive") == ""


def test_ford_convenience_toggle_is_defined_opt_out_and_default_off():
  """toggles2pnw phase 3: title, description (lists exactly what it gates NOW), no restart, default 0."""
  import inspect
  from openpilot.common.params import Params
  assert Params().get("DisableFordConvenience", return_default=True) is False
  d = T.DESCRIPTIONS["DisableFordConvenience"]
  assert "Pro Power" in d and "Stops the comma" in d and "troubleshooting" in d and "Lightning only" in d
  assert "any car" not in d
  init = inspect.getsource(T.TogglesLayout.__init__)
  i = init.index('"DisableFordConvenience": (')
  block = init[i:init.index("\n      ),", i)]
  assert "Disable Ford Convenience Features" in block and block.rstrip().rstrip(",").endswith("False")  # no restart


def test_mapd_car_gps_row_exists_defaults_off_and_is_registered():
  """mapdcargpsdefault2pnw: opt-out row, reason names both cars (teslagps2pnw), default "0" in params_keys.h, old key gone."""
  import re
  from pathlib import Path
  assert "DisableMapdCarGps" in T.DESCRIPTIONS
  assert T.CAR_GATED["DisableMapdCarGps"][1] == "Ford F-150 Lightning and Tesla Model S HW3 only"
  hdr = (Path(__file__).resolve().parents[3] / "common" / "params_keys.h").read_text()
  assert re.search(r'\{"DisableMapdCarGps", \{PERSISTENT, BOOL, "0"\}\}', hdr)
  assert "MapdUseCarGps" not in hdr


def test_sharp_turn_hands_row_exists_defaults_off_and_is_registered():
  """handsready2pnw: opt-out row, greyed off the Lightning with a reason, default "0" in params_keys.h."""
  import re
  from pathlib import Path
  assert "Turn this ON to hide it" in T.DESCRIPTIONS["DisableSharpTurnHandsAlert"]
  assert T.CAR_GATED["DisableSharpTurnHandsAlert"][1] == "Ford F-150 Lightning only"
  hdr = (Path(__file__).resolve().parents[3] / "common" / "params_keys.h").read_text()
  assert re.search(r'\{"DisableSharpTurnHandsAlert", \{PERSISTENT, BOOL, "0"\}\}', hdr)


def test_fsd_guard_row_exists_defaults_off_and_is_registered():
  """fsdguard2pnw: owner title, greyed off the Tesla with a reason, default "0" in params_keys.h, no restart."""
  import inspect
  import re
  from pathlib import Path
  assert "FSD cannot drive while the comma is connected" in T.DESCRIPTIONS["TeslaCommaOverridesFsd"]
  assert T.CAR_GATED["TeslaCommaOverridesFsd"][1] == "Tesla Model S HW3 only"
  hdr = (Path(__file__).resolve().parents[3] / "common" / "params_keys.h").read_text()
  assert re.search(r'\{"TeslaCommaOverridesFsd", \{PERSISTENT, BOOL, "0"\}\}', hdr)
  init = inspect.getsource(T.TogglesLayout.__init__)
  i = init.index('"TeslaCommaOverridesFsd": (')
  block = init[i:init.index("\n      ),", i)]
  assert "Tesla: Comma overrides FSD" in block and block.rstrip().rstrip(",").endswith("False")  # no restart


@pytest.mark.parametrize("param", ["DisableModelLeadPrediction", "DisableSetSpeedAssist", "StartInAutomaticMode", "DisableFullStop"])
@pytest.mark.parametrize("car", ["tesla", "lightning"])
@pytest.mark.parametrize("op_long", [True, False])
def test_model_lead_and_set_speed_assist_rows_follow_openpilot_longitudinal(op_long, car, param):
  """lead2pnw / ssaactive2pnw: operable exactly when the car has openpilot longitudinal (Tesla; Lightning only with AlphaLong)."""
  ok, reason = T.car_gate(PnwVehicle(CARS[car], live_op_long=op_long), param)
  assert ok is op_long and (reason is None) is op_long


@pytest.mark.parametrize("car,op_long,want", [("tesla", True, True), ("tesla", False, False), ("lightning", True, False), ("lightning", False, False)])
def test_gas_hold_row_is_tesla_with_openpilot_longitudinal_only(car, op_long, want):
  """gashold2pnw: off (greyed, with a reason) on the Lightning, also with Alpha Long."""
  ok, reason = T.car_gate(PnwVehicle(CARS[car], live_op_long=op_long), "DisableGasSpeedHold")
  assert ok is want and (reason is None) is want


def test_set_speed_assist_row_exists_defaults_off_and_is_registered():
  """ssaactive2pnw: opt-out row, default 0, no restart, and the text says what it does not do."""
  import inspect
  from openpilot.common.params import Params
  assert Params().get("DisableSetSpeedAssist", return_default=True) is False
  assert "Turn this ON to disable it" in T.DESCRIPTIONS["DisableSetSpeedAssist"] and "does not see stop signs" in T.DESCRIPTIONS["DisableSetSpeedAssist"]
  init = inspect.getsource(T.TogglesLayout.__init__)
  i = init.index('"DisableSetSpeedAssist": (')
  block = init[i:init.index("\n      ),", i)]
  assert 'tr("Disable Speed Assist")' in block and block.rstrip().rstrip(",").endswith("False")


@pytest.mark.parametrize("car,op_long,want", [("tesla", True, False), ("can_ford", True, False), ("lightning", True, True), ("lightning", False, False)])
def test_smooth_speed_control_row_is_lightning_with_alpha_long_only(monkeypatch, car, op_long, want):
  """wheelnoise2pnw: greyed with a reason elsewhere, and then without a status line"""
  monkeypatch.setattr(ui_state, "sm", ui_sm())
  me, params = run_update(monkeypatch, car, op_long=op_long)
  assert me._toggles["DisableSmoothSpeedControl"].enabled is want and params.writes == []
  assert me._grey_reason["DisableSmoothSpeedControl"] == (None if want else "F-150 Lightning with Alpha Long only")
  if not want:
    assert T.TogglesLayout._smooth_p_suffix(me) == ""


def test_smooth_speed_control_row_is_registered_defaults_off_and_shows_the_live_state(monkeypatch):
  """wheelnoise2pnw: what controlsd runs, not what the switch says"""
  import inspect
  from openpilot.common.params import Params
  assert Params().get("DisableSmoothSpeedControl", return_default=True) is False
  assert "Turn this ON to disable it" in T.DESCRIPTIONS["DisableSmoothSpeedControl"]
  init = inspect.getsource(T.TogglesLayout.__init__)
  i = init.index('"DisableSmoothSpeedControl": (')
  block = init[i:init.index("\n      ),", i)]
  assert 'tr("Disable Smoother Speed Control")' in block and block.rstrip().rstrip(",").endswith("False")   # no restart
  assert "self._smooth_p_suffix()" in init
  live = {"lpOn": True, "lpMono": 100.}
  def text(disabled, started=True, live=live, alive=True, now=101.):
    return T.smooth_p_status_text(disabled, started, alive, live, now)
  off = live | {"lpOn": False}
  assert (text(False, False, None), text(True, False)) == ("on at the next drive", "off")
  assert (text(False), text(True, live=off), text(True), text(False, live=off)) == ("on", "off", "on, changing", "off, changing")
  for old in (text(False, live=None), text(False, live={}), text(False, alive=False), text(False, now=103.1), text(False, now=99.),
              text(False, live={"lpOn": True})):
    assert old == "error no live state from controlsd", "an old state is never shown as live"

  monkeypatch.setattr(ui_state, "started", True, raising=False)
  mem = {"lpOn": True, "lpMono": T.time.monotonic()}
  monkeypatch.setattr(T, "Params", lambda path: SimpleNamespace(get=lambda key: mem if key == "SteerLimitStatus" else None))
  params = _Params({"DisableSmoothSpeedControl": False})
  params.get = params.vals.get
  me = SimpleNamespace(_grey_reason={}, _smooth_p_read_at=-1e9, _smooth_p_text_v="", _params=params, _ford_bit_text={},
                       _toggle_defs={"DisableSmoothSpeedControl": (None, None, None, False)})
  for alive, want in ((True, "on"), (False, "error no live state from controlsd")):
    monkeypatch.setattr(ui_state, "sm", SimpleNamespace(alive={"controlsState": alive}))
    me._smooth_p_read_at = -1e9
    assert T.TogglesLayout._smooth_p_suffix(me) == "\n\nStatus: " + want
  monkeypatch.setattr(ui_state, "sm", SimpleNamespace(alive={"controlsState": True}))
  T.TogglesLayout._toggle_callback(me, True, "DisableSmoothSpeedControl")
  assert T.TogglesLayout._smooth_p_suffix(me) == "\n\nStatus: on, changing", "the tap shows at once"
  del params.vals["DisableSmoothSpeedControl"]   # a missing or empty file
  me._smooth_p_read_at = -1e9
  assert T.TogglesLayout._smooth_p_suffix(me) == "\n\nStatus: error status unavailable (OSError)"


@pytest.mark.parametrize("car,op_long,want", [("tesla", True, False), ("can_ford", True, False), ("lightning", True, True), ("lightning", False, False)])
def test_smoother_brake_lights_row(monkeypatch, car, op_long, want):
  """brakelamp2pnw: opt-out, default OFF = the rule runs, no restart, greyed with a reason elsewhere"""
  import inspect
  from openpilot.common.params import Params
  monkeypatch.setattr(ui_state, "sm", ui_sm())
  me, params = run_update(monkeypatch, car, op_long=op_long)
  assert me._toggles["DisableFordSmootherBrakeLights"].enabled is want and params.writes == []
  assert me._grey_reason["DisableFordSmootherBrakeLights"] == (None if want else "F-150 Lightning with Alpha Long only")
  assert Params().get("DisableFordSmootherBrakeLights", return_default=True) is False
  text = T.DESCRIPTIONS["DisableFordSmootherBrakeLights"]
  assert all(x in text for x in ("Turn this ON to disable it", "snow or ice", "trailer", "95 % charge", "stay off in light slowing",
                                  "for 5 minutes when the truck slows less than asked"))
  assert "battery" not in text   # coldgone3pnw: no temperature limit
  init = inspect.getsource(T.TogglesLayout.__init__)
  i = init.index('"DisableFordSmootherBrakeLights": (')
  block = init[i:init.index("\n      ),", i)]
  assert 'tr("Disable Smoother Brake Lights")' in block and block.rstrip().rstrip(",").endswith("False")   # no restart
  assert "self._brake_lamp_suffix()" in init
  if not want:
    assert T.TogglesLayout._brake_lamp_suffix(me) == ""


def test_smoother_brake_lights_status_is_what_the_car_controller_runs(monkeypatch, tmp_path):
  """brakelamp2pnw"""
  from openpilot.common.params import Params as real_params
  live = {"blOn": True, "blWant": True, "blWhy": "", "mono": 100.}
  def text(wanted, started=True, live=live, now=101.):
    return T.brake_lamp_status_text(not wanted, started, live, now)
  assert (text(True, False, None), text(False, False)) == ("on at the next drive", "off")
  for toggle_on, on, want, why, shown in (
    (True, True, True, "", "on"), (False, False, False, "", "off"),
    (False, True, True, "", "on, changing"), (True, False, False, "", "off, changing"),   # tapped, not read yet
    (False, True, False, "", "on, changing"), (True, False, True, "", "off, changing"),   # read, waits for the end of a braking
    (True, False, False, "battery over 95 %", "off (battery over 95 %)"),
    (True, False, False, "motor slowed less than asked", "off (motor slowed less than asked)"),
    (True, True, False, "battery over 95 %", "on, changing (battery over 95 %)"),
    (False, True, True, "slope unknown", "on, changing"),
    (True, True, True, "slope unknown", "on (slope unknown)"), (True, False, True, "slope unknown", "off, changing (slope unknown)"),
    (True, False, False, "toggle unreadable", "off, changing (toggle unreadable)"),   # just repaired: the UI can read it
    (False, False, False, "toggle unreadable", "off"),
  ):
    assert text(toggle_on, live=live | {"blOn": on, "blWant": want, "blWhy": why}) == shown
  # {"mono"}: opendbc without the rule
  for bad in (None, {}, {"mono": 100.}, live | {"blWant": None}, live | {"mono": None}, live | {"mono": 97.}, live | {"mono": 102.}):
    assert text(True, live=bad) == "error no live state from the car controller"

  monkeypatch.setattr(ui_state, "started", True, raising=False)
  mem = live | {"mono": T.time.monotonic()}
  monkeypatch.setattr(T, "Params", lambda path: SimpleNamespace(get=lambda key: mem if key == "FordLatStatus" else None))
  monkeypatch.setenv("PARAMS_ROOT", str(tmp_path))
  params = real_params()   # the bytes on disk count
  params.put_bool("DisableFordSmootherBrakeLights", False, block=True)
  me = SimpleNamespace(_grey_reason={}, _brake_lamp_read_at=-1e9, _brake_lamp_text_v="", _params=params, _ford_bit_text={},
                       _toggle_defs={"DisableFordSmootherBrakeLights": (None, None, None, False)})
  assert T.TogglesLayout._brake_lamp_suffix(me) == "\n\nStatus: on"
  T.TogglesLayout._toggle_callback(me, True, "DisableFordSmootherBrakeLights")
  assert T.TogglesLayout._brake_lamp_suffix(me) == "\n\nStatus: on, changing", "the tap shows at once"
  for bad in (None, b"", b"x", b"1\n"):
    if bad is None:
      params.remove("DisableFordSmootherBrakeLights")
    else:
      with open(params.get_param_path("DisableFordSmootherBrakeLights"), "wb") as f:
        f.write(bad)
    for started in (False, True):
      monkeypatch.setattr(ui_state, "started", started, raising=False)
      me._brake_lamp_read_at = -1e9
      assert T.TogglesLayout._brake_lamp_suffix(me).startswith("\n\nStatus: error toggle file missing or damaged")


@pytest.mark.parametrize("car,op_long,want", [("tesla", True, True), ("tesla", False, False), ("lightning", True, True), ("lightning", False, False)])
def test_auto_start_row(monkeypatch, car, op_long, want):
  """autostart2pnw: opt-out, default OFF = the car starts by itself, no restart, greyed with a reason without openpilot's speed control"""
  from openpilot.common.params import Params
  monkeypatch.setattr(ui_state, "sm", ui_sm())
  me, params = run_update(monkeypatch, car, op_long=op_long)
  assert me._toggles["DisableAutoStart"].enabled is want and params.writes == []
  assert me._grey_reason["DisableAutoStart"] == (None if want else "openpilot longitudinal control only")
  assert "truck" not in T.DESCRIPTIONS["DisableAutoStart"] and "Lightning" not in T.DESCRIPTIONS["DisableAutoStart"]
  assert Params().get("DisableAutoStart", return_default=True) is False
  if not want:
    assert T.TogglesLayout._auto_start_suffix(me) == ""


@pytest.mark.parametrize("car,op_long,want", [("tesla", True, False), ("lightning", True, True), ("lightning", False, False)])
def test_disable_steady_following_row(monkeypatch, car, op_long, want):
  """followgap2pnw: opt-out, default OFF = steady following, greyed with a reason elsewhere"""
  from openpilot.common.params import Params
  monkeypatch.setattr(ui_state, "sm", ui_sm())
  me, params = run_update(monkeypatch, car, op_long=op_long)
  assert me._toggles["DisableSteadyFollowing"].enabled is want and params.writes == []
  assert me._grey_reason["DisableSteadyFollowing"] == (None if want else "F-150 Lightning with Alpha Long only")
  assert Params().get("DisableSteadyFollowing", return_default=True) is False


@pytest.mark.parametrize("car,op_long,want", [("tesla", True, False), ("lightning", True, True), ("lightning", False, False)])
def test_keep_safe_stop_distance_row(monkeypatch, car, op_long, want):
  """stopnear2pnw: opt-out, default OFF = stops nearer, no restart, greyed with a reason elsewhere"""
  from openpilot.common.params import Params
  monkeypatch.setattr(ui_state, "sm", ui_sm())
  me, params = run_update(monkeypatch, car, op_long=op_long)
  assert me._toggles["KeepSafeStopDistance"].enabled is want and params.writes == []
  assert me._grey_reason["KeepSafeStopDistance"] == (None if want else "F-150 Lightning with Alpha Long only")
  assert Params().get("KeepSafeStopDistance", return_default=True) is False
  text = T.DESCRIPTIONS["KeepSafeStopDistance"]
  assert all(x in text for x in ("By default", "gap setting 1", "5 ft", "7, 9 and 11 ft", "only in Experimental", "33 ft beyond a stop line", "crosswalk",
                                 "person", "foot ready"))
  with open(T.__file__) as f:
    assert 'tr("Keep Very Safe Distance Behind Cars")' in f.read()   # the owner's exact name


@pytest.mark.parametrize("data", [None, b"", b"x", b"1\n"])
def test_keep_safe_stop_distance_status(monkeypatch, tmp_path, data):
  """The planner does not stop nearer with a damaged file, and get_bool() shows the row as OFF = stops nearer"""
  from openpilot.common.params import Params as real_params
  monkeypatch.setenv("PARAMS_ROOT", str(tmp_path))
  logs = []
  monkeypatch.setattr(T.cloudlog, "exception", logs.append)
  me = SimpleNamespace(_grey_reason={}, _keep_safe_read_at=-1e9, _keep_safe_text_v="", _params=real_params(), _ford_bit_text={},
                       _toggle_defs={"KeepSafeStopDistance": (None, None, None, False)})
  if data is not None:
    with open(me._params.get_param_path("KeepSafeStopDistance"), "wb") as f:
      f.write(data)
  for _ in range(2):
    me._keep_safe_read_at = -1e9
    assert "error toggle file missing or damaged, the truck does not stop nearer" in T.TogglesLayout._keep_safe_suffix(me)
  assert len(logs) == 1, "once"
  for state, text in ((True, "on"), (False, "off, stops nearer")):
    T.TogglesLayout._toggle_callback(me, state, "KeepSafeStopDistance")
    assert T.TogglesLayout._keep_safe_suffix(me) == f"\n\nStatus: {text}", "the tap shows at once"
  me._grey_reason["KeepSafeStopDistance"] = "another car"
  assert T.TogglesLayout._keep_safe_suffix(me) == ""


@pytest.mark.parametrize("data", [None, b"", b"x", b"0\n"])
def test_steady_following_status(monkeypatch, tmp_path, data):
  """The planner has no steady following with a damaged file, and get_bool() shows the row as OFF = steady following"""
  from openpilot.common.params import Params as real_params
  monkeypatch.setenv("PARAMS_ROOT", str(tmp_path))
  logs = []
  monkeypatch.setattr(T.cloudlog, "exception", logs.append)
  me = SimpleNamespace(_grey_reason={}, _steady_read_at=-1e9, _steady_text_v="", _params=real_params(), _ford_bit_text={},
                       _toggle_defs={"DisableSteadyFollowing": (None, None, None, False)})
  if data is not None:
    with open(me._params.get_param_path("DisableSteadyFollowing"), "wb") as f:
      f.write(data)
  for _ in range(2):
    me._steady_read_at = -1e9
    assert "error toggle file missing or damaged, no steady following" in T.TogglesLayout._steady_suffix(me)
  assert len(logs) == 1, "once"
  for state, text in ((True, "on, no steady following"), (False, "off, steady following")):
    T.TogglesLayout._toggle_callback(me, state, "DisableSteadyFollowing")
    assert T.TogglesLayout._steady_suffix(me) == f"\n\nStatus: {text}", "the tap shows at once"
  me._grey_reason["DisableSteadyFollowing"] = "another car"
  assert T.TogglesLayout._steady_suffix(me) == ""


def test_auto_start_status(monkeypatch, tmp_path):
  """autostart2pnw"""
  from openpilot.common.params import Params as real_params
  def text(disabled, on, started=True, now=101.):
    return T.auto_start_status_text(disabled, started, {"auto": {"on": on, "mono": 100.}}, now)
  assert (text(False, True), text(True, False), text(True, True), text(False, False)) == ("on", "off", "on, changing", "off, changing")
  assert (text(False, True, False), text(True, True, False)) == ("on at the next drive", "off")
  unread = {"auto": {"on": None, "mono": 100.}}
  assert T.auto_start_status_text(False, True, unread, 101., True) == "off, changing", "a repaired file, the planner reads it within 1 s"
  assert text(False, None) == "error the planner cannot read the toggle, auto start is off"
  assert {text(False, None, now=104.), text(False, True, now=104.), T.auto_start_status_text(False, True, None, 0.),
          *(T.auto_start_status_text(False, True, {"auto": a}, 1.) for a in (None, {}, {"on": True}, {"on": True, "mono": None}))} == {
            "error no live state from the planner"}
  monkeypatch.setenv("PARAMS_ROOT", str(tmp_path))
  monkeypatch.setattr(ui_state, "started", False, raising=False)
  me = SimpleNamespace(_grey_reason={}, _auto_start_read_at=-1e9, _auto_start_text_v="", _params=real_params(), _ford_bit_text={},
                       _toggle_defs={"DisableAutoStart": (None, None, None, False)})
  assert "auto start is off" in T.TogglesLayout._auto_start_suffix(me) and "error" in me._auto_start_text_v, "no file"
  T.TogglesLayout._toggle_callback(me, True, "DisableAutoStart")
  assert T.TogglesLayout._auto_start_suffix(me) == "\n\nStatus: off", "the tap shows at once"
  monkeypatch.setattr(ui_state, "started", True, raising=False)
  monkeypatch.setattr(T, "Params", lambda *a: SimpleNamespace(get=lambda k: {"auto": {"on": None, "mono": T.time.monotonic()}}))
  T.TogglesLayout._toggle_callback(me, False, "DisableAutoStart")
  assert T.TogglesLayout._auto_start_suffix(me) == "\n\nStatus: off, changing"
  me._auto_start_read_at = T.time.monotonic() - 2.1
  assert "cannot read the toggle" in T.TogglesLayout._auto_start_suffix(me)


def test_gas_hold_row_exists_defaults_off_and_is_registered():
  """gashold2pnw: opt-out row, default 0, no restart."""
  import inspect
  from openpilot.common.params import Params
  assert Params().get("DisableGasSpeedHold", return_default=True) is False
  assert "Turn this ON to disable it" in T.DESCRIPTIONS["DisableGasSpeedHold"]
  init = inspect.getsource(T.TogglesLayout.__init__)
  i = init.index('"DisableGasSpeedHold": (')
  block = init[i:init.index("\n      ),", i)]
  assert "Disable Gas Speed Hold" in block and block.rstrip().rstrip(",").endswith("False")


def test_model_lead_row_exists_defaults_off_and_is_registered():
  """lead2pnw: opt-out row, default "0" in params_keys.h, no restart."""
  import inspect
  import re
  from pathlib import Path
  assert "Turn this ON to use the radar alone" in T.DESCRIPTIONS["DisableModelLeadPrediction"]
  hdr = (Path(__file__).resolve().parents[3] / "common" / "params_keys.h").read_text()
  assert re.search(r'\{"DisableModelLeadPrediction", \{PERSISTENT, BOOL, "0"\}\}', hdr)
  init = inspect.getsource(T.TogglesLayout.__init__)
  i = init.index('"DisableModelLeadPrediction": (')
  block = init[i:init.index("\n      ),", i)]
  assert "Disable Model Lead Prediction" in block and block.rstrip().rstrip(",").endswith("False")  # no restart


def test_sleep_detection_row_defaults_off_both_cars_with_live_status():
  """sleep2pnw: opt-out row, default "0", no restart, both cars (never greyed), status line from dmonitoringd."""
  import inspect
  import re
  from pathlib import Path
  assert "DisableSleepDetection" not in T.CAR_GATED
  assert "Turn this ON to disable it" in T.DESCRIPTIONS["DisableSleepDetection"]
  hdr = (Path(__file__).resolve().parents[3] / "common" / "params_keys.h").read_text()
  assert re.search(r'\{"DisableSleepDetection", \{PERSISTENT, BOOL, "0"\}\}', hdr)
  assert re.search(r'\{"SleepDetectionStatus", \{CLEAR_ON_MANAGER_START \| CLEAR_ON_IGNITION_ON, STRING\}\}', hdr)
  init = inspect.getsource(T.TogglesLayout.__init__)
  i = init.index('"DisableSleepDetection": (')
  block = init[i:init.index("\n      ),", i)]
  assert "Disable Sleep Detection" in block and block.rstrip().rstrip(",").endswith("False")  # no restart
  assert "self._sleep_text()" in init


@pytest.mark.parametrize("disabled,raw,expect", [
  (False, None, "on"),
  (True, b"", "off, sleep is only logged"),
  (False, b"on, 2 of 15 sleep alerts this drive", "on, 2 of 15 sleep alerts this drive"),
  (True, "off, sleep is only logged", "off, sleep is only logged"),
  (True, b"on, 2 of 15 sleep alerts this drive", "off, sleep is only logged"),  # status from before the flip
  (False, b"off, sleep is only logged", "on"),
])
def test_sleep_status_text(disabled, raw, expect):
  assert T.sleep_status_text(disabled, raw) == expect


def test_lka_fallback_row_exists_defaults_off_and_is_registered():
  """lkafwd2pnw: owner title, greyed off a CAN FD Ford with a reason, default "0", says when it applies, no restart."""
  import inspect
  import re
  from pathlib import Path
  assert "reboot of the comma or a full ignition-off" in T.DESCRIPTIONS["AllowFordLkaFallback"]
  assert T.car_gate(PnwVehicle(CARS["can_ford"]), "AllowFordLkaFallback")[0] is False
  hdr = (Path(__file__).resolve().parents[3] / "common" / "params_keys.h").read_text()
  assert re.search(r'\{"AllowFordLkaFallback", \{PERSISTENT, BOOL, "0"\}\}', hdr)
  init = inspect.getsource(T.TogglesLayout.__init__)
  i = init.index('"AllowFordLkaFallback": (')
  block = init[i:init.index("\n      ),", i)]
  assert "Allow Ford lane keeping as fallback" in block and block.rstrip().rstrip(",").endswith("False")


def test_lane_change_display_row_is_an_opt_out_and_says_when_it_applies():
  """lanechgui2pnw: registered with default "0", the row exists, and it is not an onroad-cycle toggle."""
  import inspect
  import re
  from pathlib import Path
  from openpilot.common.params import Params
  p = "DisableFordLaneChangeDisplay"
  assert Params().get_default_value(p) is False  # the COMPILED default, which manager seeds; the header alone does not prove it
  assert "Parked and charging" in T.DESCRIPTIONS[p]
  other_canfd = PnwVehicle(cp("FORD_F_150_MK14", "ford", flags=1))
  assert T.car_gate(other_canfd, p) == (False, "F-150 Lightning only") and T.car_gate(other_canfd, "AllowFordLkaFallback")[0]
  hdr = (Path(__file__).resolve().parents[3] / "common" / "params_keys.h").read_text()
  assert re.search(r'\{"' + p + r'", \{PERSISTENT, BOOL, "0"\}\}', hdr)
  assert "Turn this ON to disable it" in T.DESCRIPTIONS[p] and "reboot of the comma or a full ignition-off" in T.DESCRIPTIONS[p]
  init = inspect.getsource(T.TogglesLayout.__init__)
  i = init.index(f'"{p}": (')
  block = init[i:init.index("\n      ),", i)]
  assert '"No Lane Change Display"' in block and block.rstrip().rstrip(",").endswith("False")


def _panda(model, param):
  """A real pandaStates entry: the code compares the capnp enum, which a SimpleNamespace string would not prove."""
  from openpilot.cereal import messaging
  m = messaging.new_message('pandaStates', 1)
  m.pandaStates[0].safetyModel = model
  m.pandaStates[0].safetyParam = param
  return list(m.pandaStates)


FORD_ON, FORD_OFF = _panda("ford", 2 | 0x2000), _panda("ford", 2)


@pytest.mark.parametrize("toggle, states, want", [
  (True, FORD_ON, ("active", "active")),
  (False, FORD_OFF, ("", "off")),
  (True, FORD_OFF, ("later", "takes effect after a reboot or full ignition-off")),   # parked + charging: card never re-ran
  (False, FORD_ON, ("still on", "still active until a reboot or full ignition-off")),
])
def test_lka_fallback_status_shows_what_the_panda_runs(toggle, states, want):
  """Carbon round 2 BLOCK: the bit is set only at car init, and the Lightning stays on while parked and charging (Rule 3),
  so the row must show the LIVE state, not only the switch. Carbon mergeB: live = the running panda, not CarParamsPersistent."""
  assert T.lka_fallback_status(toggle, True, states) == want


def test_lka_fallback_status_offroad_never_claims_a_live_state():
  """Offroad the panda runs no car safety; the last drive's bit is history, not state."""
  for states in (FORD_ON, FORD_OFF, None):
    assert T.lka_fallback_status(True, False, states) == ("later", "on, takes effect at the next drive start")
    assert T.lka_fallback_status(False, False, states) == ("", "off")


def test_lka_fallback_status_onroad_without_ford_safety_says_so():
  """openpilot disabled (card sets noOutput), card still starting, or the Tesla: the bit is not live, and 0x2000 means
  something else on another safety model."""
  for states in (_panda("noOutput", 0), _panda("silent", 0), _panda("tesla", 0x2000)):
    word, text = T.lka_fallback_status(True, True, states)
    assert word == "idle" and "does not run Ford safety" in text
    assert T.lka_fallback_status(False, True, states) == ("", "off")


def test_lka_fallback_status_no_live_panda_state_is_an_error():
  for states in (None, []):  # Carbon mergeB 2: an empty list is missing data, not "off"
    assert T.lka_fallback_status(True, True, states)[0] == "error"
    assert T.lka_fallback_status(False, True, states)[0] == "error"
  word, text = T.lka_fallback_status(True, True, [SimpleNamespace(safetyModel="ford", safetyParam="x")])
  assert word == "error" and text.startswith("error panda state unreadable")


def _every_lka_word():
  words = set()
  for toggle in (True, False):
    for started in (True, False):
      for states in (FORD_ON, FORD_OFF, _panda("noOutput", 0), None, [SimpleNamespace(safetyModel="ford", safetyParam="x")]):
        words.add(T.lka_fallback_status(toggle, started, states)[0])
  return words


@pytest.mark.parametrize("alive, valid, want", [(True, True, "active"), (False, True, "error"), (True, False, "error")])
def test_lka_fallback_reads_only_live_and_valid_panda_states(monkeypatch, alive, valid, want):
  """Carbon mergeB 2: pandad keeps publishing with valid=False when panda comms are unhealthy; that is not live state."""
  class FakeSM(dict):
    pass
  sm = FakeSM(pandaStates=FORD_ON)
  sm.alive, sm.valid = {"pandaStates": alive}, {"pandaStates": valid}
  fake = SimpleNamespace(started=True, sm=sm)
  monkeypatch.setattr(T, "ui_state", fake)
  me = SimpleNamespace(_params=SimpleNamespace(get_bool=lambda k: True), _ford_bit_text={})
  assert T.TogglesLayout._ford_bit_status(me, "AllowFordLkaFallback", T.FORD_SAFETY_LKA_FALLBACK)[0] == want


DISPLAY_ON, DISPLAY_OFF = _panda("ford", 2 | 0x4000), _panda("ford", 2 | 0x2000)  # 0x2000: another feature's bit


def _display_row(monkeypatch, disabled, states, started=True, grey=None):
  """The real title and status methods of the row, on a fake panda."""
  class FakeSM(dict):
    pass
  sm = FakeSM(pandaStates=states)
  sm.alive, sm.valid = {"pandaStates": True}, {"pandaStates": True}
  monkeypatch.setattr(T, "ui_state", SimpleNamespace(started=started, sm=sm))
  me = T.TogglesLayout.__new__(T.TogglesLayout)
  me._params = _Params({"DisableFordLaneChangeDisplay": disabled})
  me._ford_bit_text, me._grey_reason = {}, {"DisableFordLaneChangeDisplay": grey}
  return me


@pytest.mark.parametrize("disabled, states, started, title, text", [
  (False, DISPLAY_ON, True, " - display on", "active"),
  (True, DISPLAY_OFF, True, "", "off"),
  (True, DISPLAY_ON, True, " - display still on", "still active until a reboot or full ignition-off"),  # parked + charging
  (False, DISPLAY_OFF, True, " - display later", "takes effect after a reboot or full ignition-off"),
  (False, DISPLAY_OFF, False, "", "on, takes effect at the next drive start"),
  (True, DISPLAY_ON, False, "", "off"),
])
def test_lane_change_display_row_shows_what_the_panda_runs(monkeypatch, disabled, states, started, title, text):
  me = _display_row(monkeypatch, disabled, states, started)
  assert me._lane_change_display_title_suffix() == title
  assert me._lane_change_display_status()[1] == text


@pytest.mark.parametrize("states, title, text", [
  (_panda("tesla", 0x4000), "", "off"),  # that bit means something else there
  (DISPLAY_OFF, "", "off"),
  (DISPLAY_ON, " - display still on", "still active until a reboot or full ignition-off"),  # must not happen, so it must show
  ([], " - display error", "error no live panda state"),
])
def test_a_greyed_lane_change_display_row_still_reads_the_live_panda(monkeypatch, states, title, text):
  me = _display_row(monkeypatch, False, states, grey="F-150 Lightning only")
  assert me._lane_change_display_title_suffix() == title and me._lane_change_display_status()[1] == text


def test_a_tap_on_the_switch_shows_the_new_state_at_once(monkeypatch):
  me = _display_row(monkeypatch, False, DISPLAY_ON)
  me._toggle_defs = {"DisableFordLaneChangeDisplay": (None, None, None, False)}
  assert me._lane_change_display_title_suffix() == " - display on"
  me._toggle_callback(True, "DisableFordLaneChangeDisplay")
  assert me._lane_change_display_title_suffix() == " - display still on"


def test_lka_fallback_title_fits_next_to_the_switch():
  """Carbon mergeB: a full sentence in the title pushed the switch off the 2160 px screen. Settings content is
  2160 - 500 sidebar - 2 x 50 margin = 1560 px. The title starts after padding + the 80 px row icon + padding (120 px)
  and the 160 px switch starts at 1560 - 160, so the title gets 1280 px. Measured as the device draws it (BIG unset:
  Inter-Medium at 50 x FONT_SCALE 1.16); PIL is close to raylib's measure, not identical, so 5 % margin. Every word the
  row can show, plus the empty word. PIL is required: a missing font library must fail here, never skip."""
  import os
  from PIL import ImageFont
  from openpilot.common.basedir import BASEDIR
  from openpilot.system.ui.widgets.list_view import ICON_SIZE, ITEM_PADDING
  from openpilot.system.ui.widgets.toggle import WIDTH as SWITCH_W
  font = ImageFont.truetype(os.path.join(BASEDIR, "openpilot", "selfdrive", "assets", "fonts", "Inter-Medium.ttf"), round(50 * 1.16))
  room = (1560 - (ITEM_PADDING + ICON_SIZE + ITEM_PADDING) - SWITCH_W) * 0.95
  assert room == 1280 * 0.95
  words = _every_lka_word()
  assert words == {"", "active", "later", "still on", "idle", "error"}, words
  for w in words:
    for title in ("Allow Ford lane keeping as fallback" + (f" - {w}" if w else ""),
                  "No Lane Change Display" + (f" - display {w}" if w else ""), "Disable Smoother Speed Control"):
      assert font.getlength(title) <= room, title


def test_set_speed_assist_row_follows_a_switched_alpha_long(monkeypatch):
  """ssaactive2pnw: the Toggles page refreshes on every open, so the row follows Alpha Long without a restart of the UI."""
  import inspect
  for op_long in (False, True, False):
    me, _ = run_update(monkeypatch, "lightning", op_long=op_long)
    assert me._toggles["DisableSetSpeedAssist"].enabled is op_long
    assert me._grey_reason["DisableSetSpeedAssist"] == (None if op_long else "openpilot longitudinal control only")
  assert "self._update_toggles()" in inspect.getsource(T.TogglesLayout.show_event)
  assert "ui_state.update_params()" in inspect.getsource(T.TogglesLayout._update_toggles)


@pytest.mark.parametrize("car,op_long,owner", [("lightning", True, "TruckGap"), ("lightning", False, ""), ("tesla", True, "DialGap")])
def test_personality_text_says_that_the_cars_gap_setting_sets_the_distance(monkeypatch, car, op_long, owner):
  """fordgap2pnw, tesladial2pnw: on the Lightning with Alpha Long and on the Tesla the personality no longer sets the following distance."""
  monkeypatch.setattr(ui_state, "sm", ui_sm())
  me, _ = run_update(monkeypatch, car, op_long=op_long)
  assert me._personality_text == "LongitudinalPersonality" + owner
  src = inspect.getsource(T.TogglesLayout.__init__)
  assert src.index('self._personality_text = "LongitudinalPersonality"') < src.index("DESCRIPTIONS[self._personality_text]")
  assert not owner or "does not change the distance" in T.DESCRIPTIONS[me._personality_text]
