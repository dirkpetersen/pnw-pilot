"""port0113: every service, message field and param that our longitudinal modules name must exist.

Most reads in these modules sit in a `try` with a safe fallback, and some use getattr with a default. So after a rename in
log.capnp / car.capnp / services.py / params_keys.h the code still runs, but CES, ICBM or the police slowdown does nothing.
This test reads the source (ast), follows each message read to its type, and checks the names against the real schema."""
import ast
from pathlib import Path

import pytest

from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.cereal.services import SERVICE_LIST
from openpilot.common.params import Params, UnknownKeyName

LIB = Path(__file__).resolve().parents[1]
FILES = sorted(p for d in ("ces_pnw", "speedadjust_pnw", "vtsc_pnw") for p in (LIB / d).glob("*.py") if p.name != "__init__.py") + \
  [LIB / f"{n}.py" for n in ("accel_boost", "autostart_pnw", "coopsteer_pnw", "leadloss_pnw", "longitudinal_planner", "pnw_vehicle", "road_edge_pnw",
                             "setspeed_shadow_pnw", "stop_hold", "stopgo_pnw", "wheel_buttons_pnw", "ww_price_pnw")]

EVENT = log.Event.schema
# function arguments and attributes that hold a message
ARGS = {"car_state": car.CarState.schema, "CS": car.CarState.schema, "lead": log.RadarState.LeadData.schema,
        "model": log.ModelDataV2.schema, "dm": log.DriverMonitoringState.schema}
SM_MAPS = ("valid", "alive", "updated", "freq_ok", "recv_frame", "logMonoTime", "seen")
# upstream renamed these
OLD_NAMES = {"put_nonblocking", "put_bool_nonblocking", "livePose", "liveParameters", "liveDelay", "liveTorqueParameters"}


def is_sm(node):
  return (isinstance(node, ast.Name) and node.id == "sm") or (isinstance(node, ast.Attribute) and node.attr in ("sm", "_sign_sm"))


class Check(ast.NodeVisitor):
  def __init__(self, path):
    self.path, self.env, self.bad, self.fields, self.services, self.params = path, {}, [], set(), set(), set()

  def err(self, node, text):
    self.bad.append(f"{self.path.relative_to(LIB)}:{node.lineno}: {text}")

  def field(self, node, schema, name):
    """The type of schema.name; None when it is no struct or list of structs (or when the name is wrong: reported)."""
    if name in ("which", "to_bytes", "as_builder", "schema"):
      return None
    if name not in schema.fields:
      self.err(node, f"{schema.node.displayName.split(':')[-1]} has no field {name!r}")
      return None
    self.fields.add((schema.node.displayName, name))
    if schema.node.which() == "struct" and schema.fields[name].proto.which() == "group":
      return schema.fields[name].schema
    kind = schema.fields[name].proto.slot.type
    while kind.which() == "list":
      kind = kind.list.elementType
    if kind.which() != "struct":
      return None
    sub = schema.fields[name].schema
    while hasattr(sub, "elementType"):
      sub = sub.elementType
    return sub

  def type_of(self, node):
    if isinstance(node, ast.Name):
      return self.env.get(node.id)
    if isinstance(node, ast.Subscript):
      if is_sm(node.value):
        if isinstance(node.slice, ast.Constant):
          return self.field(node, EVENT, node.slice.value)
        return None
      return self.type_of(node.value)      # an element of a list
    if isinstance(node, ast.Attribute):
      base = self.type_of(node.value)
      return None if base is None else self.field(node, base, node.attr)
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == "getattr" and isinstance(node.args[1], ast.Constant):
      base = self.type_of(node.args[0])
      return None if base is None else self.field(node, base, node.args[1].value)
    return None

  def visit_FunctionDef(self, node):
    outer, self.env = self.env, dict(self.env)
    for a in node.args.args + node.args.kwonlyargs:
      self.env[a.arg] = ARGS.get(a.arg)
    self.generic_visit(node)
    self.env = outer

  def visit_Assign(self, node):
    self.generic_visit(node)
    for target in node.targets:
      pairs = zip(target.elts, node.value.elts, strict=True) if isinstance(target, ast.Tuple) and isinstance(node.value, ast.Tuple) and \
        len(target.elts) == len(node.value.elts) else [(target, node.value)]
      for t, v in pairs:
        if isinstance(t, ast.Name):
          self.env[t.id] = self.type_of(v)

  def visit_Attribute(self, node):
    if isinstance(node.ctx, ast.Load):
      self.type_of(node)
    if node.attr in OLD_NAMES:
      self.err(node, f"old name {node.attr!r}")
    self.generic_visit(node)

  def visit_Subscript(self, node):
    smap = isinstance(node.value, ast.Attribute) and node.value.attr in SM_MAPS and is_sm(node.value.value)
    if (smap or is_sm(node.value)) and isinstance(node.slice, ast.Constant):
      self.services.add(node.slice.value)
      if node.slice.value not in SERVICE_LIST:
        self.err(node, f"no service {node.slice.value!r}")
    self.type_of(node)
    self.generic_visit(node)

  def visit_Call(self, node):
    self.type_of(node)
    f = node.func
    if isinstance(f, ast.Attribute) and node.args and isinstance(node.args[0], ast.Constant) and isinstance(node.args[0].value, str) and \
       (f.attr.startswith(("put", "get_bool")) or (f.attr in ("get", "remove", "get_param_path") and "params" in ast.unparse(f.value))):
      self.params.add(node.args[0].value)
      try:
        Params().check_key(node.args[0].value)
      except UnknownKeyName:
        self.err(node, f"params_keys.h has no {node.args[0].value!r}")
    self.generic_visit(node)

  def visit_Constant(self, node):
    if isinstance(node.value, str) and node.value in OLD_NAMES:
      self.err(node, f"old name {node.value!r}")


def run(path, source=None):
  c = Check(path)
  c.visit(ast.parse(source if source is not None else path.read_text()))
  return c


@pytest.mark.parametrize("path", FILES, ids=lambda p: p.stem)
def test_all_names_exist(path):
  assert run(path).bad == []


def test_the_scan_sees_the_reads():
  """An empty scan also passes the test above, so pin what it must have found."""
  ces, sa = run(LIB / "ces_pnw/ces_pnw.py"), run(LIB / "speedadjust_pnw/speedadjust_controller.py")
  assert ces.services >= {"radarState", "modelV2", "carControl", "controlsState", "deviceMotion"}, ces.services
  assert sa.services >= {"carState", "carStatePnw", "modelV2"}, sa.services
  assert ces.params >= {"IcbmTarget", "CESStatus", "CurveBrain", "LastGPSPositionPnw", "MapTargetVelocities"}, ces.params
  assert sa.params >= {"SpeedAdjustTarget", "MapSpeedLimit", "LocationServices", "AutoSpeedReduce"}, sa.params
  names = {n for _, n in ces.fields | sa.fields}
  assert names >= {"present", "dRel", "vLead", "orientationNED", "lateralControlState", "speedLimitSign", "shouldStop", "vEgo"}, names


@pytest.mark.parametrize("line", [
  "sm['radarState'].leadOne.status", "sm['livePose']", "sm.valid['noSuchService']", "getattr(lead, 'status', False)",
  "params.put_nonblocking('IcbmTarget', {})",
  "params.get('NoSuchKey')", "car_state.cruiseState.speedLimitSign", "sm['modelV2'].leadsV3[0].noSuchField"])
def test_a_wrong_name_is_reported(line):
  assert len(run(LIB / "x.py", f"def f(sm, params, lead, car_state):\n  return {line}\n").bad) >= 1


def test_lateral_control_state_members():
  """The saturation telemetry looks the union member up by its name at run time."""
  from openpilot.selfdrive.controls.lib.ces_pnw import ces_pnw
  members = log.ControlsState.schema.fields["lateralControlState"].schema.fields
  assert [m for m in ces_pnw.CESController._SAT_UNION_MEMBERS if m not in members] == []


def test_note_fail_logs_each_place_once_also_for_a_missing_value(monkeypatch):
  """The run time half: an `except` with a fallback calls note_fail, so a wrong name is in the log once, not at 100 Hz and not silent."""
  from openpilot.selfdrive.controls.lib import pnw_vehicle
  logged = []
  monkeypatch.setattr(pnw_vehicle, "_noted_fails", set())
  monkeypatch.setattr(pnw_vehicle.cloudlog, "exception", logged.append)
  cs = car.CarState.new_message()
  for read in (lambda: None.x, lambda: None.x, lambda: cs.noSuchField, lambda: cs.noSuchField):   # a None at the start does not hide the wrong name
    try:
      read()
    except Exception:
      pnw_vehicle.note_fail("t", "carState")
  assert len(logged) == 2 and "NoneType" in logged[0] and "noSuchField" in logged[1], logged


def test_each_ces_toggle_that_cannot_be_read_is_logged(monkeypatch):
  from openpilot.selfdrive.controls.lib import pnw_vehicle
  from openpilot.selfdrive.controls.lib.ces_pnw import ces_pnw
  logged = []
  monkeypatch.setattr(pnw_vehicle, "_noted_fails", set())
  monkeypatch.setattr(pnw_vehicle.cloudlog, "exception", logged.append)
  for _ in range(2):
    ces_pnw._toggles_from_params(None)
  assert len(logged) == 5 and all(sum(k in m for m in logged) == 1 for k in ("CESCurves", "CESStops", "CESLowSpeed", "CESLead", "CESTurns"))


def test_a_model_without_a_path_says_that_the_curve_slowdown_is_off(monkeypatch):
  from openpilot.selfdrive.controls.lib import pnw_vehicle
  from openpilot.selfdrive.controls.lib.vtsc_pnw import vtsc_pnw
  logged = []
  monkeypatch.setattr(pnw_vehicle, "_noted_fails", set())
  monkeypatch.setattr(pnw_vehicle.cloudlog, "exception", logged.append)
  for _ in range(2):
    assert vtsc_pnw.curvatures_from_model(object()) == ([], []) and vtsc_pnw.apex_turn_direction(object()) == 0
    vtsc_pnw.polyline_curvature(object(), 47., -122., 100.)
    vtsc_pnw.polyline_curvature_at(object(), 47., -122., 100., 50.)
  assert len(logged) == 4, logged


def test_ces_reads_the_real_messages_without_a_fallback(monkeypatch):
  """The decision signals of CES and ICBM, built from messages of this schema: every value arrives and no `except` runs."""
  from openpilot.selfdrive.controls.lib.ces_pnw import ces_pnw
  failed = []
  monkeypatch.setattr(ces_pnw, "note_fail", lambda who, what: failed.append(what))
  lead = log.RadarState.LeadData.new_message(present=True, dRel=30., vLead=12.).as_reader()
  model = log.ModelDataV2.new_message(action={"shouldStop": True}).as_reader()
  sig = ces_pnw._signals_from(car.CarState.new_message(vEgo=20.).as_reader(), lead, model, {}, 0., 0.)
  assert failed == []
  assert sig["has_lead"] is True and sig["model_should_stop"] is True and sig["v_ego"] == 20.
