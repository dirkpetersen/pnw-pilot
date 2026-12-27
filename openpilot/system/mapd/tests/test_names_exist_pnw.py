"""port0113: every param, service and import that the map, curve DB, location and GPS files use must exist in this tree.

The rebase from 0.11.1 renamed or removed many of them (IsOnroad, put_nonblocking, livePose, system.hardware). Most of
those reads sit inside `except` blocks of background programs, so a missing name looks like "no data" and nothing fails.
The names are read from the source by script: a new use, or the next upstream rename, is checked without editing a list.
"""
import ast
import importlib
import re
from pathlib import Path

import pytest

from openpilot.cereal import log
from openpilot.cereal.services import SERVICE_LIST
from openpilot.common.params import Params

ROOT = Path(__file__).resolve().parents[3]   # openpilot/
FILES = sorted(p for d in ("system/mapd", "system/curvedb", "system/location_services", "system/qcomgpsd", "tools/curvedb",
                           "tools/curveshape", "tools/curvebrain") for p in (ROOT / d).glob("*.py"))
FILES += [ROOT / "tools" / n for n in ("curvedb_telemetry_check.py", "ces2_replay.py", "washouts.py")]

PARAM_CALLS = {"get", "get_bool", "put", "put_bool", "remove", "_bool", "read_param"}
PARAM_KEY = re.compile(r"[A-Z][A-Za-z0-9]*[a-z][A-Za-z0-9]*")
SERVICE_CALLS = {"SubMaster", "PubMaster", "sub_sock", "pub_sock", "new_message", "send"}
SM_DICTS = {"alive", "updated", "valid", "seen", "recv_time", "recv_frame", "logMonoTime"}
GONE = {"put_nonblocking", "put_bool_nonblocking", "IsOnroad"}
OLD_LOG_NAMES = {"livePose"}   # v2_extract also reads logs with a 0.11.1 schema


def _strings(node):
  return {n.value for n in ast.walk(node) if isinstance(n, ast.Constant) and isinstance(n.value, str)}


def names_of(source: str):
  """(param keys, services, log events, imports, attributes and strings that are gone) used by one source text."""
  params, services, events, imports, gone = set(), set(), set(), set(), set()
  for n in ast.walk(ast.parse(source)):
    if isinstance(n, ast.Call):
      f = n.func.attr if isinstance(n.func, ast.Attribute) else getattr(n.func, "id", "")
      if f in PARAM_CALLS and n.args and isinstance(n.args[0], ast.Constant) and PARAM_KEY.fullmatch(str(n.args[0].value)):
        params.add(n.args[0].value)
      if f in SERVICE_CALLS and n.args:
        services |= _strings(n.args[0])
    elif isinstance(n, ast.Subscript):
      v = n.value
      if (isinstance(v, ast.Name) and v.id == "sm") or (isinstance(v, ast.Attribute) and v.attr in SM_DICTS):
        services |= _strings(n.slice)
    elif isinstance(n, ast.Compare) and isinstance(n.left, ast.Name) and n.left.id == "w":   # w = m.which()
      events |= set().union(*(_strings(c) for c in n.comparators))
    elif isinstance(n, ast.ImportFrom) and n.module and n.module.split(".")[0] in ("openpilot", "opendbc", "cereal"):
      imports |= {(n.module, a.name) for a in n.names}
    if isinstance(n, ast.Attribute) and n.attr in GONE:
      gone.add(n.attr)
    if isinstance(n, ast.Constant) and n.value in GONE:
      gone.add(n.value)
  return params, services, events, imports, gone


def test_the_scan_finds_what_we_know_is_there():
  """An empty scan would pass everything."""
  found = {p.name: names_of(p.read_text()) for p in FILES}
  assert len(FILES) > 20
  assert {"LastGPSPositionPnw", "MapSpeedLimit", "CarGps", "RefreshLocationMap", "DisableMapdCarGps"} <= found["mapd_configd.py"][0]
  assert {"mapdOut", "mapdExtendedOut", "mapdIn", "gpsLocationExternal"} <= found["mapd_configd.py"][1]
  assert {"IsOffroad", "GearPark"} <= found["swap.py"][0] and {"IsOffroad", "DongleId"} <= found["curvedb_updated.py"][0]
  assert {"qcomGnss", "gpsLocation"} <= found["qcomgpsd.py"][1] and "deviceState" in found["location_servicesd.py"][1]
  assert {"carState", "mapdOut"} <= found["v2_extract.py"][2]


def test_the_scan_sees_each_kind_of_old_name():
  p, s, e, i, g = names_of('params.get_bool("IsOnroad"); mem.put_nonblocking("A", 1); messaging.SubMaster(["livePose"])\n' +
                           'if w == "roadEncodeData": pass\nfrom openpilot.system.hardware import TICI')
  assert p == {"IsOnroad"} and s == {"livePose"} and e == {"roadEncodeData"} and g == {"IsOnroad", "put_nonblocking"}
  assert i == {("openpilot.system.hardware", "TICI")}


@pytest.mark.parametrize("path", FILES, ids=lambda p: str(p.relative_to(ROOT)))
def test_names_exist(path, tmp_path):
  params, services, events, imports, gone = names_of(path.read_text())
  assert not gone, f"removed upstream: {gone}"
  store = Params(str(tmp_path))
  registered = {k.decode() for k in store.all_keys()}
  assert not params - registered, "not in params_keys.h"
  assert not services - set(SERVICE_LIST), "not in services.py"
  assert not events - OLD_LOG_NAMES - set(log.Event.schema.union_fields), "not in log.capnp"
  for module, name in sorted(imports):
    assert module.split(".")[0] != "cereal", f"{module}: use openpilot.cereal"
    if not hasattr(importlib.import_module(module), name):
      importlib.import_module(f"{module}.{name}")   # raises ModuleNotFoundError
