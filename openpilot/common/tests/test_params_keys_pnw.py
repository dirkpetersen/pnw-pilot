"""port0113: the params table keeps every key of 3devpnw, and our code uses only keys that somebody writes.

clearAll() deletes the file of each key that is not in params_keys.h at the first manager start. A key of 3devpnw that is missing here
is a setting of the driver that is lost, also for the way back. fixtures/params_keys_0111_pnw.txt is the table of 3devpnw 0fcd8fb291:
name, type, flags, default as it is in the C++ text ("-": none).
"""
import re
from pathlib import Path

from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params, ParamKeyType

COMMON = Path(BASEDIR) / "openpilot/common"
FIXTURE = Path(__file__).parent / "fixtures/params_keys_0111_pnw.txt"
ENTRY = re.compile(r'^\s*\{"(\w+)",\s*\{([^,}]*),\s*(\w+)(?:,\s*(.+?))?\}\},?', re.M)

# upstream changed these
CHANGED = {
  "LastGPSPosition": ("BYTES", "PERSISTENT"),  # ours is LastGPSPositionPnw now
  "IsOnroad": ("BOOL", "CLEAR_ON_MANAGER_START"),  # nothing writes it here, so an old value must not stay
  **dict.fromkeys(("ControlsReady", "FirmwareQueryDone", "ObdMultiplexingChanged", "ObdMultiplexingEnabled"),
                  ("BOOL", "CLEAR_ON_MANAGER_START|CLEAR_ON_ONROAD_TRANSITION|CLEAR_ON_OFFROAD_TRANSITION")),
}

# expdefault3pnw: absent = no tap in this drive. manager_init writes every default, so this key may have none
CHANGED["CESButtonState"] = ("INT", "CLEAR_ON_MANAGER_START|CLEAR_ON_IGNITION_ON")
NO_DEFAULT = {"CESButtonState"}

# registered only for the way back: nothing writes them, a reader gets an old value and no error
DEAD = {"ApiCache_Device", "IsOnroad", "IsTakingSnapshot", "LiveParameters", "Offroad_IsTakingSnapshot", "Offroad_NeosUpdate",
        "Offroad_NoFirmware", "PandaSomResetTriggered", "PandaSignatures", "RecordAudioFeedback"}

# a call on something that is named params or Params(): Python and C++
USE = re.compile(r'params\w*(?:\(\))?(?:\.|->)(?:get|get_bool|get_type|get_default_value|put|put_bool|remove|getBool|putBool|putNonBlocking|'
                 + r'putBoolNonBlocking)\(\s*["\'](\w+)["\']', re.I)


def _table():
  rows = ENTRY.findall((COMMON / "params_keys.h").read_text())
  return {name: (typ, flags.replace(" ", ""), default) for name, flags, typ, default in rows}


def _uses():
  uses = {}
  for path in (Path(BASEDIR) / "openpilot").rglob("*"):
    rel = path.relative_to(BASEDIR)
    if path.suffix not in (".py", ".cc", ".h") or "test" in rel.as_posix():
      continue
    if rel.as_posix() == "openpilot/tools/lib/auth.py":  # its params are those of a URL
      continue
    for key in USE.findall(path.read_text(errors="replace")):
      uses.setdefault(key, set()).add(rel.as_posix())
  return uses


def test_every_key_of_3devpnw_is_registered_as_it_was():
  table = _table()
  rows = [line.split(" ", 3) for line in FIXTURE.read_text().splitlines()]
  assert len(rows) == 250
  for name, typ, flags, default in rows:
    want = CHANGED.get(name, (typ, flags))
    assert name in table, f"{name} is not registered: its value is deleted at the first start"
    assert table[name] == (*want, "" if default == "-" or name in NO_DEFAULT else default), name


def test_the_library_was_built_from_this_table():
  params, table = Params(), _table()
  assert {k.decode() for k in params.all_keys()} == set(table)
  for name, (typ, _, _) in table.items():
    assert params.get_type(name) == ParamKeyType[typ], name


def test_code_uses_only_registered_keys_that_somebody_writes():
  table, uses = _table(), _uses()
  assert len(uses) > 150, "the search finds too few keys, it is broken"
  unknown = {k: sorted(v) for k, v in uses.items() if k not in table}
  assert unknown == {}, "raises UnknownKeyName in Python, reads as empty without an error in C++"
  assert {k: sorted(v) for k, v in uses.items() if k in DEAD} == {}, "nothing writes these any more"
