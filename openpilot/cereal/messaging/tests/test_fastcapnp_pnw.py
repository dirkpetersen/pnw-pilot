"""fastcapnp3pnw: fastcapnp/ (comma's library) serves `import capnp`, and pycapnp of the venv takes over when it cannot."""
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

import capnp
from openpilot.cereal import CEREAL_PATH, opendbc_import_path
from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.selfdrive.selfdrived.alertmanager import set_offroad_alert
from openpilot.system.manager import manager

ROOT = Path(BASEDIR)
# of the wheels in fastcapnp/PNW-ORIGIN.md
EXTENSIONS = {
  "_core.cpython-312-aarch64-linux-gnu.so": "8aed2eb40d6e8ea336a3766e82f6a6ea22e8145eb0560dd056cda0784f9ae466",
  "_core.cpython-312-x86_64-linux-gnu.so": "dfc90d0ba51f14e4e5178e454420cf9f5175fa6e7e16f1f67e69d34dee0fa3b9",
}
SCHEMAS = [os.path.join(d, f) for d in (CEREAL_PATH, opendbc_import_path) for f in sorted(os.listdir(d)) if f.endswith(".capnp")]

# What our code does with messages, where two libraries could differ. Prints JSON: each step, its result or its exception type.
STEPS = r'''
import gc, json, math, sys
import numpy as np
import capnp
from opendbc.car.structs import car
from openpilot.cereal import custom, log, messaging
from openpilot.cereal.services import SERVICE_LIST

out = {"library": capnp.__name__}
def step(name, f):
  try:
    out[name] = repr(f())
  except Exception as e:
    out[name] = type(e).__name__
def read(m):
  return messaging.log_from_bytes(m.to_bytes(), type_of[id(m)])
def make(struct, **kw):
  m = struct.new_message(**kw)
  type_of[id(m)] = struct
  keep.append(m)
  return m
type_of, keep = {}, []
Gear = car.CarState.GearShifter

builder = make(car.CarState, gearShifter="park", vEgo=3.3, buttonEvents=[{"type": "accelCruise", "pressed": True}])
for where, cs in (("builder", builder), ("reader", read(builder)), ("live reader", builder.as_reader())):
  g = cs.gearShifter
  step(f"{where} enum", lambda g=g: [str(g), f"{g}", g.raw, g == Gear.park, g == "park", str(g) == "GearShifter.park", g in (Gear.park, Gear.drive), g is None])
  step(f"{where} enum as a key", lambda g=g: [{Gear.park: 1}.get(g), {"park": 1}.get(g), g in {"park"}])
  step(f"{where} enum to int", lambda g=g: int(g))
  step(f"{where} button", lambda cs=cs: [(str(b.type), b.type.raw, b.pressed) for b in cs.buttonEvents])
  step(f"{where} wrong name", lambda cs=cs: cs.nope)
  step(f"{where} getattr default", lambda cs=cs: [getattr(cs, "nope", 7), hasattr(cs, "nope")])
  step(f"{where} to_dict", lambda cs=cs: cs.to_dict())
step("write to a reader", lambda: setattr(read(builder), "vEgo", 1.))
step("enumerants", lambda: [log.OnroadEvent.EventName.schema.enumerants, custom.OnroadEventPnw.EventName.schema.enumerants])
step("schema", lambda: [log.OnroadEvent.schema.node.id, list(car.CarControl.Actuators.schema.fields.keys())])

values = {"float": 1.5, "nan": math.nan, "inf": math.inf, "int": 3, "minus": -3, "2**33": 2**33, "2**64": 2**64, "1e300": 1e300, "bool": True, "none": None,
          "numpy float64": np.float64(1.5),
          "numpy float32": np.float32(1.5), "numpy int": np.int64(3), "numpy bool": np.bool_(True),
          "str": "x", "list": [1.], "dict": {}}
fields = {"float": (car.CarState, "vEgo"), "double": (log.GpsLocationData, "latitude"), "uint32": (car.CarParams, "alternativeExperience"),
          "bool": (car.CarState, "brakePressed"), "enum": (car.CarState, "gearShifter"), "text": (car.CarParams, "carFingerprint"),
          "struct": (car.CarState, "cruiseState"), "float list": (log.XYZTData, "x")}
for f, (struct, name) in fields.items():
  for v, value in values.items():
    def put(struct=struct, name=name, value=value):
      m = make(struct)
      setattr(m, name, value)
      return m.to_bytes().hex()
    step(f"{f} = {v}", put)

x = read(make(log.XYZTData, x=[1., 2.25, 3.3, math.nan])).x
step("list", lambda: [len(x), x[0], x[-1], x[np.int64(1)], list(x), 2.25 in x, bool(x), np.array(x).dtype,
                      np.array(x).tolist(), np.array(x, dtype=np.float32).tolist()])
step("list math", lambda: [np.interp(0.5, [0, 1, 2, 3], x), (np.array(x) * 2).tolist(), np.isfinite(x).tolist()])
step("list end", lambda: x[4])
step("list slice", lambda: x[0:2])
step("empty list", lambda: [bool(read(make(log.XYZTData)).x), list(read(make(log.XYZTData)).x)])

def message(service):
  m = messaging.new_message(service, 2) if service in ("can", "sendcan") else messaging.new_message(service)
  m.logMonoTime = 5
  return m.to_bytes()
for s in SERVICE_LIST:
  step(f"service {s}", lambda s=s: [message(s).hex(), messaging.log_from_bytes(message(s)).to_dict()])
step("unknown service", lambda: messaging.new_message("nope"))
step("other member of the union", lambda: messaging.log_from_bytes(message("carState")).carControl)
for name, data in {"empty": b"", "7 bytes": bytes(7), "cut": message("carState")[:-8], "ff": b"\xff" * 64}.items():
  step(f"bad message: {name}", lambda data=data: messaging.log_from_bytes(data).which())

# a part of a message that is kept (lane centering does it for some cycles) stays as it was when the message is gone and memory is used again
def kept():
  m = messaging.new_message("modelV2")
  m.modelV2.init("laneLines", 4)
  m.modelV2.laneLines[1].y = [1.5] * 33
  line = messaging.log_from_bytes(m.to_bytes()).modelV2.laneLines[1]
  live = m.as_reader().modelV2.laneLines[1]
  del m
  gc.collect()
  fill = [messaging.log_from_bytes(message("modelV2")) for _ in range(300)]
  return [list(line.y), list(live.y), len(fill)]
step("kept part", kept)
json.dump(out, sys.stdout)
'''


def run(code: str, root: Path = ROOT, **env: str) -> subprocess.CompletedProcess:
  path = os.pathsep.join(str(root / p) for p in (".", "msgq_repo", "opendbc_repo"))
  return subprocess.run([sys.executable, "-c", code], cwd=root, env=os.environ | {"PYTHONPATH": path} | env, capture_output=True, text=True, timeout=120)


@pytest.fixture
def other_root(tmp_path):
  """A tree with the same code, and a fastcapnp/ that the test may break"""
  for p in ("openpilot", "msgq_repo", "opendbc_repo"):
    (tmp_path / p).symlink_to(ROOT / p)
  for p in ("capnp", "fastcapnp"):
    shutil.copytree(ROOT / p, tmp_path / p)
  return tmp_path


def test_in_use_and_files_unchanged():
  assert capnp.__name__ == "fastcapnp" and Path(capnp.__file__).parent == ROOT / "fastcapnp"
  assert sys.modules["capnp.lib.capnp"] is capnp.lib.capnp
  for name, sha in EXTENSIONS.items():
    assert hashlib.sha256((ROOT / "fastcapnp" / name).read_bytes()).hexdigest() == sha, name


@pytest.mark.parametrize("path", SCHEMAS, ids=os.path.basename)
def test_schema(path):
  """fastcapnp compiles a struct at its first use, so an error in one would show only on the road"""
  capnp.load(path, imports=[opendbc_import_path], check=True)


def test_same_as_pycapnp():
  fast, old = run(STEPS), run(STEPS, PNW_PYCAPNP="1")
  assert fast.returncode == 0 and old.returncode == 0, fast.stderr + old.stderr
  fast, old = json.loads(fast.stdout), json.loads(old.stdout)
  assert (fast.pop("library"), old.pop("library")) == ("fastcapnp", "capnp")
  assert len(fast) > 250 and fast["float = numpy float64"] == "KjException" and "1.5, 1.5" in fast["kept part"]
  assert {k: (v, old.get(k)) for k, v in fast.items() if v != old.get(k)} == {}


USES = "import capnp; from openpilot.cereal import messaging; messaging.log_from_bytes(messaging.new_message('carState').to_bytes()); print(capnp.__name__)"


@pytest.mark.parametrize("damage", ["extension", "bad extension", "python file"])
def test_fallback_is_loud(other_root, damage):
  lib = other_root / "fastcapnp"
  ok = run(USES, other_root)
  assert (ok.stdout, ok.stderr) == ("fastcapnp\n", "")
  for so in lib.glob("_core*"):
    if damage == "extension":
      so.unlink()
    elif damage == "bad extension":
      so.write_bytes(b"x" * 5000)
  if damage == "python file":
    (lib / "lib/capnp.py").write_text("raise RuntimeError('damaged')")
  bad = run(USES, other_root)
  assert bad.stdout == "capnp\n", bad.stderr
  assert "!! fastcapnp does not load" in bad.stderr and "Traceback" in bad.stderr


HANG = "import time\ntime.sleep(60)\n"
CRASH = "import os, signal\nos.kill(os.getpid(), signal.SIGSEGV)\n"
NO_EVENT = "_load = load\ndef load(*a, **k):\n  m = _load(*a, **k)\n  m.__dict__.pop('Event', None)\n  return m\n"


@pytest.mark.parametrize("damage, code", [("", 0), ("cut extension", 135), (CRASH, 139), (NO_EVENT, 1), (HANG, 124)],
                         ids=["good", "cut extension", "crash", "no Event", "hang"])
def test_launch_script_tries_the_library_first(other_root, damage, code):
  """Python cannot catch a crash in the library, so launch_chffrplus.sh tries it before build.py and manager, and sets PNW_PYCAPNP"""
  lib = other_root / "fastcapnp"
  if damage == "cut extension":
    for so in lib.glob("_core*"):
      so.write_bytes(so.read_bytes()[:5000])
  else:
    (lib / "__init__.py").write_text((lib / "__init__.py").read_text() + damage)
  launch = (ROOT / "launch_chffrplus.sh").read_text()
  check = re.search(r"^function check_fastcapnp \{.*?^\}", launch, re.M | re.S)
  start = launch[launch.index("  # start manager\n"):]
  assert check and re.findall(r"^ *(check_fastcapnp|\./\w+\.py)", start, re.M) == ["check_fastcapnp", "./build.py", "./manager.py"]
  assert "timeout 60" in check[0]
  function = check[0].replace("timeout 60", "timeout 2") if damage == HANG else check[0]
  env = {"PATH": f"{Path(sys.executable).parent}:{os.environ['PATH']}",
         "PYTHONPATH": ":".join(str(other_root / p) for p in (".", "msgq_repo", "opendbc_repo"))}
  script = f'{function}\ncheck_fastcapnp\necho "PNW_PYCAPNP=$PNW_PYCAPNP"\npython3 -c "{USES}"'
  r = subprocess.run(["bash", "-c", script], cwd=other_root, env=env, capture_output=True, text=True, timeout=120)
  assert r.stdout.splitlines()[-1] == ("capnp" if damage else "fastcapnp"), r.stderr
  assert (f"!! fastcapnp test exited {code} " in r.stdout) == bool(damage), r.stdout
  assert ("PNW_PYCAPNP=failed\n" if damage else "PNW_PYCAPNP=\n") in r.stdout


@pytest.mark.parametrize("library, env, shown", [("fastcapnp", None, False), ("capnp", None, True), ("capnp", "failed", True), ("capnp", "1", False)])
def test_manager_shows_an_alert(monkeypatch, library, env, shown):
  """No value: the shim took pycapnp. "failed": the launch script did. "1": a person did."""
  key, params = "Offroad_FastcapnpNotInUse", Params()
  set_offroad_alert(key, not shown)
  monkeypatch.setattr(manager, "capnp", SimpleNamespace(__name__=library))
  monkeypatch.setenv("PNW_PYCAPNP", env) if env else monkeypatch.delenv("PNW_PYCAPNP", raising=False)
  manager.report_fastcapnp()
  assert (params.get(key) is not None) == shown
