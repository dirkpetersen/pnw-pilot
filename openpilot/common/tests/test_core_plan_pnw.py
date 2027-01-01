"""coreplan3pnw: the core table against the code, by reading the code (Python by its syntax tree, C++ by its text)."""
import ast
import re
import subprocess
from pathlib import Path

import pytest

from openpilot.common.basedir import BASEDIR
from openpilot.common.core_plan_pnw import CAMERA_CORE, FIXED, INHERITED, MOVABLE, PROGRAMS, SCREEN, SCREEN_CORE, SMALL, program
from openpilot.system.manager.process import NativeProcess
from openpilot.system.manager.process_config import managed_processes

NATIVE = {"./camerad": "openpilot/system/camerad/main.cc", "./pandad": "openpilot/selfdrive/pandad/main.cc",
          "./loggerd": "openpilot/system/loggerd/loggerd.cc", "./encoderd": "openpilot/system/loggerd/encoderd.cc",
          "mapd": "openpilot/system/mapd/installer.py"}
OTHER = {   # they set cores too, but are no program of the table
  "openpilot/common/realtime.py", "openpilot/common/util.cc", "openpilot/common/util.h",   # the functions themselves
  "openpilot/system/ui/lib/helper_cores.py",              # the UI's other threads, tested below
  "openpilot/common/hardware/comma/hardware.py",          # the kernel's spi0 thread, on pandad's core
  "openpilot/system/manager/build.py", "openpilot/selfdrive/modeld/SConscript",   # the build, before manager
  "openpilot/system/ui/mici_setup.py", "openpilot/system/ui/mici_updater.py",     # setup and updater screens
}
SETS_CORES = re.compile(r"config_realtime_process\(|set_core_affinity\(|sched_setaffinity\(|\btaskset\b|pthread_setaffinity")
SETS_PRIORITY = re.compile(r"config_realtime_process\(|set_realtime_priority\(|sched_setscheduler\(|\bchrt\b")


def source(name: str) -> str | None:
  if name in NATIVE:
    return NATIVE[name]
  return name.replace(".", "/") + ".py" if name.startswith("openpilot.") else None


def text(file: str) -> str:
  """Without comments, so that a setting that is commented out does not count."""
  code = (Path(BASEDIR) / file).read_text()
  return re.sub(r"//.*", "", code) if file.endswith((".cc", ".h")) else re.sub(r"(?m)^\s*#.*", "", code)


def cores_in_code(file: str) -> set[int]:
  """Every core that the file asks for, with a number or with a name that it gives a number."""
  if file.endswith(".cc"):
    calls = re.findall(r"set_core_affinity\((\{[\d, ]+\})?", text(file))
    assert all(calls), f"{file}: not a list of numbers"
    return {core for call in calls for core in ast.literal_eval(call)}
  tree, named, cores = ast.parse(text(file)), {}, set()

  def numbers(node):
    if isinstance(node, ast.Name):
      node = named[node.id]
    found = ast.literal_eval(node)
    return {found} if isinstance(found, int) else set(found)
  for node in tree.body:
    if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name):
      named[node.targets[0].id] = node.value
  for node in ast.walk(tree):
    if isinstance(node, ast.Call):
      call = node.func.attr if isinstance(node.func, ast.Attribute) else getattr(node.func, "id", "")
      if call in ("config_realtime_process", "set_core_affinity", "sched_setaffinity"):   # KeyError: a name without a number
        cores |= numbers(node.args[call == "sched_setaffinity"])
  return cores


def files_with(pattern: re.Pattern) -> set[str]:
  files = subprocess.run(["git", "ls-files", "--cached", "--others", "--exclude-standard", "openpilot"], cwd=BASEDIR, capture_output=True, text=True,
                         check=True).stdout.split("\n")
  files = [f for f in files if f.endswith((".py", ".cc", ".h", ".sh", "SConscript")) and "/test" not in f and (Path(BASEDIR) / f).is_file()]
  assert len(files) > 400, "this must read the whole tree"
  return {f for f in files if pattern.search(text(f))}


def test_every_process_is_in_the_table_and_the_table_has_no_other():
  ours = {"./manager.py", "openpilot.system.athena.athenad", "tailscaled"}   # manager, and children of children
  managed = {p.name if p.name == "mapd" else p.cmdline[0] if isinstance(p, NativeProcess) else p.module for p in managed_processes.values()}
  assert managed - set(PROGRAMS) == set(), "a new process: give it a row in common/core_plan_pnw.py"
  assert set(PROGRAMS) - managed == ours


def test_the_table_and_the_code_agree():
  settings = files_with(SETS_CORES) - OTHER
  sources = {source(name): name for name in PROGRAMS if source(name)}
  assert settings <= set(sources), "a file sets cores and is no program of the table"
  for file, name in sources.items():
    if file not in settings:
      assert PROGRAMS[name].cores == INHERITED, f"{name} sets no cores"
    elif name == "openpilot.system.jetlink_pnw.shadowd":
      from openpilot.system.jetlink_pnw import shadowd
      assert PROGRAMS[name].cores == {shadowd.CORE}
    else:
      assert cores_in_code(file) == PROGRAMS[name].cores, name
    assert bool(SETS_PRIORITY.search(text(file))) == PROGRAMS[name].realtime, name


def test_nothing_real_time_shares_the_core_of_camerad():
  assert PROGRAMS["./camerad"].cores == {CAMERA_CORE}
  assert [name for name, p in PROGRAMS.items() if p.realtime and CAMERA_CORE in p.cores] == []
  camerad = [f for f in files_with(SETS_PRIORITY) if f.startswith("openpilot/system/camerad/")]
  assert camerad == [], "camerad at a real-time priority crashed the kernel (2026-12-31)"


def test_only_the_screen_is_on_core_1():
  assert [(name, p.cores) for name, p in PROGRAMS.items() if p.kind == SCREEN] == [("openpilot.selfdrive.ui.ui", {SCREEN_CORE})]
  others = [p for p in PROGRAMS.values() if SCREEN_CORE in p.cores and p.kind != SCREEN]
  assert all(p.cores in (SMALL, INHERITED) for p in others)   # until the layout changes: those that float over it


def test_what_drives_the_car_is_never_movable():
  assert {p.kind for p in PROGRAMS.values()} == {FIXED, SCREEN, MOVABLE}
  movable_and_realtime = [name for name, p in PROGRAMS.items() if p.kind == MOVABLE and p.realtime]
  assert movable_and_realtime == ["./encoderd"] and PROGRAMS["./encoderd"].cores <= {2, 3}


@pytest.mark.parametrize("name", ["openpilot.system.loggerd.uploader", "mapd", "openpilot.system.mapd.mapd_configd",
                                  "openpilot.system.location_services.location_servicesd"])
def test_uploads_maps_and_location_services_stay_on_cores_2_and_3(name):
  assert PROGRAMS[name].cores == {2, 3}, "0: network interrupts, 1: screen, 4-7: driving, and offline in Park"


def test_location_services_sets_its_cores_before_it_starts_a_thread(mocker):
  from openpilot.system.location_services import location_servicesd
  cores = mocker.patch.object(location_servicesd, "set_core_affinity")
  mocker.patch("threading.Thread.start", side_effect=InterruptedError)   # the first thread ends main()
  with pytest.raises(InterruptedError):
    location_servicesd.main()
  cores.assert_called_once_with([2, 3])


@pytest.mark.parametrize("cmdline, name", [
  (["openpilot.selfdrive.car.card"], "openpilot.selfdrive.car.card"),
  (["./camerad"], "./camerad"),
  (["./pandad", "SERIAL"], "./pandad"),
  (["python3", "./manager.py"], "./manager.py"),
  (["python", "-m", "openpilot.system.athena.manage_athenad"], "openpilot.system.athena.manage_athenad"),
  (["/data/mapd/mapd-r25"], "mapd"),
  (["/data/pnw/tailscale/tailscaled", "--state=x"], "tailscaled"),
  (["sudo", "/data/pnw/tailscale/tailscaled"], None),
  (["python3", "-c", "x"], None),
  ([], None),
])
def test_the_name_of_a_running_process(cmdline, name):
  assert program(cmdline) == name
