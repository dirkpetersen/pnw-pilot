"""coreplan3pnw: which program belongs on which CPU cores (docs/pnw/COREPLAN2PNW.md). The programs set their cores themselves; this table does not
change them. common/tests/test_core_plan_pnw.py fails when it and the code differ, and when a process is missing here."""
import os
from typing import NamedTuple

FIXED = "fixed"       # driving depends on its timing or its place: only reported
SCREEN = "screen"     # the render thread of the UI: only reported
MOVABLE = "movable"   # may be moved to other cores, also while driving (owner, 2026-12-31)

SCREEN_CORE = 1       # only the render thread
CAMERA_CORE = 6       # camerad has no real-time priority and must never get one, so nothing real-time may be here


class Program(NamedTuple):
  cores: frozenset[int]
  kind: str
  realtime: bool = False


def _on(*cores: int) -> frozenset[int]:
  return frozenset(cores)


SMALL = _on(0, 1, 2, 3)
INHERITED = _on(0, 1, 2, 3, 4, 5)   # no setting of its own: where the kernel put these (rlogs of 2026-12-31), mostly 5

# by the name that program() gives
PROGRAMS: dict[str, Program] = {
  "openpilot.selfdrive.ui.ui": Program(_on(SCREEN_CORE), SCREEN, True),

  "openpilot.selfdrive.car.card": Program(_on(4), FIXED, True),
  "openpilot.selfdrive.controls.controlsd": Program(_on(4), FIXED, True),
  "openpilot.selfdrive.selfdrived.selfdrived": Program(_on(4), FIXED, True),
  "openpilot.selfdrive.controls.plannerd": Program(_on(5), FIXED, True),
  "openpilot.selfdrive.controls.radard": Program(_on(5), FIXED, True),
  "./camerad": Program(_on(CAMERA_CORE), FIXED),
  "openpilot.system.jetlink_pnw.shadowd": Program(_on(6), FIXED),
  "openpilot.selfdrive.modeld.modeld": Program(_on(7), FIXED, True),
  "openpilot.selfdrive.modeld.dmonitoringmodeld": Program(_on(7), FIXED, True),
  "openpilot.system.sensord.sensord": Program(_on(2), FIXED, True),
  "./pandad": Program(_on(3), FIXED, True),

  "openpilot.selfdrive.locationd.locationd": Program(SMALL, FIXED, True),
  "openpilot.selfdrive.locationd.calibrationd": Program(SMALL, FIXED, True),
  "openpilot.selfdrive.locationd.torqued": Program(SMALL, FIXED, True),
  "openpilot.selfdrive.locationd.paramsd": Program(SMALL, FIXED, True),
  "openpilot.selfdrive.locationd.lagd": Program(SMALL, FIXED, True),
  "openpilot.selfdrive.monitoring.dmonitoringd": Program(SMALL, FIXED, True),

  "./encoderd": Program(_on(3), MOVABLE, True),
  "./loggerd": Program(SMALL, MOVABLE),
  "openpilot.system.loggerd.uploader": Program(_on(2, 3), MOVABLE),
  "mapd": Program(_on(2, 3), MOVABLE),   # set by installer.py, which becomes mapd
  "openpilot.system.mapd.mapd_configd": Program(_on(2, 3), MOVABLE),
  "openpilot.system.location_services.location_servicesd": Program(_on(2, 3), MOVABLE),
  "openpilot.system.athena.athenad": Program(SMALL, MOVABLE),   # child of manage_athenad

  # no setting of their own
  **dict.fromkeys((
    "./manager.py",
    "openpilot.selfdrive.pandad.pandad",
    "openpilot.system.hardware.hardwared",
    "openpilot.system.timed",
    "openpilot.system.qcomgpsd.qcomgpsd",
    "openpilot.system.ubloxd.ubloxd",
    "openpilot.system.ubloxd.pigeond",
    "openpilot.system.jetlink_pnw.adapter",
    "openpilot.system.camerad.webcam.camerad",
    "openpilot.tools.joystick.joystickd",
    "openpilot.tools.joystick.joystick_control",
    "openpilot.tools.longitudinal_maneuvers.maneuversd",
    "openpilot.tools.lateral_maneuvers.lateral_maneuversd",
  ), Program(INHERITED, FIXED)),
  **dict.fromkeys((
    "openpilot.selfdrive.ui.soundd",
    "openpilot.system.micd",
    "openpilot.system.loggerd.deleter",
    "openpilot.system.curvedb.curvedb_updated",
    "openpilot.selfdrive.navigation.navd",
    "openpilot.selfdrive.navigation.mapsd",
    "openpilot.system.updated.updated",
    "openpilot.system.networkd.network_arbiterd",
    "openpilot.system.logmessaged",
    "openpilot.system.proclogd",
    "openpilot.system.journald",
    "openpilot.system.tombstoned",
    "openpilot.system.athena.manage_athenad",
    "openpilot.system.webrtc.webrtcd",
    "openpilot.system.tailscale.tailscale_pnw",
    "tailscaled",   # child of tailscale_pnw, as root
  ), Program(INHERITED, MOVABLE)),
}


def program(cmdline: list[str]) -> str | None:
  """The name in PROGRAMS of a process with this /proc/<pid>/cmdline, or None: not one of ours."""
  if "-m" in cmdline[1:2]:   # python -m module
    cmdline = cmdline[2:]
  elif cmdline[1:2] == ["./manager.py"]:
    cmdline = cmdline[1:]
  if not cmdline:
    return None
  file = os.path.basename(cmdline[0])
  name = "mapd" if file.startswith("mapd-") else file if file == "tailscaled" else cmdline[0]
  return name if name in PROGRAMS else None
