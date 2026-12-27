import os
import operator
import platform
import signal
import time

from opendbc.car.structs import car
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.common.hardware import PC, COMMA_HARDWARE
from openpilot.system.manager.process import PythonProcess, NativeProcess, DaemonProcess
from openpilot.system.manager.park_record_gate import ParkRecordGate
from openpilot.system.mapd.installer import MAPD_BINARY, MAPD_CMD
from openpilot.system.jetlink_pnw import adapter as jetlink

WEBCAM = os.getenv("USE_WEBCAM") is not None

def driverview(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started or params.get_bool("IsDriverViewEnabled")

def notcar(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and CP.notCar

def iscar(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and not CP.notCar

def _card_alive() -> bool:
  card = managed_processes["card"]
  return card.proc is not None and card.proc.is_alive()

# parknorec2pnw: no route segments while the shifter is in Park (system/manager/park_record_gate.py).
# One instance for the manager's lifetime -- it carries the Park hysteresis timer between ticks.
PARK_RECORD_GATE = ParkRecordGate(_card_alive)

def logging(started: bool, params: Params, CP: car.CarParams) -> bool:
  run = (not CP.notCar) or not params.get_bool("DisableLogging")
  hold = PARK_RECORD_GATE.update(started, params)   # evaluated every tick, so the timer resets offroad
  return started and run and not hold

def ublox_available() -> bool:
  return os.path.exists('/dev/ttyHS0') and not os.path.exists('/persist/comma/use-quectel-gps')

def ublox(started: bool, params: Params, CP: car.CarParams) -> bool:
  use_ublox = ublox_available()
  if use_ublox != params.get_bool("UbloxAvailable"):
    params.put_bool("UbloxAvailable", use_ublox, block=True)
  return started and use_ublox

def joystick(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and params.get_bool("JoystickDebugMode")

def not_joystick(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and not params.get_bool("JoystickDebugMode")

def long_maneuver(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and params.get_bool("LongitudinalManeuverMode")

def lat_maneuver(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and params.get_bool("LateralManeuverMode")

def not_long_maneuver(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and not params.get_bool("LongitudinalManeuverMode")

def qcomgps(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and not ublox_available()

# mapd2pnw: run the official mapd binary whenever it's installed. It's downloaded at launch by
# system/mapd/installer.py, so gate on existence — manager must not try to exec ./mapd before the
# background download finishes. Runs on AND offroad (mapd downloads maps when parked on Wi-Fi).
def mapd_running(started: bool, params: Params, CP: car.CarParams) -> bool:
  return os.path.exists(MAPD_BINARY)

def always_run(started: bool, params: Params, CP: car.CarParams) -> bool:
  return True

def only_onroad(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started

def navigation(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and params.get_bool("NavigationEnabled")

def only_offroad(started: bool, params: Params, CP: car.CarParams) -> bool:
  return not started

def livestream(started: bool, params: Params, CP: car.CarParams) -> bool:
  return params.get_bool("IsLiveStreaming")

def or_(*fns):
  return lambda *args: operator.or_(*(fn(*args) for fn in fns))

def and_(*fns):
  return lambda *args: operator.and_(*(fn(*args) for fn in fns))

class JetlinkProcess(PythonProcess):
  """jetlink2pnw: manager never waits for these two in a drive. The stock stop waits up to 5 s for a slow one; managerState stops
  for that time, which is a commIssue. They get longer to end, and SIGKILL after that."""
  KILL_AFTER_S = 20.
  asked = 0.

  def stop(self, retry=True, block=True, sig=None):
    if block or self.proc is None or self.proc.exitcode is not None:
      return super().stop(retry, block, sig)
    if not self.shutting_down:
      self.asked = time.monotonic()
      return super().stop(retry, block, sig)   # the signal only
    if time.monotonic() - self.asked > self.KILL_AFTER_S:
      self.asked = time.monotonic()
      cloudlog.error(f"{self.name} did not end in {self.KILL_AFTER_S:.0f} s, SIGKILL")
      self.signal(signal.SIGKILL)
    return None

  def start(self):
    if self.shutting_down:
      self.stop(block=False)
      if self.proc is not None:
        return   # still ending: manager asks again in half a second
    super().start()


procs = [
  DaemonProcess("manage_athenad", "openpilot.system.athena.manage_athenad", "AthenadPid", always_run),

  NativeProcess("loggerd", "openpilot/system/loggerd", ["./loggerd"], logging),
  NativeProcess("encoderd", "openpilot/system/loggerd", ["./encoderd"], only_onroad),
  NativeProcess("stream_encoderd", "openpilot/system/loggerd", ["./encoderd", "--stream"], or_(livestream, notcar)),
  PythonProcess("logmessaged", "openpilot.system.logmessaged", always_run),

  NativeProcess("camerad", "openpilot/system/camerad", ["./camerad"], or_(driverview, livestream), enabled=not WEBCAM),
  PythonProcess("webcamerad", "openpilot.system.camerad.webcam.camerad", driverview, enabled=WEBCAM),
  PythonProcess("proclogd", "openpilot.system.proclogd", only_onroad, enabled=platform.system() != "Darwin"),
  PythonProcess("journald", "openpilot.system.journald", only_onroad, platform.system() != "Darwin"),
  PythonProcess("micd", "openpilot.system.micd", iscar),
  PythonProcess("timed", "openpilot.system.timed", always_run, enabled=not PC),

  PythonProcess("modeld", "openpilot.selfdrive.modeld.modeld", only_onroad),
  PythonProcess("navd", "openpilot.selfdrive.navigation.navd", navigation),
  PythonProcess("mapsd", "openpilot.selfdrive.navigation.mapsd", navigation),
  PythonProcess("dmonitoringmodeld", "openpilot.selfdrive.modeld.dmonitoringmodeld", driverview, enabled=(WEBCAM or not PC)),

  PythonProcess("sensord", "openpilot.system.sensord.sensord", only_onroad, enabled=not PC),
  PythonProcess("ui", "openpilot.selfdrive.ui.ui", always_run, restart_if_crash=True),
  PythonProcess("soundd", "openpilot.selfdrive.ui.soundd", driverview),
  PythonProcess("locationd", "openpilot.selfdrive.locationd.locationd", only_onroad),
  NativeProcess("_pandad", "openpilot/selfdrive/pandad", ["./pandad"], always_run, enabled=False),
  PythonProcess("calibrationd", "openpilot.selfdrive.locationd.calibrationd", only_onroad),
  PythonProcess("torqued", "openpilot.selfdrive.locationd.torqued", only_onroad),
  PythonProcess("controlsd", "openpilot.selfdrive.controls.controlsd", and_(not_joystick, iscar)),
  PythonProcess("joystickd", "openpilot.tools.joystick.joystickd", or_(joystick, notcar)),
  PythonProcess("selfdrived", "openpilot.selfdrive.selfdrived.selfdrived", only_onroad),
  # pnw: restart_if_crash — card died at ignition-on twice (2026-07-11) and this manager leaves
  # crashed processes dead, turning a transient boot-race exception into a whole drive with
  # processNotRunning/no-engage. A dead car interface is strictly worse than a restarted one
  # (same policy as ui; selfdrived alerts during the gap and re-entry is normal).
  PythonProcess("card", "openpilot.selfdrive.car.card", only_onroad, restart_if_crash=True),
  PythonProcess("deleter", "openpilot.system.loggerd.deleter", always_run),
  PythonProcess("dmonitoringd", "openpilot.selfdrive.monitoring.dmonitoringd", driverview, enabled=(WEBCAM or not PC)),
  PythonProcess("qcomgpsd", "openpilot.system.qcomgpsd.qcomgpsd", qcomgps, enabled=COMMA_HARDWARE),
  PythonProcess("pandad", "openpilot.selfdrive.pandad.pandad", always_run),
  PythonProcess("paramsd", "openpilot.selfdrive.locationd.paramsd", only_onroad),
  PythonProcess("lagd", "openpilot.selfdrive.locationd.lagd", only_onroad),
  PythonProcess("ubloxd", "openpilot.system.ubloxd.ubloxd", ublox, enabled=COMMA_HARDWARE),
  PythonProcess("pigeond", "openpilot.system.ubloxd.pigeond", ublox, enabled=COMMA_HARDWARE),
  PythonProcess("plannerd", "openpilot.selfdrive.controls.plannerd", not_long_maneuver),
  PythonProcess("maneuversd", "openpilot.tools.longitudinal_maneuvers.maneuversd", long_maneuver),
  PythonProcess("lateral_maneuversd", "openpilot.tools.lateral_maneuvers.lateral_maneuversd", lat_maneuver),
  PythonProcess("radard", "openpilot.selfdrive.controls.radard", only_onroad),
  PythonProcess("hardwared", "openpilot.system.hardware.hardwared", always_run),
  # agnos20pnw: restart_if_crash -- the LTE guard parks LTE by stopping modem.service and only this process starts it
  # again. A death that skips main()'s finally (SIGKILL, OOM, segfault) would leave LTE down until the next manager
  # start; the restarted process starts modem.service at once (a no-op when it runs).
  PythonProcess("network_arbiterd", "openpilot.system.networkd.network_arbiterd", always_run, enabled=COMMA_HARDWARE, restart_if_crash=True),  # network2pnw
  # mapd2pnw: official pfeiferj mapd — self-contained binary installed by system/mapd/installer.py
  # into the PERSISTENT /data/mapd (outside the git tree, so an auto-update's `git clean` can't delete it
  # and force a flaky boot re-download). MAPD_CMD tests the checksum before each start (an old mapd must never run on
  # this msgq), sets USE_MSGQ_PREFIX (else gomsgq guesses the /dev/shm names at start and can be deaf all session,
  # I-82 2026-07-06) and then execs the binary in the same pid. No restart_if_crash: a refused start exits with 1.
  NativeProcess("mapd", "openpilot/selfdrive", MAPD_CMD, mapd_running),
  # mapdcargps2pnw: restart_if_crash — with the car-GPS relay on (the default on the Lightning; DisableMapdCarGps=0), mapd_configd is mapd's SOLE GPS source
  # (mapd latches to gpsLocationExternal on the first message and never reads gpsLocation again for the
  # life of the process). A crash here would therefore starve mapd for the rest of the boot — frozen
  # speed limits and map curves, with mapdOut still publishing at 20 Hz so nothing downstream notices —
  # where before this feature a crash left mapd on its own subscription, untouched. Non-control daemon,
  # same reasoning as `ui`/`card` above.
  PythonProcess("mapd_configd", "openpilot.system.mapd.mapd_configd", always_run, enabled=COMMA_HARDWARE, restart_if_crash=True),
  # tailscale2pnw: ALWAYS runs but is inert while Disable Remote SSH is ON or the device is unconfigured (one /proc scan
  # or key-file check per 30 s, no subprocess), so a leftover root tailscaled is noticed and stopped even after the manager killed us mid-shutdown.
  # restart_if_crash -- non-control daemon; a crash would otherwise leave remote access dead until reboot
  # (the daemon also publishes the crash to TailscaleStatus). Not tied to IsOnroad or gear.
  PythonProcess("tailscale_pnw", "openpilot.system.tailscale.tailscale_pnw", always_run, enabled=COMMA_HARDWARE, restart_if_crash=True),
  # jetlink2pnw, shadow only: jetlinkd holds the USB-C port, jetlink_shadowd runs the big model on the computer and logs its answer.
  # The condition is the toggle AND the start lock (this car, no USB panda).
  # NON_ESSENTIAL in selfdrived: nothing reads them.
  JetlinkProcess("jetlinkd", "openpilot.system.jetlink_pnw.adapter", jetlink.should_run, enabled=COMMA_HARDWARE, restart_if_crash=True),
  JetlinkProcess("jetlink_shadowd", "openpilot.system.jetlink_pnw.shadowd", jetlink.should_run, enabled=COMMA_HARDWARE, restart_if_crash=True),
  PythonProcess("curvedb_updated", "openpilot.system.curvedb.curvedb_updated", always_run, enabled=COMMA_HARDWARE, restart_if_crash=True),  # curvedbpull2pnw
  # location2pnw: display-only, NON_ESSENTIAL
  PythonProcess("location_servicesd", "openpilot.system.location_services.location_servicesd", always_run, enabled=COMMA_HARDWARE),
  PythonProcess("tombstoned", "openpilot.system.tombstoned", always_run, enabled=not PC),
  # update2pnw: run the updater onroad too (stock is only_offroad) — downloads/finalize only STAGE
  # to /data/safe_staging; the swap still happens exclusively at reboot, so driving with a fetch in
  # progress is install-safe. updated already gives itself the lowest CPU and io priority. Watch-item: drive-time fetch
  # IO vs locationd/selfdrived lag (same contention class as the pass-2 upload issue).
  PythonProcess("updated", "openpilot.system.updated.updated", always_run, enabled=not PC),
  PythonProcess("uploader", "openpilot.system.loggerd.uploader", always_run),

  # debug procs
  PythonProcess("webrtcd", "openpilot.system.webrtc.webrtcd", or_(livestream, notcar)),
  PythonProcess("joystick", "openpilot.tools.joystick.joystick_control", and_(joystick, iscar)),
]

managed_processes = {p.name: p for p in procs}
