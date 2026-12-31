"""jetlink2pnw: the only module that knows Jetlink (jetlink_repo, MIT, Copyright (c) 2026-, Zeph Leggett).

Jetlink runs the big driving model on a computer on the comma's USB-C port. The small model runs on every frame; the big one gets the
same frame (tap.py in modeld, shadowd.py), and switch.py chooses which of the two drives. One opt-out toggle for all of it: enabled().
This module is the adapter on this fork, the start lock, and jetlinkd (main), which holds the USB port. Design and limits: docs/pnw/JETLINK2PNW.md.

The top level imports the standard library only: manager imports it on every car, also with Jetlink disabled.
"""
from __future__ import annotations

import contextlib
import functools
import os
import signal
import subprocess
import threading
import time
from pathlib import Path
from types import SimpleNamespace

API = 4          # the jetlink.openpilot API this adapter is written to
TOGGLE = "DisableJetlink"   # BOOL, opt-out

USB_DEVICES = Path("/sys/bus/usb/devices")
CHARGER = Path("/sys/class/power_supply/usb/real_type")
# every USB id a panda shows: running and bootstub (panda.Panda.USB_VIDS x USB_PIDS), and the STM32 ROM's DFU
PANDA_USB_IDS = frozenset({(v, p) for v in (0xbbaa, 0x3801) for p in (0xddee, 0xddcc)} | {(0x0483, 0xdf11)})

READY = Path("/dev/shm/pnw_jetlink_shadow")   # beat() of jetlink_shadowd while it has a link: modeld copies no frame without it
LOST = Path("/dev/shm/pnw_jetlink_lost")   # tell_lost() of modeld, for the sign on the screen and the tone
DRIVES = Path("/dev/shm/pnw_jetlink_drives")   # tell_drives() of modeld, there while the big model drives
BIG_DRIVES = "THE BIG MODEL DRIVES"
DRIVES_S = 1.5         # older: its modeld is dead. modeld writes it once a second
REFUSED = Path("/dev/shm/pnw_jetlink_refused")   # tell_refused() of modeld: why the big model does not drive
BEAT_S = 4.0           # longer than one wait for a frame (1 s) and its answer (2 s); older, and its writer is dead or hangs
# policy_engine's and the USB controller's switch that keep the comma a USB device, as jetlink-root.sh names them
USB_KEPT = [Path("/sys/module/policy_engine/parameters/usb_compliance_mode"), Path("/sys/devices/platform/soc/a600000.ssusb/usb_compliance_mode")]
# the start of the beat() text while the link works; ui_mark() looks for it. All else is an error
RUNS = "the big model runs"         # answers come, are good, and in time
GETS_READY = "the big model gets ready"   # no frame yet, or its history is not full
SLOW = "the computer is too slow"   # Shadow.note() in shadowd.py has the rule, Shadow.state() which of the two it is
COME_LATE = "answers come late"     # the same, but the time is lost on the comma or on the link
# the stages of JetlinkProgress in which the computer gets the model ready (jetlink/client.py ensure_engine(), PROGRESS_CODES in status.py)
LOADS = ("connect", "download", "upload", "patch", "parse", "convert", "compile", "build", "load", "warm")
# the reasons of switch.py that the mark must know
LATE, OLD_FRAME, TOO_MANY_HELD = "no answer in time", "answer to a frame too long ago", "too many late answers"
NOT_FULL, GAVE_UP = "its history is not full", "gave up: too many changes"
TOO_FAR = "too far from the small model"
SLOW_FAR = "too far from the small model at low speed"   # under RAIL_SPEED, often a stop, where the two often differ: no loss, like a lane change
LINK_LOST = "link lost"   # the start of the reason, from jetlink_shadowd
BY_LATE = (LATE, OLD_FRAME, TOO_MANY_HELD, NOT_FULL)   # what a slow computer causes, and what goes away when it is fast again
DRAW_CUT = Path("/dev/shm/pnw_jetlink_draw_cut")   # there while the USB-C port's current limit is 0. tmpfs, so gone at a reboot, like the limit
RETRY_S = 60.0         # after a process of ours failed: manager starts it again at once, twice a second
ROOT_RETRY_S = 10.0    # after the current limit could not be set
STOP_GRACE_S = 1.0     # for a child of jetlinkd at a stop: manager kills jetlinkd after 5 s
NMCLI_TIMEOUT_S = 5.0
PANDA_THERE = "an external USB panda is connected"
RESTART_HINT = "Restart the comma before you use this USB-C port for a USB panda or any other device."


def _log():
  from openpilot.common.swaglog import cloudlog
  return cloudlog


def disabled(params) -> str | None:
  """The one read of the toggle, for all of the fork. None: Jetlink works, else why not. The big model steers, so only a whole "0" on the disk is a
  yes: get_bool() reads a damaged file as False. manager writes the default at its start, so a file that is missing is a fault too."""
  try:
    with open(params.get_param_path(TOGGLE), "rb") as f:
      return {b"0": None, b"1": "off"}[f.read(2)]
  except (OSError, KeyError) as e:
    return f"error toggle file missing or damaged ({e!r}), Jetlink is off: switch the toggle ON and OFF"


_last_fault: str | None = None


def enabled(params) -> bool:
  """disabled() as a yes or no. Each fault is logged once: the UI asks 5 times a second."""
  global _last_fault
  why = disabled(params)
  fault = None if why == "off" else why
  if fault is not None and fault != _last_fault:
    _log().error("jetlink: %s", fault)
  _last_fault = fault
  return why is None


# -- the start lock -----------------------------------------------------------------

def usb_panda_block() -> str | None:
  """Why the port may not be touched, or None when no USB panda is there. The Tesla's black panda is on this port and carries
  its speed control. A bus that cannot be read is unknown, and unknown is a no."""
  unknown = "the USB devices cannot be read, a panda may be there"
  try:
    names = os.listdir(USB_DEVICES)
  except OSError as e:
    return f"{unknown} ({e})"
  for name in names:
    if ":" in name:   # an interface, not a device
      continue
    try:
      ids = tuple(int((USB_DEVICES / name / f).read_text(), 16) for f in ("idVendor", "idProduct"))
    except (OSError, ValueError) as e:
      if not (USB_DEVICES / name).exists():
        continue   # it left while we looked
      return f"{unknown} ({e})"
    if ids in PANDA_USB_IDS:
      return f"{PANDA_THERE} ({ids[0]:04x}:{ids[1]:04x})"
  return None


@functools.lru_cache(maxsize=1)
def _car_link(cp_bytes: bytes) -> str | None:
  """PnwVehicle.jetlink: "usb", "net" or empty, None: the car is unknown. Kept until the bytes change: PnwVehicle reads files, and manager asks four
  times a second."""
  from opendbc.car.structs import car
  from openpilot.cereal import messaging
  from openpilot.selfdrive.controls.lib.pnw_vehicle import PnwVehicle
  veh = PnwVehicle(messaging.log_from_bytes(cp_bytes, car.CarParams))
  return veh.jetlink if veh.car_known else None


def link_kind(params) -> str | None:
  """_car_link() of the car of this drive. None: not identified."""
  cp_bytes = params.get("CarParams")   # cleared at every start of a drive, so it is the present car or nothing
  return _car_link(cp_bytes) if cp_bytes else None


def start_block(started: bool, params) -> str | None:
  """Why Jetlink may not use the USB port now, or None when it may. The toggle is stored across cars, so this is the second lock."""
  if not started:
    return "waiting for the car to start"   # offroad, CarParams can be from the car before
  cp_bytes = params.get("CarParams")        # cleared at every start of a drive, so it is the present car or nothing
  if not cp_bytes:
    return "waiting: the car is not identified yet"
  if (kind := _car_link(cp_bytes)) != "usb":   # also "net": the external panda is on that port
    return "the car is unknown" if kind is None else "not supported on this car"
  if params.get_bool("AdbEnabled"):
    return "ADB is on and uses the same USB port"
  return usb_panda_block()


_last_block: str | None = "off"


def _note(why: str | None) -> None:
  """Log each change of the lock once: manager asks twice a second."""
  global _last_block
  if why != _last_block:
    _last_block = why
    if why is None:
      _log().warning("jetlink: allowed to run")
    elif why != "off":
      _log().warning("jetlink: not running: %s", why)


def _why_not(started: bool, params) -> str | None:
  """Why Jetlink may not run, or None: the toggle, start_block() and Jetlink's own answer. Any error is a reason not to run. It never
  raises: manager asks on every car, also with Jetlink disabled, and an error there would stop all of openpilot."""
  try:
    if (why := disabled(params)) is not None:
      return why
    if started and link_kind(params) == "net":
      from openpilot.system.jetlink_pnw import net
      # not the hooks' should_run(): that is about the USB port
      return hooks().reason() if isinstance(hooks(), _Off) else None if net.find() else net.NO_ADAPTER
    if (why := start_block(started, params)) is not None:
      return why
    if not hooks().should_run(started, params, None):
      return hooks().reason() or "jetlink is off or stands aside for another USB device"
    return None
  except Exception as e:
    return f"the start lock failed ({type(e).__name__}: {e})"


def should_run(started: bool, params, CP) -> bool:
  """manager's condition for jetlink_shadowd. CP is not used: manager's copy can be from the drive before."""
  why = _why_not(started, params)
  _note(why)
  return why is None


def owner_should_run(started: bool, params, CP) -> bool:
  """manager's condition for jetlinkd, which takes the USB port. Never on a "net" car: that drops the panda which carries the speed control."""
  try:
    if link_kind(params) != "usb":
      return False
  except Exception:
    return False   # should_run() is asked in the same round and logs it
  return should_run(started, params, CP)


# -- jetlink_shadowd's heartbeat ------------------------------------------------------

def beat(text: str) -> None:
  """jetlink_shadowd, at least once in BEAT_S: the link is up. `text` is for the settings row. The time is CLOCK_MONOTONIC."""
  _write(READY, text)


def _write(path: Path, text: str) -> None:
  new, now = path.with_suffix(".new"), time.monotonic_ns()
  new.write_text(text)
  os.utime(new, ns=(now, now))
  new.replace(path)   # whole, or a reader could meet it half made


def tell_lost() -> None:
  """modeld: the big model drove and is lost. Never before it drove: then only the mark and the settings row say it."""
  _write(LOST, "")


def tell_drives(big: bool, but: str = "") -> None:
  """modeld, at each change, and once a second while it drives: does the big model drive? For the JL mark and the settings row.
  but: why it only steers now."""
  if big:
    _write(DRIVES, but)
  else:
    DRIVES.unlink(missing_ok=True)


def tell_refused(why: str) -> None:
  """modeld: it will not drive now, for the JL mark and the settings row. Empty: it may again."""
  if why:
    REFUSED.unlink(missing_ok=True)   # when the write fails, the file may not go on to say that it may drive
  _write(REFUSED, f"{_process(os.getpid())}\n{why}")


def _process(pid: int) -> str:
  """Its number and start time, or an empty string when it is gone or a zombie."""
  try:
    stat = Path(f"/proc/{pid}/stat").read_text().rpartition(")")[2].split()   # the name before it can hold blanks
  except (FileNotFoundError, ProcessLookupError):
    return ""
  return "" if stat[0] == "Z" else f"{pid} {stat[19]}"


def refused() -> str | None:
  """tell_refused() of the modeld that runs now. None: it has not told anything, it is dead, or the text is not one of tell_refused(). Then
  nobody knows if the big model may drive, and that is not a yes."""
  try:
    who, end, why = REFUSED.read_text().partition("\n")
  except FileNotFoundError:
    return None
  pid = who.partition(" ")[0]
  return why if end and pid.isdecimal() and _process(int(pid)) == who else None


def drives() -> str:
  """What the big model does now, for the settings rows. Empty: the small model drives."""
  try:
    with DRIVES.open() as f:   # one open file, as in ui_mark(): when it goes between two looks, the big model does not drive
      but, written = f.read(), os.fstat(f.fileno()).st_mtime_ns   # before the clock
  except FileNotFoundError:
    return ""
  if not 0 <= time.monotonic_ns() - written < DRIVES_S * 1e9:
    return ""
  return f"the big model steers, {but}" if but else BIG_DRIVES


def lost() -> int | None:
  """The last loss: its CLOCK_MONOTONIC time in ns, which is also its name. Raises when it cannot be read."""
  try:
    return os.stat(LOST).st_mtime_ns
  except FileNotFoundError:
    return None


def no_computer() -> bool:
  """For the mark: nothing is in the USB-C port. Most trucks have no computer, and that is no fault. An unknown port is a no. Not for modeld: it imports
  Jetlink. Any error is raised: the mark is orange then, with one line in the log."""
  from jetlink.comma import gadget
  return gadget.cc_orientation() == 0


def plain_charger() -> bool:
  """For the mark: the comma's charger chip reads the shorted data lines of a plain charger. A USB PD charger reads as a computer can, so it is a no."""
  try:
    return CHARGER.read_text().strip() in ("USB_DCP", "USB_HVDCP", "USB_HVDCP_3")
  except OSError:   # not known: then the mark stays orange, it hides nothing
    return False


def link_is_up() -> bool:
  """Is there a live jetlink_shadowd with a link? One stat: modeld asks at every frame."""
  try:
    written = os.stat(READY).st_mtime_ns   # before the clock: it can be written between the two
    return 0 <= time.monotonic_ns() - written < BEAT_S * 1e9
  except OSError:
    return False


# -- the adapter --------------------------------------------------------------------

def _nmcli(*args: str) -> str:
  return subprocess.run(["nmcli", "-g", *args], capture_output=True, text=True, timeout=NMCLI_TIMEOUT_S, check=True).stdout.strip()


def network_block() -> str | None:
  """Why no byte may be fetched now, or None: the default route is a connection whose own profile says metered=no, as
  network_arbiterd reads it. NetworkManager's guess is not enough: it takes the mobile Starlink for free."""
  try:
    from openpilot.common.hardware import HARDWARE
    iface = HARDWARE._default_route_iface()
    if not iface:
      return "there is no network"
    uuid = _nmcli("GENERAL.CON-UUID", "device", "show", iface)
    if not uuid:
      return f"{iface} has no NetworkManager profile"
    metered = _nmcli("connection.metered", "connection", "show", "uuid", uuid)
    return None if metered == "no" else f"the network is not marked as unmetered ({iface}: {metered or 'no answer'})"
  except Exception as e:
    _log().exception("jetlink: the network cost is unknown, no download")
    return f"the network cost is unknown ({type(e).__name__})"


def _limit_network() -> None:
  """The two ways Jetlink still has to cause a download in the shadow stage. The list of models (a small file that names the
  model) asks network_block() right before each request; the computer is never asked to download, it may be on the comma's own
  hotspot (LTE). The comma's own model download is not started at all (PnwOwner)."""
  from jetlink.client import JetlinkClient
  from jetlink.registry import index
  if getattr(index.fetch_index, "pnw", False):
    return
  fetch_index, ensure_engine = index.fetch_index, JetlinkClient.ensure_engine

  def allowed_index(*args, **kwargs):
    if (why := network_block()) is not None:
      raise index.NetworkError(f"the list of models waits: {why}")
    return fetch_index(*args, **kwargs)

  def ensure_without_fetch(self, *args, **kwargs):
    return ensure_engine(self, *args, **{**kwargs, "fetch": False})
  allowed_index.pnw = True
  index.fetch_index, JetlinkClient.ensure_engine = allowed_index, ensure_without_fetch


@functools.cache
def _adapter_class():
  from jetlink.openpilot.interface import Keys
  from jetlink.openpilot.settings import Settings
  from jetlink.openpilot.stock import Stock
  # Jetlink's own setting is an index into its MODES, ours is an opt-out. By its own reader of the params files: jetlinkd may not import Params here
  Settings.mode = lambda self: "usb" if enabled(SimpleNamespace(get_param_path=self.params.path)) else "off"

  class Adapter(Stock):
    """jetlink.openpilot.interface.Openpilot over this fork."""
    ADAPTER_MODULE = "openpilot.system.jetlink_pnw.adapter"   # what Jetlink's own child processes import
    KEYS = Keys(link=TOGGLE, offroad="IsOffroad", progress="JetlinkProgress", spec="JetlinkSpec")
    # Jetlink stands aside for these ids; ours also names every panda, the lock's second layer inside jetlinkd
    CHESTNUT_IDS = Stock.CHESTNUT_IDS | PANDA_USB_IDS

    def put(self, key: str, value, *, block: bool = False) -> None:
      if self._params().get(key) != value:   # each put is an fsync on the flash, and a truck without a computer says the same every minute
        super().put(key, value, block=True)   # always: a write that waits in the queue would come back after a remove()

  return Adapter


def adapter():
  """The adapter, one per process."""
  _limit_network()
  return _adapter_class()()


def owner_config():
  return _adapter_class().owner_config()


def _owner_class():
  from jetlink.comma import gadget, owner, port, root

  class PnwOwner(owner.Owner):
    """Jetlink's owner of the USB port, which cuts the port's current before a computer can be there, and starts no download.
    The limit, a held port role and the USB settings stay until the comma restarts, and so does DRAW_CUT: giving them back with a
    computer in the port can make the comma draw from it. The comma has its own supply and loses it when it changes cars."""
    def __init__(self, *args, **kwargs):
      super().__init__(*args, **{**kwargs, "fetcher": None})
      self.settings.offroad = lambda: False   # its provisioning run is for a parked car, and downloads
      self.why: str | None = None   # why there is no link, for the settings row
      self.said: str | None = "nothing yet"
      self.next_cut = 0.0
      self.cut_error = ""
      # no `port off`, which Jetlink runs at each start, on an empty port and when it cannot read the port: with a computer in, the
      # comma can come out as the end that gives power
      self.port.cleared = True
      self.port.off = lambda: None
      self.port._release = lambda: setattr(self.port, "held", False)   # so that Jetlink looks at the next plug again

    def take_lock(self) -> bool:
      if not super().take_lock():
        raise RuntimeError("another jetlinkd holds the USB port")   # Jetlink ends at once then, and manager starts it twice a second
      return True

    def step(self) -> None:
      self.why = self.cut_draw()
      if self.why != self.said:
        self.said = self.why
        _log().warning("jetlink: %s", f"no link: {self.why}" if self.why else "the comma takes no current from the USB-C port, the computer may be plugged in")
      if self.why is not None:
        return
      if self.tuned is None:
        # on AGNOS 20.8 it always fails, for a debug log switch that the link does not need. These two are what the link needs;
        # both read Y there, also the one that is written as 1
        if not root.run("udc", "apply", timeout=root.PORT_TIMEOUT) and not {*(kept := [gadget.read(p) for p in USB_KEPT])} <= {"Y", "1"}:
          _log().error("jetlink: `udc apply` failed, the link can come up late or not at all: usb_compliance_mode reads %s, not Y or 1", kept)
        # Jetlink does this and `vm apply` at the end of its step. Not `vm`: it moves openpilot's memory use nearer to its alert
        self.tuned = "usb"
      super().step()

    def cut_draw(self) -> str | None:
      """Set the port's input current to 0, or say why there is no link. A 3X can lose its power when it draws from a computer
      (Jetlink's author), so this is done only on an empty port, before there is a USB device a computer can talk to."""
      if DRAW_CUT.exists():
        return None   # by us since the last restart of the comma, maybe in an earlier process
      if (role := port.power_role()) is None:
        return "the state of the USB-C port cannot be read"
      if role != "none":
        return "something was in the USB-C port before the comma was ready for it: unplug it, wait for \"plug in\" here, plug it in again"
      if (present := gadget.read(port.USB_PSY / "present")) != "0":   # then it is the comma's own supply that would be cut
        return f"the comma gets power at its USB input with the port empty (present: {present or 'not readable'})"
      if time.monotonic() >= self.next_cut:
        self.next_cut = time.monotonic() + ROOT_RETRY_S
        self.cut_error = "the current limit of the USB-C port could not be set: do not plug in a computer"
        if root.run("draw", "off", timeout=root.PORT_TIMEOUT):
          try:
            DRAW_CUT.touch()
            return None
          except OSError as e:   # a later jetlinkd would not know of the limit
            self.cut_error = f"{DRAW_CUT} cannot be written ({e}): do not plug in a computer"
      return self.cut_error

    def steer_draw(self, want: bool) -> None:
      pass   # cut_draw() did it, for good

    def link_wanted(self) -> bool:
      return False   # at a stop the link and the gadget go, also with Jetlink enabled

    def release_tuning(self, final: bool = False) -> bool:
      """The end of the link: no computer can connect any more. The link first: a kill before the close can wedge the USB port."""
      if final:
        owner.WORKER_GRACE = STOP_GRACE_S
      if self.transport is not None:
        self.close_link()
      if gadget.GADGET_PATH.exists() and (final or not self.lender.lent):
        root.run("teardown", timeout=root.PORT_TIMEOUT)
        if gadget.GADGET_PATH.exists():
          _log().error("jetlink: the USB gadget could not be removed")
        _log().warning("jetlink: the link is closed. %s", RESTART_HINT)
      return False

    def status_record(self) -> dict:
      record = super().status_record()
      return {**record, "error": self.why or record["error"]}
  return PnwOwner


def retry_slowly(run, name: str) -> None:
  """run(), and after an error a wait before the process ends, so manager's restart is not a crash loop."""
  try:
    run()
  except Exception:
    signal.signal(signal.SIGINT, signal.default_int_handler)   # Jetlink's own handlers do not end a sleep, and manager waits 5 s
    signal.signal(signal.SIGTERM, signal.SIG_DFL)
    _log().exception("jetlink: %s failed, starting again in %.0f s", name, RETRY_S)   # after them: its import can take a second
    time.sleep(RETRY_S)


def main() -> None:
  """jetlinkd: hold the USB port until manager stops this process."""
  def run():
    from jetlink.comma import owner
    owner.Owner = _owner_class()   # jetlink.openpilot.owner.main builds this name
    _adapter_class().main()
  retry_slowly(run, "jetlinkd")


# -- the hooks ----------------------------------------------------------------------

class _Off:
  """The hooks this fork calls, for a jetlink that is not there or cannot be used."""
  def __init__(self, why: str):
    self.why = why
    _log().error("jetlink: %s, no shadow model", why)

  def reason(self) -> str:
    return self.why

  def should_run(self, started, params, CP) -> bool:
    return False

  def status(self):
    return None


def _make_hooks():
  try:
    import jetlink
    if getattr(jetlink, "__file__", None) is None:
      return _Off("jetlink_repo is empty")
    from jetlink.openpilot.hooks import Hooks
    from openpilot.common.params import Params
    return Hooks(API, adapter, link_on=lambda: enabled(Params()), log=_log)
  except ModuleNotFoundError as e:
    return _Off("jetlink_repo is not checked out" if e.name == "jetlink" else f"jetlink does not load ({e})")
  except Exception as e:
    return _Off(f"jetlink does not load ({type(e).__name__}: {e})")


_hooks = None
_making = threading.Lock()


def hooks():
  """jetlink.openpilot.hooks.Hooks over this adapter, or _Off. One per process."""
  global _hooks
  with _making:
    if _hooks is None:
      _hooks = _make_hooks()
    return _hooks


# -- the mark on the driving screen ---------------------------------------------------

def _mark_without_link(params) -> str:
  """ui_mark() while there is no heartbeat. Jetlink's own status, made for a UI that asks 5 times a second."""
  if (why := start_block(True, params)) is not None:   # ADB, a USB panda: Jetlink may not run. A fault only when a computer can be there
    return "no link" if why.startswith(PANDA_THERE) or no_computer() else "dropped"
  s = hooks().status()
  if s is None or s.reason:   # Jetlink does not load, "unplug it", jetlinkd is dead
    return "dropped"
  if s.port == "empty" or not s.progress:   # no computer, or it has not answered yet
    return "no link"
  if s.progress.get("stage") not in LOADS:   # it failed, or nobody knows what this is. Also when USB never came up (`present` False)
    return "no link" if not s.present and plain_charger() else "dropped"
  return "ready" if s.present else "no link"   # `present` holds for 5 s


def _net_mark(params) -> str:
  """_mark_without_link() for a "net" car, by what jetlink_shadowd says."""
  if isinstance(hooks(), _Off):
    return "dropped"
  stage = (params.get("JetlinkProgress") or {"stage": "connect"}).get("stage")
  return "no link" if stage == "connect" else "ready" if stage in LOADS else "dropped"


def ui_mark(params) -> str | None:
  """"drives" (the big model), "runs" (answers in time), "ready" (it gets ready, nothing to do), "slow" (too many late answers), "dropped"
  (something is wrong, or the big model refuses to drive), "no link", or None: Jetlink is disabled, the car has no Jetlink or is not
  identified yet, or it needs a network adapter and has none. Raises when the state cannot be read. The UI asks up to 5 times a second."""
  if not enabled(params):
    return None
  from openpilot.system.jetlink_pnw import net
  kind = link_kind(params)
  if not kind or kind == "net" and net.find() is None:
    return None
  live = False
  with contextlib.suppress(FileNotFoundError):
    with READY.open() as f:   # one open file: beat() replaces it, and old text must not get the new time
      text, age = f.read(), time.monotonic_ns() - os.fstat(f.fileno()).st_mtime_ns
    live = 0 <= age < BEAT_S * 1e9   # as link_is_up()
  if not live:
    state = _net_mark(params) if kind == "net" else _mark_without_link(params)
  elif big := drives():
    return "drives" if big == BIG_DRIVES else "runs"   # filled means that it steers and brakes
  else:
    state = next((s for start, s in ((RUNS, "runs"), (GETS_READY, "ready"), (SLOW, "slow"), (COME_LATE, "slow")) if text.startswith(start)), "dropped")
  if state in ("no link", "dropped"):
    return state
  why = refused()
  if why is None:   # nobody knows if it may drive. But at the start of a drive the computer may load before modeld has said anything
    return state if not live and not REFUSED.exists() else "dropped"
  passes = why in ("", TOO_FAR, SLOW_FAR) or state in ("ready", "slow") and why in BY_LATE or \
           state == "slow" and why == GAVE_UP or state == "ready" and why.startswith(LINK_LOST)
  return state if passes else "dropped"


# -- the settings row ---------------------------------------------------------------

def ui_text(started: bool, params) -> str:
  """The Status line under the toggle: who drives, and the link."""
  if (why := _why_not(started, params)) is not None:
    return f"{why}. {RESTART_HINT}" if DRAW_CUT.exists() else why
  why = refused()
  small = "the small model drives" + (", modeld is starting, it is dead, or it cannot tell" if why is None else f", {why}" if why else "")
  if link_kind(params) == "net":
    return _net_text(params, small, why)
  if link_is_up():
    with contextlib.suppress(FileNotFoundError):   # the link went down since
      text = READY.read_text()
      return f"{drives() or small}: {text}"
  return _link_text() + (f"; {small}" if why != "" else "")


def _link_text() -> str:
  """ui_text() while there is no link."""
  s = hooks().status() or SimpleNamespace(phase="error, no status", reason=None, progress=None, active_model=None, model=None, port=None)
  if s.reason:
    return f"no link: {s.reason}"
  if not DRAW_CUT.exists():
    return "getting the USB-C port ready: do not plug in the computer yet"
  if s.port == "empty":
    return "no computer, ready: plug in the computer now"
  detail = (s.progress or {}).get("msg") or s.active_model or s.model
  return f"{s.phase} - {detail}" if detail else s.phase


def _net_text(params, small: str, why: str | None) -> str:
  """ui_text() for a "net" car."""
  from openpilot.system.jetlink_pnw import net
  slow = net.too_slow(name) if (name := net.find()) else net.NO_ADAPTER
  # modeld looks for the adapter once, at its start
  hint = "if the hub was plugged in after the start of the car, switch this toggle ON and OFF in Park" if why is None else ""
  p = params.get("JetlinkProgress") or {"msg": "jetlink_shadowd is starting, or it is dead"}
  parts = [("error " if p.get("stage") == "failed" else "") + (p.get("msg") or str(p.get("stage"))), slow, small if why != "" else "", hint]
  if link_is_up():
    with contextlib.suppress(FileNotFoundError):   # as in ui_text()
      parts = [f"{drives() or small}: connected, {READY.read_text()}", slow, hint]
  return "; ".join(filter(None, parts))
