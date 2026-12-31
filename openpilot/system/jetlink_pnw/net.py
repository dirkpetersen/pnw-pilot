"""teslanet3pnw: Jetlink over a USB Ethernet adapter at the comma, for a car whose external panda is on the USB-C port (docs/pnw/JETLINK2PNW.md).

The comma stays the USB host: nothing here, and nothing that a "net" car runs, touches the port, its role or its current. The computer dials the comma.
The top level imports the standard library only: manager, modeld and the UI use it."""
import fcntl
import ipaddress
import os
import select
import socket
import struct
import subprocess
from pathlib import Path

INTERFACES = Path("/sys/class/net")
DRIVERS = {"r8152", "ax88179_178a", "cdc_ncm", "cdc_ether"}   # the USB Ethernet drivers in AGNOS. The modem's is qmi_wwan
MODEM_CONTROLLER = "a800000."   # the USB controller of the LTE modem: whatever is on it is not ours, also when the modem shows another driver
ADDRESS = "169.254.60.1"        # the computer dials it, and gives itself an address in the same net without DHCP
PEERS = ipaddress.ip_network("169.254.0.0/16")
COMMAND_TIMEOUT_S = 5.0
POLL_S = 1.0
GIGABIT, USB3 = 1000, 5000      # Mbit/s. A frame is about 400 KB: 3.5 ms at a gigabit, 35 at 100
NO_ADAPTER = "no network adapter in the USB-C port"
WAITS = "waiting for the computer"
IP_PKTINFO, IP_PKTOPTIONS, SIOCGIFADDR, IFF_UP = 8, 9, 0x8915, 1   # linux/in.h, sockios.h, if.h


def find() -> str | None:
  """The name of the adapter's interface: eth0, enx..., usb0."""
  for name in sorted(os.listdir(INTERFACES)):
    device = os.path.realpath(INTERFACES / name / "device")
    try:
      driver = os.path.basename(os.readlink(f"{device}/driver"))
    except OSError:
      continue   # not a device (lo, ppp0), or it has just left
    if driver in DRIVERS and f"/{MODEM_CONTROLLER}" not in device:
      return name
  return None


def _number(path: Path) -> int:
  """0: not known. The kernel gives an error for `speed` and `carrier` of an interface that is down."""
  try:
    return int(path.read_text())
  except (OSError, ValueError):
    return 0


def nobody() -> bool:
  """No computer at the other end of the cable, as an empty USB-C port in the truck. Not for an adapter that could not be set up: that is a failure."""
  name = find()
  return name is None or is_set_up(name) and _number(INTERFACES / name / "carrier") != 1


def too_slow(name: str) -> str:
  """Why this adapter cannot be fast enough and what to do, or an empty string."""
  usb = _number(Path(os.path.realpath(INTERFACES / name / "device")).parent / "speed")   # of the USB device, over its interface
  if 0 < usb < USB3:
    return f"the network adapter runs at USB 2 ({usb} Mbit/s), too slow: use a USB 3 hub and plug it in again"
  if 0 < (speed := _number(INTERFACES / name / "speed")) < GIGABIT:
    return f"the network runs at only {speed} Mbit/s, too slow: use a Cat 5e or Cat 6 cable and a gigabit adapter at the computer"
  return ""


def is_set_up(name: str) -> bool:
  try:
    if not int((INTERFACES / name / "flags").read_text(), 16) & IFF_UP:
      return False
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
      got = fcntl.ioctl(s, SIOCGIFADDR, struct.pack("256s", name.encode()))
  except OSError:
    return False   # no address, or it has left
  return socket.inet_ntoa(got[20:24]) == ADDRESS


def set_up(name: str) -> None:
  """The address on the adapter, until it is unplugged or the comma restarts. Nothing is stored. Raises OSError with the reason."""
  if is_set_up(name):
    return
  for command in (["nmcli", "device", "set", name, "managed", "no"],   # no DHCP, no default route: network_arbiterd and the uploader never see it
                  ["sysctl", "-qw", f"net.ipv6.conf.{name}.disable_ipv6=1"],   # nor a route by IPv6, which the kernel would take without NetworkManager
                  ["ip", "link", "set", "dev", name, "up"],
                  ["ip", "-4", "addr", "replace", f"{ADDRESS}/16", "dev", name]):
    try:
      done = subprocess.run(["sudo", "-n", *command], capture_output=True, text=True, timeout=COMMAND_TIMEOUT_S)
    except subprocess.TimeoutExpired as e:
      raise OSError(f"the network adapter {name}: `{' '.join(command)}` did not end in {COMMAND_TIMEOUT_S:.0f} s") from e
    if done.returncode:
      raise OSError(f"the network adapter {name}: `{' '.join(command)}` failed: {done.stderr.strip() or done.returncode}")
  if not is_set_up(name):
    raise OSError(f"the network adapter {name} did not keep its address {ADDRESS}")
  _log().warning(f"jetlink: the network adapter {name} is set up, {ADDRESS}. {too_slow(name)}")


def _log():
  from openpilot.common.swaglog import cloudlog
  return cloudlog


def came_in_on(conn: socket.socket) -> str:
  """The interface of the peer's first packet. The kernel takes one for our address on any interface, and SO_BINDTODEVICE needs root on AGNOS."""
  conn.setsockopt(socket.IPPROTO_IP, IP_PKTINFO, 1)
  raw = conn.getsockopt(socket.IPPROTO_IP, IP_PKTOPTIONS, 64)
  return socket.if_indextoname(struct.unpack_from("@Niii", raw)[3])   # cmsghdr: length, level, type. Then in_pktinfo, which begins with the index


def take_dial(waits) -> socket.socket:
  """The computer's dial to ADDRESS, as long as it takes; `waits` is called while nobody dials. Raises OSError without an adapter, or when it cannot be set up.
  It listens only in here: the computer drops a connection that stays silent, so none may wait in a queue until jetlink_shadowd is ready."""
  from jetlink.transport.tcp import DEFAULT_PORT, TcpTransport
  listener = None
  try:
    while True:
      if (name := find()) is None:
        raise OSError(NO_ADAPTER)
      set_up(name)   # at each look: after a replug it is a new interface, and NetworkManager can take the address away once more
      if listener is None:
        listener = TcpTransport.listen(ADDRESS, DEFAULT_PORT)
      if not select.select([listener], [], [], POLL_S)[0]:
        waits()
      elif (conn := _accept(listener, name)) is not None:
        return conn
  finally:
    if listener is not None:
      listener.close()


def _accept(listener: socket.socket, name: str) -> socket.socket | None:
  conn, (peer, _) = listener.accept()
  try:
    if ipaddress.ip_address(peer) in PEERS and came_in_on(conn) == name:
      # a pulled cable says nothing: without these a wait for the engine would stay on the dead link for half an hour
      for option, value in ((socket.TCP_KEEPIDLE, 2), (socket.TCP_KEEPINTVL, 1), (socket.TCP_KEEPCNT, 3), (socket.TCP_USER_TIMEOUT, 5000)):
        conn.setsockopt(socket.IPPROTO_TCP, option, value)
      # Jetlink's own options (_tune() in its transport/tcp.py) but not SO_SNDBUF: AGNOS cuts its 4 MB to 458752 bytes, about one frame, and a set size
      # does not grow any more. Without it the kernel goes up to 4 MB (tcp_wmem). shadowd.net_link() keeps Jetlink from setting it
      conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
      conn.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
      conn.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)   # also cut to 458752, but an answer is far smaller
      return conn
    _log().error(f"jetlink: refused a dial from {peer}, it did not come over the network adapter {name}")
  except OSError as e:
    _log().warning(f"jetlink: a dial from {peer} was lost ({e})")
  conn.close()
  return None
