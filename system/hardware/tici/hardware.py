import json
import os
import subprocess
import time
from enum import IntEnum
from functools import cached_property, lru_cache
from pathlib import Path

from cereal import log
from openpilot.common.utils import sudo_read, sudo_write
from openpilot.common.gpio import gpio_set, gpio_init, get_irqs_for_action
from openpilot.system.hardware.base import HardwareBase, LPABase, ThermalConfig, ThermalZone
from openpilot.system.hardware.tici import iwlist
from openpilot.system.hardware.tici.lpa import TiciLPA
from openpilot.system.hardware.tici.pins import GPIO
from openpilot.system.hardware.tici.amplifier import Amplifier

NM = 'org.freedesktop.NetworkManager'
NM_CON_ACT = NM + '.Connection.Active'
NM_DEV = NM + '.Device'
NM_DEV_WL = NM + '.Device.Wireless'
NM_AP = NM + '.AccessPoint'
DBUS_PROPS = 'org.freedesktop.DBus.Properties'

# agnos20pnw: AGNOS 20 has no ModemManager. Its modem.service (/usr/comma/modem.py) owns the modem, runs
# pppd on ppp0 outside NetworkManager, and publishes its state as JSON here (same file upstream openpilot
# 1.0 reads). The AT port is shared through a flock on MODEM_LOCK_PATH.
MODEM_STATE_PATH = "/dev/shm/modem"
MODEM_LOCK_PATH = "/dev/shm/modem.lock"
WEBBING_ICCID_PREFIX = "8985235"  # comma prime SIM, always metered (same prefix as AGNOS modem.py)
CELL_NETWORK_TYPES = {'nr': 'cell5G', 'lte': 'cell4G', 'utran': 'cell3G', 'umts': 'cell3G', 'gsm': 'cell2G'}
CELL_IFACES = ('ppp', 'wwan')  # a default route on one of these carries data over the modem
# the types AGNOS 20.8 modem.py writes (its INITIAL_STATE); exact types, so a bool is not an int
MODEM_STATE_TYPES: dict[str, tuple[type, ...]] = {
  'seconds_since_boot': (int, float), 'state': (str,), 'connected': (bool,), 'ip_address': (str,), 'iccid': (str,),
  'mcc_mnc': (str,), 'imei': (str,), 'modem_version': (str,), 'signal_strength': (int,), 'signal_quality': (int,),
  'network_type': (str,), 'operator': (str,), 'band': (str,), 'channel': (int,), 'registration': (str,),
  'temperatures': (list,), 'extra': (str,), 'tx_bytes': (int,), 'rx_bytes': (int,),
}

class NMMetered(IntEnum):
  NM_METERED_UNKNOWN = 0
  NM_METERED_YES = 1
  NM_METERED_NO = 2
  NM_METERED_GUESS_YES = 3
  NM_METERED_GUESS_NO = 4

TIMEOUT = 0.1

NetworkType = log.DeviceState.NetworkType
NetworkStrength = log.DeviceState.NetworkStrength

CELL_TYPES = (NetworkType.cell2G, NetworkType.cell3G, NetworkType.cell4G, NetworkType.cell5G)


# agnos20pnw: stock modem.py dials only when CS (CREG) AND PS (CGREG) are registered, so an LTE-only carrier never
# connects. modem_pnw.py runs it with packet-domain registration enough. / is read-only, so a drop-in in /run
# (tmpfs, gone at reboot) points modem.service at the wrapper; it is written again at every boot.
MODEM_STOCK_PATH = "/usr/comma/modem.py"
MODEM_DROPIN_PATH = "/run/systemd/system/modem.service.d/pnw-lte-only.conf"
MODEM_WRAPPER_PATH = os.path.join(os.path.dirname(os.path.realpath(__file__)), "modem_pnw.py")


def install_modem_dropin(stock=MODEM_STOCK_PATH, dropin=MODEM_DROPIN_PATH, wrapper=MODEM_WRAPPER_PATH) -> bool:
  """Point modem.service at modem_pnw.py. True when the drop-in was (re)written and the service restarted."""
  from openpilot.common.swaglog import cloudlog
  if not os.path.isfile(stock):
    cloudlog.info(f"modem drop-in: no {stock} (not AGNOS 20), nothing to do")
    return False
  content = ("# agnos20pnw: written by openpilot system/hardware/tici/hardware.py at boot\n" +
             f"[Service]\nExecStart=\nExecStart=/usr/bin/python3 -u {wrapper}\n")
  try:
    with open(dropin) as f:
      if f.read() == content:
        cloudlog.info(f"modem drop-in: {dropin} already current")
        return False
  except FileNotFoundError:
    pass  # first install this boot
  # try-restart: a modem.service the LTE throttle guard has parked (stopped) stays stopped
  steps = [(["sudo", "mkdir", "-p", os.path.dirname(dropin)], None), (["sudo", "tee", dropin], content),
           (["sudo", "systemctl", "daemon-reload"], None), (["sudo", "systemctl", "try-restart", "modem.service"], None)]
  for cmd, stdin in steps:
    try:
      r = subprocess.run(cmd, input=stdin, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True, timeout=30)
    except (OSError, subprocess.SubprocessError) as e:
      cloudlog.error(f"modem drop-in: {' '.join(cmd)} failed: {e!r}; LTE-only networks will not connect")
      return False
    if r.returncode != 0:
      cloudlog.error(f"modem drop-in: {' '.join(cmd)} rc={r.returncode}: {r.stderr.strip()}; LTE-only networks will not connect")
      return False
  cloudlog.warning(f"modem drop-in: installed {dropin} (ExecStart -> {wrapper}), modem.service restarted if it was running")
  return True


def affine_irq(val, action):
  irqs = get_irqs_for_action(action)
  if len(irqs) == 0:
    print(f"No IRQs found for '{action}'")
    return

  for i in irqs:
    sudo_write(str(val), f"/proc/irq/{i}/smp_affinity_list")

def get_default_route_iface(route_path="/proc/net/route"):
  """The interface of the lowest-metric IPv4 default route (wlan0, ppp0, ...), or None. As upstream 1.0, plus the
  netmask check: a split route such as 0.0.0.0/1 (Destination 0, Mask 0x80) is not a default route."""
  with open(route_path) as f:
    routes = [(int(route[6]), route[0]) for line in f.readlines()[1:]
              if (route := line.split())[1] == "00000000" and route[7] == "00000000" and int(route[3], 16) & 0x1]
  return min(routes)[1] if routes else None

@lru_cache
def get_device_type():
  # lru_cache and cache can cause memory leaks when used in classes
  with open("/sys/firmware/devicetree/base/model") as f:
    model = f.read().strip('\x00')
  return model.split('comma ')[-1]

class Tici(HardwareBase):
  @cached_property
  def bus(self):
    import dbus
    return dbus.SystemBus()

  @cached_property
  def nm(self):
    return self.bus.get_object(NM, '/org/freedesktop/NetworkManager')

  @cached_property
  def amplifier(self):
    if self.get_device_type() == "mici":
      return None
    return Amplifier()

  def get_modem_state(self) -> dict:
    """AGNOS modem.py's state, or {} if the file is missing or unreadable. {} means "no modem state",
    never "modem down": hardwared logs the missing file (Rule 2), callers must not read {} as a fact."""
    from openpilot.common.swaglog import cloudlog
    try:
      with open(MODEM_STATE_PATH) as f:
        state = json.load(f)
    except FileNotFoundError:
      return {}  # modem.service not running: hardwared logs it on the change
    except (OSError, ValueError) as e:
      cloudlog.error(f"{MODEM_STATE_PATH} unreadable: {e!r}")
      return {}
    if not isinstance(state, dict):
      cloudlog.error(f"{MODEM_STATE_PATH} is not a JSON object: {type(state).__name__}")
      return {}
    # a value of the wrong type (or null) is no value: drop it, so every .get(key, default) gets its default
    bad = [k for k, v in state.items() if k in MODEM_STATE_TYPES and type(v) not in MODEM_STATE_TYPES[k]]
    if bad:
      cloudlog.error(f"{MODEM_STATE_PATH}: dropped fields of the wrong type: {bad}")
    return {k: v for k, v in state.items() if k not in bad}

  def _default_route_iface(self) -> str | None:
    """The default route's interface, '' when there is none, None when /proc/net/route cannot be read (logged)."""
    try:
      return get_default_route_iface() or ''
    except (OSError, ValueError, IndexError):
      from openpilot.common.swaglog import cloudlog
      cloudlog.exception("cannot read the default route from /proc/net/route")
      return None

  def get_os_version(self):
    with open("/VERSION") as f:
      return f.read().strip()

  def get_device_type(self):
    return get_device_type()

  def reboot(self, reason=None):
    subprocess.check_output(["sudo", "reboot"])

  def uninstall(self):
    Path("/data/__system_reset__").touch()
    os.sync()
    self.reboot()

  def get_serial(self):
    return self.get_cmdline()['androidboot.serialno']

  def get_voltage(self):
    with open("/sys/class/hwmon/hwmon1/in1_input") as f:
      return int(f.read())

  def get_current(self):
    with open("/sys/class/hwmon/hwmon1/curr1_input") as f:
      return int(f.read())

  def set_ir_power(self, percent: int):
    if self.get_device_type() == "tizi":
      return

    value = int((percent / 100) * 300)
    with open("/sys/class/leds/led:switch_2/brightness", "w") as f:
      f.write("0\n")
    with open("/sys/class/leds/led:torch_2/brightness", "w") as f:
      f.write(f"{value}\n")
    with open("/sys/class/leds/led:switch_2/brightness", "w") as f:
      f.write(f"{value}\n")

  def get_network_type(self):
    # agnos20pnw: same method as upstream 1.0. WiFi/ethernet own the default route when they are up
    # (wlan0 metric 600 < ppp0 1000). Cell only while the default route is ppp0: a modem state left behind
    # by a hung modem.py says nothing about a link that is gone. An unknown generation reads none here,
    # get_network_metered() still reads the ppp0 route as metered.
    iface = self._default_route_iface() or ''
    if iface.startswith('wlan'):
      return NetworkType.wifi
    if iface.startswith('eth'):
      return NetworkType.ethernet
    ms = self.get_modem_state()
    if iface.startswith(CELL_IFACES) and ms.get('connected'):
      name = CELL_NETWORK_TYPES.get(ms.get('network_type', '').lower())
      if name is not None:
        return getattr(NetworkType, name)
      from openpilot.common.swaglog import cloudlog
      cloudlog.warning(f"LTE up on {iface} but modem network_type {ms.get('network_type')!r} is not mapped: networkType=none")
    return NetworkType.none

  def get_wlan(self):
    wlan_path = self.nm.GetDeviceByIpIface('wlan0', dbus_interface=NM, timeout=TIMEOUT)
    return self.bus.get_object(NM, wlan_path)

  def get_sim_info(self):
    ms = self.get_modem_state()
    sim_id = ms.get('iccid', '')
    return {
      'sim_id': sim_id,
      'mcc_mnc': ms.get('mcc_mnc') or None,
      'network_type': ["Unknown"],
      'sim_state': ["READY"] if sim_id else ["ABSENT"],
      'data_connected': bool(ms.get('connected', False)),
    }

  def get_sim_lpa(self) -> LPABase:
    return TiciLPA()

  def get_imei(self, slot):
    if slot != 0:
      return ""
    imei = self.get_modem_state().get('imei', '')
    if not imei:
      # registration retries on an exception; an empty IMEI would register without one
      raise RuntimeError(f"no IMEI yet: {MODEM_STATE_PATH} missing or modem not initialized")
    return imei

  def get_network_info(self):
    if self.get_device_type() == "mici":
      return None
    ms = self.get_modem_state()
    if not ms:
      return None
    # modem.py keeps the '+QENG: ' payload with quotes removed: 'servingcell,<state>,"LTE",...'.
    # Drop the 'servingcell,' head so 'extra' keeps the 0.11.1 layout get_networks() parses.
    extra = ms.get('extra', '')
    if extra.startswith('servingcell,'):
      extra = extra[len('servingcell,'):]
    # NetworkInfo.channel is UInt16, LTE Band 66/71 EARFCNs are above 65535 and a value out of range kills
    # hardwared's publish thread. Out of range -> 0; the EARFCN is still in 'extra' (QENG servingcell).
    channel = ms.get('channel', 0)
    return {
      'technology': ms.get('network_type', '').upper(),
      'operator': ms.get('operator', ''),
      'band': ms.get('band', ''),
      'channel': channel if 0 <= channel <= 0xFFFF else 0,
      'extra': extra,
      'state': ms.get('state', 'UNKNOWN'),
    }

  def parse_strength(self, percentage):
    if percentage < 25:
      return NetworkStrength.poor
    elif percentage < 50:
      return NetworkStrength.moderate
    elif percentage < 75:
      return NetworkStrength.good
    else:
      return NetworkStrength.great

  def get_network_strength(self, network_type):
    network_strength = NetworkStrength.unknown

    try:
      if network_type == NetworkType.none:
        pass
      elif network_type == NetworkType.wifi:
        wlan = self.get_wlan()
        active_ap_path = wlan.Get(NM_DEV_WL, 'ActiveAccessPoint', dbus_interface=DBUS_PROPS, timeout=TIMEOUT)
        if active_ap_path != "/":
          active_ap = self.bus.get_object(NM, active_ap_path)
          strength = int(active_ap.Get(NM_AP, 'Strength', dbus_interface=DBUS_PROPS, timeout=TIMEOUT))
          network_strength = self.parse_strength(strength)
      else:  # Cellular
        network_strength = self.parse_strength(int(self.get_modem_state().get('signal_quality', 0)))
    except Exception:
      pass

    return network_strength

  def _cell_metered(self) -> bool:
    """agnos20pnw: LTE is no NetworkManager connection on AGNOS 20, so NM cannot say. The GsmMetered param
    (default "1", the toggle in Settings > Network) is the truth, as upstream 1.0. An unset param is NOT
    read as unmetered: it is metered, and logged (Rule 2: a missing fact never becomes a cheap link)."""
    iccid = self.get_modem_state().get('iccid', '')
    if not iccid or iccid.startswith(WEBBING_ICCID_PREFIX):
      return True  # Webbing (comma prime) SIM, or no ICCID known: it may be one, so metered
    from openpilot.common.params import Params
    value = Params().get("GsmMetered")
    if value is None:
      from openpilot.common.swaglog import cloudlog
      cloudlog.warning("GsmMetered is unset: treating LTE as METERED")
      return True
    return bool(value)

  def get_network_metered(self, network_type) -> bool:
    # Decide by the route read now, not by network_type: the route can change between the two reads.
    iface = self._default_route_iface()
    if iface is None:
      return True  # route unreadable (logged): the link is unknown, so metered
    # a ppp0 default route is LTE even when the modem state does not (yet) name the generation
    if iface.startswith(CELL_IFACES):
      return self._cell_metered()
    if iface == '':
      # no default route: nothing to pay for, unless a link just left and the next one is not up yet
      return network_type != NetworkType.none
    if iface.startswith('eth'):
      return super().get_network_metered(NetworkType.ethernet)
    if not iface.startswith('wlan'):
      # a link we do not know (VPN /0 route over ppp0, USB tether, ...): its cost is unknown, so metered
      from openpilot.common.swaglog import cloudlog
      cloudlog.warning(f"get_network_metered: unknown default route interface {iface!r}, treated as METERED")
      return True
    try:
      # ask NM about the device that owns the route, not its PrimaryConnection (which can be another link)
      dev_path = self.nm.GetDeviceByIpIface(iface, dbus_interface=NM, timeout=TIMEOUT)
      metered_prop = self.bus.get_object(NM, dev_path).Get(NM_DEV, 'Metered', dbus_interface=DBUS_PROPS, timeout=TIMEOUT)
      if metered_prop in [NMMetered.NM_METERED_NO, NMMetered.NM_METERED_GUESS_NO]:
        return False
      if metered_prop not in [NMMetered.NM_METERED_YES, NMMetered.NM_METERED_GUESS_YES]:
        raise RuntimeError(f"{iface} Metered={metered_prop} (unknown)")
      return True
    except Exception as e:
      # a failed read or NM's "unknown" is not "unmetered" (Rule 2): metered until NM answers
      from openpilot.common.swaglog import cloudlog
      cloudlog.warning(f"get_network_metered: NetworkManager query for {iface} failed, WiFi treated as METERED: {e!r}")
      return True

  def get_modem_version(self):
    return self.get_modem_state().get('modem_version') or None

  def get_modem_temperatures(self):
    # only numbers: deviceState.modemTempC is List(Float32), anything else kills hardwared's publish thread
    temps = self.get_modem_state().get('temperatures', [])
    good = [t for t in temps if type(t) in (int, float)]
    if len(good) != len(temps):
      from openpilot.common.swaglog import cloudlog
      cloudlog.error(f"{MODEM_STATE_PATH}: dropped non-numeric modem temperatures: {temps!r}")
    return good

  def get_current_power_draw(self):
    return (self.read_param_file("/sys/class/hwmon/hwmon1/power1_input", int) / 1e6)

  def get_som_power_draw(self):
    return (self.read_param_file("/sys/class/power_supply/bms/voltage_now", int) * self.read_param_file("/sys/class/power_supply/bms/current_now", int) / 1e12)

  def shutdown(self):
    os.system("sudo poweroff")

  def get_thermal_config(self):
    intake, exhaust, gnss, bottomSoc = None, None, None, None
    if self.get_device_type() == "mici":
      gnss = ThermalZone("gnss")
      intake = ThermalZone("intake")
      exhaust = ThermalZone("exhaust")
      bottomSoc = ThermalZone("bottom_soc")
    return ThermalConfig(cpu=[ThermalZone(f"cpu{i}-silver-usr") for i in range(4)] +
                             [ThermalZone(f"cpu{i}-gold-usr") for i in range(4)],
                         gpu=[ThermalZone("gpu0-usr"), ThermalZone("gpu1-usr")],
                         dsp=ThermalZone("compute-hvx-usr"),
                         memory=ThermalZone("ddr-usr"),
                         pmic=[ThermalZone("pm8998_tz"), ThermalZone("pm8005_tz")],
                         intake=intake,
                         exhaust=exhaust,
                         gnss=gnss,
                         bottomSoc=bottomSoc)

  def set_display_power(self, on):
    try:
      with open("/sys/class/backlight/panel0-backlight/bl_power", "w") as f:
        f.write("0" if on else "4")
    except Exception:
      pass

  def set_screen_brightness(self, percentage):
    try:
      with open("/sys/class/backlight/panel0-backlight/max_brightness") as f:
        max_brightness = float(f.read().strip())

      val = int(percentage * (max_brightness / 100.))
      with open("/sys/class/backlight/panel0-backlight/brightness", "w") as f:
        f.write(str(val))
    except Exception:
      pass

  def get_screen_brightness(self):
    try:
      with open("/sys/class/backlight/panel0-backlight/max_brightness") as f:
        max_brightness = float(f.read().strip())

      with open("/sys/class/backlight/panel0-backlight/brightness") as f:
        return int(float(f.read()) / (max_brightness / 100.))
    except Exception:
      return 0

  def set_power_save(self, powersave_enabled):
    # amplifier, 100mW at idle
    if self.amplifier is not None:
      self.amplifier.set_global_shutdown(amp_disabled=powersave_enabled)
      if not powersave_enabled:
        self.amplifier.initialize_configuration()

    # *** CPU config ***

    # offline big cluster
    for i in range(4, 8):
      val = '0' if powersave_enabled else '1'
      sudo_write(val, f'/sys/devices/system/cpu/cpu{i}/online')

    for n in ('0', '4'):
      if powersave_enabled and n == '4':
        continue
      gov = 'ondemand' if powersave_enabled else 'performance'
      sudo_write(gov, f'/sys/devices/system/cpu/cpufreq/policy{n}/scaling_governor')
      if not powersave_enabled:
        # agnos20pnw (upstream c01b8be96): cap at 1689 MHz. AGNOS 19.7's comma.sh did this, AGNOS 20 leaves it to us
        sudo_write('1689600', f'/sys/devices/system/cpu/cpufreq/policy{n}/scaling_max_freq')

    # *** IRQ config ***

    # GPU, modeld core
    affine_irq(7, "kgsl-3d0")

    # camerad core
    camera_irqs = ("a5", "cci", "cpas_camnoc", "cpas-cdm", "csid", "ife", "csid-lite", "ife-lite")
    for n in camera_irqs:
      affine_irq(6, n)

  def get_gpu_usage_percent(self):
    try:
      with open('/sys/class/kgsl/kgsl-3d0/gpubusy') as f:
        used, total = f.read().strip().split()
      return 100.0 * int(used) / int(total)
    except Exception:
      return 0

  def initialize_hardware(self):
    install_modem_dropin()

    if self.amplifier is not None:
      self.amplifier.initialize_configuration()

    # Allow hardwared to write engagement status to kmsg
    os.system("sudo chmod a+w /dev/kmsg")

    # Ensure fan gpio is enabled so fan runs until shutdown, also turned on at boot by the ABL
    gpio_init(GPIO.SOM_ST_IO, True)
    gpio_set(GPIO.SOM_ST_IO, 1)

    # *** IRQ config ***

    # agnos20pnw (upstream c089b82d9): AGNOS 20 sets default_smp_affinity=3 and runs its background services
    # on cores 0-1, so no default_smp_affinity write here, and these move to core 2, off the cores AGNOS keeps
    affine_irq(2, "msm_vidc")  # encoders
    affine_irq(2, "i2c_geni")  # sensors

    # *** GPU config ***
    # https://github.com/commaai/agnos-kernel-sdm845/blob/master/arch/arm64/boot/dts/qcom/sdm845-gpu.dtsi#L216
    affine_irq(5, "fts_ts")    # touch
    affine_irq(5, "msm_drm")   # display
    sudo_write("1", "/sys/class/kgsl/kgsl-3d0/min_pwrlevel")
    sudo_write("1", "/sys/class/kgsl/kgsl-3d0/max_pwrlevel")
    sudo_write("1", "/sys/class/kgsl/kgsl-3d0/force_bus_on")
    sudo_write("1", "/sys/class/kgsl/kgsl-3d0/force_clk_on")
    sudo_write("1", "/sys/class/kgsl/kgsl-3d0/force_rail_on")
    sudo_write("1000", "/sys/class/kgsl/kgsl-3d0/idle_timer")
    sudo_write("performance", "/sys/class/kgsl/kgsl-3d0/devfreq/governor")
    sudo_write("710", "/sys/class/kgsl/kgsl-3d0/max_clock_mhz")

    # setup governors
    sudo_write("performance", "/sys/class/devfreq/soc:qcom,cpubw/governor")
    sudo_write("performance", "/sys/class/devfreq/soc:qcom,memlat-cpu0/governor")
    sudo_write("performance", "/sys/class/devfreq/soc:qcom,memlat-cpu4/governor")

    # *** VIDC (encoder) config ***
    sudo_write("N", "/sys/kernel/debug/msm_vidc/clock_scaling")
    sudo_write("Y", "/sys/kernel/debug/msm_vidc/disable_thermal_mitigation")

    # pandad core
    affine_irq(3, "spi_geni")         # SPI
    try:
      pid = subprocess.check_output(["pgrep", "-f", "spi0"], encoding='utf8').strip()
      subprocess.call(["sudo", "chrt", "-f", "-p", "1", pid])
      subprocess.call(["sudo", "taskset", "-pc", "3", pid])
    except subprocess.CalledProcessError as e:
      print(str(e))

  # agnos20pnw: no configure_modem(). AGNOS 20's modem.py configures the modem itself (EG25 data-centric
  # settings, APN from GsmApn, roaming from GsmRoaming) and there is no NetworkManager gsm profile to prime.

  def reboot_modem(self):
    # AGNOS 20.8: restarting modem.service no longer power cycles the modem (an eSIM switch needs that).
    # lte.sh resets and powers it up (GPIO), as upstream e3ede2a5b; modem.py re-initializes when the AT port
    # comes back. lte.sh start retries until the modem is on USB, so it gets a time limit.
    from openpilot.common.swaglog import cloudlog
    cmd = ["/usr/comma/lte/lte.sh", "start"]
    try:
      r = subprocess.run(cmd, capture_output=True, text=True, check=False, timeout=120)
    except subprocess.TimeoutExpired:
      cloudlog.error("reboot_modem: lte.sh start did not finish in 120 s, the modem may be off")
      return
    if r.returncode != 0:
      cloudlog.error(f"reboot_modem: lte.sh start failed rc={r.returncode}: {r.stderr.strip()}")

  def get_networks(self):
    r = {}

    wlan = iwlist.scan()
    if wlan is not None:
      r['wlan'] = wlan

    lte_info = self.get_network_info()
    if lte_info is not None:
      extra = lte_info['extra']

      # <state>,"LTE",<is_tdd>,<mcc>,<mnc>,<cellid>,<pcid>,<earfcn>,<freq_band_ind>,
      # <ul_bandwidth>,<dl_bandwidth>,<tac>,<rsrp>,<rsrq>,<rssi>,<sinr>,<srxlev>
      if 'LTE' in extra:
        extra = extra.split(',')
        try:
          r['lte'] = [{
            "mcc": int(extra[3]),
            "mnc": int(extra[4]),
            "cid": int(extra[5], 16),
            "nmr": [{"pci": int(extra[6]), "earfcn": int(extra[7])}],
          }]
        except (ValueError, IndexError):
          pass

    return r

  def get_modem_data_usage(self):
    # ppp0 byte counters, as modem.py publishes them. -1 = unknown (no modem state)
    ms = self.get_modem_state()
    return int(ms.get('tx_bytes', -1)), int(ms.get('rx_bytes', -1))

  def has_internal_panda(self):
    return True

  def reset_internal_panda(self):
    gpio_init(GPIO.STM_RST_N, True)
    gpio_init(GPIO.STM_BOOT0, True)

    gpio_set(GPIO.STM_RST_N, 1)
    gpio_set(GPIO.STM_BOOT0, 0)
    time.sleep(1)
    gpio_set(GPIO.STM_RST_N, 0)

  def recover_internal_panda(self):
    gpio_init(GPIO.STM_RST_N, True)
    gpio_init(GPIO.STM_BOOT0, True)

    gpio_set(GPIO.STM_RST_N, 1)
    gpio_set(GPIO.STM_BOOT0, 1)
    time.sleep(0.5)
    gpio_set(GPIO.STM_RST_N, 0)
    time.sleep(0.5)
    gpio_set(GPIO.STM_BOOT0, 0)

  def booted(self):
    # this normally boots within 8s, but on rare occasions takes 30+s
    encoder_state = sudo_read("/sys/kernel/debug/msm_vidc/core0/info")
    if "Core state: 0" in encoder_state and (time.monotonic() < 60*2):
      return False
    return True

if __name__ == "__main__":
  t = Tici()
  t.initialize_hardware()
  t.set_power_save(False)
  print(t.get_sim_info())
