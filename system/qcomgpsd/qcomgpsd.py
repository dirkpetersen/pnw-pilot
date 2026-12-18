#!/usr/bin/env python3
import fcntl
import os
import sys
import signal
import itertools
import math
import time
from serial import Serial
import datetime
from typing import NoReturn
from struct import unpack_from, calcsize, pack

from cereal import log
import cereal.messaging as messaging
from openpilot.common.gpio import gpio_init, gpio_set
from openpilot.common.utils import retry
from openpilot.common.time_helpers import system_time_valid
from openpilot.system.hardware.tici.pins import GPIO
from openpilot.common.swaglog import cloudlog
from openpilot.system.qcomgpsd.modemdiag import ModemDiag, DIAG_LOG_F, setup_logs, send_recv
from openpilot.system.qcomgpsd.structs import (dict_unpacker, position_report, relist,
                                              gps_measurement_report, gps_measurement_report_sv,
                                              glonass_measurement_report, glonass_measurement_report_sv,
                                              oemdre_measurement_report, oemdre_measurement_report_sv, oemdre_svpoly_report,
                                              LOG_GNSS_GPS_MEASUREMENT_REPORT, LOG_GNSS_GLONASS_MEASUREMENT_REPORT,
                                              LOG_GNSS_POSITION_REPORT, LOG_GNSS_OEMDRE_MEASUREMENT_REPORT,
                                              LOG_GNSS_OEMDRE_SVPOLY_REPORT)

DEBUG = int(os.getenv("DEBUG", "0"))==1

LOG_TYPES = [
  LOG_GNSS_GPS_MEASUREMENT_REPORT,
  LOG_GNSS_GLONASS_MEASUREMENT_REPORT,
  LOG_GNSS_OEMDRE_MEASUREMENT_REPORT,
  LOG_GNSS_POSITION_REPORT,
  LOG_GNSS_OEMDRE_SVPOLY_REPORT,
]


miscStatusFields = {
  "multipathEstimateIsValid": 0,
  "directionIsValid": 1,
}

measurementStatusFields = {
  "subMillisecondIsValid": 0,
  "subBitTimeIsKnown": 1,
  "satelliteTimeIsKnown": 2,
  "bitEdgeConfirmedFromSignal": 3,
  "measuredVelocity": 4,
  "fineOrCoarseVelocity": 5,
  "lockPointValid": 6,
  "lockPointPositive": 7,

  "lastUpdateFromDifference": 9,
  "lastUpdateFromVelocityDifference": 10,
  "strongIndicationOfCrossCorelation": 11,
  "tentativeMeasurement": 12,
  "measurementNotUsable": 13,
  "sirCheckIsNeeded": 14,
  "probationMode": 15,

  "multipathIndicator": 24,
  "imdJammingIndicator": 25,
  "lteB13TxJammingIndicator": 26,
  "freshMeasurementIndicator": 27,
}

measurementStatusGPSFields = {
  "gpsRoundRobinRxDiversity": 18,
  "gpsRxDiversity": 19,
  "gpsLowBandwidthRxDiversityCombined": 20,
  "gpsHighBandwidthNu4": 21,
  "gpsHighBandwidthNu8": 22,
  "gpsHighBandwidthUniform": 23,
}

measurementStatusGlonassFields = {
  "glonassMeanderBitEdgeValid": 16,
  "glonassTimeMarkValid": 17
}

@retry(attempts=10, delay=1.0)
def try_setup_logs(diag, logs):
  return setup_logs(diag, logs)

AT_PORT = "/dev/modem_at0"
AT_LOCK = "/dev/shm/modem.lock"  # agnos20pnw: shared with AGNOS 20's modem.py and the LPA (same as upstream 1.0)
# agnos20pnw: modem.py and the LPA hold the lock for one AT exchange (5 s read timeout per line). A holder that never
# lets go would otherwise hang qcomgpsd with no GPS and no error, so give up loudly after this long.
AT_LOCK_TIMEOUT = 30.
# agnos20pnw: the lock is held while the reply comes in. URCs on the port each restart readline()'s 5 s timeout, so a
# reply that never ends must not keep the lock: the whole reply gets this long.
AT_REPLY_TIMEOUT = 15.
AT_PORT_MISSING_ERROR_S = 60.  # wait_for_modem() says so once the AT port has been missing this long
# agnos20pnw: the lock file at_cmd() has open. A flock belongs to the open file, so the SIGINT/SIGTERM handler's own
# at_cmd() would wait on the call it interrupted; release_interrupted_at_lock() lets that one go first.
_at_lock_file = None
_last_at_error: tuple[str, str] | None = None

def release_interrupted_at_lock() -> None:
  if _at_lock_file is not None:
    cloudlog.warning("qcomgpsd: signal arrived inside an AT command, releasing its port lock")
    fcntl.flock(_at_lock_file.fileno(), fcntl.LOCK_UN)

@retry(attempts=5, delay=1.0)
def at_cmd(cmd: str) -> str:
  global _at_lock_file, _last_at_error
  with os.fdopen(os.open(AT_LOCK, os.O_CREAT | os.O_RDWR, 0o666), "r+") as lock:
    _at_lock_file = lock
    try:
      deadline = time.monotonic() + AT_LOCK_TIMEOUT
      while True:
        try:
          fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
          break
        except BlockingIOError:
          if time.monotonic() > deadline:
            cloudlog.error(f"qcomgpsd: {AT_LOCK} held by another process for over {AT_LOCK_TIMEOUT:.0f} s, {cmd} not sent")
            raise TimeoutError(f"AT port lock timeout: {cmd}") from None
          time.sleep(0.05)
      with Serial(AT_PORT, baudrate=115200, timeout=5, write_timeout=5) as ser:
        ser.reset_input_buffer()
        ser.write(f"{cmd}\r".encode())
        lines = []
        reply_deadline = time.monotonic() + AT_REPLY_TIMEOUT
        while True:
          if time.monotonic() > reply_deadline:
            raise RuntimeError(f"AT command {cmd}: no OK/ERROR within {AT_REPLY_TIMEOUT:.0f} s")
          line = ser.readline()
          if not line:
            raise RuntimeError(f"AT command timeout: {cmd}")
          line = line.decode('utf-8', errors='replace').strip()
          if line in ("OK", "ERROR") or line.startswith("+CME ERROR"):
            # agnos20pnw: an ERROR reply still returns "" as before (callers decide), but is logged: once per
            # change, so a modem that keeps refusing the same command does not flood the log.
            if line != "OK" and _last_at_error != (cmd, line):
              cloudlog.warning(f"qcomgpsd: {cmd} -> {line}")
            _last_at_error = None if line == "OK" else (cmd, line)
            break
          if line and line != cmd:
            lines.append(line)
      return '\n'.join(lines)
    finally:
      _at_lock_file = None

def gps_enabled() -> bool:
  return "QGPS: 1" in at_cmd("AT+QGPS?")

def inject_xtra_time(send=None) -> bool:
  """Sends the system time (the caller checks it is valid). Returns whether the modem accepted it (an ERROR reply
  returns "" like OK, at_cmd() tells them apart only through _last_at_error)."""
  time_str = datetime.datetime.now(datetime.UTC).replace(tzinfo=None).strftime("%Y/%m/%d,%H:%M:%S")
  (send or at_cmd)(f"AT+QGPSXTRATIME=0,\"{time_str}\",1,1,1000")
  return _last_at_error is None

@retry(attempts=5, delay=1.0)
def setup_quectel(diag: ModemDiag) -> bool:
  """Returns True if the XTRA time still has to go in: the system time was not valid yet, main() sends it later."""
  # enable OEMDRE in the NV
  # TODO: it has to reboot for this to take effect
  DIAG_NV_READ_F = 38
  DIAG_NV_WRITE_F = 39
  NV_GNSS_OEM_FEATURE_MASK = 7165
  send_recv(diag, DIAG_NV_WRITE_F, pack('<HI', NV_GNSS_OEM_FEATURE_MASK, 1))
  send_recv(diag, DIAG_NV_READ_F, pack('<H', NV_GNSS_OEM_FEATURE_MASK))

  try_setup_logs(diag, LOG_TYPES)

  if gps_enabled():
    at_cmd("AT+QGPSEND")

  if "GPS_COLD_START" in os.environ:
    # deletes all assistance
    at_cmd("AT+QGPSDEL=0")
  else:
    # allow module to perform hot start
    at_cmd("AT+QGPSDEL=1")

  # disable DPO power savings for more accuracy
  at_cmd("AT+QGPSCFG=\"dpoenable\",0")
  # don't automatically turn on GNSS on powerup
  at_cmd("AT+QGPSCFG=\"autogps\",0")

  # agnos20pnw: no internet assistance (XTRA) injection. It went through `mmcli --location-inject-assistance-data`,
  # and AGNOS 20 has no ModemManager. Upstream 1.0 dropped it too; its on-device tests were already skipped
  # ("XTRA injection via QMI needs debugging on AGNOS 17"). Cold fixes can take longer. Said once per start:
  cloudlog.warning("qcomgpsd: AGPS/XTRA assistance injection is not available on AGNOS 20 (no ModemManager)")
  at_cmd("AT+QGPSXTRA=1")
  at_cmd("AT+QGPSSUPLURL=\"NULL\"")
  xtra_time_pending = not system_time_valid()
  if xtra_time_pending:
    cloudlog.warning("qcomgpsd: system time not valid yet, XTRA time injection deferred until it is")
  elif inject_xtra_time():  # a rejection is logged by at_cmd()
    cloudlog.warning("qcomgpsd: XTRA time injected")

  at_cmd("AT+QGPSCFG=\"outport\",\"usbnmea\"")
  at_cmd("AT+QGPS=1")
  if not gps_enabled():
    # agnos20pnw: say so instead of waiting on diag with the GNSS engine off
    cloudlog.error("qcomgpsd: GNSS is not on after AT+QGPS=1, expect no GPS fix")

  # enable OEMDRE mode
  DIAG_SUBSYS_CMD_F = 75
  DIAG_SUBSYS_GPS = 13
  CGPS_DIAG_PDAPI_CMD = 0x64
  CGPS_OEM_CONTROL = 202
  GPSDIAG_OEMFEATURE_DRE = 1
  GPSDIAG_OEM_DRE_ON = 1

  # gpsdiag_OemControlReqType
  send_recv(diag, DIAG_SUBSYS_CMD_F, pack('<BHBBIIII',
    DIAG_SUBSYS_GPS,           # Subsystem Id
    CGPS_DIAG_PDAPI_CMD,       # Subsystem Command Code
    CGPS_OEM_CONTROL,          # CGPS Command Code
    0,                         # Version
    GPSDIAG_OEMFEATURE_DRE,
    GPSDIAG_OEM_DRE_ON,
    0,0
  ))
  return xtra_time_pending

def teardown_quectel(diag):
  at_cmd("AT+QGPSCFG=\"outport\",\"none\"")
  if gps_enabled():
    at_cmd("AT+QGPSEND")
  try_setup_logs(diag, [])


def wait_for_modem():
  cloudlog.warning("waiting for modem to come up")
  # agnos20pnw: AGNOS 20's modem.py makes this link; if it never comes (modem.service down, or not AGNOS 20), say so
  t0 = time.monotonic()
  said = False
  while not os.path.exists(AT_PORT):
    if not said and time.monotonic() - t0 > AT_PORT_MISSING_ERROR_S:
      cloudlog.error(f"qcomgpsd: {AT_PORT} missing for {AT_PORT_MISSING_ERROR_S:.0f} s (modem.service not running?), no GPS until it appears")
      said = True
    time.sleep(0.5)
  # wait until the modem GNSS subsystem responds
  last_error = None
  while True:
    try:
      # agnos20pnw: one try per loop (this loop is the retry), so the log shows the real error and not @retry's
      resp = at_cmd.__wrapped__("AT+QGPS?")
      if "+QGPS:" in resp:
        return
      if f"reply {resp!r}" != last_error:
        cloudlog.error(f"qcomgpsd: AT+QGPS? answered without +QGPS: ({resp!r}), retrying")
        last_error = f"reply {resp!r}"
    except Exception as e:
      # agnos20pnw: say why there is no GPS (port permissions, lock, no reply), once per change of reason
      if repr(e) != last_error:
        cloudlog.exception("qcomgpsd: modem does not answer AT+QGPS?, retrying")
        last_error = repr(e)
    time.sleep(0.5)


def main() -> NoReturn:
  unpack_gps_meas, size_gps_meas = dict_unpacker(gps_measurement_report, True)
  unpack_gps_meas_sv, size_gps_meas_sv = dict_unpacker(gps_measurement_report_sv, True)

  unpack_glonass_meas, size_glonass_meas = dict_unpacker(glonass_measurement_report, True)
  unpack_glonass_meas_sv, size_glonass_meas_sv = dict_unpacker(glonass_measurement_report_sv, True)

  unpack_oemdre_meas, size_oemdre_meas = dict_unpacker(oemdre_measurement_report, True)
  unpack_oemdre_meas_sv, size_oemdre_meas_sv = dict_unpacker(oemdre_measurement_report_sv, True)

  unpack_svpoly, _ = dict_unpacker(oemdre_svpoly_report, True)
  unpack_position, _ = dict_unpacker(position_report)

  unpack_position, _ = dict_unpacker(position_report)

  wait_for_modem()

  def cleanup(sig, frame):
    cloudlog.warning("caught sig disabling quectel gps")
    # agnos20pnw: a second signal must not start a second teardown on top of this one
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)

    gpio_set(GPIO.GNSS_PWR_EN, False)
    release_interrupted_at_lock()
    try:
      teardown_quectel(diag)
      cloudlog.warning("quectel cleanup done")
    except NameError:
      cloudlog.warning('quectel not yet setup')
    except Exception:
      # agnos20pnw: exit anyway; an exception from here could be caught by an interrupted @retry and keep us running
      cloudlog.exception("qcomgpsd: quectel teardown failed")

    sys.exit(0)
  signal.signal(signal.SIGINT, cleanup)
  signal.signal(signal.SIGTERM, cleanup)

  # connect to modem
  diag = ModemDiag()
  xtra_time_pending = setup_quectel(diag)
  cloudlog.warning("quectel setup done")
  gpio_init(GPIO.GNSS_PWR_EN, True)
  gpio_set(GPIO.GNSS_PWR_EN, True)

  pm = messaging.PubMaster(['qcomGnss', 'gpsLocation'])

  while 1:
    if xtra_time_pending and system_time_valid():
      xtra_time_pending = False  # one try without @retry: a failing modem must not stall the GPS loop again and again
      try:
        if inject_xtra_time(at_cmd.__wrapped__):
          cloudlog.warning("qcomgpsd: system time valid now, XTRA time injected")
        else:
          cloudlog.error("qcomgpsd: deferred XTRA time injection rejected by the modem")
      except Exception:
        cloudlog.exception("qcomgpsd: deferred XTRA time injection failed")

    opcode, payload = diag.recv()
    if opcode != DIAG_LOG_F:
      cloudlog.error(f"Unhandled opcode: {opcode}")
      continue

    (pending_msgs, log_outer_length), inner_log_packet = unpack_from('<BH', payload), payload[calcsize('<BH'):]
    if pending_msgs > 0:
      cloudlog.debug(f"have {pending_msgs} pending messages")
    assert log_outer_length == len(inner_log_packet)

    (log_inner_length, log_type, log_time), log_payload = unpack_from('<HHQ', inner_log_packet), inner_log_packet[calcsize('<HHQ'):]
    assert log_inner_length == len(inner_log_packet)

    if log_type not in LOG_TYPES:
      continue

    if DEBUG:
      print(f"{time.time():.4f}: got log: {log_type} len {len(log_payload)}")  # noqa: TID251

    if log_type == LOG_GNSS_OEMDRE_MEASUREMENT_REPORT:
      msg = messaging.new_message('qcomGnss', valid=True)

      gnss = msg.qcomGnss
      gnss.logTs = log_time
      gnss.init('drMeasurementReport')
      report = gnss.drMeasurementReport

      dat = unpack_oemdre_meas(log_payload)
      for k,v in dat.items():
        if k in ["gpsTimeBias", "gpsClockTimeUncertainty"]:
          k += "Ms"
        if k == "version":
          assert v == 2
        elif k == "svCount" or k.startswith("cdmaClockInfo["):
          # TODO: should we save cdmaClockInfo?
          pass
        elif k == "systemRtcValid":
          setattr(report, k, bool(v))
        else:
          setattr(report, k, v)

      report.init('sv', dat['svCount'])
      sats = log_payload[size_oemdre_meas:]
      for i in range(dat['svCount']):
        sat = unpack_oemdre_meas_sv(sats[size_oemdre_meas_sv*i:size_oemdre_meas_sv*(i+1)])
        sv = report.sv[i]
        sv.init('measurementStatus')
        for k,v in sat.items():
          if k in ["unkn", "measurementStatus2"]:
            pass
          elif k == "multipathEstimateValid":
            sv.measurementStatus.multipathEstimateIsValid = bool(v)
          elif k == "directionValid":
            sv.measurementStatus.directionIsValid = bool(v)
          elif k == "goodParity":
            setattr(sv, k, bool(v))
          elif k == "measurementStatus":
            for kk,vv in measurementStatusFields.items():
              setattr(sv.measurementStatus, kk, bool(v & (1<<vv)))
          else:
            setattr(sv, k, v)
      pm.send('qcomGnss', msg)
    elif log_type == LOG_GNSS_POSITION_REPORT:
      report = unpack_position(log_payload)
      if report["u_PosSource"] != 2:
        continue
      # uint16_t max is an invalid sentinel value from the modem
      if report['w_GpsWeekNumber'] >= 0xFFFF:
        continue
      vNED = [report["q_FltVelEnuMps[1]"], report["q_FltVelEnuMps[0]"], -report["q_FltVelEnuMps[2]"]]
      vNEDsigma = [report["q_FltVelSigmaMps[1]"], report["q_FltVelSigmaMps[0]"], -report["q_FltVelSigmaMps[2]"]]

      msg = messaging.new_message('gpsLocation', valid=True)
      gps = msg.gpsLocation
      gps.latitude = report["t_DblFinalPosLatLon[0]"] * 180/math.pi
      gps.longitude = report["t_DblFinalPosLatLon[1]"] * 180/math.pi
      gps.altitude = report["q_FltFinalPosAlt"]
      gps.speed = math.sqrt(sum([x**2 for x in vNED]))
      gps.bearingDeg = report["q_FltHeadingRad"] * 180/math.pi

      # TODO needs update if there is another leap second, after june 2024?
      dt_timestamp = (datetime.datetime(1980, 1, 6, 0, 0, 0, 0, datetime.UTC) +
                      datetime.timedelta(weeks=report['w_GpsWeekNumber']) +
                      datetime.timedelta(seconds=(1e-3*report['q_GpsFixTimeMs'] - 18)))
      gps.unixTimestampMillis = dt_timestamp.timestamp()*1e3
      gps.source = log.GpsLocationData.SensorSource.qcomdiag
      gps.vNED = vNED
      gps.verticalAccuracy = report["q_FltVdop"]
      gps.bearingAccuracyDeg = report["q_FltHeadingUncRad"] * 180/math.pi if (report["q_FltHeadingUncRad"] != 0) else 180
      gps.speedAccuracy = math.sqrt(sum([x**2 for x in vNEDsigma]))
      # quectel gps verticalAccuracy is clipped to 500, set invalid if so
      gps.hasFix = gps.verticalAccuracy != 500
      pm.send('gpsLocation', msg)

    elif log_type == LOG_GNSS_OEMDRE_SVPOLY_REPORT:
      msg = messaging.new_message('qcomGnss', valid=True)
      dat = unpack_svpoly(log_payload)
      dat = relist(dat)
      gnss = msg.qcomGnss
      gnss.logTs = log_time
      gnss.init('drSvPoly')
      poly = gnss.drSvPoly
      for k,v in dat.items():
        if k == "version":
          assert v == 2
        elif k == "flags":
          pass
        else:
          setattr(poly, k, v)

      '''
      # Timestamp glonass polys with GPSTime
      from laika.gps_time import GPSTime, utc_to_gpst, get_leap_seconds
      from laika.helpers import get_prn_from_nmea_id
      prn = get_prn_from_nmea_id(poly.svId)
      if prn[0] == 'R':
        epoch = GPSTime(current_gps_time.week, (poly.t0 - 3*SECS_IN_HR + SECS_IN_DAY) % (SECS_IN_WEEK) + get_leap_seconds(current_gps_time))
      else:
        epoch = GPSTime(current_gps_time.week, poly.t0)

      # handle week rollover
      if epoch.tow < SECS_IN_DAY and current_gps_time.tow > 6*SECS_IN_DAY:
        epoch.week += 1
      elif epoch.tow > 6*SECS_IN_DAY and current_gps_time.tow < SECS_IN_DAY:
        epoch.week -= 1

      poly.gpsWeek = epoch.week
      poly.gpsTow = epoch.tow
      '''
      pm.send('qcomGnss', msg)

    elif log_type in [LOG_GNSS_GPS_MEASUREMENT_REPORT, LOG_GNSS_GLONASS_MEASUREMENT_REPORT]:
      msg = messaging.new_message('qcomGnss', valid=True)

      gnss = msg.qcomGnss
      gnss.logTs = log_time
      gnss.init('measurementReport')
      report = gnss.measurementReport

      if log_type == LOG_GNSS_GPS_MEASUREMENT_REPORT:
        dat = unpack_gps_meas(log_payload)
        sats = log_payload[size_gps_meas:]
        unpack_meas_sv, size_meas_sv = unpack_gps_meas_sv, size_gps_meas_sv
        report.source = 0  # gps
        measurement_status_fields = (measurementStatusFields.items(), measurementStatusGPSFields.items())
      elif log_type == LOG_GNSS_GLONASS_MEASUREMENT_REPORT:
        dat = unpack_glonass_meas(log_payload)
        sats = log_payload[size_glonass_meas:]
        unpack_meas_sv, size_meas_sv = unpack_glonass_meas_sv, size_glonass_meas_sv
        report.source = 1  # glonass
        measurement_status_fields = (measurementStatusFields.items(), measurementStatusGlonassFields.items())
      else:
        raise RuntimeError(f"invalid log_type: {log_type}")

      for k,v in dat.items():
        if k == "version":
          assert v == 0
        elif k == "week":
          report.gpsWeek = v
        elif k == "svCount":
          pass
        else:
          setattr(report, k, v)
      report.init('sv', dat['svCount'])
      if dat['svCount'] > 0:
        assert len(sats)//dat['svCount'] == size_meas_sv
        for i in range(dat['svCount']):
          sv = report.sv[i]
          sv.init('measurementStatus')
          sat = unpack_meas_sv(sats[size_meas_sv*i:size_meas_sv*(i+1)])
          for k,v in sat.items():
            if k == "parityErrorCount":
              sv.gpsParityErrorCount = v
            elif k == "frequencyIndex":
              sv.glonassFrequencyIndex = v
            elif k == "hemmingErrorCount":
              sv.glonassHemmingErrorCount = v
            elif k == "measurementStatus":
              for kk,vv in itertools.chain(*measurement_status_fields):
                setattr(sv.measurementStatus, kk, bool(v & (1<<vv)))
            elif k == "miscStatus":
              for kk,vv in miscStatusFields.items():
                setattr(sv.measurementStatus, kk, bool(v & (1<<vv)))
            elif k == "pad":
              pass
            else:
              setattr(sv, k, v)

      pm.send('qcomGnss', msg)

if __name__ == "__main__":
  main()
