#!/usr/bin/env python3
import cereal.messaging as messaging
from openpilot.common.params import Params, UnknownKeyName
from openpilot.common.realtime import config_realtime_process
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.monitoring.helpers import DriverMonitoring


def read_sleep_disabled(params) -> bool:
  # sleep2pnw: DisableSleepDetection; an unreadable key keeps sleep detection ON (the default) and says so
  try:
    return params.get_bool("DisableSleepDetection")
  except UnknownKeyName:
    cloudlog.error("sleep2pnw: DisableSleepDetection is not registered (stale params_pyx?), sleep detection stays ON")
    return False


def publish_sleep_status(params, DM, last: str | None) -> str:
  st = DM.sleep_status()
  if st != last:
    try:
      params.put_nonblocking("SleepDetectionStatus", st)
    except UnknownKeyName:
      cloudlog.error(f"sleep2pnw: SleepDetectionStatus is not registered (stale params_pyx?), settings row not updated: {st}")
  return st


def dmonitoringd_thread():
  config_realtime_process([0, 1, 2, 3], 5)

  params = Params()
  pm = messaging.PubMaster(['driverMonitoringState'])
  # madsop2pnw: 'madsState' -- while MADS holds lateral alone, selfdriveState.enabled is False but
  # openpilot IS steering. Without this, _update_events() takes the (not op_engaged) branch and
  # RESETS awareness every frame, i.e. no distraction monitoring at all while the truck steers
  # itself. Inert today: madsState.available is False unless the MADS panda is flashed.
  sm = messaging.SubMaster(['driverStateV2', 'liveCalibration', 'carState', 'selfdriveState', 'modelV2',
                            'madsState'], poll='driverStateV2')

  def new_dm():
    dm = DriverMonitoring(rhd_saved=params.get_bool("IsRhdDetected"), always_on=params.get_bool("AlwaysOnDM"))
    dm.sleep_disabled = read_sleep_disabled(params)
    return dm, publish_sleep_status(params, dm, None)

  # read before new_dm(): manager clears DriverTooDistracted first, then IsOffroad, so a drive that starts right here still starts clean
  offroad = params.get_bool("IsOffroad")
  DM, sleep_status = new_dm()
  demo_mode = offroad and params.get_bool("IsDriverViewEnabled")
  sleep_log = None  # sleep2pnw: 1 Hz dmSleep telemetry to ces_events while the sleep counter runs (lazy import below)
  sleep_log_err = 0

  # 20Hz <- dmonitoringmodeld
  while True:
    sm.update()
    if not sm.updated['driverStateV2']:
      # iterate when model has new output
      continue

    if offroad and not params.get_bool("IsOffroad"):
      # dmpreview2pnw: the camera preview kept this process alive over the start of the drive. Start clean before the first onroad
      # frame, as a new process does: DriverTooDistracted says if a lockout still holds (manager clears it at ignition on, before
      # it clears IsOffroad)
      offroad = demo_mode = False
      DM = None  # waits for a pending write of DriverTooDistracted, so that new_dm() reads it
      DM, sleep_status = new_dm()
      cloudlog.warning(f"dmpreview2pnw: onroad after a camera preview, driver monitoring starts clean, lockout={DM.too_distracted}")

    valid = sm.all_checks()
    ran = False
    if demo_mode and sm.valid['driverStateV2']:
      DM.run_step(sm, demo=demo_mode)
      ran = True
    elif valid:
      DM.run_step(sm, demo=demo_mode)
      ran = True

    # publish
    dat = DM.get_state_packet(valid=valid)
    pm.send('driverMonitoringState', dat)

    try:
      if sleep_log is None:
        from openpilot.selfdrive.monitoring.sleeplog_pnw import SleepLogger
        sleep_log = SleepLogger()
      ds = sm['driverStateV2']
      # DM state is stale when run_step did not run: the logger resets instead of logging it (no records in Park)
      sleep_log.step(DM, (ds.rightDriverData if DM.wheel_on_right else ds.leftDriverData).sleepProb,
                     active=ran and not demo_mode)
    except Exception:
      sleep_log_err += 1
      if sleep_log_err == 1 or sleep_log_err % 1200 == 0:
        cloudlog.exception(f"sleep2pnw: dmSleep telemetry step FAILED ({sleep_log_err} frames) -- sleep telemetry is DARK")

    # load live always-on toggle
    if sm['driverStateV2'].frameId % 40 == 1:
      offroad = offroad or params.get_bool("IsOffroad")  # only the clean start above ends it
      DM.always_on = params.get_bool("AlwaysOnDM")
      demo_mode = offroad and params.get_bool("IsDriverViewEnabled")  # in a drive the real monitoring goes on
      DM.sleep_disabled = read_sleep_disabled(params)
      sleep_status = publish_sleep_status(params, DM, sleep_status)

    # save rhd virtual toggle every 5 mins
    if (sm['driverStateV2'].frameId % 6000 == 0 and not offroad and
     DM.wheelpos.prob_offseter.filtered_stat.n > DM.settings._WHEELPOS_FILTER_MIN_COUNT and
     DM.wheel_on_right == (DM.wheelpos.prob_offseter.filtered_stat.M > DM.settings._WHEELPOS_THRESHOLD)):
      params.put_bool_nonblocking("IsRhdDetected", DM.wheel_on_right)

def main():
  dmonitoringd_thread()


if __name__ == '__main__':
  main()
