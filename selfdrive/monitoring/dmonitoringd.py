#!/usr/bin/env python3
import cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.monitoring.helpers import DriverMonitoring
from openpilot.selfdrive.monitoring.sleeplog_pnw import SleepLogger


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

  DM = DriverMonitoring(rhd_saved=params.get_bool("IsRhdDetected"), always_on=params.get_bool("AlwaysOnDM"))
  demo_mode=False
  sleep_log = SleepLogger()  # sleep2pnw: 1 Hz dmSleep telemetry to ces_events while the sleep counter runs
  sleep_log_err = 0

  # 20Hz <- dmonitoringmodeld
  while True:
    sm.update()
    if not sm.updated['driverStateV2']:
      # iterate when model has new output
      continue

    valid = sm.all_checks()
    if demo_mode and sm.valid['driverStateV2']:
      DM.run_step(sm, demo=demo_mode)
    elif valid:
      DM.run_step(sm, demo=demo_mode)

    # publish
    dat = DM.get_state_packet(valid=valid)
    pm.send('driverMonitoringState', dat)

    try:
      ds = sm['driverStateV2']
      sleep_log.step(DM, (ds.rightDriverData if DM.wheel_on_right else ds.leftDriverData).sleepProb)
    except Exception:
      sleep_log_err += 1
      if sleep_log_err == 1 or sleep_log_err % 1200 == 0:
        cloudlog.exception(f"sleep2pnw: dmSleep telemetry step FAILED ({sleep_log_err} frames) -- sleep telemetry is DARK")

    # load live always-on toggle
    if sm['driverStateV2'].frameId % 40 == 1:
      DM.always_on = params.get_bool("AlwaysOnDM")
      demo_mode = params.get_bool("IsDriverViewEnabled")

    # save rhd virtual toggle every 5 mins
    if (sm['driverStateV2'].frameId % 6000 == 0 and not demo_mode and
     DM.wheelpos.prob_offseter.filtered_stat.n > DM.settings._WHEELPOS_FILTER_MIN_COUNT and
     DM.wheel_on_right == (DM.wheelpos.prob_offseter.filtered_stat.M > DM.settings._WHEELPOS_THRESHOLD)):
      params.put_bool_nonblocking("IsRhdDetected", DM.wheel_on_right)

def main():
  dmonitoringd_thread()


if __name__ == '__main__':
  main()
