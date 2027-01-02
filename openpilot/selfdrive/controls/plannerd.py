#!/usr/bin/env python3
from opendbc.car.structs import car
from openpilot.common.params import Params
from openpilot.common.realtime import Priority, config_realtime_process
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.ldw import LaneDepartureWarning
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
import openpilot.cereal.messaging as messaging


def main():
  # plancore3pnw: not upstream's 6. At real-time priority there it holds up camerad: a late model makes the next camera frame late
  config_realtime_process(5, Priority.CTRL_LOW)

  cloudlog.info("plannerd is waiting for CarParams")
  params = Params()
  CP = messaging.log_from_bytes(params.get("CarParams", block=True), car.CarParams)
  cloudlog.info("plannerd got CarParams: %s", CP.brand)

  ldw = LaneDepartureWarning()
  longitudinal_planner = LongitudinalPlanner(CP)
  # Our extra inputs. Each has its own handling when it is missing, so none of them may make the plan invalid (that ends the drive):
  #   selfdriveStatePnw: Experimental or Chill. Missing = the model's limits stay on, nothing speeds up, logged (LongitudinalPlanner)
  #   mapdOut: mapd's suggested speed. Missing = no cap from it
  #   carStatePnw: Ford's own lead object, the camera's speed limit and the Tesla's distance dial. Missing = no auto start in the
  #     Lightning, no camera limit, and the dial's last position stays; logged
  #   customReserved6: jlball2pnw, whose speed is in modelV2, and what the small model sees while modelV2 is the big one's. Never sent = the small model
  #     drives; lost = no Set Speed Assist and no open path for a start, and the last curve of the small model stays; logged
  #   radarStatePnw: the small model's leads while radarState has the big one's. Comes from radard right after radarState. Never sent = none
  pnw = ['selfdriveStatePnw', 'mapdOut', 'carStatePnw', 'customReserved6', 'radarStatePnw']
  pm = messaging.PubMaster(['longitudinalPlan', 'driverAssistance', 'vtscState'])  # vtsc: + vtscState
  sm = messaging.SubMaster(['carControl', 'carState', 'controlsState', 'radarState', 'modelV2', 'selfdriveState', 'vehicleParameters'] + pnw,
                           poll='modelV2', ignore_alive=pnw, ignore_avg_freq=pnw, ignore_valid=pnw)

  while True:
    sm.update()
    if sm.updated['modelV2']:
      longitudinal_planner.update(sm)
      longitudinal_planner.publish(sm, pm)

      ldw.update(sm.frame, sm['modelV2'], sm['carState'], sm['carControl'])
      msg = messaging.new_message('driverAssistance')
      msg.valid = sm.all_checks()
      msg.driverAssistance.leftLaneDeparture = ldw.left
      msg.driverAssistance.rightLaneDeparture = ldw.right
      pm.send('driverAssistance', msg)


if __name__ == "__main__":
  main()
