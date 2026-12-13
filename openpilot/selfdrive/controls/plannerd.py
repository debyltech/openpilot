#!/usr/bin/env python3
from opendbc.car.structs import car
from openpilot.common.params import Params
from openpilot.common.realtime import Priority, config_realtime_process
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.ldw import LaneDepartureWarning
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
import openpilot.cereal.messaging as messaging


def main():
  config_realtime_process(5, Priority.CTRL_LOW)

  cloudlog.info("plannerd is waiting for CarParams")
  params = Params()
  CP = messaging.log_from_bytes(params.get("CarParams", block=True), car.CarParams)
  cloudlog.info("plannerd got CarParams: %s", CP.brand)

  ldw = LaneDepartureWarning()
  longitudinal_planner = LongitudinalPlanner(CP)
  pm = messaging.PubMaster(['longitudinalPlan', 'driverAssistance'])
  # mapdOut and speedSign only feed the speed-limit sign and run only while their toggles are on: never invalidate the plan
  sign_inputs = ['mapdOut', 'speedSign']
  sm = messaging.SubMaster(['carControl', 'carState', 'controlsState', 'vehicleParameters', 'radarState', 'modelV2', 'selfdriveState',
                            *sign_inputs], poll='modelV2', ignore_alive=sign_inputs, ignore_avg_freq=sign_inputs, ignore_valid=sign_inputs)

  while True:
    sm.update()
    if sm.updated['modelV2']:
      longitudinal_planner.update(sm)
      md = sm['mapdOut'] if sm.alive['mapdOut'] and sm['mapdOut'].tileLoaded else None
      ss = sm['speedSign']  # the held sign: a missed message must not drop it
      road = (md.wayRef, md.wayName) if md else ('', '')
      yaw_rate = sm['carState'].vEgo * sm['controlsState'].curvature
      longitudinal_planner.speed_limit.update(md.speedLimit if md else 0.0, md.nextSpeedLimit if md else 0.0,
                                              md.nextSpeedLimitDistance if md else 0.0,
                                              md.highwayClass if md else 0, sm['modelV2'].laneLineProbs, sm['carState'].vEgo,
                                              ss.speedLimit, ss.signId, road[0], yaw_rate, road[1])
      longitudinal_planner.ahead.update(ss.aheadLimit, ss.aheadId, ss.signId, sm['selfdriveState'].personality, sm['carState'],
                                        md.highwayClass if md else 0, road[0], yaw_rate, road[1])
      longitudinal_planner.publish(sm, pm)

      ldw.update(sm.frame, sm['modelV2'], sm['carState'], sm['carControl'])
      msg = messaging.new_message('driverAssistance')
      msg.valid = sm.all_checks()
      msg.driverAssistance.leftLaneDeparture = ldw.left
      msg.driverAssistance.rightLaneDeparture = ldw.right
      pm.send('driverAssistance', msg)


if __name__ == "__main__":
  main()
