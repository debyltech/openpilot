#!/usr/bin/env python3
"""highbeamd: asks for high beams on a dark, clear road (docs-nap/auto-high-beams.md). The detector is in the private add-on.

Shadow mode: it only publishes highBeam, nothing switches the lights yet. Runs on the CPU at 10 Hz. selfdrived ignores
this process; whoever acts on the request must drop it as soon as highBeam stops arriving.
"""
import os
import time

import numpy as np

from dbt_speedsign.lights import LightDetector
from msgq.visionipc import VisionIpcClient
from opendbc.car.structs import car
from openpilot.cereal import messaging
from openpilot.cereal.visionipc import VisionStreamType
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.highbeams.auto_high_beam import DARK_OFF, AutoHighBeam
from openpilot.system.camerad.cameras.nv12_info import get_nv12_info

STEP = 2  # every other camera frame: 10 Hz
LEAD_PROB = .5


def main():
  os.nice(10)
  detector, auto = LightDetector(), AutoHighBeam()
  vipc = VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_NARROW_ROAD, True)
  while not vipc.connect(False):
    time.sleep(0.1)
  stride, y_h, uv_h, _ = get_nv12_info(vipc.width, vipc.height)
  cloudlog.warning("highbeamd: road stream connected")

  sm = messaging.SubMaster(['narrowRoadCameraState', 'modelV2'])
  pm = messaging.PubMaster(['highBeam'])
  car_state = messaging.sub_sock('carState')  # every one: a pull can be a single lever message
  v_ego, drive, last = 0., False, -STEP
  while True:
    buf = vipc.recv()
    if buf is None or 0 <= vipc.frame_id - last < STEP:
      continue
    last, t0 = vipc.frame_id, time.perf_counter()
    for m in messaging.drain_sock(car_state):
      auto.stalk(m.logMonoTime * 1e-9, m.carState.highBeamStalkState)
      v_ego, drive = m.carState.vEgo, m.carState.gearShifter == car.CarState.GearShifter.drive
    sm.update(0)
    data = np.frombuffer(buf.data, dtype=np.uint8)
    y = data[:stride * y_h].reshape(y_h, stride)[:vipc.height, :vipc.width]
    uv = data[stride * y_h:stride * (y_h + uv_h)].reshape(uv_h, stride)[:vipc.height // 2, :vipc.width].reshape(vipc.height // 2, -1, 2)
    exposure = sm['narrowRoadCameraState'].exposureValPercent if sm.alive['narrowRoadCameraState'] else 0.
    vehicle, lights = detector.update(y, uv) if exposure > DARK_OFF else (0., 0)  # no work by day
    leads = sm['modelV2'].leadsV3
    if len(leads) and leads[0].prob > LEAD_PROB:
      vehicle = 1.

    msg = messaging.new_message('highBeam', valid=True)
    hb = msg.highBeam
    hb.request = auto.update(time.monotonic(), v_ego, drive, exposure, lights, vehicle)
    hb.enabled, hb.dark, hb.lights, hb.vehicleProb = auto.enabled, auto.dark, lights, vehicle
    hb.frameId, hb.executionTime = vipc.frame_id, time.perf_counter() - t0
    pm.send('highBeam', msg)


if __name__ == "__main__":
  main()
