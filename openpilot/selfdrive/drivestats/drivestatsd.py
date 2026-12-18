#!/usr/bin/env python3
"""drivestatsd: counts the drive while onroad and keeps it on the device (docs-nap/drive-stats.md).

Only reads published messages. Saved every minute, in Park and at the end, so a power cut costs a minute at most. Params
writes are atomic, and a full disk only loses the write. selfdrived ignores this process, so a crash leaves the drive alone.
"""
import datetime
import time

from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.common.time_helpers import system_time_valid
from openpilot.selfdrive.drivestats.counter import DriveCounter, Gear, Latest
from openpilot.selfdrive.drivestats.store import PARAM, add_drive, load

SAVE_EVERY = 60.  # s
SERVICES = ["modelV2", "selfdriveState", "carControl", "controlsState", "driverMonitoringState"]


def update_latest(o: Latest, service: str, m) -> None:
  if service == "selfdriveState":
    o.enabled = m.enabled
  elif service == "carControl":
    o.lat_active = m.latActive
  elif service == "controlsState":
    o.curvature = m.curvature
  elif service == "modelV2":
    o.lane_change = m.meta.laneChangeState.raw
    if o.lane_change and len(m.laneLineProbs) == 4:
      o.lane_prob = min(m.laneLineProbs[1], m.laneLineProbs[2])
  elif service == "driverMonitoringState":
    o.alert_level = m.alertLevel.raw


def main():
  params = Params()
  before = load(params)
  counter, latest = DriveCounter(), Latest()
  sm = messaging.SubMaster(SERVICES, poll="modelV2")
  car_state = messaging.sub_sock("carState")  # every one: a stalk press is a single message
  day = None
  saved, parked = time.monotonic(), True

  def save():
    params.put(PARAM, add_drive(before, counter.d, day), block=True)

  try:
    while True:
      sm.update()
      for s in SERVICES:
        if sm.updated[s]:
          update_latest(latest, s, sm[s])
      gear = None
      for m in messaging.drain_sock(car_state):
        counter.update(m.logMonoTime * 1e-9, m.carState, latest)
        gear = m.carState.gearShifter
      if gear is None:
        continue
      if day is None and system_time_valid():
        day = datetime.datetime.now().strftime("%Y-%m-%d")
      now_parked = gear == Gear.park
      if time.monotonic() - saved > SAVE_EVERY or (now_parked and not parked):
        save()
        saved = time.monotonic()
      parked = now_parked
  finally:
    save()


if __name__ == "__main__":
  main()
