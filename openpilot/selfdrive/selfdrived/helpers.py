import math
from enum import StrEnum, auto

from openpilot.cereal import messaging
from opendbc.car.structs import car
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.locationd.helpers import Pose
from opendbc.car import ACCELERATION_DUE_TO_GRAVITY
from opendbc.car.lateral import ISO_LATERAL_ACCEL
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from opendbc.car.common.conversions import Conversions as CV

MIN_EXCESSIVE_ACTUATION_COUNT = int(0.25 / DT_CTRL)
MIN_LATERAL_ENGAGE_BUFFER = int(1 / DT_CTRL)


class DynamicExperimental:
  """The "dynamic experimental" toggle (ExperimentalMode, on by default) means "experimental at city speeds": the model drives gas and brakes below 35 mph
  (lights, stop signs, turns) and plain cruise with lead following above 38 mph, where the model's random slowdowns
  only cost attention (Bastian, 2026-12-11). The 3 mph gap keeps it from flapping at a steady 35-38.
  With the blinker on it's 40 and 45: the off-ramps. 40/45 all the time eased too often on 40 mph roads (12-drive replay, 2026-12-12).
  A blinker that cancels partway down the ramp keeps 40/45 until the model stops slowing, so cruise doesn't speed up mid-ramp.
  Below 50 mph the model also takes over when it plans to be 13 mph slower in 10 s, or brakes firmly: a red light at 42 it saw 9 s before
  the driver braked (Bastian, 2026-12-13). Over 20 drives, 5.8 h: 16 real slowdowns, 1 that wasn't (1.4 s)."""
  ON_BELOW = 35 * CV.MPH_TO_MS
  OFF_ABOVE = 38 * CV.MPH_TO_MS
  SIGNAL_ON_BELOW = 40 * CV.MPH_TO_MS
  SIGNAL_OFF_ABOVE = 45 * CV.MPH_TO_MS
  SLOWING = -0.3  # m/s^2, the model's own request
  FIRM = -0.5
  PLAN_DROP, PLAN_DROP_END = 13 * CV.MPH_TO_MS, 6 * CV.MPH_TO_MS
  STOP_FRAMES, STOP_BELOW = int(0.5 / DT_CTRL), 50 * CV.MPH_TO_MS

  def __init__(self):
    self.active = True
    self.signal = self.stopping = False
    self.stop_frames = 0

  def update(self, v_ego: float, blinker: bool, model_accel: float, model_v: float) -> bool:
    """model_v: the speed the model plans for 10 s from now."""
    self.signal = blinker or (self.signal and model_accel < self.SLOWING)
    drop = v_ego - model_v
    self.stop_frames = self.stop_frames + 1 if drop > self.PLAN_DROP or model_accel < self.FIRM else 0
    self.stopping = ((self.stopping and (drop > self.PLAN_DROP_END or model_accel < self.SLOWING)) or
                     (self.stop_frames >= self.STOP_FRAMES and v_ego < self.STOP_BELOW))
    if self.stopping or v_ego < (self.SIGNAL_ON_BELOW if self.signal else self.ON_BELOW):
      self.active = True
    elif v_ego > (self.SIGNAL_OFF_ABOVE if self.signal else self.OFF_ABOVE):
      self.active = False
    return self.active


class ExcessiveActuationType(StrEnum):
  LONGITUDINAL = auto()
  LATERAL = auto()


class ExcessiveActuationCheck:
  def __init__(self):
    self._excessive_counter = 0
    self._engaged_counter = 0

  def update(self, sm: messaging.SubMaster, CS: car.CarState, calibrated_pose: Pose) -> ExcessiveActuationType | None:
    # CS.aEgo can be noisy to bumps in the road, transitioning from standstill, losing traction, etc.
    # longitudinal
    accel_calibrated = calibrated_pose.acceleration.x
    excessive_long_actuation = sm['carControl'].longActive and (accel_calibrated > ACCEL_MAX * 2 or accel_calibrated < ACCEL_MIN * 2)

    # lateral
    yaw_rate = calibrated_pose.angular_velocity.yaw
    roll = sm['vehicleParameters'].roll
    roll_compensated_lateral_accel = (CS.vEgo * yaw_rate) - (math.sin(roll) * ACCELERATION_DUE_TO_GRAVITY)

    # Prevent false positives after overriding
    excessive_lat_actuation = False
    self._engaged_counter = self._engaged_counter + 1 if sm['carControl'].latActive and not CS.steeringPressed else 0
    if self._engaged_counter > MIN_LATERAL_ENGAGE_BUFFER:
      if abs(roll_compensated_lateral_accel) > ISO_LATERAL_ACCEL * 2:
        excessive_lat_actuation = True

    # deviceMotion acceleration can be noisy due to bad mounting or aliased deviceMotion measurements
    device_motion_valid = abs(CS.aEgo - accel_calibrated) < 2
    self._excessive_counter = self._excessive_counter + 1 if device_motion_valid and (excessive_long_actuation or excessive_lat_actuation) else 0

    excessive_type = None
    if self._excessive_counter > MIN_EXCESSIVE_ACTUATION_COUNT:
      if excessive_long_actuation:
        excessive_type = ExcessiveActuationType.LONGITUDINAL
      else:
        excessive_type = ExcessiveActuationType.LATERAL

    return excessive_type
