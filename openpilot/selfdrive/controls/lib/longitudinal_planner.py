#!/usr/bin/env python3
import math
import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.speed_limit import AheadSlowdown, SpeedLimitEstimator
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import (
  LongitudinalMpc,
  LongitudinalPlanSource,
  NAP_T_FOLLOW,
  get_T_FOLLOW,
)
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog

A_CRUISE_MAX_VALS = [1.6, 1.2, 0.8, 0.6]
A_CRUISE_MAX_BP = [0., 10.0, 25., 40.]
J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
A_CRUISE_MIN = -0.5
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]
ALLOW_THROTTLE_THRESHOLD = 0.4
MIN_ALLOW_THROTTLE_SPEED = 2.5
# A new follow distance applies only once the menu selection has held this long, so cycling through
# the settings while driving doesn't jerk the car between gaps. The param is read once a second,
# so a change lands 4-5 s after the last tap.
NAP_FOLLOW_SETTLE_FRAMES = int(4.0 / DT_MDL)
# Pre-AP Experimental: on open road the model often holds ~8 mph under the set speed with a flat
# plan (85% of the slow time on 2026-11-28). When nothing is ahead and the model's 10 s plan doesn't
# slow, cruise to the set speed; the model takes over again the moment its plan dips.
EXP_HOLD_PLAN_DROP = 1.0  # m/s the model's plan may fall below v_ego and still count as not slowing
EXP_HOLD_MODEL_ACCEL = -0.5  # m/s^2; the model braking now always keeps it in charge
EXP_HOLD_MIN_SPEED = 9.0  # m/s (20 mph)
EXP_HOLD_FRAMES = int(1.0 / DT_MDL)  # open road must hold this long before cruise takes over
# Holding is only closing the few mph the model leaves: gently. Uncapped, it pushed 1.0-1.9 m/s^2 up 10-16% grades
# while the model eased for the crest (2026-11-29, pedal DI 35).
EXP_HOLD_ACCEL_MAX = 0.5  # m/s^2
# Same hold behind a steady lead: the model sat at 0 m/s^2 with a 1.8-2.3 s gap against a 1.05 s setting, and as the
# lowest target it also kept the follow MPC from building accel (76 of 128 gas presses on routes 72-77 were behind
# leads). With a sure, non-braking lead that isn't already much closer than the follow distance, the MPC owns the gap.
FOLLOW_HOLD_PROB = 0.9
FOLLOW_HOLD_LEAD_ACCEL = -1.0  # m/s^2; a braking lead gives the model its vote back
FOLLOW_HOLD_MIN_GAP = 0.8  # x the follow time gap; closer (a cut-in) and the model votes again
# Behind a lead the model's 10 s plan sits 0.6-1.6 m/s under v_ego (routes 72/77) as it keeps its long gap, which failed
# the open-road 1 m/s check half the time. The MPC already slows with the lead, so allow a bigger dip there.
FOLLOW_HOLD_PLAN_DROP = 2.0  # m/s
# Co-op launch: lifting off the brake at a standstill is the driver's go. The model often keeps shouldStop with ~0 accel
# there (2 of 3 launches on 2026-11-28 sat until a gas tap), so for the launch it gets no vote; the follow MPC still
# handles anything ahead. The model takes back over at 15 mph or after 10 s.
LAUNCH_START_SPEED = 1.0  # m/s
LAUNCH_HANDOFF_SPEED = 6.7  # m/s
# Rolling and the model no longer holding the stop: it gets its vote back (2026-11-29 it eased for a turn at 11 mph
# while the launch kept 1.4 m/s^2 until the driver cancelled at 15 mph).
LAUNCH_MOVING_SPEED = 2.0  # m/s
LAUNCH_MAX_FRAMES = int(10.0 / DT_MDL)


# Lookup table for turns
_A_TOTAL_MAX_V = [1.7, 3.2]
_A_TOTAL_MAX_BP = [20., 40.]

def get_max_accel(v_ego):
  return np.interp(v_ego, A_CRUISE_MAX_BP, A_CRUISE_MAX_VALS)

def get_coast_accel(pitch):
  return np.sin(pitch) * -5.65 - 0.3  # fitted from data using xx/projects/allow_throttle/compute_coast_accel.py

def get_cruise_accel(e2e, v_cruise, v_ego, a_cruise_prev, angle_steers, CP, dt, accel_coast, allow_throttle, min_accel=A_CRUISE_MIN):
  max_accel = ACCEL_MAX if e2e else get_max_accel(v_ego)

  if not e2e:
    a_total_max = np.interp(v_ego, _A_TOTAL_MAX_BP, _A_TOTAL_MAX_V)
    a_y = v_ego ** 2 * angle_steers * CV.DEG_TO_RAD / (CP.steerRatio * CP.wheelbase)
    a_x_allowed = math.sqrt(max(a_total_max ** 2 - a_y ** 2, 0.))
    max_accel = min(max_accel, a_x_allowed)
    if not allow_throttle:
      clipped_accel_coast = max(accel_coast, ACCEL_MIN)
      coast_limit = np.interp(v_ego, [MIN_ALLOW_THROTTLE_SPEED, MIN_ALLOW_THROTTLE_SPEED*2], [max_accel, clipped_accel_coast])
      max_accel = min(max_accel, coast_limit)

  target_accel = np.clip(v_cruise - v_ego, min_accel, max_accel)
  j_cruise = np.interp(v_ego, A_CRUISE_MAX_BP, J_CRUISE_VALS)
  target_accel = float(np.clip(target_accel, a_cruise_prev - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


class LongitudinalPlanner:
  def __init__(self, CP, init_v=0.0, init_a=0.0, dt=DT_MDL, params=None):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    self.fcw = False
    self.dt = dt
    self.allow_throttle = True
    self.accel_boost = AccelBoost()
    self.speed_limit = SpeedLimitEstimator()
    self.ahead = AheadSlowdown()

    self._is_preap = (CP.brand == "tesla" and CP.carFingerprint == "TESLA_MODEL_S_PREAP"
                      and CP.openpilotLongitudinalControl and not CP.pcmCruise)
    self._params = Params() if params is None else params
    self.nap_follow_dist = self._params.get("NAPFollowDistance", return_default=True) if self._is_preap else None
    self.exp_open_road_frames = 0
    self.launch_frames = 0
    self._coop_paused_prev = False
    self._used_e2e = False
    self._nap_follow_setting, self._nap_follow_setting_frame = self.nap_follow_dist, 0
    self.active_nap_follow_dist = None
    self.t_follow = get_T_FOLLOW()
    self._frame = 0

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def update(self, sm):
    self._frame += 1
    if self._is_preap and self._frame % 20 == 0:
      setting = self._params.get("NAPFollowDistance", return_default=True)
      if setting != self._nap_follow_setting:
        self._nap_follow_setting, self._nap_follow_setting_frame = setting, self._frame
      if self._frame - self._nap_follow_setting_frame >= NAP_FOLLOW_SETTLE_FRAMES:
        self.nap_follow_dist = setting

    if len(sm['carControl'].orientationNED) == 3:
      accel_coast = get_coast_accel(sm['carControl'].orientationNED[1])
    else:
      accel_coast = ACCEL_MAX

    v_ego = sm['carState'].vEgo
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = min(v_cruise_kph * CV.KPH_TO_MS, self.ahead.cap(v_ego))
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    reset_state = reset_state or not v_cruise_initialized

    throttle_probs = sm['modelV2'].meta.disengagePredictions.gasPressProbs
    throttle_prob = throttle_probs[1] if len(throttle_probs) > 1 else 1.0
    # VDAS takes acceleration targets literally, so the model's negative coast
    # ceiling commands regen even when the planner is trying to hold cruise speed.
    self.allow_throttle = self._is_preap or throttle_prob > ALLOW_THROTTLE_THRESHOLD or v_ego <= MIN_ALLOW_THROTTLE_SPEED

    steer_angle_without_offset = sm['carState'].steeringAngleDeg - sm['vehicleParameters'].angleOffsetDeg

    if reset_state:
      self.v_desired_filter.x = v_ego
      self.output_a_target = np.clip(sm['carState'].aEgo, ACCEL_MIN, ACCEL_MAX)
      self.a_cruise = self.output_a_target
      self.accel_boost.reset()

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    self.mpc.set_weights(prev_accel_constraint, personality=sm['selfdriveState'].personality)
    self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
    self.active_nap_follow_dist = self.nap_follow_dist if self._is_preap and self.nap_follow_dist in NAP_T_FOLLOW else None
    self.t_follow = get_T_FOLLOW(sm['selfdriveState'].personality, self.active_nap_follow_dist)
    self.mpc.update(sm['radarState'], personality=sm['selfdriveState'].personality, t_follow=self.t_follow)

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Save starting point for next iteration
    a_prev = self.output_a_target

    action_t =  self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    output_should_stop_mpc = should_stop(v_ego, output_a_target_mpc)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    experimental = sm['selfdriveState'].experimentalMode
    cs = sm['carState']
    coop_paused = self._is_preap and cs.coopBrakePaused
    if self._coop_paused_prev and not coop_paused and cs.enableLongControl and v_ego < LAUNCH_START_SPEED:
      self.launch_frames = LAUNCH_MAX_FRAMES
    elif (coop_paused or not cs.enableLongControl or v_ego > LAUNCH_HANDOFF_SPEED or
          (v_ego > LAUNCH_MOVING_SPEED and not output_should_stop_e2e)):
      self.launch_frames = 0
    else:
      self.launch_frames = max(0, self.launch_frames - 1)
    self._coop_paused_prev = coop_paused
    model_v = sm['modelV2'].velocity.x
    lead = sm['radarState'].leadOne
    steady_lead = (lead.present and lead.modelProb >= FOLLOW_HOLD_PROB and lead.aLeadK > FOLLOW_HOLD_LEAD_ACCEL
                   and lead.dRel > FOLLOW_HOLD_MIN_GAP * self.t_follow * v_ego)
    open_road = (experimental and self._is_preap and v_ego > EXP_HOLD_MIN_SPEED
                 and (not lead.present or steady_lead) and not output_should_stop_e2e
                 and output_a_target_e2e > EXP_HOLD_MODEL_ACCEL
                 and len(model_v) > 0 and min(model_v) >= v_ego - (FOLLOW_HOLD_PLAN_DROP if lead.present else EXP_HOLD_PLAN_DROP))
    self.exp_open_road_frames = self.exp_open_road_frames + 1 if open_road else 0
    use_e2e = experimental and self.exp_open_road_frames < EXP_HOLD_FRAMES and self.launch_frames == 0
    if self._used_e2e and not use_e2e:  # also when experimental itself turns off (above 38 mph)
      # cruise winds up to ACCEL_MAX behind the model; take over from where the plan is, not from there
      self.a_cruise = min(self.a_cruise, a_prev)
    self._used_e2e = use_e2e

    self.a_cruise = get_cruise_accel(use_e2e, v_cruise, v_ego,
                                     self.a_cruise, steer_angle_without_offset, self.CP, self.dt,
                                     accel_coast, self.allow_throttle,
                                     self.ahead.accel_min(v_ego) if self.ahead.limit and not sm['controlsState'].forceDecel else A_CRUISE_MIN)
    if experimental and not use_e2e and self.launch_frames == 0:
      self.a_cruise = min(self.a_cruise, EXP_HOLD_ACCEL_MAX)
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, 0.0)  # no CurveSpeed here: the model slows for curves

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop)]
    if use_e2e:
      candidates.append((output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e))

    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    self.output_should_stop = any(should_stop for _, _, should_stop in candidates)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks()

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime / 1e9) - sm.logMonoTime['modelV2']
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.accelBoost = float(self.accel_boost.total_boost)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True
    longitudinalPlan.allowThrottle = bool(self.allow_throttle)
    longitudinalPlan.napFollowDistance = self.active_nap_follow_dist or 0
    longitudinalPlan.tFollow = self.t_follow
    longitudinalPlan.speedLimit = float(self.speed_limit.limit)
    longitudinalPlan.speedLimitSource = self.speed_limit.source
    longitudinalPlan.speedLimitCamera = float(self.speed_limit.camera)
    longitudinalPlan.speedLimitCameraId = self.speed_limit.camera_id
    longitudinalPlan.speedLimitAhead = float(self.ahead.limit)

    pm.send('longitudinalPlan', plan_send)
