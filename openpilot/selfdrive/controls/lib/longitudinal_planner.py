#!/usr/bin/env python3
import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.speed_limit import AheadSlowdown, Source, SpeedLimitEstimator
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource, NAP_T_FOLLOW, get_T_FOLLOW
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
A_FORCE_DECEL_MIN = -1.2  # unresponsive driver, soft disable
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]
# A new follow distance applies only once the menu selection has held this long, so cycling through
# the settings while driving doesn't jerk the car between gaps. The param is read once a second,
# so a change lands 4-5 s after the last tap.
NAP_FOLLOW_SETTLE_FRAMES = int(4.0 / DT_MDL)
# Follow hold (pre-AP): behind a steady lead the model sat at 0 m/s^2 with a 1.8-2.3 s gap against a 1.05 s setting, and as
# the lowest target it kept the follow MPC from building accel (76 of 128 gas presses on routes 72-77 were behind leads).
# With a sure, non-braking lead that isn't already much closer than the follow distance, the MPC owns the gap.
FOLLOW_HOLD_PROB = 0.9
FOLLOW_HOLD_LEAD_ACCEL = -1.0  # m/s^2; a braking lead gives the model its vote back
FOLLOW_HOLD_MIN_GAP = 0.8  # x the follow time gap; closer (a cut-in) and the model votes again
FOLLOW_HOLD_MODEL_ACCEL = -0.5  # m/s^2; the model braking now keeps its vote
# Behind a lead the model's 10 s plan sits 0.6-1.6 m/s under v_ego as it keeps its long gap (routes 72/77); a bigger dip
# is the road (a stop, a turn), not the lead.
FOLLOW_HOLD_PLAN_DROP = 2.0  # m/s
FOLLOW_HOLD_FRAMES = int(1.0 / DT_MDL)  # the lead must hold steady this long
# Holding only closes the gap the model leaves: gently. Uncapped, cruise pushed 1.0-1.9 m/s^2 up 10-16% grades while the
# model eased for the crest (2026-11-29, pedal DI 35); on replay cf--6 it asked 1.44 at 25 mph behind a lead pulling away.
FOLLOW_HOLD_ACCEL_MAX = 0.5  # m/s^2, on the cruise candidate only; the follow MPC is not capped
# Speed floor (pre-AP): on a clear road the model often sits 4-6 mph under the set speed, 45 in a 50 (2026-12-31). It may ease
# off down to the speed limit (or the set speed, if lower), but goes under it only for a reason we can see: a car, a stop,
# real braking, a curve, a blinker, or a plan that slows down for something. Without one, its accel is raised to hold the
# floor. On the logged Dec drives this covers about 10 of 13.5 min under the limit without a reason.
SPEED_FLOOR_SOURCES = (Source.camera, Source.osm)  # not the assumed 30
SPEED_FLOOR_MARGIN = 0.2  # m/s over the limit, so settling on it doesn't dip under
SPEED_FLOOR_MIN_SPEED = 8.0  # m/s; slower, the model is working through something
SPEED_FLOOR_LEAD_PROB = 0.3  # any of the model's leads: now, in 2 s, in 4 s
SPEED_FLOOR_MODEL_ACCEL = -0.5  # m/s^2; the model braking harder keeps its vote
SPEED_FLOOR_PLAN_DROP = 2.0  # m/s under v_ego within the model's 10 s plan
# m/s^2 within s, for the plan's curve taken at the floor speed: slowed for a bend, the plan itself looks calm (127 t=974)
SPEED_FLOOR_LAT_ACCEL, SPEED_FLOOR_CURVE_TIME = 1.5, 8.0
# The road must look clear this long; one frame with a reason ends it. At 1 s it sped up between two sightings of a stop (104 t=804)
SPEED_FLOOR_FRAMES = int(3.0 / DT_MDL)
# A reason seen this briefly (a far lead or a gentle bend flickering, 48 in a 50 on 128 11:58) takes back this much of the wait, not all
SPEED_FLOOR_BLIP_FRAMES = int(0.5 / DT_MDL)
SPEED_FLOOR_BLIP_WAIT = int(1.0 / DT_MDL)
SPEED_FLOOR_ACCEL_MAX = 0.5  # m/s^2, back up to the floor
# Co-op launch (pre-AP): regen can't hold a stop, so lifting off the brake at a standstill is the driver's go. The model
# often keeps shouldStop with ~0 accel there (2 of 3 launches on 2026-11-28 sat until a gas tap), so for the launch it
# gets no vote; the follow MPC still handles anything ahead. The model takes back over at 15 mph or after 10 s.
LAUNCH_START_SPEED = 1.0  # m/s
LAUNCH_HANDOFF_SPEED = 6.7  # m/s
# Rolling and the model no longer holding the stop: it gets its vote back (2026-11-29 it eased for a turn at 11 mph
# while the launch kept 1.4 m/s^2 until the driver cancelled at 15 mph).
LAUNCH_MOVING_SPEED = 2.0  # m/s
LAUNCH_MAX_FRAMES = int(10.0 / DT_MDL)


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, a_min=A_CRUISE_MIN):
  target_accel = np.clip(v_cruise - v_ego, a_min, ACCEL_MAX)
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  target_accel = float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


class LongitudinalPlanner:
  def __init__(self, CP, init_v=0.0, init_a=0.0, dt=DT_MDL, params=None):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    self.fcw = False
    self.dt = dt
    self.accel_boost = AccelBoost()
    self.curve_speed = CurveSpeed(dt)
    self.speed_limit = SpeedLimitEstimator()
    self.ahead = AheadSlowdown()

    self._is_preap = (CP.brand == "tesla" and CP.carFingerprint == "TESLA_MODEL_S_PREAP"
                      and CP.openpilotLongitudinalControl and not CP.pcmCruise)
    self._params = Params() if params is None else params
    self.nap_follow_dist = self._params.get("NAPFollowDistance", return_default=True) if self._is_preap else None
    self._nap_follow_setting, self._nap_follow_setting_frame = self.nap_follow_dist, 0
    self.active_nap_follow_dist = None
    self.t_follow = get_T_FOLLOW()
    self._frame = 0
    self.launch_frames = 0
    self.follow_hold_frames = 0
    self.speed_floor_frames = 0
    self._speed_floor_reason_frames = 0
    self._coop_paused_prev = False
    self._used_e2e = True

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

    v_ego = sm['carState'].vEgo
    personality = sm['selfdriveState'].personality
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = min(v_cruise_kph * CV.KPH_TO_MS, self.ahead.cap(v_ego))
    # yellow "limit ahead" sign: ease down at the sign's rate instead of the cruise floor
    a_cruise_min = self.ahead.accel_min(v_ego) if self.ahead.limit else A_CRUISE_MIN
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0
      a_cruise_min = A_FORCE_DECEL_MIN

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    reset_state = reset_state or not v_cruise_initialized

    if reset_state:
      self.v_desired_filter.x = v_ego
      self.output_a_target = np.clip(sm['carState'].aEgo, ACCEL_MIN, ACCEL_MAX)
      self.a_cruise = self.output_a_target
      self.accel_boost.reset()
      self.curve_speed.reset()

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    self.mpc.set_weights(prev_accel_constraint, personality=personality)
    self.active_nap_follow_dist = self.nap_follow_dist if self._is_preap and self.nap_follow_dist in NAP_T_FOLLOW else None
    self.t_follow = get_T_FOLLOW(personality, self.active_nap_follow_dist)
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
      self.mpc.update(sm['modelV2'], sm['radarState'], personality=personality, t_follow=self.t_follow)
    else:
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
      self.mpc.update(None, sm['radarState'], personality=personality, t_follow=self.t_follow)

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
    curve_offset = self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration + curve_offset
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    use_e2e = self._update_e2e_gates(sm, v_ego, output_a_target_e2e, output_should_stop_e2e, curve_offset)
    if self._used_e2e and not use_e2e:
      # cruise winds up to ACCEL_MAX behind the model; take over from where the plan is, not from there
      self.a_cruise = min(self.a_cruise, a_prev)
    self._used_e2e = use_e2e

    self.a_cruise = get_cruise_accel(v_cruise, self.v_desired_filter.x, self.a_cruise, self.output_a_target, self.dt, a_cruise_min)
    if self.follow_hold_frames >= FOLLOW_HOLD_FRAMES:
      self.a_cruise = min(self.a_cruise, FOLLOW_HOLD_ACCEL_MAX)
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    floor_accel = self._speed_floor_accel(sm, v_ego, v_cruise, output_a_target_e2e, output_should_stop_e2e)
    output_a_target_e2e = max(self.accel_boost.update(sm, output_a_target_e2e, curve_offset), floor_accel)

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop)]
    if use_e2e:
      candidates.append((output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e))

    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    self.output_should_stop = any(should_stop for _, _, should_stop in candidates)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0

  def _update_e2e_gates(self, sm, v_ego, a_e2e, should_stop_e2e, curve_offset):
    """Pre-AP: whether the model (e2e) votes this frame; it sits out a co-op launch and a follow hold."""
    if not self._is_preap:
      return True
    cs = sm['carState']
    coop_paused = cs.coopBrakePaused
    if self._coop_paused_prev and not coop_paused and cs.enableLongControl and v_ego < LAUNCH_START_SPEED:
      self.launch_frames = LAUNCH_MAX_FRAMES
    elif (coop_paused or not cs.enableLongControl or v_ego > LAUNCH_HANDOFF_SPEED or
          (v_ego > LAUNCH_MOVING_SPEED and not should_stop_e2e)):
      self.launch_frames = 0
    else:
      self.launch_frames = max(0, self.launch_frames - 1)
    self._coop_paused_prev = coop_paused

    lead = sm['radarState'].leadOne
    model_v = sm['modelV2'].velocity.x
    steady_lead = (lead.present and lead.modelProb >= FOLLOW_HOLD_PROB and lead.aLeadK > FOLLOW_HOLD_LEAD_ACCEL
                   and lead.dRel > FOLLOW_HOLD_MIN_GAP * self.t_follow * v_ego)
    # a curve ahead (CurveSpeed) is the road, not the lead: the model keeps its vote, as AccelBoost backs off there
    model_cruising = (not should_stop_e2e and a_e2e > FOLLOW_HOLD_MODEL_ACCEL and curve_offset == 0.0
                      and len(model_v) > 0 and min(model_v) >= v_ego - FOLLOW_HOLD_PLAN_DROP)
    self.follow_hold_frames = self.follow_hold_frames + 1 if steady_lead and model_cruising else 0
    return self.launch_frames == 0 and self.follow_hold_frames < FOLLOW_HOLD_FRAMES

  def _speed_floor_accel(self, sm, v_ego, v_cruise, a_e2e, should_stop_e2e):
    """Pre-AP: the least accel the model may ask for (m/s^2), -inf while it has a reason to go under the speed limit."""
    cs, model = sm['carState'], sm['modelV2']
    lead = (sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present
            or any(lead.prob > SPEED_FLOOR_LEAD_PROB for lead in model.leadsV3))
    floor = min(v_cruise, self.speed_limit.limit + SPEED_FLOOR_MARGIN)
    curve = any(abs(yaw_rate) / max(v, 1.0) * max(v, floor) ** 2 > SPEED_FLOOR_LAT_ACCEL for t, v, yaw_rate in
                zip(model.position.t, model.velocity.x, model.orientationRate.z, strict=False) if t < SPEED_FLOOR_CURVE_TIME)
    clear = (self._is_preap and self.speed_limit.limit > 0 and self.speed_limit.source in SPEED_FLOOR_SOURCES
             and not self.ahead.limit and v_ego > SPEED_FLOOR_MIN_SPEED and not (cs.leftBlinker or cs.rightBlinker)
             and not lead and not curve and not should_stop_e2e and a_e2e > SPEED_FLOOR_MODEL_ACCEL
             and len(model.velocity.x) > 0 and min(model.velocity.x) >= v_ego - SPEED_FLOOR_PLAN_DROP)
    if clear:
      self.speed_floor_frames = min(self.speed_floor_frames + 1, SPEED_FLOOR_FRAMES)
      self._speed_floor_reason_frames = 0
    else:
      self._speed_floor_reason_frames += 1
      blip = self._speed_floor_reason_frames <= SPEED_FLOOR_BLIP_FRAMES and not should_stop_e2e and a_e2e > SPEED_FLOOR_MODEL_ACCEL
      self.speed_floor_frames = min(self.speed_floor_frames, SPEED_FLOOR_FRAMES - SPEED_FLOOR_BLIP_WAIT) if blip else 0
    if self.speed_floor_frames < SPEED_FLOOR_FRAMES:
      return -np.inf
    jerk = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
    return min(floor - self.v_desired_filter.x, SPEED_FLOOR_ACCEL_MAX, self.output_a_target + jerk * self.dt)

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks()

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True
    longitudinalPlan.napAccelBoost = float(self.accel_boost.total_boost)
    longitudinalPlan.napFollowDistance = self.active_nap_follow_dist or 0
    longitudinalPlan.tFollow = self.t_follow
    longitudinalPlan.speedLimit = float(self.speed_limit.limit)
    longitudinalPlan.speedLimitSource = self.speed_limit.source
    longitudinalPlan.speedLimitCamera = float(self.speed_limit.camera)
    longitudinalPlan.speedLimitCameraId = self.speed_limit.camera_id
    longitudinalPlan.speedLimitAhead = float(self.ahead.limit)

    pm.send('longitudinalPlan', plan_send)
