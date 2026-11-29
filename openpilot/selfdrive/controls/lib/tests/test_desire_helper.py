from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_helper import (
  DesireHelper,
  LANE_CHANGE_ARM_TIME,
  MAX_QUEUED_LANE_CHANGES,
  LaneChangeDirection,
  LaneChangeState,
  TURN_DESIRE_REPULSE_FRAMES,
)
from openpilot.cereal import log


class FakeCarState:
  def __init__(self, v_ego=30.0, left=False, right=False,
               steering_pressed=False, steering_torque=0.0,
               left_blindspot=False, right_blindspot=False, lever=0):
    self.vEgo = v_ego
    self.leftBlinker = left
    self.rightBlinker = right
    self.steeringPressed = steering_pressed
    self.steeringTorque = steering_torque
    self.leftBlindspot = left_blindspot
    self.rightBlindspot = right_blindspot
    self.turnSignalStalkState = lever


def _tick(dh, cs, n=1, lane_change_prob=0.0):
  for _ in range(n):
    dh.update(cs, lateral_active=True, lane_change_prob=lane_change_prob)


def _arm_left(dh):
  dh.update(FakeCarState(), True, 0.0)
  dh.update(FakeCarState(left=True, lever=1), True, 0.0)
  dh.update(FakeCarState(left=True), True, 0.0)


def _lever_tap(dh, lever, lamp_left=True, hold_ticks=3):
  for _ in range(hold_ticks):
    dh.update(FakeCarState(left=lamp_left, lever=lever), True, 0.0)
  dh.update(FakeCarState(left=lamp_left), True, 0.0)


def _nudge_left():
  return FakeCarState(left=True, steering_pressed=True, steering_torque=1.0)


def _advance_to_finishing(dh):
  _tick(dh, _nudge_left(), n=int(0.6 / DT_MDL), lane_change_prob=0.0)
  assert dh.lane_change_state == LaneChangeState.laneChangeFinishing


def _complete_maneuver(dh, cs_after):
  _advance_to_finishing(dh)
  for _ in range(int(1.5 / DT_MDL)):
    dh.update(cs_after, True, 0.0)
    if dh.lane_change_state != LaneChangeState.laneChangeFinishing:
      break


def test_tap_arms_pre_lane_change():
  dh = DesireHelper()
  _arm_left(dh)

  assert dh.lane_change_state == LaneChangeState.preLaneChange
  assert dh.lane_change_direction == LaneChangeDirection.left
  assert dh.queued_changes == 1


def test_latch_survives_blinker_lamp_off():
  dh = DesireHelper()
  _arm_left(dh)
  dh.update(FakeCarState(), True, 0.0)

  assert dh.lane_change_state == LaneChangeState.preLaneChange


def test_below_speed_does_not_arm():
  dh = DesireHelper()
  slow = 10 * CV.MPH_TO_MS
  dh.update(FakeCarState(v_ego=slow), True, 0.0)
  dh.update(FakeCarState(v_ego=slow, left=True, lever=1), True, 0.0)

  assert dh.lane_change_state == LaneChangeState.off


def test_arming_times_out_without_nudge():
  dh = DesireHelper()
  _arm_left(dh)
  _tick(dh, FakeCarState(left=True), n=int(LANE_CHANGE_ARM_TIME / DT_MDL) + 5)

  assert dh.lane_change_state == LaneChangeState.off
  assert dh.lane_change_direction == LaneChangeDirection.none
  assert dh.queued_changes == 0


def test_wheel_nudge_starts_lane_change():
  dh = DesireHelper()
  _arm_left(dh)
  dh.update(_nudge_left(), True, 0.0)

  assert dh.lane_change_state == LaneChangeState.laneChangeStarting


def test_opposite_lever_tap_cancels_while_arming():
  dh = DesireHelper()
  _arm_left(dh)
  dh.update(FakeCarState(left=True, lever=2), True, 0.0)

  assert dh.lane_change_state == LaneChangeState.off
  assert dh.lane_change_direction == LaneChangeDirection.none
  assert dh.queued_changes == 0


def test_opposite_lever_tap_cancels_while_starting():
  dh = DesireHelper()
  _arm_left(dh)
  dh.update(_nudge_left(), True, 0.0)
  dh.update(FakeCarState(left=True, lever=2), True, 0.0)

  assert dh.lane_change_state == LaneChangeState.off
  assert dh.lane_change_direction == LaneChangeDirection.none


def test_opposite_lever_tap_cancels_while_finishing():
  dh = DesireHelper()
  _arm_left(dh)
  _advance_to_finishing(dh)
  dh.update(FakeCarState(left=True, lever=2), True, 0.0)

  assert dh.lane_change_state == LaneChangeState.off
  assert dh.lane_change_direction == LaneChangeDirection.none


def test_opposite_tap_does_not_rearm_new_direction():
  dh = DesireHelper()
  _arm_left(dh)
  dh.update(FakeCarState(left=True, right=False, lever=2), True, 0.0)

  assert dh.lane_change_state == LaneChangeState.off


def test_held_lever_counts_once():
  dh = DesireHelper()
  _arm_left(dh)
  _tick(dh, FakeCarState(left=True, lever=1), n=40)

  assert dh.queued_changes == 2


def test_same_direction_tap_during_maneuver_queues_change():
  dh = DesireHelper()
  _arm_left(dh)
  dh.update(_nudge_left(), True, 0.0)
  _lever_tap(dh, 1)

  assert dh.queued_changes == 2


def test_held_lamp_without_lever_does_not_queue():
  dh = DesireHelper()
  _arm_left(dh)
  dh.update(_nudge_left(), True, 0.0)
  _tick(dh, FakeCarState(left=True), n=20)

  assert dh.queued_changes == 1


def test_lamp_edges_without_lever_do_not_queue():
  dh = DesireHelper()
  _arm_left(dh)
  for _ in range(3):
    dh.update(FakeCarState(), True, 0.0)
    dh.update(FakeCarState(left=True), True, 0.0)

  assert dh.queued_changes == 1


def test_queue_capped_at_three():
  dh = DesireHelper()
  _arm_left(dh)
  for _ in range(5):
    _lever_tap(dh, 1)

  assert dh.queued_changes == MAX_QUEUED_LANE_CHANGES == 3


def test_queued_change_rearms_after_first_completes():
  dh = DesireHelper()
  _arm_left(dh)
  _lever_tap(dh, 1)
  dh.update(_nudge_left(), True, 0.0)
  _complete_maneuver(dh, FakeCarState(left=True))

  assert dh.lane_change_state == LaneChangeState.preLaneChange
  assert dh.lane_change_direction == LaneChangeDirection.left
  assert dh.queued_changes == 1


def test_single_change_resets_after_completion():
  dh = DesireHelper()
  _arm_left(dh)
  dh.update(_nudge_left(), True, 0.0)
  _complete_maneuver(dh, FakeCarState())

  assert dh.lane_change_state == LaneChangeState.off
  assert dh.lane_change_direction == LaneChangeDirection.none
  assert dh.queued_changes == 0


def test_queued_change_timeout_resets_everything():
  dh = DesireHelper()
  _arm_left(dh)
  _lever_tap(dh, 1)
  dh.update(_nudge_left(), True, 0.0)
  _complete_maneuver(dh, FakeCarState(left=True))
  _tick(dh, FakeCarState(left=True), n=int(LANE_CHANGE_ARM_TIME / DT_MDL) + 5)

  assert dh.lane_change_state == LaneChangeState.off
  assert dh.lane_change_direction == LaneChangeDirection.none
  assert dh.queued_changes == 0


def test_stalk_back_to_center_cancels_when_openpilot_does_not_hold_the_blinker():
  dh = DesireHelper(hold_blinker=False)
  _arm_left(dh)
  assert dh.lane_change_state == LaneChangeState.preLaneChange
  dh.update(FakeCarState(left=False), True, 0.0)  # lamp off: the stalk went back to center
  assert dh.lane_change_state == LaneChangeState.off


def test_held_stalk_still_changes_lanes_without_the_blinker_hold():
  dh = DesireHelper(hold_blinker=False)
  _arm_left(dh)
  _tick(dh, _nudge_left(), n=3)
  assert dh.lane_change_state == LaneChangeState.laneChangeStarting


MPH = CV.MPH_TO_MS


def test_turn_desire_below_19_mph_with_a_blinker_repulses():
  dh = DesireHelper(turn_desire=True)
  desires = []
  for _ in range(TURN_DESIRE_REPULSE_FRAMES + 2):
    dh.update(FakeCarState(v_ego=10 * MPH, left=True), True, 0.0)
    desires.append(dh.desire)
  assert dh.turn_direction == LaneChangeDirection.left and dh.lane_change_state == LaneChangeState.off
  assert desires[0] == log.Desire.turnLeft
  assert desires.count(log.Desire.none) == 1  # one gap so modeld's rising-edge pulse fires again
  dh.update(FakeCarState(v_ego=10 * MPH, right=True), True, 0.0)
  assert dh.desire == log.Desire.turnRight


def test_turn_desire_holds_to_21_mph_and_starts_only_below_19():
  dh = DesireHelper(turn_desire=True)
  _tick(dh, FakeCarState(v_ego=19.5 * MPH, left=True), n=5)
  assert dh.turn_direction == LaneChangeDirection.none  # 19-20 mph: neither a lane change nor a turn
  _tick(dh, FakeCarState(v_ego=18 * MPH, left=True))
  _tick(dh, FakeCarState(v_ego=20.5 * MPH, left=True), n=5)
  assert dh.desire == log.Desire.turnLeft
  _tick(dh, FakeCarState(v_ego=21.5 * MPH, left=True))
  assert dh.turn_direction == LaneChangeDirection.none and dh.desire == log.Desire.none


def test_blinker_on_at_50_mph_becomes_a_turn_when_slowing():
  dh = DesireHelper(turn_desire=True)
  dh.update(FakeCarState(v_ego=50 * MPH), True, 0.0)
  _tick(dh, FakeCarState(v_ego=50 * MPH, left=True, lever=1), n=3)
  assert dh.lane_change_state == LaneChangeState.preLaneChange and dh.turn_direction == LaneChangeDirection.none
  for v in range(50, 14, -1):
    _tick(dh, FakeCarState(v_ego=v * MPH, left=True))
  assert dh.lane_change_state == LaneChangeState.off and dh.desire == log.Desire.turnLeft


def test_a_running_lane_change_finishes_before_any_turn():
  dh = DesireHelper(turn_desire=True)
  _arm_left(dh)
  _tick(dh, _nudge_left())
  assert dh.lane_change_state == LaneChangeState.laneChangeStarting
  _tick(dh, FakeCarState(v_ego=15 * MPH, left=True, steering_pressed=True, steering_torque=1.0), lane_change_prob=0.5)
  assert dh.desire == log.Desire.laneChangeLeft and dh.turn_direction == LaneChangeDirection.none


def test_no_turn_desire_without_co_op_steering_or_lateral():
  off = DesireHelper(turn_desire=False)
  _tick(off, FakeCarState(v_ego=10 * MPH, left=True), n=5)
  assert off.desire == log.Desire.none and off.turn_direction == LaneChangeDirection.none
  dh = DesireHelper(turn_desire=True)
  dh.update(FakeCarState(v_ego=10 * MPH, left=True), lateral_active=False, lane_change_prob=0.0)
  assert dh.desire == log.Desire.none
