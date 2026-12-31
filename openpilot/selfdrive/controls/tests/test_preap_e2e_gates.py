import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL

from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_planner import (FOLLOW_HOLD_ACCEL_MAX, FOLLOW_HOLD_FRAMES, SPEED_FLOOR_ACCEL_MAX,
                                                                   SPEED_FLOOR_BLIP_FRAMES, SPEED_FLOOR_BLIP_WAIT, SPEED_FLOOR_FRAMES, LongitudinalPlanner)
from openpilot.selfdrive.controls.lib.speed_limit import Source
from openpilot.selfdrive.controls.tests.test_tesla_preap_following import _make_planner_inputs, _make_preap_params
from openpilot.selfdrive.modeld.constants import ModelConstants

V_EGO = 22.0


class _Params:
  def __init__(self, follow=4):
    self.follow = follow

  def get(self, key, return_default=False):
    return self.follow


def _run(planner, sm, frames):
  for _ in range(frames):
    planner.update(sm)
  return planner.mpc.source, planner.output_a_target


# co-op launch

def _stopped_planner(car_params=None):
  planner = LongitudinalPlanner(car_params or _make_preap_params(), init_v=0.0, params=_Params())
  sm = _make_planner_inputs(0.0)
  sm['carState'].vCruise = 25 * 1.609344
  sm['carState'].standstill = True
  sm['modelV2'].action.shouldStop = True  # the model holding at the stop with ~0 accel
  sm['modelV2'].action.desiredAcceleration = 0.0
  return planner, sm


def _lift_off(planner, sm, frames=10):
  sm['carState'].coopBrakePaused = True
  _run(planner, sm, 5)
  sm['carState'].coopBrakePaused, sm['carState'].enableLongControl = False, True
  return [_run(planner, sm, 1)[1] for _ in range(frames)]


def test_lifting_off_a_coop_stop_launches_despite_the_model_holding():
  planner, sm = _stopped_planner()
  targets = _lift_off(planner, sm, 30)
  assert planner.mpc.source != LongitudinalPlanSource.e2e and not planner.output_should_stop and targets[-1] > 0.3
  assert np.diff(targets).max() < 0.1  # ramps up from the stop, no jump to a cruise accel wound up behind the model


def test_without_a_coop_lift_off_the_model_still_holds_the_stop():
  planner, sm = _stopped_planner()
  sm['carState'].enableLongControl = True
  _run(planner, sm, 10)
  assert planner.output_should_stop and planner.mpc.source == LongitudinalPlanSource.e2e


def test_other_cars_never_launch_without_the_model():
  params = _make_preap_params()
  params.carFingerprint = "TESLA_MODEL_S_RAVEN"
  planner, sm = _stopped_planner(params)
  _lift_off(planner, sm)
  assert planner.output_should_stop and planner.launch_frames == 0


def test_the_model_takes_back_over_after_the_launch():
  planner, sm = _stopped_planner()
  _lift_off(planner, sm)
  sm['carState'].vEgo, sm['carState'].standstill = 7.0, False
  sm['modelV2'].velocity.x = np.interp(ModelConstants.T_IDXS, [0, 10], [7.0, 2.0]).tolist()  # slowing again
  sm['modelV2'].action.desiredAcceleration = -0.5
  _run(planner, sm, 1)
  assert planner.launch_frames == 0 and planner.mpc.source == LongitudinalPlanSource.e2e


def test_the_launch_hands_back_once_rolling_and_the_model_lets_go():
  planner, sm = _stopped_planner()
  _lift_off(planner, sm, 5)
  assert planner.launch_frames > 0
  sm['carState'].vEgo, sm['carState'].standstill = 3.0, False
  sm['modelV2'].action.shouldStop = False
  sm['modelV2'].action.desiredAcceleration = -0.3  # easing for a turn at 7 mph
  _run(planner, sm, 1)
  assert planner.launch_frames == 0 and planner.mpc.source == LongitudinalPlanSource.e2e


def test_the_launch_ends_after_10_s():
  planner, sm = _stopped_planner()
  _lift_off(planner, sm, 200)
  assert planner.launch_frames == 1
  _run(planner, sm, 1)
  assert planner.mpc.source == LongitudinalPlanSource.e2e and planner.output_should_stop


# follow hold

def _behind_a_lead(gap_s=2.0, a_lead=0.0, prob=0.95, v_ego=V_EGO):
  planner = LongitudinalPlanner(_make_preap_params(), init_v=v_ego, params=_Params(follow=2))  # the car's 1.05 s on Aggressive
  sm = _make_planner_inputs(v_ego)
  sm['selfdriveState'].personality = log.LongitudinalPersonality.aggressive
  sm['carState'].vCruise = (v_ego + 9.0) * 3.6  # set speed above the lead: following, not cruising
  sm['modelV2'].action.desiredAcceleration = 0.0  # the model content with its long gap
  lead = sm['radarState'].leadOne
  lead.present, lead.modelProb, lead.dRel, lead.vLead, lead.vLeadK, lead.aLeadK = True, prob, gap_s * v_ego, v_ego, v_ego, a_lead
  lead.vRel, lead.aLeadTau = 0.0, 1.5
  return planner, sm


@pytest.mark.parametrize("v_ego", [8.0, V_EGO, 31.0])  # any speed: 1.0's model votes everywhere, not only below 35 mph
def test_behind_a_steady_lead_the_follow_controller_closes_the_gap(v_ego):
  planner, sm = _behind_a_lead(gap_s=2.5, v_ego=v_ego)
  source, _ = _run(planner, sm, FOLLOW_HOLD_FRAMES - 1)
  assert source == LongitudinalPlanSource.e2e  # model flat at 0 until the lead has held steady 1 s
  targets = [_run(planner, sm, 1)[1] for _ in range(200)]
  assert planner.mpc.source == LongitudinalPlanSource.lead0 and targets[-1] > 0.1  # the model asked 0
  assert np.diff(targets).max() < 0.1  # no surge when the model steps aside


def test_holding_cruises_gently_behind_a_lead_pulling_away():
  planner, sm = _behind_a_lead(gap_s=3.0)
  sm['radarState'].leadOne.vLead = sm['radarState'].leadOne.vLeadK = V_EGO + 5  # the follow MPC would ask for a lot
  sm['modelV2'].action.desiredAcceleration = 0.6
  targets = [_run(planner, sm, 1)[1] for _ in range(FOLLOW_HOLD_FRAMES + 60)]
  assert planner.mpc.source == LongitudinalPlanSource.cruise and max(targets[FOLLOW_HOLD_FRAMES:]) <= FOLLOW_HOLD_ACCEL_MAX + 1e-6


@pytest.mark.parametrize("model", [{"desiredAcceleration": -0.6}, {"shouldStop": True}])
def test_behind_a_lead_the_model_braking_or_stopping_keeps_its_vote(model):
  planner, sm = _behind_a_lead()
  _run(planner, sm, FOLLOW_HOLD_FRAMES + 40)
  for k, v in model.items():
    setattr(sm['modelV2'].action, k, v)
  source, _ = _run(planner, sm, 1)
  assert source == LongitudinalPlanSource.e2e


@pytest.mark.parametrize("dip, model_keeps_vote", [(1.5, False), (3.0, True)])
def test_behind_a_lead_a_small_plan_dip_is_the_lead_a_big_one_is_the_road(dip, model_keeps_vote):
  planner, sm = _behind_a_lead()
  sm['modelV2'].velocity.x = np.interp(ModelConstants.T_IDXS, [0, 10], [V_EGO, V_EGO - dip]).tolist()
  source, _ = _run(planner, sm, FOLLOW_HOLD_FRAMES + 40)
  assert (source == LongitudinalPlanSource.e2e) == model_keeps_vote


def test_behind_a_lead_a_curve_ahead_gives_the_model_its_vote_back():
  planner, sm = _behind_a_lead()
  _run(planner, sm, FOLLOW_HOLD_FRAMES + 40)
  sm['modelV2'].position.t = ModelConstants.T_IDXS
  sm['modelV2'].orientationRate.z = [0.2] * len(ModelConstants.T_IDXS)  # 4.4 m/s^2 of lateral accel at 22 m/s: CurveSpeed slows
  _run(planner, sm, 1)
  assert planner.follow_hold_frames == 0 and planner.mpc.source == LongitudinalPlanSource.e2e


@pytest.mark.parametrize("lead", [{"a_lead": -1.5}, {"prob": 0.6}, {"gap_s": 0.5}])
def test_a_braking_unsure_or_close_lead_leaves_the_model_in_charge(lead):
  planner, sm = _behind_a_lead(**lead)
  source, a_target = _run(planner, sm, FOLLOW_HOLD_FRAMES + 40)
  assert planner.follow_hold_frames == 0 and (source == LongitudinalPlanSource.e2e or a_target <= 0.0)


def test_other_cars_keep_the_model_behind_a_lead():
  planner, sm = _behind_a_lead()
  planner._is_preap = False
  source, _ = _run(planner, sm, FOLLOW_HOLD_FRAMES + 40)
  assert source == LongitudinalPlanSource.e2e and planner.follow_hold_frames == 0


# speed floor: on a clear road the model may ease off to the speed limit, not under it

MPH = 0.44704


def _clear_road(v_mph, limit_mph=50, set_mph=55, source=Source.camera, a_model=-0.3):
  planner = LongitudinalPlanner(_make_preap_params(), init_v=v_mph * MPH, params=_Params())
  planner.speed_limit.limit, planner.speed_limit.source = limit_mph * MPH, source
  sm = _make_planner_inputs(v_mph * MPH)
  sm['carState'].vCruise = set_mph * MPH * 3.6
  sm['modelV2'].action.desiredAcceleration = a_model
  return planner, sm


def _drive(planner, sm, seconds):
  """The car does what the plan asks; the model keeps asking for the same accel. Returns the speeds (mph) and accels."""
  v, vs, accels = sm['carState'].vEgo, [], []
  for _ in range(int(seconds / DT_MDL)):
    planner.update(sm)
    v += float(planner.output_a_target) * DT_MDL
    sm['carState'].vEgo = v
    sm['modelV2'].velocity.x = [v] * len(ModelConstants.T_IDXS)
    vs.append(v / MPH)
    accels.append(planner.output_a_target)
  return np.array(vs), np.array(accels)


@pytest.mark.parametrize("limit_mph, set_mph, floor_mph", [(50, 55, 50), (30, 33, 30), (50, 45, 45)])  # a lower set speed is the floor
@pytest.mark.parametrize("source", [Source.camera, Source.osm])
def test_the_model_eases_to_the_limit_but_not_under_it(limit_mph, set_mph, floor_mph, source):
  planner, sm = _clear_road(set_mph, limit_mph, set_mph, source)
  speeds, _ = _drive(planner, sm, 40)
  settled = speeds[int(10 / DT_MDL):]  # the first 3 s wait for a clear road
  assert settled.min() >= floor_mph - 0.05 and speeds.min() > floor_mph - 2.5 and speeds[-1] < floor_mph + 1


def test_under_the_limit_the_car_comes_back_up_gently():
  planner, sm = _clear_road(44, a_model=0.0)
  speeds, accels = _drive(planner, sm, 25)
  assert speeds[-1] >= 50 and accels.max() <= SPEED_FLOOR_ACCEL_MAX + 1e-6 and np.diff(accels).max() < 0.1


def _lead(sm):
  sm['radarState'].leadTwo.present = True
  sm['radarState'].leadTwo.dRel, sm['radarState'].leadTwo.vLead = 150.0, 30.0


REASONS = {
  "car on radar": _lead,
  "car the model sees": lambda sm: setattr(sm['modelV2'].leadsV3[1], 'prob', 0.5),
  "stop": lambda sm: setattr(sm['modelV2'].action, 'shouldStop', True),
  "braking": lambda sm: setattr(sm['modelV2'].action, 'desiredAcceleration', -0.6),
  "blinker": lambda sm: setattr(sm['carState'], 'rightBlinker', True),
  "slowing plan": lambda sm: setattr(sm['modelV2'].velocity, 'x', np.interp(ModelConstants.T_IDXS, [0, 10], [20.0, 17.0]).tolist()),
  "curve": lambda sm: (setattr(sm['modelV2'].position, 't', ModelConstants.T_IDXS),
                       setattr(sm['modelV2'].orientationRate, 'z', [0.1] * len(ModelConstants.T_IDXS))),
}


@pytest.mark.parametrize("reason", REASONS)
def test_with_a_reason_the_model_goes_under_the_limit_at_once(reason):
  planner, sm = _clear_road(20.0 / MPH, a_model=-0.3)
  _run(planner, sm, SPEED_FLOOR_FRAMES + 40)
  assert planner.output_a_target > 0
  REASONS[reason](sm)
  _, a_target = _run(planner, sm, 1)
  assert planner.speed_floor_frames < SPEED_FLOOR_FRAMES and a_target < -0.29
  _run(planner, sm, SPEED_FLOOR_BLIP_FRAMES)
  assert planner.speed_floor_frames == 0  # it lasts: the full wait afterwards


def test_slowed_for_a_bend_the_floor_does_not_push_back_up():
  planner, sm = _clear_road(25, limit_mph=30, set_mph=32, a_model=-0.4)  # 127 t=974: 25 mph in a tight bend, posted 30
  v = 25 * MPH
  sm['modelV2'].position.t = ModelConstants.T_IDXS
  sm['modelV2'].orientationRate.z = [1.2 / v] * len(ModelConstants.T_IDXS)  # a calm 1.2 m/s^2 at 25, 1.8 at 30
  _run(planner, sm, SPEED_FLOOR_FRAMES + 40)
  assert planner.speed_floor_frames == 0 and planner.output_a_target < -0.3


@pytest.mark.parametrize("frames, back_after", [(4, SPEED_FLOOR_BLIP_WAIT), (SPEED_FLOOR_BLIP_FRAMES + 1, SPEED_FLOOR_FRAMES)])
def test_a_flicker_ends_the_push_but_not_the_whole_wait(frames, back_after):
  planner, sm = _clear_road(44, a_model=0.0)
  _run(planner, sm, SPEED_FLOOR_FRAMES + 20)
  sm['modelV2'].leadsV3[0].prob = 0.5  # a far lead, there and gone (128 11:58)
  _run(planner, sm, 1)
  assert planner.output_a_target <= 1e-6  # at once
  _run(planner, sm, frames - 1)
  sm['modelV2'].leadsV3[0].prob = 0.0
  _run(planner, sm, back_after - 1)
  assert planner.output_a_target <= 1e-6
  _run(planner, sm, 5)
  assert planner.output_a_target > 0


def test_flickering_all_the_time_never_lets_the_floor_push():
  planner, sm = _clear_road(44, a_model=0.0)
  for i in range(400):
    sm['modelV2'].leadsV3[0].prob = 0.5 if i % 10 == 0 else 0.0
    _run(planner, sm, 1)
    assert planner.output_a_target <= 1e-6


@pytest.mark.parametrize("change", ["no limit", "assumed limit", "yellow sign ahead", "slow", "other car"])
def test_without_a_known_limit_or_at_low_speed_the_model_decides(change):
  planner, sm = _clear_road(15 if change == "slow" else 44)
  if change == "no limit":
    planner.speed_limit.limit = 0.0
  elif change == "assumed limit":
    planner.speed_limit.source = Source.assumed
  elif change == "yellow sign ahead":
    planner.ahead.limit = planner.ahead._target = 30 * MPH
  elif change == "other car":
    planner._is_preap = False
  _run(planner, sm, SPEED_FLOOR_FRAMES + 40)
  assert planner.speed_floor_frames == 0 and planner.output_a_target <= -0.3 + 1e-6
