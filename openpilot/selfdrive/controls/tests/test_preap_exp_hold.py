import numpy as np
import pytest

from openpilot.cereal import log

from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_planner import EXP_HOLD_ACCEL_MAX, EXP_HOLD_FRAMES, LongitudinalPlanner
from openpilot.selfdrive.controls.tests.test_tesla_preap_following import _make_planner_inputs, _make_preap_params
from openpilot.selfdrive.modeld.constants import ModelConstants

V_EGO, V_SET = 22.0, 27.0  # model cruising ~11 mph under the set speed


class _Params:
  def __init__(self, follow=4):
    self.follow = follow

  def get(self, key, return_default=False):
    return self.follow


def _planner_and_inputs(follow=4):
  planner = LongitudinalPlanner(_make_preap_params(), init_v=V_EGO, params=_Params(follow))
  sm = _make_planner_inputs(V_EGO)
  sm['selfdriveState'].experimentalMode = True
  sm['carState'].vCruise = V_SET * 3.6
  sm['modelV2'].action.desiredAcceleration = 0.0
  return planner, sm


def _run(planner, sm, frames):
  for _ in range(frames):
    planner.update(sm)
  return planner.mpc.source, planner.output_a_target


def test_open_road_with_a_flat_model_plan_cruises_to_the_set_speed():
  planner, sm = _planner_and_inputs()
  source, a_target = _run(planner, sm, EXP_HOLD_FRAMES - 1)
  assert source == LongitudinalPlanSource.e2e  # the model keeps control until open road has held 1 s
  source, a_target = _run(planner, sm, 40)
  assert source == LongitudinalPlanSource.cruise and a_target > 0.3


def test_the_model_takes_over_the_moment_its_plan_slows():
  planner, sm = _planner_and_inputs()
  _run(planner, sm, EXP_HOLD_FRAMES + 40)
  sm['modelV2'].velocity.x = np.interp(ModelConstants.T_IDXS, [0, 10], [V_EGO, V_EGO - 6]).tolist()  # slowing for a stop
  sm['modelV2'].action.desiredAcceleration = -0.3
  source, a_target = _run(planner, sm, 1)
  assert source == LongitudinalPlanSource.e2e and a_target == pytest.approx(-0.3)


def _stopped_planner():
  planner = LongitudinalPlanner(_make_preap_params(), init_v=0.0, params=_Params())
  sm = _make_planner_inputs(0.0)
  sm['selfdriveState'].experimentalMode = True
  sm['carState'].vCruise = 25 * 1.609344
  sm['carState'].standstill = True
  sm['modelV2'].action.shouldStop = True  # the model holding at the stop with ~0 accel
  sm['modelV2'].action.desiredAcceleration = 0.0
  return planner, sm


def test_lifting_off_a_coop_stop_launches_despite_the_model_holding():
  planner, sm = _stopped_planner()
  sm['carState'].coopBrakePaused = True
  _run(planner, sm, 5)
  sm['carState'].coopBrakePaused, sm['carState'].enableLongControl = False, True
  source, a_target = _run(planner, sm, 10)
  assert source != LongitudinalPlanSource.e2e and not planner.output_should_stop and a_target > 0.3


def test_without_a_coop_lift_off_the_model_still_holds_the_stop():
  planner, sm = _stopped_planner()
  sm['carState'].enableLongControl = True
  _run(planner, sm, 10)
  assert planner.output_should_stop


def test_the_model_takes_back_over_after_the_launch():
  planner, sm = _stopped_planner()
  sm['carState'].coopBrakePaused = True
  _run(planner, sm, 5)
  sm['carState'].coopBrakePaused, sm['carState'].enableLongControl = False, True
  _run(planner, sm, 10)
  sm['carState'].vEgo, sm['carState'].standstill = 7.0, False
  sm['modelV2'].velocity.x = np.interp(ModelConstants.T_IDXS, [0, 10], [7.0, 2.0]).tolist()  # slowing again
  sm['modelV2'].action.desiredAcceleration = -0.5
  _run(planner, sm, 1)
  assert planner.launch_frames == 0 and planner.mpc.source == LongitudinalPlanSource.e2e


def test_holding_takes_over_from_the_model_without_a_surge():
  planner, sm = _planner_and_inputs()
  sm['carState'].vCruise = (V_EGO + 6) * 3.6  # well under the set speed: cruise alone would ask ACCEL_MAX
  sm['modelV2'].action.desiredAcceleration = -0.2  # the model easing for a crest, its plan still flat
  targets = [_run(planner, sm, 1)[1] for _ in range(EXP_HOLD_FRAMES + 60)]
  assert planner.mpc.source == LongitudinalPlanSource.cruise
  steps = np.diff(targets)
  assert steps.max() < 0.1  # no jump to a cruise accel wound up behind the model
  assert max(targets) <= EXP_HOLD_ACCEL_MAX + 1e-6


def test_the_launch_hands_back_once_rolling_and_the_model_lets_go():
  planner, sm = _stopped_planner()
  sm['carState'].coopBrakePaused = True
  _run(planner, sm, 5)
  sm['carState'].coopBrakePaused, sm['carState'].enableLongControl = False, True
  _run(planner, sm, 5)
  assert planner.launch_frames > 0
  sm['carState'].vEgo, sm['carState'].standstill = 3.0, False
  sm['modelV2'].action.shouldStop = False
  sm['modelV2'].action.desiredAcceleration = -0.3  # easing for a turn at 7 mph
  _run(planner, sm, 1)
  assert planner.launch_frames == 0 and planner.mpc.source == LongitudinalPlanSource.e2e


def _behind_a_lead(gap_s=2.0, a_lead=0.0, prob=0.95):
  planner, sm = _planner_and_inputs(follow=2)  # the car's setting: 1.05 s on Aggressive
  sm['selfdriveState'].personality = log.LongitudinalPersonality.aggressive
  sm['carState'].vCruise = 31.0 * 3.6  # set speed above the lead: following, not cruising
  lead = sm['radarState'].leadOne
  lead.present, lead.modelProb, lead.dRel, lead.vLead, lead.vLeadK, lead.aLeadK = True, prob, gap_s * V_EGO, V_EGO, V_EGO, a_lead
  lead.vRel, lead.aLeadTau = 0.0, 1.5
  return planner, sm


def test_behind_a_steady_lead_the_follow_controller_closes_the_gap():
  planner, sm = _behind_a_lead()
  source, _ = _run(planner, sm, EXP_HOLD_FRAMES - 1)
  assert source == LongitudinalPlanSource.e2e  # model flat at 0 until the lead has held steady 1 s
  source, a_target = _run(planner, sm, 200)
  assert source == LongitudinalPlanSource.lead0 and a_target > 0.2


@pytest.mark.parametrize("model", [{"desiredAcceleration": -0.6}, {"shouldStop": True}])
def test_behind_a_lead_the_model_braking_or_stopping_keeps_its_vote(model):
  planner, sm = _behind_a_lead()
  _run(planner, sm, EXP_HOLD_FRAMES + 40)
  for k, v in model.items():
    setattr(sm['modelV2'].action, k, v)
  source, _ = _run(planner, sm, 1)
  assert source == LongitudinalPlanSource.e2e


@pytest.mark.parametrize("dip, model_keeps_vote", [(1.5, False), (3.0, True)])
def test_behind_a_lead_a_small_plan_dip_is_the_lead_a_big_one_is_the_road(dip, model_keeps_vote):
  planner, sm = _behind_a_lead()
  sm['modelV2'].velocity.x = np.interp(ModelConstants.T_IDXS, [0, 10], [V_EGO, V_EGO - dip]).tolist()
  source, _ = _run(planner, sm, EXP_HOLD_FRAMES + 40)
  assert (source == LongitudinalPlanSource.e2e) == model_keeps_vote


@pytest.mark.parametrize("lead", [{"a_lead": -1.5}, {"prob": 0.6}, {"gap_s": 0.5}])
def test_a_braking_unsure_or_close_lead_leaves_the_model_in_charge(lead):
  planner, sm = _behind_a_lead(**lead)
  source, a_target = _run(planner, sm, EXP_HOLD_FRAMES + 40)
  assert planner.exp_open_road_frames == 0 and (source == LongitudinalPlanSource.e2e or a_target <= 0.0)


def test_leaving_experimental_while_the_model_drives_starts_cruise_from_the_plan():
  # dynamic experimental turns off above 38 mph; cruise wound up to ACCEL_MAX behind the model must not lurch
  planner, sm = _planner_and_inputs()
  sm['modelV2'].velocity.x = np.interp(ModelConstants.T_IDXS, [0, 10], [V_EGO, V_EGO - 3]).tolist()  # model easing off
  sm['modelV2'].action.desiredAcceleration = -0.2
  source, a_prev = _run(planner, sm, 20)
  assert source == LongitudinalPlanSource.e2e
  sm['selfdriveState'].experimentalMode = False
  _, a_target = _run(planner, sm, 1)
  assert planner.a_cruise <= a_prev + 0.1
