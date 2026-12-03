import numpy as np
import pytest

from openpilot.cereal import log, messaging
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.modeld.constants import ModelConstants

P = log.LongitudinalPersonality


def _sm(personality, v_ego, plan_speed):
  sd = messaging.new_message('selfdriveState').selfdriveState
  sd.personality = personality
  cs = messaging.new_message('carState').carState
  cs.vEgo = v_ego
  md = messaging.new_message('modelV2').modelV2
  md.position.t = list(ModelConstants.T_IDXS)
  md.position.x = (plan_speed * np.array(ModelConstants.T_IDXS)).tolist()
  return {'selfdriveState': sd, 'carState': cs, 'modelV2': md}


def _run(personality, plan_speed, a_model=0.0, frames=100):
  boost, sm = AccelBoost(), _sm(personality, 20.0, plan_speed)
  for _ in range(frames):
    out = boost.update(sm, a_model, 0.0)
  return out


@pytest.mark.parametrize("personality, extra", [(P.aggressive, 0.3), (P.standard, 0.15), (P.relaxed, 0.0)])
def test_a_clear_plan_ahead_gets_the_personality_bias(personality, extra):
  assert _run(personality, plan_speed=22.0) == pytest.approx(extra, abs=0.01)


def test_aggressive_also_scales_the_models_gas():
  assert _run(P.aggressive, plan_speed=22.0, a_model=0.5) == pytest.approx(0.5 * 1.2 + 0.3, abs=0.01)


def test_no_boost_while_the_plan_slows_and_braking_is_left_alone():
  assert _run(P.aggressive, plan_speed=19.0) == pytest.approx(0.0, abs=1e-6)
  assert _run(P.aggressive, plan_speed=19.0, a_model=-1.0) == pytest.approx(-1.0, abs=1e-6)
