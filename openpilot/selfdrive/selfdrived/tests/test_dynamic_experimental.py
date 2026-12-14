from opendbc.car.common.conversions import Conversions as CV
from openpilot.selfdrive.selfdrived.helpers import DynamicExperimental


def _run(*steps):
  dyn = DynamicExperimental()
  return [dyn.update(mph * CV.MPH_TO_MS, blinker, accel) for mph, blinker, accel in steps]


def test_experimental_only_at_city_speeds_with_hysteresis():
  for accel in (0.0, -0.45):  # without a blinker the model's gentle slowing changes nothing
    assert _run(*((mph, False, accel) for mph in (0, 30, 37, 39, 45, 36, 34, 37))) == [True, True, True, False, False, False, True, True]


def test_the_blinker_raises_the_switch_to_40_45():
  assert _run(*((mph, True, 0.0) for mph in (60, 41, 39, 44, 46, 41))) == [False, False, True, True, False, False]


def test_a_lane_change_hands_back_to_cruise_once_and_stays_there():
  assert _run((60, False, 0), (39, True, 0), (41, True, 0), (41, False, 0), (39, False, -1), (41, False, -1)) == [False, True, True, False, False, False]


def test_a_blinker_cancelling_on_a_ramp_keeps_the_model_until_it_stops_slowing():
  assert _run((60, False, -1), (39, True, -1), (39, False, -1), (38.5, False, -0.5), (38.5, False, 0), (38.5, False, -1)) == \
    [False, True, True, True, False, False]


def test_firm_braking_hands_over_below_50_until_it_ends():
  firm = DynamicExperimental.FIRM_FRAMES
  out = _run((60, False, 0), *[(48, False, -0.6)] * firm, (44, False, -0.4), (44, False, -0.2), (44, False, -0.4))
  assert out == [False] * firm + [True, True, False, False]
  assert not any(_run((60, False, 0), *[(48, False, -0.6)] * (firm - 1), (48, False, 0)))  # too short
  assert not any(_run((60, False, 0), *[(52, False, -1.0)] * firm))  # too fast
