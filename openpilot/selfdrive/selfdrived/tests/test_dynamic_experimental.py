from opendbc.car.common.conversions import Conversions as CV
from openpilot.selfdrive.selfdrived.helpers import DynamicExperimental


def _run(*steps):
  dyn = DynamicExperimental()
  return [dyn.update(mph * CV.MPH_TO_MS, blinker, accel, (plan[0] if plan else mph) * CV.MPH_TO_MS) for mph, blinker, accel, *plan in steps]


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


def test_the_model_takes_over_below_50_while_it_slows_for_something():
  n = DynamicExperimental.STOP_FRAMES
  for slowing in ((48, False, -0.2, 34), (48, False, -0.6)):  # its plan drops 14 mph; it brakes firmly
    assert _run((60, False, 0), *[slowing] * n) == [False] * n + [True]
    assert not any(_run((60, False, 0), *[slowing] * (n - 1), (48, False, 0)))  # too short
    assert not any(_run((60, False, 0), *[(52, *slowing[1:3], 30)] * n))  # too fast
  # it stays until the plan is flat again and the braking is over, then cruise is back at once above 38 mph
  assert _run((60, False, 0), *[(48, False, -0.2, 34)] * n, (44, False, 0, 37), (44, False, -0.4), (44, False, 0, 40))[-3:] == [True, True, False]
