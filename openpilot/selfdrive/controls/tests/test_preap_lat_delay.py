import numpy as np
import pytest

from openpilot.selfdrive.modeld.modeld import LOW_SPEED_LAT_DELAY, get_lat_delay

MPH = 0.44704


@pytest.mark.parametrize("mph, expected", [(0, LOW_SPEED_LAT_DELAY), (22, LOW_SPEED_LAT_DELAY), (34, LOW_SPEED_LAT_DELAY), (51, 0.44), (75, 0.44)])
def test_low_speed_uses_the_curve_delay_and_the_highway_the_learned_one(mph, expected):
  assert get_lat_delay(0.44, mph * MPH, True) == pytest.approx(expected)


def test_it_blends_without_a_step():
  delays = [get_lat_delay(0.44, mph * MPH, True) for mph in np.arange(0, 80, 0.5)]
  assert np.all(np.diff(delays) >= 0) and np.diff(delays).max() < 0.01


def test_a_shorter_learned_delay_is_kept_and_other_cars_are_untouched():
  assert get_lat_delay(0.2, 10.0, True) == 0.2
  assert get_lat_delay(0.44, 10.0, False) == 0.44
