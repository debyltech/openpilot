from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.speed_limit import SpeedLimitEstimator, Source

MARKED = [0.1, 0.97, 0.97, 0.1]
UNMARKED = [0.0, 0.1, 0.1, 0.0]


def drive(est, seconds, limit_mph, lines, fleet=0.0):
  for _ in range(round(seconds / DT_MDL)):
    est.update(limit_mph * CV.MPH_TO_MS, fleet, lines)
  return round(est.limit * CV.MS_TO_MPH), est.source


def test_backroad_55_is_assumed_30():
  assert drive(SpeedLimitEstimator(), 10, 55, UNMARKED) == (30, Source.assumed)


def test_turn_onto_marked_state_road_trusts_the_map():
  est = SpeedLimitEstimator()
  drive(est, 10, 55, UNMARKED)
  assert drive(est, 1, 50, MARKED) == (30, Source.assumed)  # lines still building, and the 2 s rule
  assert drive(est, 6, 50, MARKED) == (50, Source.map)


def test_fleet_data_vouches_without_lines():
  assert drive(SpeedLimitEstimator(), 5, 55, UNMARKED, fleet=24.0) == (55, Source.map)


def test_fleet_from_the_previous_road_does_not_vouch_for_the_next():
  est = SpeedLimitEstimator()
  drive(est, 5, 50, UNMARKED, fleet=24.0)
  assert drive(est, 5, 55, UNMARKED) == (30, Source.assumed)


def test_one_second_blip_is_ignored():
  est = SpeedLimitEstimator()
  drive(est, 10, 50, MARKED)
  drive(est, 1, 40, MARKED)
  assert drive(est, 1, 50, MARKED) == (50, Source.map)


def test_low_map_value_passes_without_evidence():
  assert drive(SpeedLimitEstimator(), 5, 25, UNMARKED) == (25, Source.map)


def test_unknown_on_a_real_road_shows_nothing():
  assert drive(SpeedLimitEstimator(), 10, 0, MARKED) == (0, Source.unknown)
