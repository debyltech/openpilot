from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.speed_limit import SpeedLimitEstimator, Source, HighwayClass

MARKED = [0.1, 0.97, 0.97, 0.1]
UNMARKED = [0.0, 0.1, 0.1, 0.0]
MPH = CV.MPH_TO_MS


def drive(est, seconds, osm_mph=0, cls=HighwayClass.unknown, lines=MARKED, next_mph=0, next_m=0.0, v_mph=40):
  for _ in range(round(seconds / DT_MDL)):
    est.update(osm_mph * MPH, next_mph * MPH, next_m, cls, lines, v_mph * MPH)
  return round(est.limit * CV.MS_TO_MPH), est.source


def test_osm_limit_is_shown():
  assert drive(SpeedLimitEstimator(), 3, osm_mph=40, cls=HighwayClass.secondary) == (40, Source.osm)


def test_minor_road_without_osm_limit_assumes_30():
  assert drive(SpeedLimitEstimator(), 3, cls=HighwayClass.residential) == (30, Source.assumed)


def test_unmarked_road_without_map_data_assumes_30():
  assert drive(SpeedLimitEstimator(), 3, lines=UNMARKED) == (30, Source.assumed)


def test_major_road_without_osm_limit_shows_nothing():
  assert drive(SpeedLimitEstimator(), 3, cls=HighwayClass.tertiary, lines=UNMARKED) == (0, Source.unknown)


def test_lower_limit_ahead_shows_before_the_sign():
  est = SpeedLimitEstimator()
  drive(est, 3, osm_mph=50, cls=HighwayClass.secondary)
  assert drive(est, 1.5, osm_mph=50, cls=HighwayClass.secondary, next_mph=35, next_m=150.0, v_mph=50) == (50, Source.osm)  # ~6.7 s away
  assert drive(est, 1.5, osm_mph=50, cls=HighwayClass.secondary, next_mph=35, next_m=80.0, v_mph=50) == (35, Source.osm)  # ~3.6 s away


def test_higher_limit_ahead_waits_for_the_sign():
  est = SpeedLimitEstimator()
  drive(est, 3, osm_mph=35, cls=HighwayClass.secondary)
  assert drive(est, 3, osm_mph=35, cls=HighwayClass.secondary, next_mph=50, next_m=20.0) == (35, Source.osm)


def test_short_blip_is_ignored():
  est = SpeedLimitEstimator()
  drive(est, 3, osm_mph=50, cls=HighwayClass.secondary)
  drive(est, 0.5, osm_mph=40, cls=HighwayClass.secondary)
  assert drive(est, 1, osm_mph=50, cls=HighwayClass.secondary) == (50, Source.osm)
