from types import SimpleNamespace as NS

import numpy as np

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.longitudinal_planner import A_CRUISE_MIN, get_cruise_accel
from openpilot.selfdrive.controls.lib.speed_limit import AHEAD_ACCEL_MIN, AheadSlowdown, HighwayClass, Source, SpeedLimitEstimator

Personality = log.LongitudinalPersonality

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


def test_camera_sign_beats_osm_and_holds():
  est = SpeedLimitEstimator()
  drive(est, 3, osm_mph=50, cls=HighwayClass.secondary)
  cam = {'camera_limit': 35 * MPH, 'camera_id': 1, 'road': 'NH 103'}
  for _ in range(round(3 / DT_MDL)):
    est.update(50 * MPH, 0, 0, HighwayClass.secondary, MARKED, 40 * MPH, **cam)
  assert (round(est.limit * CV.MS_TO_MPH), est.source) == (35, Source.camera)


def camera(est, seconds, sign_mph, sign_id, osm_mph=65, v_mph=70, next_mph=0):
  for _ in range(round(seconds / DT_MDL)):
    est.update(osm_mph * MPH, next_mph * MPH, 300.0, HighwayClass.motorway, MARKED, v_mph * MPH, sign_mph * MPH, sign_id, 'I 93')
  return round(est.camera * CV.MS_TO_MPH), est.camera_id


def test_a_big_drop_is_taken_like_any_sign():
  # toll plazas and village entries (drive b7: 55 -> 35 at 59 mph on NH 114, no OSM limit) drop far below the speed
  est = SpeedLimitEstimator()
  assert camera(est, 1, 65, 1) == (65, 1)
  assert camera(est, 1, 15, 2) == (15, 2)  # a toll plaza at 70 mph, OSM says 65
  assert camera(est, 1, 35, 3, osm_mph=0, v_mph=59) == (35, 3)


def test_camera_sign_ends_on_a_road_change_not_a_blip():
  est = SpeedLimitEstimator()
  def step(seconds, road):
    for _ in range(round(seconds / DT_MDL)):
      est.update(50 * MPH, 0, 0, HighwayClass.secondary, MARKED, 40 * MPH, 35 * MPH, 1, road)
    return round(est.limit * CV.MS_TO_MPH), est.source
  step(3, 'NH 103')
  assert step(1, 'NH 114') == (35, Source.camera)  # map-matching flicker at a junction
  assert step(3, 'NH 103') == (35, Source.camera)
  assert step(6, 'NH 114') == (50, Source.osm)


def test_camera_sign_holds_across_the_ways_of_one_road():
  # drives b7/b9: OSM splits NH 114 into "Henniker Road" (no ref), "State Route 114" and ref "NH 114"; a 55 was lost
  est = SpeedLimitEstimator()
  def step(seconds, ref, name, cls=HighwayClass.secondary, yaw_dps=0.0, v_mph=59):
    for _ in range(round(seconds / DT_MDL)):
      est.update(0, 0, 0, cls, MARKED, v_mph * MPH, 55 * MPH, 1, ref, np.radians(yaw_dps), name)
    return round(est.limit * CV.MS_TO_MPH), est.source
  assert step(3, '', 'Henniker Road') == (55, Source.camera)
  assert step(5, '', 'State Route 114') == (55, Source.camera)  # same class, no conflicting route number
  assert step(5, 'NH 114', 'Bradford Road') == (55, Source.camera)  # shares 114
  assert step(5, 'NH 114', 'State Route 114', HighwayClass.primary) == (55, Source.camera)
  assert step(6, 'NH 103', 'Main Street') == (0, Source.unknown)  # another route: 3 s on it, then 2 s to show


def test_a_sign_read_off_the_map_ignores_a_side_road_flicker():
  # drive d1: a 30 read while mapd had no road; mapd matched a side street for 2 s, the sign took that as its road and
  # dropped the 30 when the real road came back
  est = SpeedLimitEstimator()
  def step(seconds, cls, ref, name):
    for _ in range(round(seconds / DT_MDL)):
      est.update(0, 0, 0, cls, MARKED, 35 * MPH, 30 * MPH, 1, ref, 0.0, name)
    return round(est.limit * CV.MS_TO_MPH), est.source
  assert step(5, HighwayClass.unknown, '', '') == (30, Source.camera)
  assert step(2, HighwayClass.unclassified, '', 'Side Street') == (30, Source.camera)
  assert step(10, HighwayClass.secondary, 'Route 1', 'Main Street') == (30, Source.camera)
  assert step(6, HighwayClass.primary, 'Route 2', 'Other Road') == (0, Source.unknown)  # a real road change still ends it


def test_camera_sign_ends_on_a_turn_onto_an_unnumbered_street():
  est = SpeedLimitEstimator()
  def step(seconds, name, yaw_dps, v_mph):
    for _ in range(round(seconds / DT_MDL)):
      est.update(0, 0, 0, HighwayClass.tertiary, MARKED, v_mph * MPH, 35 * MPH, 1, '', np.radians(yaw_dps), name)
    return round(est.limit * CV.MS_TO_MPH), est.source
  assert step(3, 'Main Street', 0, 30) == (35, Source.camera)
  assert step(5, 'Elm Street', 0, 30) == (35, Source.camera)  # the street goes on under another name
  assert step(5, 'Elm Street', 22, 12) == (0, Source.unknown)  # a 90 deg turn at a junction


def test_camera_sign_ends_on_a_turn_when_mapd_has_no_road():
  # drive 98: no GPS fix, so mapd had no road and a 50 sign held across every road after it
  est = SpeedLimitEstimator()
  def step(seconds, v_mph, yaw_dps):
    for _ in range(round(seconds / DT_MDL)):
      est.update(0, 0, 0, HighwayClass.unknown, MARKED, v_mph * MPH, 50 * MPH, 1, '', np.radians(yaw_dps))
    return round(est.limit * CV.MS_TO_MPH), est.source
  assert step(5, 45, 0) == (50, Source.camera)
  assert step(20, 50, 8) == (50, Source.camera)  # a long highway bend above TURN_SPEED: 160 deg, not a junction
  assert step(20, 20, 2) == (50, Source.camera)  # a slow winding road: 12 deg per 6 s
  assert step(5, 12, 22) == (0, Source.unknown)  # a 90 deg turn at a junction


def test_turning_into_view_of_a_sign_keeps_it():
  est = SpeedLimitEstimator()
  for _ in range(round(4 / DT_MDL)):  # turning at the junction before the sign is read
    est.update(0, 0, 0, HighwayClass.unknown, MARKED, 12 * MPH, 0, 0, '', np.radians(22))
  for _ in range(round(3 / DT_MDL)):
    est.update(0, 0, 0, HighwayClass.unknown, MARKED, 25 * MPH, 35 * MPH, 1, '', 0.0)
  assert (round(est.limit * CV.MS_TO_MPH), est.source) == (35, Source.camera)


def test_turns_are_ignored_while_mapd_knows_the_road():
  est = SpeedLimitEstimator()
  for _ in range(round(8 / DT_MDL)):  # a curvy road with the same name (map matching decides)
    est.update(50 * MPH, 0, 0, HighwayClass.secondary, MARKED, 15 * MPH, 35 * MPH, 1, 'NH 103', np.radians(22))
  assert (round(est.limit * CV.MS_TO_MPH), est.source) == (35, Source.camera)


def test_sign_target_offsets_by_personality():
  from openpilot.cereal import log
  from openpilot.selfdrive.controls.lib.speed_limit import sign_target
  P = log.LongitudinalPersonality
  table = {  # sign: (relaxed, standard, aggressive), Bastian 2026-12-08
    0: (0, 0, 0), 20: (20, 20, 20), 25: (25, 25, 25), 30: (30, 31, 32), 35: (35, 37, 38), 40: (40, 42, 44),
    45: (45, 47, 49), 50: (50, 52, 55), 55: (55, 58, 60), 60: (60, 63, 65), 65: (65, 68, 70), 70: (70, 73, 75),
  }
  for sign, want in table.items():
    got = tuple(round(sign_target(sign * CV.MPH_TO_MS, p) * CV.MS_TO_MPH, 3) for p in (P.relaxed, P.standard, P.aggressive))
    assert got == want, (sign, got)


# *** slowing down before a lower limit ***

class Cruise:
  """A car on pedal cruise in sign mode, 50 set on a 50 road, with the planner's own cruise target."""
  def __init__(self, set_mph=50, sign_cruise=True):
    self.ahead = AheadSlowdown()
    self.cs = NS(vEgo=set_mph * MPH, aEgo=0.0, vCruise=set_mph * CV.MPH_TO_KPH, signCruise=sign_cruise, gasPressed=False)
    self.ahead_mph, self.ahead_id, self.sign_id, self.road, self.yaw = 0, 0, 1, 'NH 103', 0.0
    self.a, self.accels = 0.0, []
    self.go(5)

  def diamond(self, mph):
    self.ahead_mph, self.ahead_id = mph, self.ahead_id + 1
    return self

  def go(self, metres):
    x = 0.0
    while x < metres:
      self.ahead.update(self.ahead_mph * MPH, self.ahead_id, self.sign_id, Personality.relaxed, self.cs, HighwayClass.secondary, self.road, self.yaw, '')
      v_cruise = min(self.cs.vCruise * CV.KPH_TO_MS, self.ahead.cap(self.cs.vEgo))
      self.a = get_cruise_accel(v_cruise, self.cs.vEgo, self.a, self.a, DT_MDL,
                                self.ahead.accel_min(self.cs.vEgo) if self.ahead.limit else A_CRUISE_MIN)
      self.accels.append(self.a)
      self.cs.aEgo = self.a
      self.cs.vEgo += self.a * DT_MDL
      x += self.cs.vEgo * DT_MDL
    return round(self.cs.vEgo / MPH, 1)


def test_slows_gently_to_the_new_limit_by_the_white_sign():
  # distances from our drives: (set, limit ahead, m to the white sign, mph it may still be over there: the short ones don't
  # leave room for gentle slowing)
  for set_mph, mph, metres, over in ((50, 40, 138, 3), (50, 40, 168, 1.5), (50, 35, 373, 0.5), (55, 35, 287, 4), (55, 35, 434, 0.5), (65, 55, 372, 0.5)):
    c = Cruise(set_mph)
    assert mph - 0.5 <= c.diamond(mph).go(metres) <= mph + over, (set_mph, mph, metres)
    assert min(c.accels) >= AHEAD_ACCEL_MIN
    second = round(1 / DT_MDL)
    assert max(abs(a - b) for a, b in zip(c.accels, c.accels[second:], strict=False)) <= 0.3  # m/s^2 in a second: eased in and out


def test_slowing_already_carries_on():
  c = Cruise(55)
  c.a = c.cs.aEgo = -0.5  # behind a car, say
  c.diamond(35).go(30)
  assert max(c.accels[-20:]) < -0.45


def test_lower_speed_holds_until_the_white_sign():
  c = Cruise().diamond(35)
  assert abs(c.go(2000) - 35) < 0.5
  c.sign_id += 1  # the white sign: it sets the cruise speed itself
  c.go(5)
  assert c.ahead.limit == 0


def test_driver_or_road_ends_it_and_the_same_diamond_does_not_return():
  def gas(c): c.cs.gasPressed = True
  def stalk_up(c): c.cs.vCruise += CV.MPH_TO_KPH
  def cruise_off(c): c.cs.signCruise = False
  def junction(c): c.cs.vEgo, c.yaw, c.road = 10 * MPH, 0.5, 'Oak St'
  for act in (gas, stalk_up, cruise_off, junction):
    c = Cruise().diamond(35)
    c.go(50)
    assert c.ahead.limit > 0
    act(c)
    c.go(20)
    assert c.ahead.limit == 0, act.__name__
    c.cs.gasPressed, c.cs.signCruise, c.yaw = False, True, 0.0
    c.go(100)
    assert c.ahead.limit == 0, act.__name__


def test_diamonds_that_do_not_slow_the_car():
  assert Cruise(sign_cruise=False).diamond(35).go(200) == 50  # sign mode or pedal cruise off
  assert Cruise().diamond(55).go(200) == 50  # not lower than the set speed
  assert Cruise().diamond(20).go(200) == 50  # a school zone


def test_restarted_planner_ignores_an_old_diamond():
  c = Cruise.__new__(Cruise)
  c.ahead, c.cs = AheadSlowdown(), NS(vEgo=50 * MPH, aEgo=0.0, vCruise=50 * CV.MPH_TO_KPH, signCruise=True, gasPressed=False)
  c.ahead_mph, c.ahead_id, c.sign_id, c.road, c.yaw, c.a, c.accels = 35, 4, 1, 'NH 103', 0.0, 0.0, []
  assert c.go(200) == 50
