"""Road speed-limit estimate for the NAP sign. Display only: nothing here changes v_cruise.

Sources, best first: the camera sign reader (speedsignd), OSM via mapd, then an assumed 30 mph on minor roads. The
Tesla MCU map limit was dropped: it fills unposted roads with the 55 statutory default (drives 88-8a, 2026-12-04).
A camera sign holds until the next sign or a road change. OSM splits one road into ways tagged differently ("NH 114",
"State Route 114", "Henniker Road" with no ref: drives b7/b9 lost a 55 within seconds, 2026-12-11), so a way counts as
the sign's road while it shares a route number or name with it, or keeps its road class without a conflicting route
number. A road change is another road for ROAD_CHANGE_TIME, or a turn (the heading swings over TURN_ANGLE within
TURN_WINDOW below TURN_SPEED) onto a way that doesn't share a name or number (or with no map road at all).
OSM's next limit ahead is shown early when it's lower, so the sign drops at the posted sign rather than after it.
Every accepted camera sign counts, however far below the speed: toll plazas and village entries drop that far with no
OSM limit. False low reads (b4's night 25/30s on I-93) are the reader's job to stop, not a rule's (Bastian, 2026-12-11).
"""
import re
from collections import deque

import numpy as np

from openpilot.cereal import custom, log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL

Source = log.LongitudinalPlan.SpeedLimitSource
HighwayClass = custom.HighwayClass

ASSUMED_LIMIT = 30 * CV.MPH_TO_MS
MINOR_ROADS = (HighwayClass.unclassified, HighwayClass.residential, HighwayClass.livingStreet)
MAX_VALID_LIMIT = 40.0  # m/s; mapd encodes an explicit "no limit" as 145 km/h
LOOKAHEAD_TIME, LOOKAHEAD_MIN = 4.0, 60.0  # s of travel / m: show a lower limit ahead this early
LINES_TAU = 3.0  # s, low-pass of the mean ego lane-line probability (unmarked road when OSM has no road class)
LINES_ON, LINES_OFF = 0.8, 0.5  # both lines needed: roads with only a centre line sit near 0.5
STABLE_DOWN, STABLE_UP = 1.0, 2.0  # s a new value must hold before it shows: drops map blips
ROAD_CHANGE_TIME = 3.0  # s on another road before a camera sign stops applying: map-matching flickers at junctions
TURN_ANGLE, TURN_WINDOW, TURN_SPEED = np.radians(60), 6.0, 25 * CV.MPH_TO_MS  # a junction turn, not a highway bend

# Sign mode: mph over a sign by driving personality, (aggressive, standard); relaxed and 25 and under are exact.
# About +10% / +5%, at most +5 mph, squeezed near town speeds (Bastian, 2026-12-08).
SIGN_OFFSET_MPH = {30: (2, 1), 35: (3, 2), 40: (4, 2), 45: (4, 2), 50: (5, 2)}
SIGN_OFFSET_HIGH_MPH = (5, 3)  # 55 and up


def sign_target(limit: float, personality) -> float:
  """A speed limit (m/s, 0 = none) plus the personality's offset (m/s)."""
  mph = round(limit * CV.MS_TO_MPH)
  if mph <= 25 or personality == log.LongitudinalPersonality.relaxed:
    return limit
  offsets = SIGN_OFFSET_MPH.get(mph, SIGN_OFFSET_HIGH_MPH if mph >= 55 else (0, 0))
  return (mph + offsets[0 if personality == log.LongitudinalPersonality.aggressive else 1]) * CV.MPH_TO_MS


# Slowing down before a lower limit, announced by a yellow "speed limit ahead" diamond (W3-5). On our roads the white sign
# stood 131 to 458 m behind it; the diamond doesn't say, so the distance is assumed (Bastian, 2026-12-13).
# 20 % gentler than at first, building up and fading out instead of a flat pull: it felt too abrupt (Bastian, 2026-12-14).
AHEAD_ACCEL, AHEAD_ACCEL_MIN = 0.48, -0.64  # m/s^2: the curve's steady slowing, and the most cruise may ask for while on it
AHEAD_JERK_IN, AHEAD_JERK_OUT = 0.25, 0.15  # m/s^3: full slowing after 2.5 s, let go over the last 3 mph
AHEAD_LAG = 1.5  # s of travel kept free for easing in; without it the car arrives 1 to 1.6 mph fast
AHEAD_NEAR, AHEAD_FAR = 130., 250.  # m to the white sign: for a drop of 10 mph or less from under 60 mph, and for the rest
AHEAD_MIN_LIMIT = 24.5 * CV.MPH_TO_MS  # lower ones are school zones, which only apply at times


class SpeedLimitEstimator:
  def __init__(self):
    self.limit = 0.0  # m/s, 0 = none
    self.source = Source.unknown
    self._lines = 0.5
    self._marked = False
    self._candidate = None
    self._candidate_time = 0.0
    self.camera = 0.0
    self.camera_id = 0
    self._camera_road: set[str] = set()  # refs, names and route numbers of the ways the sign has applied on
    self._camera_class = None
    self._off_road_time = 0.0
    self._adopt_keys: set[str] = set()  # a sign read off the map: the way it would adopt, and for how long it has held
    self._adopt_time = 0.0
    self._turn = deque(maxlen=round(TURN_WINDOW / DT_MDL))  # heading change per step since the sign, rad

  def update(self, osm_limit: float, next_limit: float, next_distance: float, highway_class,
             lane_line_probs, v_ego: float, camera_limit: float = 0.0, camera_id: int = 0, road: str = '',
             yaw_rate: float = 0.0, road_name: str = '') -> None:
    """OSM values from mapdOut (m/s, m), 0 when mapd is off or has no tile. Camera: speedSign's held sign and its id
    (a new id is a new sign). road, road_name: mapd's way ref and name, '' when unknown. yaw_rate: rad/s, from the
    steering angle."""
    keys = {k for k in (road, road_name) if k} | set(re.findall(r'\b\d+\b', f"{road} {road_name}"))
    if camera_id != self.camera_id:
      self.camera_id, self.camera, self._camera_road, self._off_road_time = camera_id, camera_limit, keys, 0.0
      self._camera_class = highway_class if keys else None
      self._turn.clear()
      self._adopt_time = 0.0
    self._turn.append(yaw_rate * DT_MDL if v_ego < TURN_SPEED else 0.0)
    named = bool(keys & self._camera_road)
    if self.camera and not named and abs(sum(self._turn)) > TURN_ANGLE:
      self.camera = 0.0  # turned onto another road
    if self.camera and keys and not self._camera_road:
      # read before map matching knew the road: adopt a way once it holds, not a side street it flickers to (drive d1)
      self._adopt_time = self._adopt_time + DT_MDL if keys == self._adopt_keys else 0.0
      self._adopt_keys = keys
      if self._adopt_time >= ROAD_CHANGE_TIME:
        self._camera_road, self._camera_class = set(keys), highway_class
    elif self.camera and keys:
      numbers, sign_numbers = {k for k in keys if k.isdigit()}, {k for k in self._camera_road if k.isdigit()}
      other = not named and (highway_class != self._camera_class or bool(numbers and sign_numbers))
      self._off_road_time = self._off_road_time + DT_MDL if other else 0.0
      if not other:  # the road's other tags, so the next split way still matches; a bare name only by a shared key
        self._camera_road |= keys if named else numbers
      if self._off_road_time >= ROAD_CHANGE_TIME:
        self.camera = 0.0

    if len(lane_line_probs) == 4:
      self._lines += DT_MDL / LINES_TAU * ((lane_line_probs[1] + lane_line_probs[2]) / 2 - self._lines)
    self._marked = self._lines > LINES_ON or (self._marked and self._lines >= LINES_OFF)

    if self.camera > 0:
      target = (self.camera, Source.camera)
    elif 0 < osm_limit < MAX_VALID_LIMIT:
      ahead = 0 < next_limit < osm_limit and next_distance < max(LOOKAHEAD_MIN, LOOKAHEAD_TIME * v_ego)
      target = (next_limit if ahead else osm_limit, Source.osm)
    elif highway_class in MINOR_ROADS or (highway_class == HighwayClass.unknown and not self._marked):
      target = (ASSUMED_LIMIT, Source.assumed)
    else:
      target = (0.0, Source.unknown)  # a bigger road OSM has no limit for: no sign

    if target[0] != self.limit:
      self._candidate_time = self._candidate_time + DT_MDL if target == self._candidate else 0.0
      self._candidate = target
      if self._candidate_time >= (STABLE_DOWN if 0 < target[0] < self.limit else STABLE_UP):
        self.limit, self.source = target
    else:
      self._candidate, self._candidate_time = None, 0.0
      self.source = target[1]


class AheadSlowdown:
  """Caps the cruise speed from a yellow "speed limit ahead" sign until the white sign sets it. Only in sign mode with pedal
  cruise on; the set speed itself doesn't change. The lower speed holds if the white sign is never read: a diamond always
  has one. Ends at a white sign, a road change, gas, stalk up or cruise off, and the same diamond can't start it again."""
  def __init__(self):
    self.limit = 0.0  # m/s, the limit being slowed down for; 0 = not slowing
    self._target = self._left = self._v_cruise = self._ease = 0.0
    self._id = self._sign_id = None
    self._road = SpeedLimitEstimator()  # holds the diamond as its camera sign, for the road-change test

  def update(self, limit: float, ahead_id: int, sign_id: int, personality, cs, highway_class, road: str, yaw_rate: float, road_name: str) -> None:
    """limit, ahead_id: speedSign's last diamond (m/s) and its id. sign_id: the last white sign's id. cs: carState."""
    v_cruise = cs.vCruise * CV.KPH_TO_MS
    self._road.update(0.0, 0.0, 0.0, highway_class, [], cs.vEgo, limit, ahead_id, road, yaw_rate, road_name)
    self._left = max(0.0, self._left - cs.vEgo * DT_MDL)
    self._ease += AHEAD_JERK_IN * DT_MDL
    if self._id is not None and ahead_id != self._id and limit > AHEAD_MIN_LIMIT:
      self.limit, self._target = limit, sign_target(limit, personality)
      near = v_cruise - self._target < 10.5 * CV.MPH_TO_MS and v_cruise < 60 * CV.MPH_TO_MS
      self._left = AHEAD_NEAR if near else AHEAD_FAR
      self._ease = max(0.0, -cs.aEgo)  # already slowing: carry on from there
    elif sign_id != self._sign_id or v_cruise > self._v_cruise + 0.1:
      self.limit = 0.0
    if not self._road.camera or not cs.signCruise or cs.gasPressed or v_cruise <= self._target:
      self.limit = 0.0
    self._id, self._sign_id, self._v_cruise = ahead_id, sign_id, v_cruise

  def cap(self, v_ego: float) -> float:
    """The highest cruise speed now (m/s)."""
    if not self.limit:
      return np.inf
    return float(np.sqrt(self._target ** 2 + 2 * AHEAD_ACCEL * max(0.0, self._left - AHEAD_LAG * v_ego)))

  def accel_min(self, v_ego: float) -> float:
    """The most slowing cruise may ask for now (m/s^2, negative), eased in and out."""
    return -min(-AHEAD_ACCEL_MIN, self._ease, float(np.sqrt(2 * AHEAD_JERK_OUT * max(0.0, v_ego - self._target))))
