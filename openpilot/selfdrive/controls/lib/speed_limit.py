"""Road speed-limit estimate for the NAP sign. Display only: nothing here changes v_cruise.

Sources, best first: the camera sign reader (speedsignd), OSM via mapd, then an assumed 30 mph on minor roads. The
Tesla MCU map limit was dropped: it fills unposted roads with the 55 statutory default (drives 88-8a, 2026-12-04).
A camera sign holds until the next sign or a road change. OSM splits one road into ways tagged differently ("NH 114",
"State Route 114", "Henniker Road" with no ref: drives b7/b9 lost a 55 within seconds, 2026-12-11), so a way counts as
the sign's road while it shares a route number or name with it, or keeps its road class without a conflicting route
number. A road change is another road for ROAD_CHANGE_TIME, or a turn (the heading swings over TURN_ANGLE within
TURN_WINDOW below TURN_SPEED) onto a way that doesn't share a name or number (or with no map road at all).
OSM's next limit ahead is shown early when it's lower, so the sign drops at the posted sign rather than after it.
On a motorway or trunk, or with no map road, a camera sign more than BIG_DROP below the current speed counts only if
OSM (now or just ahead) agrees within MAP_AGREE: night misreads of 25-35 at 70 mph on I-93 dropped the set speed to 32
(drive b4, 2026-12-10). Other roads have village entries that drop that far with no OSM limit (55 -> 35 on NH 114 at
59 mph, drive b7). A rejected sign is ignored for good, so slowing down later doesn't let it through.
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
FAST_ROADS = (HighwayClass.unknown, HighwayClass.motorway, HighwayClass.motorwayLink, HighwayClass.trunk, HighwayClass.trunkLink)
MAX_VALID_LIMIT = 40.0  # m/s; mapd encodes an explicit "no limit" as 145 km/h
LOOKAHEAD_TIME, LOOKAHEAD_MIN = 4.0, 60.0  # s of travel / m: show a lower limit ahead this early
LINES_TAU = 3.0  # s, low-pass of the mean ego lane-line probability (unmarked road when OSM has no road class)
LINES_ON, LINES_OFF = 0.8, 0.5  # both lines needed: roads with only a centre line sit near 0.5
STABLE_DOWN, STABLE_UP = 1.0, 2.0  # s a new value must hold before it shows: drops map blips
ROAD_CHANGE_TIME = 3.0  # s on another road before a camera sign stops applying: map-matching flickers at junctions
BIG_DROP, MAP_AGREE = 20 * CV.MPH_TO_MS, 5.5 * CV.MPH_TO_MS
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
    self._rejected_id = 0
    self._off_road_time = 0.0
    self._turn = deque(maxlen=round(TURN_WINDOW / DT_MDL))  # heading change per step since the sign, rad

  def update(self, osm_limit: float, next_limit: float, next_distance: float, highway_class,
             lane_line_probs, v_ego: float, camera_limit: float = 0.0, camera_id: int = 0, road: str = '',
             yaw_rate: float = 0.0, road_name: str = '') -> None:
    """OSM values from mapdOut (m/s, m), 0 when mapd is off or has no tile. Camera: speedSign's held sign and its id
    (a new id is a new sign). road, road_name: mapd's way ref and name, '' when unknown. yaw_rate: rad/s, from the
    steering angle."""
    keys = {k for k in (road, road_name) if k} | set(re.findall(r'\b\d+\b', f"{road} {road_name}"))
    if camera_id not in (self.camera_id, self._rejected_id):
      if camera_limit > 0 and v_ego - camera_limit > BIG_DROP and highway_class in FAST_ROADS and \
         not any(0 < m and abs(m - camera_limit) < MAP_AGREE for m in (osm_limit, next_limit)):
        self._rejected_id = camera_id
      else:
        self.camera_id, self.camera, self._camera_road, self._off_road_time = camera_id, camera_limit, keys, 0.0
        self._camera_class = highway_class if keys else None
        self._turn.clear()
    self._turn.append(yaw_rate * DT_MDL if v_ego < TURN_SPEED else 0.0)
    named = bool(keys & self._camera_road)
    if self.camera and not named and abs(sum(self._turn)) > TURN_ANGLE:
      self.camera = 0.0  # turned onto another road
    if self.camera and keys:
      if not self._camera_road:
        self._camera_road, self._camera_class = set(keys), highway_class  # read before map matching knew the road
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
