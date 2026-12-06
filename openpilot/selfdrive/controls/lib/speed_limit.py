"""Road speed-limit estimate for the NAP sign. Display only: nothing here changes v_cruise.

Sources, best first: the camera sign reader (speedsignd), OSM via mapd, then an assumed 30 mph on minor roads. The
Tesla MCU map limit was dropped: it fills unposted roads with the 55 statutory default (drives 88-8a, 2026-12-04).
A camera sign holds until the next sign or a road change (mapd's way ref/name differs for ROAD_CHANGE_TIME).
shortcut: no road-change check without mapd (no tile: the sign holds until the next one), add a heading check if needed.
OSM's next limit ahead is shown early when it's lower, so the sign drops at the posted sign rather than after it.
"""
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


class SpeedLimitEstimator:
  def __init__(self):
    self.limit = 0.0  # m/s, 0 = none
    self.source = Source.unknown
    self._lines = 0.5
    self._marked = False
    self._candidate = None
    self._candidate_time = 0.0
    self._camera = 0.0
    self._camera_id = 0
    self._camera_road = ''
    self._off_road_time = 0.0

  def update(self, osm_limit: float, next_limit: float, next_distance: float, highway_class,
             lane_line_probs, v_ego: float, camera_limit: float = 0.0, camera_id: int = 0, road: str = '') -> None:
    """OSM values from mapdOut (m/s, m), 0 when mapd is off or has no tile. Camera: speedSign's held sign and its id
    (a new id is a new sign). road: mapd's way ref or name, '' when unknown."""
    if camera_id != self._camera_id:
      self._camera_id, self._camera, self._camera_road, self._off_road_time = camera_id, camera_limit, road, 0.0
    if self._camera and road:
      if not self._camera_road:
        self._camera_road = road  # read before map matching knew the road
      self._off_road_time = self._off_road_time + DT_MDL if road != self._camera_road else 0.0
      if self._off_road_time >= ROAD_CHANGE_TIME:
        self._camera = 0.0

    if len(lane_line_probs) == 4:
      self._lines += DT_MDL / LINES_TAU * ((lane_line_probs[1] + lane_line_probs[2]) / 2 - self._lines)
    self._marked = self._lines > LINES_ON or (self._marked and self._lines >= LINES_OFF)

    if self._camera > 0:
      target = (self._camera, Source.camera)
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
