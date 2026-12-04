"""Road speed-limit estimate for the NAP sign. Display only: nothing here changes v_cruise.

The Tesla MCU's map limit (carState.mapSpeedLimit) is right on real roads but fills unposted backroads with statutory
defaults (55 where the driven speed is ~30). So it is trusted only with evidence of a real mapped road: both ego lane
lines, or Tesla fleet data (carState.mapFleetSpeed) since the map value last changed. Without either, 30 mph is
assumed. Map values of 30 or less pass as they are. Replayed over 10.7 h of drives (plan of 2026-12-04, reference
speed-limit-tools/sim2.py run(hi=0.8, lo=0.5)): 95.5% agree with OSM posted limits, against 70.4% for the raw map.
"""
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL

Source = log.LongitudinalPlan.SpeedLimitSource

ASSUMED_LIMIT = 30 * CV.MPH_TO_MS
LINES_TAU = 3.0  # s, low-pass of the mean ego lane-line probability
LINES_ON, LINES_OFF = 0.8, 0.5  # both lines needed: roads with only a centre line sit near 0.5
FLEET_HOLD = 5.0  # s of fleet evidence after the last fleet data
STABLE_TIME = 2.0  # s a new target must hold: drops the map's 1 s blips and covers turns while evidence builds


class SpeedLimitEstimator:
  def __init__(self):
    self.limit = 0.0  # m/s, 0 = none
    self.source = Source.unknown
    self._lines = 0.5
    self._marked = False
    self._since_fleet = float('inf')
    self._map_prev = 0.0
    self._candidate = None
    self._candidate_time = 0.0

  def update(self, map_limit: float, fleet_speed: float, lane_line_probs) -> None:
    if map_limit != self._map_prev:
      self._map_prev = map_limit
      self._since_fleet = float('inf')  # fleet data from the previous road must not vouch for this one
    if len(lane_line_probs) == 4:
      self._lines += DT_MDL / LINES_TAU * ((lane_line_probs[1] + lane_line_probs[2]) / 2 - self._lines)
    self._marked = self._lines > LINES_ON or (self._marked and self._lines >= LINES_OFF)
    self._since_fleet = 0.0 if fleet_speed > 0 else self._since_fleet + DT_MDL
    real = self._marked or self._since_fleet < FLEET_HOLD

    if map_limit > 0 and (real or map_limit <= ASSUMED_LIMIT + 0.1):
      target = (map_limit, Source.map)
    elif not real:
      target = (ASSUMED_LIMIT, Source.assumed)
    else:
      target = (0.0, Source.unknown)  # a real road the map doesn't know: no sign, as before

    if target[0] != self.limit:
      self._candidate_time = self._candidate_time + DT_MDL if target == self._candidate else 0.0
      self._candidate = target
      if self._candidate_time >= STABLE_TIME:
        self.limit, self.source = target
    else:
      self._candidate, self._candidate_time = None, 0.0
      self.source = target[1]
