"""When to use high beams (docs-nap/auto-high-beams.md). Off at once for a vehicle, back on slowly, so nobody gets flashed."""
from collections import deque

from openpilot.common.constants import CV

REST, HIGH, PULL = 0, 1, 2          # the high-beam lever: at rest, latched on, pulled (flash to pass)
DARK_ON, DARK_OFF = 10., 7.         # camera exposure, % of its target: ~13 on a dark road, 12-16 with high beams on, under 5 by day
LIT = 12                            # bright spots above the horizon: a lit street or town
SPEED_ON, SPEED_OFF = 30 * CV.MPH_TO_MS, 20 * CV.MPH_TO_MS
VEHICLE = .5                        # the detector's probability; 2 of the last 3 looks count
CLEAR = 3.                          # s of clear, dark road before high beams come on
SHORT, MAX_CLEAR = 5., 12.          # on for less than SHORT: wait twice as long next time (signs we light up ourselves, hilly roads)
PULL_HOLD = 10.                     # s of low beams after a pull: the driver saw someone we didn't
DOUBLE_PULL = 1.                    # s between two pulls that switch the feature


class AutoHighBeam:
  def __init__(self):
    self.enabled = True             # a double pull flips it for this drive
    self.request = False
    self.lever, self.pull_t = REST, -1e9
    self.low_until = self.on_t = 0.
    self.blocked_t = None           # the last moment high beams weren't fine
    self.clear = CLEAR
    self.dark = False
    self.seen, self.lights = deque(maxlen=3), deque(maxlen=10)

  def stalk(self, t: float, lever: int) -> None:
    """Every carState: a pull can be as short as 0.1 s. The lever as the driver holds it, never our own copy."""
    if lever == PULL and self.lever != PULL:
      if t - self.pull_t < DOUBLE_PULL:
        self.enabled = not self.enabled
        self.pull_t = -1e9          # a third pull starts over
        self.low_until = 0.
      else:
        self.pull_t = t
        if self.request:
          self.low_until = t + PULL_HOLD
    self.lever = lever

  def update(self, t: float, v_ego: float, drive: bool, exposure: float, lights: int, vehicle: float) -> bool:
    self.seen.append(vehicle > VEHICLE)
    self.lights.append(lights)
    self.dark = exposure > (DARK_OFF if self.dark else DARK_ON)
    vehicle_seen = sum(self.seen) >= 2
    blocked = (not self.enabled or not drive or self.lever != REST or t < self.low_until or not self.dark or
               v_ego < (SPEED_OFF if self.request else SPEED_ON) or vehicle_seen or
               sorted(self.lights)[len(self.lights) // 2] > LIT)
    if blocked or self.blocked_t is None:
      if self.request:
        self.clear = min(MAX_CLEAR, 2 * self.clear) if vehicle_seen and t - self.on_t < SHORT else CLEAR
      self.request, self.blocked_t = False, t
    elif not self.request and t - self.blocked_t >= self.clear:
      self.request, self.on_t = True, t
    return self.request
