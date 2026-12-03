"""Pre-AP pedal-long helpers used by selfdrived.

RegenDemandCheck reads the unclamped plan and prompts when planned
deceleration sits below the regen envelope floor. The carstate
pedalMaxRegen flag covers the other failure shape: a request inside the
envelope that weak battery regen fails to deliver.

update_preap_chimes edge-detects lat and long engage/disengage. Long
follows FSM intent (enableLongControl), not interceptor handshake, so a
stalk engage chimes immediately. Gas override is not an engagement edge:
enableLongControl stays true while the driver is on the pedal, so press
and release are silent.
"""
import math
from typing import NamedTuple

from openpilot.common.realtime import DT_CTRL
from opendbc.car.tesla.preap.interface import get_preap_accel_limits

# Evidence accumulates in a saturating up/down counter so a single MPC sample
# cannot flash a driver prompt, while brief dropouts do not restart the clock.
REGEN_DEMAND_EVIDENCE_COUNT = int(0.5 / DT_CTRL)  # sustained, so a brief MPC dip on a cut-in stays quiet
REGEN_DEMAND_TRIGGER_MARGIN = 0.2  # m/s² below the envelope floor
REGEN_DEMAND_CLEAR_MARGIN = 0.05  # m/s²
REGEN_DEMAND_MIN_SPEED = 2.0  # m/s; do not prompt for a stopped/settling car
REGEN_DEMAND_CLEAR_SPEED = 1.0  # m/s
PLANNED_STOP_MIN_SPEED = 2.0  # m/s; below this the car is already stopping on the driver's brake
# Over the set speed with the pedal at rest and the car not slowing itself (weak cold-day regen down a hill): one soft
# chime. Not while slowing harder than OVERSPEED_DECEL, so a lift-off after a pass with normal regen stays quiet.
OVERSPEED_ON = 5 * 0.44704  # m/s over the set speed
OVERSPEED_OFF = 3 * 0.44704  # m/s
OVERSPEED_DECEL = -0.3  # m/s²
OVERSPEED_FRAMES = int(1.0 / DT_CTRL)


def planned_stop_needs_brake(*, pedal_long_active: bool, should_stop: bool, v_ego: float) -> bool:
  """The plan intends to stop while moving: regen alone can't stop or hold the car."""
  return pedal_long_active and should_stop and v_ego > PLANNED_STOP_MIN_SPEED


class PreAPChimeState(NamedTuple):
  lat_engaged: bool = False
  long_engaged: bool = False


class PreAPChimes(NamedTuple):
  lat_engage: bool = False
  lat_disengage: bool = False
  long_engage: bool = False
  long_disengage: bool = False


def update_preap_chimes(*, lat_engaged: bool, long_engaged: bool,
                        prev: PreAPChimeState) -> tuple[PreAPChimes, PreAPChimeState]:
  """Rising/falling edges for Pre-AP lat and long driver prompts."""
  chimes = PreAPChimes(
    lat_engage=lat_engaged and not prev.lat_engaged,
    lat_disengage=(not lat_engaged) and prev.lat_engaged,
    long_engage=long_engaged and not prev.long_engaged,
    long_disengage=(not long_engaged) and prev.long_engaged,
  )
  return chimes, PreAPChimeState(lat_engaged, long_engaged)


class RegenDemandCheck:
  """Prompt when planned deceleration exceeds what the regen envelope allows."""

  def __init__(self):
    self.active = False
    self.evidence_updates = 0

  def reset(self):
    self.active = False
    self.evidence_updates = 0

  def update(self, *, pedal_long_active: bool, brake_pressed: bool,
             a_target: float, v_ego: float) -> bool:
    if not pedal_long_active or brake_pressed or not math.isfinite(a_target):
      self.reset()
      return False

    accel_floor, _ = get_preap_accel_limits(v_ego)

    if self.active:
      keep_prompting = (
        v_ego > REGEN_DEMAND_CLEAR_SPEED
        and a_target <= accel_floor - REGEN_DEMAND_CLEAR_MARGIN
      )
      if not keep_prompting:
        self.reset()
      return self.active

    demanding = (
      v_ego >= REGEN_DEMAND_MIN_SPEED
      and a_target <= accel_floor - REGEN_DEMAND_TRIGGER_MARGIN
    )
    if demanding:
      self.evidence_updates = min(self.evidence_updates + 1, REGEN_DEMAND_EVIDENCE_COUNT)
    else:
      self.evidence_updates = max(self.evidence_updates - 1, 0)
    self.active = self.evidence_updates >= REGEN_DEMAND_EVIDENCE_COUNT
    return self.active


class OverspeedCheck:
  """Prompt a brake when pedal long is over the set speed and not slowing; the driver's gas or brake silences it."""

  def __init__(self):
    self.active = False
    self.frames = 0

  def update(self, *, pedal_long_active: bool, gas_pressed: bool, brake_pressed: bool,
             v_ego: float, v_set: float, a_ego: float) -> bool:
    over = v_ego - v_set
    if not pedal_long_active or gas_pressed or brake_pressed or not math.isfinite(over):
      self.active, self.frames = False, 0
    elif self.active:
      self.active = over > OVERSPEED_OFF
      self.frames = 0
    else:
      self.frames = self.frames + 1 if (over > OVERSPEED_ON and a_ego > OVERSPEED_DECEL) else 0
      self.active = self.frames >= OVERSPEED_FRAMES
    return self.active


class InitEngageLatch:
  """A stalk pull while selfdrived is still initializing is lost: card sets cruise enabled, the rising edge is dropped
  with the other events, and afterwards card is engaged while selfdrived stays off (route 7a, 2026-12-03: pull at
  4.97 s, init done at 5.77 s, controlsMismatch until the driver cancelled). Remember the pull; fire one enable once
  initialized if cruise is still on. The state machine's no-entry checks still apply."""
  def __init__(self):
    self.pending = False

  def update(self, initialized: bool, cruise_enabled: bool, cruise_enabled_prev: bool) -> bool:
    if not initialized:
      self.pending = (self.pending or not cruise_enabled_prev) and cruise_enabled
      return False
    fire, self.pending = self.pending and cruise_enabled, False
    return fire
