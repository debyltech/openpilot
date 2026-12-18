"""Counts one drive: who drove, who stepped in, turns and lane changes. Definitions and why: docs-nap/drive-stats.md.

Pure: carState at 100 Hz plus the latest slower messages in, plain numbers out. drivestatsd runs it live and
scripts/nap/replay_drive_stats.py over logs.
"""
from dataclasses import dataclass

from openpilot.cereal import log
from opendbc.car.structs import car

Gear = car.CarState.GearShifter
Button = car.CarState.ButtonEvent.Type
LaneChangeState = log.LaneChangeState

MOVING = 0.3  # m/s
ARRIVAL = 1609.  # m driven by hand after the last stalk cancel that still count as arriving

WHEEL_TAKEN = 3.5  # Nm: the EPAS lets go (23 logged grabs where it did peaked at 3.7-9.6; 13 of 14 pushes it held at 3.3 or less)
WHEEL_RELEASED, WHEEL_RELEASED_TIME = 1.0, 0.5  # Nm, s; as COOP_PAUSE_RELEASE_* in preap/carstate.py
WHEEL_GAP = 5.  # s; grabs closer than this are one takeover
PUSH_TIME = 0.3  # s over steeringPressed's 1 Nm: a co-op assist, not a bump
PUSH_GAP = 2.  # s

HARD_BRAKE = -3.5  # m/s^2; 6 of 36 logged presses
BRAKE_WATCH = 4.  # s after the press

BEND = 0.01  # 1/m; a bend starts here and ends after BEND_END without it
BEND_END = 1.  # s
TURN_CURVATURE = 0.04  # 1/m, a 25 m radius: logged junctions are 6-23 m, curves in the road 29 m and up
TURN_HEADING = 0.785  # rad, 45 degrees
TURN_TOUCH = 0.5  # s of steeringPressed that still count as no input

TAKEOVERS = ("wheel", "steer_off", "hard_brake", "cancel", "system")
ASSISTS = ("coop_steer", "coop_brake", "brake", "gas")
COUNTS = TAKEOVERS + ASSISTS + ("turn_clean", "turn_assisted", "turn_failed", "lane_change", "lane_change_aborted", "alerts")
DISTANCES = ("m", "m_self", "m_steer", "s", "s_self", "s_steer")  # metres and seconds moving in Drive


@dataclass
class Latest:
  """The latest of the 20-100 Hz messages that are read conflated."""
  enabled: bool = False  # selfdriveState.enabled
  lat_active: bool = False  # carControl.latActive
  curvature: float = 0.  # controlsState.curvature
  lane_change: int = 0  # modelV2.meta.laneChangeState, raw
  lane_prob: float = 0.  # the less sure of the two lines of our lane, modelV2
  alert_level: int = 0  # driverMonitoringState.alertLevel, raw


def takeovers(d: dict) -> int:
  return sum(d.get(k, 0) for k in TAKEOVERS)


def self_driven(d: dict) -> float:
  """The headline: share of the distance with openpilot on both the wheel and the speed."""
  return d["m_self"] / d["m"] if d.get("m") else 0.


class DriveCounter:
  def __init__(self, on_event=None):
    self.d: dict = {**dict.fromkeys(DISTANCES, 0.), **dict.fromkeys(COUNTS, 0)}
    self.on_event = on_event  # replay prints what was counted, and when
    self.t = 0.
    self.engaged = self.speed = self.enabled = False
    self.cancel_t = self.pull_t = self.disengage_t = self.gas_t = self.wheel_t = self.push_t = -1e9
    self.dropped_t: float | None = None
    self.canceled_at: float | None = None  # m at a stalk cancel not yet known to be an arrival
    self.wheel_held, self.wheel_held_t = False, -1e9
    self.push_s = 0.
    self.brake: str | None = None  # the press being watched, under the name it was counted as
    self.brake_t = 0.
    self.bend: dict | None = None
    self.lane_change = 0
    self.lane_seen = 0.
    self.alert_level = 0

  def count(self, k: str, n: int = 1) -> None:
    self.d[k] += n
    if self.on_event:
      self.on_event(self.t, k, n)

  def update(self, t: float, cs, o: Latest) -> None:
    dt = min(max(t - self.t, 0.), 0.2) if self.t else 0.
    self.t = t
    driving = cs.gearShifter == Gear.drive
    engaged = cs.cruiseState.enabled
    steering = engaged and o.lat_active

    for b in cs.buttonEvents:
      if b.pressed and b.type == Button.cancel:
        self.cancel_t = t
      elif b.pressed and b.type == Button.setCruise:
        self.pull_t = t
    if cs.steeringDisengage:
      self.disengage_t = t

    self._disengagements(t, cs, o, engaged, driving)
    self._wheel(t, dt, cs, o, steering)
    self._speed(t, cs, engaged)
    self._distance(dt, cs, steering, driving)
    self._turn(t, dt, cs, o, steering, driving)
    self._lane_change(o, steering)

    if o.alert_level >= 2 > self.alert_level:
      self.count("alerts")
    self.alert_level = o.alert_level
    self.engaged, self.enabled = engaged, o.enabled

  def _disengagements(self, t, cs, o, engaged, driving):
    if self.engaged and not engaged and driving and not cs.doorOpen:
      if t - self.disengage_t < 0.5:
        if t - self.wheel_t < 1.:
          self.count("wheel", -1)  # strict co-op steering: the same push, and it switched openpilot off
        self.count("steer_off")
      elif t - self.cancel_t < 0.3:
        self.canceled_at = self.d["m"]
      else:
        self.count("system")
    # the stalk still has it on: openpilot itself dropped out. Not at once: o can be 50 ms ahead of carState
    if not engaged or o.enabled:
      self.dropped_t = None
    elif self.enabled:
      self.dropped_t = t
    elif self.dropped_t is not None and t - self.dropped_t > 0.2:
      self.dropped_t = None
      self.count("system")
    # a cancel counts once openpilot is wanted again or the drive goes on without it; before parking it is the arrival
    if cs.gearShifter == Gear.park:
      self.canceled_at = None
    if self.canceled_at is not None and (engaged or self.d["m"] - self.canceled_at > ARRIVAL):
      self.canceled_at = None
      self.count("cancel")

  def _wheel(self, t, dt, cs, o, steering):
    torque = abs(cs.steeringTorque)
    if not steering:
      self.wheel_held = False
    elif torque >= WHEEL_TAKEN:
      if not self.wheel_held and t - self.wheel_held_t > WHEEL_GAP:
        self.count("wheel")
        self.wheel_t = t
      self.wheel_held = True
    if self.wheel_held:
      if torque >= WHEEL_RELEASED:
        self.wheel_held_t = t
      elif t - self.wheel_held_t >= WHEEL_RELEASED_TIME:
        self.wheel_held = False

    # the nudge that starts a lane change is a command, not an assist
    if steering and cs.steeringPressed and not self.wheel_held and o.lane_change == LaneChangeState.off:
      if t - self.push_t > PUSH_GAP:
        self.push_s = 0.
      before, self.push_s, self.push_t = self.push_s, self.push_s + dt, t
      if before < PUSH_TIME <= self.push_s:
        self.count("coop_steer")

  def _speed(self, t, cs, engaged):
    speed = engaged and cs.enableLongControl
    if self.speed and not speed and engaged:
      # shortcut: carState hides the foot brake on this car (brakePressed is always False), so a press while openpilot
      # isn't on the speed is not seen; publish cs.real_brake_pressed if that ever matters
      if cs.pedalAuthorityFailed:
        self.count("system")
      elif cs.coopBrakePaused or t - self.pull_t > 0.3:  # else a stalk pull to steering only
        self.brake, self.brake_t = "coop_brake" if cs.coopBrakePaused else "brake", t
        self.count(self.brake)
    self.speed = speed

    if self.brake:
      if cs.aEgo <= HARD_BRAKE:
        self.count(self.brake, -1)
        self.count("hard_brake")
        self.brake = None
      elif speed or (t - self.brake_t > BRAKE_WATCH and not cs.coopBrakePaused):
        self.brake = None

    if speed and cs.gasPressed:
      if t - self.gas_t > PUSH_GAP:
        self.count("gas")
      self.gas_t = t

  def _distance(self, dt, cs, steering, driving):
    if not driving or cs.vEgo < MOVING:
      return
    who = ("",)
    if steering and not self.wheel_held:
      who = ("", "_self") if self.speed and not cs.gasPressed else ("", "_steer")
    for w in who:
      self.d["m" + w] += cs.vEgo * dt
      self.d["s" + w] += dt

  def _turn(self, t, dt, cs, o, steering, driving):
    k = o.curvature
    b = self.bend
    if b is None:
      # the turn is openpilot's if it was steering on the way in
      if driving and steering and cs.vEgo > 0.5 and abs(k) > BEND:
        self.bend = {"sign": 1 if k > 0 else -1, "t": t, "heading": 0., "held": 0., "peak": 0., "push": 0., "off": False}
      return

    turned = k * b["sign"] * cs.vEgo * dt
    b["heading"] += turned
    b["peak"] = max(b["peak"], k * b["sign"])
    b["off"] |= not steering
    if self.wheel_held:
      b["held"] += turned
      b["push"] = max(b["push"], TURN_TOUCH)
    elif cs.steeringPressed:
      b["push"] += dt
    if k * b["sign"] > BEND:
      b["t"] = t
    if t - b["t"] > BEND_END or k * b["sign"] < -BEND or not driving:
      self.bend = None
      if b["heading"] >= TURN_HEADING and b["peak"] >= TURN_CURVATURE:
        if b["off"] or b["held"] > b["heading"] / 2:
          self.count("turn_failed")
        else:
          self.count("turn_clean" if b["push"] < TURN_TOUCH else "turn_assisted")

  def _lane_change(self, o, steering):
    running = (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
    if o.lane_change in running:
      if self.lane_change not in running:
        self.lane_seen = 0.
      if o.lane_change == LaneChangeState.laneChangeFinishing and self.lane_change == LaneChangeState.laneChangeStarting:
        self.lane_seen = 0.  # only the lane it ends in matters
      self.lane_seen = max(self.lane_seen, o.lane_prob)
    elif self.lane_change in running and self.lane_seen > 0.5:
      # no marked lane at the end: a blinker and a nudge on the way into a turn or side road, not a lane change
      done = self.lane_change == LaneChangeState.laneChangeFinishing and steering
      self.count("lane_change" if done else "lane_change_aborted")
    self.lane_change = o.lane_change
