"""The counting rules of docs-nap/drive-stats.md, one scripted drive each. No cars, no messages: carState as a namespace at 100 Hz."""
import math
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from openpilot.common.params import Params
from openpilot.selfdrive.drivestats import drivestatsd
from openpilot.selfdrive.drivestats.badges import BADGES, count, earned, level, progress
from openpilot.selfdrive.drivestats.counter import ASSISTS, TAKEOVERS, Button, DriveCounter, Gear, LaneChangeState, Latest, self_driven, takeovers
from openpilot.selfdrive.drivestats.store import KEEP, MILE, PARAM, add_drive, load

ENGAGED = {"enabled": True, "lat_active": True}


class Drive:
  def __init__(self, engaged=True):
    self.c, self.t = DriveCounter(), 100.
    self.cs = NS(vEgo=20., aEgo=0., steeringTorque=0., steeringPressed=False, steeringDisengage=False, gasPressed=False, enableLongControl=engaged,
                 coopBrakePaused=False, pedalAuthorityFailed=False, doorOpen=False, gearShifter=Gear.drive, buttonEvents=[],
                 cruiseState=NS(enabled=engaged))
    self.o = Latest(enabled=engaged, lat_active=engaged)
    self.run(1)

  def run(self, seconds, press=None, **kw):
    """Hold these carState (or Latest) values from now on, for this long; press is a stalk button on the first frame."""
    for k, v in kw.items():
      if k == "engaged":
        self.cs.cruiseState.enabled = v
      else:
        setattr(self.o if hasattr(self.o, k) else self.cs, k, v)
    for i in range(round(seconds * 100)):
      self.cs.buttonEvents = [NS(type=press, pressed=True)] if press is not None and i == 0 else []
      self.t += 0.01
      self.c.update(self.t, self.cs, self.o)
    return self

  def push(self, seconds, torque):
    self.run(seconds, steeringTorque=torque, steeringPressed=abs(torque) > 1)
    return self.run(1, steeringTorque=0., steeringPressed=False)

  def cancel(self):
    self.run(0.05, press=Button.cancel, engaged=False, enableLongControl=False)  # selfdrived follows a little later
    return self.run(1, enabled=False, lat_active=False)

  def engage(self):
    return self.run(1, press=Button.setCruise, engaged=True, enableLongControl=True, **ENGAGED)

  def turn(self, degrees, radius, v=5.):
    """A bend of this many degrees, then straight on."""
    self.run(math.radians(degrees) * abs(radius) / v, curvature=1 / radius, vEgo=v)
    return self.run(2, curvature=0.)

  def counts(self):
    return {k: v for k, v in self.c.d.items() if isinstance(v, int) and v}


class TestShare:
  def test_distance_is_split_by_who_drove(self):
    d = Drive().run(9)  # 10 s in all
    d.run(5, enableLongControl=False, pedalAuthorityFailed=False, press=Button.setCruise)  # steering only
    d.cancel()
    d.run(3.95)
    assert d.c.d["m"] == pytest.approx(20 * 20, rel=.01)
    assert self_driven(d.c.d) == pytest.approx(.5, abs=.01)
    assert d.c.d["m_steer"] / d.c.d["m"] == pytest.approx(.25, abs=.01)

  def test_standstill_park_and_reverse_are_left_out(self):
    d = Drive()
    before = dict(d.c.d)
    d.run(30, vEgo=0.)
    d.run(30, vEgo=2., gearShifter=Gear.reverse)
    d.run(30, gearShifter=Gear.park)
    assert d.c.d == before

  def test_gas_wheel_and_coop_brake_are_not_self_driven(self):
    for kw in ({"gasPressed": True}, {"steeringTorque": 5.}, {"coopBrakePaused": True, "enableLongControl": False}):
      d = Drive()
      before = d.c.d["m_self"]
      d.run(5, **kw)
      assert d.c.d["m_self"] == pytest.approx(before, abs=.3), kw

  def test_a_gap_in_the_messages_adds_no_distance(self):
    d = Drive()
    before = d.c.d["m"]
    d.t += 60
    d.run(0.01)
    assert d.c.d["m"] - before < 20 * 0.21


class TestSteering:
  def test_coop_push_is_an_assist(self):
    assert Drive().push(1, 2.).counts() == {"coop_steer": 1}

  def test_bump_is_nothing(self):
    assert Drive().push(.1, 2.).counts() == {}

  def test_pushes_close_together_are_one(self):
    assert Drive().push(1, 2.).push(1, -2.).counts() == {"coop_steer": 1}

  def test_hard_push_takes_the_wheel(self):
    assert Drive().push(.2, 5.).push(.2, 5.).counts() == {"wheel": 1}  # two grabs in one corner, one takeover

  def test_strict_mode_hard_push_is_one_steering_disengage(self):
    d = Drive().run(.1, steeringTorque=5.)
    d.run(.05, steeringDisengage=True, engaged=False, enableLongControl=False).run(1, enabled=False, lat_active=False)
    assert d.counts() == {"steer_off": 1}

  def test_by_hand_counts_nothing(self):
    assert Drive(engaged=False).push(1, 5.).push(1, 2.).turn(90, 10).counts() == {}


class TestSpeed:
  def brake(self, coop, accel):
    d = Drive().run(.5, enableLongControl=False, coopBrakePaused=coop)
    return d.run(2, aEgo=accel).run(2, aEgo=0.).run(5, enableLongControl=True, coopBrakePaused=False)

  def test_brakes(self):
    assert self.brake(False, -2.).counts() == {"brake": 1}
    assert self.brake(True, -2.).counts() == {"coop_brake": 1}
    assert self.brake(False, -4.).counts() == {"hard_brake": 1}
    assert self.brake(True, -4.).counts() == {"hard_brake": 1}

  def test_only_hard_braking_is_a_takeover(self):
    assert takeovers(self.brake(False, -2.).c.d) == 0
    assert takeovers(self.brake(False, -4.).c.d) == 1

  def test_hard_stop_by_openpilot_is_not_a_hard_brake(self):
    assert Drive().run(3, aEgo=-4.).counts() == {}

  def test_stalk_pull_to_steering_only_is_not_a_brake(self):
    assert Drive().run(2, press=Button.setCruise, enableLongControl=False).counts() == {}

  def test_gas_presses_close_together_are_one(self):
    d = Drive()
    for _ in range(3):
      d.run(1, gasPressed=True).run(1, gasPressed=False)
    assert d.counts() == {"gas": 1}
    assert takeovers(d.c.d) == 0

  def test_pedal_fault(self):
    assert Drive().run(1, enableLongControl=False, pedalAuthorityFailed=True).counts() == {"system": 1}


class TestDisengage:
  def test_cancel_mid_drive_counts_when_openpilot_is_back(self):
    d = Drive().cancel()
    assert d.counts() == {}
    assert d.run(10).engage().counts() == {"cancel": 1}

  def test_last_cancel_is_the_arrival(self):
    assert Drive().cancel().run(20).run(5, gearShifter=Gear.park).run(1, gearShifter=Gear.drive).engage().counts() == {}

  def test_cancel_and_a_long_way_by_hand_counts(self):
    assert Drive().cancel().run(MILE / 20 + 5).counts() == {"cancel": 1}

  def test_openpilot_dropping_out(self):
    assert Drive().run(1, enabled=False, lat_active=False).counts() == {"system": 1}

  def test_park_or_door_is_not_a_takeover(self):
    for kw in ({"gearShifter": Gear.park}, {"doorOpen": True}):
      assert Drive().run(1, engaged=False, enableLongControl=False, enabled=False, lat_active=False, **kw).counts() == {}

  def test_attention_alert(self):
    assert Drive().run(1, alert_level=1).run(1, alert_level=2).run(1, alert_level=3).run(1, alert_level=0).counts() == {"alerts": 1}


class TestTurns:
  def test_turn_alone(self):
    assert Drive().turn(90, 10).counts() == {"turn_clean": 1}
    assert Drive().turn(90, -10).counts() == {"turn_clean": 1}  # the other way

  def test_curves_are_not_turns(self):
    assert Drive().turn(90, 35, v=10.).counts() == {}  # a long bend in the road
    assert Drive().turn(25, 12).counts() == {}  # a kink
    assert Drive().turn(8, 60, v=15.).counts() == {}  # a lane change's worth

  def test_coop_push_keeps_the_turn(self):
    d = Drive().run(1, curvature=.1, vEgo=5.).run(1.5, steeringTorque=2., steeringPressed=True)
    d.run(1, steeringTorque=0., steeringPressed=False).run(2, curvature=0.)
    assert d.counts() == {"coop_steer": 1, "turn_assisted": 1}

  def test_short_wheel_grab_keeps_the_turn_long_one_takes_it(self):
    for held, outcome in ((.2, "turn_assisted"), (2.5, "turn_failed")):
      d = Drive().run(.5, curvature=.1, vEgo=5.).run(held, steeringTorque=5.)
      d.run(3.2 - held, steeringTorque=0.).run(2, curvature=0.)
      assert d.counts() == {"wheel": 1, outcome: 1}

  def test_cancelled_turn_failed(self):
    d = Drive().run(1, curvature=.1, vEgo=5.).cancel().run(1).run(2, curvature=0.)
    assert d.counts() == {"turn_failed": 1}

  def test_engaging_inside_a_turn_is_not_openpilots_turn(self):
    assert Drive(engaged=False).run(1, curvature=.1, vEgo=5.).engage().run(.2, curvature=0.).run(2).counts().get("turn_clean") is None


class TestLaneChange:
  def change(self, lane_prob, finish=True):
    d = Drive().run(1, lane_change=LaneChangeState.preLaneChange, lane_prob=.9)
    d.push(.5, 2.)  # the nudge that starts it
    d.run(3, lane_change=LaneChangeState.laneChangeStarting)
    if finish:
      d.run(1, lane_change=LaneChangeState.laneChangeFinishing, lane_prob=lane_prob)
    return d

  def test_completed_and_the_nudge_is_not_an_assist(self):
    assert self.change(.9).run(1, lane_change=LaneChangeState.off).counts() == {"lane_change": 1}

  def test_turning_off_the_road_with_the_blinker_is_not_one(self):
    assert self.change(.1).run(1, lane_change=LaneChangeState.off).counts() == {}

  def test_aborted(self):
    assert self.change(0, finish=False).run(1, lane_change=LaneChangeState.off).counts() == {"lane_change_aborted": 1}

  def test_armed_but_never_started_is_nothing(self):
    d = Drive().run(5, lane_change=LaneChangeState.preLaneChange, lane_prob=.9).run(1, lane_change=LaneChangeState.off)
    assert d.counts() == {}


def a_drive(miles=20., **kw):
  return {**DriveCounter().d, "m": miles * MILE, "m_self": .9 * miles * MILE, **kw}


class TestStore:
  def test_totals_grow_and_saving_twice_does_not_count_twice(self):
    stats = add_drive({"total": {}, "drives": []}, a_drive(wheel=2), "2026-12-18")
    again = a_drive(wheel=1, alerts=1)
    assert add_drive(stats, again, None) == add_drive(stats, again, None)
    stats = add_drive(stats, again, None)
    assert (stats["total"]["drives"], stats["total"]["wheel"], stats["total"]["attentive_drives"], len(stats["drives"])) == (2, 3, 1, 2)
    assert stats["total"]["longest_self"] == pytest.approx(18 * MILE, abs=.1)

  def test_short_move_counts_for_life_only(self):
    stats = add_drive({"total": {}, "drives": []}, a_drive(.1), None)
    assert stats["drives"] == [] and stats["total"]["m"] > 0 and "drives" not in stats["total"]

  def test_keeps_the_newest(self):
    stats = {"total": {}, "drives": []}
    for i in range(KEEP + 5):
      stats = add_drive(stats, a_drive(gas=i), None)
    assert len(stats["drives"]) == KEEP and stats["drives"][-1]["gas"] == KEEP + 4 and stats["total"]["drives"] == KEEP + 5

  def test_param_round_trip_and_junk(self):
    params = Params()
    assert load(params) == {"total": {}, "drives": []}
    stats = add_drive(load(params), a_drive(), "2026-12-18")
    params.put(PARAM, stats, block=True)
    assert load(params) == stats
    for junk in ([], {"total": 3}, {}):
      params.put(PARAM, junk, block=True)
      assert load(params) == {"total": {}, "drives": []}

  def test_no_location_and_not_in_the_logs(self):
    keys = {"day", "m", "m_self", "m_steer", "s", "s_self", "s_steer", "alerts", "turn_clean", "turn_assisted", "turn_failed",
            "lane_change", "lane_change_aborted", *TAKEOVERS, *ASSISTS}
    assert set(add_drive({"total": {}, "drives": []}, a_drive(), None)["drives"][0]) == keys
    line = next(ln for ln in (Path(drivestatsd.__file__).parents[2] / "common/params_keys.h").read_text().splitlines() if f'"{PARAM}"' in ln)
    assert "DONT_LOG" in line


class TestBadges:
  def test_earned_at_the_goal(self):
    assert earned({}) == 0
    for b in BADGES:
      for n, goal in enumerate(b.goals):
        short, there = {b.keys[0]: goal * b.unit * .999}, {b.keys[0]: goal * b.unit}
        assert (level(b, short), level(b, there)) == (n, n + 1)
        assert .99 < progress(b, short) < 1
      assert progress(b, there) == 1

  def test_count_names_the_next_goal(self):
    turns = next(b for b in BADGES if b.icon == "square_corners")
    assert count(turns, {"turn_clean": 3, "turn_assisted": 16}) == "19 of 25 turns, alone or together"
    assert count(turns, {"turn_clean": 25}) == "25 of 100 turns, alone or together"
    assert count(turns, {"turn_clean": 6000}) == "6,000 turns, alone or together"
    assert count(BADGES[1], {"m_self": 99.9 * MILE}) == "99 of 100 miles self-driven"
    assert count(BADGES[1], {"m_self": 140 * MILE}) == "100 miles self-driven"

  def test_taking_over_never_costs_a_badge(self):
    total = add_drive({"total": {}, "drives": []}, a_drive(), None)["total"]
    for k in TAKEOVERS:
      assert earned({**total, k: total[k] + 100}) >= earned(total)
