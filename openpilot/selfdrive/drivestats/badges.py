"""Badges, worked out from the lifetime totals: nothing to store, and an earned one stays earned (totals only grow).

They reward using openpilot well. None rewards not stepping in: no streaks, no "zero takeovers".
"""
from typing import NamedTuple

from openpilot.selfdrive.drivestats.counter import TAKEOVERS
from openpilot.selfdrive.drivestats.store import MILE


class Badge(NamedTuple):
  icon: str  # assets/icons_mici/badges/<icon>.png
  name: str
  what: str  # follows "19 of 25"
  keys: tuple[str, ...]  # summed from the totals
  goals: tuple[int, ...]  # each one reached is a level
  unit: float = 1.


BADGES = (
  Badge("shakedown", "shakedown run", "mile self-driven", ("m_self",), (1,), MILE),
  Badge("broken_in", "broken in", "miles self-driven", ("m_self",), (100,), MILE),
  Badge("first_service", "first service", "miles self-driven", ("m_self",), (1000,), MILE),
  Badge("well_worn", "well worn", "miles self-driven", ("m_self",), (5000,), MILE),
  Badge("high_miler", "high miler", "miles self-driven", ("m_self",), (10000,), MILE),
  Badge("long_hauler", "long hauler", "miles self-driven", ("m_self",), (25000,), MILE),
  Badge("full_charge", "full charge", "miles self-driven in one drive", ("longest_self",), (50,), MILE),  # no levels: rest stops matter more
  Badge("square_corners", "square corners", "turns, alone or together", ("turn_clean", "turn_assisted"), (25, 100, 500, 1000, 5000)),
  Badge("clean_merge", "clean merge", "lane changes", ("lane_change",), (25, 100, 500, 1000, 5000)),
  Badge("four_hands", "four hands", "times steered together", ("coop_steer",), (50, 250, 1000, 5000, 10000)),
  Badge("light_foot", "light foot", "co-op brakes", ("coop_brake",), (25, 100, 500, 1000, 5000)),
  Badge("eyes_up", "eyes up", "long drives, no attention alert", ("attentive_drives",), (1, 10, 50, 100, 500)),
  Badge("good_call", "good call", "takeovers", TAKEOVERS, (10, 50, 100, 500, 1000)),
)


def have(badge: Badge, total: dict) -> float:
  return sum(total.get(k, 0) for k in badge.keys) / badge.unit


def level(badge: Badge, total: dict) -> int:
  """How many goals are reached; 1 is earned."""
  return sum(have(badge, total) >= goal for goal in badge.goals)


def progress(badge: Badge, total: dict) -> float:
  """0 to 1 of the next goal; 1 once there is none left."""
  n = level(badge, total)
  return 1. if n == len(badge.goals) else have(badge, total) / badge.goals[n]


def count(badge: Badge, total: dict) -> str:
  """"19 of 25 turns". With no goal left: just how many, or the milestone if it was the only one."""
  n = level(badge, total)
  if n < len(badge.goals):
    return f"{int(have(badge, total)):,} of {badge.goals[n]:,} {badge.what}"
  return f"{badge.goals[0] if n == 1 else int(have(badge, total)):,} {badge.what}"


def earned(total: dict) -> int:
  return sum(level(b, total) > 0 for b in BADGES)
