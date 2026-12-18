"""Badges, worked out from the lifetime totals: nothing to store, and an earned one stays earned (totals only grow).

They reward using openpilot well. None rewards not stepping in: no streaks, no "zero takeovers".
"""
from typing import NamedTuple

from openpilot.selfdrive.drivestats.counter import TAKEOVERS
from openpilot.selfdrive.drivestats.store import MILE


class Badge(NamedTuple):
  icon: str  # assets/icons_mici/badges/<icon>.png
  name: str
  how: str
  keys: tuple[str, ...]  # summed from the totals
  goal: float


BADGES = (
  Badge("shakedown", "shakedown run", "1 mile self-driven", ("m_self",), MILE),
  Badge("broken_in", "broken in", "100 miles self-driven", ("m_self",), 100 * MILE),
  Badge("first_service", "first service", "1,000 miles self-driven", ("m_self",), 1000 * MILE),
  Badge("full_charge", "full charge", "50 self-driven miles in one drive", ("longest_self",), 50 * MILE),
  Badge("square_corners", "square corners", "25 turns, alone or together", ("turn_clean", "turn_assisted"), 25),
  Badge("clean_merge", "clean merge", "25 lane changes", ("lane_change",), 25),
  Badge("four_hands", "four hands", "steer together 50 times", ("coop_steer",), 50),
  Badge("light_foot", "light foot", "25 co-op brakes", ("coop_brake",), 25),
  Badge("eyes_up", "eyes up", "10 self-driven miles in a drive, no attention alert", ("attentive_drives",), 1),
  Badge("good_call", "good call", "take over 10 times", TAKEOVERS, 10),
)


def progress(badge: Badge, total: dict) -> float:
  """0 to 1; 1 is earned."""
  return min(sum(total.get(k, 0) for k in badge.keys) / badge.goal, 1.)


def earned(total: dict) -> int:
  return sum(progress(b, total) >= 1 for b in BADGES)
