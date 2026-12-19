from itertools import pairwise

from openpilot.common.constants import CV
from openpilot.selfdrive.highbeams.auto_high_beam import CLEAR, HIGH, PULL, PULL_HOLD, REST, AutoHighBeam

NIGHT = {"mph": 50, "drive": True, "exposure": 13., "lights": 3, "vehicle": 0.}


class Road:
  def __init__(self):
    self.a, self.t, self.log = AutoHighBeam(), 100., []

  def run(self, secs, lever=REST, **kw):
    s = NIGHT | kw
    for _ in range(round(secs * 10)):
      self.t += .1
      self.a.stalk(self.t, lever)
      self.log.append(self.a.update(self.t, s["mph"] * CV.MPH_TO_MS, s["drive"], s["exposure"], s["lights"], s["vehicle"]))
    return self.log[-1]


def lit():
  r = Road()
  assert r.run(CLEAR + 1)
  return r


def test_on_after_a_clear_dark_stretch_only():
  r = Road()
  assert not r.run(1)
  assert r.run(CLEAR)


def test_off_at_once_for_a_vehicle():
  r = lit()
  assert r.run(.1, vehicle=.9)        # one look isn't enough
  assert not r.run(.1, vehicle=.9)


def test_day_town_stopped_and_park_stay_low():
  for kw in ({"exposure": 1.}, {"lights": 20}, {"mph": 0}, {"drive": False}):
    r = Road()
    r.run(30, **kw)
    assert not any(r.log), kw
    r = lit()
    assert not r.run(1, **kw), kw


def test_any_speed():
  assert Road().run(CLEAR + 1, mph=2)


def test_our_own_beams_brightening_the_road_do_not_switch_them_off():
  assert lit().run(5, exposure=8.)


def test_drivers_own_high_beams_are_left_alone():
  r = Road()
  r.run(30, lever=HIGH)
  assert not any(r.log)
  assert r.run(CLEAR + 1)             # lever back at rest: ours again
  assert not r.run(.1, lever=HIGH)    # and stepping aside is immediate


def test_one_pull_dims_and_holds():
  r = lit()
  assert not r.run(.1, lever=PULL)
  n = len(r.log)
  r.run(PULL_HOLD - 1)
  assert not any(r.log[n:])
  assert r.a.enabled and r.run(CLEAR + 2)


def test_a_long_pull_is_one_pull():
  r = lit()
  r.run(3, lever=PULL)
  assert r.a.enabled


def double_pull(r):
  for lever in (PULL, REST, PULL, REST):
    r.run(.2, lever=lever)


def test_double_pull_switches_it_off_and_on():
  r = lit()
  double_pull(r)
  assert not r.a.enabled and not r.run(60)
  double_pull(r)
  assert r.a.enabled and r.run(CLEAR + 1)


def test_two_slow_pulls_are_not_a_double_pull():
  r = lit()
  for _ in range(2):
    r.run(.2, lever=PULL)
    r.run(2)
  assert r.a.enabled


def test_a_sign_lit_by_our_beams_cannot_make_them_flash():
  # the worst case: whatever our high beams light up looks like a vehicle, and is gone with low beams
  r = Road()
  for _ in range(1200):
    r.run(.1, vehicle=.9 if r.a.request else 0.)
  starts = [i for i in range(1, len(r.log)) if r.log[i] and not r.log[i - 1]]
  gaps = [(b - a) / 10 for a, b in pairwise(starts)]
  assert min(gaps) > CLEAR and min(gaps[3:]) > 6, gaps
