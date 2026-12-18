# Drive statistics and badges

Settings > **drive stats** shows the last drive, lifetime totals and badges. It is for fun: it only listens, and nothing in
the car depends on it. Everything stays on the device, nothing is uploaded, and no location or time of day is stored.

| Piece | Where |
|---|---|
| Counting rules (pure, tested) | `openpilot/selfdrive/drivestats/counter.py` |
| Lifetime totals, the last 50 drives | `drivestats/store.py`, param `NAPDriveStats` (JSON, kept out of the logs) |
| Badges | `drivestats/badges.py`, art in `selfdrive/assets/icons_mici/badges/` |
| Process, onroad only | `drivestats/drivestatsd.py` |
| Screens (comma 4 only) | `selfdrive/ui/mici/layouts/settings/drive_stats.py` |
| The same rules over logs | `scripts/nap/replay_drive_stats.py [-v] <drives>/<route> ...` |

`drivestatsd` reads `carState` (every message) and the latest `modelV2`, `selfdriveState`, `carControl`, `controlsState` and
`driverMonitoringState`. It publishes nothing, and `selfdrived` ignores it, so a crash never blocks or drops engagement.
It saves every minute, on entering Park and at the end: a power cut loses at most a minute.

The thresholds come from 22 logged drives (114 miles) of one car: a pre-AP Model S with the pedal and flexible co-op steering.

## The headline: self-driven

The share of the **distance** in Drive with openpilot on both the wheel and the speed. Distance, because a red light would
otherwise count for as much as a mile of road; the share of time is stored too and runs 5 to 24 points lower.

- Left out: Park, reverse, standing still.
- **Steering only** is shown next to it, not added to it: long control off, the driver on the gas, or after a foot brake.
- Driver holding the wheel (below): by hand, for as long as it is held.
- Speed only does not exist on this car.
- Shown rounded down, so 100% means all of it.

## Takeovers and assists

A takeover is the driver taking the car away from openpilot. An assist is the two driving together; assists are counted apart.

| Takeover | Rule |
|---|---|
| took wheel | 3.5 Nm or more while openpilot steers, until under 1 Nm for 0.5 s. Grabs within 5 s are one. |
| steer cancel | The push switched openpilot off (strict co-op steering). |
| hard brake | A foot-brake press that reaches -3.5 m/s² within 4 s, or during a co-op brake. |
| stalk cancel | Only if openpilot is engaged again, or the drive goes on by hand for over a mile. Before parking it is the arrival. |
| dropped out | openpilot disengaged by itself, or the pedal failed. |

| Assist | Rule |
|---|---|
| co-steer | Hand on the wheel over 1 Nm for 0.3 s, below "took wheel". Pushes within 2 s are one; the lane change nudge is not one. |
| co-brake | A foot brake while openpilot was already slowing; it takes the speed back by itself. |
| brake | Any other press that isn't a hard brake. |
| gas | Gas while openpilot has the speed. Presses within 2 s are one. |

- **3.5 Nm:** in 23 logged grabs where the rack let go, torque peaked at 3.7 to 9.6 Nm. Of 14 pushes it held, 13 stayed at or
  under 3.3 and one reached 3.8. carState doesn't publish the rack's own pause, so torque stands in for it.
- **-3.5 m/s²:** 6 of 36 logged presses reach it. The rest are easing off for a light or a car ahead.
- Parking, opening the door or leaving Drive is not a takeover.

## Turns

A turn is openpilot's if it was steering on the way in. It needs 45 degrees of heading and a radius of 25 m or less at its
tightest: logged junctions are 6 to 23 m, curves in the road 29 m and wider. Roundabouts count as turns.

| | |
|---|---|
| alone | Less than 0.5 s of hand on the wheel. |
| together | Finished with co-op steering, or a short grab. |
| by you | openpilot was off at some point, or the driver held the wheel for more than half of the turn. |

"Turns made" is alone plus together.

## Lane changes

openpilot's own lane change state machine, from blinker and nudge to the end. Counted when it finishes with openpilot steering
and both lines of the new lane seen; **aborted** when it stops before that. With no marked lane at the end it was a blinker on
the way into a turn, and nothing is counted.

## Badges

Worked out from the lifetime totals, so there is nothing to store, and an earned badge stays earned. None rewards not
stepping in (no streaks, no "zero takeovers"), and taking over earns one.

| Badge | For | Levels at |
|---|---|---|
| shakedown run, broken in, first service, well worn, high miler, long hauler | miles self-driven | 1, 100, 1,000, 5,000, 10,000, 25,000 (a badge each) |
| full charge | self-driven miles in one drive | 50; no levels, so it never pays to skip a rest stop |
| square corners | turns, alone or together | 25, 100, 500, 1,000, 5,000 |
| clean merge | lane changes | 25, 100, 500, 1,000, 5,000 |
| four hands | co-steers | 50, 250, 1,000, 5,000, 10,000 |
| light foot | co-brakes | 25, 100, 500, 1,000, 5,000 |
| eyes up | drives with 10 or more self-driven miles and no attention alert | 1, 10, 50, 100, 500 |
| good call | takeovers | 10, 50, 100, 500, 1,000 |

## Known limits

- The logged drives hold one finished and two aborted lane changes, and no strict-mode steer cancel or drop-out. Those rules
  are covered by tests with made-up data only.
- This car's `carState` hides the foot brake (`brakePressed` is always false). A press shows up only by what it switches off,
  so one while openpilot isn't on the speed is missed. Without the pedal interceptor, brake and stock cruise drops aren't seen.
- A drive is one ignition cycle. Under a quarter mile it adds to the lifetime distance but isn't listed as a drive.
