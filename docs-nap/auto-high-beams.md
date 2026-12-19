# Auto high beams (SCRUM-285)

| Piece | Where |
|---|---|
| Rules (pure, tested) | `openpilot/selfdrive/highbeams/auto_high_beam.py` |
| Process, onroad, 10 Hz, CPU only | `highbeams/highbeamd.py` |
| Switching | `controlsd` (`CC.highBeam`) -> `carcontroller.py` (0x561, to the panda only) -> `tesla_preap.h` `preap_high_beams` |
| Light detector | the private add-on, `dbt_speedsign/lights.py`; without it there is no process and no setting |
| Setting | settings > driving > **auto high beams**, last item, on by default (`NAPAutoHighBeams`) |

## When

High beams are wanted after 3 s of all of these, and dropped as soon as one ends:
- in Drive, above 30 mph (they stay on down to 20)
- dark: the camera exposure, with a lower limit once dark, so our own high beams can't end it
- no more than 12 bright spots above the horizon (a lit street)
- no vehicle light in 2 of the last 3 pictures, and no lead car from the driving model
- the high-beam lever at rest

**No flashing.** A detection within 5 s of switching on doubles the next wait, up to 12 s. So a sign lit by our own beams can at worst
bring them on every 12 s, and a new flash never comes sooner than 3 s after the last.

## The lever

It is read from the car's own stalk message (`carState.highBeamStalkState`), never from the beam status, which our own request changes.
- **Pushed to high:** the driver has the lights. Auto steps aside until the lever is back at rest.
- **One pull** while auto has them on: low for 10 s.
- **Two pulls within 1 s:** auto off or on for this drive, with "Auto High Beams Off/On" on the screen. The next drive starts from the setting.

## Switching the lights: what the car does (parked test, 2026-12-18)

- `DAS_bodyControls` (0x3E9): the blinker request works, the beam decision is ignored, both ways.
- A copy of each real `STW_ACTN_RQ` (0x45) with only `HiBmLvr_Stat` set to 1 and a new counter and CRC turns them on, and they are
  off within 0.1 s of stopping. It must follow the real frame within a few ms; 50 ms late, they were off half the time.
- So the panda sends it, from its receive hook: openpilot's 100 Hz loop is too slow. Only with a request under 0.3 s old, in Drive,
  and with the high-beam and cruise levers at rest. Everything else in the copy is what the driver does. If openpilot stops, low beams.
- `BC_status` (0x30A) bit 3 is the real beam status.
