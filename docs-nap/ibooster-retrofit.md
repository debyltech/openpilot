# iBooster retrofit on a pre-AP Model S: research notes

Research from 2026-11-26 (SCRUM-253 follow-up). Nothing here has been tested on our car yet.

## The three connections

A pre-AP car has a vacuum booster with an electric vacuum pump. The AP1 cars replaced it with a Bosch iBooster
Gen1 (Tesla PN `1037123-00-A/-B`). The retrofit uses a small gateway ECU with three connections:

```
comma (panda bus 0) ── chassis CAN ── gateway ECU ── iBooster "YAW" CAN (private) ── iBooster
                           │                │
                           │                └─ analog vacuum-sensor spoof ──► pre-AP ESP (X106 pin 37)
                           └── iBooster "vehicle" CAN (public, 0x39D) is wired onto chassis CAN too
```

### 1. comma → gateway (chassis CAN, bus 0)

SGH's standalone kit and RetroPilot `ocelot/firmware/ibst` use IDs 0x20E/0x20F. Tinkla and NAP renumbered them
to 0x553/0x554, right after the pedal's 0x551/0x552. The layout is the same.

**`0x553 ECU_BrakeCommand`** (comma → gateway): 6 bytes, sent every 100 ms in Tinkla and NAP.

| bits | field | scaling |
|---|---|---|
| 0-7 | checksum | CRC8 SAE J1850: poly 0x1D, init 0xFF, xor 0xFF, over bytes 1-5 |
| 8-11 | counter | +1 mod 16 |
| 12-13 | mode | 0 = off, 1 = relative (ml/s), 2 = position (mm) |
| 16-31 | relative | 0.0078125 ml/s, offset −252; 0x7E00 (32256) = 0 |
| 32-43 | position | 0.015625 mm, offset −5; raw 320 = 0 mm |

In position mode the gateway runs a P loop on rod-position error → flow. Tinkla clipped commands to 15 mm. SGH
says the Bosch firmware caps autonomous travel at 17 mm (full stroke is about 40 mm). Asking for more than the
booster can deliver latches it into **no assist at all**, including no driver assist, until a power cycle.

**`0x554 ECU_BrakeStatus`** (gateway → comma): 5 bytes.

| bits | field |
|---|---|
| 0-7 | checksum (same CRC) |
| 8-11 | counter |
| 12-15 | status: 0 OK, 1 bad checksum, 2 send, 3 SCE, 4 startup, 5 timeout, 6 invalid mode, 7 counter |
| 16 | BrakeOK (iBooster ready and fluid level OK) |
| 17 | DriverBrakeApplied |
| 18 | BrakeApplied (driver, or rod past about 4 mm) |
| 20-31 | rod position, same scaling as the command |

**`0x39D IBST_status`** comes straight from the iBooster's public bus at 25 Hz. NAP's bench tool watches its
readiness field (7 = ready). The DBC is already in `opendbc/dbc/tesla_model3_party.dbc`.

### 2. gateway → iBooster ("YAW" CAN, private)

The gateway pretends to be the AP1 car's ESP. The pre-AP ESP doesn't know iBoosters exist, so it can't do this
itself. From `ocelot/firmware/ibst/main.c`, all frames are 8 bytes, with byte 0 = the same CRC8 and the low
nibble of byte 1 = the counter:

| ID | dir | rate | carries |
|---|---|---|---|
| 0x38B | → IBST | 50 Hz | p_est_max 250, vehicle speed (sent as 0), qualifiers, ignition |
| 0x38C | → IBST | 100 Hz | p_limit_external 120, **q_target_ext** flow (0x7E00 = 0), qf bit = "external request active" |
| 0x38D | → IBST | 100 Hz | p_target_driver 0, master-cylinder pressure 0 + qf |
| 0x38E | IBST → | 100 Hz | rod position (12-bit), status nibble: 0 init, 1 healthy, 2 fault (latched) |
| 0x38F | IBST → | 50 Hz | ibst_status (7 = ready), driver brake applied |

iBooster Gen1 pins (from pelosim's bench work): 1 = 12 V (40 A), 9 = GND, 20 = IGN, vehicle CAN 25 H / 16 L,
YAW CAN 18 H / 10 L. The SGH harness (V0.1, 8/8/22) adds **17 = 12 V constant (5 A fuse, 1.5 mm²)** and the pedal travel
sensor on 2/22/8/23 (sensor pins 1/2/3/4); see the cross-check appendix in the gateway spec. Neither bus is terminated inside the booster. A momentary drop of the pedal-travel sensor
also latches a no-assist fault until the next power cycle.

### 3. gateway → pre-AP ESP (analog, this is the "vacuum pump mock")

From the 2012 Model S wiring diagram (sheets 9.1 and 9.3), the stability control ECU (Bosch ESP, connector X106)
owns the vacuum system:

- **X106 pin 37 `PVacBoost`**: booster vacuum sensor X109 signal. Pin 5 `VRefVac` (5 V ref) and pin 10
  `AGndVac`.
- **X106 pin 3 `EVP`**: drives relay K12 in the front fuse box, which switches the vacuum pump (F73, 40 A).
- X106 pins 33/20 `Yaw_CAN` go to the IVD (yaw) sensor. **Don't** put the iBooster's YAW bus on it: that bus
  belongs to the ESP's own yaw sensor.

With the vacuum pump gone, the ESP still drives the pump relay and expects the sensor to respond. Tinkla's
"iBooster Virtual Sensor" (`BogGyver/panda` `board/ibooster_vacuum_sensor/main.c`, a comma-pedal-style board)
fakes it:

- **DAC** onto `PVacBoost`; the **ADC** watches the pump drive to tell whether the "compressor" is on (≥ 1800
  counts).
- Pump on → ramp up 0.2 V/s, clamped to 1.6-4.6 V.
- Brake pressed → jump to 2.0 V; brake released → drop to 1.6 V.
- Reads 0x20A (brake bits) and paces itself off ESP 0x145 (20 Hz).
- Reports `0x556 IVS_Status` (sensor V, pump V, brake, pump on, OK, counter, checksum). `0x555` is its command
  and bootloader ID.

SGH's pre-AP kit had the spoof built into its ECU. The author offered to open-source "the vacuum sensor spoof"
part on request.

## Things the car still expects

- **Brake lights.** The Brake On/Off switch (X107) feeds the DI, the gateway and the BCM. Autonomous iBooster
  braking needs brake lights. SGH's ECU has two relays that close on any braking. Wire them to the lamps only,
  not into the Brake On line: the DI and NAP treat Brake On as the driver braking, and it would disengage.
- **Fluid level.** The BCM's B1 fluid-level switch stays on the car's circuit. The iBooster reservoir switch
  goes to the gateway, which reports it through BrakeOK.
- **The DI doesn't care**: regen still comes from the pedal interceptor. iBooster is only for decel below the
  regen floor and for holding at a stop.
- **Radar is separate and already solved in NAP.** The panda's `tesla_preap_gtw_emulation` re-addresses
  chassis traffic onto bus 1 (0x108→0x109, 0x118→0x119, 0x0E→0x199, 0x115→0x129, 0x145→0x149, 0x308→0x209,
  0x405→0x2B9, 0x398→0x2D9/0x2A9) and synthesizes 0x169 and 0x1A9. A donor VIN is set in the NAP menu. See
  `scripts/nap/RADAR_TOOLS.md`.

## Where NAP's software is

The `nap-ibooster-dev` (+ `-c3`) branches by jjackbrandt (June-July 2026) are not merged into nap-dev:

- `IBoosterAllocator`: pedal first; the residual below `PEDAL_DI_MIN` becomes iBooster mm.
- A 0x553 builder.
- A panda safety gate **locked to 0 mm** (mode 0/2, raw 320 only) plus a bench flag.
- A "session 1" bench tool for the two SGH-retrofit cars (Ray's and pod's).
- Replay fixtures from Tinkla logs: max commanded 3.45 mm, max step about 1.1 mm per 100 ms.

In our fork `NAPiBoosterEnabled` exists but is locked off in the UI.

## Open questions before buying parts

1. **Gateway source.** SGH has stopped selling the kit and its site is suspended. The options:
   - ask SGH for an ECU or the spoof source;
   - build our own from `ocelot/firmware/ibst` plus Tinkla's IVS logic. Needs 2× CAN, a DAC and an ADC. The
     ESP32-C6 has two TWAI controllers but no DAC, so it would need the interceptor board's DAC.
2. What fault the ESP actually raises without the spoof, and how strict its plausibility check is (rise rate
   vs. EVP). A CAN capture plus a DTC read on our car would settle it.
3. The iBooster Gen1 part number and side: our car is LHD, so `1037123-00-A/B` with its reservoir and 26 mm
   M12x1 master cylinder.
4. The command rate the gateway's timeout expects: 10 Hz worked for Tinkla and NAP.

## Sources

- NAP: `NotAutopilot/opendbc` and `NotAutopilot/openpilot` branches `nap-ibooster-dev`,
  `docs-nap/ibooster-bench-session-1.md`.
- Tinkla: `BogGyver/panda` `board/ibooster_vacuum_sensor/main.c` and `board/safety/safety_tesla.h`;
  `BogGyver/opendbc` `tesla_can.dbc` (0x553-0x556); `BogGyver/openpilot` `selfdrive/car/tesla/teslacan.py`.
- RetroPilot `ocelot` `firmware/ibst/main.c` (the ESP impersonation on the YAW bus).
- SGH Innovations iBooster Standalone Kit user guide V0.2 (2023-04-20, Google Doc); archived product pages
  2022/2025 on web.archive.org.
- `pelosim/tesla-ibooster-can` (read-only RE of Gen1 1037123-00-B: pinout, 0x39D/0x38E/0x38F).
- openinverter wiki "Bosch iBooster" (part numbers, master cylinder, connectors).
- Tesla 2012 Model S LHD wiring diagram, sheets 9.1 (Stability and Anti-Lock Braking) and 9.3 (Brake Switch
  and Booster).
