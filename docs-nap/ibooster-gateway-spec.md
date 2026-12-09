# iBooster gateway: spec v0.2 (draft)

The de Byl replacement for the discontinued SGH Innovations pre-AP iBooster ECU. Background, sources and the
CAN tables are in [ibooster-retrofit.md](ibooster-retrofit.md). Nothing here has been built or bench-tested
yet.

- v0.1 (2026-11-26): targeted the VI-CAN-OBD2 board.
- **v0.2 (2026-11-26): targets the dedicated dual-STM32 board**
  `~/src/debyltech/kicad/kicad-preap-ibooster` (SCRUM-255; its `CLAUDE.md` is the board brief).
  The protocol, behaviour, safety rules and phases are unchanged. What changed: §2 (hardware), §4.4 (IGN is
  sequenced in hardware and can't be turned off), §5 (ratiometric output, relay disconnect, no fake fallback), §7 (dual-MCU
  rules) and §8 (phase-0 logging over CAN).

## 1. Job

On a 2012 pre-AP Model S with a Bosch iBooster Gen1 (`1037123-00-A/B`, LHD) in place of the vacuum booster,
the gateway does three things:

1. **comma ⇄ gateway.** It takes `0x553 ECU_BrakeCommand` from the comma on chassis CAN (panda bus 0) and
   reports `0x554 ECU_BrakeStatus`. On radio kits the same frames travel over BLE and reach the comma on
   **bus 2** (§3 "Wired or radio path"). The layout is byte-for-byte Tinkla/NAP, so NAP's `nap-ibooster-dev` code,
   safety gate and bench tool work unchanged.
2. **ESP impersonation on the iBooster's private YAW bus.** It sends `0x38B/0x38C/0x38D` and reads
   `0x38E/0x38F`, converting a rod-position request into the flow request the booster understands.
3. **Vacuum spoof for the car's own ESP.** The ESP (X106) still drives the vacuum pump relay and reads the
   booster vacuum sensor. The gateway watches the pump command and synthesizes a believable `PVacBoost`
   voltage, so the ESP never flags the booster or tries to compensate for low vacuum.

Out of scope: steering, EPAS, the pedal interceptor, radar, and any other module. Brake-fluid level stays on
the car's BCM circuit (the iBooster reservoir's switch is wired into it), so the gateway doesn't need it. The
board has a spare 12 V input if we change our minds.

## 2. Hardware: the dedicated dual-STM32 gateway board

Full design: `kicad-preap-ibooster/CLAUDE.md`. It follows the shared `kicad/dual-mcu-core.md`. The
board is **frunk-mounted** near the iBooster in a sealed IP67 enclosure with two TE Deutsch DTM13-12 headers
(A key = vehicle, B key = iBooster). In short:

| Need | Board resource | Use |
|---|---|---|
| two MCUs | 2× **STM32H523RET6** (2× FDCAN each), same firmware image, role from a strap pin | **primary** computes and actuates; **monitor** checks independently and can cut off |
| comma side CAN | one TCAN337G per MCU on chassis CAN (bus 0), S pin per MCU, termination parked when wired | both decode `0x553`; only the primary sends `0x554` |
| radio link | ESP32-C6-MINI-1 (BLE only) to the cabin wireless unit (`kicad-preap-central`, on the OBD-C breakout's J11, comma bus 2 for this tunnel); module UART → both MCUs | replaces the firewall run; §3 "Wired or radio path" |
| iBooster YAW CAN | primary transceiver (TX + RX) + monitor transceiver (RX only, permanently silent), 120 Ω on board + 120 Ω at the booster | ESP impersonation; the monitor sees the same 0x38E/F |
| cut-off | primary YAW transceiver S pin = silent unless **both** MCUs' dynamic enables are up | silent bus → the booster assists standalone |
| pump command sense | `PUMP_CMD` divider → ADC on both MCUs | read at the old vacuum pump's 2-pin plug, pin 1 (K12 output): **12 V = pump commanded**. K12 stays fitted |
| real sensor | `PVAC_FROM_SENSOR` divider → ADC on both | phase 0/1 capture |
| ESP reference | `VREF_VAC` divider → ADC on both; it also **powers** the spoof output stage | ratiometric output, physical clamp |
| spoofed sensor | PWM → LVC1T45 (B side on VREF_VAC) → 2-pole RC → TLV9001 follower on VREF_VAC → relay K1 NO | into X106 pin 37 `PVacBoost` |
| spoof disconnect | relay K1 NC = real sensor (phase 0/1), open after the swap; coil needs **both** enables | dead or cut-off gateway → ESP sees the real sensor (phase 0/1) or raises its own fault (after the swap) |
| driver brake switch (optional) | `BRAKE_SW_SENSE` → GPIO on both MCUs | a CAN-independent driver-override input. The brake switch is in the cabin, so plug-and-play kits leave it unconnected and rely on `0x38F` (plus `0x20A` on wired kits) |

**Power.**
- Gateway and iBooster IGN (pin 20): one add-a-fuse IGN tap (SGH used F4 "ACC Power"), Y'd in the harness.
  One leg goes to the gateway, one straight to the booster. The board does not switch the booster's IGN.
- iBooster power is harness-only and made up by us, with no fuse-box surgery:
  - pin 1, 12 V main: **40 A**, 4 mm²;
  - pin 17, 12 V constant logic: **5 A**, 1.5 mm². This feed was missing from v0.1;
  - both from one battery ring (SGH: F85 / X512) through sealed inline fuse holders;
  - pin 9, GND: 4 mm² to a body ring.
- K12 stays fitted (the ESP's EVP coil load). Its output on the old pump plug is the gateway's pump-command
  input.

Firmware repo: `stm32/stm32-hal-ibooster-gateway` (STM32 HAL). It keeps the interceptor's conventions: a
pure-C core with host tests, one 1 kHz control task, an IWDG at 50 ms, no floats. The board brief §10 lists
what the firmware needs from the hardware.

## 3. comma ⇄ gateway (chassis CAN, bus 0)

The bit layouts are in the research note. Behaviour:

- **`0x553` in.** Expected every 100 ms. Validated by:
  - DLC 6;
  - CRC8 J1850 (poly 0x1D, init 0xFF, xor 0xFF over bytes 1-5);
  - the counter = previous + 1.

  Modes:
  - **0** = off;
  - **2** = position, the only mode the gateway honours;
  - **1** (relative) is rejected with status `INVALID` (6), so nobody can back-drive the rod with raw flow.

  Both MCUs decode it independently.
- **Timeout = 250 ms** with no valid frame: drop the request to zero (§4.3) and latch `TIMEOUT`. Unlike SGH, we
  don't hold the last value.
- **`0x554` out** (primary only), 5 bytes, same layout. **50 Hz on the wired path.** The radio path sends at least
  10 Hz plus on-change frames (see "Radio air protocol"), so any consumer timeout on `0x554` must be at least
  250 ms. NAP's `nap-ibooster-dev` doesn't rate-check `0x554` yet.
  - `BrakeOK` = YAW link healthy, iBooster status = ready (7), no latched gateway fault, monitor agrees and
    the boot proof test passed;
  - `DriverBrakeApplied` = from `0x38F`, or `BRAKE_SW_SENSE`;
  - `BrakeApplied` = driver braking or rod > 4 mm;
  - the status nibble holds the codes below; byte 4's high nibble holds YAW-side faults (as in ocelot).

| status | meaning | clears on |
|---|---|---|
| 0 | OK | n/a |
| 1 | bad checksum on 0x553 | next good frame |
| 4 | startup (every boot starts here) | enable cycle |
| 5 | 0x553 timeout | enable cycle |
| 6 | invalid mode or out-of-range request | enable cycle |
| 7 | counter skip | enable cycle |
| 8 | driver override latched | enable cycle |
| 9 | iBooster not ready or faulted (`0x38F` ≠ 7, `0x38E` status = 2) | iBooster ready again, then an enable cycle |
| 10 | YAW bus lost (no 0x38E for 50 ms) or bus-off | link back, then an enable cycle |
| 11 | **new in v0.2:** monitor cut-off (monitor enable down, monitor heartbeat lost, or proof test failed) | monitor agrees again, then an enable cycle |

**Enable cycle** works like the pedal interceptor: every latched fault holds until the gateway sees valid
mode-0 frames for 200 ms with no driver braking. NAP already sends mode 0 while disengaged, so this clears
itself between engagements.

### Wired or radio path

Both paths can be fitted: wired chassis CAN on J1-A4/A5 (comma bus 0), and the ESP32-C6 BLE link to the cabin
wireless unit. **Exactly one path is active.**

- **The radio path uses comma bus 2, not bus 0** (OBD-C decision, 2026-11-26). The wireless unit plugs into
  the breakout's J11, which carries CAN1 (radar) and CAN2 (pedal bus) only. Its CAN2 termination stays off;
  the breakout and the pedal terminate that bus. No ID clash: the pedal uses `0x551`/`0x552`.
- **NAP consequence:** on radio kits the comma sends `0x553` and reads `0x554`/`0x39D` on **bus 2**; on wired
  kits, on bus 0. That needs a per-install bus choice in opendbc and panda safety (TX whitelist and RX
  checks), like the existing `ENABLE_PEDAL` flag.
- **Central allowlists** (`kicad/ble-link.md`): on bus 2 the central receives `0x553` only, sends `0x554`/`0x39D`
  only while the path flag says radio, and never touches the pedal's `0x551`/`0x552`. It only relays frames the
  panda already put on the bus; it never creates commands.

- **Wired wins.** If the gateway has seen a valid comma `0x553` (DLC, CRC, counter) on wired chassis CAN in the
  last 500 ms, the wired path is active.
  - The gateway tells the wireless unit "wired active" over the radio.
  - The unit then must not put `0x554` on bus 2, so the comma never sees it on two buses.
- **Otherwise the radio path is active.**
  - The wireless unit relays the comma's `0x553` to the gateway.
  - It relays the gateway's `0x554` onto bus 2.
- **Tunnel the frames unchanged**, the comma's CRC8 and counter included, so the existing checks are end to
  end. The radio layer adds its own authentication and encryption (MIC, sequence and per-connection nonces; `kicad/ble-link.md`) on top. A frame
  that fails radio authentication is dropped, never repaired.
- **The iBooster's `0x39D`** is also tunnelled in radio mode (onto bus 2), because NAP reads it. On a radio-only
  install the booster's vehicle CAN only reaches the gateway's local stub.
- **Switching paths:** both MCUs apply the same rule, each one to its own inputs. A switch is a fault-free
  event only while the request is mode 0. A path switch during an active request drops to zero and latches
  `TIMEOUT`, exactly as a gap would.
- Link loss on either path is the normal 250 ms `0x553` timeout: latch `TIMEOUT`, ramp to 0 at the slew limit
  (about 0.3 s from the 3.5 mm soft cap, at most 1.4 s from 15 mm), then standalone assist. IGN is harness-only,
  so the driver's pedal always works. This holds mid-stop too.
- **NAP requirement (new, both paths):** `0x554` more than 250 ms old while the iBooster is in use → immediate
  critical takeover alert and longitudinal disengage. `nap-ibooster-dev` has no `0x554` rate check today.

### Radio air protocol (gateway ⇄ wireless unit, ESP32-C6, BLE)

**The shared BLE design is `~/src/debyltech/kicad/ble-link.md`** (oversight, 2026-11-27): topology, bonding,
framing, nonces, PHY, intervals, the combined airtime budget, the latency target and the failure table. It is not
restated here. What it means for this gateway:

- **Own radio.** The gateway keeps its own ESP32-C6 as a peripheral (link B) of the cabin central, beside the
  radar node (link R). It is not bridged through the radar node.
- **Link B:** 7.5 ms, latency 0, supervision 100 ms. R is exactly 15 ms (2× B). If the two don't fit, the radar
  yields first, never B. PHY is 1M, 2M or Coded S2, picked by the car test; S8 is out.
- **Airtime** (both links, Coded S2): B about 15-17 %, R about 20-23 %, about 40 % in total. This replaces the
  earlier figures.
- **Car-test target:** each `0x553` (10 Hz) arrives within **30 ms at the 99.9th percentile**, and no gap of
  250 ms or more in an hour, with both links running. The test also checks that the C6 controller interleaves B
  and R without anchor collisions.
- **The MIC is checked by both STM32s, not by the gateway's C6.** The C6 and its UART are outside the safety
  boundary; the C6 is a transparent pipe.
  - Each STM32 holds link B's MIC key.
  - The primary makes the gateway's 8 B connect nonce (H523 RNG) and signs the downlink.
  - The monitor can't hear the primary's TX to the C6. It learns the gateway nonce over the heartbeat UART and
    checks that it matches the central's echo of it in the central's first message.
- **Sequence numbers reset on every connection** (nonces in the MIC), with no flash high-water mark. Each is a
  32-bit counter with only its low 2 B on air; the MIC covers all 32 bits and a receiver accepts only a higher one.

**Payload** (GATT notifications or an L2CAP CoC; firmware choice), in the shared framing of `ble-link.md`
(type/flags with the path flag, sequence, MIC):

| Direction | Payload | Rate |
|---|---|---|
| uplink, unit → gateway | the comma's `0x553` frame, raw (6 B) | one message per comma frame (10 Hz) |
| downlink, gateway → unit | one fresh `0x554` (5 B) + the latest raw `0x39D` (8 B) + path flag | **20 Hz baseline**, plus on-change |

- **On-change:** a change to any `0x554` bit (status nibble, BrakeOK, DriverBrakeApplied, BrakeApplied) is sent
  at the next connection event, carrying a **new** `0x554` (new counter). Capped at 50 Hz total.
- The unit sits on bus 2 and cannot see `0x20A` (chassis bus). Over radio, the spoof model (§5) and
  driver-override detection use the iBooster's own `0x38F`, plus `BRAKE_SW_SENSE` if fitted. If that turns
  out not to be enough, the comma could copy the `0x20A` driver-brake bit onto bus 2 (open question 12).

**Counters never repeat on the comma's bus.**
- The gateway's `0x554` counter has one source. Each `0x554` goes out on **exactly one** path, wired or radio,
  never both, including during a path switch.
- The unit emits each received `0x554` **once**, on receipt, and never re-emits.
- It emits a tunnelled `0x39D` only when the booster's own counter differs from the last one it emitted. Skipped
  counters are fine; repeats never happen.

**Freshness and the unit's S pin.**
- The unit holds its CAN2 transceiver silent (S high, its default). It drives S low only while its **last
  authenticated downlink with path flag = radio is ≤ 250 ms old**.
- Past 250 ms, on a path flag = wired, or on a disconnect, it goes silent again.
- 250 ms matches the gateway's own `0x553` timeout. The unit relays uplink `0x553` regardless; the gateway
  arbitrates.

## 4. ESP impersonation (YAW bus)

### 4.1 Frames out (copied from `ocelot/firmware/ibst`, the only known working reference)

| ID | rate | contents |
|---|---|---|
| 0x38B | 50 Hz | `p_est_max` 250, qualifier 1, vehicle speed **0**, `VEHICLE_QF` 1, ignition bit 0 |
| 0x38C | 100 Hz | `p_limit_external` 120 (×2), `q_target_ext` (0x7E00 = zero flow), `q_target_ext_qf` |
| 0x38D | 100 Hz | `p_target_driver` 0, `P_MC` 0 with QF 1 |

Each frame carries the CRC8 in byte 0 and the counter in the low nibble of byte 1. Speed and ignition stay
exactly as ocelot sends them until the bench says otherwise (open question 3). The bitrate is 500 kbit/s, as
in ocelot; confirm it on the bench.

### 4.2 Frames in

- `0x38E` (100 Hz): rod position, 12-bit; status nibble 0 = init, 1 = OK, 2 = fault.
- `0x38F` (50 Hz): `ibst_status` (7 = ready), driver brake bit.

Each needs a CRC and a counter check; 50 ms of silence means the link is lost. The monitor receives both on
its own transceiver.

### 4.3 Position loop

- The **P loop is ocelot's**: `q = 0x7E00 + 2 × (target − rod)`, clamped to 0x6A00..0x9200 (±40 ml/s).
- **Target limits:**
  - **hard cap 15 mm** (Tinkla's; Bosch's own limit is 17 mm, and going over it latches the booster with no
    assist at all);
  - a **soft cap that is a build constant**, starting at 3.5 mm (NAP's replay max), raised only from bench
    data;
  - **slew limit 1.1 mm per 100 ms**.
- **No back-drive.** With the rod at rest, or above target, the flow never goes below 0x7E00 minus a small
  margin. That is enough to retract; we never pull the rod past its rest position.
- **Release** = ramp the target to 0 at the slew limit, then clear `q_target_ext_qf`. This is used for:
  - mode 0;
  - any latched fault;
  - a timeout;
  - driver braking. Driver braking releases **immediately** rather than ramping: the iBooster hands authority
    to the driver anyway.
- **Monitor envelope.** The monitor applies the same limits to what it sees and drops its YAW enable if any
  of them is broken:
  - the decoded 0x553 target;
  - the primary's 0x38C request;
  - the rod position in 0x38E.

  The limits are: soft cap + margin, slew + margin, no back-drive, zero flow within one step of mode 0,
  driver braking or a timeout.

### 4.4 Startup order and IGN

ocelot notes the iBooster must see YAW traffic **before** its IGN comes up, or it starts in diagnostic mode
(status 4). SGH's harness fed the booster IGN and its ECU from the **same fuse tap with no switch**, and it
worked. The gateway boots faster than the booster, so the order holds without hardware. Losing IGN while
driving removes **all** assist, so IGN stays out of the gateway entirely.

1. The IGN tap powers the gateway and the booster together.
2. Both MCUs bring their YAW enables up, and the primary sends all three frames with `qf` = 0, within 50 ms of
   reset.
3. It waits for `0x38F` = 7, runs the boot proof test (§7 rule 8), then reports `BrakeOK`.

Phase 2 still checks the order (open question 4). A booster that boots in diagnostic mode is a firmware
problem to solve, not a reason to put the gateway back in the IGN path.

## 5. Vacuum spoof (analog to the ESP)

**The stock sensor.** X109 `BrakeVacPress` is 3-wire: `VRefVac` 5 V, signal, `AGndVac`. It is an **active
ratiometric voltage-output pressure sensor**, not a resistance. Tesla `6008122-00-A` is listed as a Bosch part;
Bosch's booster-vacuum sensors (PS-x family) are piezoresistive with a ratiometric 5 V output. No datasheet was
found, so phase 0 measures the curve.

**Wiring.**
- **No wire cutting.**
  - After the swap the vacuum booster leaves, and its sensor with it. The harness plugs straight into the car's
    X109 plug, as SGH did with Molex 34091-0004.
  - Per SGH: cavity 1 = signal (to `PVAC_TO_ESP`, relay K1 COM), cavity 2 = `AGndVac`. Cavity 3 was unused by
    SGH; we take `VRefVac` from it. Confirm on the 2012 diagram.
- Phase 0/1 uses a plug-through Y at X109 (car plug ⇄ sensor), so the sensor side goes to
  `PVAC_FROM_SENSOR` (relay K1 NC, and the logger input).
- `AGndVac` ties to board ground through 100 Ω. SGH tied it to its ECU ground directly.
- Relay K12 **stays fitted**, so the ESP's EVP output still sees its coil load and doesn't log an open-circuit
  fault. Its switched output appears on the old pump's 2-pin plug, which the harness mates (Yazaki
  7283-5596-10 per SGH) as the gateway's pump-command input.

**Output.**
- The gateway sets a PWM duty. The output stage is powered from `VRefVac`, so the voltage on X106-37 is
  duty × `VRefVac`: ratiometric in hardware.
- It is physically unable to exceed `VRefVac`. Nothing injects current into the ESP's reference.
- With the board unpowered, the stage isolates.

**Model: SGH's `ivs.cpp` as the starting point**, retuned with our car's own numbers from phase 0. SGH's is the
kit-proven version on a pre-AP ESP; Tinkla's IVS (1.6-4.6 V, +0.2 V/s) is the cross-check. Both settle where
the ESP stops its pump. SGH's 16-bit DAC counts are converted to volts below with the ×2.1 stage implied by
its own comments (16500 = "1.7 V").

| Element | SGH value | Volts (approx.) | Ratio of 5.0 V |
|---|---|---|---|
| floor | 16500 | 1.74 V | 0.35 |
| ceiling | 24500 | 2.59 V | 0.52 |
| ceiling while braking | 24000 | 2.54 V | 0.51 |
| step on brake press | −5500 | −0.58 V | −0.12 |
| step on brake release | −6000 | −0.63 V | −0.13 |
| rise per tick while the pump is commanded | +20 | +2.1 mV | |
| leak per tick (released / braking) | −1 / −5 | −0.1 / −0.5 mV | |

- **Pump commanded** (`PUMP_CMD` high; SGH read K12 coil pin 85, active-low) → rise per tick, up to the
  ceiling.
  - SGH's note: a 2.2 V cap kept the pump running for ever, so they moved it to 2.6 V. **The ESP's pump-off
    threshold is between 2.2 and 2.6 V.** The ceiling must sit above it, or the ESP never stops the pump.
  - The ESP's pump logic stays in the loop, so the pump-command input is needed in production.
- **Brake press** (`BRAKE_SW_SENSE`, `0x20A` `driverBrakeStatus`, or the gateway's own `BrakeApplied`) → one
  step down. **Release** → a second step down (SGH models the release as using vacuum too). The leak runs
  faster while braking.
- Clamp to [floor, ceiling]. The floor is SGH's lowest "healthy" value: the ESP sees vacuum low enough to
  start the pump, never a low-vacuum fault.
- **Tick rate unknown.** SGH's `TRIGGER_MSG_FREQ 10 Hz` is commented out and the per-second comments are stale
  from an older 1024-count scale. Phase 0 measures the real pump rise and leak rates, and the firmware
  expresses them per second.
- Our output is ratiometric, so the firmware works in ratio. The table's ratios assume `VRefVac` = 5.0 V;
  phase 0 confirms the real reference.
- The output always stays inside this **healthy band**:
  - Never report low vacuum. An ESP that thinks vacuum is low may add hydraulic boost on top of the iBooster.
  - Never report out of range, except on a real gateway fault.

**On failure.**
- Relay K1's coil needs **both** MCUs' VAC enables. If the gateway hangs, resets or loses power, or the monitor
  sees the output leave the band or disagree with the primary, K1 drops.
- The ESP then sees K1's NC side:
  - in phase 0/1, the real sensor;
  - after the swap, an **open input**, so the ESP raises its own sensor fault.
- **Decided (Bastian, 2026-11-26):** there is no fake "healthy" fallback. With the pump gone, a dead or cut-off
  spoof must show as a car fault, never be masked.
- Open question 2 still matters before phase 4: confirm the ESP only warns on a sensor fault and does not add
  hydraulic boost.

## 6. Brake lights and the brake switch

- **No brake-lamp output and no BCM modification** (Bastian, 2026-11-26). SGH's kit had none. The lamps come
  from the stock pedal switch and the DI's regen brake-light logic.
- **Bench and car check:** do the lamps stay lit through an iBooster-only stop and hold, below the regen floor?
  If not, find a plug-in fix. Don't modify the BCM.
- **`BRAKE_SW_SENSE`** (optional input): if wired, both MCUs read the brake switch, so driver braking is seen
  without CAN. Kits without a cabin wire rely on the iBooster's own `0x38F` driver-brake bit, plus `0x20A` on
  wired kits (the radio unit is on bus 2 and can't see it).
- **Must check before integration.** NAP reads driver braking from `DI_torque2.DI_brakePedal` and `0x20A
  BrakeMessage.driverBrakeStatus`. On the bench and in the car, confirm that:
  - autonomous iBooster actuation does **not** move the pedal far enough to close the brake switch;

  If either one does, NAP disengages on its own braking. The fix then moves to NAP (mask driver-brake while
  `0x554 BrakeApplied && !DriverBrakeApplied`), and that change is safety-critical.

## 7. Safety rules (the core's host tests enforce each; the hardware enforces 5, 8, 9, 10)

1. A fault, timeout, mode 0, driver braking or boot → zero request and `qf` = 0. The booster then assists the
   driver exactly as stock. pelosim showed it assists standalone with no CAN traffic at all.
2. Never request more than the soft cap, never above 15 mm, never faster than the slew limit, never
   back-drive.
3. Driver braking always wins within one control step (1 ms), with no ramp.
4. Every latched fault clears only through the enable cycle.
5. A watchdog trip (50 ms) reboots. During the reboot:
   - both dynamic enables decay within about 15 ms, so the YAW transmitter goes silent and the booster runs
     standalone;
   - K1 drops (real sensor in phase 0/1; open input, so an ESP fault, after the swap);
   - the **iBooster IGN is unaffected** (it is harness-only).
6. The vacuum spoof never leaves the healthy band while the gateway is alive.
7. The production gateway never transmits on bus 0 anything other than `0x554`. The phase 0/1 logger builds
   may also send `0x557` (§8). The monitor transmits on bus 0 only during a firmware update.
8. **Boot proof test.** Before the first `BrakeOK`, each MCU drops each of its enables in turn and confirms
   the effect:
   - YAW S pin reads silent;
   - K1's contact readback opens.

   A failed test latches status 11 until the next KL15 cycle.
9. **Dual enable.** YAW transmit and the spoof relay are each live only while **both** MCUs toggle their own
   enable from the control loop. A stuck pin, a hung loop or a dead MCU drops them.
10. **The gateway has no path to the iBooster IGN.** It is fed from the fuse tap in the harness.
11. **Heartbeat.** The MCUs exchange state over UART every control step. Missing 10 ms of heartbeats makes
    each one drop its own enables. The monitor may hold the primary in reset if it babbles on bus 0.

## 8. Bring-up plan

| Phase | Where | Goal | Done when |
|---|---|---|---|
| 0 | car, **stock vacuum booster still fitted** | **Logger firmware:** relay K1 off (the real sensor passes through NC), both chassis transceivers silent except the logger frame, no YAW. Drive and brake normally, park, cold start. | We have the sensor curve: rest level, pump rate, drop per brake press, pump on/off thresholds, and the ESP's pump logic |
| 1 | car, stock booster | **Spoof only**: K1 energised, the phase-0 model drives the ESP while the real sensor is still logged on `PVAC_FROM_SENSOR` and the pump still physically runs | A week of driving with no ESP or brake warnings and no DTCs, and the spoof tracks the real sensor |
| 2 | bench, iBooster + master cylinder + gauge, **battery supply** (it browns out a bench PSU) | YAW impersonation, startup order with IGN and the gateway powered together, zero hold, timeouts, driver-override latch, monitor cut-off mid-actuation (open question 9) | `0x38F` = 7 held for 10 min; every fault path behaves as §3; the cut-off leaves driver assist intact |
| 3 | bench | Position sweep 0 → soft cap: mm → line pressure map; pedal movement under actuation; over-limit latch behaviour | A pressure table and a measured safe soft cap |
| 4 | car | Mechanical swap (brake flush), gateway installed, **no commands** (mode 0 only) | Normal driver braking, no warnings, BrakeOK on the comma |
| 5 | car | NAP `nap-ibooster-dev` gate at 0 mm, then the soft cap; staged stops on an empty road | Smooth stops to standstill; driver override clean |

**Logger frame `0x557 IBG_Logger`** (phase 0/1 builds only, bus 0, 100 Hz, 8 bytes, little-endian). The
comma's own logs record it next to `0x20A`/`0x145`, so no separate data logger is needed. First check that
`0x557` is unused on our car's bus 0 (Tinkla uses 0x555/0x556 for its virtual sensor).

| bytes | field |
|---|---|
| 0 | CRC8 (same as 0x553) |
| 1 | bits 0-3 counter; bit 4 pump commanded; bit 5 brake switch; bit 6 K1 energised; bit 7 page |
| 2-3 | page 0: `PVAC_FROM_SENSOR` mV · page 1: `PVAC_TO_ESP` mV |
| 4-5 | `VREF_VAC` mV |
| 6-7 | page 0: `PUMP_CMD` mV · page 1: KL15 mV |

Phase 0 and 1 cost nothing but our own board, and they remove the biggest unknown (the ESP) before any
iBooster is bought.

## 9. BOM beyond the board

- iBooster Gen1 LHD `1037123-00-A/B` with reservoir; the master cylinder comes with it (26 mm, M12×1 ports).
- iBooster connectors:
  - main 26-way EUCON housing Bosch `1928405762` (Tesla assembly `1037271-00-A`);
  - terminals BTC4.8 `1928498807` (power and ground) and BTC1.5 `1928498705` (signals);
  - pedal-sensor MQS 4-way. The pedal sensor is wired through the main connector (per SGH): sensor 1/2/3/4 →
    iBooster cavities 2/22/8/23.
- Power branch (made up): battery ring, sealed inline 40 A (pin 1, 4 mm²) and 5 A (pin 17, 1.5 mm²) fuse
  holders, body ground ring (pin 9, 4 mm²), and an add-a-fuse IGN tap Y'd to the gateway and pin 20.
  stud.
- Harness: two DTM06-12 plugs (A and B key) with Deutsch contacts and seal plugs, a 120 Ω terminator at the iBooster end of
  the YAW pair, and one inline diode in the BCM brake-switch branch.
- Brake fluid, any line adapters, a pressure gauge for the bench.

## 10. Open questions

1. The real `PVacBoost` transfer curve and the ESP's pump on/off thresholds (phase 0).
2. What the ESP does with low vacuum vs. an open or out-of-range sensor: does it compensate hydraulically, or
   only warn? After the swap a dead gateway leaves the input open (§5), so this must be "only warn".
3. Whether the iBooster wants real vehicle speed or ignition in `0x38B` (ocelot sends 0 and works).
4. Whether the startup order (§4.4) matters on the Gen1.
5. Whether autonomous actuation moves the pedal enough to close the brake switch (§6).
6. Which module sends `0x20A` (NAP reads it as driver braking).
7. ~~Whether SGH's author will share the spoof source.~~ **Received 2026-11-26** (`ivs.cpp`, folded into §5). A
   spare SGH ECU would still help phase 1 as a reference.
8. Whether `0x557` is free on our bus 0.
9. Whether the iBooster keeps standalone assist when its YAW frames stop **mid-drive** (the monitor cut-off
   relies on it), or latches a fault.
10. ~~Is the pump command needed in production?~~ **Yes.** SGH's model only rises while the ESP runs the pump.
11. What stud SGH's battery ring used ("F85 / X512"), and whether it is reachable without tools beyond a socket.
12. Whether `0x38F` (plus the optional brake switch) is enough driver-brake input on radio kits, or the comma
    should copy the `0x20A` driver-brake bit onto bus 2 for the unit to tunnel.
13. ~~Does the 2 B sequence wrap within one connection?~~ **Closed 2026-11-27** in `ble-link.md`: a 32-bit
    counter, low 2 B on air, the MIC over all 32 bits, and only a counter greater than the last accepted is
    accepted. The central also echoes the peripheral's nonce, and the monitor checks it against the primary's.

## Appendix: SGH harness cross-check (SGH "Tesla iBooster Retrofit Harness V0.1", 8/8/22)
| Item | SGH | Ours |
|---|---|---|
| iBooster YAW CAN | cav 18 H / 10 L ("CAN2") | same |
| iBooster vehicle CAN | cav 25 H / 16 L, bridged to chassis CAN inside the ECU | same (bridged on our PCB) |
| iBooster power | cav 1 (40 A, 4 mm², via the pump circuit with K12 pulled and its socket fed from VBAT), **cav 17 (5 A constant, 1.5 mm²)**, cav 9 GND | made-up battery branch; K12 stays; cav 17 added |
| iBooster IGN | cav 20 straight from the F4 fuse tap, shared with the ECU | same (harness Y) |
| Pedal travel sensor | 4-way plug 1/2/3/4 ↔ iBooster cav 2/22/8/23 | same |
| Chassis CAN | Y-tap at the EPAS connector (TE 1-967616-1: 2 = L, 5 = H, 6 = IGN) | OBD-C AUX port |
| Vacuum spoof | absolute DAC into X109 cav 1, GND on cav 2, no VRef | ratiometric to VRef (cav 3), relay-gated |
| Pump command | K12 socket cav 85 (with K12 removed) | old pump plug pin 1 (K12 fitted) |
| Brake lamps | none in the harness | none either (stock switch + DI regen) |
| Vacuum model | `ivs.cpp`: 1.7-2.6 V, steps 0.58/0.63 V, pump-gated rise | same model, ratiometric (§5) |
