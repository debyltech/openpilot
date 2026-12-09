# de Byl Tech Radar Retrofit (wireless): system brief

v1.0, finalized with Bastian 2026-11-26 (SCRUM-257, epic SCRUM-250). **Uncommitted** until development starts. Board brief for the
radar node: `~/src/debyltech/kicad/kicad-preap-radar/CLAUDE.md`.

**What it is:** an AP1 Bosch radar on a pre-AP Model S running NAP. **It's sold as wireless only.**
- A frunk **radar node** (ESP32-C6) plays the Tesla gateway to the radar locally.
- The node trades compact state with the kit's **central unit** (`kicad-preap-central`). The central is a
  separate board on a Micro-Fit cable to the OBD-C breakout's J11, which carries 12 V, CAN1 and CAN2 only.
- **The panda keeps running today's gateway emulation on bus 1.** The central reads those frames and sends
  them to the node over the air. It puts the radar's tracks back on bus 1.
- No CAN wire enters the cabin. **Wired is a test and fallback path only.**

```
 Nose                         Frunk                                   Cabin
 Bosch radar ══ DT 6-way ══ RADAR NODE (C6) ))) BLE ((( CENTRAL UNIT (C6) ══ J11 ══ comma bus 1
                              ║ DT 2-way                                  gateway frames in ←┘ └→ tracks out
                              F75 add-a-fuse (10 A, drive rail)
```

## Decisions (Bastian, 2026-11-26)
| Topic | Decision |
|---|---|
| Product | Wireless only. Wired = hand-soldered fallback through the firewall to the breakout's radar header, with the panda's existing emulation. |
| Central unit | `kicad-preap-central`, a separate board cabled to breakout J11 (CAN1 + CAN2, **no CAN0**). It's the kit's single radio for every accessory. Its brief belongs to the OBD-C session; this brief defines only its **radar service**. |
| Chassis inputs | **No front tap, and the central has no chassis bus.** The panda emulates the gateway on bus 1 exactly as it does for a wired radar. The central reads those frames on bus 1 and sends their latest payloads over the air. The node re-emits them at a steady local rate. (Revised 2026-11-26 after J11 dropped CAN0.) |
| Power | One mini add-a-fuse on F75. The node passes radar power through 1:1. No Y-splice. |
| Node | In the frunk; C6-MINI-1-H4 PCB antenna; plastic box; DT13-2P in, DT13-6P to the radar. |
| Heater | Wired (radar pin 7). The node switches it from the radar's SCU temperature. |
| Link loss | Soft disable, "Radar Temporarily Unavailable". |
| Updates | From the comma, through the central: signed, A/B, rollback, offroad only. |
| Safety class | A single C6 per board, no dual-MCU core. |
| Mount | Our own adjustable bracket, ASA-CF, on the 12 V jump-post mount. |
| Radar unit | **The customer sources it.** We publish the guide below and stock none. |

## The radar
- Bosch MRR evo14, sold by Tesla as:
  - **1038224-00-A** (no heater);
  - **1038224-00-B** (heater);
  - **1057551-00-B** (heater status unconfirmed).
- Fitted to AP1 Model S from Oct 2014 until AP2.5 moved to a Continental. (Tinkla)
- Mating plug: **TE/AMP 1-1534229-1**, 8-way, the same plug as VW/Audi ACC radars (VW 4F0 972 708).
- **2.3 A steady state** (Tesla 2014.3 sheet).
- **Terminates its end of the bus internally** (Tesla's "T" on X138).

### Pinout (X138 `Radar_Front`, AP1 cars)
| Pin | Name | Factory wire | Our harness (node J2) | Source |
|---|---|---|---|---|
| 1 | GND | BK 0.5 | J2-2 | 2015.1 sheet 34.1; connector ref SOP5 |
| 2 | CAN1+ (H) | OR 0.5, twisted | J2-3 | same |
| 3 | CAN1- (L) | GY 0.5, twisted | J2-4 | same |
| 4 | WAU (wake-up) | not populated | open | 2014.3 + 2015.1 |
| 5, 6 | — | not populated | open | SOP5-9 |
| 7 | Heat (-B only) | not populated | J2-5, switched by the node | diagrams; DIY guide |
| 8 | IGN (12 V) | LB 0.5 / BU 0.75, F130 15 A or F23 10 A, drive rail | J2-1, fused pass-through | same |

**Don't trust an older radar stub.**
- The 2012/2013 diagrams (SOP1-4) show a planned radar on X138 with a **different pinout** (1 IGN, 2 GND,
  3 CAN+, 4 CAN-) that never shipped.
- Our harness doesn't use the car's stub, so this only matters if someone tries to.

## Power
- **F75 is a 5 A fuse on the switched drive rail** in both the 2013 diagram (`F75-DRV-5A-PSC`) and the 2014.3
  diagram (`F75-DRV-5A-DI-F`).
  - It's fed from `PDR10`, the output of relay **K16**, which the BCM drives ("DRV Relay Drive").
  - The load it feeds differs by year. That doesn't matter: the add-a-fuse keeps the original 5 A in slot 1.
  - **Test-light it on our car** (off with the car, on in drive).
- **Mini add-a-fuse on F75:** slot 1 takes the original 5 A, slot 2 takes **10 A** to the node's J1 (0.75 mm²).
- The drive rail drops when the car sleeps, so the radar and node **can't drain the 12 V battery**. A permanent
  feed at 2.3 A would drain it in about a day.
- The node carries radar power through its own fuse to J2-1. It never switches it: the drive rail is the
  radar's ignition, as on Tesla's harness.

## Buses and termination
- **Radar bus (private, frunk):** radar ↔ node, 500 kbit/s. 120 Ω fixed on the node, the radar's internal one at
  the other end. Expect ~60 Ω H-L at the node's J2.
- **Comma bus 1 (cabin):** central unit ↔ J11 cable ↔ breakout ↔ comma.
  - The breakout's CAN1 TERM is **on**.
  - The central's own bus-1 termination is **on in wireless mode**, because no radar is on this bus.
  - The bus carries the same traffic as a wired radar bus: the panda's gateway frames one way, and the
    central's re-emitted radar frames plus link status the other way.
  - **The central is the only node that ACKs the panda's frames**, so its transceiver must be in normal
    mode whenever it's powered. Gating radar output is a firmware job (see the central's duties).
- **Chassis bus 0:** the central has no connection to it. Radar IDs can't reach the car's bus.

## Air protocol: the radar service
It rides on the line's shared BLE link. **Link rules, framing and the combined airtime budget live in
`~/src/debyltech/kicad/ble-link.md`** (bonding, PHY choice, about 40 % combined on Coded S2).
- The central is the GAP central; the radar node is a peripheral.
- The radar connection interval is **15 ms**, twice the brake link's 7.5 ms, so the brake link keeps
  priority on the shared radio. It goes to 30 ms only as the last degrade step.
- **Framing (shared, per message):**
  - 1 B type/flags;
  - 2 B sequence number per direction, reset on every connection, with an 8 B random nonce from each side
    at connect;
  - 4 B AES-CMAC MIC.

| Direction | Content | Rate | Volume |
|---|---|---|---|
| central → node | Latest payloads of the panda's dynamic gateway frames on bus 1: 0x109, 0x119, 0x129, 0x149, 0x159, 0x169, 0x199, 0x1A9 | ~50 Hz | ~4.8 kB/s |
| central → node | The panda's slow gateway frames: 0x209, 0x219, 0x2A9, 0x2B9, 0x2D9 | on change (≤10 Hz) | small |
| central → node | OTA chunks | offroad | small |
| node → central | One full radar cycle: 32 points × 2 frames (0x310-0x36E) + 0x300 (+0x301), raw | 8 Hz | ~540 B/cycle, ~4.3 kB/s |
| node → central | Status: link, F190 read result + VIN, heater state/current, radar SGU flags | 1 Hz + on change | small |

Rules:
- **The node owns timing toward the radar.**
  - It re-emits each input at the radar's native rate (100/50 Hz) from the latest payload.
  - It writes its own counters and checksums (field positions from the Tesla DBC), so a held value never
    repeats a counter.
  - **No transforms on the node.** The panda's `tesla_preap_gtw_emulation` has already done the
    re-addressing, the 0x2A9/0x2B9 patching (position, EPAS type, donor VIN) and the synthetic 0x169/0x1A9.
    The node only re-times those frames. There's one emulation to maintain, and wired and wireless send the
    radar the same bytes.
  - The panda only starts emulating once the host's 0x560 donor VIN is complete (`preap_radar_ready`). Until
    then the node sends the radar nothing, the same as a wired radar today.
- **Stale inputs:**
  - The node holds the last chassis values for at most 250 ms.
  - After that it stops the dynamic frames and keeps the config frames.
- **Radar point frames have no counter or checksum** (`dbc/generator/tesla/_radar_common.py`), so re-emitting
  them on bus 1 is lossless. A cycle per message also means radard never sees a torn cycle.
- **Design target: Coded S2** (agreed with the iBooster session, 2026-11-26). The PHY is picked by the car test
  across both links together. My airtime estimate on S2, using 251 B PDUs:
  - node→central, full cycles: ~17 PDUs/s × ~4.6 ms ≈ **8 %**;
  - central→node, 8 dynamic frames: ~19 PDUs/s ≈ **9 %**;
  - acks: a few % more;
  - so **~20 % for the radar**, next to the brake link. That's about 40 % combined, matching `ble-link.md`. Full
    cycles fit S2; 1M and 2M have more headroom.
- **The radar yields first** when the shared link is degraded, in this order:
  1. the node rebuilds the synthetic 0x169/0x1A9 from 0x119/0x129 (about 30 lines copied from the panda),
     which cuts central→node to 6 frames, about 7 %;
  2. the central→node rate drops from 50 Hz to 33 Hz (the node re-times locally, so the radar doesn't notice);
  3. the radar connection interval goes from 15 ms to 30 ms.
- **Coded S8 is only an escape hatch.** The radar payload doesn't fit beside a 7.5 ms brake link on S8. S8 works
  only if:
  - the brake link moves to 15 ms (spec §3 allows it); **and**
  - the node sends only the point slots that changed since the last cycle. BLE's link layer is reliable and in
    order within a connection, so a delta is safe. A full cycle goes out after any reconnect.
- Raw tunnelling of bus 1 was studied and rejected:
  - ~630 + ~620 frames/s doesn't fit Coded S8;
  - BLE bursts break the radar's input timing (`RADAR_TOOLS.md`: gaps over 2.5× the period cost Doppler
    tracking);
  - a link blip starves the radar.

## The central unit's radar duties (requirements for the J11 unit)
1. **Read the panda's gateway frames on bus 1** (the 13 IDs above, hardware-filtered) and send them to the
   node as above. The central has no CAN0.
2. **Bus-1 transceiver in normal mode whenever powered.** It's the only node that ACKs the panda's frames.
   - Radar frames go out only while the last authenticated radar cycle is ≤ 250 ms old.
   - It emits each cycle **once, in order, with 0x36E last**. It never re-emits a stale cycle.
   - Its bus-1 TX allowlist in firmware: the radar IDs (0x300-0x36E, 0x631) and the link-status ID, nothing
     else.
3. **Link-status frame** on bus 1 at ~10 Hz, on an ID the radar DBC doesn't use. Assign it in the NAP DBC.
   It carries link up/down, node status, F190 status and the **donor VIN the node read**.
4. **Relay OTA images** from the comma to the node.
5. Its **bus-1 terminator is ON** in wireless mode.
6. The central doesn't relay 0x560. The panda keeps consuming it, as today.

## NAP changes
| Area | Change |
|---|---|
| Panda safety (`tesla_preap.h`) | **The emulation is unchanged**: `PREAP_FLAG_RADAR_EMULATION` stays on in both modes. (The earlier `PREAP_FLAG_RADAR_REMOTE` is dropped.) The only addition is a bus-1 TX allowance for the central's OTA/control ID, offroad and disengaged only. |
| Params | `NAPRadarLink` = `wireless` (default for kits) / `wired` (fallback). It selects where the donor VIN comes from and whether the link-status alert is armed. `NAPRadarPosition` and `NAPRadarEpasType` stay host → 0x560 → panda, as today. |
| Donor VIN | Wireless: the node reads F190 itself (0x641/0x651, the `preap_f190_payload_allowed` whitelist, read-only) and the central puts the VIN in the link-status frame. `RadarDonorVinCommissioner` takes it from there, stores `NAPRadarDonorVin` and sends 0x560 to the panda as today. Wired: the commissioner's F190 read through the panda, unchanged. |
| `radar_interface.py` | Same bus 1, IDs and trigger 0x36E. Add: parse the link-status frame, and raise **`radarUnavailableTemporary`** while the link is down. selfdrived turns that into a soft disable and no-entry ("Radar Temporarily Unavailable"). Without it, radard clears tracks after 0.5 s and falls back to the vision lead silently. |
| radard | Raise `CP.radarDelay` by the measured link latency (+10-20 ms on 1M/2M; more on S8). |
| Firmware updates | NAP ships the node image. Updates are applied offroad: comma → CAN → central → BLE → node. |

## Wired fallback (test only)
- The radar plugs into the breakout's radar header through a **hand-soldered** harness run through the
  firewall, using the line's existing header; unused pins are left open.
- Radar 12 V comes from the F75 tap, the same as the wireless kit.
- `NAPRadarLink=wired`: the panda's emulation drives the radar directly (the same frames the central would
  relay), and the commissioner reads F190 through the panda.
- The breakout's CAN1 TERM is on; the radar terminates the other end.

## Harness (wireless kit)
| Item | Spec |
|---|---|
| Power lead | Mini add-a-fuse (10 A in slot 2) → 0.75 mm² pair → DT06-2S (node J1) + body ground ring lug |
| Radar lead | VW radar pigtail (TE 1-1534229-1, pre-pinned) → DT06-6S (node J2): pins 8/1 at 0.75 mm², 2/3 twisted 0.5 mm², 7 at 0.75 mm². Contacts 0462-201-16141, crimped with HDT-48-00 |
| Lengths | Set after the dev-kit car test fixes the node's position |

## Mount and commissioning
- **Bracket:**
  - our own, ASA-CF (same material as the deflectors), on the 12 V jump-post mount in the nose;
  - yaw and pitch adjustment for the floor-line alignment;
  - keep the bumper harness behind the radar plug, out of the beam.
- **NAP settings** (offroad, then reboot):
  - `NAPRadarEnabled`, `NAPRadarLink`;
  - `NAPRadarUpsideDown` (follows how the bracket holds the radar);
  - `NAPRadarOffset` (radar-to-centreline, m);
  - `NAPRadarPosition`, `NAPRadarEpasType`.
- **Donor VIN:** automatic. The node reads it at boot. Nothing is flashed or written to the radar.
- **Alignment:**
  - centre line on the floor, a metal pole at 2.5-4.5 m;
  - aim until the lateral distance reads 0.0 along the line;
  - check with `scripts/nap/diagnose_radar.py`.

## Customer guide: sourcing your radar
We don't sell radars. Here's what to buy.
- **Buy only these Tesla part numbers:**
  - **1038224-00-A** (no heater);
  - **1038224-00-B** (heater);
  - **1057551-00-B**.
  - Listings with a bracket may say **1045993-00-C**.
- **Don't buy 1108647-xx.** That's the later Continental radar (2016+) and won't work.
- **VW, Audi and Honda radars look the same but won't work.** Same Bosch hardware, but their firmware outputs
  cruise-control decisions, not the raw object list NAP reads.
- **Where to look:**
  - AP1 Model S donors built Oct 2014 to Oct 2016;
  - car-part.com (US junkyards), EV dismantlers on eBay, LKQ (Synetiq in the UK).
  - New retail units don't exist, and RockAuto has none.
- **Price:** about $100-250 used.
- **A used radar is fine.** NAP reads the VIN it learned; nothing needs reprogramming.
- Ask the seller for a photo of the label with the part number. A heater (-B) is worth it in snow country.

## Test gates (before board fab, then before release)
1. **Car radio test (C6 dev kits, already ordered).**
   - Measure packet loss and latency per PHY (2M, 1M, Coded S2, Coded S8), frunk ↔ under the dash, doors shut.
   - Run it with an iBooster-like link on the same central C6.
   - Result: picks the PHY, full cycles vs deltas, and the node position.
2. **Emulation parity.**
   - Replay a recorded bus-0 log through the panda, then central → node.
   - The node's radar-bus output must match the panda's bus-1 output (IDs and bytes), except that counters
     and checksums are the node's own and must stay valid.
   - Every max gap under 2.5× the period.
3. **Real radar on the bench.**
   - Comes up (0x631, then 0x300) with no new SGUFail/HWFail.
   - The node reads F190.
   - The Doppler-track share matches the panda-driven baseline.
4. **Link loss.**
   - The central stops radar frames within 250 ms, never repeats a cycle, and keeps ACKing the panda.
   - NAP raises "Radar Temporarily Unavailable".
   - Tracks resume within ~1 s of reconnecting; measure the radar's own recovery.
5. **Heater.** Measure the current and inrush on a -B radar. This sets the node's radar fuse and copper.
6. **Updates.** A node OTA through the central, including rollback on a bad image.

## Sources
- Tesla Model S circuit diagrams:
  - [2015.1 LHD](https://service.tesla.com/docs/ModelS/CircuitDiagram/2015.1_ModelS_LHD_Release.pdf): sheet 34.1,
    X138, F130 on the DRV rail.
  - [2014.3 LHD](https://service.tesla.com/docs/ModelS/CircuitDiagram/2014.3_ModelS_LHD_Release.pdf): sheet 34.1,
    X138, F23, "2.3A steady state"; K16 → PDR10, `F75-DRV-5A-DI-F`.
  - [2013 LHD](https://service.tesla.com/docs/ModelS/CircuitDiagram/2013_ModelS_LHD_Release.pdf): the planned
    pinout; `F75-DRV-5A-PSC`.
- Tesla connector reference X138:
  - [SOP5](https://service.tesla.com/docs/ModelS/ElectricalReference2012/s-lhd-sop5/x138/): AMP 1-1534229-1.
  - [SOP2](https://service.tesla.com/docs/ModelS/ElectricalReference2012/s-lhd-sop2/x138/): the old pinout.
- Tinkla, "Tesla Bosch Radar" (archived
  [2026-01-06](https://web.archive.org/web/20260106095226/https://tinkla.us/index.php/Tesla_Bosch_Radar)): part
  numbers, heater, F75 tap, bracket, calibration.
- "Tesla radar installation" DIY guide (`~/Downloads/Tesla radar installation.pdf`): VW Golf pigtail, pin 7 heater,
  F75 tap, behind-nosecone offset 0.27 m.
- NAP files:
  - `opendbc/safety/modes/tesla_preap.h` (`tesla_preap_gtw_emulation`, `preap_f190_payload_allowed`);
  - `opendbc/car/tesla/radar_interface.py`, `opendbc/car/tesla/preap/radar_donor_vin.py`;
  - `openpilot/selfdrive/controls/radard.py` (`RADAR_MEASUREMENT_TIMEOUT`, `radarDelay`);
  - `scripts/nap/RADAR_TOOLS.md`.
- Parts:
  - [TE 1-1534229-1 / VW 4F0 972 708 plug](https://auto-connectors.co.uk/products/radar-sensor-plug-8-pin-connector-1-1534229-1-4f0972708-for-for-vw-audi-bmw);
  - [Deutsch DT13-6P](https://www.digikey.com/en/products/detail/te-connectivity-deutsch-connectors/DT13-6P/6566589);
  - [DT13-2P](https://uk.rs-online.com/web/p/pcb-headers/7242526).
