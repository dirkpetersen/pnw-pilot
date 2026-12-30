---
updated: 2026-12-30
status: guard in use since 2026-11-24; the new signal is built on fsdbit3pnw, not driven yet
---

# fsdguard2pnw: openpilot does not start against Tesla's own Autosteer or FSD

**Why.** Tesla's own system and openpilot must not both steer. Owner, 2026-11-23: "Comma or FSD, not both".

**The rule**, Tesla Model S HW3 only (`PnwVehicle.fsd_guard`):

| Frame | Says | `carStatePnw.teslaAutopilot` | openpilot |
|---|---|---|---|
| 0x488 type not 0 (stock computer, bus 2) | Tesla's system steers | `stockSteering` | cannot start; if it drives, it keeps on and says "The comma is steering, not FSD" |
| 0x218 setting = 1 | Autosteer or FSD selected | `selected` | cannot start: "Unplug comma to use FSD, or select TACC only for comma" |
| 0x218 setting = 0 and 0x488 type = 0 | cruise only | `taccOnly` | can start |
| 0x218 older than 3 s or never received, setting 2 or 3 (never seen), or no 0x488 | not known | `missing` | cannot start: "Comma cannot check the FSD setting". After 3 s also in the log |

The first row that fits counts. A changed setting or a missing frame never switches off openpilot while it drives. The toggle "Tesla: Comma overrides FSD" (default off) takes the guard away.
0x218 is not checked for `canValid`: its loss blocks the start, and is never a CAN error. No panda change, nothing is sent.

## The signal

`MCU_latControlEnable`: 0x218 `MCU_chassisControl`, chassis bus (bus 1), bits 8 and 9. Every 0.5 s, plus extra frames.

- **Proof:** parked, 2026-12-30, the owner changed the setting on the car's screen: cruise 0, Autosteer 1, cruise 0. It was the same frame before and after except for this bit, the counter and the checksum.
- **FSD:** in the logs of 2026-11-24, 11-25 and 11-30 it was 1 in all the time that Tesla's system was ready or steered (0x399 at 2, 6, 8 or 9).
- 0 to 0.5 s after the change on the bus, openpilot has the new state.
- **0x399 `autopilotStatus` was the signal until then and is wrong for this.** It read 1 (taken for "cruise only") in the capture with Autosteer selected too. It says if
  Tesla's system could start now, not what is selected.

**Replay** of the real car code on 45 rlog segments of this car (2026-11-24 to 12-04) and the three captures:

| Case | 0x399 rule | 0x218 rule |
|---|---|---|
| Capture with Autosteer selected | `taccOnly` | `selected` |
| Captures with cruise only | `taccOnly` | `taccOnly` |
| 11-24, first two starts of openpilot | allowed | `selected`, blocked |
| 11-24, third start, and all 37 after that day | allowed | `taccOnly`, allowed |
| Tesla's system steers (11-25) | `stockSteering` | `stockSteering` |

In three drives the frame was away for 11 to 27 s at the start of the log, with the car standing. In one of them (11-30) it said 0 for the first 2 s and 1 after that gap. So the car may send an
old or default value while it wakes up.

Tesla's lane departure steering (0x488 type 2) also counts as steering: 0.4 s on 12-03, with cruise only. openpilot cannot start in that moment.

Code: `opendbc/car/tesla/carstate.py:_read_autopilot`, `selfdrived.py:fsd_guard_events`. Tests: `test_fsd_guard_pnw.py` in both repos.
