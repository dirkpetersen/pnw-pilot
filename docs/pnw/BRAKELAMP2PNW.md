---
updated: 2026-12-26
status: branch brakelamp2pnw, not pushed, never run in the truck
---

# brakelamp2pnw: Smoother Brake Lights (Test) on the Lightning with Alpha Long

**Why.** openpilot sets the brake bit (`AccBrkDecel_B_Rq`, `AccBrkPrchg_B_Rq`) for almost every request below 0, often together with gas. The
brake module then cuts the motor torque, presses the pads and lets go again, about once per second. Each time the brake lights come on. That
this makes the wobble is likely, **not proven**: the test drive must show it. Analysis: workbench
`drives/2026-12-26/lightning-impala-first-drive/WOBBLE_GEMINI.md`.

**What.** Toggle `FordSmootherBrakeLights`, default OFF = the stock rule, same bytes. ON (`opendbc/car/ford/carcontroller.py`):

| | Rule |
|---|---|
| Motor limit `cap` | `min(0x167 PrplWhlRgenMn - max(0x200 PrplWhlTot_Tq_Rq, 0), 0)` in Nm. Missing, older than 0.5 s or invalid = 0 |
| Threshold `T` | `max(-0.43, 0.5 * cap / 1500)`, 0 below 2 m/s, full from 5 m/s |
| Brake bit on | request below -0.5, or request with slope below `T` |
| Brake bit off | request with slope above `T + 0.3` **and** request above -0.3 |
| Gas under the brake bit | off below -0.2, back at 0. No regen bias |
| Slope unknown | `T` = 0 without slope (the stock thresholds), logged |

- The brake value, the limits and the panda are not changed.
- -0.43 fits our slope value, which reads about 0.2 m/s2 too much uphill. Do not change one without the other.
- Lamps: a car behind sees no brake light in light slowing down to about -0.5. Ford's own ACC does the same.
- The pads are not on the discs before a real braking any more. In the replay this costs at most 0.12 m/s per braking.

**Switch while driving.** The carcontroller reads the toggle once per second. During a slowdown it changes over only when both rules want the same
brake bit, or when the request is above 0. So a switch never drops the brakes. It can take longer than 1 s in a long light slowdown.

**Telemetry.** `ces_events.jsonl`, about 1 Hz: `blOn` (rule in force, not the switch), `blBit` (brake bit), `blCap` (Nm), `blT` (m/s2). The
rlog has each frame: `sendcan` 0x186, `can` 0x167 and 0x200. `carlog` has a line at each change of the rule.

**Test.** Section 6 of the analysis: off, on, on, off, 2 minutes each, after three normal stops with the foot over the brake.
**Turn it off:** Settings, Toggles, Smoother Brake Lights (Test).

Tests: opendbc `car/ford/tests/test_brakelamp_pnw.py`, `selfdrive/controls/tests/test_brakelamp_pnw.py`, `selfdrive/ui/tests/test_car_gating.py`.
