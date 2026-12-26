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
| Motor limit `cap` | `min(0x167 PrplWhlRgenMn, 0)` in Nm, without the drive request (`0x200`). More motor braking is believed at 1000 Nm/s only, less at once. Missing, older than 0.1 s or invalid = 0 |
| Threshold `T` | `max(-0.43, 0.5 * cap / 1500)`, 0 below 2 m/s, full from 5 m/s |
| Brake bit on | request below -0.5, or request with slope below `T` |
| Brake bit off | request with slope above `T + 0.3` **and** request above -0.3; or above 0.3 (uphill) and request above -0.35 |
| Gas under the brake bit | off when the request is below -0.2 and below 0 with slope; back at a request of 0 or above 0.2 with slope. No regen bias |
| Slope or speed unknown | `T` = 0: the stock rule on the sent brake value, without slope if that is the unknown one; request below -0.5 still sets the bit |
| Log | reason for the stock thresholds, at most one line per 10 s, only with the toggle ON |

- The brake value, the limits and the panda are not changed.
- -0.43 fits our slope value, which reads about 0.2 m/s2 too much uphill. Do not change one without the other.
- `0x167` was never recorded above 95 % charge or below 8 C battery temperature. There its value is not proven: **keep the toggle OFF in those
  conditions** until a log shows it.
- Also keep it OFF when towing or with a heavy load (the motor alone slows a heavier truck less, and a nose-up truck reads as uphill), and on
  snow or ice (the brake module can cut the motor braking and `0x167` may not show it). If the motor gives less than `0x167` says, light slowing
  comes late, until the request is below -0.5. From there on the brakes work as always.
- Known limit, long steep climb (about 10 %): below -0.5 the brake bit always comes, the stock rule never sets it there. The recorded requests
  of two drives (8 minutes engaged) with an assumed slope of 1.0 m/s2 give 15 bit changes, at most 4 in 10 s, and 6.6 s of bit with gas. On the
  real slopes of these drives there was no bit with gas uphill (stock rule: 26.5 s). Accepted for a test toggle.
- Lamps: a car behind sees no brake light in light slowing down to about -0.5. Ford's own ACC does the same.
- The pads are not on the discs before a real braking any more. In the replay this costs at most 0.12 m/s per braking.

**Switch while driving.** The carcontroller reads the toggle once per second. During a slowdown it changes over only when both rules want the same
brake bit, or when the request is above 0. So a switch never drops the brakes. It can take longer than 1 s in a long light slowdown.

**Telemetry.** `ces_events.jsonl`, about 1 Hz: `blOn` (rule in force, not the switch), `blBit` (brake bit), `blCap` (Nm), `blT` (m/s2). The
rlog has each frame: `sendcan` 0x186, `can` 0x167. `carlog` has a line at each change of the rule.
**Status line** under the toggle, from `FordLatStatus`: the rule in force, `changing`, or an error when the car controller does not report it.

**Test.** Section 6 of the analysis: off, on, on, off, 2 minutes each, after three normal stops with the foot over the brake.
**Turn it off:** Settings, Toggles, Smoother Brake Lights (Test).

Tests: opendbc `car/ford/tests/test_brakelamp_pnw.py`, `selfdrive/controls/tests/test_brakelamp_pnw.py`, `selfdrive/ui/tests/test_car_gating.py`.
