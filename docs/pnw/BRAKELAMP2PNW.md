---
updated: 2026-12-26
status: in the truck since 2026-12-26 17:01 PT as an opt-in, on by default with brakelampdefault2pnw; opendbc pin ce318e28; the replay numbers are from 188ab03d
---

# brakelamp2pnw: Smoother Brake Lights on the Lightning with Alpha Long

**Why.** openpilot sets the brake bit (`AccBrkDecel_B_Rq`, `AccBrkPrchg_B_Rq`) for almost every request below 0, often together with gas. The
brake module then cuts the motor torque, presses the pads and lets go again, about once per second. Each time the brake lights come on. That
this makes the wobble is likely, **not proven**: the test drive must show it. Analysis: workbench
`drives/2026-12-26/lightning-impala-first-drive/WOBBLE_GEMINI.md`.

**What.** Runs by default (owner 2026-12-26). Opt-out toggle **Disable Smoother Brake Lights** (`DisableFordSmootherBrakeLights`, default 0): ON = the
stock rule, same bytes. If the param is missing, damaged or unreadable, the stock rule applies and `carlog` says so (an exception to the toggle convention,
on purpose). The first version had the opt-in key `FordSmootherBrakeLights`: manager deletes its file at the next start, nothing is migrated.
The rule (`opendbc/car/ford/carcontroller.py`):

| | Rule |
|---|---|
| Motor limit `cap` | `min(0x167 PrplWhlRgenMn, 0)` in Nm, without the drive request (`0x200`). More motor braking is believed at 1000 Nm/s only, less at once. Missing, older than 0.1 s or invalid = 0 |
| Threshold `T` | `max(-0.43, 0.5 * cap / 1500)`, 0 below 2 m/s, full from 5 m/s |
| Brake bit on | request below -0.5, or the sent brake value (request with creep compensation and rate limit) with slope below `T` |
| Brake bit off | sent brake value with slope above `T + 0.3` **and** request above -0.3, on every road |
| Gas under the brake bit | off when the request is below -0.2 and below 0 with slope; back at a request of 0 or above 0.2 with slope. No regen bias |
| ABS or stability control active, or the brake module cuts the motor (`PrplDrgCtlActv_B_Actl`) | `cap` = 0 at once, back at 1000 Nm/s; the slope still counts |
| Battery over 95 % (back at 93 %), under 8 C (back over 10 C), or its message `0x24C` missing, older than 5 s or invalid (then until 10 s of good data without a gap over 1 s) | the stock rule, same bytes. It changes over like the toggle |
| Slope or speed unknown | `T` = 0: the stock rule on the sent brake value, without slope if that is the unknown one; request below -0.5 still sets the bit |
| Log | reason for the stock thresholds, at most one line per 10 s, only while the rule runs |

- The brake value, the limits and the panda are not changed.
- -0.43 fits our slope value, which reads about 0.2 m/s2 too much uphill. Do not change one without the other.
- StarPilot PR #385 (open, not merged, read 2026-12-26) has the same idea for the Lightning: precharge at -0.42, brake bit at -0.50, both off above
  -0.15, all with slope. Ours: both bits together at -0.43 with slope or at a request of -0.50, off above a request of -0.30 and `T` + 0.3 (-0.13)
  with slope. They have no motor limit and no stock threshold at low speed, and they keep the gas request under the brake bit; we cut it.
- `0x167` was never recorded above 95 % charge or below 8 C battery temperature. There its value is not proven: the stock rule runs
  there by itself (brakelamplimits2pnw). `0x24C` comes at 10 Hz; checked on 2026-12-26: battery 14.5 C, its coolant 15.5 C, outside air 7.25 C.
- Switch it off when towing or with a heavy load (the motor alone slows a heavier truck less, and a nose-up truck reads as uphill), and on
  snow or ice. There the brake module can cut the motor braking without ABS (`PrplDrgCtlActv_B_Actl`) and `0x167` may not show it. The rule
  reads this signal, but nothing before the wheels slip. In our logs it was 0 all the time (65 minutes of driving, 7 recordings), and so
  were ABS and stability control: no log shows what happens on a slippery road. If the motor gives less than `0x167` says, light slowing
  comes late, until the request is below -0.5. From there on the brakes work as always.
- Known limit, long steep climb (about 10 %): below -0.5 the brake bit always comes, the stock rule almost never sets it there. The recorded requests
  of five drives (20 minutes engaged) with an assumed slope of 1.0 m/s2 give 58 bit changes, at most 6 in 10 s, and
  18 s of bit with gas. On the real slopes: 1.0 s (stock rule: 62 s). Accepted for the test.
- Replay of these five drives: 239 brake light onsets were recorded, 79 of them fall in the time with the new brake bit.
- Lamps: a car behind sees no brake light in light slowing down to about -0.5. Ford's own ACC does the same.
- The pads are not on the discs before a real braking any more. In the replay of five drives this
  costs 0.64 m/s of slowing in all (sent then: 0.01), at most 0.25 m/s2 at one moment. Calculated hard braking, simple truck model: same peak, at
  most 3.1 m longer (434 m from 65 mph at -1.0, downhill) and 1.1 m longer at -3.5 (136 m).

**Switch while driving.** The carcontroller reads the toggle once per second. During a slowdown it changes over only when both rules
brake and send the same gas (request below -0.5, or 0 and more on a downgrade), or when nothing asks for slowing. So a switch changes neither the brakes nor the gas in a slowdown. It can take longer than 1 s in a long light slowdown.

**Telemetry.** `ces_events.jsonl`, about 1 Hz: `blOn` (rule in force, not the switch), `blBit` (brake bit), `blCap` (Nm), `blT` (m/s2),
`blWhy` (what holds the rule off, or why it runs with the stock thresholds; empty for an opt-out). The rlog has each frame: `sendcan` 0x186, `can` 0x167. `carlog` has a line when the state or its
reason changes, at most one per 10 s.
**Status line** under the toggle, from `FordLatStatus`: the rule in force with the reason
(`off (battery over 95 %)`), `changing`, or an error when the car controller does not report it or the toggle file is damaged.

**Test.** Section 6 of the analysis: off, on, on, off, 2 minutes each, after three normal stops with the foot over the brake.
**Turn it off:** Settings, Toggles, Disable Smoother Brake Lights = ON.

Tests: opendbc `car/ford/tests/test_brakelamp_pnw.py`, `selfdrive/controls/tests/test_brakelamp_pnw.py`, `selfdrive/ui/tests/test_car_gating.py`.
