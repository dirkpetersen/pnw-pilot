---
updated: 2027-01-01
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
| Battery over 95 % (back at 93 %), or its message `0x24C` missing, older than 5 s or invalid (then until 10 s of good data without a gap over 1 s) | the stock rule, same bytes. It changes over like the toggle |
| The motor slows the truck less than asked (live check, below) | brake bit at once, then the stock rule for 5 minutes |
| Slope or speed unknown | `T` = 0: the stock rule on the sent brake value, without slope if that is the unknown one; request below -0.5 still sets the bit |
| Log | reason for the stock thresholds, at most one line per 10 s, only while the rule runs |

- The brake value, the limits and the panda are not changed.
- -0.43 fits our slope value, which reads about 0.2 m/s2 too much uphill. Do not change one without the other.
- StarPilot PR #385 (open, not merged, read 2026-12-26) has the same idea for the Lightning: precharge at -0.42, brake bit at -0.50, both off above
  -0.15, all with slope. Ours: both bits together at -0.43 with slope or at a request of -0.50, off above a request of -0.30 and `T` + 0.3 (-0.13)
  with slope. They have no motor limit and no stock threshold at low speed, and they keep the gas request under the brake bit; we cut it.
- `0x167` was never recorded above 95 % charge. There its value is not proven: the stock rule
  runs there by itself (brakelamplimits2pnw). `0x24C` comes at 10 Hz; checked on 2026-12-26: battery 14.5 C, its coolant 15.5 C, outside air 7.25 C.
- Switch it off when towing or with a heavy load (the motor alone slows a heavier truck less, and a nose-up truck reads as uphill), and on
  snow or ice. There the brake module can cut the motor braking without ABS (`PrplDrgCtlActv_B_Actl`) and `0x167` may not show it. The rule
  reads this signal, but nothing before the wheels slip. One case is recorded (2026-12-24, 2.8 s, driver driving, 12 mph): the motor gave
  -1490 Nm of the -2570 asked, `0x167` still said -3500, and the signal came within 0.1 s. No log shows our own braking on a slippery road. If the motor gives less than `0x167` says, light slowing
  comes late, until the live check trips or the request is below -0.5. From there on the brakes work as always.
- Known limit, long steep climb (about 10 %): below -0.5 the brake bit always comes, the stock rule almost never sets it there. The recorded requests
  of five drives (20 minutes engaged) with an assumed slope of 1.0 m/s2 give 58 bit changes, at most 6 in 10 s, and
  18 s of bit with gas. On the real slopes: 1.0 s (stock rule: 62 s). Accepted for the test.
- Replay of these five drives: 239 brake light onsets were recorded, 79 of them fall in the time with the new brake bit.
- Lamps: a car behind sees no brake light in light slowing down to about -0.5. Ford's own ACC does the same.
- The pads are not on the discs before a real braking any more. In the replay of five drives this
  costs 0.64 m/s of slowing in all (sent then: 0.01), at most 0.25 m/s2 at one moment. Calculated hard braking, simple truck model: same peak, at
  most 3.1 m longer (434 m from 65 mph at -1.0, downhill) and 1.1 m longer at -3.5 (136 m).

**Cold battery (coldgone3pnw, 2027-01-01).** The battery temperature does not count any more, at any charge up to 95 % (owner). Before, the stock rule
ran under 3.5 C, and under 8 C above 55 % charge. In the cold the rule depends on `0x167` being right; what was not measured is in the list below.

The measurement: nine minutes of full recordings at 3.0 to 6.0 C, 47 to 54 % charge, 63 to 79 mph, compared with
about 90 minutes of driving at 8.5 to 28 C.

| Question | Measured in the cold | Seconds |
|---|---|---|
| `0x167` with almost no drive request | -2240 to -2800 Nm (about 180 to 190 kW); warm (over 12 C, 25 to 65 % charge, over 54 mph) -2950 to -3220; at 9.5 C with 93 % charge only -1590 to -1700 at 47 mph | 32 cold, 66 warm, 19 at 93 % |
| Motor torque given (`PrplWhlTot2_Tq_Actl`) against asked (`0x200` minus the brake request `0x7D`), below -300 Nm, pads almost off | 60 ms late, 95 % of the time at most 44 Nm less, never more than 112 Nm less | 7 |
| Strongest | -1700 Nm where `0x167` said about -2640, at 3.5 C, in 3 brakings | 8.5 below -490 Nm |
| Is that torque real? Truck's own acceleration sensor, slope out | 0.63 to 0.69 m/s2 per 1000 Nm, warm 0.61 to 0.69. Below -490 Nm the truck slowed 0.12 to 0.18 m/s2 more than the torque alone explains | 531 |
| `0x167` weaker while the drive request is small | at most 24 Nm in 0.1 s | 10 |

- The rule asks the motor for at most about -490 Nm without the brake bit: under a third of what it gave at 3.5 C.
- All of the torque below 0 in the cold came **with** the brake bit. Without it the motor never had to slow in these minutes: this is not measured in the cold.
  When warm, both ways give what is asked.
- Near its limit `0x167` was only tested at 8.5 to 15 C: up to 99 % of it was used, never more than it said.
- Not measured: under 3 C, more than 55 % charge in the cold, and slowing at less than 60 mph in the cold.
- Replay of these minutes (real code, recorded CAN; the truck cannot react), with the limit of then (rule from 4.5 C): the brake bit is on 50 % of the time, was 80 %.
  Of 52 recorded brake light onsets 27 fall under a brake bit. Bit together with gas: 97 s, was 179 s. The bit itself goes on 15 times, was 13: on a downgrade the
  stock rule holds it all the time. No request below -0.5 without the bit, and no slowing that the motor could not do (calculated).

**Live check of the motor (motorshort3pnw, 2027-01-01).** It finds a motor that gives less than `0x167` says, at any temperature.

- It runs while the rule asks for slowing without the brake bit, above 2 m/s. It sums the speed that is not taken away: `aEgo` minus the expected
  slowing minus 0.15 m/s2. Over 0.4 m/s it trips. The sum waits while the brakes help, and starts at 0 in each new slowing.
- The expected slowing goes from the present acceleration to the request at 0.7 m/s2 per second, because the truck takes its drive torque away slowly
  (about 1 m/s2 per second). With a fixed delay, as in BluePilot (`7c75945b`, 0.25 m/s2 for 0.5 s), our recordings gave 4 to 5 false trips in 378 s.
- `aEgo` and the request are both the real change of speed, so the slope is not in the comparison. An `aEgo` that is not a number trips.
- After a trip: brake bit at once (not above +0.3 with slope, where the stock rule takes it off), stock rule for 5 minutes, one `carlog` line,
  `blWhy` and the status line say `motor slowed less than asked`. The rule comes back only when nothing asks for slowing. So a motor that stays weak
  gives at most one trip in 5 minutes, and the brake lights do not go on and off.
- False trips: 0 in 23 minutes of slowing without the brake bit (143 minutes engaged, 3 to 28 C; formula on the recordings). With the real code: 0 in 52
  minutes engaged with 9 minutes of slowing by the motor alone. In a part of the old and in all cold recordings the truck had the stock rule.
  **Slowing by the motor alone in the cold is still not recorded.**
- One real small shortfall is recorded: 12 m/s, light downgrade, asked -0.2, the truck held its speed for about 3 s. It stays just under the limit.

Simulated with a simple truck (motor at most 0.31 m/s2, noise on `aEgo`), constant request of -0.35, 10 s. The last column is the speed over the plan at the end:

| Speed, real slope | Motor gives | Trip after | Too fast, with / without the check |
|---|---|---|---|
| 20 m/s, 1.5 % down | 0 % | 3.8 s | 1.3 / 3.2 m/s |
| 12 m/s, flat | 0 % | 7.2 s | 1.9 / 2.6 m/s |
| 12 m/s, 1.5 % down | 0 % | 2.9 s | 1.3 / 4.0 m/s |
| 12 m/s, 1.5 % down | 50 % | 7.4 s | 1.9 / 2.5 m/s |
| 6 m/s, flat | 0 % | 5.1 s | 1.6 / 2.9 m/s |
| 6 m/s, 1.5 % down | 0 % | 2.5 s | 1.2 / 4.4 m/s |
| 20 or 30 m/s, flat | 0 % | no trip | 1.8 or 0.3 m/s (air drag does most of it) |
| flat, 6 to 30 m/s | 50 % | no trip | 0.2 to 1.5 m/s |
| 3 % down or more | any | not needed, the brake bit is on after 0.2 s | at most 0.3 m/s |

- A constant request is the worst case. When the request grows with the error (0.5 m/s2 for each m/s), it goes below -0.5 after 0.7 to 1.7 s (motor 0 %, 20 m/s or less) and the
  brakes come before the check. The check is for the case where the request stays small.
- It can also trip with a good motor: a request of -0.35 at 12 m/s on 1.5 % down is a little more than the motor does alone. Then the stock rule is right too.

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
