---
updated: 2026-12-26
status: branch wheelnoise2pnw, not pushed, never run in the truck
---

# wheelnoise2pnw: smoother speed control on the Lightning with Alpha Long

**Why.** The speed controller adds 3 parts: the plan, I, and P = 0.2 x (plan - `aEgo`). `aEgo` comes from the wheels and is noisy: 0.20 to
0.37 m/s2 of ripple while engaged. P passes this noise to the gas and the brake. While the plan is almost flat, P is the biggest part of
the ripple in the command. This is a likely part of the wobble of 2026-12-24. That it removes the dips that you feel is **not proven**.

**What.** In `longcontrol.py`, P uses the error through a low pass of 0.5 s:

| Plan (`a_target`) | P term |
|---|---|
| above -0.2 m/s2 | smoothed |
| -0.2 to -0.5 | straight blend |
| -0.5 and below | today's P, exactly |

- The plan, I, the limits and the anti-windup work as before. The other states (stop, start) are not touched. No panda change.
- The filter runs in every frame of the pid state. It starts at the present error, so there is no step.
- A value that is not finite does not stay in the filter: today's P is used for that frame, and it is logged once per episode.
- Only the Lightning with Alpha Long (`PnwVehicle.smooth_long_p`) and only with kp above 0. Every other car has the same command as before, bit by bit.

## Closed loop simulation

The real `LongControl`, 10.6 min of logged plans of 2026-12-24 and 12-25, a truck with 0.20 s delay and gain 0.98. What this truck model does not
explain of the logged `aEgo` was put in twice: as sensor noise only, and as real movement. The truth is between them.

| | Today | 0.3 s | **0.5 s** | 0.8 s |
|---|---|---|---|---|
| Ripple of the command, m/s2 | 0.058 | 0.037 | **0.035** | 0.034 |
| Command falls through 0 | 1023 | 210 | **170** | 153 |
| Ripple of the real acceleration, sensor noise | 0.057 | 0.036 | **0.034** | 0.033 |
| Ripple of the real acceleration, real movement | 0.252 | 0.242 | **0.241** | 0.240 |
| Speed error over 10 s, m/s (noise / movement) | 0.042 / 0.054 | 0.042 / 0.055 | **0.043 / 0.055** | 0.043 / 0.055 |
| Overshoot after a step of the plan to +0.5, delay 0.2 / 0.3 / 0.4 s | 24 / 26 / 29 % | 13 / 19 / 24 % | **10 / 16 / 21 %** | 8 / 13 / 17 % |
| Gain margin of the controller, delay 0.2 / 0.3 / 0.4 s | 5.1 / 5.1 / 5.0 | 10 / 7.4 / 6.1 | **12.7 / 8.9 / 7.1** | 15 / 10.5 / 8.1 |
| Phase margin, delay 0.2 / 0.3 / 0.4 s | 98 / 96 / 94 deg | 98 / 96 / 94 | **97 / 96 / 94** | 97 / 95 / 93 |
| Gain margin with an assumed speed loop around it (0.4 1/s) | 17.6 / 11.5 / 8.4 | 16.5 / 10.3 / 7.4 | **17.2 / 10.7 / 7.6** | 17.8 / 11.1 / 7.9 |

- 0.5 s is calmer than today, and the controller itself is more stable. If the movement is real, the car gets only about 5 % calmer.
- With an assumed speed loop around the controller the gain margin is 2 to 10 % smaller than today. It stays above 7, so this is no risk.

## Braking

Largest difference between P in use and today's P in the same frame, on the logged plans (m/s2, plus = weaker braking):

| Plan | One frame | Mean of 0.2 s | Mean of 1 s |
|---|---|---|---|
| -0.5 and below | 0 | 0 | 0 |
| -0.5 to -0.4 | 0.06 | 0.05 | 0.02 |
| -0.4 to -0.3 | 0.21 | 0.08 | 0.02 |
| -0.3 to -0.2 | **0.25** | 0.07 | 0.02 |

- The difference goes both ways: the command is also up to 0.23 stronger for one frame.
- An emergency (plan from +0.5 to -3 in one step) is not one frame later.
- A car ahead that brakes with 1, 2, 3 or 5 m/s2 to a stop, with the real planner, with and without noise: the truck stops at the same distance
  within 0.04 m. The real acceleration reaches -0.5 and -1.0 at the same time, except at 1 m/s2 with noise: there -0.5 comes up to 0.10 s later.
- I learns from the same error as before, but the error itself changes a little on the road, so I is not exactly the same number.

## Compare on the road

1. Same road, same time of day, Alpha Long, Experimental. Drive it once with the toggle OFF (smoothing runs) and once ON.
2. You can also switch while driving. It changes within about 2 seconds, without a step.
3. `/data/pnw/ces_events.jsonl` has at about 1 Hz: `lpOn` (smoothing on), `lpRaw` (today's P) and `lpUsed` (P in use). `null` = the car does not
   smooth, or the value was not finite. At 100 Hz the rlog has `controlsState.upAccelCmd`, which is the P in use; today's P is 0.2 x (`ufAccelCmd` - `aEgo`).
4. **Pass:** at least 25 % fewer confirmed dips and brake lamp onsets, and no later braking. If not, take it out.

## Turn it off

Settings, Toggles, **Disable Smoother Speed Control** (`DisableSmoothSpeedControl`, default OFF = the smoothing runs). No restart. The row shows what
runs now, or an error when controlsd gave no state for 3 s. On other cars and without Alpha Long the row is greyed. If the toggle cannot be read
(also a missing or empty file), the last value stays and it is logged.

## What the others do

commaai (`8acf04083f`) and BluePilot (`ee70bc08a8`), fetched again 2026-12-26 (`longcontrol.py`, no change since `bdc8e4b02c` of 08-13), use no P term on Ford (kp 0, ki 0.5). We do not copy that: on
this truck kp 0 was rougher in July (15 to 30 mph: 4.1 against 2.6 dips per minute), because P also damps.

Tests: `selfdrive/controls/tests/test_wheelnoise_pnw.py`, `selfdrive/ui/tests/test_car_gating.py`.
