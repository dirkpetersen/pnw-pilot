---
updated: 2027-01-01
status: on by default, seen working in the truck on 2027-01-01. The calm speed (smoothfollow3pnw) is only simulated
---

# followgap2pnw: adjust the distance by easing off, brake only when it is necessary

**Owner, 2026-12-27:** "My highest priority is the more gentle braking or the gentle removing from the gas, the non-braking to adjust the
distance. That is the most annoying part right now."

**What it does.** Lightning with openpilot longitudinal (`PnwVehicle.truck_gap`), **Experimental only**, above 40 mph (off again under 36), behind a
car that is surely in our path. The truck holds the distance of its gap setting with small changes: it eases off early, not lower than
-0.35 m/s2, and speeds up with at most 0.5 m/s2. On a flat road the brake bit (and with it the brake lamp request) comes at about -0.43 m/s2, so the motor alone does this.
On by default. Opt-out toggle **Disable Steady Following** (`DisableSteadyFollowing`, default 0). Not readable = off, with a line in the log and in the status under the toggle.

**When the truck brakes as before.** The rule is simple: the slowing that a car makes necessary is more than what easing off gives. Then the plan of before (model and
MPC) is used at once, in the same step (0.05 s).

    necessary = closing^2 / (2 * (distance - safe - closing * 1 s))      safe = 10 m or 0.5 s, the larger
    closing   = our speed - the car's speed after some more time of its braking

**How much of its braking counts.** The camera often reads braking that is not there. So new braking (more than 0.5 m/s2) counts for `lead_s` (0.5 s), and one second more for each second that it lasts, up to 2 s. When it is not read as braking, that time goes down again as fast, not to 0 at once. Braking of
2.5 m/s2 or more, or a gap under 1 s, counts for the full 2 s at once. A short time to contact by speed alone (under 6 s) is always over the limit. The MPC keeps its own values.

Limit: `need` = 0.45 m/s2 (owner: 0.35 was too careful). After that the rule starts again under 0.35. A car nearer than 10 m or 0.5 s is also always "brake as before". Also the plan of before, always: a collision warning or `hardBrakePredicted`, a
stop of the model (red light, stop sign), a model that wants less than -0.30 m/s2, a set speed under our speed, a curve or a speed limit that lowers the set speed to less than 0.5 m/s over our speed, gas or brake pressed, an input that is missing or not valid.

To **start**, the rule also wants a sure lead (probability 0.9, less than 1.5 m beside our path) for 0.5 s. To stay on it does not: the old plan uses the same leads, `need` watches them, and going back
and forth gave 10 of 24 brake requests in the test drives, each without a need.
The rule, for each of the two leads (the lowest wins, never over the set speed cap):

    a = kd * (distance - 6 m - T * v, limited to -near_m .. far_m) + kv * (calm speed of the car + 0.35 - our speed)

`T` is the T_FOLLOW of the truck's gap setting ([FORDGAP2PNW.md](FORDGAP2PNW.md)). The braking of the car ahead counts for `ahead_s` more seconds, so the easing off starts early. A gap that is much too
short counts as `near_m` too short: a car that cuts in and is not slower gets its room over some seconds. Then a low pass (`tau`) and a limit of 0.6 m/s3. 0.35 m/s: the camera reads the
speed of the car ahead that much too low (measured against Ford's radar). If the model wants less than about -0.1 m/s2, it takes away the speeding up, more and more.

**Why the old plan surged.** The MPC wants 6 m + T * v + (v^2 - v_lead^2) / 5. At 30 m/s each 1 m/s of speed difference moves the wanted distance by 12 m, so the noise of the camera's speed becomes gas and
brake. And the plan is min(model, MPC): the model slows a little, the gap opens, then the truck runs up again.

**The calm speed (smoothfollow3pnw, 2027-01-01).** The rule does not follow the camera's speed of the car ahead itself but a low pass of it (`calm_s` = 3 s) that is never more than `calm_v` = 0.5 m/s
away from it. So waves smaller than that are mostly noise and are left out, and a real change of speed comes through at once, less 0.5 m/s (0.12 m/s2 of the plan). While the car ahead is read as braking, the calm speed may
be above the camera's by `calm_v` less half a second of that braking, so with 0.5 not at all from 1 m/s2 on. And while the gap is shorter than wanted, the rule takes the lower of the calm and the camera's speed. Without that a car that
brakes gently for a long time (0.2 to 0.4 m/s2) came up to 0.2 s nearer, because `necessary` stays small there. Only the rule uses it: `necessary` keeps the camera's own speed, so the plan of before takes over in the same step as without it.
A new car (a distance step over 8 m) starts with its own speed. `"calm_s": 0` in the file = the rule of before. See "The surge of 2027-01-01" below.

**A small cap is no reason to hand over.** VTSC takes 0.5 m/s off the set speed at once when it sees a curve far ahead. Near the set speed this switched the rule off and on again within seconds. Now a cap counts as a cap only when it
is more than 0.6 m/s under the set speed (`SMALL_CAP`). Under that the rule holds the lower speed itself. A curve that needs more goes on to the plan of before as soon as the cap falls further.

**Short drop-outs.** After a drop-out under 0.5 s, only because of a `need` of less than twice the limit (a model that brakes or a cap at the same moment = no) and with the same car (distance step up to 8 m), the rule goes on at once. In the older drives
11 of 51 brake requests came in that wait without a need. After every other reason it waits its 0.5 s.

**Not in the middle of a braking.** While the plan of before brakes with more than 0.5 m/s2, the rule does not start, also not by the quick way (the plan of the last step and of this step count). Then all must be true for 0.5 s again. Before, the noise of the camera's speed made `need` small for 0.5 s
while the MPC still braked with 1.2 m/s2. The rule took over and let go of the brakes for up to 1.4 s, then the MPC had to brake again.

**Too near.** With a gap that is more than 3 m too short the truck never speeds up. Under 1 s the pull back grows, 100 m for each second. So a camera that reads the car ahead up to 1.5 m/s too fast cannot let the truck
creep nearer than 0.8 s, at every speed (it settles at about 0.83 s). Values in the file that would allow the creep are refused as a set, and logged.

**Handing over.** While the rule drives, the MPC starts each step from the real speed and from the acceleration of the rule. So the collision warning works with the real speed, and
the MPC takes over from where the truck is.

## Numbers, before and now (simulation, not driven)

| | Brake requests per minute | Surges (dips) per minute | Median gap / speed |
|---|---|---|---|
| Evening of 2026-12-27, 14 min over 40 mph, as recorded in the truck | 1.86 (26) | 7.4 | 1.7 to 2.0 s |
| the same, simulated with the old plan | 1.64 (23) | 4.0 | 1.6 to 1.7 s |
| the same, simulated with this rule | **0.43 (6)** | 3.4 | 1.5 to 1.6 s |
| 37 min of older drives with the camera's real noise, not used for the choice of the constants: old plan | 1.81 | 5.2 | 1.79 s |
| the same with this rule, the lead's braking for 2 s at once | 1.27 | 4.8 | 1.66 s |
| the same with this rule as it is now | **0.81** | 4.6 | 1.65 s |

The "wobble" stretch (first 5.9 min of the evening): 13 recorded, 12 with the old plan, 4 now. In the evening data the lead has one sample per second, so the camera's noise is missing there; the older drives have it.

Real braking: 12 hard brakings and 86 cut-ins from recordings, the rule on for 10 s before. In the 43 where the old plan went under -1 m/s2, the new one gets there 0.00 s later (median) and 0.30 s at most.
The lowest plan is weaker in three of the cut-ins (by 0.07, 0.10 and 0.22 m/s2, at -1.7 to -3.2) and in none harder by more than 0.2. The first light brake request is more than 0.5 s later in 9 of the 43, up to 2.2 s.
The smallest time to contact is smaller: 11.6 to 8.8 s, 10.7 to 9.6 s. None goes from over 5 s to under it. The truck follows about 0.1 to 0.2 s nearer than before.

In none of the 98 events the rule takes over in the middle of a braking (7 of 98 in the version without the check at -0.5 m/s2).

## The surge of 2027-01-01 (69 to 78 mph, 42 to 60 m behind a car)

The owner felt a surge in steady following. Measured with the recordings of 9 minutes, waves of 3 to 12 s, the truck's own front radar (only in the recording, not used for driving) as the true speed of the car ahead:

| Minute | Waves of the camera's speed | of the true speed | of the camera's error | Error and plan, correlation |
|---|---|---|---|---|
| A | 0.17 m/s | 0.06 | 0.15 | 0.85 |
| B | 0.18 | 0.08 | 0.15 | 0.81 |
| C | 0.46 | 0.25 | 0.26 | 0.76 |
| D | 0.31 | 0.21 | 0.19 | 0.72 |
| E | 0.35 | 0.31 | 0.25 | 0.40 |

- **Cause: both.** In the calm minutes (A, B) about four fifths of the power of these waves is camera noise, and the rule copies it. In C to E the car ahead really changed its speed too, and the rule copied that, with the noise on top.
- **Our own motion in the camera's speed: small.** In 34 min of recordings behind a car, almost all with Ford's own cruise, where the camera does not move the truck, our speed explains 7 % of the camera's error. Today our speed follows the camera's speed 1 to 2 s later,
  not the other way: that is the rule at work, not a loop.
- The simulation with the true speed in place of the camera's still has 4.1 swings per minute: no filter of the camera can remove the real waves of the car ahead. The calm speed makes them smaller too.

Closed-loop simulation behind the recorded cars with the recorded noise, the model's wish and the caps as recorded. "Swings" = changes of the plan between over +0.12 and under -0.12 m/s2. Simulated, not driven:

| | Gap 1 built in: before | now | Gap 1 = Ford's table: before | now |
|---|---|---|---|---|
| Steady following, 4.3 min: swings per min (in the truck 4.1) | 5.5 | **3.0** | 6.0 | **2.5** |
| std of the truck's acceleration | 0.144 | 0.125 | 0.160 | 0.145 m/s2 |
| the same, only waves of 3 to 12 s (in the truck 0.115) | 0.106 | **0.081** | 0.116 | **0.093** m/s2 |
| median gap | 1.38 | 1.41 | 1.17 | 1.20 s |
| smallest gap | 0.84 | 0.84 | 0.65 | 0.65 s |
| All 8 min with curves and cut-ins: swings per min | 6.1 | 4.8 | 6.4 | 4.5 |
| brake requests per min | 0.88 | 0.75 | 1.00 | 0.88 |
| handed over or back because of a cap, per min | 4.3 | 1.0 | 5.0 | 1.0 |
| 86 min of older drives with the camera's real noise: swings per min | 5.4 | 5.0 | 5.3 | 4.8 |
| dips of 0.25 m/s2 per min | 4.3 | 3.8 | 4.3 | 3.7 |
| brake requests per min | 0.93 | 0.79 | 1.18 | 1.03 |
| median gap | 1.57 | 1.61 | 1.45 | 1.50 s |

The tables of the gaps are not changed, but with a noisy camera the truck settles about 0.03 to 0.05 s (1 m) farther back.

**Hard braking, simulated.** The car ahead brakes with 3.0 or 3.5 m/s2 to a stop from 45, 62 and 74 mph, both tables, brakes that act after 0.2 and 0.4 s, the camera 0.35 m/s too low and the filter of `radard`, 8 runs with other noise each:
the smallest distance changes by -0.09 to +0.40 m in the mean. Single runs change by more in both directions, as they do with other noise and the same code. With the exact speed in place of the camera's all 12 cases are the same to the centimetre.
12 recorded hard brakings and 86 recorded cut-ins, each from the recorded state 10 s before: the plan passes -1 m/s2 0.00 s later (median) and 0.10 s at most. Smallest distance: cut-ins at most 0.09 m less, hard brakings at most 0.17 m less (at 24 m).
With 10 s more of the simulated truck's own following before that, so from another gap: 0.20 s later at most, hard brakings at most 0.11 m less (at 26 m), cut-ins at most 0.21 m less with the built-in table (at 34 m) and 0.54 m less with Ford's (at 39 m, plan never under -0.8 m/s2).
Real caps of a curve (4 in the data): the speed over the cap is the same within 0.1 m/s.

**Gentle long braking, simulated.** The car ahead goes from 34 to 22 m/s with 0.2, 0.25, 0.3, 0.35 or 0.4 m/s2. With the exact speed the smallest gap is the same as with `calm_s` 0 in all ten cases. With the camera's noise it changes by -0.02 to +0.02 s in the mean
(16 runs each from 0.3 on, 4 under that), single runs down to -0.06 s.

**The battery was cold in this drive (3 to 6 C).** Then the rule "motor first" of the brake request was off under 8 C (since `coldbrake3pnw`: under 3.5 C, or under 8 C above 55 % charge; [BRAKELAMP2PNW](BRAKELAMP2PNW.md)), so the brake request was on for 52, 90 and 52 % of three steady minutes, mostly with
an acceleration near 0. That is not changed here. It can be a part of what the owner felt.

## Values on the device

`/data/pnw/followgap.json`, read once a second, no restart. Missing file = built-in values. A name that is not known, or a value out of its limits, is logged and the built-in value is used.
A file that cannot be read (a typo, a file that is only half written, no regular file, more than 10000 bytes) is logged and the values of before count.

| Name | Built-in | Limits | Meaning |
|---|---|---|---|
| `kv` | 0.25 | 0.1 to 0.8 | acceleration for each m/s of speed difference |
| `kd` | 0.02 | 0.005 to 0.1 | acceleration for each m of gap error |
| `near_m` | 8 | 2 to 20 | a gap that is too short counts at most as this |
| `far_m` | 20 | 5 to 40 | the same for a gap that is too long |
| `a_min` | -0.35 | -0.5 to -0.1 | the most that easing off slows |
| `a_max` | 0.5 | 0.2 to 1.2 | the most that it speeds up |
| `gap1` to `gap4` | see [FORDGAP2PNW](FORDGAP2PNW.md) | | the four gaps of the truck's button, 5 numbers each |
| `ahead_s` | 1.0 | 0 to 3 | s of further braking of the car ahead, so the easing off starts early |
| `need` | 0.45 | 0.1 to 0.6 | necessary slowing over which the plan of before brakes |
| `lead_s` | 0.5 | 0.3 to 2.0 | s for which new braking of the car ahead counts at first |
| `tau` | 0.5 | 0.05 to 2 | s, low pass |
| `calm_s` | 3.0 | 0 to 6 | s, low pass of the speed of the car ahead, only for this rule. 0 = off |
| `calm_v` | 0.5 | 0.1 to 1 | m/s, the most that the calm speed may be away from the camera's. Over 0.5 it can be above the camera's speed also while the car ahead brakes with 1 m/s2 or more (up to 2 * `calm_v`), as long as the gap is not too short |
| `model_brakes` | -0.30 | -0.6 to -0.1 | a model that wants less than this decides |

Too many brake requests: `need` up. Brakes too late or too hard: `lead_s` up (2.0 = the braking of the car ahead counts in full at once, as in the first version). Eases off too late: `ahead_s` up. Surges: `kv` down first, then `kd` (a set with `kd` too small for `kv` is refused).

## Telemetry

`follow` in the ces_events ticks: `on`, `why`, `a` (the plan of this rule), `need`, `calm` (the calm speed of the first car, m/s, null without a car; with a gap that is too short the rule uses the camera's speed if that is lower). `why`: `toggle`, `toggleUnreadable`, `off` (not Experimental, not engaged, a stop, an input not valid), `speed`, `danger`, `need`,
`modelBrakes`, `cap`, `noLead`, `notSure`, `far`, `wait` (all true for less than 0.5 s), `braking` (all true, but the plan of before still brakes), `notFinite`, `error` (an exception, off for this drive). `need` is the last that is tested: with a braking model or a cap at the same time
`why` names that one. Event `follow_gap` in the log at each change.

## What others do (read 2026-12-27)

commaai `master` 8acf04083f, BluePilot `bp-dev` e689f92af1, sunnypilot 3a3173d94d: MPC and personalities only, no such hand-over. StarPilot 0b2061df `lead_follow_policy.py`:
a softer brake floor (-0.32) for a lead with the same speed, and a limit on catching up: the same idea with more parts. Ours is one law in place of it.

For the noise of the camera's speed (read again 2027-01-01, after a fetch): commaai `master` df68acc52d, BluePilot `bp-dev` cd20845a35 and zoompilot `develop` 794133263 give the camera's speed to the MPC without any filter. Only radar tracks have a
Kalman filter, as with us. BluePilot reads the Ford's radar only for the place in the lane, zoompilot to check the distance at a stop. We already filter the camera's speed in `radard` (radarless2pnw); a slower filter there would also make `necessary` and
the MPC late, so the calm speed is inside this rule. Nothing to take over.

## Not proven

The braking of the car ahead that the camera reads was the cause of most requests: -1.4 m/s2 in the middle, but 1 to 2 s later the car had really slowed by at least half of that in only 2 of 34 cases. Three forms were tried on
the 37 min (requests per min): counts longer while it lasts **0.76** (built, 0.81 in its final form), counts only when the speed really fell 1.19, the fading of the MPC (`aLeadTau`, also in commaai and BluePilot) 1.05.

Nothing was driven. The simulation has no hills and no other drivers who react. Downhill or with a head wind the brake bit can come at a smaller slowing. At what slowing the brake
lamp itself comes on in manual driving is not known.
