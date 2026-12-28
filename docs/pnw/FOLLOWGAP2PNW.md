---
updated: 2026-12-27
status: on by default, never run in the truck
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

    a = kd * (distance - 6 m - T * v, limited to -near_m .. far_m) + kv * (speed of the car + 0.35 - our speed)

`T` is the T_FOLLOW of the truck's gap setting ([FORDGAP2PNW.md](FORDGAP2PNW.md)). The braking of the car ahead counts for `ahead_s` more seconds, so the easing off starts early. A gap that is much too
short counts as `near_m` too short: a car that cuts in and is not slower gets its room over some seconds. Then a low pass (`tau`) and a limit of 0.6 m/s3. 0.35 m/s: the camera reads the
speed of the car ahead that much too low (measured against Ford's radar). If the model wants less than about -0.1 m/s2, it takes away the speeding up, more and more.

**Why the old plan surged.** The MPC wants 6 m + T * v + (v^2 - v_lead^2) / 5. At 30 m/s each 1 m/s of speed difference moves the wanted distance by 12 m, so the noise of the camera's speed becomes gas and
brake. And the plan is min(model, MPC): the model slows a little, the gap opens, then the truck runs up again.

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
| `model_brakes` | -0.30 | -0.6 to -0.1 | a model that wants less than this decides |

Too many brake requests: `need` up. Brakes too late or too hard: `lead_s` up (2.0 = the braking of the car ahead counts in full at once, as in the first version). Eases off too late: `ahead_s` up. Surges: `kv` down first, then `kd` (a set with `kd` too small for `kv` is refused).

## Telemetry

`follow` in the ces_events ticks: `on`, `why`, `a` (the plan of this rule), `need`. `why`: `toggle`, `toggleUnreadable`, `off` (not Experimental, not engaged, a stop, an input not valid), `speed`, `danger`, `need`,
`modelBrakes`, `cap`, `noLead`, `notSure`, `far`, `wait` (all true for less than 0.5 s), `braking` (all true, but the plan of before still brakes), `notFinite`, `error` (an exception, off for this drive). `need` is the last that is tested: with a braking model or a cap at the same time
`why` names that one. Event `follow_gap` in the log at each change.

## What others do (read 2026-12-27)

commaai `master` 8acf04083f, BluePilot `bp-dev` e689f92af1, sunnypilot 3a3173d94d: MPC and personalities only, no such hand-over. StarPilot 0b2061df `lead_follow_policy.py`:
a softer brake floor (-0.32) for a lead with the same speed, and a limit on catching up: the same idea with more parts. Ours is one law in place of it.

## Not proven

The braking of the car ahead that the camera reads was the cause of most requests: -1.4 m/s2 in the middle, but 1 to 2 s later the car had really slowed by at least half of that in only 2 of 34 cases. Three forms were tried on
the 37 min (requests per min): counts longer while it lasts **0.76** (built, 0.81 in its final form), counts only when the speed really fell 1.19, the fading of the MPC (`aLeadTau`, also in commaai and BluePilot) 1.05.

Nothing was driven. The simulation has no hills and no other drivers who react. Downhill or with a head wind the brake bit can come at a smaller slowing. At what slowing the brake
lamp itself comes on in manual driving is not known.
