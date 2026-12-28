---
updated: 2026-12-28
status: on by default (owner 2026-12-27), first stops in the truck 2026-12-28, one steady braking since then (not driven yet)
---

# stopnear2pnw: stop near behind a standing car, by the truck's gap button

**What it does.** Lightning with openpilot longitudinal, Experimental only, on by default. Behind a car that surely stands, one steady braking stops the truck (`StopNear.accel`), and not the driving model:

| Gap setting | 1 | 2 | 3 | 4 |
|---|---|---|---|---|
| Between the bumpers (owner 2026-12-27) | 5 ft | 7 ft | 9 ft | 11 ft |
| Target, `dRel` | 2.4 m | 3.0 m | 3.6 m | 4.3 m |

Opt-out toggle **Keep Very Safe Distance Behind Cars** (`KeepSafeStopDistance`, default 0; 1 = stops as before). Read once a second; not readable = no near stop, with a line in the log.

**One steady braking (since 2026-12-28).** From 4.5 m/s on: the braking that ends at the setting, `v^2 / (2 * distance to go)`, and never less than a floor that rises from 0.1 m/s2 at 3 m/s to `end_decel` (0.75) under 1 m/s.
If there is more room than that floor needs, the truck hardly brakes until the room fits. The wish changes by at most 1.5 m/s3 up and 5 m/s3 down.

**Why (first stops in the truck, 2026-12-28 11:11 and 11:12 PT).** The lead plan (MPC) did the last metres until then, and the truck crawled for 6 to 9 s at 0.5 to 1.1 m/s and braked and rolled in turn:

1. The MPC took over at 3 m/s with a braking of 1.0 m/s2. Its cost on jerk releases that over about 1 s, so the truck was down to 1 m/s with 6 m to go.
2. Then it spread the way that was left over its 10 s: a wish of -0.05 to -0.13 for 6 s. ("source cruise" in the log is only the label of the nearest obstacle at 0 s; the cruise speed does nothing here.)
3. LongControl made a command of about +0.1 of that. opendbc's `apply_creep_compensation` adds 0.6 m/s2 of braking at a command of 0 and none at 0.2, so there each 0.1 of command is 0.4 of brake: brake and creep in turn.

So the new braking stays above opendbc's extra braking in the last metres, and it counts with that braking and with the P and I part of LongControl (a test compares the numbers with the real ones). opendbc is not changed.

**Too near.** 0.3 m nearer than the setting: the needed braking rises at once. When the car is more than 0.3 m nearer from one tick to the next, or after about 1 s, the model has it. There is no new near stop until the car ahead moves off.
A lost car: the hold brakes at least as hard as the plan did just before.

Simulation with the real `CarController`, camera noise as recorded, 4.5 to 0 m/s behind a standing car:

| | Before | Now |
|---|---|---|
| From 3 m/s to rest (gap 1 to 4; 6, 31, 50 mph) | 8.6 to 9.7 s | 4.4 to 5.2 s |
| Time under 1.2 m/s | 6.5 to 8.0 s | 1.5 to 1.7 s |
| Braking on the way | 0.0 to 1.2 m/s2, up to 2 changes to gas | 0.4 to 1.0 m/s2, no change |
| At rest, gap 1 / 2 / 3 / 4 (before, one of gap 4 stopped at once at 22 ft) | 5.3 to 6.9 / 7.2 to 8.7 / 8.9 to 10.8 / 11.3 to 22 ft | 5.0 / 7.0 / 9.0 / 11.0 ft |
| Gap 1, camera noise | 3.2 to 4.0 ft | 5.0 to 5.1 ft |
| Gap 1, the camera reads 0.3 / 0.6 m too far (before: without noise) | 4.0 / 2.9 ft | 4.0 / 3.0 ft |
| Gap 1, 4 % up, 4 % down, truck brakes 0.2 m/s2 more or less | | 5.0 ft |
| Gap 1, a truck without the extra braking | 2.4 ft | 4.6 ft |

**The distance is only as good as the camera offset.** `dRel` counts from a point 1.52 m in front of the camera, and the code takes the front bumper 0.9 m (`camera_offset`) before that point: 2.42 m from the camera to
the bumper. At gap 1 the car is then 3.94 m from the camera at rest = 1.52 m (5 ft) between the bumpers. If the real camera to bumper distance is 2.4 m: 1.54 m (5.1 ft); if it is 1.9 m: 2.04 m (6.7 ft). Not measured.

**When.** From 4.5 down to 0.3 m/s, for 0.5 s: a camera lead at most 20 m ahead that stands, or rolls while the truck is more than 0.5 m/s faster, probability 0.9, at most 0.7 m beside the model's path; no nearer car (Ford's object, second lead); the
model's path ends 1 to 8 m before the car (10 m while it runs; with the big model driving, both paths; a wrong path end for up to 0.25 s ends nothing); openpilot fully on, no pedal, no blinker, wheel under 45 deg. It ends at once when one of these is not true. **The
model gets the brake back for the whole stop** when it wants more than -2.0 m/s2 or its wish falls by 0.6 in 1 s, and with a pedestrian or unknown object from Ford, or a collision warning.

**A car that still rolls (since 2026-12-28, not driven yet).** Above 0.5 m/s of the car ahead the near stop goes on only while the truck is more than 0.5 m/s faster. The room is then the distance plus the way the
car needs to stop with 1 m/s2. A car that is not clearly slower than the truck leaves, perhaps over a red light, and the model has the brake at once. Before, the near stop ended at 0.5 m/s of the car ahead, and the
model stopped far behind it. The truck does not creep on when it stands.

**The red light the car ahead rolls over.** 1251 simulated light stops (soft, late and noisy models, a car that stands on the way): the truck always stops. Where it stops
beyond the model's place, it is at most 1.6 m farther than without the near stop (the version of the day before: 1.5 m, there only after a car that stood). Behind a slow car close after the light the truck stands up to 3.6 m nearer to
that car than without the near stop, and then up to 1.6 m beyond the model's place. The model gets the brake late in more of these stops, and then brakes with more than 2.5 m/s2 (up to 3.6).
A model that brakes too softly for the light was not found in the recordings: in 17 of 18 stops without a car ahead, with openpilot, `v^2 / (2 * wish)` was within 1 m of the real place (median). The 18th had lost a car. The
end of the path is less exact: median 1.7 m too far, in two stops over 30 m. So the end of the path is no measure for the place of the stop.

Replay of 16 recorded stops with a car ahead (12-25 to 12-27), gap 1: 10 rest at 4 to 6 ft (they rested at 17 to 33 ft), at most 2 s under 1.2 m/s. The other 6: the car drove off at a light or sign (2), the model's path ended beyond
the car (2), the car rolled on faster than the truck (1, 30 ft), the car was lost (1).

**Limits.** The truck can roll over a stop line when a car stands up to about 10 m (33 ft) beyond it. A person between the cars: the model must brake harder or Ford must report him. Foot ready.

**The car of a near stop that the camera loses (`NearCar`, after Neon's reviews).** Without a lead the MPC gets a free road, and auto start could drive into the car. So the car of a near stop is
followed from the first tick of the near stop until the truck drives faster than 3 m/s again. While it is lost, the plan stays at a stop and auto start does not fire, by any of its paths. **Only the
near stop starts this** (with the car at most 14 m away, where a departure can be judged), so there is none at a normal speed, and nothing is kept from one stop to the next. It ends only when the
camera sees this car drive off (the limits of auto start), when Ford's object does and the camera has lost it (Ford's own value is 1 m larger, the way of the truck does not count), when the
camera sees it turn off (0.8 m or more farther to the side of the truck than it was and off our path, in 3 frames), with the driver's gas, when
openpilot is off, or above 3 m/s. **Chill, the blinker, the wheel and a lane change do not end it:** CES can go to Chill just because the car is lost, and the truck would roll into it. So a lane change
at under 3 m/s around a lost car needs the gas. A lead is the same car again only within 1.5 m of the old distance and 0.7 m of our path; a car beside us ends nothing. An exception counts as a lost car. **When the car
leaves and no sensor sees it, the truck stays until you press gas.** "Path clear for some seconds" does not end it: behind a seen standing car the model's path never ended beyond 30 m for more than 0.05 s
(431 s at 2 to 10 m), but no recording has a lost car, and the lead and the path come from the same model. Log: `stopNear.hold` in ces_events, `near_car_hold` in the swaglog.
**The near stop and auto start never run at the same time**, in both directions. The second lead ends the near stop when it is 0.3 m nearer or rolls towards us, Ford's object when it is 0.7 m
nearer or nearer than the target.

## Set it while driving: `/data/pnw/stopnear.json`

Any of these keys, read once a second, no restart. No file or no key = the value here. A file that cannot be read, or a bad value (not a number, outside the bounds) = the last good
value, and one error line in the log. With an unknown name in the file, a missing key gets the safer one of its last good value and the value here (a larger distance, a smaller `aim_ft`), and the log names what stays. After a restart there is no last good value: then the value here. Not in the settings menu. The gap and the camera offset together never give less than 2.2 m or more than 6 m (`dRel`), before `aim_ft`, and `model_roll` is at least `model_short`.

| Key | Built in | Bounds | |
|---|---|---|---|
| `gap1_ft` .. `gap4_ft` | 5, 7, 9, 11 | 4 to 20 | ft between the bumpers |
| `camera_offset` | 0.9 | 0.5 to 2 | m, **an estimate**: measure camera to front bumper with a tape, minus 1.52. Too small = the truck stops too near |
| `lead_max_d` | 20 | 5 to 25 | m, the farthest car |
| `model_short`, `model_roll` | 8, 10 | 3 to 15 | m from the end of the model's path to the car, at the start and while it runs. More = more near stops, and more stops over a line |
| `aim_ft` | 0 | 0 to 4 | ft, aims this much nearer than the setting (never under 1.35 m `dRel`). The truck stops too far = larger. Too near = make `gapN_ft` larger |
| `end_decel` | 0.75 | 0.6 to 1.5 | m/s2, the braking of the last 1 m/s. Larger = quicker there and a harder end |
| `start_accel` | 1.0 | 0.6 to 1.2 | m/s2, the start behind a leaving car and of auto start: the ceiling at 0 m/s, and the least of an auto start. 0.6 = the start of before. Above 0.6 it rises by at most 2 m/s3, from the moment that Ford lets the truck go |
| `model_hard`, `model_fall` | -2, 0.6 | -3.5 to -0.5, 0.2 to 2 | m/s2, when the model gets the brake back |

Example: `{"gap1_ft": 6, "camera_offset": 1.1}`

## Log

`ces_events`, `stopNear`: `on`, `nearer` (m), `why` (why not on), `hold`, `set` (values that are not built in), and `stop`, the last stop of the truck: `n` (count since the start), `rest` (`dRel` at rest, m; minus
`camera_offset` = between the bumpers), `ford` (Ford's distance), `gap`, `onS` (s that the near stop was on) and `why` (the three longest reasons against it under 3 m/s, in s). Swaglog: `stop_near`,
`stop_near_rest`, `near_car_hold`.

## The first version (9 and 13 ft), kept for its studies. Numbers and limits here are old

**Owner, 2026-12-27:** "Target 9 feet with the shortest distance that we can put in our gap switch." The big and the small model should behave the same. Later the same day, with the limits at stop lines and persons known: on by default, with an opt-out toggle.

**What it does.** Lightning with openpilot longitudinal, **Experimental only**, **on by default**. Opt-out toggle **Keep Very Safe Distance Behind Cars** (`KeepSafeStopDistance`, default 0; 1 = stops as before). Behind a car that surely
stands, the lead plan (MPC) stops the truck, nearer than its 6 m:

| Setting | Between the bumpers (estimate) | Target (`dRel`) | Rest in simulation from 50 / 80 km/h, before | now | now, without extra drag |
|---|---|---|---|---|---|
| 1 | 2.7 m = 9 ft | 3.6 m | 8.2 to 8.4 / 7.8 to 8.0 m | 4.6 / 4.5 m | 3.8 / 3.7 m |
| 2 | 4.1 m = 13 ft | 5.0 m | as above | 7.6 / 7.3 m | 5.2 / 5.1 m |
| 3, 4, or setting unknown | as before | as before | as before | as before | as before |

**So expect about 12 ft and more at setting 1, not 9 ft.** The target is the lead plan's own stop distance, nothing is added for the drag. "Extra drag" is the creep term of opendbc
(up to 0.6 m/s2 more braking under 3 m/s). The recordings show that the truck has it, but not for a wish between -0.3 and 0.2 m/s2. An earlier version aimed 1.1 m nearer to make up for
it: 3.6 m with the drag, but 2.9 m without. Since 2026-12-28 `aim_ft` does it again, with a live value.

The toggle is read once a second, also while driving. Not readable, missing or damaged = no near stop, with a line in the log
and `why` = `toggleUnreadable`. Toggle ON (`why` = `toggle`) = the same plan as before number for number, and nothing is counted.
Chill, stock ACC, the Tesla and every other car: unchanged; the row is greyed there.

**The offset is an estimate.** `dRel` takes 1.52 m from the camera to the front bumper on every car. On this truck it is probably 0.8 to 1.1 m more.
`CAMERA_OFFSET` = 0.9 in `stopnear_pnw.py` holds it. Measure camera to front bumper with a tape, minus 1.52 = the new value.

### How it works

`StopNear` runs before the lead plan and has no acceleration of its own. It says only on or off, and how many metres nearer. While it is on:

1. The model's acceleration and stop are left out of `combine_stop_plan`. The result is always the lead plan or the plan as before.
2. `LongitudinalMpc.update(nearer=...)` sees the car up to 2.4 m farther (5 m/s ramp; **at once back to 0 when the rule is not on**). The solver code is the same, and with 0 the plan is the same number for
   number. The danger zone moves with it (4.5 m to 2.1 m at a standstill). **The crash count and the collision warning keep the real car.**
3. The lead plan's cost on a change of its acceleration is off (`set_weights`). With it the plan keeps the braking until the truck stands, at 7.4 to 7.8 m.

### When

From 3.0 down to 0.3 m/s (6.7 to 0.7 mph). All of this must be true for 0.5 s:

- **A standing car right in front:** camera lead at most 12 m ahead, probability 0.9 or more, at most 0.7 m from the model's path, speed -0.3 to 0.5 m/s, no step
  over 1.5 m.
- **Ford's camera sees it too:** its own lead object (`fordLeadDist`) is there, not more than 1 m nearer and not more than 3 m farther (recorded: 0.6 nearer to 2.1
  farther). No object, no message or an object farther away = no near stop.
- **The model stops for this car:** its path ends 1 to 7 m before the car at the start, 1 to 9.5 m while it runs. **With the big model driving, both paths must** (`pathEnd` in
  `CustomReserved6`; not known = no near stop).
- openpilot fully enabled, no pedal, no turn signal, no lane change, steering wheel within 45 degrees, no forced slow-down, all messages good.

**What ends it, at once, with the model's plan back:** any of these. And for the whole stop, until the truck was faster than 3.0 m/s again: the model's wish falls by more than
0.45 m/s2 in 1 s or is under -1.25 m/s2 (-1.4 before; 12-27 08:56:19, just after the gas pedal, is lost by it, with -1.2 half of the near stops); Ford reports a pedestrian or an unknown object (`fordObstacle`); stock FCW or AEB, `hardBrakePredicted`, the crash count. These
count also in a tick with a bad message, in Chill or with a pedal pressed.
There is no extra hold for a lost car: the model still wants to stop there. No recording shows that it would release.

An exception: the plan as before for the rest of the drive, one line in the log, `why` = `error`. A dead `carStatePnw`: `why` = `noFordMsg` and one line in the log.

### How it knows that the model stops for this car, and what the limit costs

`modelV2.position.x[-1]` (the end of the 10 s path) against the car's rear (`dRel` + 1.52 m). Recorded: 4.4 to 8.4 m, both models within 1.5 m of each other in most stops.
**A line with a car that stands behind it cannot always be told from a stop for the car.** Then the truck rolls over the line. No value above 6 m closes it:

| `MODEL_SHORT` | Recorded frames: starts (16 stops of openpilot with a lead) | Closed loop of 35 recorded stops: starts / rest under 6 m / rest at 4.7 m or less | Rolls over a line with a car up to this far beyond the stop: 50 km/h, small / 30 km/h, big |
|---|---|---|---|
| 6.0 | 2 | 1 / 1 / 1 | 7.0 m / never |
| 6.5 | 4 | 5 / 5 / 1 | 8.0 m / never |
| **7.0** | 4 | 10 / 8 / 1 | 8.5 m / never |
| 7.5 | 7 | 20 / 13 / 2 | 8.5 m / 6.0 m |
| 8.0 | 8 | 24 / 16 / 3 | 9.0 m / 7.0 m |

"Up to this far beyond the stop" is from where the truck would stand for the line (run with the 1.1 m of the earlier version; the start is the same). The recorded stops hold no line with a car behind it, so how often this happens is not known.

### Limits

- **It seldom reaches the target.** The 10 replayed stops that start rest at 4.6 to 6.2 m, median 5.7 (before 5.9 to 8.2, median 7.3).
- Setting 2 without the extra drag and with a late start: up to 0.5 m nearer than its 5.0 m, that is how exact the lead plan is. Setting 1 stays at 3.9 m or more there.
- **From 30 km/h the simulated truck stands at 9 m as before:** the model's path ends too far before the car.
- A line with a car behind it: the table above.
- **A person between the cars:** the truck still rolls, with 0.4 to 1 m/s, where it stood before. Then the model must brake harder (0.45 m/s2 more in 1 s, or -1.25), or
  Ford must report him. A smaller reaction of the model is not enough. Foot ready.
- Camera 2 m too far: no near stop when Ford's object is right. If both are wrong, 2.6 m `dRel` at rest, about 1.7 m between the bumpers.
- Noise of 0.3 m and 0.15 m/s: the rule stops and starts, 4.6 to 6.4 m at rest, with steps of up to 0.6 m/s2 in the wish.
- If the truck has already stopped far away, because the car ahead rolled on, it stays there.
- The roll takes about 6 s more per stop.

### Simulation and replay (no road test)

Real planner and speed controller, creep braking, 0.35 s reaction, imitated driving model. The truck delivers what openpilot sends at 0.4 to 3 m/s (16 recorded
drives, -0.3 to -1.8 m/s2, median within 0.2); there is no recording for a wish between -0.3 and 0.2, where it rolls. A replay cannot prove the end position. About half
of the recorded stops are from qlogs, with an imitated path end.

Smallest `dRel`, before in brackets: cut-in at 3 m with 2.4 m/s 0.96 m (0.96); cut-in at 4 m 3.3 m (3.6); cut-in at 3 m while it rolls 2.6 m (3.0); lost lead, one tick without a lead or
a gas tap 6.8 m (8.2); car rolls back 0.5 m at rest 4.1 m (7.7); car brakes with 3.5 m/s2 in front 9.2 m (9.2); person while it rolls, model at -3: 0.2 m farther. No contact and
no collision warning in any case.

### How others do it (fetched 2026-12-27)

- commaai `master` `8acf04083f`, BluePilot `bp-dev` `e689f92af1`, sunnypilot `master` `0e7e5be194`: fixed 6 m, no setting, the model can always stop earlier.
- StarPilot `0b2061df` (`radard.py`) and FrogPilot `bf17938cf9`: "increase stopped distance". In StarPilot it takes metres off the lead's `dRel`, only to stand farther, and for the collision warning too. We use the
  same idea, move the lead and not the solver, but inside the lead plan after the copy for the collision warning.
- zoompilot `develop` `10c075371`: `radar_stop.py` 4 m in the solver, `roll_in.py` gives the last metres to the lead plan, log only since `40e601fb6`. We took from it that the
  lead plan does the roll and that the model's sudden braking wins.

### Log

`ces_events` / `StopGoStatus`: `stopNear` = `on`, `nearer` (m), `why` (why not). Swaglog event `stop_near` at the start and end, with the path ends.
Tests: `test_stopnear_pnw.py`; the path end of the big model: `test_switch.py`.
