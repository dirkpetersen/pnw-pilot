---
updated: 2026-12-27
status: branch stopnear2pnw, never run in the truck
---

# stopnear2pnw: stop near behind a standing car, by the truck's gap button

**Owner, 2026-12-27:** "Target 9 feet with the shortest distance that we can put in our gap switch." The big and the small model should behave the same.

**What it does.** Lightning with openpilot longitudinal, **Experimental only**. Behind a car that surely stands, the lead plan (MPC) stops the truck, nearer than its 6 m:

| Setting | Between the bumpers (estimate) | Target (`dRel`) | Rest in simulation (`dRel`), from 50 / 80 km/h |
|---|---|---|---|
| 1 | 2.7 m = 9 ft | 3.6 m | 3.7 / 3.6 m |
| 2 | 4.1 m = 13 ft | 5.0 m | 4.9 / 4.8 m |
| 3 | 5.5 m = 18 ft | 6.4 m | 8.0 / 7.7 m: nearly as before, see Limits |
| 4, or setting unknown | as before, about 6.9 m = 23 ft | as before | as before, 8.7 to 9.3 m |

There is no toggle: setting 4 is the way back. Chill, stock ACC, the Tesla and every other car: unchanged.

**The offset is an estimate.** `dRel` takes 1.52 m from the camera to the front bumper on every car. On this truck it is probably 0.8 to 1.1 m more.
`CAMERA_OFFSET` = 0.9 in `stopnear_pnw.py` holds it. Measure camera to front bumper with a tape, minus 1.52 = the new value.

## How it works

`StopNear` runs before the lead plan and has no acceleration of its own. It says only on or off, and how many metres nearer. While it is on:

1. The model's acceleration and stop are left out of `combine_stop_plan`. The result is always the lead plan or the plan as before.
2. `LongitudinalMpc.update(nearer=...)` sees the car up to 3.5 m farther (5 m/s ramp, both ways; at once back to 0 when the model keeps the brake). The solver code is the same, and with 0 the plan is the same number for
   number. The danger zone moves with it (4.5 m to 1.0 m at a standstill). **The crash count and the collision warning keep the real car.**
3. The lead plan's cost on a change of its acceleration is off (`set_weights`). With it the plan keeps the braking until the truck stands, at 7.4 to 7.8 m.

`EARLY` = 1.1 m: the truck stands this much before the lead plan's own distance (closed loop, creep braking of opendbc included).

## When

From 3.0 down to 0.3 m/s (6.7 to 0.7 mph). All of this must be true for 0.5 s:

- **A standing car right in front:** camera lead at most 12 m ahead, probability 0.9 or more, at most 0.7 m from the model's path, speed -0.3 to 0.5 m/s, no step
  over 1.5 m.
- **Ford's camera sees it too:** its own lead object (`fordLeadDist`) is there and not more than 1 m nearer. No object or no message = no near stop.
- **The model stops for this car:** its path ends 1 to 7 m before the car at the start, 1 to 9.5 m while it runs. **With the big model driving, both paths must** (`pathEnd` in
  `CustomReserved6`; not known = no near stop).
- openpilot fully enabled, no pedal, no turn signal, no lane change, steering wheel within 45 degrees, no forced slow-down, all messages good.

**What ends it, at once, with the model's plan back:** any of these. And for the whole stop, until the truck was faster than 3.0 m/s again: the model's wish falls by more than
0.45 m/s2 in 1 s or is under -1.4 m/s2; Ford reports a pedestrian or an unknown object (`fordObstacle`); stock FCW or AEB, `hardBrakePredicted`, the crash count.
There is no extra hold for a lost car: the model still wants to stop there. No recording shows that it would release.

An exception: the plan as before for the rest of the drive, one line in the log, `why` = `error`. A dead `carStatePnw`: `why` = `noFordMsg` and one line in the log.

## How it knows that the model stops for this car, and what the limit costs

`modelV2.position.x[-1]` (the end of the 10 s path) against the car's rear (`dRel` + 1.52 m). Recorded: 4.4 to 8.4 m, both models within 1.5 m of each other in most stops.
**A line with a car that stands behind it cannot always be told from a stop for the car.** Then the truck rolls over the line. No value above 6 m closes it:

| `MODEL_SHORT` | Recorded frames: starts (16 stops of openpilot with a lead) | Closed loop of 35 recorded stops: starts / rest at the target (under 4.6 m) | Rolls over a line with a car up to this far beyond the stop: 50 km/h, small / 30 km/h, big |
|---|---|---|---|
| 6.0 | 2 | 1 / 1 | 7.0 m / never |
| 6.5 | 4 | 6 / 3 | 8.0 m / never |
| **7.0** | 4 | 11 / 6 | 8.5 m / never |
| 7.5 | 7 | 21 / 12 | 8.5 m / 6.0 m |
| 8.0 | 8 | 25 / 15 | 9.0 m / 7.0 m |
| 8.5 | 9 | 25 / 15 | not run |

"Up to this far beyond the stop" is from where the truck would stand for the line. The recorded stops hold no line with a car behind it, so how often this happens is not known.
The recorded messages through the real planner (20 drives): the plan changes only in 4 stops behind a near car (12-26 15:43:38, 12-27 08:56:19, 10:29:54,
10:50:33). Every other frame is identical.

## Limits

- **It does not always reach the target.** When the rule starts late, the lead plan brakes on to a stop at 5 to 6 m. The replay of the 11 stops that start: 3.4 to 5.8 m.
  Nearer than the target is not possible without a wrong distance.
- **Setting 3 changes little:** the truck is slower than 0.3 m/s before 0.7 m nearer has an effect.
- **From 30 km/h the simulated truck stands at 9 m as before:** the model's path ends too far before the car.
- A line with a car behind it: the table above.
- **A person between the cars:** the truck still rolls, with 0.4 to 1 m/s, where it stood before. Then the model must brake harder (0.45 m/s2 more in 1 s, or -1.4), or
  Ford must report him. A smaller reaction of the model is not enough. Foot ready.
- Camera 2 m too far: no near stop when Ford's object is right. If both are wrong, 1.7 m `dRel` at rest, about 0.8 m between the bumpers.
- Noise of 0.3 m and 0.15 m/s: the rule stops and starts, 3.6 to 5.8 m at rest, with steps of up to 0.7 m/s2 in the wish.
- If the truck has already stopped far away, because the car ahead rolled on, it stays there.
- The roll takes about 6 s more per stop.

## Simulation and replay (no road test)

Real planner and speed controller, creep braking, 0.35 s reaction, imitated driving model. The truck delivers what openpilot sends at 0.4 to 3 m/s (16 recorded
drives, -0.3 to -1.8 m/s2, median within 0.2); there is no recording for a wish between -0.3 and 0.2, where it rolls. A replay cannot prove the end position. About half
of the recorded stops are from qlogs, with an imitated path end.

Smallest `dRel`, before in brackets: cut-in at 3 m with 2.4 m/s 0.96 m (0.96); cut-in at 4 m 3.2 m (3.6); cut-in at 3 m while it rolls 2.4 m (3.0); lost lead, one tick without a lead or
a gas tap 6.2 m (8.2); car rolls back 0.5 m at rest 3.2 m (7.7); car brakes with 3.5 m/s2 in front 9.2 m (9.2); person while it rolls, model at -3: 0.3 m farther. No contact and
no collision warning in any case.

## How others do it (fetched 2026-12-27)

- commaai `master` `8acf04083f`, BluePilot `bp-dev` `e689f92af1`, sunnypilot `master` `0e7e5be194`: fixed 6 m, no setting, the model can always stop earlier.
- StarPilot `0b2061df` (`radard.py`) and FrogPilot `bf17938cf9`: "increase stopped distance". In StarPilot it takes metres off the lead's `dRel`, only to stand farther, and for the collision warning too. We use the
  same idea, move the lead and not the solver, but inside the lead plan after the copy for the collision warning.
- zoompilot `develop` `10c075371`: `radar_stop.py` 4 m in the solver, `roll_in.py` gives the last metres to the lead plan, log only since `40e601fb6`. We took from it that the
  lead plan does the roll and that the model's sudden braking wins.

## Log

`ces_events` / `StopGoStatus`: `stopNear` = `on`, `nearer` (m), `why` (why not). Swaglog event `stop_near` at the start and end, with the path ends.
Tests: `test_stopnear_pnw.py`; the path end of the big model: `test_switch.py`.
