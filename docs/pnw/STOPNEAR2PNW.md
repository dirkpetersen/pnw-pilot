---
updated: 2026-12-27
status: branch stopnear2pnw, not pushed, never run in the truck
---

# stopnear2pnw: stop near behind a standing car, by the truck's gap button

**Owner, 2026-12-27:** "Target 9 feet with the shortest distance that we can put in our gap switch." The big and the small model should behave the same.

**What it does.** Lightning with openpilot longitudinal, Experimental and Chill. Behind a car that surely stands, the truck rolls up slowly to:

| Setting | Between the bumpers (estimate) | Planner target (`dRel`) | Rest in simulation (`dRel`) |
|---|---|---|---|
| 1 | 2.7 m = 9 ft | 3.6 m | 3.9 m |
| 2 | 4.1 m = 13 ft | 5.0 m | 5.3 m |
| 3 | 5.5 m = 18 ft | 6.4 m | 6.7 m |
| 4, or setting unknown | as before, about 6.9 m = 23 ft | as before | as before |

There is no toggle: setting 4 is the way back. Stock ACC, the Tesla and every other car: unchanged.

**The offset is an estimate.** `dRel` takes 1.52 m from the camera to the front bumper on every car. On this truck it is probably 0.8 to 1.1 m more.
`CAMERA_OFFSET` = 0.9 in `stopnear_pnw.py` holds it. Measure camera to front bumper with a tape, minus 1.52 = the new value.

## The rule

From 2.5 down to 0.3 m/s (5.6 to 0.7 mph), the room up to the target sets the speed: at most 1 m/s held, then a soft end with about 0.4 m/s2.
It replaces the lower of model and lead plan. The rule is in the planner, after the choice of the model, so it is the same for both models. All of this
must be true for 0.5 s:

- **A standing car right in front:** camera lead at most 12 m ahead, probability 0.9 or more, at most 0.7 m to the side, speed -0.3 to 0.5 m/s, no step
  over 1.5 m.
- **Ford's camera sees it too:** its own lead object (`fordLeadDist`) is there and not more than 1 m nearer. No object, no message or a dead 0x3D7 = no
  near stop, so a dead one never looks like "all clear". The nearest of both leads and Ford's object counts.
- **The model stops for this car** (start only): its path ends 1 to 8 m before the car. See the numbers below.
- **The lead plan does not brake hard:** softer than -1.0 m/s2. The rule asks for at most 0.6 m/s2 more than the lead plan (in simulation at most 0.54).

**What ends it, at once:**

- For the whole stop, until the truck was faster than 2.5 m/s again: the model's wish falls by more than 0.45 m/s2 in 1 s or is under -1.4 m/s2 (in Chill too);
  Ford reports a pedestrian or an unknown object (`fordObstacle`); stock FCW or AEB, `hardBrakePredicted`, the lead plan's crash count (it comes before FCW).
- One of the conditions above is gone: the plan as before, and 0.5 s again.
- **The camera loses the car, or is not sure of it:** brake with 1 m/s2 and stay, until it was seen clearly for 0.5 s, at most 3 s. In Chill also at rest. One tick
  of a lead does not end it. One bad message costs 1 s of it, 3 in a row or the driver's pedal end it.
- Gas, brake, not `enabled` (soft disable, driver override), a start by itself, forced slow-down, bad or old input: the plan as before.
- An exception: the plan as before for the rest of the drive, one line in the log (`stopnear2pnw: step FAILED`).

Nearer than the target it brakes and stops. At a standstill it does nothing, so noise cannot make the truck creep.

## How it knows that the model stops for this car

`modelV2.position.x[-1]` (the end of the 10 s path) against the car's rear (`dRel` + 1.52 m), recorded 2026-12-25 to 12-27:

| 54 stops with rlog | Path end before the car, at 2.5 / 1.5 / 0.6 m/s |
|---|---|
| 12 of openpilot behind a car, both models | 1.5 to 7.8 / 4.0 to 8.3 / 2.4 to 9.8 m |
| 12-26 15:43:02, 12-27 11:02:19 and 11:59:20: path open, the car drove off or only the big model braked | end is beyond the car |
| 3 without a near car, but one far ahead (12-26 16:26:51, 12-27 08:51:09, 10:20:55) | 13 to 31 m |
| 30 without any car (19 of openpilot) | no lead: the rule cannot start |
| 6 by the driver behind a car | not used |

The limit is 8 m, only for the start: a truck that rolls at 1 m/s has a path of 1 to 2 m whatever it stops for. It costs some near stops.
**A line with a car that stands less than about 9 m behind the place where the truck would stop cannot be told from a stop for the car.** There the truck rolls
over the line. There is no such stop in the recordings.
The path is always the small model's. If the big model stops and the small one does not, there is no near stop.

Ford's lead object was there in every tick of the 6 stops of openpilot behind a car since it is recorded (12-27), except 0.24 s; 0.6 m nearer to 2.1 m farther
than the camera's.

**Unchanged:** the lead plan (MPC), its 6 m, its danger zone and the collision warning, at every speed; and every stop without a car ahead.

## Why not a smaller STOP_DISTANCE

Tried first, in the closed loop, with 3.6 m in the lead plan: the truck stopped at 7.0 instead of 7.2 m in Chill. Three things hold it back: the
model's own braking, the cost on a change of acceleration in the solver (at 9 m and 0.6 m/s it still asks for -0.3), and the creep braking of opendbc
(up to 0.6 m/s2 more below 3 m/s). That is also why `stopgap2pnw` did so little.

## How others do it (fetched 2026-12-27)

- commaai `master` `8acf04083f`, BluePilot `bp-dev` `fa79ea52ac`: fixed 6 m, the model can always stop earlier.
- zoompilot `develop` `10c075371`: `radar_stop.py` 4 m in the solver, `roll_in.py` gives the last metres to the lead plan, log only since `40e601fb6`: its Mazda
  rolled on at 0.9 m/s after a gas tap although -1.2 was asked. **Our truck does not:** 12-27 08:56:15 and 10:29:52, 0.25 to 0.5 s after the pedal the
  braking is there. We took from it: 1 m/s roll, "the model's sudden braking wins".

## Limits

- Camera 2 m too far: no near stop when Ford's object is right. If both are wrong, 1.9 m `dRel` at rest, about 1 m between the bumpers.
- **A person between the cars:** the truck still rolls at 1 m/s where it stood before. Then the model must brake harder (0.45 m/s2 more in 1 s, or -1.4), or
  Ford must report him. A smaller reaction of the model is not enough. Foot ready.
- If the truck has already stopped far away, because the car ahead rolled on, it stays there.
- A line with a car less than about 9 m behind it: see above.
- After a stop that did not become a near one (a reason that ends it "for the whole stop"), also the next stop of a slow queue is as before, until 2.5 m/s.
- Chill: a car lost for longer than 3 s: the truck starts again, as before, but from nearer.
- The roll takes about 5 s more per stop.

## Simulation and replay (no road test)

Real planner and speed controller, creep braking, 0.35 s reaction, imitated driving model. An open or half open replay cannot prove the end position.

- 30, 50, 80 km/h behind a standing car, both models and Chill: 3.9 m `dRel` at setting 1 (before 7.2 to 9.2 m). No collision warning.
- 36 of 39 recorded stops behind a car, 12-25 to 12-27, could be replayed (closed loop; 21 of them from qlogs, with an imitated path end). 18 come to
  3.1 to 4.1 m `dRel`. In 7 the car drove off during the rule. 11 stay as before: 5 path end too short, 5 the model brakes, 1 the car moves. 12-26 12:14:19,
  12:17:07 and 14:29:15 came near without the path condition.
- The recorded messages through the real planner: 20 stops of openpilot without a near car are identical in every frame. The rule starts in 6 of the 12 with a car.
  Not on 12-26 16:08:28 (path end 8.0 m) and 12-27 08:56:19 (the wish fell just after the gas pedal), which the closed loop brings near.
- Smallest `dRel`: cut-in at 3 m with 2.4 m/s 0.96 m, cut-in at 4 m 1.87 m, gas tap at 6 m with 2.4 m/s 3.58 m, all three as before; car rolls back 0.5 m 3.6 m; car
  brakes with 3.5 m/s2 in front 5.25 m; car lost while rolling, by radard's own filter, also with a flicker or a bad message: 4.4 to 5.1 m.
- Noise of 0.3 m and 0.15 m/s: 2 of 4 runs stay at 7.5 and 8.9 m, because the rule was interrupted once and then the path condition holds it back.

## Log

`ces_events` / `StopGoStatus`: `stopNear` = `on`, `stopM` (target, `dRel`), `why` (why not). Swaglog event `stop_near` at the start and end.
Tests: `test_stopnear_pnw.py`.
