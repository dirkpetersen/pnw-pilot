---
updated: 2026-12-26
status: branch stopgap2pnw, not pushed, never run in the truck
---

# stopgap2pnw: the gap button also sets the distance to a stopped car

**What it does.** With openpilot longitudinal (Alpha Long) the Lightning stops behind a car at a distance that follows the truck's own gap setting.

| Setting | Stop distance |
|---|---|
| 1 | 4.0 m (13 ft) |
| 2 | 4.67 m (15 ft) |
| 3 | 5.33 m (17 ft) |
| 4, or setting unknown | 6.0 m (20 ft), as before |

Stock ACC, the Tesla and every other car drive as before. There is no toggle: setting 4 is the way back.

**It works only where the lead plan (MPC) makes the stop.** In Experimental the lower of two plans counts: the lead plan and the driving model's own.
When the model wants to stop earlier, the truck stops there, at every setting. This change does not touch the model's stop: it is the same one that
stops for a light or a stop line. `ces_events` shows who made the stop: `e2eStop` true with `mpcStop` false = the model.

## How it works

`STOP_DISTANCE` = 6.0 is compiled into the solver. So the solver stays, and the lead obstacle is moved away by the difference
(`PnwVehicle.truck_gap_stop_bonus`, then `stop_bonus` in `long_mpc.update`). Only real leads are moved.

1. **Speed.** All of it below 2 m/s, nothing above 4 m/s, a straight line between. Above 4 m/s the plan is bit-identical to before. 2 to 6 m/s gave the
   same stops in simulation, but 0.1 to 0.25 m less room at a cut-in.
2. **When it may exist.** Only while openpilot controls the speed (not off, no gas or brake override, not the tick of SET, no forced slow-down), with
   radar, car, model and control messages alive and valid, and with finite numbers. Else the stop distance is 6 m on the same tick. The same at once
   behind another car: the lead is 1.5 m nearer than when it was last seen.
3. **When it may grow.** Only behind a lead that was there on the tick before too, above 0.3 m/s, and while openpilot does not brake harder than 1 m/s2.
   Then it grows with 1 m per second. Else it holds or falls. It falls with 1 m per second: a longer setting, a lost setting, no lead, more speed.
4. **Too near.** When the lead is nearer than the stop distance in force, the change goes away, 2 m per metre: with setting 1 at 3 m the plan is the old one.
5. **Standstill.** Behind a stopped car the place where the truck stands is the stop distance.
   So the truck does not creep up when it stopped at 6 m, and a press of the gap button at a standstill moves nothing. The new setting
   counts from the next time the truck rolls. A short gas press at a standstill makes the truck roll: it can then close up to the new distance.

**Hard braking holds, it does not give room back.** A change that was already there stays while openpilot brakes hard. Giving it back in the middle of
a hard stop would ask for even more brake at that moment. A lead that comes nearer takes it away by rule 4.

**Unknown setting.** The last one stays for 5 s, then 6 m. The error line of [FORDGAP2PNW.md](FORDGAP2PNW.md) says it, once per loss.

**Log.** `ces_events` has `gapStop`: the stop distance in force, in metres (6.0 on the Tesla).

## Safety room

- **Danger limit of the solver:** 0.75 of the wanted distance. At a standstill it now starts at 3.5 m real distance with setting 1 (before 4.5 m):
  rule 4 is already at work there. The room between the stop and this limit is 0.5 m (before 1.5 m).
- **Collision warning:** it uses the real distance, not the moved one. It comes at 0.25 m, so 3.75 m are left at setting 1 (before 5.75 m).
- **Camera error.** The Lightning's lead comes from the camera only. A camera that reads 1 m too far leaves 3 m at setting 1, 2 m too far leaves 2 m.
- **Camera position (not measured).** openpilot takes 1.52 m from the camera to the front bumper on every car (`RADAR_TO_CAMERA`). On this truck it is
  probably more. Each 0.5 m more makes the real gap 0.5 m smaller than the numbers here, today too. Measure it once with a tape at the first stop.

## Simulation (`test_stopgap_pnw.py`, no road test)

Stop behind a standing car, brakes act at once. In brackets: before.

| From | Setting 1 | Setting 2 | Setting 3 |
|---|---|---|---|
| 5 m/s | 4.3 m (6.0) | 4.9 m (6.0) | 5.6 m (6.1) |
| 10 m/s | 4.4 m (5.6) | 4.8 m (5.6) | 5.3 m (5.8) |
| 15 m/s | 4.4 m (5.3) | 4.7 m (5.3) | 5.1 m (5.6) |
| 20 m/s | 4.5 m (5.1) | 4.6 m (5.1) | 5.1 m (5.4) |

- **Braking:** the hardest braking is the same as before or up to 0.02 m/s2 less (setting 1: -0.75 / -1.33 / -1.68 / -1.91), and not harder below 2.5 m/s.
- **Lead that brakes with 3.5 m/s2 to a stop:** the closest distance with setting 1 is 3.91 m (3.94) from 45 mph, and the same as before from 62 and
  74 mph (3.35 m, 2.72 m). Setting 2: at most 0.06 m less. Setting 3: up to 0.3 m less (4.90 m, before 5.21).
- **Cut-in at 3 m/s, the other car then stands at once:** 3 m ahead: closest 1.2 m (1.3). 4.5 m: 2.3 m (2.4). 6 m: 3.2 m (3.3).
- **The whole change gone on one tick** (rule 2): no jolt, the solver answers slowly. Steady behind a car at 1 to 3 m/s: at most -0.12 m/s2. At 0.7 m/s the truck stops softly instead
  of rolling on. In the last
  metres behind a stopped car: brake as without it (-0.75 at 2 m/s, -0.50 at 1 m/s), stop up to 1.1 m earlier. Standing: the truck does not move.
- **Gap pressed 4 to 1 while stopping:** at 2 m/s it stops at 4.7 m, at 1 m/s at 6.0 m: too late for this stop.

## How others do it (code read 2026-12-26, after a fetch)

- **openpilot** `master` `8acf04083f`, **BluePilot** `bp-dev` `9397a34e58`, **sunnypilot** `master` `2cad5d01de`: fixed 6.0 m.
- **zoompilot** `develop` `10c075371` (`radar_stop.py`, Mazda): 4 m, also by moving the obstacle. First version `a547f904d` (2026-12-11). Later the same day:
  `c3b106c76` only when radar and camera agree; `6c3b4ce39` only at creep speed, because a late radar match gave the 2 m in the middle of a
  stop and the car stopped 2.5 m behind the other; `8f945f76c` roll in behind a stopped lead. We took: moved obstacle, no growth while braking harder than 1 m/s2, none below
  0.3 m/s, slow change. Not taken: "radar and camera agree", the Lightning gives openpilot no radar.
  `eb9ecff19` (2026-12-18): in Experimental the model ended the stop at 5.8 m (median of 39), so the 4 m were never used. They let the lead plan take the last
  metres, and switched that off again the same day (`40e601fb6`, `roll_in.py`): after a gas tap the car crept up to 3.1 m and the driver braked.
- **FrogPilot** `FrogPilot` `bf17938cf9` (2026-10-31, `radard.py`) and **StarPilot** `StarPilot` `0b2061df` (2026-11-17, `radard.py`): "Increase Stopped Distance"
  takes a fixed number of feet off the lead's distance. It can only make the gap longer, and it does so at every speed. Not used.

## Experimental: the first drives with the big model

10 of 10 openpilot stops behind a car on 2026-12-26 were made by the model, 6.4 to 9.0 m behind it by the camera. So this change does nothing there.
Replay (qlogs): with the lead plan deciding below 2 m/s and setting 1, they would have ended 0.4 to 1.4 m closer (5.8 to 8.3 m), because the truck brakes harder
than asked at walking speed. If it braked as asked: 4.2 to 5.8 m. An exception "the model brakes harder than 1 m/s2" is of no use: it did that in all 10.
Decision 2026-12-26: not built.

## Not checked

- The truck. The simulation has no camera errors except noise, and brakes that act at once or after 0.4 s.
- The truck brakes about 0.3 m/s2 harder than asked below 2 m/s (median of 179 points, 2026-12-26). It will then stop farther away than in this table.
