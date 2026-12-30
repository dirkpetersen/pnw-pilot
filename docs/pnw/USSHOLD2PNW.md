---
updated: 2026-12-30
status: built on usshold3pnw, not driven yet
---

# usshold3pnw: the front ultrasonic sensors of the Tesla hold a start

**Why.** The radar and the camera can both lose a car that stands close in front of us. Auto start then waits 4 s (`carLost`, AUTOSTART2PNW.md); after that only the
model held the car. And before a start without a car ahead (green light, full stop) nothing looked for a thing that is very close.

**Credit.** The idea and the layout of the signal are from GitHub user **davidadamjeff** (`ussfront_se.py` and `uss_pnw.py` in the fork `davidadamjeff/pnw-pilot`,
MIT licence). That code replaces the distance of the lead, for its driver's car on bus 0. The code here is our own and does something else: it only holds a stop.

**The rule.** While the car stands (up to 0.1 m/s) and openpilot drives, the plan stays a stop as long as the front centre sensors see something nearer than 4.5 m, and
0.5 s longer. This covers every automatic start: auto start, the start after a full stop, and the model or the MPC alone, in Experimental and in Chill.

- It never brakes a moving car, never asks for more braking than the plan, and never starts the car.
- **A car ahead that drives off** ends it at once: the camera and the radar see it (`modelProb` 0.5 or more), it does 0.3 m/s or more, and it is at most 2.5 m
  farther than what the sensors see. That also counts for the next 3 s, if the radar loses it. When it stands again, the hold is back.
- **The accelerator always wins**, in the same tick.
- The green light alert waits during the hold, so the start comes when the way is free (0.5 s later).
- **Stuck sensor.** Something close for 30 s of driving faster than 5 m/s, without one free value, is dirt or a fault: no hold until the first free value. Logged.
- **No message** for 0.5 s, an invalid `carStatePnw`, or an error in the code: no hold, everything as before. Logged (once a drive in opendbc).

There is no time limit while the thing is there: a car that stands for a minute is a good reason. If the driver sees a free way, the accelerator starts the car.
No text on the screen says why the car waits; the log does.

**Which cars.** `PnwVehicle.front_sonar`: Tesla Model S HW3 with openpilot longitudinal. Nothing changes on the Lightning. No toggle: it can only hold a stop. No panda change, nothing is
sent on CAN.

## The signal

0x20E on the chassis bus (bus 1), 25 Hz, `PNW_sonarFront` in `tesla_can.dbc`. Six values of 9 bits from bit 0 on, little endian, cm; 500 = nothing. Then a counter of 2 bits and a
checksum (sum of the bytes before + 0x10), right in all 2979 frames that were looked at. Buses 4 and 6 also have a 0x20E at 10 Hz; that is not used.

Checked in 362 rlog segments of this car (Aug 15 to Dec 29, 5.7 h, 2027 s of standing in Drive):

| Question | Result |
|---|---|
| Which sensors are front centre? | 2 and 3. Behind a standing car both see it, and their nearer value is 0.13 to 0.19 m less than the radar's from 2.5 to 4.6 m |
| How far? | Up to about 4.7 m. A car at 4.5 m by radar: 100 % of the values. At 5.0 m: 1 % |
| Do they lose a standing car? | Seen by camera and radar at up to 4.6 m: 99 % of 8862 values have it, and the hold is there 99.3 % of the time |
| 0 and 511 | Never seen |
| 1 cm | Outer sensors: often, in a garage beside a wall. Centre ones: almost only with other values under 20 cm around them, so it is really close |
| At speed | Over 5 m/s: 397 times something nearer than 4.5 m for over 0.6 s, up to 23 s on a highway, where no car was that near (probably spray or wind). So nothing here acts on a moving car, and the limit for "stuck" is 30 s |
| Empty red light | No car within 7 m, 1211 s: the hold would be there 33 s, 44 times, mostly 1 s (cars and people that cross). Longest 9.7 s, on a parking lot |

**One sensor alone** counts only from 0.21 to 2 m. A car farther away is seen by both. Alone there: an echo of a car beside us, 16 cm with 10 m of free road (2026-12-20 18:48:28), and
2.8 m for 2 s while the car ahead drove off normally (2026-10-26 20:07:38), which would have cost a second. A thin thing at 2 to 4.5 m that only one sensor sees does not hold.

**Cars that drive off.** From the first 0.3 m/s to 0.5 m/s it took 0.1 to 0.9 s, and the sensors were free 0.8 to 3.0 s after the start of the movement, for cars that did not
stop again. During that time the radar said up to 2.1 m more than the sensors, which are slower.

**Replay of the rule** on all logs, as if engaged: 109 starts from a stop of over 1 s. In 8 of them openpilot drove, and none of these would have waited. 19 of the others would
have been held; 16 of them began with the driver's accelerator, which wins, and the other 3 were on parking places without openpilot. "Stuck" never came. No log has the case that this is for, a close
standing car that radar and camera lose for over 4 s while openpilot drives.

**Log.** `sonar` in `StopGoStatus` and `ces_events`: `d` (m, 99 = nothing, none = no message), `hold`, `block` (it holds the car against a plan that wants to go), `n` (count), `stuck`.
Cloudlog `sonar_hold` at each such start. `auto.why` = `sonar`. The value itself is `carStatePnw.frontSonar`.

**To look at on the road:** a start that comes late behind a car (`block` with a car ahead that moves), and holds in rain or with dirt on the bumper.

Code: `openpilot/selfdrive/controls/lib/usshold_pnw.py` (constants at the top), `opendbc/car/tesla/carstate.py:_read_sonar`. Tests: `test_usshold_pnw.py` in both repos.
