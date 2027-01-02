---
updated: 2026-12-29
status: on by default on every car with openpilot longitudinal (autostartall3pnw, 2026-12-28); first Tesla drive 2026-12-28 22:49 PT, 4 starts; tuning on the road
---

# autostart2pnw: the car starts by itself from a stop

**Why.** The model often says "stop" for seconds after the light is green or the car ahead has left, or it says "stop" again while the truck still stands.
Owner decision 2026-12-26: start by itself, on by default, tune on the road.

**Which cars.** Every car where openpilot controls the speed (owner 2026-12-28: "That feature should be built for all cars"). The text below was written for
the Lightning; "Other cars" says what is different elsewhere.

**What.** Only in Experimental with openpilot longitudinal (`PnwVehicle.auto_start`). A GO replaces the model's stop. Five ways to start (the last one, `fordRoll` / `camRoll`, has its own part below):

- `green` / `lead`: the detector of the green light alert fires (same class, same thresholds), also when the ding is held back. The truck gets at least
  1.0 m/s².
- `greenPath`: no lead for 1 s, and the end of the model's path (see "Which path" below) was under 20 m for
  1 s in this stop and is now 30 m or more for 0.5 s. The model's own stop may stay on. At least 1.0 m/s².
- `ford`: Ford's own lead object (0x3D7) stood at most 14 m ahead for 1 s and drives off: 1 m further than its nearest place of the last 3 s, and still
  going. The comma's camera is no condition (owner 2026-12-26: behind a car the radar is enough). At least 1.0 m/s².
  Only a vehicle (class 1, 2, 3, 6) at most 1.5 m to the side counts. No Ford object = no start by this way.
- `cam`: the comma's camera lead (`radarState.leadOne`, vision only) stood at most 14 m ahead for 1 s and drives off: 1 m further, still going,
  and faster than 0.5 m/s for 0.3 s of new messages. Only a lead at most 1.5 m to the side counts. A step of 1 m to the side, or a place that its speed
  does not explain (2 m), is another car. Whichever sees it first starts the truck, but when Ford has a car within
  17 m, that one must move away too (else `fordStands`). A Ford car more than 1 m nearer than the camera's lead is another car and holds the start
  (for the same car Ford read -0.6 to +3.3 m more). One further away than 17 m does not judge. At least 1.0 m/s².

The 1.0 m/s² (0.6 until 2026-12-27; `start_accel` in `/data/pnw/stopnear.json`, 0.6 to 1.2, read once a second) is a floor, not a cap, and above 0.6 the plan rises to it by at most 2 m/s³, from the moment that Ford lets the truck go: the model may ask for more. The MPC (lead, speed caps) and the gentle launch limit are always the ceiling. A GO ends at
1.3 m/s or after 4 s, and at once by: brake, gas, openpilot off, forceDecel, the MPC wants to stop or brake, model accel below -0.3, a stale or invalid
modelV2, radarState, carState, controlsState or selfdriveState. `green` and `greenPath` also end when the path is under 10 m for 0.3 s: the way is closed
again. `ford` also ends when the object stops or comes back 1 m, or when another object is nearer, stands or comes nearer. A lost object does not end it.
`cam` ends in the same way by the camera's lead (`camStopped`, `camBack`, `camOther`), and also when Ford has a car within 17 m that stands, comes back, or is more
than 1 m nearer than the camera's lead (`fordOther`). When the camera has lost its lead for over 0.3 s, a Ford car within 17 m that is not the one from the
start ends it too.
`green` and `greenPath` do not start, and end, with a vehicle of Ford within 14 m (`fordCar`, then up to 17 m and for 0.5 s after it is gone). No start in the
first 0.5 s after such a reason (brake, gas, off, forceDecel, stale, obstacle, MPC, model braking) is gone (`justCleared`). A `green` or `lead` that the MPC
or these 0.5 s hold back waits for at most 1 s. One tick without the conditions of the alert, or any other reason, drops it. One GO per stop: the next one
needs a drive over 3 m/s, the gas, or openpilot off and on. So in a slow queue the second start is the model's own.

**Which path.** `modelV2.position`, of the model that drives. While the big model of Jetlink drives, the end of the small one's path (`customReserved6.smallX`) counts too, and
the nearer of the two is taken, for `green`, `greenPath` and `fordRoll` / `camRoll` and for their end. So a red light that only one of them sees holds the truck. A start by the small model looks at its own path only. When that
message is lost while the big model drives, not valid or of another frame, nobody knows who drives: no open path, so only `ford`, `cam` and `lead` behind a car that stood can start.
**When the driving model changes, nothing that was seen before counts:** `green` and `greenPath` need a closed path and then an open one from the new source. Before, a blinker
at a red light (the big model goes off) could start the truck: the big model saw the closed path, and the small one was open all the time. A lost message is no open path in that tick; the model before it
and the one after it are compared, so it hides no change, and costs no start when both are the same.

**Known risk.** Nothing looks at the colour of the lamp: a path that opens on red starts the truck. A person in front of the truck at green: the model's stop
flag alone does not stop a running GO, only an accel below -0.3 or a path under 10 m does. Below 1.3 m/s the driver must watch.

**Known limit.** Ford's object is often missing at a stop. On 2026-12-26 at 5 stops behind a car it was there from the start at 2 (lateral 0.0 to
+0.2 m), at one only when the car left (-0.7 m), at two never while standing, although the camera had the lead at 5 to 11 m. Then `cam` or the alert (`lead`)
starts the truck. Class and confidence were always 1 (vehicle, low), so a higher confidence limit would switch `ford` off.

**A car that never stood (`fordRoll`, `camRoll`, 2026-12-27).** At 11:59:20 PT the car ahead slowed to 0.35 m/s and drove on. We stopped, and stood for 6 s
until the driver's gas, because `ford` and `cam` ask for a car that stood for 1 s. Now a car that rolled also starts us when:

- it is the same object since the truck still drove (over 0.5 m/s, openpilot on, no gas, no obstacle, no old message). A car that comes into the lane while we stand must stand first, as before;
- its nearest place of the last 3 s is at most 14 m away, it is 1.5 m further than that, and it moved at least 0.5 m in the last 0.5 s;
- the end of the model's path is 30 m or more away for 0.3 s without a break. It is a condition for Ford's object too: the car ahead may pass a light that is red for us.

All other rules of `ford` and `cam` stay. Such a GO also ends when the path ends under 20 m for 0.3 s (`pathShut`): the car turned off on red (a red light
held the path at 12 to 19 m), or the queue stands. The other starts keep their 10 m.
`why` is `fordRolls` / `camRolls` while the car has not moved enough, and `...RollsPathNear` while the path is too short.

Replay on all Lightning rlogs (41 drives, 3.2 h, 84 stops, 42 with a car within 17 m), as if engaged at every stop. False = the car is not 1.5 m further 3 s later:

| | Behind a car (`ford`, `cam`, `lead`) | False | Path (`green`, `greenPath`, no car to measure) |
|---|---|---|---|
| before | 18 | 0 | 22 |
| now | 21 | 0 | 22 |

| New start (PT) | GO | Truck under 0.1 m/s | Car over 1 m/s | Path | Truck really went |
|---|---|---|---|---|---|
| 12-27 11:59 | 21.69 `fordRoll` | 20.6 | 20.9 | 53 m | 27, driver's gas |
| 12-27 11:02 | 19.45 `camRoll` | 19.1 | 17.7 | 67 m | 20.7, the model |
| 12-24 13:34 | 37.18 `fordRoll` | 37.0 | 36.2 | 47 m | 38.2, the model |

At 11:59 the log ends 2 s after the GO; the car was 5 m further by then. Without the path condition there are two more starts:

- 12-27 08:55:58.78: the car rolled on from 11 to 19 m (Ford) and then **stood there** for 13 s: a gap in a queue, not a departure. The path ended at 6 m.
  The GO would end by `camStopped` after 2.4 s. It stays without a start.
- 12-27 10:45:36.07, false, only when the MPC is ignored: the car crept 1.6 m and stopped. The path ended at 1 m.

Three starts are few: gain 1 to 2 m and 0.5 to 1 m/s give the same three. Count them on the road.

**Why these limits for `cam`.** Measured in 101 one-minute Lightning recordings. In 256 s behind a standing car (12 stops, 184 s of it in one drive) the camera's vLead
was at most 0.27 m/s, but dRel jumped by up to 1 m for a moment. A start is false when the car is not 1.5 m further 3 s later:

| Rule | Starts | False starts |
|---|---|---|
| 1 m further, no speed limit | 23 | 14 |
| 1 m further for 0.3 s, no speed limit | 16 | 7 |
| 1 m further, vLead over 0.3 | 9 | 1 |
| 1 m further, vLead over 0.5, at once or for 0.3 s | 7 | 0 |
| built: 1 m further, vLead over 0.5 for 0.3 s | 9 | 0 |

All rows with the 1.5 m limit to the side; without it they are the same, so these recordings do not test it. The table is from a script with a slightly
stricter "stood"; the last row is the built class, so it sees 2 more. It has few departures: count false starts on
the road.

**Ford's obstacle.** A pedestrian, bicycle or unknown object of Ford at most 14 m ahead and 1.5 m to the side (`carStatePnw.fordObstacle`) blocks every start
and ends a running one (`fordObstacle`). No 0x3D7 on the bus = no obstacle. No valid `carStatePnw` =
no start (`noFordMsg`), logged after 5 s. In the rlogs of 2026-12-26 Ford never reported one of these classes.

**Ford's object.** `carstate.py` reads it (nan frequency, never touches `canValid`), card sends it as `carStatePnw.fordLeadDist` (NaN = none). It goes to the
planner only, not to `radard`. Nothing is sent on CAN, the panda is unchanged.

**Toggle.** `Disable Auto Start` (`DisableAutoStart`, default 0), read once a second. A missing or damaged file = off, with a log line and an error in the row.

**Log.** `auto` in `StopGoStatus` and `ces_events`: `on`, `go` (running), `last`, `n` (count), `end` (why the last one ended), `why` (why none now), `ford`,
`cam` (m, the camera's lead) and `pathX` (m, the end of the path). Also cloudlog `auto_start` at each start and end. `wouldStart` records stay.

**Replay 2026-12-26** (planner on the recorded messages, open loop):

| Stop (PT) | GO | Path before, then | Model lets go | Driver's gas |
|---|---|---|---|---|
| 08:01:12 | 12.60 `green`, ended by time 16.65 | 12 to 19 m, 71 m | 12.35, stop again 13.80, free 17.95 | 17.55 |
| 09:34:30 | 31.00 `greenPath`, ended by time 35.05 | 1.6 m, 59 m | 37.40 | 36.95 |
| 15:41:22 | 22.12 `greenPath` | near, 62 m | 24.17 | 23.52 |
| 16:10:55 | 55.99 `greenPath`, ended by time 11:00.04 | near, 56 m | 11:05.34 | 11:04.84 |
| 16:12:13 | 13.44 `greenPath` | near, 57 m | 17.14 | 16.49 |
| 13:29:59 | 59.06 `cam` | | after the gas | 59.41 |
| 13:32:54 | 54.15 `cam` | | 54.40 | the log ends |
| 15:43:55 | 54.86 `cam` (55.67 `lead` without `cam`) | | 55.41 | 56.16 |
| 16:08:49 | 49.55 `ford` | | 54.05 | 53.65 |
| 09:35:42 | 41.60 `cam`: Ford's object came when the car already drove | | 44.40 | 43.90 |
| 16:26:33 | 33.24 `ford` | | 33.39 | 35.74 |

In the recordings the truck does not move, so a GO runs into its time limit. On the road it ends at 1.3 m/s. At 08:01:12 and 09:34:30 the video shows the light
turning green in the same half second as the path opens. At 16:10:55 the lamp was
red until 55.2 and green from 55.7 (video), so the start at 55.99 is right, 8.9 s before the driver's gas.

## Other cars (autostartall3pnw, 2026-12-28)

**Why.** Tesla, 2026-12-28, two red lights without a car ahead: the light turned green, the model took its stop back and the green light alert came. But the
plan asked for only +0.08 to +0.25 m/s², and the car did not move with that for 3 s and 2.5 s, until the driver's gas. Behind a car the plan gave
+0.8 m/s² and it moved at once. The missing part was the least accel of a GO.

**What is different without Ford's lead object** (`PnwVehicle.ford_lead_object`, the Lightning with openpilot longitudinal only):

- `ford`, `fordRoll`, `fordStands`, `fordCar`, `fordObstacle` and `noFordMsg` do not exist. The planner does not read these fields, so nothing waits for them and nothing is logged.
- `green`, `lead`, `greenPath`, `cam` and `camRoll` work with the same limits. No other sensor holds a start when a pedestrian or bicycle stands in front: only the model's braking,
  its path and the MPC do.
- **`cam` with a radar.** Only a lead that the camera and the radar both see counts, as in the stop and go hand-off. A near radar point that the camera does not
  confirm (`modelProb` 0) can be anything. The camera's place alone was 5 m nearer than the radar's for one tick (Tesla, 2026-12-21 08:24:40), which looked like another
  car and ended a GO in the replay. A hole of up to 0.3 s keeps the lead. Behind the car at 21:22:30 the radar's place stayed within 0.1 m and its speed within 0.06 m/s for 24 s.
- **The launch.** 0.6 m/s² while LongControl still holds the car, then up to 1.0 m/s² by 2 m/s³ (0.2 s). `stopnear.json` and the gentle launch limit are the
  Lightning's. The ceilings are the MPC (lead, set speed, curve and limit caps), the limit of 1.6 m/s² at low speed and the limit in turns. The model may ask for more than 1.0, and
  what it asks for by itself is not slowed. After 1.3 m/s the normal plan drives.

- **A close car that is lost** (`carLost`, teslahold3pnw, 2026-12-29). The Lightning has `near_car` for this (STOPNEAR2PNW.md). On the other cars: the radar and the
  camera can both lose a car that still stands in front of us. The alert takes that for a departure, and nothing else holds the car. So a car that stood within 14 m for
  1 s, and that the camera saw, counts as still there for 4 s (`LOST_S`) after it was last seen standing: no `lead`, `green` or `greenPath` start, and a running GO ends. The
  alert waits. When the car was seen to drive off (over 0.5 m/s for 0.3 s and farther away) nothing is held. That also counts for a new object at
  most 2 m farther than where the car stood: one tick of the camera's own place (up to 5 m nearer) makes the same car a new object. It delays a start by at most 0.35 s.
  Another lead farther away is not that car. A car that turned
  off and was not seen to move delays the start to 4 s after it was last seen. After 4 s a car that is still there is not known: then only the model and the driver stop us, on the Tesla also the front ultrasonic sensors (USSHOLD2PNW.md).

**Why 4 s.** Tesla recordings, standing in Drive behind a car: 684 s of rlogs (Nov 20 to Dec 28, cars that the camera saw) and 2110 s of qlogs (Sep 28 to Oct 2, 10 rows a
second, any lead). The lead was gone for over 0.3 s and then back at the same place 7 and 8 times; the longest 2.05 s and 3.8 s. Leads at 14 to 15 m, where the distance only
wobbles over the limit, are not counted. Replay of the rlogs as if engaged: 22 starts before and after, all in the same tick. With a loss of 3 s and an open path put into 45 of the
stands, 43 started before and none does now.

**Replay of that drive** (`qlog`: path end 2 to 3 times a second, radar 4 times, held or interpolated to 20 Hz, so the times are right to some tenths; open loop):

| Stop (PT) | Path | GO | Model lets go | Plan | Recorded |
|---|---|---|---|---|---|
| 21:21:55 | 0.8 m, 60 m from 59.15 | 21:21:59.60 `greenPath` | 22:00.1 | 0.6, then 1.0 | driver's gas 22:03.3 |
| 21:22:30 | 55 m | 21:22:55.35 `cam`, the lead at 7.4 m | 55.1 | 0.5, 1.0 at 55.8: the MPC is the ceiling | the car went at 56 |
| 21:23:23 | 5 m, 60 m from 45.15 | 21:23:45.60 `greenPath` | 45.6 | 0.6, then 1.0 | driver's gas 48.3 |

No other GO in the 99 s of standing in Drive, also not as if openpilot was engaged all the time and without the driver's gas. Behind the standing car the path opened to 40 m
at 21:22:33.7 (over 30 m for about 1.3 s) and to 28 m at 21:22:44. The model kept its stop, the MPC held the car, and a car ahead blocks `greenPath`.

Constants: top of `selfdrive/controls/lib/autostart_pnw.py`.
