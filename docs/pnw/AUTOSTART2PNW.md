---
updated: 2026-12-26
status: on by default on the Lightning with Alpha Long, not driven yet; tuning on the road
---

# autostart2pnw: the Lightning starts by itself from a stop

**Why.** The model often says "stop" for seconds after the light is green or the car ahead has left, or it says "stop" again while the truck still stands.
Owner decision 2026-12-26: start by itself, on by default, tune on the road.

**What.** Only in Experimental with openpilot longitudinal (`PnwVehicle.auto_start`). A GO replaces the model's stop. Three ways to start:

- `green` / `lead`: the detector of the green light alert fires (same class, same thresholds), also when the ding is held back. The truck gets at least
  0.6 m/s².
- `greenPath`: no lead for 1 s (and no near Ford object), the truck stood for 2 s, and the end of the model's path was under 12 m in this stop and is now over 30 m for 0.5 s. Both models show
  this 2 to 4 s before they stop saying "stop". `PATH_RULE` says which model decides: `big` = Impala alone when it is there, else the small one
  (or `either`, `both`). Impala counts as gone after 2 s without an answer. Same accel as `green`.
- `ford`: Ford's own lead object (0x3D7) stood at most 14 m ahead for 1 s and drives off: 1 m further than its nearest place of the last 3 s, and still
  going. The comma's camera is no condition (owner 2026-12-26: behind a car the radar is enough). At most 0.8 m/s². No Ford object = no start by this way.

The MPC (lead, speed caps) is always the ceiling. A GO ends at 1.3 m/s or after 4 s, and at once by: brake, gas, openpilot off, forceDecel, the MPC wants to stop or
brake, model accel below -0.3, stale model or radarState. `ford` also ends when the object stops or comes back 1 m; a lost object does not end it. One GO per stop: the next one needs a drive over 3 m/s, the
gas, or openpilot off and on. So in a slow queue the second start is the model's own.

**Known risk.** A person in front of the truck at green: the model's stop flag alone does not stop a running GO, only an accel below -0.3 does. Below
1.3 m/s the driver must watch.

**Ford's object.** `carstate.py` reads it (nan frequency, never touches `canValid`), card sends it as `carStatePnw.fordLeadDist` (NaN = none). It goes to the
planner only, not to `radard`. Nothing is sent on CAN, the panda is unchanged.

**Impala's path end.** `jetlink_shadowd` puts it into every answer (`customReserved15.bigPathEnd`), modeld hands it on with its frame number in
`customReserved6` (only with JetlinkDrive). An answer more than 3 frames old counts as none. Which model drives does not change.

**Toggle.** `Disable Auto Start` (`DisableAutoStart`, default 0), read once a second. A missing or damaged file = off, with a log line and an error in the row.

**Log.** `auto` in `StopGoStatus` and `ces_events`: `on`, `go` (running), `last`, `n` (count), `end` (why the last one ended), `why` (why none now), `ford`, `small` and `big` (m, the ends of
the two paths).
Also cloudlog `auto_start` at each start and end. `wouldStart` records stay.

**Replay 2026-12-26** (planner on the recorded messages, open loop, `PATH_RULE` = `big`):

| Stop (PT) | GO | Model lets go | Driver's gas |
|---|---|---|---|
| 13:32:54 | 54.55 `ford` | 54.40 | the log ends at 54.6 |
| 16:08:50 | 49.55 `ford` | 54.05 | 53.65 |
| 09:35:42 | none: Ford's object came when the car already drove | 44.40 | 43.90 |
| 15:41:24 | 22.17 `greenPath` | 24.17 | 23.52 |
| 15:43:05 | none: Impala's path never ended near | 05.21 | 04.76 |
| 15:43:56 | 55.67 `lead` | 55.41 | 56.16 |
| 16:11:05 | **10:56.15 `greenPath`, 8.7 s before the gas, probably a false start** | 05.34 | 04.84 |
| 16:12:17 | 13.59 `greenPath` | 17.14 | 16.49 |

Constants: top of `selfdrive/controls/lib/autostart_pnw.py`.
