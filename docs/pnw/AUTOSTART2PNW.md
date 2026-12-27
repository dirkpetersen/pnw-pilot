---
updated: 2026-12-26
status: on by default on the Lightning with Alpha Long, not driven yet; tuning on the road
---

# autostart2pnw: the Lightning starts by itself from a stop

**Why.** The model often says "stop" for seconds after the light is green or the car ahead has left, or it says "stop" again while the truck still stands.
Owner decision 2026-12-26: start by itself, on by default, tune on the road.

**What.** Only in Experimental with openpilot longitudinal (`PnwVehicle.auto_start`). A GO replaces the model's stop. Two ways to start:

- `green` / `lead`: the detector of the green light alert fires (same class, same thresholds), also when the ding is held back. The truck gets at least
  0.6 m/s².
- `leadAgree`: the camera's lead that we stood behind drives off (`StopGoHandoff`) and Ford's own lead object (0x3D7) drives off too: 0.5 m further
  than its nearest, and 1.5 m less to 3 m more than the camera's distance. Then the MPC decides, at most 0.8 m/s². With Ford's agreement the gate needs
  0.5 s and 0.5 m, not 1 s and 1 m. No Ford object = no start by this way (`why` = `noFordObject`).

The MPC (lead, speed caps) is always the ceiling. A GO ends at 1.3 m/s or after 4 s, and at once by: brake, gas, openpilot off, forceDecel, the MPC wants to stop or
brake, model accel below -0.3, stale model or radarState, and for `leadAgree` the end of the camera gate. One GO per stop: the next one needs a drive over 3 m/s, the
gas, or openpilot off and on. So in a slow queue the second start is the model's own.

**Known risk.** A person in front of the truck at green: the model's stop flag alone does not stop a running GO, only an accel below -0.3 does. Below
1.3 m/s the driver must watch.

**Ford's object.** `carstate.py` reads it (nan frequency, never touches `canValid`), card sends it as `carStatePnw.fordLeadDist` (NaN = none). It goes to the
planner only, not to `radard`. Nothing is sent on CAN, the panda is unchanged.

**Toggle.** `Disable Auto Start` (`DisableAutoStart`, default 0), read once a second. A missing or damaged file = off, with a log line and an error in the row.
`curve.json` `lightning.stop_go_handoff: false` switches only `leadAgree` off.

**Log.** `auto` in `StopGoStatus` and `ces_events`: `on`, `go` (running), `last`, `n` (count), `end` (why the last one ended), `why` (why none now), `ford` (m).
Also cloudlog `auto_start` at each start and end. `wouldStart` records stay.

**Replay 2026-12-26** (planner on the recorded messages, open loop):

| Stop (PT) | GO | Model lets go | Driver's gas |
|---|---|---|---|
| 13:32:54 | 54.35 `leadAgree` | 54.40 | the log ends at 54.4 |
| 16:08:50 | 49.95 `leadAgree` | 54.05 | 53.65 |
| 09:35:42 | 42.20 `leadAgree` | 44.40 | 43.90 |

Constants: top of `selfdrive/controls/lib/autostart_pnw.py`, and `QUICK_*` in `stopgo_pnw.py`.
