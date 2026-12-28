---
updated: 2026-12-28
status: port 0.11.3 of tesladial2pnw, never run in the car
---

# tesladial2pnw: the distance dial of the Tesla sets the time gap

**What it does.** On the Model S (Raven, HW3) with openpilot longitudinal, the distance dial of the cruise stalk is the time gap, as the gap button is on the
Lightning (`FORDGAP2PNW.md`). The planner keeps `T x speed + 6 m`. It works in Experimental and in Chill. No toggle, as on the truck: the dial is the setting.

| Position | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
|---|---|---|---|---|---|---|---|
| T (s) | 1.25 | 1.35 | 1.45 | 1.55 | 1.65 | 1.75 | 1.85 |

Position 1 with Aggressive is number for number the plan of before. In Experimental the driving model can still hold the car farther back.

**Live values.** `/data/pnw/tesladial.json`, for example `{"1": 1.2, "7": 2.2}`: position to seconds, 1.0 to 2.5, read once a second, no restart. A position that is
not in the file has the value of the table. No file: the table. A file that cannot be read, or is larger than 64 KiB, keeps the last good values; a wrong value keeps the last good one of that
position. Both are logged.

**Driving Personality.** The dial wins with every personality. The personality then only changes how smoothly openpilot uses gas and brake, and only when T is
1.45 s or more (position 3). Below that it is always the fast reaction of Aggressive. This is the rule of the truck. The settings row says it.

**A new position** comes in at 0.2 s per second while openpilot is engaged, else at once. SET starts with the position of that moment.

**No valid value** = no frame yet, a frame older than 1 s, 255 or a number that is not in the list.

- Never a valid value since openpilot started: the personality sets the T, exactly as before this change.
- Lost later: the last position stays until a new value comes, also over a new SET. When the personality's T is longer, that one counts. So a loss never makes the
  gap shorter. There is no text on the screen.
- The log has the reason (opendbc) and what is in force (planner, while engaged), each at most once per 10 s, and a line when the value is back for 10 s.
- When the code fails, the log has an exception and the personality sets the T for the rest of the drive.

## How it works

1. opendbc `tesla/carstate.py`: `DTR_Dist_Rq` = byte 1 of 0x45 `STW_ACTN_RQ`, bus 1, 10 Hz. 0 / 33 / 66 / 100 / 133 / 166 / 200 = position 1 to 7. The age counts: a
   frame that never came reads 0, and that is position 1. Read only, nothing is sent, panda is not changed.
2. `card.py` publishes `carStatePnw.gapSetting` (0 = no setting), on every car (port 0.11.3: field 8, 3devpnw had it as field 4).
3. `tesladial_pnw.py` gives the planner the T. Capability `PnwVehicle.dial_gap`, not `truck_gap`, which also turns on near stop, steady following and the texts.

**canValid.** This change adds no message to the parser and changes no timeout. But 0x45 is watched since `teslastalk2pnw` (the stalk buttons): when it stops for about 1 s,
or never comes, `canValid` is false, before and after this change. A replay with 0x45 cut out gives the same `canValid` for every CAN batch with and without the dial.

**Log.** `ces_events`: `gapSet` = last valid position, `gapOk` = false when it is lost, null when there was none yet (as on the truck), `gapT` = T in force.

## Evidence

- Signal: `~/gh/comma/docs/STALK.md` (689 segments of 455 routes). Seen on our car: positions 1, 2, 3, 4, 6. Not seen: 5 and 7, they are from the DBC and from
  `P6g9YHK6/SunnyPilot-TeslaHW1` `dev-prebuilt` `cbb59ee48`, which reads the same field but makes only 3 groups of it. commaai, xnor and sunnypilot do not read it.
- Replay of all CAN of `0000023a--d1dade659d` segments 97 and 98: 2, 1, 2, 3, 4, 3, 2, 1, 2, 1, each within one frame. `carState` is the same with and without the dial.

## Check in the car

1. Engaged behind a steady car on a quiet road: turn the dial from 1 to 7 and wait 15 s. The distance grows by about 3 m per position at 65 mph.
2. `grep -h tesladial2pnw /data/log/swaglog.*` shows each position. Compare `gapSet` with 0x45 in the rlog.

## Not checked

- The real distance on the road. The comma shows no text for a new position (the truck shows `Gap 3 of 4`).
- What Tesla itself does with the dial, for example a driving profile. The logs cannot show it.
