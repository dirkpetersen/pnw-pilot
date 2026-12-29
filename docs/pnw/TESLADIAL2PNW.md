---
updated: 2026-12-28
status: on 3devpnw (0.11.3), driven once on 2026-12-28; the text and the values of the table (`tesladial3pnw`) are newer than that drive
---

# tesladial2pnw: the distance dial of the Tesla sets the time gap

**What it does.** On the Model S (Raven, HW3) with openpilot longitudinal, the distance dial of the cruise stalk is the time gap, as the gap button is on the
Lightning (`FORDGAP2PNW.md`). The planner keeps `T x speed + 6 m`. It works in Experimental and in Chill. No toggle, as on the truck: the dial is the setting.

| Position | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
|---|---|---|---|---|---|---|---|
| T (s) | 1.25 | 1.45 | 1.65 | 1.85 | 2.05 | 2.25 | 2.45 |

Position 1 with Aggressive is number for number the plan of before. In Experimental the driving model can still hold the car farther back.
Until 2026-12-28 the steps were 0.1 s (1.25 to 1.85). That was too small to feel, see "Seen on the road".

**Text.** When the driver turns the dial while openpilot is engaged, the comma shows `Gap 3 of 7` for 1.5 s without sound, as `Gap 3 of 4` on the truck. After a quick turn from
1 to 6 the last position replaces the text of the one before at once. No text for the first position after the start, for a lost value, for its return with the same position, or
while openpilot is not engaged (also not later, after SET). A more important alert covers it.

**Live values.** `/data/pnw/tesladial.json`, for example `{"1": 1.2, "7": 2.2}`: position to seconds, 1.0 to 2.5, read once a second, no restart. A position that is
not in the file has the value of the table. No file: the table. A file that cannot be read, or is larger than 64 KiB, keeps the last good values; a wrong value keeps the last good one of that
position. Both are logged.

**Driving Personality.** The dial wins with every personality. The personality then only changes how smoothly openpilot uses gas and brake, and only when T is
1.45 s or more. That is from position 2 on, since the larger steps of 2026-12-28 (before: from position 3 on). Below that,
at position 1, it is always the fast reaction of Aggressive. This is the rule of the truck. The settings row says it.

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
3. `tesladial_pnw.py` gives the planner the T. Capability `PnwVehicle.dial_gap`, not `truck_gap`, which also turns on near stop, steady following and the fault texts.
4. `selfdrived.py` `_dial_gap_alert_step` shows the text, from the same `gapSetting` and through the same alert as the truck's text.

**canValid.** This change adds no message to the parser and changes no timeout. But 0x45 is watched since `teslastalk2pnw` (the stalk buttons): when it stops for about 1 s,
or never comes, `canValid` is false, before and after this change. A replay with 0x45 cut out gives the same `canValid` for every CAN batch with and without the dial.

**Log.** `ces_events`: `gapSet` = last valid position, `gapOk` = false when it is lost, null when there was none yet (as on the truck), `gapT` = T in force.

## Evidence

- Signal: `~/gh/comma/docs/STALK.md` (689 segments of 455 routes). Seen on our car: positions 1, 2, 3, 4, 6, and 5 on 2026-12-28. Not seen: 7. 5 and 7 are from the DBC and from
  `P6g9YHK6/SunnyPilot-TeslaHW1` `dev-prebuilt` `cbb59ee48`, which reads the same field but makes only 3 groups of it. commaai, xnor and sunnypilot do not read it.
- Replay of all CAN of `0000023a--d1dade659d` segments 97 and 98: 2, 1, 2, 3, 4, 3, 2, 1, 2, 1, each within one frame. `carState` is the same with and without the dial.

## Seen on the road, 2026-12-28 16:11 PT (with the old steps of 0.1 s)

- The dial went through the positions 1 to 6 and back. Each one was read and used at once.
- At 24 mph behind a car, the turn from 1 to 6 changed the wanted distance by only 5 m. Nobody could feel it, and there was no text. With the new steps it is about 11 m.
- At position 1 the speed limit cap and the driving model kept the car farther back than the dial asked for.

## How others do it (code read 2026-12-28, after a fetch)

commaai `master` `8acf04083f`, xnor `xnor-dev` `63f31ee315`, BluePilot `bp-dev` `94beb0aad3` and zoompilot `develop` `10c075371` show only the name of the personality after the gap button.
None of them shows a gap number.

## Check in the car

1. Engaged behind a steady car on a quiet road: turn the dial from 1 to 7 and wait 15 s. The distance grows by about 6 m per position at 65 mph,
   and the comma shows `Gap n of 7`.
2. `grep -h tesladial2pnw /data/log/swaglog.*` shows each position. Compare `gapSet` with 0x45 in the rlog.

## Not checked

- The real distance on the road, the new steps and the text.
- What Tesla itself does with the dial, for example a driving profile. The logs cannot show it.
