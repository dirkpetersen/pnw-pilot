---
updated: 2026-12-28
status: branch fordgap2pnw, not pushed, never run in the truck
---

# fordgap2pnw: the truck's gap button works with Alpha Long

**What it does.** With openpilot longitudinal (Alpha Long) the Lightning keeps the distance of the truck's own gap setting, 1 to 4 bars.
The truck's display shows its own bars again. The truck remembers the setting; openpilot stores nothing.
Stock ACC, the Tesla and every other car drive as before.

**Why it is possible.** On 2026-12-25 at 21:39 PT the gap button was pressed 26 times with Alpha Long engaged, the truck standing in Drive.
The camera's own setting (`ACCDATA_3`, `AccTGap_D_Dsply`, bus 2) followed about 60 ms after each press: 1, 4, 3, 2, 1. The first press only shows the bars.
Before this change openpilot stepped its own 3 personalities at the same time and showed that number on the truck's display.

## The four gaps

Distance to the car ahead divided by the speed, behind a steady car (`TRUCK_GAPS` in `pnw_vehicle.py`). Since 2026-12-28 this is Ford's own curve over the speed, not one `T` for all speeds.

| Setting | 31 mph | 40 | 51 | 60 | 76 and more | Ford stock ACC (measured, median) |
|---|---|---|---|---|---|---|
| 1 | 1.57 s | 1.45 s | 1.40 s | 1.36 s | 1.30 s | 1.83 / 1.43 / 1.38 / 1.28 / 1.03 s |
| 2 | 1.67 s | 1.55 s | 1.44 s | 1.39 s | 1.39 s | 1.39 s from 51 mph |
| 3 | 2.03 s | 1.94 s | 1.87 s | 1.76 s | 1.76 s | 1.76 s from 60 mph |
| 4 | 2.53 s | 2.44 s | 2.30 s | 2.30 s | 2.30 s | 2.30 s from 51 mph |

- Gaps 2, 3 and 4 were never seen in our recordings under the speeds in the last column. Gap 2 there is an estimate, 3 and 4 are as before.
- **Gaps 3 and 4 are as before where Ford's was not measured** (T 1.60 and 2.10 s). A shorter gap 3 left 0.2 m and not 1.1 m to a car that brakes with 5 m/s2 from 45 mph.
- **At 31 mph and slower no gap is longer than before** (T 1.14 / 1.24 / 1.60 / 2.10 s). Ford keeps 1.83 s with gap 1 at 31 mph, 3.6 m more, and the owner wants no larger gap in slow traffic.
  Simulation behind one car with camera noise, gap 1 at 10 / 20 / 30 mph: 11.9 / 17.6 / 22.3 m before, 11.4 / 16.7 / 21.0 m now; in a wave from 10 to 30 mph 12 brake requests in 8 minutes before, 11 now.
- Between the points the distance in metres is linear, so it never gets shorter when the speed goes up. Under 31 mph the `T` of the planner stays, down to its 6 m (`stopnear2pnw` then stops nearer).
- **Gap 1 is longer than Ford's from 51 mph.** With Ford's exact gap 1 the noise of the camera makes more brake requests: 1.28 per minute on 37 min of recordings, with this one 0.92, with the gap 1 of before 0.81
  (simulation). Few brake lights come first (owner). Gap 2 gives 0.84, gap 3 0.69, gap 4 0.61.

**Change it live** in `/data/pnw/followgap.json` (read once per second, no restart). One list per gap, at 31, 40, 51, 60 and 76 mph. Ford's gap 1 from 40 mph on:

    {"gap1": [1.57, 1.45, 1.38, 1.28, 1.03]}

`gap2`, `gap3` and `gap4` work the same way, together with the other values of that file. All four gaps go back to the built-in values, with a line in the log, when one is not 5 numbers, is under 0.8 s + 6 m or over 4 s, has fewer
metres at a higher speed, or when a higher gap is shorter than a lower one. So Ford's 1.83 s at 31 mph for gap 1 needs a `gap2` of at least 1.83 s there too. This works also with "Disable Steady Following" on.

- While openpilot is engaged, a new setting comes in at 0.2 s per second. From 1 to 4 takes about 5 seconds. Simulation at 45, 62 and
  74 mph: 1 to 4 brakes with at most 0.30 m/s2, 4 to 1 accelerates with at most 0.36 m/s2, 4 to 2 with at most 0.35 m/s2; largest jerk 0.16 m/s3,
  also at 1.45 s, where the reaction changes.
- While openpilot is not engaged, the new setting counts at once. SET reads the setting again at that moment, so it never
  starts with the shorter gap of before, also when the button was pressed just before. A short gas press while
  engaged keeps the slow change.

## The personality setting

The distance of the gap button applies with every personality. The personality then only changes how smoothly openpilot uses gas and brake,
and only with setting 3 or 4. With setting 1 or 2 openpilot always uses the fast reaction of Aggressive. Reason: with the slow reaction, setting 1
ended about 2 m closer behind a hard-braking lead than today's Aggressive. The text of the settings row says this on the truck.

## Hard braking (simulation, not the road)

The lead brakes to a stop; openpilot may use 3.5 m/s2 at most. Smallest distance at 45 / 62 / 74 mph, brakes act after 0.4 s:

| Setting | Lead brakes with 3.0 m/s2 | Lead brakes with 3.5 m/s2 |
|---|---|---|
| 1 | 5.7 / 6.9 / 7.4 m | 0.5 m / contact / contact |
| 1, Ford's exact values | 5.7 / 5.6 / 3.1 m | 0.3 m / contact / contact |
| 2 | 6.4 / 7.3 / 7.8 m | 1.7 m / contact / contact |
| 3 | 7.9 / 7.7 / 7.3 m | 6.3 / 5.1 / 4.2 m |
| 4 | 7.3 / 7.1 / 7.4 m | 7.9 / 7.5 / 7.4 m |

With brakes that act at once, 3.5 m/s2 is no contact with any setting (gap 1: 2.0 m at 74 mph), but Ford's exact gap 1 touches at 74 mph.

So with setting 1 or 2 at highway speed the driver must brake for a hard stop in front. This is not new.

## How it works

1. opendbc `ford/carstate.py` reads the setting. Only 1 to 4, not older than 2 s; else no value. The message was already read, so `carState` cannot get
   invalid because of it.
2. `ford/carcontroller.py` publishes it as `gap` in the memory param `FordLatStatus`, 4 times per second
   and at once when it changes. The time stamp is `mono` (`time.monotonic`); `ts` is wall time and stays for the other readers. No new param key, no capnp change.
3. `longitudinal_planner.py` reads it 5 times per second; `PnwVehicle.truck_gap_t_follow` gives the T. It is the gap of the table minus the 6 m of the planner.
4. `fordcan.py` / `fordcan_pnw.py` keep the camera's `AccTGap_D_Dsply` and `AccTGap_B_Dsply`. Nothing else in the frame depends on them: the
   checksum `HaDsply_No_Cs` covers only the counter and the TJA warning. The frame goes out at once when the camera's gap or bars change.
5. `selfdrived.py` does not step the personality. The comma shows short texts without sound, only while engaged (the existing personality alert):
   `Gap 3 of 4` (new setting, 1.5 s), `Gap Setting Unknown, Using 3 of 4` and `Gap Button: No Change` (3 s, see below).

Only cars with the capability `truck_gap` do this: the Lightning with openpilot longitudinal. Panda safety is not changed.

**No value.** The last setting stays for 5 seconds. Then the setting is unknown: openpilot uses setting 3, or 4 when the last one was 4, never a shorter gap.
It comes in slowly. The comma shows it once per loss and the log has one error line. When the value comes back, it counts again, and the comma shows `Gap n of 4`. At the start the 5 seconds
begin when the car controller publishes for the first time, or when openpilot is engaged, so a normal start has no error line.
In Park the camera can sleep, for example while the truck charges with the ignition on. Then the log has one info line. The error line comes only when
there is still no value 5 seconds after Park.

**The button does nothing.** The first press only shows the bars. When a second press within 3 s does not change the setting in 1 s, the comma shows
`Gap Button: No Change` and the log has an error line. This is judged only while openpilot is engaged.

A more important alert (for example "Take Control") can cover these texts. They then come again until they were on the screen for 1 second.
When the driver saw the "unknown" text even for a moment, `Gap n of 4` also comes until it was seen for 1 second. While only the steering is on (MADS),
there is no text.

**Log.** `ces_events` has `gapSet` (last valid setting, 1 to 4), `gapOk` (false = unknown, null = none seen yet) and `gapT` (T in force, seconds; also on the
Tesla, there `gapSet` is the position of the dial, TESLADIAL2PNW.md). opendbc logs an invalid raw value with its number and a stale frame, at most one line per 10 s;
"valid again" comes after 10 s without a fault.

## How others do it (code read 2026-12-25, after a fetch)

- **BluePilot** `bp-dev` `420764e17a`: steps its own personality, 5 levels since `66f0d55910` (2026-12-11), 1.45 s down to 0.75 s, and shows 5 bars. It does not read
  the truck's setting, has no longer gap, and changed `log.capnp`. Not used.
- **zoompilot** `develop` `10c075371` (Mazda): the dash is the one setting and the button steps nothing in openpilot (`selfdrived_zp.py`, `3c955b79e`), with four
  measured gaps (`stock_follow.py`). This is our design. It also gives back 2 m of the 6 m stop distance when radar and camera agree (`stock_gap.py`). Not used:
  the Lightning gives openpilot no radar tracks.

## Check in the truck

1. Ignition on, Alpha Long on. Press the gap button: the truck shows its own four bars.
2. On a quiet straight road, engaged behind a steady car at 45 mph or more: press through 4, 3, 2, 1 and wait 15 s at each. Keep a foot ready.
   The comma shows `Gap n of 4`, the same number as the truck, and the distance gets shorter each time.
3. `grep -h fordgap2pnw /data/log/swaglog.*` shows each setting. A line `gap setting unknown` or `did not change` is a fault to look at.
4. Switch to stock ACC: the button works as before.

## Not checked

- The new gaps of 2026-12-28 on the road, only in simulation.
- The real gap on the road. On 2026-12-24 it was longer than the formula in a few short stretches.
- Whether the camera also follows the button while driving fast with Alpha Long. The proof is from standing in Drive.
  If it does not, the comma shows `Gap Button: No Change`.
- The behavior with `radarfuse2pnw`. Do not ship both in one push.
