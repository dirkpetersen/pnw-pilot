---
updated: 2026-12-25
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

The planner keeps `T x speed + 6 m` (below 4 m/s settings 1 to 3 come closer: [STOPGAP2PNW.md](STOPGAP2PNW.md)). The gaps are from the simulation (`test_fordgap_pnw.py`) and agree with this formula within 0.05 s.

| Setting | T | Gap at 45 / 62 / 74 mph | Ford stock ACC (measured, median) |
|---|---|---|---|
| 1 | 1.25 s, slowly to 1.15 s behind a calm lead (today's Aggressive) | 1.45 / 1.37 / 1.33 s | 1.28 s, 1.03 s above 63 mph |
| 2 | 1.25 s | 1.55 / 1.47 / 1.43 s | 1.39 s |
| 3 | 1.60 s | 1.90 / 1.82 / 1.78 s | 1.76 s |
| 4 | 2.10 s | 2.40 / 2.32 / 2.28 s | 2.30 s |

- **Setting 2 is 1.25 s and not 1.20 s.** Setting 1 is 1.25 s until the lead was calm for 5 s. With 1.20 s setting 2 would be shorter than
  setting 1 in that time. 1.25 s is the upper end of setting 1, so setting 2 is never shorter, and it is the nearest to Ford's value that holds
  this. While the lead is not calm, settings 1 and 2 are the same.
- While openpilot is engaged, a new setting comes in at 0.2 s per second. From 1 to 4 takes about 5 seconds. Simulation at 45, 62 and
  74 mph: 1 to 4 brakes with at most 0.30 m/s2, 4 to 1 accelerates with at most 0.36 m/s2, 4 to 2 with at most 0.34 m/s2; largest jerk 0.16 m/s3,
  also at 1.45 s, where the reaction changes.
- While openpilot is not engaged, the new setting counts at once. SET reads the setting again at that moment, so it never
  starts with the shorter gap of before, also when the button was pressed just before. A short gas press while
  engaged keeps the slow change.

## The personality setting

The distance of the gap button applies with every personality. The personality then only changes how smoothly openpilot uses gas and brake,
and only with setting 3 or 4. With setting 1 or 2 openpilot always uses the fast reaction of Aggressive. Reason: with the slow reaction, setting 1
ended about 2 m closer behind a hard-braking lead than today's Aggressive. The text of the settings row says this on the truck.

## Hard braking (simulation, not the road)

The lead brakes with 3.5 m/s2 to a stop; openpilot may also use 3.5 at most. Smallest distance at 45 / 62 / 74 mph, slowest personality:

| Setting | Brakes act at once | Brakes act after 0.4 s |
|---|---|---|
| 1 (the same as today's Aggressive) | 3.9 / 3.4 / 2.7 m | 1.2 m / contact / contact |
| 2 | 4.2 / 3.8 / 3.3 m | 2.6 m / contact / contact |
| 3 | 4.6 / 4.2 / 4.1 m | 5.2 / 4.1 / 1.8 m |
| 4 | 5.3 / 5.2 / 5.2 m | 8.3 / 8.5 / 8.6 m |

So with setting 1 or 2 at highway speed the driver must brake for a hard stop in front. This is not new: today's gap gives the same result.

## How it works

1. opendbc `ford/carstate.py` reads the setting. Only 1 to 4, not older than 2 s; else no value. The message was already read, so `carState` cannot get
   invalid because of it.
2. `ford/carcontroller.py` publishes it as `gap` in the memory param `FordLatStatus`, 4 times per second
   and at once when it changes. The time stamp is `mono` (`time.monotonic`); `ts` is wall time and stays for the other readers. No new param key, no capnp change.
3. `longitudinal_planner.py` reads it 5 times per second; `PnwVehicle.truck_gap_t_follow` gives the T.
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
Tesla, there `gapSet` is null). opendbc logs an invalid raw value with its number and a stale frame, at most one line per 10 s;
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

- The real gap on the road. On 2026-12-24 it was longer than the formula in a few short stretches.
- Whether the camera also follows the button while driving fast with Alpha Long. The proof is from standing in Drive.
  If it does not, the comma shows `Gap Button: No Change`.
- The behavior with `radarfuse2pnw`. Do not ship both in one push.
