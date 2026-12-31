---
updated: 2026-12-30
status: built on teslagps3pnw, not driven yet
---

# teslagps2pnw: the Tesla's own GPS feeds the maps

**Why.** With a USB 3 hub and the Jetlink network next to the comma, the comma's own GPS gets no fix. Then there is no map, no map curve and no speed limit. The Tesla Model S HW3
sends its own position on CAN. The Lightning already uses the GPS of the truck (GPSSEL2PNW.md); now the Tesla does the same.

**What it does.** `tesla/carstate.py:_publish_car_gps` writes the `/dev/shm` param `CarGps` once for each new position message, with the keys of the Ford (`spd` in MPH). `sats` and
`dr` do not exist here, `acc` (m) is new. `PnwVehicle.car_gps` is now true for this car too, so everything after that is the code of the Ford, not changed:

- `mapd_configd` uses the car's fix after 3 good ones, and the comma's fix when the car's is missing for 2.5 s or bad. Position in `LastGPSPositionPnw`, `src: car`.
- The chosen fix also goes to the map program (`gpsLocationExternal`), if the toggle **Disable Car GPS for Maps** (`DisableMapdCarGps`, default off, was "Disable Ford GPS for Maps")
  is off. The toggle works on the Tesla now, from the next start of the comma.
- `ces_events` has `car_gps` and `gpsSrc` on the Tesla.

The Lightning's data path does not change. Nothing is sent on CAN, no panda change.

## The messages

Chassis bus (bus 1), 8 bytes, 1 Hz each, in `tesla_can.dbc`.

| Message | Used |
|---|---|
| 0x3D8 `MCU_locationStatus` | latitude, longitude, accuracy (0.2 m a step) |
| 0x2F8 `UI_gpsVehicleSpeed` | heading, speed (km/h), HDOP, `UI_gpsNmeaMIA` |

A **different** message with the ID 0x3D8 and 3 bytes is on buses 4 and 6 at 10 Hz. Only bus 1 is read. If the short one ever came on bus 1, its longitude and accuracy are zero, and it is
not used.

**They are never a CAN error.** Both are registered with nan frequency, as 0x20E and 0x218. canValid does not depend on them (test).

## What the logs show

315 rlog files of this car (311 different segments), 5.0 h, 2026-09-26 to 2026-12-29:

- **No sky** (garage): the car computes its position from its wheels. HDOP then reads 23.1, the accuracy gets worse slowly (1.2 to 3.4 m), and the position follows the wheels. This was
  so for 264 of 17821 messages. The position is good, so it is used. The rule of the Ford applies: with HDOP of 3.8 or more for 10 s and the car moving, a steady fix of the comma wins.
- **Late start and gaps.** In the first minute there is often a gap (up to 27 s). Later in a drive there were 3 gaps of 9, 12 and 21 s. Then the comma's fix is used, if there is one.
- **"No fix" was never seen**: accuracy never 0, position never 0, MIA bit never 1. The checks below for these values are a guess at what the car would send.
- **Accuracy** 0.8 to 1.6 m nearly always, 8.2 m at worst.

Not published, and the reason is in the log once: position 0, accuracy 0 or worse than 20 m, no 0x2F8 for 2.5 s, MIA bit, heading over 360 deg, speed over 250 km/h. No message for 10 s
is logged too, and also when it is good again. No coordinates in these lines.

## Replay

The real carstate and the real `CarGpsSource`, on the drive of 2026-12-29 16:03 PT (8 segments): 432 fixes, 428 used, none frozen, stale or invalid. Against the comma's GPS (carried
forward by its age): 3.0 m median, 8.3 m p95, 15.5 m at most; to the side of the road 1.4 m median; heading 0.6 deg median.

All 315 files: 17471 fixes, none frozen, stale or invalid. To the side 2.2 m median, 7.5 m p95; heading 0.4 deg median, 4.5 deg p95.

**The car's position is older than the comma's.** Measured against the wheels, it is about 1.1 to 1.4 s old when it arrives, the comma's 0.6 to 0.9 s. So a slowdown for a curve of the map
starts about half a second later than with a good comma GPS (about 13 m at 60 mph). `fix_ts` is the arrival, it does not contain this.

## Not covered (the same on the Lightning)

- **Download of a new map and "Refresh this location map"** still need a fix of the comma's own GPS. Maps that are already on the comma work.
- **The `noGps` event** of selfdrived still comes when the comma's GPS is silent. It has no alert, so the driver sees nothing.

## How others do it (read 2026-12-30)

- commaai `master`, xnor `xnor-dev` (opendbc `master-xnor`), sunnypilot `master`: the two messages are in the DBC, no code reads them for the position.
- BluePilot `bp-dev` 81eb5c0947 (2026-12-02), Fords only: `car_gps_bp.py` puts the car's fix in the place of the comma's fix when that one is missing or worse than 20 m. We keep our own
  path, because the selector, the relay and their tests are there and driven.

Tests: `opendbc/car/tesla/tests/test_cargps_pnw.py`, `openpilot/system/mapd/tests/test_teslagps_pnw.py`.
