---
updated: 2026-12-30
status: built on teslalimit3pnw, not driven yet
---

# teslalimit2pnw: the Tesla's own speed limit beside our map

**What it does.** The Tesla Model S HW3 sends a speed limit on CAN. `tesla/carstate.py:_read_speed_limit` puts it into the two fields that the sign camera of the Lightning uses
(`carStatePnw.speedLimitSign`, `speedLimitSignStatus`), and `PnwVehicle.camera_speed_limit` is now true for this car. Everything after that is the code of the Lightning, not
changed: the rules are in the text at the top of `speedadjust_pnw/sign_limit.py`. It acts only with **Auto speed reduce** at *Police* or *Police + Limits*.

- Our map has no limit: the car's limit is used, also with the toggle ON.
- The car's limit is lower for 3 s: it is used. It is used at once when our map announces the same limit ahead.
- The car's limit is higher: our map stays. Only a value on which both agreed before is held, for 8 s at most, when our map drops.

**It is a second map, not a sign reader.** `DAS_fusedSpeedLimit` has a camera part, `DAS_visionOnlySpeedLimit`, and that part never had a value in 5.0 h of logs. The fused value is the
speed limit of the Tesla's own map in more than 99 % of the messages. It does not know a new sign or a work zone, and it can be old.

**One toggle for both cars.** "Disable Ford Camera Speed Limit" is now **Disable Car Speed Limit** (default off = the car's limit is used). The param keeps its name
`DisableFordSignSpeedLimit`, so no setting is lost. Because there is one toggle, a change counts for both cars.

## The messages

Chassis bus (bus 1), 8 bytes. Nothing is sent, no panda change.

| Message | Rate | Used |
|---|---|---|
| 0x399 `AutopilotStatus` | 2 Hz | `DAS_fusedSpeedLimit`, 5 mph a step. 0 = unknown, 31 (155) = none |
| 0x2F8 `UI_gpsVehicleSpeed` | 1 Hz | `UI_mapSpeedLimitUnits`, 0 = mph |
| 0x368 `DI_state` | 10 Hz | `DI_speedUnits`, the unit of the cluster |

- **Only mph.** The unit bit was 0 in all 16022 messages, and the numbers fit our map in mph. km/h was never seen. So with the bit at 1, with the cluster in km/h, or with no 0x2F8 for 5 s there is no
  limit from the car. The rule "US states only" of the Lightning stays too.
- **Late or missing.** A value older than 2 s is not used (status `stale`), as on the Lightning. In 5 h there were 30 gaps longer than 2 s, 27 s at most. Then our map counts alone.
- **canValid does not change.** 0x399 was checked before (blind spot), with the same settings. 0x2F8 is not checked (nan frequency). Test, and 8 segments of real logs: `carState` is the same with and
  without the reader in each tick.
- **Log.** `teslalimit2pnw: speed limit of the car: ...` at a change, at most one line in 10 s. `ces_events` has `saSlCam`, `saSlCamSt`, `saSlMap`, `saSlSrc` and `saSlWhy` on the Tesla now.

No rule had to change for a second map. The 15 mph floor fits (the Tesla's map has 10 mph in places), and "at once when our map announces it" needs both maps to agree.

## Replay: how often it lowers the limit

The real carstate and the real `SpeedAdjustController` at *Police + Limits*, with and without the car's limit, on 340 segments of this car (5.4 h, 4.4 h moving, 2.7 h with cruise on, 2026-09 to 2026-12). Most
are single minutes of long drives, so a long difference is cut at 54 s.

| | Result |
|---|---|
| Both have a limit | 89 % of the time. The same in 92 % of it, the car lower in 5 %, higher in 2 % |
| Our map has none | 10 % of the time, mostly ramps, parking and small streets. The Tesla has one in 94 % of it |
| The limit is lower than with our map alone | 45 times, 10 an hour, median 7.5 s. 25 of them longer than 5 s. 11 minutes in total |
| With cruise on, the target is lower by more than 1 mph | 17 times, 6 an hour of cruise, 5 % of the cruise time |
| ... and lower than the speed of the car, so it slows | 9 times, 3 an hour of cruise, 3.4 minutes in total |

**Nearly all of the slowing is on freeways**: Tesla 55 against our 65 (5 of the 9) and 60 against 70, for a minute or longer. With a set speed of 78 to 85 the target went to 67 to 78 mph.

**Who is right?** The Lightning drove some of the same places, and its sign camera is a third source (also not perfect, it knows Ford's map):

| Our map | Tesla | Sign camera of the Lightning |
|---|---|---|
| 65 | 55 | 55 in 96 s, 65 in 41 s (some of the 55 may be a work zone) |
| 60 | 55 | 60 in all 50 s: the Tesla is wrong |
| 45 | 40 | 40 in all 16 s |
| 35 | 25 | 25 in all 6 s |
| none | any | the same as the Tesla in 160 of 175 s |

So with no map the Tesla's limit is good. On freeways a lower value of the Tesla is right about half of the time (121 of 222 s), and the rest is slowing without a reason. The driver ends it with a change of the set speed or
with the gas (Gas Speed Hold), or turns the toggle ON. This is the first thing to look at after some drives (`saSlWhy` = `cameraOverride`).

## How others do it (read 2026-12-30)

- commaai `master` df68acc52d (opendbc 992f4c6c), xnor `xnor-dev` 1fb3479cce (opendbc `master-xnor` 206bae41): in the DBC only, no code reads it.
- sunnypilot opendbc `master` 4009e8248, `opendbc/sunnypilot/car/tesla/carstate_ext.py`: reads `DAS_fusedSpeedLimit` of the Model 3 and Y, with 0 and 31 as "no limit" and the unit from `DI_speedUnits` of the
  cluster. We take the same signal and check the same unit. It has no age check and not this car, so the code is not taken.

Tests: `opendbc/car/tesla/tests/test_speed_limit_pnw.py`, `speedadjust_pnw/tests/test_teslalimit_pnw.py`.
