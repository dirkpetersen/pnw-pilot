---
updated: 2026-12-31
status: built on teslalimit3pnw, not driven yet
---

# teslalimit2pnw: the Tesla's own speed limit fills the gaps of our map

**What it does.** The Tesla Model S HW3 sends a speed limit on CAN. Where **our map has no limit**, openpilot uses it. Where our map has one, it is never looked at: it does not lower and does not hold our
limit (owner 2026-12-31). It acts only with **Auto speed reduce** at *Police* or *Police + Limits*.

`tesla/carstate.py:_read_speed_limit` puts it into the two fields that the sign camera of the Lightning uses (`carStatePnw.speedLimitSign`, `speedLimitSignStatus`). `PnwVehicle.camera_speed_limit` says
that a car has them, and `PnwVehicle.speed_limit_gaps_only` that the limit is only a map. The rules are in the text at the top of `speedadjust_pnw/sign_limit.py`. In a gap:

- The same value as the last limit goes on without a break.
- Another value, lower or higher, counts after 10 s without a limit in our map. Until then the last limit stays. With no last limit it is 3 s.
  When the car's value is not usable for a moment, the wait for a lower value starts again, and our old limit ends after the 5 s that speedadjust always holds it.
- Under 15 mph, older than 2 s, or not in a US state: not used.
- When our map has a limit again, it counts at once, or after the 2 s (lower) or 3 s (higher) that speedadjust waits at each change.

The rules of the Lightning do not change.

**It is a second map, not a sign reader.** `DAS_fusedSpeedLimit` has a camera part, `DAS_visionOnlySpeedLimit`, and that part never had a value in 5.0 h of logs. The fused value is the
speed limit of the Tesla's own map in more than 99 % of the messages. It does not know a new sign or a work zone, and it can be old.

**One toggle for both cars.** "Disable Ford Camera Speed Limit" is now **Disable Car Speed Limit** (default off = the car's limit is used). The param keeps its name
`DisableFordSignSpeedLimit`, so no setting is lost. ON: the Tesla's limit is not used at all; on the Lightning the sign is still used where the map has no limit, as before. Because there is one toggle, a
change counts for both cars.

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

## Replay

The real carstate and the real `SpeedAdjustController` at *Police + Limits*, with and without the car's limit, on 340 segments of this car (5.4 h, 4.4 h moving, 2.7 h with cruise on, 2026-09 to 2026-12). Most
are single minutes of long drives, so a long gap can be cut.

| | First version: all rules of the Lightning | Now: gaps only |
|---|---|---|
| Gaps filled | 76 (17 an hour), 1211 s | 76 (17 an hour), 1211 s |
| Cruise target lower than with our map alone | 17 times, 6.3 an hour of cruise, 475 s | 3 times, 1.1 an hour, 14 s |
| ... and lower than the speed of the car, so it slows | 9 times, 3.3 an hour, 203 s | **0** |

Our map has no limit for 1649 s of the time moving (10 %), mostly ramps, parking and small streets. The Tesla has a value in 94 % of that.

**Do the gap values look right?** The Lightning drove some of the same places. Its sign camera shows the same as the Tesla in 160 of 175 s (91 %).

**The 3 lower targets look right.** Two are on small streets where the Tesla says 25 and the car drives 24 to 27 mph with 35 set: the target is 28. One is on an exit ramp: the car had slowed from 62 to 38 mph
and was speeding up again toward the set 57, the Tesla said 25, and the target began to fall (54 after 1.3 s). Then the driver braked to 20 mph.

**Why 10 s for a lower value.** The car has mostly shown its value for a long time when our map drops out, so the 3 s of the Lightning are already over and the lower value would count after 2 s: a short dropout
of our 65 would brake for the Tesla's 55. In the logs all 52 gaps after a known limit were checked. The car was lower than our last limit in 15. In one of them (3 s) our limit came back higher than
before. The dropouts that ended with the same limit as before were 4 s or shorter, but for 5 near a standstill, and in the Lightning's logs one took 7 s. 10 s is over that, and it is the time that a higher value waits already. With
3 s the replay has 5 lower targets and one real slowing (1.4 s). The two more: the exit ramp above is caught 7 s sooner, which is right, and an on-ramp is held back for 3 s by the 25 of the street, which is wrong.

**On freeways a lower value of the Tesla was right only about half of the time** (121 of 222 s against the sign camera; at 60 / 55 the Tesla was wrong in all 50 s). This is why it may not lower our limit.

## Open

- **On-ramps.** In a long gap the Tesla can still say the limit of the street, and after it changes to the freeway limit, the higher value waits 10 s too. The car then speeds up late. The gas or a change of the set
  speed ends it. Look for `saSlWhy` = `noMap` and `heldHigher` there.
- When our map comes back with a higher limit than the gap value, the lower one stays up to 3 s (12 times in the replay, 30 s in total; one changed the cruise target). This is the wait of speedadjust against a map that flickers.

## How others do it (read 2026-12-30)

- commaai `master` df68acc52d (opendbc 992f4c6c), xnor `xnor-dev` 1fb3479cce (opendbc `master-xnor` 206bae41): in the DBC only, no code reads it.
- sunnypilot opendbc `master` 4009e8248, `opendbc/sunnypilot/car/tesla/carstate_ext.py`: reads `DAS_fusedSpeedLimit` of the Model 3 and Y, with 0 and 31 as "no limit" and the unit from `DI_speedUnits` of the
  cluster. We take the same signal and check the same unit. It has no age check and not this car, so the code is not taken.

Tests: `opendbc/car/tesla/tests/test_speed_limit_pnw.py`, `speedadjust_pnw/tests/test_teslalimit_pnw.py`.
