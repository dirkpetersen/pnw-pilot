# The longitudinal planner after the merge of openpilot 0.11.3 (port0113)

Files: `openpilot/selfdrive/controls/{plannerd,radard}.py`, `lib/longitudinal_planner.py`, `lib/longitudinal_mpc_lib/long_mpc.py`.

| Part | Upstream 0.11.3 | Ours | Why |
|---|---|---|---|
| Chill | gone (0d57eadd7) | the MPC alone when `selfdriveStatePnw.experimentalMode` is false | the driver uses it |
| Experimental | lowest of cruise, leads (MPC), model + CurveSpeed | lowest of MPC (leads and cruise) and the model | see the next row |
| CurveSpeed | Experimental: up to 0.5 m/s2 less from 2.8 m/s2 of side acceleration in the next 6 s | off for the Lightning and the Raven (`PnwVehicle.own_curve_speed`) | VTSC, the curve brain and CES do this; the Raven's curves are tuned for more than 2.8 |
| Cruise speed | own candidate, brakes at most 0.5 m/s2 (736f3b1a0, 263e8d196) | an obstacle in the MPC, as in 0.11.1 | curves, posted limits and police lower the cruise speed and need the braking of today |
| Acceleration limits | ACCEL_MAX and a jerk table | the table of long2pnw, turn limit (from the vehicle model curvature, upstream: steering angle without understeer), coast limit, soft launch | tuned on the road |
| AccelBoost | on, by personality | not used | Set Speed Assist does this |
| Lead model | radar and model blended | the more careful one of the two (lead2pnw) | a wrong model must not shorten the gap |
| Follow time | relaxed 1.45 s | relaxed 1.75 s; truck gap 1 to 4 by speed (FORDGAP2PNW.md), Tesla dial 1 to 7 (TESLADIAL2PNW.md) | as today |
| Stop | actual speed under 0.3 m/s and plan under 0.1 m/s2 | Lightning and Raven: planned speed under 0.5 / 0.1 m/s, as in 0.11.1; then 0.1 s stop hold | `PnwVehicle.long_tuning` |
| LongControl | no P part, stop ramp 1.0 m/s3 for every car | Lightning P 0.2 (smoothed, wheelnoise2pnw), ramp 0.8; Raven no P, ramp 0.3 | the speed loop of each car stays as it is; upstream took these values out of CarParams |
| Stock ACC | plan starts at the measured motion | the same | upstream fix |

Services beyond upstream's, each in the ignore lists of plannerd, so a missing one cannot make the plan invalid:

| Service | When it is missing |
|---|---|
| `selfdriveStatePnw` | the mode is unknown: the plan keeps the model's limits and stops, no Set Speed Assist, no hand-off, no auto start, no near stop, no steady following; logged |
| `mapdOut` | no cap of the map |
| `carStatePnw` | dead or invalid: no auto start (logged after 5 s), no near stop (logged once), no speed limit of the car's camera (logged); the Tesla's distance dial keeps its last position (logged) |
| `customReserved6` | never sent: Set Speed Assist takes the confidence of `modelV2`. Lost while in use: no Set Speed Assist, logged. Lost or of another frame: no near stop, no auto start by the path |

Test that the slowdowns brake as before: `lib/tests/test_slowdown_strength_pnw.py`.
Test that LongControl gives the commands of 3devpnw: `tests/test_longcontrol_3devpnw.py`.
