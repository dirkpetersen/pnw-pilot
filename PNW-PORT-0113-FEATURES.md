# PNW port to openpilot 0.11.3: all features and changes

Every feature and change of pnw-pilot (branch `3devpnw`, based on openpilot 0.11.1) and what became of it in the port to `xnor-dev` 0.11.3. Each entry is shown twice with all details: by the date when it was first made, and by group and name.

> **Nothing of the port has been in a car yet.** It was tested with automatic tests and with the replay of recorded drives. Times, speeds and distances in the entries come from the code. Where an entry tells of a drive, it was with the old version. **Driver monitoring:** the owner wants it exactly as on 3devpnw, so its changes below are being taken back now.

- Base: `xnor-dev` commit `63f31ee3` (openpilot 0.11.3). Port: commit `7efab2e7f` (branch `port0113pnw`). Compared with `3devpnw` commit `e9712045d4`.
- How it was checked: each entry was looked up in the code of the port, and a script compared the list with the 1355 own commits, the settings store, the settings pages and the documents ([results](#completeness)).
- **Pending:** the last 12 commits of `3devpnw` (JL mark, Disable Jetlink, auto start behind a rolling car, USB driver pin of Jetlink, late answers of Jetlink, closer stop with "Keep Very Safe Distance Behind Cars") are being ported now on the branch `port0113delta1`. Their state changes when that branch is merged.
- Words: **Lightning** = Ford F-150 Lightning, **Raven** = Tesla Model S with hardware 3, **CES** = automatic change between Chill and Experimental, **Alpha Long** = openpilot controls the speed of the Lightning, **stock cruise** = the cruise control of the car itself, **panda** = the safety chip between openpilot and the car.
- F numbers count the entries of this version of the page. Commits are in this repository or in our opendbc or panda copy. Dates are the first and the last own commit. Code is `file:text in the file`; the file has as much of its path as is needed to find it.

## Contents

- [States and numbers](#states-and-numbers)
- [Completeness](#completeness)
- [What is different from 3devpnw](#what-is-different-from-3devpnw)
- [View 1: by date](#view-1-by-date): [March 2026](#march-2026), [April 2026](#april-2026), [May 2026](#may-2026), [June 2026](#june-2026), [July 2026](#july-2026), [August 2026](#august-2026), [September 2026](#september-2026), [October 2026](#october-2026), [November 2026](#november-2026), [December 2026](#december-2026)
- [View 2: by group](#view-2-by-group): [Driving model and Jetlink](#driving-model-and-jetlink), [Speed control, following and stopping](#speed-control-following-and-stopping), [Curves](#curves), [Speed limits](#speed-limits), [Steering and lane changes](#steering-and-lane-changes), [Steering-only mode (MADS)](#steering-only-mode-mads), [Driver monitoring](#driver-monitoring), [Police alerts](#police-alerts), [Chargers and rest areas](#chargers-and-rest-areas), [Maps and location](#maps-and-location), [Ford F-150 Lightning](#ford-f-150-lightning), [Tesla Model S (Raven)](#tesla-model-s-raven), [Car detection and panda safety](#car-detection-and-panda-safety), [Screen and alerts](#screen-and-alerts), [Sound](#sound), [Wi-Fi, LTE and remote access](#wi-fi-lte-and-remote-access), [Uploads and recording](#uploads-and-recording), [Updates, start and system](#updates-start-and-system), [Logs and measurement](#logs-and-measurement), [Tests and developer tools](#tests-and-developer-tools), [Documentation](#documentation)
- [All settings rows](#all-settings-rows)
- [Retired and dropped features](#retired-and-dropped-features)

## States and numbers

| State | Entries | Meaning |
|---|---|---|
| ported | 408 | our code is there and does the same |
| changed | 45 | it is there, but works differently or is new in the port; the note says how |
| upstream | 35 | openpilot 0.11.3 (xnor-dev) has it by itself, our own code is not needed |
| dropped | 6 | not brought to the port; the note gives the reason |
| retired | 15 | we had removed or replaced it in 3devpnw before the port |
| pending | 7 | newer than the port: in 3devpnw, and being ported now on the branch port0113delta1 |
| all | 516 | |

| Group | All | ported | changed | upstream | dropped | retired | pending |
|---|---|---|---|---|---|---|---|
| Driving model and Jetlink | 36 | 26 | 1 | 2 | 1 | 1 | 5 |
| Speed control, following and stopping | 37 | 24 | 5 | 4 |  | 2 | 2 |
| Curves | 48 | 45 | 1 |  |  | 2 |  |
| Speed limits | 12 | 12 |  |  |  |  |  |
| Steering and lane changes | 24 | 20 | 4 |  |  |  |  |
| Steering-only mode (MADS) | 13 | 9 | 2 |  |  | 2 |  |
| Driver monitoring | 8 | 4 | 3 | 1 |  |  |  |
| Police alerts | 17 | 14 |  |  |  | 3 |  |
| Chargers and rest areas | 14 | 14 |  |  |  |  |  |
| Maps and location | 27 | 21 | 4 | 2 |  |  |  |
| Ford F-150 Lightning | 29 | 29 |  |  |  |  |  |
| Tesla Model S (Raven) | 10 | 6 | 2 | 2 |  |  |  |
| Car detection and panda safety | 32 | 17 | 9 | 6 |  |  |  |
| Screen and alerts | 29 | 24 | 1 | 4 |  |  |  |
| Sound | 2 | 1 |  |  | 1 |  |  |
| Wi-Fi, LTE and remote access | 30 | 24 |  | 4 | 1 | 1 |  |
| Uploads and recording | 25 | 22 |  | 1 |  | 2 |  |
| Updates, start and system | 43 | 29 | 5 | 6 | 1 | 2 |  |
| Logs and measurement | 32 | 28 | 4 |  |  |  |  |
| Tests and developer tools | 34 | 26 | 4 | 2 | 2 |  |  |
| Documentation | 14 | 13 |  | 1 |  |  |  |

## Completeness

- Commits: 1355 of 1355 own commits of openpilot, opendbc and panda are in at least one entry.
- Settings store: 247 of the 249 keys of 3devpnw are in params_keys.h of the port. The other 2 (KeepSafeStopDistance, DisableJetlink) belong to pending entries.
- Own settings: 140 of 140 keys that the port adds to its base are in an entry.
- Settings rows: all rows of the settings pages are in an entry (Toggles 46, Network 12, Device 10, Software 6, Developer 8, small screen 39). The Firehose page has no rows, only text. The lists inside the Wi-Fi, eSIM and pairing pages of the small screen are not counted.
- Documents: 149 of the 150 files of docs/pnw on 3devpnw are in the port. STOPNEAR2PNW.md is missing: it belongs to the pending entry about the closer stop. New in the port: PLANNER0113.md.
- Proof: for all 488 entries with the state ported, changed or upstream the named file and symbol exist in the port (553 places).

## What is different from 3devpnw

All entries with the state changed or dropped, the most important for the driver first.

1. [Driver monitoring: longer times to look away on highways, or everywhere](#f172) (changed, both cars): Rewritten on the new monitoring code of openpilot. New lock: after 2 red alerts, or one red alert of 5 s, openpilot cannot be engaged for 1, 5, 15 and then 30 minutes. Before it was 10 red alerts or 30 s.
2. [Driver monitoring: sleep detection with strict times](#f178) (changed, both cars): The lock after 15 sleep alerts is new and comes from openpilot. So does the rule that a look into a turn is no distraction.
3. [Driver monitoring model, newer file of comma](#f3) (changed, both cars): Changed: the file of 0.11.3 replaces ours, so alerts can come a little earlier or later than before. Our own time limits stay.
4. [Driver monitoring: low sun gives fewer false alerts](#f173) (changed, both cars): 0.11.3 has a new camera model, so the limits of the base are used: phone 0.5 (before 0.6) and uncertainty 0.3 (before 0.45). Make a drive with low sun before this is final.
5. [Steering-only mode: the brake stops the speed control, steering goes on](#f170) (changed, both cars): Changed in the port: a speed that does not agree between two messages, a bad checksum or a late message now also ends the steering. When messages from the car are invalid, the state says "late data" and no longer "driver". PandaMadsSafety is set by hand on the device.
6. [FSD guard: openpilot does not start against Tesla's own Autosteer or FSD](#f266) (changed, Raven): The message field that holds the state of the car has a new place, because the base used the old number. The reaction comes one 10 ms step later at start. A missing status has its own alert.
7. [Raven: a brake pedal signal without a valid value ends control](#f269) (changed, Raven): New in the port (commits 98f8dd27 and 3d36138e). In 3devpnw such a value counted as "not braking".
8. [Steering-only mode: a second watchdog in the panda](#f166) (changed, both cars): Changed in the port: a paused steering state and the late brake window need the sign of life too.
9. [Panda: speed that does not agree ends the steering (Ford)](#f303) (changed, Lightning): New in the port (opendbc commit 98f8dd27).
10. [Chill mode kept: speed control without the driving model](#f44) (changed, both cars): Written again for 0.11.3: the mode now travels in the message selfdriveStatePnw, because upstream took the field away. The feel must be the same as before.
11. [Four-signal steering for the Ford (BluePilot)](#f143) (changed, Lightning): Changed in the port: it does not steer in a human turn or at the reset at standstill, its state is cleared then, and a neutral message goes out before the fallback. No drive with it was recorded, so it needs a short test drive.
12. [Invalid numbers never reach the steering](#f146) (changed, both cars): New in the port (opendbc commit 98f8dd27).
13. [Restart, power off and install buttons are locked while openpilot steers](#f414) (changed, both cars): On 0.11.3 the buttons are grey and ask again at the tap; before they were hidden.
14. [Mode button on the driving screen: CES, Experimental or Chill](#f327) (changed, both cars): openpilot 0.11.3 no longer has Experimental mode as a setting. We keep the setting and send the state in an own message.
15. [Excessive steering check: fewer false stops, and a log line](#f141) (changed, both cars): The check is now the one of the base. The log line is ours.
16. [Map program: own test build](#f224) (changed, both cars): Changed: the flag file has a new name, so an old flag has no effect here.
17. [Siren when the comma loses power while it drives](#f307) (changed, device): Changed in the port: the siren hardware is driven outside the safety timer, so it never delays the safety code, and a siren that openpilot asked for ends after 3 s.
18. [Panda with other firmware is refused and flashed](#f291) (changed, device): New in the port (commit 367eadc68). 3devpnw only reported the mismatch.
19. [Panda: one rule for refused Ford steering messages](#f295) (changed, Lightning): New in the port (opendbc commits e225790a, 3d36138e, 9a13a8f1).
20. [Panda: angle mode needs a clean message](#f292) (changed, Lightning): New in the port (opendbc commits e225790a, 9a13a8f1).
21. [Regen braking: the motor brakes less hard at small gas (part B)](#f64) (changed, Lightning): Changed in the port: an invalid number in regen.json is refused and logged. Before, it could reach the gas command.
22. [Curve slowdown of openpilot 0.11.3 is off for our two cars](#f79) (changed, both cars): New in the port, so there is no commit of the old fork.
23. [Driving Personality: following time](#f49) (changed, both cars): Upstream 0.11.3 uses 1.45 s for Relaxed too. The port keeps our 1.75 s.
24. [Speed control loop: the tuned values of each car are kept](#f69) (changed, both cars): The values moved from the car port to pnw_vehicle.py. A test compares the result with the old fork.
25. [Regen braking: calmer speed control (part A)](#f63) (changed, Lightning): Same values. The gain of 0.2 moved from the car port to openpilot, because comma removed that field from the car description.
26. [Lane change without a nudge on the wheel](#f148) (changed, both cars): The base removed the end phase of a lane change. The port keeps the pause between two changes with an own timer of 1.0 s (AUTO_LANE_CHANGE_PAUSE), so a blinker that stays on does not start the next change at once.
27. [Map program mapd](#f222) (changed, both cars): Changed: new file name mapd-r25 beside the old one. The old program is refused, because it would damage the messages of this version.
28. [Map program is kept outside the source folder](#f221) (changed, both cars): Changed: the map process itself downloads the file and checks it before each start. Before, a thread of the manager did it once.
29. [GPS position only from a real fix](#f215) (changed, both cars): Changed only inside: the shared position has a new parameter name, because 0.11.3 uses the old name for another format.
30. [Calibration starts again when the comma moves to the other car](#f276) (changed, both cars): Changed in the port: four saved values are cleared, not five, because the new base no longer has the fifth one (LiveParameters).
31. [Car detection by a list of own cars on the device](#f277) (changed, both cars): Changed in the port: a damaged or unreadable file is logged.
32. [Ford steering failures are always logged](#f451) (changed, Lightning): New in the port (opendbc commits 98f8dd27 and 3d36138e).
33. [Panda: memory protection also covers the steering permission](#f294) (changed, device): New in the port (panda commit 0e891146). The protection itself comes from comma.
34. [Panda: siren never delays the safety code](#f302) (changed, device): New in the port (panda commits 0e891146, 1032c4da, 9f3fd264).
35. [Processor cores that are switched off cannot stop a program](#f411) (changed, device): The port also writes an error to the log when this happens; before it was silent. The port adds the log line.
36. [Screen drawing: main thread on its own core, helpers with low priority](#f418) (changed, both cars): 0.11.3 has an own solution on core 5. We kept ours, because it was measured on this device.
37. [Own message for values of the car (carStatePnw)](#f458) (changed, both cars): Changed in the port: cluster unit, sign limit and Autopilot state were fields of comma's carState before. Tools that read new logs must read carStatePnw.
38. [Fork messages have their own place in the log format](#f404) (changed, both cars): New in the port: selfdriveStatePnw carries the state of Experimental mode, and more values of the car state are in carStatePnw, because the base now uses their old numbers.
39. [Steering record: limits, errors and curvature 5 times a second](#f463) (changed, both cars): New on 0.11.3: the first failure of each of these records is written to the log (function _telemetry_failed); before it was silent.
40. [Lane change: log of a driver who steers against it](#f452) (changed, both cars): The record no longer has the field lane_change_ll_prob, because the base removed that value.
41. [Large files come from our own repository](#f406) (changed, both cars): Changed inside: comma's lfs client is replaced by git-lfs. The driver sees no difference.
42. [Panda, car code and Jetlink come from our own repositories](#f483) (changed, device): Changed: the panda and opendbc copies have a new branch for this version (master-pnw-0113).
43. [Safety tests: every line and every changed line checked](#f488) (changed, device): Reached in the port (opendbc commit 5740cb3a).
44. [Safety tests: steering-only mode on each supported car](#f489) (changed, device): The tests grew with the steering-only commits; the refuse tests and this shared file belong to the port.
45. [Test: panda sign of life for steering](#f493) (changed, device): New in the port.
46. [Remote commands "list networks" and "take a photo"](#f357) (dropped, both cars): Removed by comma in 0.11.3 (getNetworks and takeSnapshot). We did not bring them back.
47. [Audio feedback with a button](#f337) (dropped, both cars): openpilot 0.11.3 removed it.
48. [Big model of comma for an external graphics card, not used](#f1) (dropped, device): Not needed any more: the file is not in this version at all, and the code for that card stays off (chestnut_compiled is False).
49. [AGNOS package overlay for openpilot 0.11.1](#f396) (dropped, device): Not needed: 0.11.3 is made for the packages of its own AGNOS version. The page AGNOS19-COMPAT.md stays for the old version, the script is gone. The folder stays on the device for the way back.
50. [Badges and prebuilt jobs once a day](#f469) (dropped, device): comma removed both jobs in 0.11.3.
51. [Large model files in parts](#f481) (dropped, device): The base removed it and nothing uses it.

## View 1: by date

Oldest first, by the day of the first own commit. Entries that the port itself made have the date of the port, 2026-12-27.

### March 2026

#### 2026-03-19

- **F272 Tesla Model S and X with old Autopilot hardware (xnor)** (upstream, Raven, Tesla Model S (Raven))  
  xnor added the older Tesla Model S and X with hardware 1, 2 and 3. This is the base for the Raven.  
  Last change 2026-04-17. Commits 6ea37181 b6547b2e 3444894f. Code `tesla/values.py:TESLA_MODEL_S_HW3`.

- **F288 Older panda type F4 and Tesla ignition (xnor)** (upstream, Raven, Car detection and panda safety)  
  The panda code supports the older panda type (F4) and detects that the Tesla is on from its network. *Note:* The new base builds this firmware from source. The ready-made file panda_f4.bin.signed of 3devpnw is no longer needed. The ignition rule moved to opendbc/safety/ignition.h.  
  Last change 2026-04-11. Commits 56920ec6 b6547b2e. Code `panda/SConscript:panda_f4`.

- **F357 Remote commands "list networks" and "take a photo"** (dropped, both cars, Wi-Fi, LTE and remote access)  
  The connect server could ask the comma for the list of Wi-Fi networks and for a photo. These commands were part of the stock software. *Note:* Removed by comma in 0.11.3 (getNetworks and takeSnapshot). We did not bring them back.  
  Commits b6547b2e. Tags athena.

- **F369 Cabin and microphone recording rows** (upstream, both cars, Uploads and recording)  
  Two rows of the stock software choose if the cabin camera and the sound are recorded and sent. *Rows:* "Record and Upload Cabin Camera" (`RecordFront`, default off), "Record and Upload Microphone Audio" (`RecordAudio`, default off).  
  Commits b6547b2e. Code `toggles.py:RecordAudio`. Tags upstream.

- **F425 Start from other places: the base version** (upstream, device, Updates, start and system)  
  This line of the software starts from the xnor version of openpilot, which supports the Tesla Raven with two pandas. *Note:* Now based on xnor-dev 0.11.3.  
  Last change 2026-04-05. Commits b6547b2e e2db4321. Code `.gitmodules:panda`. Tags xnor.

### April 2026

#### 2026-04-05

- **F471 Build on a normal computer and on AGNOS 20** (upstream, device, Tests and developer tools)  
  Extra libraries for the video encoder and USB were linked by hand, so the recorder and the panda program built off the device. *Note:* 0.11.3 solves it in another way: it brings its own ffmpeg and libusb.  
  Last change 2026-12-19. Commits e2db4321 7f874a08 42f1677e 4638b97d c49e7723. Code `loggerd/SConscript:ffmpeg_libs`. Tags ci agnos20-audit.

#### 2026-04-15

- **F306 Second panda in the car (xnor)** (upstream, Raven, Car detection and panda safety)  
  openpilot can use a second, external panda. The Raven needs it for the gas and brake network. *Note:* The firmware question also goes to the networks of the second panda.  
  Last change 2026-04-25. Commits 6ea37181 7ddf6559 73d72471 eae878da. Code `tesla/interface.py:FLAG_EXTERNAL_PANDA`.

#### 2026-04-17

- **F273 Tesla radar at 8 Hz (xnor)** (upstream, Raven, Tesla Model S (Raven))  
  The Bosch radar of the Tesla sends 8 times per second, slower than openpilot expects. The last values are repeated, so there is no radar fault.  
  Commits 49da64f3 c954f400. Code `tesla/radar_interface.py:Bosch trigger is 8 Hz`.

### May 2026

#### 2026-05-31

- **F177 Driver monitoring: separate counters and a fast recovery** (ported, both cars, Driver monitoring)  
  Looking away and using a phone have separate counters. When you look at the road again for 2 s, the counter is full again. When the camera loses the face there are 30 s before the alerts change to wheel touch.  
  First built on 2026-05-31 on the older xnor base (branch dmon2xnor); in this line since 2026-06-22. Last change 2026-10-01. Commits eecc900e 8a692f27 23fdf366. Code `policy_pnw.py:PnwDriverMonitorSettings`. Tags dmon2pnw.

- **F282 F-150 Lightning 2025: the truck is recognised** (ported, Lightning, Car detection and panda safety)  
  The firmware list has the brake computer TL38-2D053-AD and the radar RB5T-14D049-AB of the 2025 Lightning Flash. Without them openpilot showed "dashcam" on this truck.  
  First made on 2026-05-31 on an older branch (commit 09ae61394b), added to this line on 2026-07-10. Last change 2026-07-10. Commits 027aa721 f13922e6. Code `ford/fingerprints.py:TL38-2D053-AD`. Tags lightning2pnw.

- **F411 Processor cores that are switched off cannot stop a program** (changed, device, Updates, start and system)  
  Cores 4 to 7 can be off to save power. A program that asks for such a core keeps the cores that it has. Before, driver monitoring stopped again and again with "Process Not Running". *Note:* The port also writes an error to the log when this happens; before it was silent. The port adds the log line.  
  First built on 2026-05-31 on the older xnor base; in this line since 2026-06-22. Last change 2026-06-22. Commits eecc900e. Code `realtime.py:sched_getaffinity`, `realtime.py:set_core_affinity`. Tags dmon2pnw.

### June 2026

#### 2026-06-01

- **F131 Speed limit sign and red banner on the screen** (ported, both cars, Speed limits)  
  Shows the speed limit of the map beside the set speed. When a lower limit is really there for 2 s and you are more than 30 % over it, a red banner blinks for up to 6 s. After 5 s without the map program the sign goes away. *Row:* "No Speed Limit Display/Warning" (`NoSpeedLimitDisplay`, default off). *Other settings:* `ShowRoadName`.  
  First built on 2026-06-01 on the older xnor base (branch mapd2xnor); in this line since 2026-06-22. Last change 2026-11-29. Commits 4ce88205 7df335de ca9a8e83 de119770 e3590707 7138e9a5. Code `speed_limit.py:SpeedLimitRenderer`. Tags mapd2pnw mapd2xnor mapsl2pnw.

- **F148 Lane change without a nudge on the wheel** (changed, both cars, Steering and lane changes)  
  Put the blinker on and the car changes the lane after 0.75 s, with no push on the steering wheel. With the toggle ON you must push the wheel as in the base software. Works on the Tesla Model S and the F-150 Lightning, from 20 mph. *Note:* The base removed the end phase of a lane change. The port keeps the pause between two changes with an own timer of 1.0 s (AUTO_LANE_CHANGE_PAUSE), so a blinker that stays on does not start the next change at once. *Row:* "Nudge for Lane Change" (`NudgeForLaneChange`, default off).  
  First built on 2026-06-01 on the older xnor base (branch auto2xnor); in this line since 2026-06-22. Last change 2026-06-22. Commits f7a8c5cd. Code `desire_helper.py:AUTO_LANE_CHANGE_DELAY`. Tags auto2pnw auto2xnor.

- **F222 Map program mapd** (changed, both cars, Maps and location)  
  The map program mapd gives speed limits, road names and curve speeds from OpenStreetMap. This version has its own build of mapd v2.3.1, because the message system of 0.11.3 has 25 reader slots and not 15. The version and the checksum are fixed. *Note:* Changed: new file name mapd-r25 beside the old one. The old program is refused, because it would damage the messages of this version.  
  First written on an older branch on 2026-06-01, moved to this line on 2026-06-22. Last change 2026-09-13. Commits 4ce88205 7df335de 4f191ee8 8f944c89 848f9004 35282a24 60550eee. Code `mapd/installer.py:start_refusal`. Tags mapd2pnw mapd220-2pnw mapd230pin2pnw mapd231pin2pnw.

#### 2026-06-08

- **F287 MG ZS 2025 car port** (upstream, device, Car detection and panda safety)  
  Support for the MG ZS with a petrol engine, with its own safety option and the indicator signals. The owner does not use this car. *Note:* The first version made the Raven an unknown car, so it was taken out for a short time (3d87fe685b) until empty firmware lists could not match any more.  
  Last change 2026-06-27. Commits beb1c767 a6be780f d9aec556 534ac1f2 19460eba 3d87fe68. Code `mg.h:MG_PARAM_NON_EV`.

- **F327 Mode button on the driving screen: CES, Experimental or Chill** (changed, both cars, Screen and alerts)  
  Tap the wheel symbol at the top right to change between automatic (CES) and Chill, and with openpilot longitudinal also Experimental. The choice stays for this drive. Yellow means that CES chose Experimental by itself, orange that you chose it, white means CES in Chill. With Ford's cruise, Chill switches the curve slowdown off. *Note:* openpilot 0.11.3 no longer has Experimental mode as a setting. We keep the setting and send the state in an own message. *Other settings:* `CESButtonState` `ConditionalExperimentalSwitching` `ExperimentalMode` `ExperimentalModeConfirmed`.  
  First built on 2026-06-08 on the older xnor base (branch ces2xnor); in this line since 2026-06-22. Last change 2026-12-27. Commits 7006410a 261cc6ad db8b3913 7a8248a0 b95a9e79 d6f78464 c13e342b 2b0d7370 0a7e615a 3ce88b29 e282a2f2 91a1f01e f662d299 379b34c3 801c77e6. Code `exp_button.py:select_ces_cycle`. Tags ces2pnw icbm2pnw uicpu2pnw.

#### 2026-06-13

- **F50 Experimental or Chill by itself: CES mode (Off, Light, Standard)** (ported, both cars, Speed control, following and stopping)  
  CES switches between Chill (steady speed control) and Experimental (the driving model also controls the speed) by itself. Reasons for Experimental are curves, stops, low speed and a slow lead. Low speed means under 40 mph without a lead and under 45 mph with one, but not where the map limit is 50 mph or more. Standard stays at least 8 s in Experimental and 5 s in Chill, Light 12 s and 8 s, and Light brakes more softly. *Note:* The code did not change. Upstream 0.11.3 has no Chill mode any more, so the port also keeps Chill itself (own entry). *Row:* "CES Mode" (`CESMode`, default Off). *Other settings:* `CESCurves` `CESStops` `CESLowSpeed` `CESLead` `CESButtonState` `ConditionalExperimentalSwitching` `ExperimentalMode`.  
  First built on the older xnor branch (ces2xnor, 2026-06-13); it came to this fork on 2026-06-22. Last change 2026-06-27. Commits 7006410a 6898a399 326e5bd7 2627be5b. Code `ces_pnw.py:ConditionalExperimentalSwitching`. Tags ces2pnw ces2xnor light-ces-gentle.

- **F102 Curve speed from the camera (VTSC)** (ported, both cars, Curves)  
  With openpilot longitudinal the car slows for curves that the camera sees up to 8 s ahead. It aims at 2.5 m/s2 to the side and brakes with 1.2 m/s2, up to 2.5 for a sharp curve. It never goes under 15 mph and can only lower the speed. Light mode is softer (1.0 and 1.5). *Note:* Only with openpilot longitudinal. Works with CES mode on. *Row:* "CES Mode" (`CESMode`, default Off). *Other settings:* `VTSCStatus`.  
  First built on the older xnor branch (2026-06-13); it came to this fork on 2026-06-22. Last change 2026-07-01. Commits 7006410a 2391303d b48b81fb c6285c2e bb8c0d0e. Code `vtsc_controller.py:VTSCController`. Tags vtsc.

#### 2026-06-15

- **F344 Hotspot gives internet over LTE** (ported, both cars, Wi-Fi, LTE and remote access)  
  Phones and laptops on the hotspot get internet through the LTE of the comma. The comma sets the needed network rules itself, because the stock software turns them off without a comma prime plan.  
  First written on an older branch on 2026-06-15, moved to this line on 2026-06-22. Last change 2026-06-23. Commits e74f1ffa 8e3c4e24. Code `wifi_manager.py:_set_tethering_nat`. Tags network2pnw.

- **F346 Hotspot that stays on** (ported, both cars, Wi-Fi, LTE and remote access)  
  The comma keeps its own hotspot on, also after a restart. The row "Enable Tethering" stores the wish, and a small service brings the hotspot back if it goes down. *Row:* "Enable Tethering" (`TetheringEnabled`, default off).  
  First written on an older branch on 2026-06-15, moved to this line on 2026-06-22. Last change 2026-06-23. Commits e74f1ffa 8e3c4e24. Code `network_arbiterd.py:HOTSPOT_SUBNET`. Tags network2pnw network2xnor.

- **F347 LTE comes back after a carrier block** (ported, both cars, Wi-Fi, LTE and remote access)  
  After 4 failed dials the comma stops the modem service for 30 s, then 2, 5 and 10 minutes. Without this pause the carrier never lifts its block. It does not do this in a place without coverage, and it always starts the modem again.  
  First written on an older branch on 2026-06-15, moved to this line on 2026-06-22. Last change 2026-12-19. Commits e74f1ffa 9553c7a1 5e648823 da5c86b0 c42992e7 87767d7a 97ddfa3e f13afde5 4b271233 80de5e64 a08d6d8c 64c538b5 d200a345 c81df60f. Code `lte_guard.py:decide_lte_guard`. Tags network2pnw agnos20pnw.

- **F363 Wi-Fi preferred networks** (ported, both cars, Wi-Fi, LTE and remote access)  
  You can save preferred networks. When one is in range, the comma leaves its hotspot and joins it. Names are compared without a difference between capital and small letters. *Note:* "Add Network Here" saves the network with the present place. "Priority Networks" shows the list and removes entries. *Rows:* "Add Network Here" (`TetheringPriorityNetworks`, default empty list), "Priority Networks" (`TetheringPriorityNetworks`, default empty list). *Other settings:* `TetheringPriorityWifi`.  
  First written on an older branch on 2026-06-15, moved to this line on 2026-06-22. Last change 2026-08-20. Commits e74f1ffa bfb6d9e1 d8282512. Code `priority_networks.py:select_available`. Tags network2pnw.

- **F364 Wi-Fi search only near saved places** (ported, both cars, Wi-Fi, LTE and remote access)  
  The comma looks for a preferred network only within 250 m of its saved place, because each search disturbs the hotspot. It learns the place by itself. A network that moves with the car has no place. *Other settings:* `TetheringHomeLocation`.  
  First written on an older branch on 2026-06-15, moved to this line on 2026-06-22. Last change 2026-08-20. Commits e74f1ffa 081c256f d8282512. Code `geo_gate.py:HOME_GEOFENCE_M`. Tags network2pnw uploadgate2pnw2.

- **F383 Uploads of the full logs and the HD road video** (ported, both cars, Uploads and recording)  
  The comma also sends the full logs and the HD video of the two road cameras by itself, not only the small files. The order is: small device logs, small drive logs, small video, full logs, and last the HD video. The video of the cabin camera is never sent by itself.  
  First written on an older branch on 2026-06-15, moved to this line on 2026-06-22. Last change 2026-09-23. Commits 81ef0776 d089369d 702487b1 c2ac9399. Code `uploader.py:uploadable_firehose_files`. Tags connect2pnw uploadprio2pnw cesarchive2pnw.

#### 2026-06-22

- **F29 Lane change: inputs from the model program** (ported, both cars, Driving model and Jetlink)  
  The model program gives the lane change logic the car it drives and the road edges that the model sees. The lane change without a push at the wheel and the stop at a road edge are built on this. *Note:* The two features themselves have their own entries.  
  Last change 2026-12-20. Commits f7a8c5cd 218eeeec 90519cb3. Code `modeld.py:RoadEdgeLaneChange`. Tags auto2pnw roadedge2pnw.

- **F44 Chill mode kept: speed control without the driving model** (changed, both cars, Speed control, following and stopping)  
  Upstream 0.11.3 removed Chill, so its speed plan always listens to the driving model. Our planner keeps both: in Chill only the lead and the set speed count, in Experimental the lower of that plan and the model's plan is used. When the mode is not known, the model's limits stay on and nothing speeds the car up. *Note:* Written again for 0.11.3: the mode now travels in the message selfdriveStatePnw, because upstream took the field away. The feel must be the same as before.  
  Commits 7006410a. Code `longitudinal_planner.py:_experimental`. Tags port0113.

- **F49 Driving Personality: following time** (changed, both cars, Speed control, following and stopping)  
  The row sets how close the car follows: Aggressive 1.25 s, Standard 1.45 s, Relaxed 1.75 s. On the Lightning with Alpha Long the truck's own gap button does this and the row says so. *Note:* Upstream 0.11.3 uses 1.45 s for Relaxed too. The port keeps our 1.75 s. *Row:* "Driving Personality" (`LongitudinalPersonality`, default Standard).  
  Commits 7006410a. Code `long_mpc.py:get_T_FOLLOW`. Tags port0113.

- **F125 mapd suggested speed as a speed cap** (ported, both cars, Speed limits)  
  The map program can suggest a speed. When it does, 2 m/s or more, the plan takes it as an upper limit. It is off in the default map settings. *Note:* Reduce only. *Other settings:* `MapdSettings`.  
  Commits 4ce88205. Code `longitudinal_planner.py:MIN_MAPD_SUGGESTED_SPEED`.

- **F176 Driver monitoring: red alert slows the car at once** (ported, both cars, Driver monitoring)  
  When the driver does not react and the red alert starts, the car slows down immediately. The base software waits 5 s more.  
  Commits eecc900e. Code `policy_pnw.py:noResponseForceDecel`. Tags dmon2pnw.

- **F325 Lower right box: what the automatic Experimental mode does** (ported, both cars, Screen and alerts)  
  While driving, a small box shows 2 to 5 lines: the mode, three dots for map, GPS and speed control, and only what happens now, such as a slowdown and its reason. At a stop it becomes a card with all values in fixed places, so you can check the system. *Row:* "Hide CES Debug Information" (`HideCESDebug`, default off). *Other settings:* `CESStatus` `VTSCStatus`.  
  Last change 2026-12-26. Commits 7006410a 7df335de 6898a399 326e5bd7 05f8a75c 2627be5b 93599d73 c6285c2e 8a692f27 86182b14 118f602a 5d380e97 4816a48a 261cc6ad c7ce7977 379b34c3 cc0c33d7 e694ca58 fbc34dc5 c579bb87 d3c34acc 0e19b44e 720d5eb2 6d3b3e21 3f2da967 9063aae0 73a3149e 31705f50 fe50f2a3 924babf7 b53650cf 16e8ebb5 cf4956e6 6160f0f1 6a89ea96 50666b4b c88ed0e5 84b50fa0. Code `ces_status.py:CesStatusRenderer`. Tags ces2pnw cesui2pnw dumpui2pnw dumpnarrow2pnw.

- **F342 Guest Wi-Fi terms page** (ported, both cars, Wi-Fi, LTE and remote access)  
  The comma accepts the terms page of a known guest Wi-Fi by itself: it opens the page, sends the form and logs in at the gateway. Then it checks for real internet. This runs beside the normal work and never blocks LTE or the hotspot.  
  Last change 2026-07-08. Commits e74f1ffa 2b9a7500 bf25dfb3 01fcddf3 3efcef25 ac392881 2ad702ff 761878c7. Code `captive_portal.py:_gateway_login_url`. Tags network2pnw.

- **F345 Hotspot password, address and hidden network rows** (upstream, both cars, Wi-Fi, LTE and remote access)  
  The network page also has rows for the password of the hotspot, the address of the comma and a hidden network. *Rows:* "Tethering Password" (set by the device), "IP Address" (display only), "Hidden Network" (button).  
  Commits e74f1ffa. Code `network.py:Tethering Password`. Tags network2pnw.

- **F373 Full disk: files that are already sent go first** (ported, both cars, Uploads and recording)  
  When less than 5 GB or 10 % is free, the comma first deletes files that are already in the storage. After that it deletes HD video that was not sent, and logs that were not sent only at the very end.  
  Last change 2026-10-14. Commits 81ef0776 702487b1 0fd1791e 43f7021e. Code `deleter.py:strip_hd_video`. Tags uploadprio2pnw deleterhdfirst2pnw.

- **F410 Pause Updates: row that stops the updater at once** (ported, both cars, Updates, start and system)  
  The row "Pause Updates" on the Software page stops and starts the updater within about a minute, without a restart. While it is ON the device loads and installs no updates. *Row:* "Pause Updates" (`DisableUpdates`, default off).  
  Last change 2026-07-11. Commits ee09e41d ccec4259 e74f1ffa. Code `updated.py:DisableUpdates`, `ui/layouts/settings/software.py:DisableUpdates`. Tags location2pnw network2pnw update2pnw.

- **F455 LTE signal log** (ported, device, Logs and measurement)  
  Changes of the LTE signal, the band and the operator are written to the log.  
  Last change 2026-12-17. Commits e74f1ffa 9553c7a1. Code `network_arbiterd.py:_log_signal_if_changed`. Tags network2pnw.

#### 2026-06-23

- **F218 Map data for the screen and the speed features** (ported, both cars, Maps and location)  
  A small bridge gives the speed limit, the road name, the kind of road and the curve speeds of the map to the other programs. Curve speeds that are not a number are removed. *Other settings:* `MapSpeedLimit` `RoadName` `WayRef` `RoadContext` `MapTargetVelocities` `MapWayOffset` `MapConditionalSpeedLimit`.  
  Last change 2026-08-11. Commits 7df335de 4e2a98d0 2627be5b 73a3149e 4f191ee8. Code `mapd_configd.py:MapSpeedLimit`. Tags mapd2pnw mapready2pnw.

- **F221 Map program is kept outside the source folder** (changed, both cars, Maps and location)  
  The program file is in the data folder, so an update cannot delete it. It is downloaded again and again until it is there and the checksum is right. *Note:* Changed: the map process itself downloads the file and checks it before each start. Before, a thread of the manager did it once.  
  Last change 2026-08-15. Commits 5917a25f aaf8002c ac64af3f. Code `mapd/installer.py:ensure_mapd`. Tags mapd2pnw.

- **F331 Settings page: a missing setting does not crash the screen** (ported, both cars, Screen and alerts)  
  If a row uses a setting that is not registered, the row is hidden and the log says so. Before, the whole screen restarted again and again.  
  Last change 2026-08-11. Commits d349db0a 326e5bd7 0872ccd8 901f2995. Code `toggles.py:not registered in params_keys.h`. Tags ces2pnw lebowski2pnw.

- **F332 Settings page: own rows, live state, and grey rows for the other car** (ported, both cars, Screen and alerts)  
  The Toggles page has the rows of all own features. A default is always OFF, so a feature that runs by default has a row "Disable ...". Rows that are only for one car are grey on the other car, with the reason. Some rows show the live state in the title or text.  
  Last change 2026-10-04. Commits 6898a399 e694ca58 3f8df8df fe50f2a3 61418263 60db827c 8becdc00 bf9fb16f 62d4569f 8e517639 f53fbcbb. Code `toggles.py:CAR_GATED`. Tags toggles2pnw toggles-invert2pnw.

- **F378 Sidebar: upload state and speed** (ported, both cars, Uploads and recording)  
  The word CONNECT is green while the small log files upload and blue while video and full logs upload, with the speed in Mbps. It goes back to normal within about a second when the network is lost. *Other settings:* `FirehoseActive` `FirehoseSpeed` `Pass1UploadActive`.  
  Last change 2026-07-09. Commits 8144fdbb 6122bef6 0ad255cd 4b5cdac8 c591b1f0. Code `sidebar.py:FirehoseSpeed`, `uploader.py:_firehose_network_guard`. Tags connect-upload-status connect2pnw.

- **F382 Uploads go to the owner's own storage** (ported, both cars, Uploads and recording)  
  All drive files go to our own server by default, also when the setting is lost after a new install. With comma's address the files would be marked as sent without being stored.  
  Last change 2026-07-13. Commits d089369d 91bd6717. Code `common/api.py:API_HOST`. Tags connect2pnw.

- **F389 Uploads: one HD video between small files** (retired, both cars, Uploads and recording)  
  The uploader sent one HD file after some small files, so that video was not left behind. *Note:* Removed on 2026-09-23: now each log goes before any video.  
  Last change 2026-09-23. Commits d089369d 702487b1 c2ac9399. Tags connect2pnw.

- **F401 Extra programs cannot stop driving** (ported, both cars, Updates, start and system)  
  A crash of the map programs, the location service, the curve table updater, remote access, Jetlink, the software updater or the network program does not block or stop openpilot. Only the feature itself is off then. All other programs still count.  
  Last change 2026-12-27. Commits e511771d e39bcb44 96fad9fd. Code `selfdrived.py:NON_ESSENTIAL_PROCS`, `selfdrived.py:curvedb_updated`. Tags mapd2pnw tailscale2pnw reviewfix2pnw.

- **F421 Settings calls fit the base version** (retired, device, Updates, start and system)  
  Early ports used a call form that the base version did not know, and the screen crashed. The calls were changed. *Note:* Only for the old base. 0.11.3 knows the form with block=True, and all our calls use it now.  
  Commits d349db0a. Tags fix.

- **F423 Settings store: all own settings are registered** (ported, both cars, Updates, start and system)  
  All own settings have a type and a default. A test compares them with the list of the old version, so no setting of the owner is lost at the switch to 0.11.3. *Note:* The settings listed here are still registered, but nothing reads them any more. *Other settings:* `ApiCache_Device` `IsOnroad` `IsTakingSnapshot` `LiveParameters` `OSMDownloadBounds` `OSMDownloadLocations` `Offroad_IsTakingSnapshot` `Offroad_NeosUpdate` `Offroad_NoFirmware` `Offroad_OSMUpdateRequired` `OsmAutoRequested` `OsmDbUpdatesCheck` `OsmDownloadedDate` `OsmLocal` `OsmLocationName` `OsmStateName` `PandaSignatures` `PandaSomResetTriggered`.  
  Last change 2026-08-21. Commits d349db0a 326e5bd7 4712fd77 901f2995 b658c4b9 68335967 3c89ed04. Code `test_params_keys_pnw.py`. Tags port0113.

- **F470 Build check for the 3pnw release branch on ARM** (ported, both cars, Tests and developer tools)  
  GitHub builds the software on an ARM computer for each change of the branch 3pnw. The camera and video parts are left out, because they build only on the device. A short document says how a release is made.  
  Last change 2026-07-20. Commits d67f0f10 7f874a08. Code `3pnw-release.yaml:3pnw compile check`, `3pnw-release.yaml`. Tags 3pnw ci.

#### 2026-06-25

- **F388 Uploads: older rules for the network** (retired, both cars, Uploads and recording)  
  Earlier rules: only when parked, only at home, or on each free Wi-Fi. *Note:* Replaced by "Uploads only over a preferred Wi-Fi" on 2026-12-26.  
  Last change 2026-09-10. Commits 3679a5b0 31198198 081c256f d8282512 6ad65ca2 718079e7. Tags uploadgate2pnw uploadgate2pnw2 uploadanywifi2pnw uploadgate3pnw connect2pnw.

- **F511 Feature list, front page and credits** (ported, both cars, Documentation)  
  PNW-PILOT-FEATURES.md lists the features with dates, README.md is the front page with the install addresses, and CREDITS.md names the inventors of each idea.  
  Last change 2026-09-23. Commits 34fb2046 38f94584 6d052822 d7160be8 49e5a2c2 e3c3f102 022e222d 6ac17225 8d7984f7 a9ae01f7 71f0cfca. Code `PNW-PILOT-FEATURES.md`. Tags docs.

#### 2026-06-27

- **F103 Curve speed from the map, before the camera sees the curve** (ported, both cars, Curves)  
  Map curves up to 12 s and 500 m ahead slow the car early. A map curve counts when it is at least 10 mph under the set speed. A small drop of 1 mph shows every curve that the map knows. *Note:* Only with openpilot longitudinal. The parameter is on by default and has no row in the settings. *Other settings:* `VtscMapCurves`.  
  Commits 05f8a75c 2bcc1525 21c6458f. Code `vtsc_controller.py:_fold_map_curve`. Tags ces-i90-2pnw.

- **F189 Police reports on the driving screen** (ported, both cars, Police alerts)  
  The box "HAPPENING AHEAD" shows the nearest police report up to 15 miles ahead, with the distance, the age as "(N min)" and if it is on your side of the road. It shows red text when the source has an error and grey text when it waits for speed. *Note:* The toggle turns off the whole box: police, chargers and rest areas. *Row:* "Disable Location Services" (`DisableLocationServices`, default off). *Other settings:* `LocationServices`.  
  Last change 2026-08-13. Commits 04742935 3111dfb3 13492c9d ee19608f 0565e31a 3a6ed376 9ecdab62. Code `location_servicesd.py:_line_police`. Tags location2pnw police2pnw waze-reason-display2pnw.

- **F191 Police source: first test version** (retired, both cars, Police alerts)  
  In June 2026 the device asked the police source directly, for a test. *Note:* Replaced by the shared server in the same summer.  
  Commits 045b7678. Tags location2pnw.

- **F203 Chargers: fast chargers ahead** (ported, both cars, Chargers and rest areas)  
  The box shows the next DC fast charger of any network, with its name, power, distance and compass direction. On a freeway it must be within 1 mile of the road and up to 6 miles ahead. In town all within 3 miles count. *Note:* The list of all US fast chargers is part of the software. Networks are not filtered.  
  Last change 2026-07-06. Commits 04742935 fa890c75 0987549a 3111dfb3 13492c9d 0565e31a. Code `location_servicesd.py:_pick_ev`. Tags location2pnw.

- **F208 Rest areas ahead** (ported, both cars, Chargers and rest areas)  
  The box shows the next rest area in your direction. The list has I-5, I-90, I-82, US 12 and US 95. Off these roads it looks up to 15 miles ahead and up to 1.5 miles beside the road.  
  Last change 2026-07-08. Commits 04742935 2cba89e1 7b1514fe 13492c9d 56036e21. Code `location_servicesd.py:select_rest`. Tags location2pnw.

- **F316 Driver face symbol in the top row** (ported, both cars, Screen and alerts)  
  The symbol of the driver camera moved from the lower left to the top row beside the speed limit sign, to make room for the lower left box.  
  Last change 2026-07-06. Commits ec018ce6 8a692f27. Code `ui/onroad/driver_state.py:UI_CONFIG`. Tags location2pnw.

- **F321 HAPPENING AHEAD: box for police, rest areas and chargers** (ported, both cars, Screen and alerts)  
  One box at the lower left of the screen shows police reports, the next rest area and the next fast charger with distances. In town its title is "NEARBY (3 MI)". It keeps the width of its title, gets wider only when there is no more height, and makes the text smaller only as the last step. A line stays for 8 s when its data is lost for a moment, so the box does not flicker. *Note:* The box only shows, it never controls the car. The search for police, rest areas and chargers has its own entries. *Row:* "Disable Location Services" (`DisableLocationServices`, default off). *Other settings:* `LocationServices`.  
  Last change 2026-12-25. Commits 04742935 ec018ce6 fa890c75 0987549a 3111dfb3 13492c9d 62b9254c 045b7678 2cba89e1 7b1514fe ee09e41d 93599d73 d6d4893d c0e70379 b9e0184f 5c329434 c6285c2e bb8c0d0e 8a692f27 86182b14 4bd1c98a 56036e21 e0729b26 246eaa7b 3a6ed376 fe50f2a3 9ecdab62 e0cd5da0 7ce7de10 5ec331d8 47be7e21 968e078a 7138e9a5 08c7ed4a 0b613a8d e001c356 67626306. Code `location_services_status.py:LocationServices`, `location_services_status.py:LocationServicesStatusRenderer`. Tags location2pnw locdebounce2pnw.

- **F483 Panda, car code and Jetlink come from our own repositories** (changed, device, Tests and developer tools)  
  The panda, opendbc and Jetlink parts are pinned to our own public copies with a fixed version, so a release depends only on them. *Note:* Changed: the panda and opendbc copies have a new branch for this version (master-pnw-0113).  
  Last change 2026-12-25. Commits 68d74569 623c4c0f 0a795f46 da328b07. Code `.gitmodules:../pnw-opendbc.git`, `.gitmodules:master-pnw-0113`. Tags pnw.

#### 2026-06-28

- **F37 Acceleration: brisker on ramps and highways** (ported, both cars, Speed control, following and stopping)  
  The highest acceleration of the plan is 1.6 m/s2 from standstill, 1.5 at 22 mph, 1.4 at 56 mph and 1.2 at 90 mph. Less is allowed while the car turns. It makes merges quicker. *Note:* Upstream 0.11.3 took this table out and lifts the plan with its own AccelBoost. The port keeps the table and does not use AccelBoost.  
  Last change 2026-07-06. Commits bcbb4ba9 1438571c. Code `longitudinal_planner.py:A_CRUISE_MAX_VALS`. Tags long2pnw.

- **F47 Curves switch to Experimental, but not behind a faster lead or on a merge** (ported, both cars, Speed control, following and stopping)  
  CES goes to Experimental for a curve that needs 1.9 m/s2 or more to the side, and leaves it under 1.3 m/s2. It looks 3.5 s ahead with the camera and 10 s with the map. Above 55 mph only sharp curves count (under 30 m/s). A lead within 100 m that is not slower than you, or a strong acceleration on a ramp, holds the switch back.  
  Last change 2026-07-10. Commits f31a5749 0987549a c6285c2e 092ee322 be9c1c4d 29a951db. Code `ces_pnw_constants.py:CURVE_LEAD_PACE_DREL`. Tags ces2pnw.

- **F182 Police alerts: blue banner POLICE AHEAD** (ported, both cars, Police alerts)  
  A blue banner "POLICE AHEAD" flashes when a confirmed police report is 0.5 mile ahead or less. It stops after 15 s for each report. An unconfirmed report gives no banner, only a line in the box. *Note:* Banner only, no sound: see the entry of the siren.  
  Last change 2026-08-17. Commits ee09e41d d6d4893d 5c329434 a05ba638 7ce7de10. Code `location_services_status.py:_POLICE_BANNER_MAX_S`. Tags location2pnw policetier2pnw.

- **F204 Chargers: slow Level 2 chargers** (ported, both cars, Chargers and rest areas)  
  With this toggle the box also shows slow Level 2 chargers. Their list (about 3 MB) is downloaded only then. A slow one is hidden when a fast one is within 5 miles of it, and a fast one is preferred when it is at most 3 miles farther. *Row:* "Display slow Level 2 chargers" (`EvIncludeLevel2`, default off).  
  Last change 2026-07-08. Commits ee09e41d 93599d73 e0729b26. Code `location_servicesd.py:_annotate_near_fast`. Tags location2pnw.

- **F206 Rest area distance in calm steps** (ported, both cars, Chargers and rest areas)  
  The distance to a rest area changes in steps of 1 mile when it is far and of 0.2 mile below 3 miles.  
  Commits 7b1514fe. Code `location_servicesd.py:_line_static`. Tags location2pnw.

- **F219 Map download state on the screen** (ported, both cars, Maps and location)  
  The debug box shows the download of the map in percent. *Other settings:* `MapDownloadStatus`.  
  Last change 2026-08-15. Commits 93599d73 924babf7. Code `mapd_configd.py:MapDownloadStatus`. Tags location2pnw.

- **F338 Police alerts: siren sound (switched OFF in the code, banner only)** (ported, both cars, Sound)  
  The police siren does not sound. It is switched OFF in the code (SIREN_ENABLED = False) since 2026-07-01, on the owner's wish: only the banner shows. The sound file and the code are still there: with the switch in the source at True, a short siren would sound once for each report 0.5 mile ahead, never over an alert sound of openpilot. *Note:* Same in 3devpnw and in the port. There is no toggle for it.  
  Last change 2026-09-05. Commits c0e70379 b9e0184f 5c329434 03de92ca. Code `soundd.py:SIREN_ENABLED`. Tags location2pnw.

- **F514 Supported cars list: automatic update** (upstream, device, Documentation)  
  A scheduled job keeps docs/CARS.md up to date.  
  Last change 2026-08-11. Commits 4d1d6a57 1f82c983. Code `opendbc_repo/docs/CARS.md:F-150 Lightning`.

#### 2026-06-29

- **F120 Sharp curves: slowest at the entry** (ported, both cars, Curves)  
  The car reaches the curve speed 2.5 s before the sharpest point, first by lifting off, then by braking. For curves under 67 mph it may brake more firmly. *Note:* Only with openpilot longitudinal.  
  Commits 39997887. Code `vtsc_constants.py:APEX_FINISH_S`. Tags sharpcurve2pnw.

### July 2026

#### 2026-07-01

- **F101 Curve speed does not go under the speed limit on highways** (ported, both cars, Curves)  
  On a highway the curve slowdown does not go under the posted limit, except for a sharp curve and except for the extra slowdown of the Lightning.  
  Last change 2026-09-14. Commits bb8c0d0e 4ffc7375 c919f6a9. Code `vtsc_controller.py:_is_freeway`. Tags vtsc.

- **F188 Police reports older than 20 minutes hidden (old rule)** (retired, both cars, Police alerts)  
  From 2026-07-01 to 2026-07-08 reports older than 20 minutes were not shown. *Note:* Removed after a week: the Waze app shows older reports too. Now the age is shown.  
  Last change 2026-07-08. Commits 5c329434 3a6ed376. Tags location2pnw.

- **F192 Police source: shared server without a key** (ported, both cars, Police alerts)  
  Reports come from our own small server, which asks Waze for all devices and stores the answer for a short time. A device with its own key can ask directly. The answer may be at most 30 minutes old.  
  Last change 2026-08-13. Commits 13492c9d caccb03a c84680ae e65b671d 3b19b0ab. Code `location_servicesd.py:PoliceUpdater`. Tags wazeproxy2pnw.

- **F195 Police: reports from the other side of the road** (ported, both cars, Police alerts)  
  A report that is surely for the other direction is not shown. When the direction is not known, the report is shown without a direction, because a missed report is worse than one too many.  
  Commits 5c329434. Code `location_servicesd.py:_police_dir`. Tags location2pnw.

- **F201 Chargers go away when you have passed them** (ported, both cars, Chargers and rest areas)  
  A charger leaves the box when you are 1 mile past it.  
  Last change 2026-07-06. Commits bb8c0d0e 0565e31a. Code `location_servicesd.py:_RecedeFilter`. Tags location2pnw.

- **F202 Chargers in the Tesla: Supercharger and others in turn** (ported, Raven, Chargers and rest areas)  
  In the Tesla the line changes every 4 s between the next Supercharger and the next charger of another network.  
  Commits bb8c0d0e. Code `location_servicesd.py:EV_ALT_S`. Tags location2pnw.

#### 2026-07-06

- **F82 Curve slowdown: a tight map curve is taken as it is** (ported, both cars, Curves)  
  The map speeds are raised on wide curves and hardly on tight ones. For the truck the factor is 1.10 up to 50 mph and 1.35 from 60 mph. On the Model S it goes from 1.35 at 30 mph to 1.8 at 65 mph.  
  Last change 2026-08-11. Commits 0ba1692b 4beb96f8 fad4023e. Code `ces_pnw.py:icbm_map_eff_scale`. Tags icbmcurve2pnw sharpcurve2pnw.

- **F173 Driver monitoring: low sun gives fewer false alerts** (changed, both cars, Driver monitoring)  
  With low sun the camera is unsure where you look. openpilot then waits 30 s before it changes to the wheel touch alerts. *Note:* 0.11.3 has a new camera model, so the limits of the base are used: phone 0.5 (before 0.6) and uncertainty 0.3 (before 0.45). Make a drive with low sun before this is final.  
  Commits 2fc78f0f 8a692f27. Code `policy_pnw.py:PnwDriverMonitorSettings`. Tags glare2pnw.

- **F194 Police: nearest report first** (ported, both cars, Police alerts)  
  The nearest report is shown first. Reports under 1 mile always win. A report must be in front of you (90 degrees to each side, 15 more once it is shown) and goes away when you are 0.3 mile past it.  
  Last change 2026-09-08. Commits ee19608f ca9a8e83 5ec331d8 5d456524 a94ca61f 471685bb. Code `location_servicesd.py:_PoliceRecede`. Tags police2pnw policenear2-2pnw freshness2pnw.

- **F220 Map program always finds the message queues** (ported, both cars, Maps and location)  
  The map program gets the fixed prefix of the message queues at its start. Without it, a race at boot could leave a whole drive without map data.  
  Commits 2fc78f0f. Code `mapd/installer.py:USE_MSGQ_PREFIX`. Tags mapd2pnw.

- **F386 Uploads: hold the HD video** (ported, both cars, Uploads and recording)  
  With this toggle the HD video stays on the device. Logs and the small video still go. *Row:* "Defer HD Video Upload" (`DeferHDVideoUpload`, default off).  
  Commits 5db7e686. Code `uploader.py:DEFER_HD_PARAM`. Tags connect2pnw.

- **F441 Drive log ces_events** (ported, both cars, Logs and measurement)  
  A drive writes about one line per second with speed, set speed, lead, curve, limit, mode and reasons to /data/pnw/ces_events.jsonl. The file rotates at 20 MB and keeps 8 parts. *Note:* Logging only. The names of some source messages changed with 0.11.3.  
  Last change 2026-09-24. Commits 0565e31a 0ba1692b 29e4711f 7a8248a0 610697bd 2e4bcec4 7124b705 b658c4b9 68335967 3c89ed04 702487b1 86b868a5 60550eee b72bed40. Code `ces_pnw.py:_event_record`. Tags vtsctele2pnw satele2pnw bsm2pnw.

- **F454 Log of the network and signal on the road** (ported, both cars, Logs and measurement)  
  Each 15 s the comma logs the link, the operator, the signal and the place. The file turns at 10 MB and the archive holds at most 100 MB. This gives a map of the LTE coverage.  
  Last change 2026-12-17. Commits 0ba1692b e81140f0 aa2c045b 81e46cdc. Code `location_servicesd.py:NetLogger`. Tags location2pnw cesarchive2pnw.

#### 2026-07-08

- **F5 Driving model lebowski (older model)** (retired, both cars, Driving model and Jetlink)  
  The model that drove from July to December 2026, copied from comma's development version together with its runtime. Scarab took its place. *Note:* Replaced by Scarab on 2026-12-20, before the port. *Other settings:* `UsbGpuPresent` `UsbGpuCompiled`.  
  Commits 40cd9cb6 772c02cc 0872ccd8 7aeae76b 09fcf8cf f3889803. Tags lebowski2pnw.

- **F35 Model runtime of openpilot 1.0** (upstream, both cars, Driving model and Jetlink)  
  The program that runs the driving model (modeld) and its model files are in the openpilot 1.0 form: one big compiled model in place of a vision and a policy part. *Note:* 0.11.3 has the same runtime. The capnp memory leak fix is in it too. Our own guards are separate entries.  
  Last change 2026-12-20. Commits 1c70ff42 40cd9cb6 09fcf8cf 0c409435 fd6f815a. Code `modeld.py:ModelState`. Tags scarab2pnw lebowski2pnw.

- **F36 tinygrad version for the driving model** (upstream, both cars, Driving model and Jetlink)  
  tinygrad, the library that runs the models on the comma's graphics chip, is at the version that openpilot 1.0 uses. *Note:* 0.11.3 uses the same commit as we did.  
  Last change 2026-12-20. Commits 7aeae76b ffa2a24b. Code `.gitmodules:tinygrad`. Tags scarab2pnw lebowski2pnw.

- **F55 Lead probability: seen fast, lost slowly** (upstream, both cars, Speed control, following and stopping)  
  A lead is taken quickly and given up slowly, so it does not flicker. *Note:* Upstream #37879.  
  Commits bee61a1b. Code `radard.py:lead_prob_filters`.

- **F57 Radar error blocks engaging only with openpilot speed control** (upstream, both cars, Speed control, following and stopping)  
  With the car's own cruise control a radar error does not stop openpilot from starting.  
  Commits b9338053. Code `selfdrived.py:radarErrors`. Tags upstream2pnw.

- **F61 Red light: stop decision without a creep** (upstream, both cars, Speed control, following and stopping)  
  The rule that decides "now stop fully" looks at the real speed and the asked acceleration, not at a planned future speed. The car creeps less at the end of a stop. A safer way to read the wanted acceleration from the plan came the same way. *Note:* Two upstream changes that the old fork took early. 0.11.3 has them.  
  Last change 2026-08-15. Commits 6bf530ea 4bb6a2e2. Code `drive_helpers.py:should_stop`. Tags upstream2pnw.

- **F171 Cabin camera: better picture for driver monitoring** (upstream, both cars, Driver monitoring)  
  The picture of the cabin camera goes through one more block of the camera chip, which gives driver monitoring a better image.  
  Commits 110919c6. Code `bps_blobs.h`. Tags upstream2pnw.

- **F172 Driver monitoring: longer times to look away on highways, or everywhere** (changed, both cars, Driver monitoring)  
  Three settings. Default: vision alerts at 3, 5 and 11 s, wheel touch alerts at 15, 24 and 30 s. Highway: 30 s of looking away and 60 s of phone, only on a freeway or a one way road with 2 lanes or more, and for 90 s after it. Relaxed: 60 and 120 s, only when the owner unlocked it on the device. *Note:* Rewritten on the new monitoring code of openpilot. New lock: after 2 red alerts, or one red alert of 5 s, openpilot cannot be engaged for 1, 5, 15 and then 30 minutes. Before it was 10 red alerts or 30 s. *Row:* "Driver Monitoring" (`DmMode`, default Default (0)).  
  Last change 2026-10-01. Commits 30da50f3 7031f4ef 264124c6 f596d27a 10ef8719. Code `policy_pnw.py:PnwDriverMonitoring`. Tags dmroad2pnw dmtext2pnw.

- **F200 Chargers beside the road are not missed** (ported, both cars, Chargers and rest areas)  
  A charger within 2.5 miles is shown also when its angle to the road is large. Before, a charger directly at the exit could be left out.  
  Commits 246eaa7b. Code `location_servicesd.py:EV_NEARFIELD_MI`. Tags location2pnw.

- **F210 Calibration, position and steering delay: fixes of openpilot** (upstream, both cars, Maps and location)  
  Better timing and noise values in the position filter, no learning in reverse, no false "Device Remount Detected" after the first calibration, and tighter limits for the learned steering delay (from 50 mph, at most 0.65 s, old values are dropped after a change). *Note:* Taken early from openpilot. All are part of 0.11.3.  
  Last change 2026-12-20. Commits 00f46955 6175401c 86602268 ec9d83b7 20d523f9 4d690669 c90d93de. Code `lagd.py:MIN_VEGO`. Tags locodo2pnw calseed2pnw upstream2pnw locd2pnw.

- **F225 Map road type for driver monitoring and lane changes** (ported, both cars, Maps and location)  
  The bridge also gives one-way, number of lanes and road class, with a time stamp. Driver monitoring and the lane change use it to know a highway, and old data does not count. *Other settings:* `MapOneWay` `MapLanes` `MapHighwayClass` `MapHighwayClassTs`.  
  Last change 2026-08-16. Commits 30da50f3 a0b5ea08. Code `mapd_configd.py:MapHighwayClassTs`. Tags dmroad2pnw.

- **F313 Cruise fault: always an alert** (upstream, both cars, Screen and alerts)  
  When the cruise control of the car fails, openpilot stops with an alert and not silently.  
  Commits 70724fe8. Code `car_events.py:accFaulted`. Tags upstream2pnw.

- **F317 Driving Model Lagging alert only above 5 % lost frames** (ported, both cars, Screen and alerts)  
  The alert came too early on this device: one short delay in stop-and-go traffic gave a false take-control alert. It now needs more than 5 % lost camera frames; the base software uses 1 %.  
  Commits 205ca5c3 d5ce883e. Code `selfdrived.py:frameDropPerc`, `selfdrived.py:modeldLagging`. Tags lebowski2pnw upstream2pnw.

- **F341 Device can be found in the network** (ported, both cars, Wi-Fi, LTE and remote access)  
  The comma sends a 1 KB message each 5 minutes on any link and tells our own server its address in the local network. So the owner finds a comma that changes networks.  
  Last change 2026-10-15. Commits 19bedc17 081c256f 85d8b812. Code `uploader.py:LOCATOR_PING_S`. Tags connect2pnw uploadgate2pnw.

- **F358 Remote commands: quick answer to connect** (upstream, both cars, Wi-Fi, LTE and remote access)  
  An answer to the connect server is not held back by a large low priority message.  
  Commits 7e959434. Code `athenad.py:send_queue_push`. Tags upstream2pnw.

- **F398 Background work on the screen has low priority** (upstream, device, Updates, start and system)  
  The helper programs of the screen for alerts and prime status no longer run with real-time priority.  
  Commits 00e274e7. Code `realtime.py:drop_realtime`. Tags upstream2pnw.

- **F416 Screen drawing: exact 20 pictures a second** (upstream, device, Updates, start and system)  
  The wait between two pictures no longer drifts away from the display.  
  Commits 59a96e02. Code `application.py:vblank_control`. Tags upstream2pnw.

- **F418 Screen drawing: main thread on its own core, helpers with low priority** (changed, both cars, Updates, start and system)  
  Only the drawing thread of the screen has high priority and runs on core 0. Its helper threads, the Wi-Fi ones too, run on cores 0 to 3 with normal priority, so they cannot delay the driving model and the picture stays smooth. *Note:* 0.11.3 has an own solution on core 5. We kept ours, because it was measured on this device.  
  Last change 2026-12-24. Commits 00e274e7 342f2fac. Code `ui/ui.py:make_renderer_realtime`, `helper_cores.py:use_helper_cores`. Tags uiprio2pnw uicore2pnw.

- **F426 System files are read without a shell** (upstream, device, Updates, start and system)  
  A small security fix from openpilot for reading protected files.  
  Commits 1430d44a. Code `common/utils.py:sudo_read`. Tags upstream2pnw.

- **F459 Police forensics log** (ported, device, Logs and measurement)  
  For each report the log says why it was shown or not shown. The file is at most 2 MB.  
  Last change 2026-08-20. Commits 4bd1c98a 5fb1c732. Code `location_servicesd.py:_police_debug_log`. Tags police2pnw policedbguuid2pnw.

- **F481 Large model files in parts** (dropped, device, Tests and developer tools)  
  A helper that cut large model files into parts. *Note:* The base removed it and nothing uses it.  
  Commits 40cd9cb6. Tags lebowski2pnw.

- **F491 Speed control test bench with a lead car seen by the model** (ported, both cars, Tests and developer tools)  
  The simulated drives for the speed control can now have a lead car that the model sees right or wrong, and a radar track.  
  Last change 2026-12-27. Commits 6bf530ea 586446b6 51f51673 e308c082 1be09c98 547dd24d b60c3364 5acc5902 c5322ddc f9568c81. Code `plant.py`. Tags lead2pnw stophold2pnw autostartcam2pnw ssaactive2pnw.

- **F507 Documentation: feature pages** (ported, both cars, Documentation)  
  44 pages, one for each larger feature, with the design, the measurements and how to go back, for example the police source, the Wi-Fi and LTE rules, uploads and the driving models. All were moved into the source on 2026-07-18, and each page shows its last update.  
  Last change 2026-12-26. Commits b62b87aa 5fdbf832 488a6066 ed9c8813 2b0d7370 3b19b0ab d10e5a1a 80d80c33 a1c66de9 dd3d1f7f fb3869bc c519b70b 01eb35b5 d0a6b08a a538e0ed 4594a94f 3fa76e11 00b58cd8 4607e7af 0c91c4dd 256116ab 51342f55 b3e853b2 e805829f 06139b23 772c02cc f3889803 b1c31dd0 a87d665c. Code `pnw/README.md`, `WIFI-NETWORK-POLICY.md`. Tags docs.

- **F508 Documents: small corrections** (ported, both cars, Documentation)  
  Corrected version numbers and explanations in pages about the map program, the large model file and the base software.  
  Last change 2026-09-13. Commits 7da896db 7e49a4f5 35282a24. Code `MAPD-SYSTEM.md`. Tags docs.

- **F512 Pages for the base software and AGNOS** (ported, both cars, Documentation)  
  Pages about the AGNOS 20 change, the driving models Lebowski and Scarab, the taken openpilot changes and the message numbers, each with a way back.  
  Last change 2026-12-20. Commits b45c967b 7da896db 772c02cc f3889803 6e0f49c4 0330231e 62861e1b 97cb5087 5ae43293 87f9f3ca 5ad82010 19f8e9a1 cd0b1a05 261f7102 a87d665c 012d4bd6 f985fe39 283384b8 99925eef a8052c09 45ffd7a0 b7723ee6. Code `AGNOS20-PORT.md`. Tags agnos20pnw scarab2pnw lebowski2pnw upstream2pnw.

#### 2026-07-09

- **F1 Big model of comma for an external graphics card, not used** (dropped, device, Driving model and Jetlink)  
  comma's 1.7 GB model for an external graphics card was kept out of the download and out of the release. Here the big model runs on a computer through Jetlink instead. *Note:* Not needed any more: the file is not in this version at all, and the code for that card stays off (chestnut_compiled is False).  
  Last change 2026-07-20. Commits 376f0851 f0e467da 7e49a4f5. Tags lfs.

- **F406 Large files come from our own repository** (changed, both cars, Updates, start and system)  
  Models, pictures and sounds load from the file store of our own GitHub repository. The tool for this is changed from comma's own client to git-lfs, because comma's client reads only comma's store. *Note:* Changed inside: comma's lfs client is replaced by git-lfs. The driver sees no difference.  
  Last change 2026-12-20. Commits 376f0851 dcda290d 95eed237. Code `lfs.sh:git-lfs`. Tags updlfs2pnw.

#### 2026-07-10

- **F113 ICBM: curve slowdown with the truck's own cruise** (ported, Lightning, Curves)  
  With Ford's own cruise control openpilot cannot brake. So the comma lowers the set speed with button presses before a curve, one step of the cluster (1 mph or 1 km/h) per press, and back up after it. One press is 100 ms, the next one comes 300 ms later at the earliest. It presses only while cruise is on and ignores a command older than 2 s. It runs with CES on. *Note:* Used with stock cruise. With Alpha Long the speed plan does the slowdown. *Row:* "CES Mode" (`CESMode`, default Off). *Other settings:* `IcbmTarget`.  
  Last change 2026-08-11. Commits 63132bb7 7ea3dfd8 432c9981 db8b3913 7a8248a0 379b34c3 801c77e6 c65152b7 5ba5e080. Code `ces_pnw.py:_icbm_step`, `icbm_pnw.py:decide_press`. Tags icbm2pnw.

- **F267 Raven blind spot warning from the car** (ported, Raven, Tesla Model S (Raven))  
  openpilot reads the car's own blind spot warning. A lane change does not start into an occupied lane. If the car stops sending it, openpilot shows a CAN error and does not take it as "free".  
  An earlier version ran in June 2026 on an older branch (listed in the state of 2026-06-20). Commits e0a3b6e3 2b1c941d 29e4711f. Code `tesla/carstate.py:DAS_blindSpotRearLeft`. Tags bsm2pnw.

- **F277 Car detection by a list of own cars on the device** (changed, both cars, Car detection and panda safety)  
  A file on the device can name the own cars. If a car sends new firmware after an update, it is still recognised. One car can be named for the case that no vehicle number can be read. The file stays on the device and is not in the public code. *Note:* Changed in the port: a damaged or unreadable file is logged.  
  Last change 2026-12-27. Commits 05cc6174 ff58bc94. Code `car_helpers.py:pnw_fleet_config`. Tags fleet2pnw.

- **F279 Car detection: a car without firmware data can never match** (ported, both cars, Car detection and panda safety)  
  A car model with an empty firmware list matched every car. This made the Raven an unknown car. Such a model now never matches.  
  Commits 2236bcd5 daad1f70. Code `opendbc/car/fw_versions.py:match_fw_to_car_exact`. Tags bsm2pnw.

- **F281 Car detection: an unknown car never replaces the last good car** (ported, both cars, Car detection and panda safety)  
  When the car is asleep and not recognised, the saved car stays. The home screen keeps the name of the last car.  
  A first idea was written down in June 2026. Commits 193e3066. Code `card.py:fingerprint2pnw`. Tags fingerprint2pnw.

- **F284 F-150 Lightning: no false "SecOC" dashcam mode** (ported, Lightning, Car detection and panda safety)  
  Ford trucks with signed messages (SecOC) cannot be driven, and openpilot detects them by the size of two camera messages. The old check also fired when a message had not arrived yet, so the truck came up as a dashcam now and then. Now only a message that is present and not 8 bytes long counts. *Note:* Commit 63132bb7f3 also started the curve slowdown in log-only mode on the Lightning; that has its own entries in the group Curves.  
  An earlier version was made in June 2026 on an older branch; its exact date is not proved. Commits 765a1f57 63132bb7. Code `ford/interface.py:dashcamOnly`. Tags fordsecoc2pnw.

- **F424 Speed control setting stays when the car is not recognized** (ported, both cars, Updates, start and system)  
  A start without a car, or with an unknown car, no longer deletes the choice for openpilot speed control or Experimental mode. A bad recognition is also not saved over a good one.  
  Last change 2026-07-11. Commits 193e3066 acbe87fa. Code `test_param_preservation.py`. Tags fpcache2pnw fingerprint2pnw.

- **F428 Updates download also while you drive** (ported, both cars, Updates, start and system)  
  The updater runs all the time, not only when parked, because an electric car can be on for days. It installs only at a restart.  
  Last change 2026-07-11. Commits 574c6388 ccec4259. Code `process_config.py:always_run`. Tags update2pnw.

- **F490 Skills for the AI assistant are part of the code** (ported, both cars, Tests and developer tools)  
  The working rules for the AI coding assistant (how to build, deploy, test and review) are saved with the source code.  
  Last change 2026-12-17. Commits afcfd41b 623c4c0f 371e56dd 0a795f46 fafd6f41 b13a0f16 ec8cfad2 e79c5d20 4a576a0f 63e46c14 e694ca58 a9bb7cf0 a096f2fa 4d68beaa 96b0f058 d2ce0ed6 4853fded b067b22d 2c614186. Code `pnw-pilot-deploy/SKILL.md`. Tags skills.

#### 2026-07-11

- **F51 Follow path of BluePilot above 50 mph (removed)** (retired, Lightning, Speed control, following and stopping)  
  A BluePilot method shaped gas and brake above 50 mph with openpilot speed control. It stopped real braking when there was no car ahead, so it was removed on 2026-12-25. One brake message is now used at every speed. *Note:* Not in the new tree, on purpose.  
  Last change 2026-12-25. Commits 45d5b19c 1fb73dce 6bb8aeb0 2bc8cca8 e8f35e3e 2ce441fb 60a4f292 51342f55. Tags fordlong2pnw hwybrake2pnw.

- **F60 Red light: no change to Chill near a stop** (ported, both cars, Speed control, following and stopping)  
  CES never goes to Chill while the car stops for a red light. The rule for acceleration on a ramp cannot fire on the way to a light, and a clear stop wish of the model switches to Experimental at once.  
  Last change 2026-07-12. Commits c7ce7977 d03ffd79 7420120f a3f5fc01. Code `ces_pnw.py:_accelerate_zone`. Tags redlight2pnw stopintent2pnw.

- **F84 Curve slowdown: far map curves at high speed** (ported, Lightning, Curves)  
  At highway speed the truck already looks at map curves up to 500 m ahead, so that a big drop has enough time.  
  Commits 14da3d28. Code `ces_pnw.py:icbm_far_map_candidate`. Tags descentcurve2pnw.

- **F100 Curve slowdown: wild map values are ignored** (ported, both cars, Curves)  
  A map speed that is not a number or over 58 m/s is ignored. Map curve points next to noise in the map line do not start a slowdown.  
  Last change 2026-07-18. Commits 379b34c3 73a3149e 8ef40584 45047094. Code `ces_pnw.py:_map_v_sane`.

- **F112 Curves: the Lightning goes slower, more so downhill** (ported, Lightning, Curves)  
  The steering of the Lightning is weaker, so its curve speed is lower: 1 mph less up to 30 mph, 5 mph less between 45 and 62 mph, 1.5 mph less from 75 mph. Downhill it takes off more. The sum is 15 mph at most. *Note:* All values can be set in /data/pnw/curve.json.  
  Commits 175cc193 4ffc7375 19dbd641 14da3d28 de73e7bd. Code `lib/pnw_vehicle.py:curve_speed_penalty_ms`. Tags curveslow-lightning descentcurve2pnw icbmalign2pnw.

- **F121 Winding road downhill: one steady lower speed** (ported, both cars, Curves)  
  On a slope of 2 degrees or more with at least three curves ahead, the car keeps a steady speed, down to 82 % of the set speed. *Note:* Only with openpilot longitudinal.  
  Last change 2026-09-14. Commits 14da3d28 da0741eb 041a4213 a8a923d8. Code `vtsc_controller.py:twisty_section_cap`. Tags descentcurve2pnw twistyr2pnw.

- **F143 Four-signal steering for the Ford (BluePilot)** (changed, Lightning, Steering and lane changes)  
  With angle steering off, the Lightning uses all four steering signals of the truck: offset, angle, curvature and curvature rate. If this code fails, openpilot logs it and goes back to stock Ford steering. *Note:* Changed in the port: it does not steer in a human turn or at the reset at standstill, its state is cleared then, and a neutral message goes out before the fallback. No drive with it was recorded, so it needs a short test drive. *Row:* "No Ford Angle Steering" (`NoFordAngleSteering`, default off).  
  Last change 2026-12-27. Commits 14b0caac 19ad2728 deba3bd4 723e6b29 4353661e ea93519d 98956eca ec8cfad2. Code `lateral_curv_pnw.py:LateralCurvExt`. Tags fordsafety2pnw.

- **F145 Human turn: openpilot lets go when the driver turns sharply** (ported, Lightning, Steering and lane changes)  
  When the driver turns the wheel more than 45 degrees for 1.5 s, openpilot stops its steering request and starts again after the turn. If the wheel was already turned that far, the time is 3 s. *Note:* Angle steering uses this file. The simpler Ford steering uses HumanTurnHold in fordlat_pnw.py.  
  Commits 0ce08fb6 c772c6be. Code `human_turn_pnw.py:HumanTurnDetector`. Tags fordlat2pnw.

- **F153 Predicted curvature: less late steering out of a turn** (ported, Lightning, Steering and lane changes)  
  The command is a mix of 60 % of the curvature that the planner wants and 40 % of the one that the model expects 0.2 s later. It works above 9 m/s. *Note:* Idea from BluePilot. It is now a reserve: it runs only when both angle steering and the four-signal steering are not active.  
  Commits 2baaeec0 bbe5e89f. Code `ford/carcontroller.py:PC_BLEND_RATIO = 0.40`. Tags fordlat2pnw.

- **F175 Driver monitoring: own times in a file, and the command dm** (ported, both cars, Driver monitoring)  
  The file dm.json sets the times for the Highway and Relaxed settings, from 10 s to 4 hours. The command "dm" on the device shows and changes them. Without the file, or with a bad value, the strict times of the source are used. The file is read when the device starts.  
  Last change 2026-07-12. Commits edd4dbe5 5afd380a 739330e4 e396b8bf e14f36a1. Code `dm_config.py`, `dm:dm_config`. Tags dm-variable.

- **F260 Truck cluster: blue BlueCruise display** (ported, Lightning, Ford F-150 Lightning)  
  When openpilot steers, the cluster shows the blue hands-free display of BlueCruise.  
  Commits ccbce016 07c60d09. Code `fordcan_pnw.py:status = 7`. Tags bluecruise2pnw.

- **F262 Truck cluster: messages such as Resume Control and hands on wheel** (ported, Lightning, Ford F-150 Lightning)  
  openpilot's alerts also show in the cluster: "Cancelled", "Resume Control", hands-on requests and lane departure. It is display only.  
  Commits 38979a5d b4783d19. Code `fordcan_pnw.py:compute_dm_msg_values`. Tags fordlat2pnw.

- **F280 Car detection: a damaged memory is repaired** (ported, both cars, Car detection and panda safety)  
  When the saved firmware data matches no car, openpilot asks the car again. Before, the truck stayed a dashcam until the memory was cleared, for example after a change of the speed control switch.  
  Commits a0781fac acbe87fa 1bcdfb27. Code `car_helpers.py:fingerprint`. Tags fpcache2pnw.

- **F305 PnwVehicle: one place for what each car can do** (ported, both cars, Car detection and panda safety)  
  Features ask one table what the car can do (button presses for stock cruise, steering-only mode, angle steering, Pro Power, gap setting and so on) and never ask for the car name. There is one half in openpilot and one in the car code. The openpilot half also reads curve.json and rain.json, checks the values, and logs a broken file. *Note:* In the port it also holds the speed loop values and one log helper for failures (note_fail).  
  Last change 2026-09-24. Commits 4a059e50 d6ba8f10 1976f560 2f28b2b2 329901e5 2baaeec0. Code `lib/pnw_vehicle.py:PnwVehicle`, `car/pnw_vehicle.py:PnwVehicle`. Tags pnw_vehicle rule2fixes2pnw fordlat2pnw.

- **F312 Confidence ball at the right edge** (ported, both cars, Screen and alerts)  
  A ball shows how sure the driving model is: high and green is sure, amber is less sure, low and red means that you may have to take over soon. While the Jetlink big model drives, the ball is bigger and shows the confidence of that model. *Note:* Idea from the comma 4 and sunnypilot.  
  Last change 2026-12-26. Commits cc0c33d7 78c1f7dc c5322ddc e4ac94d9 c9f85ff2. Code `ui/onroad/confidence_ball.py:ConfidenceBallRenderer`. Tags ball2pnw jlball2pnw.

- **F314 Developer page: openpilot speed control with safe switching** (ported, both cars, Screen and alerts)  
  The row "openpilot Longitudinal Control (Alpha)" shows the truth for each car: always on and grey on the Tesla, a real choice on the Lightning. It switches only at a stop and with openpilot not engaged. The choice stays after a restart or when the device was in the other car. *Row:* "openpilot Longitudinal Control (Alpha)" (`AlphaLongitudinalEnabled`, default off).  
  Last change 2026-12-27. Commits acbe87fa d6f78464 c13e342b 1976f560 281f6584 672503d5 924546d5 e737c120 91a1f01e f662d299. Code `ui/layouts/settings/developer.py:compute_alpha_long_toggle_state`. Tags oplongui2pnw oplongpersist2pnw oplongfix2pnw.

- **F405 Important programs start again after a crash** (ported, both cars, Updates, start and system)  
  The screen, the car program, the network choice, the map bridge, Tailscale, Jetlink and the curve table updater start again when they crash. comma removed this from 0.11.3, we brought it back. *Note:* Before the port the stock manager had this function.  
  Last change 2026-12-17. Commits 47be4783 23f0f47d 4ad611ee. Code `process.py:restart_if_crash`. Tags manager.

- **F427 Update rows of the settings page** (ported, both cars, Updates, start and system)  
  The software page shows the version, looks for updates, installs them, chooses the branch and removes openpilot. The text says that updates load in the background and are installed at the next restart of the car. *Note:* The rows are from the stock software. The text about the download is ours. *Rows:* "Current Version" (display only), "Download" (button), "Install Update" (button), "Target Branch" (`UpdaterTargetBranch`, default present branch), "Uninstall" (button).  
  Commits ccec4259. Code `ui/layouts/settings/software.py:_on_select_branch`. Tags update2pnw.

- **F438 Crash of the car program is written to the log** (ported, both cars, Logs and measurement)  
  When the program that talks to the car crashes, the full error goes to the log first.  
  Commits cc8d0c54. Code `card.py:card: fatal crash`.

- **F502 Washout list: curves where the truck ran wide or the driver had to help** (ported, Lightning, Tests and developer tools)  
  A tool searches the drive logs for places where the driver took the wheel at speed in a curve or the truck ran wide. The tests check that the curve code is slower at each of them.  
  Last change 2026-09-26. Commits 14da3d28 702487b1 ef558400 1c373748 6d309cad b72bed40 15ec45a7 6922e507 71ad3545 b73c510d. Code `washouts.py`, `washouts.py:_clusters(`, `washouts.py`. Tags descentcurve2pnw rule2fixes2pnw washouts.

#### 2026-07-12

- **F43 CES2: second decision core that only compares** (ported, both cars, Speed control, following and stopping)  
  A newer decision core with graded urgency for stops runs beside CES. It decides nothing while the toggle is off; the drive log only shows where it would differ. An extra rule can count a turn signal under 55 mph as a turn. *Rows:* "CES2 Decision Core (Shadow A/B)" (`Ces2Core`, default off), "CES2 Turn Signal Condition" (`CESTurns`, default off).  
  Commits 2e4bcec4 aa9e93e3. Code `ces2_core.py:Ces2Core`. Tags ces2core2pnw.

- **F54 Lead drives away: back to Chill to follow it** (ported, both cars, Speed control, following and stopping)  
  In town CES leaves Experimental when the lead really drives away: at least 1 m/s faster, 5 to 60 m ahead, and further away in 3 samples. It never fires under 2 m/s and not within 2 s after the model wanted to stop.  
  Commits d03ffd79. Code `ces_pnw.py:PullAwayTracker`. Tags pullaway2pnw.

- **F62 Red light: stop hold and standstill hold** (ported, both cars, Speed control, following and stopping)  
  Under 1.5 m/s CES stays in Experimental until the model has not asked for a stop for 2 s. A lead that is stopped keeps the mode too. At standstill (under 0.5 m/s) the mode is locked until about 11 mph, also when the lead drops out of view for a moment.  
  Last change 2026-07-13. Commits c579bb87 620fbb0a. Code `ces_pnw_constants.py:STANDSTILL_HOLD_V`. Tags standstill2pnw stophold2pnw.

- **F96 Curve slowdown: set speed follows the curve** (ported, Lightning, Curves)  
  The set speed walks down early and follows the shape of the curve, up to 350 m ahead. The wanted braking is 0.8 to 1.4 m/s2.  
  Commits 5a74a83f. Code `ces_pnw.py:icbm_track_window_m`. Tags icbmtrack2pnw.

- **F99 Curve slowdown: the map comes first** (ported, Lightning, Curves)  
  Where the map covers the road, the map starts a slowdown. The camera may start one only when the curve is at least 2.75 s away and the map has none. No new slowdown starts inside a curve.  
  Commits 42eb15ad. Code `ces_pnw.py:icbm_vision_may_start`. Tags icbmmapfirst2pnw.

- **F114 ICBM: the driver's set speed comes back after the curve** (ported, Lightning, Curves)  
  After the curve the set speed goes back up, but only when the truck itself lowered it. It waits 3 s after the curve (1 s when the way is clear), and 1 s after the last lowering press. It stops when the driver changes the set speed. The try ends after 45 s. *Note:* Used with stock cruise. With Alpha Long the speed plan does the slowdown.  
  Commits fbc34dc5 abd9477a 808f5733. Code `ces_pnw.py:_restore_target`, `icbm_pnw.py:RestoreGuard`. Tags icbmrestore2pnw.

- **F119 Rain: slower in curves** (ported, both cars, Curves)  
  You tell the car that the road is wet. Light takes 3 mph off the curve speed and Heavy 5 mph. It changes curves only. *Note:* The values can be set in /data/pnw/rain.json. *Row:* "Rain slowdown" (`RainMode`, default None).  
  Last change 2026-09-24. Commits 0390f1ca 13518480 329901e5. Code `lib/pnw_vehicle.py:RainMode`. Tags rain2pnw.

- **F276 Calibration starts again when the comma moves to the other car** (changed, both cars, Car detection and panda safety)  
  The comma remembers for which car it is calibrated. In another car it deletes the camera calibration and the learned steering values and learns them again. *Note:* Changed in the port: four saved values are cleared, not five, because the new base no longer has the fifth one (LiveParameters). *Other settings:* `CalibrationCar`.  
  Last change 2026-12-27. Commits 83090418. Code `card.py:_maybe_reset_calibration_on_car_change`. Tags calswap2pnw.

- **F319 Green banner for start alerts** (ported, both cars, Screen and alerts)  
  The two alerts for a green light and a leaving car have a green background, so they do not look like a warning.  
  Last change 2026-07-13. Commits 94048354 f2bdd6df. Code `ui/onroad/alert_renderer.py:GREEN_LIGHT_COLOR`. Tags greenlight2pnw greenlead2pnw.

- **F320 Green light alert** (ported, both cars, Screen and alerts)  
  After at least 2 s at a stop without a car ahead, a green banner "Light is green" and a sound come for 3 s when the model's path opens: from under 15 m to over 30 m for 0.3 s. It works with CES off too and only informs. The driver starts the car, or auto start does it. *Note:* No toggle. It sees the open path, not the colour of the light.  
  Last change 2026-07-13. Commits 94048354 f2bdd6df. Code `green_light.py:GreenLightDetector`, `events.py:greenLight`. Tags greenlight2pnw greenlead2pnw.

- **F323 Lower right box: calibration, steering mode and rain** (ported, both cars, Screen and alerts)  
  Extra marks show that the device calibrates, that the angle steering of the truck really works or fails, and that a rain setting is on. *Other settings:* `FordLatStatus`.  
  Commits 720d5eb2. Code `ces_status.py:_STEERFAULT_TRIP`. Tags fordlatui2pnw.

- **F324 Lower right box: red warning when speed control and setting do not agree** (ported, Lightning, Screen and alerts)  
  "LONG MISMATCH - RESTART" comes when the setting says openpilot speed control, but this drive still runs with the cruise control of the truck.  
  Commits e694ca58. Code `ces_status.py:LONG MISMATCH - RESTART`. Tags oplongui2pnw.

- **F467 Which Ford steering method is live** (ported, Lightning, Logs and measurement)  
  The car code publishes which steering method runs now (angle, four signals or stock), the gap setting and the brake light state. The screen warns when it is not the one that was chosen. *Note:* Commit 720d5eb29f also added the calibration and rain marks on the screen (own entry). 4712fd774b is a build check fix that also registers the param. *Other settings:* `FordLatStatus`.  
  Last change 2026-07-20. Commits 402b8aa4 720d5eb2 4712fd77. Code `ford/carcontroller.py:FordLatStatus`. Tags fordlatui2pnw.

- **F486 Replay tool for the CES decisions** (ported, both cars, Tests and developer tools)  
  Plays old event logs through the two versions of the automatic mode choice (CES and CES2) and shows where they would differ.  
  Commits aa9e93e3. Code `ces2_replay.py`. Tags ces2core2pnw.

- **F506 Change logs for each day** (ported, both cars, Documentation)  
  28 pages tell what was changed, why, how it was reviewed and when it was installed, from July to October 2026.  
  Last change 2026-10-15. Commits b62b87aa 5fdbf832 a9ae01f7 f3ade079 3f1d4e23 8aaf1abd 7b3d92cf 21581b9c 6835ab11 8b75cd1b 3a361964 041a4213 a8a923d8 275b0aa5 ed02e0a2 71b0e916 8b08366e 1ba30254 d379b4a0 f1d2ca0d 26b89643 be4f1d87 b011fdb7 9516df57 cbb95a21 705c74b9 b04baa53 1538f95d a97bbbe5 ed66cc6e ec0dd378 85235a3e 6896f85b a733c374 1a42159c f4592c93 5fa1fd44 810f9fdb dff1e461 4fa6f7f7 18a023cf d46de581 a00d1777 903eb775 49b67973 6caf4f22 7c40d800 cfcbf1cf 3a6538e8 827ab691 c6348ad7 4658cb06 a1f22cb6 5075a280 6681b1e1 cad7d45b 7f4aa36a f4e4be91 69f0c526 614dfd50 bc5c2ba8 71f0cfca 3a96f0bf b79e928c c6bb0b2a 4594a94f 0ae2b37e de7345c3 4712c913 78f4482d 22d2a544 f0fcd785 3fa76e11 ea86c99f 0bda2336 788010a4 d4510acd 00b58cd8 4607e7af 66bb15bb 5b112af2 d979c621. Code `CHANGELOG-2026-09-13.md`. Tags docs.

#### 2026-07-13

- **F63 Regen braking: calmer speed control (part A)** (changed, Lightning, Speed control, following and stopping)  
  With openpilot's own speed control, the Lightning uses a proportional gain of 0.2 and an integral gain of 0.3. This stops the pumping between motor braking and gas. *Note:* Same values. The gain of 0.2 moved from the car port to openpilot, because comma removed that field from the car description.  
  Last change 2026-12-27. Commits 1ea6638d cdc46111. Code `lib/pnw_vehicle.py:LongTuning(kp=0.2`. Tags fordregen2pnw.

- **F64 Regen braking: the motor brakes less hard at small gas (part B)** (changed, Lightning, Speed control, following and stopping)  
  When the truck should only coast, the electric motor brakes too much. openpilot adds a small gas bias against it: 0.15, at most 0.4. The file /data/pnw/regen.json changes it, and it is read once per second. *Note:* Changed in the port: an invalid number in regen.json is refused and logged. Before, it could reach the gas command.  
  Last change 2026-12-27. Commits 3f6fd4b0 a4a0767f. Code `ford/carcontroller.py:_regen_gas_bias`. Tags fordregenb2pnw.

- **F69 Speed control loop: the tuned values of each car are kept** (changed, both cars, Speed control, following and stopping)  
  Upstream 0.11.3 removed the per-car values of the speed loop. The port keeps ours: the Lightning has a P part of 0.2 and ends a stop with a ramp of 0.8 m/s3, the Model S has no P part and a ramp of 0.3. A stop begins at a planned speed under 0.5 m/s (Lightning) or 0.1 m/s (Model S). *Note:* The values moved from the car port to pnw_vehicle.py. A test compares the result with the old fork.  
  Commits cdc46111 1ea6638d. Code `lib/pnw_vehicle.py:LONG_TUNING`. Tags fordregen2pnw port0113.

- **F224 Map program: own test build** (changed, both cars, Maps and location)  
  A flag file lets the owner keep a test build of the map program across restarts and updates. If the flag hides a newer pinned version, the log says so. *Note:* Changed: the flag file has a new name, so an old flag has no effect here.  
  Last change 2026-09-13. Commits 5046a0f1 0715e411 42ea1c38 6e6af00f. Code `mapd/installer.py:MAPD_OVERRIDE_FLAG`. Tags mapdpin2pnw mapdinstaller2pnw mapdlog2pnw mapdlogmgr2pnw.

- **F304 Park signal for background programs** (ported, both cars, Car detection and panda safety)  
  A small flag says that the car is in Park. Background programs use it, for example to stop recording. It needs valid gear data, also while the camera network of the truck sleeps. *Note:* The recording stop in Park is its own entry. *Other settings:* `GearPark`.  
  Last change 2026-09-14. Commits 081c256f e747976d f93e8763 8b75cd1b. Code `gear_park.py:GearParkWriter`. Tags uploadgate2pnw parknorec2pnw gearparkcan2pnw.

- **F310 Car ahead is leaving: alert at a stop** (ported, both cars, Screen and alerts)  
  When the car ahead drives off and you still stand, a green banner "Car ahead is leaving" and a sound come for 3 s, at most once in 20 s. It is held back when driver monitoring clearly sees that you look at the road. *Note:* Reads the new driver monitoring message of 0.11.3. The rule is the same.  
  Commits f2bdd6df ea26f995. Code `green_light.py:attentive_now`, `events.py:leadDeparting`. Tags dmgate2pnw greenlead2pnw.

- **F340 Connect pairing: code and texts for the chosen server** (ported, both cars, Wi-Fi, LTE and remote access)  
  The QR code and the texts for pairing show the address of the server that is selected under Connect Backend, by default our own.  
  Last change 2026-07-18. Commits 91bd6717 2b73cf0b. Code `connect_backend.py:pairing_host`, `pairing_dialog.py:_pairing_host`. Tags connect-url2pnw connectsel2pnw url2pnw.

- **F385 Uploads: errors on the screen** (ported, both cars, Uploads and recording)  
  The debug box shows UP ERR with the reason: not allowed (401), refused again and again (412) or a wrong clock. Lost connections are not shown. *Other settings:* `LastUploadError`.  
  Last change 2026-10-15. Commits 9063aae0 06e50c9e d3f03a0b 85cbd7e5 9b366858 6f432e2a 85d8b812. Code `uploader.py:_record_upload_error`. Tags uploadretry2pnw upload412ui2pnw uploadauth2pnw.

- **F387 Uploads: no file is lost without a word** (ported, both cars, Uploads and recording)  
  Only the answer 200 or 201 counts as sent. A failed file is tried again after 15 minutes and is never marked as sent. *Note:* The stock software counts the answers 401, 403 and 412 as sent.  
  Last change 2026-10-15. Commits 9063aae0 06e50c9e 6f432e2a 85d8b812. Code `uploader.py:RETRY_COOLDOWN_S`. Tags uploadretry2pnw uploadauth2pnw.

- **F420 Screen: settings are read twice a second** (ported, device, Updates, start and system)  
  The mode button and the screen state read their settings 2 to 5 times a second and not at each picture. This saves processor time while driving.  
  Commits b95a9e79. Code `exp_button.py:_PARAM_POLL_S`. Tags uicpu2pnw.

#### 2026-07-14

- **F68 Soft launch: no lurch when the car ahead starts** (ported, Lightning, Speed control, following and stopping)  
  From standstill the Lightning may accelerate with 0.6 m/s2 at most. The limit rises and is gone at 9 mph. It can only make the start softer, never stronger. *Note:* curve.json: launch_accel, launch_v_mph.  
  Commits 48ec82f8 8c837d60. Code `lib/pnw_vehicle.py:gentle_launch_accel`. Tags standstillsoft2pnw.

- **F122 Auto speed reduce: slow down for lower speed limits** (ported, both cars, Speed limits)  
  With Police+Limits the car slows down when the posted limit drops. It uses the same percent over the limit that you had before. It can only lower the speed, never below 10 mph, and changes by 1.0 m/s2 at most. It keeps the last limit for 5 s when the map has a gap. *Row:* "Auto speed reduce" (`AutoSpeedReduce`, default Off). *Other settings:* `SpeedAdjustStatus`.  
  Last change 2026-08-11. Commits a05ba638 6dd87445 3968f6fe a88f8696 3f8df8df 0d8e3c10 5ba5e080. Code `speedadjust_controller.py:_limit_drop_cap`. Tags speedadjust2pnw speedanchor2pnw.

- **F180 Police ahead: ease to the limit + 5 mph** (ported, both cars, Police alerts)  
  About 30 s before a police report the car slows to the posted limit + 5 mph. Without a known limit it does not slow down. The slowdown stays until the report is passed. *Note:* The slowdown is off by default; the row must be at Police or Police+Limits. *Row:* "Auto speed reduce" (`AutoSpeedReduce`, default Off).  
  Last change 2026-09-29. Commits a05ba638 1ca141e8 cc036ae2 f0fcd785 b57f7ed8. Code `speedadjust_controller.py:_police_cap`. Tags speedadjust2pnw policecap2pnw policelatch2pnw policedist2pnw.

- **F223 Map program restarts when it is silent** (ported, both cars, Maps and location)  
  If the map program sends nothing for about 45 s, it is started again.  
  Commits 47a99c9e. Code `mapd_configd.py:MAPD_WATCHDOG_LOOPS`. Tags mapdheal2pnw.

- **F309 CAN bus alert with a clear text** (ported, both cars, Screen and alerts)  
  The alert "Likely Faulty Cable" was wrong when the car was only switched off. It now says "CAN Bus Disconnected" with "Vehicle Off or Wiring".  
  Last change 2026-09-19. Commits 28e0800f baa24829. Code `events.py:canBusMissing`. Tags canoff2pnw.

- **F453 Lead lost for a moment: detector that only logs** (ported, both cars, Logs and measurement)  
  It logs when a close lead disappears while the car closes in on it: 50 m or nearer, more than 2 m/s faster, over 5 m/s, and less than 8 s to contact. It changes nothing in how the car drives.  
  Last change 2026-09-14. Commits 47a99c9e e21b51ec 83ac3eb1 7b3d92cf 21581b9c df5733e6 3a361964 041a4213. Code `leadloss_pnw.py:LeadLossHoldShadow`. Tags leadloss2pnw leadlossr2pnw leadlossgate2pnw.

#### 2026-07-16

- **F46 Closer following, first version with a flat 1.0 s** (retired, Lightning, Speed control, following and stopping)  
  The first version set a flat following time of 1.0 s. It made the gap swing, and it was switched off the same day. *Note:* Replaced by the version of 2026-08-31 with 1.15 s behind a calm lead.  
  Commits c425a7c0 ac17e83b 8fff658a. Tags tightfollow2pnw.

- **F311 CES box: a changed speed limit flashes** (ported, both cars, Screen and alerts)  
  A new map speed limit is shown in the CES box at the lower right for 6 s, also when the limit sign is off. *Row:* "Hide CES Debug Information" (`HideCESDebug`, default off).  
  Commits 31705f50. Code `ces_status.py:_SPDLIM_FLASH_S`, `ces_status.py:spdLim`. Tags speedlimitdebug2pnw.

#### 2026-07-18

- **F41 Camera lead: smooth speed for cars without radar** (ported, Lightning, Speed control, following and stopping)  
  openpilot gets no radar data on the Lightning. A filter smooths the speed and acceleration of the lead that the camera sees, so the gap does not swing. The distance stays unfiltered, so braking is not late.  
  Commits a46d8749. Code `radard.py:VisionLeadFilter`. Tags radarless2pnw.

- **F142 Ford angle steering (BluePilot 7.0 method) and the toggle No Ford Angle Steering** (ported, Lightning, Steering and lane changes)  
  openpilot steers the Lightning with the path angle signal: angle = curvature x speed x a factor. Curvature and its rate stay at 0. It holds curves better than the stock curvature mode, and it runs by default. The toggle goes back to the older curvature steering. The change is used from the next start of the car, and the row is grey on the Tesla. *Note:* The method comes from BluePilot. FordAngleLateral is only a mirror of the toggle. The curvature mode has no recorded drive on the new version: make a short test drive before use. *Row:* "No Ford Angle Steering" (`NoFordAngleSteering`, default off). *Other settings:* `FordAngleLateral`.  
  Last change 2026-09-05. Commits 05938869 5eea429f 95b0892b eaf6f910 ef765165 a7d47adb 1e3a7b00 8720c7a9 113347c6 e9a405e6 efbc6555. Code `lateral_angle_pnw.py:LateralAngleExt`, `toggles.py:NoFordAngleSteering`. Tags angle2pnw angleenable angleship.

- **F289 openpilot Longitudinal Control stays on until the comma moves to another car** (ported, both cars, Car detection and panda safety)  
  The choice "openpilot Longitudinal Control (Alpha)" stays after a restart in the same car. In another car it is switched off for safety. *Row:* "openpilot Longitudinal Control (Alpha)" (`AlphaLongitudinalEnabled`, default off). *Other settings:* `AlphaLongitudinalEnabled`.  
  Last change 2026-08-17. Commits 1976f560 281f6584 672503d5 924546d5 e737c120. Code `manager.py:oplongpersist2pnw`, `card.py:car_swapped_for_oplong`. Tags oplongfix2pnw oplongpersist2pnw.

- **F328 Mode button: switch openpilot speed control on or off on the truck** (ported, Lightning, Screen and alerts)  
  On the Lightning the button can switch the openpilot speed control on with two taps within 3 s, and off with one. It works only at a stop, with openpilot not engaged and with live data from the car. A short text says why it does not work now. *Other settings:* `AlphaLongitudinalEnabled`.  
  Last change 2026-08-31. Commits 2b0d7370 0a7e615a 3ce88b29 e282a2f2 91a1f01e. Code `exp_button.py:decide_confirm_outcome`. Tags oplongexp2pnw oplongdisable expbtnguard2pnw.

- **F335 Sidebar: name of the car** (ported, both cars, Screen and alerts)  
  While parked, the sidebar shows the last known car (Tesla or Lightning) in place of "ONLINE".  
  Commits b849579d 10e56d6a. Code `sidebar.py:display_name`. Tags fpsidebar2pnw.

- **F339 Connect Backend: choose the server for routes and pairing** (ported, both cars, Wi-Fi, LTE and remote access)  
  Four choices on the Network page: PNW (our own server, default), Konik, Custom with an own address that starts with https, and Offline, where nothing leaves the device. The comma keeps one device identity for each server, so you can go back without a new pairing. A change works after a restart. *Note:* Idea from BluePilot. *Rows:* "Connect Backend" (`ConnectBackend`, default PNW), "Custom URL" (`ConnectCustomUrl`, default empty). *Other settings:* `ConnectActiveBackend` `DongleIdCachePnw` `DongleIdCacheKonik` `DongleIdCacheCustom`.  
  Commits 4f9ac8a2 2b73cf0b 27701c0e. Code `connect_backend.py:reconcile_backend`. Tags connectsel2pnw.

- **F356 Registration waits for the modem number** (ported, both cars, Wi-Fi, LTE and remote access)  
  The comma registers only when the modem number (IMEI) can be read. In offline mode it goes on without a registration and does not wait for ever. A missing registration is shown in the log.  
  Last change 2026-12-20. Commits 4f9ac8a2 dbc26c1e d200a345 c81df60f 8f594334. Code `comma/hardware.py:get_imei`. Tags agnos20pnw connectsel2pnw.

#### 2026-07-19

- **F136 Angle steering: short release when the steering motor is stuck** (ported, Lightning, Steering and lane changes)  
  The Ford steering computer can stay stuck at its limit. After 0.5 s openpilot lets go for 300 ms, at most 3 times, with 2 s between them. It does not do this in a curve (path angle above 0.10 rad).  
  Last change 2026-09-05. Commits 05938869 534d4486 e8a361e7. Code `lateral_angle_pnw.py:_STALL_BLIP_FRAMES`. Tags blipguard2pnw.

- **F138 Angle steering: tuning file on the device** (ported, Lightning, Steering and lane changes)  
  The file /data/pnw/angle_tuning.json changes the gains without new software. A value outside its limits is replaced by the default and logged. The default gains are 0.95 and 0.95, with anchors at 15 and 70 mph.  
  Commits 95b0892b e9a405e6. Code `angle_tuning_pnw.py:load_angle_tuning`. Tags angle2pnw.

- **F477 Curve recorder for the tuning of the angle steering** (ported, Lightning, Tests and developer tools)  
  A small script waits for a real curve and then writes the wanted and the reached steering angle, the frames on the wire and the place in the lane. Straight driving is not saved, which cuts the data by about 65 %.  
  Last change 2026-08-15. Commits 6922e507 71ad3545 b73c510d 7124b705. Code `angle_curve_logger.py`. Tags angle2pnw angle_curve_logger.

- **F504 Angle steering papers** (ported, Lightning, Documentation)  
  A folder with the design of the Ford angle steering, the tuning rules, three drive reports, two reviews and saved articles of its inventor.  
  Last change 2026-09-23. Commits 6922e507 975cf193 9aefef90 d29df4cd 71f0cfca. Code `angle-steering/README.md`. Tags angle2pnw.

#### 2026-07-20

- **F413 Release: the unused large model is left out** (ported, device, Updates, start and system)  
  The release branch does not hold model files that this device does not use.  
  Commits f0e467da. Code `build_stripped.sh`. Tags release.

- **F484 Release build script does not stop without a message** (upstream, device, Tests and developer tools)  
  The script that makes the release tree failed without a message when the list of files was too long. *Note:* 0.11.3 copies the files in the same safe way.  
  Commits 483c011a. Code `build_stripped.sh:xargs`. Tags release.

- **F485 Release check for the friends and release branches** (ported, both cars, Tests and developer tools)  
  Before a release a GitHub job checks four things: the car list is current, the software builds, all pinned parts are really published, and all settings of the screen are registered.  
  Commits c4ca4926 4712fd77 42f1677e 4638b97d. Code `pnw-release-prep.yaml:release_ready`, `pnw-release-prep.yaml`. Tags release-prep ci.

- **F505 Car list CARS.md with our two cars** (ported, both cars, Documentation)  
  CARS.md is made from our car list and shows the F-150 Lightning and the Tesla Model S. The car definition says that the truck needs the BluePilot Lightning Coupler in addition to the Ford Q4 harness.  
  Commits 27ca72d8 5b7bb7d6 17fe96b2 d6f8024c. Code `docs/CARS.md:Lightning`, `ford/values.py:REQUIRES the BluePilot Lightning Coupler`. Tags docs.

### August 2026

#### 2026-08-10

- **F134 Angle steering: correct curvature report while the driver steers** (ported, Lightning, Steering and lane changes)  
  Angle mode sends a hidden "shadow" curvature that the panda checks. While the driver steers, this value now comes from the measured curvature, so steering comes back without a blocked message.  
  Commits 4d98ae7b 883ad608 2f594c62. Code `fordcan_pnw.py:shadow_curvature`.

- **F147 Lane centering: small correction to the middle of the lane** (ported, both cars, Steering and lane changes)  
  Adds a small steering correction when the car is more than 0.08 m from the middle of the lane. It works only when the model sees both lines well (probability 0.6 or more, lane width 2.6 to 4.8 m). The correction is limited to 0.004 1/m, comes in slowly between 9 and 15 m/s, and lets go in 0.2 s when the blinker is on. It is on by default. *Note:* Idea and base code from StarPilot. The values can be changed in lanecenter_tuning.json on the device; the change is read within 1 s. *Row:* "Disable Lane Centering" (`DisableLaneCentering`, default off). *Other settings:* `LaneCenterStatus`.  
  Last change 2026-09-05. Commits fcbb462e e0eb23cb ea552fb9 c52aa003 9a6def19. Code `lane_centering.py:LaneCenteringController`. Tags lanecenter2pnw lcroc2pnw lcramp2pnw.

- **F278 Car detection from the vehicle number** (ported, Lightning, Car detection and panda safety)  
  When the firmware matches no car, openpilot reads maker, model series and year from the vehicle number. Now it knows the F-150 Lightning, and it does not mix it up with the E-Transit.  
  Commits 965fb3f0 4e4f44ea 2d040baa 2f594c62. Code `vin_fallbacks.py:decode_vin_platform`. Tags vinfp2pnw.

- **F463 Steering record: limits, errors and curvature 5 times a second** (changed, both cars, Logs and measurement)  
  The drive log holds the steering state 5 times a second: limit reached or not, angle error, asked and reached curvature, side acceleration, the Take Control alert and the lane centering state. It is also written when CES is off. *Note:* New on 0.11.3: the first failure of each of these records is written to the log (function _telemetry_failed); before it was silent. *Other settings:* `SteerLimitStatus` `SteerEvent`.  
  Last change 2026-08-21. Commits 119c5289 c18e73d7 277a48a3 31d49e42 ea552fb9 4f3f9687 de4a61f5 901f2995 999cdf5a 1091b16a 70c80dd0 3928a734 4a4d8faa. Code `controlsd.py:SteerLimitStatus`, `ces_pnw.py:_steer_log_step`. Tags steerlimit-log2pnw steertele2pnw fordkappalog2pnw cessteerlog2pnw steerevent2pnw takecontrol2pnw steerpower2pnw steertrig2pnw.

#### 2026-08-11

- **F92 Curve slowdown: one wild value does not lower the set speed** (ported, Lightning, Curves)  
  A sudden drop of more than 3 m/s must stay for 0.6 s before the truck follows it.  
  Last change 2026-09-05. Commits 334e44ce 5c33cd4f fe07c932. Code `ces_pnw.py:_ratchet_confirm`. Tags icbmratchet2pnw.

- **F124 ICBM: speed limits, police and curves share the set speed presses** (ported, Lightning, Speed limits)  
  With Ford's cruise control the limits of Auto speed reduce are reached by presses on the set speed too. Curves, speed limits and police can ask for a lower set speed at the same time: the lowest target wins, and only one piece of code presses the buttons. *Row:* "Auto speed reduce" (`AutoSpeedReduce`, default Off). *Other settings:* `SpeedAdjustTarget`.  
  Commits 074c65f4 54a4b001 5ba5e080 69b3753c 442d4212 5065c199 0d8e3c10. Code `speedadjust_controller.py:_publish_target`, `icbm_pnw.py:arbitrate`. Tags speedadjust-exec2pnw speedadjust-pilot2pnw.

- **F154 Side force limit: more steering in curves at lower speed** (ported, both cars, Steering and lane changes)  
  The base software limits the planned sideways acceleration to 3.0 m/s2 at all speeds. This feature allows 6.0 m/s2 up to 50 mph, 5.0 at 60 mph, 4.0 at 70 mph and 3.0 from 80 mph, when a valid limits file is on the device. Without the file, or with a bad file, the limit is the 3.0 of the base. The limit changes by at most 4.0 m/s2 in one second.  
  Last change 2026-08-12. Commits b7c868c6 050238e3 f919790b 32f697d5 a63fde26. Code `drive_helpers.py:lat_accel_limit`. Tags lataccel2pnw.

- **F205 Location Services toggle is opt-out** (ported, both cars, Chargers and rest areas)  
  Location services run by default. The toggle turns them off. *Note:* The old opt-in toggle LocationServicesEnabled is moved over once. *Row:* "Disable Location Services" (`DisableLocationServices`, default off).  
  Commits fe50f2a3. Code `location_servicesd.py:DisableLocationServices`. Tags toggles-invert2pnw.

- **F403 Ford angle steering choice survives a change of the car** (ported, Lightning, Updates, start and system)  
  At each start the comma sets the steering choice for the truck again from the toggle. A stay in the Tesla cannot switch it off any more. *Note:* The toggle itself is in the group Ford F-150 Lightning. *Other settings:* `FordAngleLateral`.  
  Commits efbc6555. Code `manager.py:NoFordAngleSteering`. Tags toggles-invert2pnw.

- **F408 Old toggle values are taken over** (ported, both cars, Updates, start and system)  
  Four toggles changed from "turn on" to "turn off". The old choice of the driver is carried over once. *Note:* Lane change without a push, Ford angle steering, location services and the speed limit display. *Other settings:* `TogglesInvertedMigrated` `NudgelessLaneChange` `LocationServicesEnabled` `ShowSpeedLimit`.  
  Commits fe50f2a3. Code `manager.py:TogglesInvertedMigrated`. Tags toggles-invert2pnw.

- **F445 Drive log: map way and curve source** (ported, both cars, Logs and measurement)  
  The log says which source set a curve speed, on which map way the car was, how old the GPS fix is, and the curvature from the map line and from the camera. It shows why a slowdown happened. *Note:* Logging only.  
  Last change 2026-09-19. Commits 4f191ee8 ae2db030 c8bfce5b b8a069a9 be6319a0 f89c273e c4aab71d 8899aeca efe8f87d 8678df74 275b0aa5 ed02e0a2 705c74b9 6dce8b11 beb4f54c 21f723d2 bc7ff5d9. Code `ces_pnw.py:waySel`. Tags waysel2pnw viskvis2pnw icbmcurv2pnw icbmconsist2pnw mapcurv2pnw vtscgpsage2pnw foldlog2pnw cargps2pnw.

- **F461 Steering event recorder: seconds before and after a steering limit** (ported, both cars, Logs and measurement)  
  When the steering error passes 8 degrees or the steering is at its limit, about 2.4 s before and 3 s after the event are saved. The record holds the reached side force, the heading, the lead car and the reason that started it. *Other settings:* `SteerEvent`.  
  Last change 2026-08-21. Commits de4a61f5 901f2995 999cdf5a 70c80dd0 3928a734 143c8494 853ca02d 4a4d8faa. Code `controlsd.py:SteerEvent`. Tags steerevent2pnw steerpower2pnw leadrate2pnw steertrig2pnw.

#### 2026-08-12

- **F443 Drive log: lead distance and closing speed** (ported, both cars, Logs and measurement)  
  The log has the distance, speed and closing rate of the lead and the peak steering rates.  
  Commits 143c8494 853ca02d. Code `ces_pnw.py:lead_metrics`. Tags leadrate2pnw.

- **F465 Take Control alerts are written to the event log** (ported, both cars, Logs and measurement)  
  Each "Take Control" alert because of a steering limit gets its own record with start and end, so it can be found after the drive.  
  Commits 1091b16a. Code `selfdrived.py:_log_take_control_edge`. Tags takecontrol2pnw.

#### 2026-08-13

- **F185 Police questions from 20 mph (test)** (retired, both cars, Police alerts)  
  For three days the questions started at 20 mph. *Note:* Set back to 45 mph on 2026-08-16.  
  Commits e0cd5da0. Tags waze-gate20-2pnw.

- **F186 Police questions only at highway speed** (ported, both cars, Police alerts)  
  The device asks for reports each 60 s and only at 45 mph or more. It stops below 43 mph and looks at the speed again each 5 s. This keeps the cost of the paid source low.  
  Last change 2026-08-17. Commits a5fc7ad9 db199ab8 2de55549 ca9a8e83. Code `location_servicesd.py:POLICE_GATE_MPH`. Tags wazespeedgate2pnw policefix2pnw.

- **F190 Police source: daily limit and new provider** (ported, both cars, Police alerts)  
  Each device sends a short id to the server, so the server can stop a device that asks too often. The direct way uses the newer provider. After a "limit reached" answer the device does not go around the server.  
  Commits 24914351 db199ab8 e2c627b3. Code `location_servicesd.py:_parse_proxy_body`. Tags wazespeedgate2pnw.

#### 2026-08-15

- **F59 Red light: never Chill under 1 m/s** (ported, both cars, Speed control, following and stopping)  
  A last guard on the speed alone: under 1.0 m/s the car is always in Experimental, and it is released above 1.3 m/s. This fixed a jolt at red lights.  
  Commits 561699ca. Code `ces_pnw.py:_apply_nochill_latch`. Tags cesnochill2pnw.

- **F230 Maps download by themselves for the state you are in** (ported, both cars, Maps and location)  
  When there is no map for the present place, the whole state is downloaded, over any connection. Outside the US the whole country is downloaded. A failed download is tried again after 60 s, then with longer breaks up to 30 minutes. *Other settings:* `MapForLocationCovered`.  
  Last change 2026-09-03. Commits d10e5a1a 6ffaec08 0a4e27e4 3620d573 e156586c. Code `mapd_configd.py:RegionRetry`. Tags mapdstate2pnw mapdgate2pnw.

- **F234 Refresh this location map** (ported, both cars, Maps and location)  
  This toggle deletes the map of the present state and loads it new. It switches itself off after that. *Row:* "Refresh this location map" (`RefreshLocationMap`, default off).  
  Commits d10e5a1a 6ffaec08. Code `mapd_configd.py:_delete_region_tiles`. Tags mapdstate2pnw.

- **F394 AGNOS 19.6 and 19.7 (older system versions)** (retired, both cars, Updates, start and system)  
  From August to December 2026 our 0.11.1 version ran on AGNOS 19.6 and then 19.7. *Note:* Replaced by AGNOS 20.8.  
  Last change 2026-09-05. Commits 20944530 c96e18f9 b96c62f0. Tags agnos.

- **F396 AGNOS package overlay for openpilot 0.11.1** (dropped, device, Updates, start and system)  
  A folder with extra Python packages let openpilot 0.11.1 start on AGNOS 19.6 and later. It installed itself and said loudly when it was missing. *Note:* Not needed: 0.11.3 is made for the packages of its own AGNOS version. The page AGNOS19-COMPAT.md stays for the old version, the script is gone. The folder stays on the device for the way back.  
  Last change 2026-12-19. Commits 8c59e3e5 b9732b23 5846570b f25d041d 17928722 b96c62f0 d5ccb023 6a97849d 64c538b5 d200a345. Tags agnos19-compat overlayassert2pnw agnos20-audit.

- **F456 Own logs have one folder, /data/pnw** (ported, device, Logs and measurement)  
  All own logs and files of the device are in one folder for the project, /data/pnw, and not in a folder with a person's name.  
  Commits 7124b705. Code `ces_pnw.py:/data/pnw/ces_events.jsonl`, `location_servicesd.py:NET_EVENT_LOG`. Tags pnw.

#### 2026-08-16

- **F133 Speed slowdown: your own button press wins** (ported, both cars, Speed limits)  
  When you change the set speed yourself during a slowdown, the slowdown ends and does not come back for the same limit or police report. With the truck's own cruise only a press against the direction of the slowdown counts.  
  Commits 7a22129f 7c0c9272. Code `speedadjust_controller.py:_is_own_actuation`. Tags setnudgeoverride2pnw.

- **F150 Lane change: automatic only on highways** (ported, both cars, Steering and lane changes)  
  The automatic lane change works only on a freeway or trunk road of the map. When the map has no answer it needs 45 mph, and it switches off again below 42 mph. The map answer is used for at most 5 s. On other roads you must push the wheel. *Other settings:* `MapHighwayClass`.  
  Commits 80d80c33 a0b5ea08 fa4ad586. Code `desire_helper.py:HIGHWAY_MIN_SPEED`. Tags nudgelesshighway2pnw.

#### 2026-08-17

- **F117 Map curves always count** (ported, both cars, Curves)  
  The factor that raises map speeds can no longer hide a curve that the map marks. Such a curve gets a slowdown of about 10 mph, with a limit on how deep it goes. *Note:* On the Model S the curve database now decides first (own entry).  
  Commits 62a51a47 2940e032. Code `vtsc_constants.py:MAP_MIN_SLOWDOWN`. Tags curvefloor2pnw.

- **F127 Speed limit drop: a wrong map value must stay 2 s** (ported, both cars, Speed limits)  
  A lower limit counts after 2 s and a higher one after 3 s. A short jump in the map does not brake the car.  
  Commits ca9a8e83. Code `speedadjust_controller.py:_read_speed_limit`. Tags freshness2pnw.

- **F181 Police ahead: how sure is the report** (ported, both cars, Police alerts)  
  Reports have a level of trust. Less sure reports are still shown, but only good ones slow the car. A failed read of the police data is logged.  
  Last change 2026-09-14. Commits 7ce7de10 da0741eb a8a923d8 e70f5275. Code `speedadjust_controller.py:_read_police`, `location_servicesd.py:_say_once`. Tags policetier2pnw policer2pnw.

- **F193 Police: colour shows how sure a report is** (ported, both cars, Police alerts)  
  A report is confirmed when it is younger than 10 minutes plus 10 minutes for each thumbs up. Confirmed is orange, unconfirmed is amber (lighter and more yellow), no police is green. Only confirmed reports flash the banner and can slow the car.  
  Commits 7ce7de10. Code `location_servicesd.py:_police_tier`. Tags policetier2pnw.

#### 2026-08-20

- **F233 Position filter: one bad message gives no alert** (ported, both cars, Maps and location)  
  The alert for a temporary position error needs 3 bad messages in a row (150 ms).  
  Commits 41a60a16. Code `selfdrived.py:LOCATIOND_INVALID_FRAMES`. Tags locdebounce2pnw.

- **F371 Firehose page: the real upload state** (ported, both cars, Uploads and recording)  
  The page says ACTIVE only when files can really upload now, else that it waits for a preferred Wi-Fi. An error is shown as UNKNOWN and not as active. *Note:* The upload rules themselves are in the upload entries.  
  Last change 2026-12-26. Commits d8282512 a27bc7d3. Code `mici/layouts/settings/firehose.py:upload_pause_reason`. Tags uploadgate2pnw2 uploadpref2pnw.

#### 2026-08-21

- **F80 Curve slowdown vetoed by the map line** (retired, both cars, Curves)  
  A first rule dropped a map curve when the shape of the map line did not agree. It was reverted on the same day. *Note:* Replaced later by the check against the measured curve (icbmfalsify2pnw).  
  Commits b98a0402 b9968e7f. Tags mapveto2pnw.

- **F376 No video while in Park (optional)** (ported, both cars, Uploads and recording)  
  With this setting the logs go on in Park, but no camera file is written. *Note:* No row in the menu. Has an effect only when recording in Park is on or in the first 30 s. *Other settings:* `SkipVideoWhenParked`.  
  Last change 2026-08-22. Commits da614e29 5ff1f8c5 29005da6. Code `loggerd.cc:SkipVideoWhenParked`. Tags parkedvideo2pnw.

#### 2026-08-22

- **F361 Wi-Fi connects by itself again after the hotspot** (ported, both cars, Wi-Fi, LTE and remote access)  
  The hotspot switches automatic connection off for the other networks. When the hotspot is off, the comma switches it on again, also after a crash.  
  Commits 6c92e476. Code `network_arbiterd.py:_wifi_autoconnect_repair`. Tags wifirepair2pnw.

#### 2026-08-27

- **F390 Uploads: skip the wide camera** (ported, both cars, Uploads and recording)  
  A setting without a row in the menu leaves the wide camera video on the device. It is not marked as sent, so it can go later. *Other settings:* `SkipWideCameraUpload`.  
  Last change 2026-09-24. Commits 702487b1 572e3424 1b6b9556. Code `uploader.py:SKIP_WIDE_PARAM`. Tags uploadprio2pnw rule2fixes2pnw.

- **F495 Tests for speed and curves run in the channel check** (ported, both cars, Tests and developer tools)  
  Tests that were left out or had fixed dates now run again, for example the test of the following distance.  
  Last change 2026-09-19. Commits 572e3424 586446b6. Code `test_following_distance.py:TestFollowingDistance`. Tags testbaseline2pnw.

- **F501 Uploader tests work again** (ported, device, Tests and developer tools)  
  The tests of the uploader were red for two weeks. They work again and were shown to find real faults.  
  Last change 2026-09-30. Commits 572e3424 1f9a3525 c6348ad7 4a70c83d. Code `test_uploader.py`. Tags uploadtest2pnw testbaseline2pnw.

#### 2026-08-31

- **F45 Closer following in Aggressive when the lead is calm** (ported, Lightning, Speed control, following and stopping)  
  With the closest gap the truck goes from 1.25 s to 1.15 s after 5 s behind a calm lead. It changes by 0.05 s per second and goes back at once when the lead is not calm.  
  Commits d6c1064e. Code `lib/pnw_vehicle.py:aggressive_t_follow`. Tags tightfollow2pnw.

- **F184 Police poll slows down only after repeated errors** (ported, both cars, Police alerts)  
  The device waits longer only after 3 failed questions in a row, and at most 15 minutes. A paid limit answer (402 or 429) makes it wait at once. A lost connection of our own does not count.  
  Last change 2026-09-14. Commits 7ffe8593 20a98e2f. Code `location_servicesd.py:next_police_backoff`. Tags policebackoff2pnw policemiss2pnw.

### September 2026

#### 2026-09-03

- **F228 Map: which road the map program chose** (ported, both cars, Maps and location)  
  The number of the chosen road and how sure the map program is go to the log. So it can be seen if a curve speed belongs to our own road. *Other settings:* `MapWaySel` `MapWayId`.  
  Commits c8bfce5b b8a069a9 be6319a0. Code `mapd_configd.py:MapWaySel`. Tags waysel2pnw.

- **F271 Raven: no steering alert at each start** (ported, Raven, Tesla Model S (Raven))  
  At the start of steering the car reports "not ready" for about 40 ms. openpilot now waits about 100 ms before it shows an alert, but only for a report without an error code. Real faults show at once.  
  Commits bc46d96f 97ffdc07 9cba7fb9 2570f158 9e70377f. Code `tesla/carstate.py:next_steer_fault_temporary`. Tags steerdebounce2pnw.

#### 2026-09-04

- **F187 Police reports are kept after they leave the feed** (ported, both cars, Police alerts)  
  A report that disappears from the source stays for 45 minutes as "unconfirmed". Reports also stay on the screen while the questions are paused or fail, and the box says why they are not new.  
  Last change 2026-09-24. Commits cc478036 03de92ca 9997c8e6 20a98e2f 47be7e21 968e078a. Code `location_servicesd.py:merge_retained_police`. Tags policeretain2pnw policemiss2pnw policeship2pnw.

#### 2026-09-05

- **F91 Curve slowdown: not far under a low speed limit** (ported, Lightning, Curves)  
  On roads with a limit of 30 mph or less the curve target stays near the limit. A lower limit counts at once, a higher one after 3 s. On faster roads this floor is off, so that sharp curves still get a full slowdown.  
  Commits e1164f30 69c38a8b d54a88e4. Code `ces_pnw.py:icbm_floor_limit`. Tags curvefloor2pnw.

- **F159 Steering only: loud alarm when the panda takes the steering away** (ported, both cars, Steering-only mode (MADS))  
  When openpilot thinks that it steers but the panda no longer permits it for 2 s, the driver gets "TAKE CONTROL IMMEDIATELY" with the loudest sound. A panda with other firmware or a short answer does not cause a false alarm.  
  Last change 2026-09-07. Commits 928a314a 6f6a8667 fc659904 1a63ff09. Code `events.py:madsControlsMismatchLateral`. Tags madsheartbeat2pnw.

- **F162 Steering only: the driver camera still watches** (ported, both cars, Steering-only mode (MADS))  
  Driver monitoring counts steering only as "openpilot is on", so alerts for looking away and for sleep come as in full control.  
  Last change 2026-12-20. Commits 926c20e6 17df05f0. Code `dmonitoringd.py:madsState`. Tags madsop2pnw.

- **F166 Steering-only mode: a second watchdog in the panda** (changed, both cars, Steering-only mode (MADS))  
  openpilot sends the panda a separate sign of life for steering. Without it the panda ends steering after 3 checks of one second. openpilot also sees when the panda has ended steering. *Note:* Changed in the port: a paused steering state and the late brake window need the sign of life too.  
  Last change 2026-12-27. Commits 8365cc32 b03d71d0 c5e431e1 928a314a 6f6a8667 fc659904 1a63ff09. Code `mads.h:mads_heartbeat_check`. Tags madsheartbeat2pnw.

- **F170 Steering-only mode: the brake stops the speed control, steering goes on** (changed, both cars, Steering-only mode (MADS))  
  Press the brake and only the speed control stops; openpilot keeps steering. The screen says "Steering only" and the border is grey. It works on the Lightning and the Raven. With the toggle ON the brake stops both, as in the base software. The panda safety chip checks the steering on its own the whole time. *Note:* Changed in the port: a speed that does not agree between two messages, a bad checksum or a late message now also ends the steering. When messages from the car are invalid, the state says "late data" and no longer "driver". PandaMadsSafety is set by hand on the device. *Row:* "Disengage on brake" (`DisengageOnBrake`, default off). *Other settings:* `PandaMadsSafety`.  
  Last change 2026-12-27. Commits cd14489d 926c20e6 c6fe44ce 7b7c7367 599947ac aad54601 c53bae6e e18d40cf 86b868a5 c0d12514. Code `mads_pnw.py:MadsPnw`, `mads.h:mads_update_control_state`. Tags mads2pnw madsop2pnw teslamads2pnw onetoggle2pnw.

- **F235 Truck GPS: position source on the Lightning** (ported, Lightning, Maps and location)  
  openpilot reads position, speed and direction of the truck's own GPS from its network. This GPS gives the position while it is live, because it is about two times more exact. When the truck only estimates (HDOP 3.8 or worse for 10 s) and the car moves, the comma's GPS takes over. It goes back after 5 good seconds. *Note:* The toggle "Disable Ford GPS for Maps" does not change this choice, only what the map program gets (next entry). *Other settings:* `CarGps`.  
  Last change 2026-09-14. Commits 5f9bb8b3 0c0a1e54 62987f7e 1c5ea1d9 3871d127 cafe8628 6e096a61 951c7725 f75e560e ddb15254 f89c273e 3513ef2d. Code `mapd_configd.py:CarGpsSource`, `ford/carstate.py:_publish_car_gps`. Tags gpssel2pnw gpsdr2pnw gpsdrgate2pnw truckdecode2pnw cargps2pnw cargpsbus2pnw.

- **F308 Border is grey in steering only** (ported, both cars, Screen and alerts)  
  When only the steering is on, the border of the driving view is grey and not blue, because the car still steers itself.  
  Commits 926c20e6. Code `ui_state.py:mads.lateralOnly`. Tags madsop2pnw.

- **F379 Smaller log while in Park (optional)** (ported, both cars, Uploads and recording)  
  With this setting the full log keeps only few messages while the car is in Park. *Note:* No row in the menu. *Other settings:* `ThinRlogWhenParked`.  
  Commits 627a9c4b. Code `loggerd.cc:ThinRlogWhenParked`. Tags parkedlog2pnw.

- **F499 Tests: log fields that must reach the event log** (ported, both cars, Tests and developer tools)  
  Some values were calculated but never arrived in the event log. Tests now check the fields of each record.  
  Commits 86b868a5. Code `test_ces_record_fields.py`. Tags pnw.

#### 2026-09-06

- **F161 Steering only: old switch "No disengage on brake"** (retired, both cars, Steering-only mode (MADS))  
  The first version of this idea was a hidden switch that kept openpilot on during a brake press without a check in the panda. *Note:* Removed because it was a real hazard. "Disengage on brake" and the check in the panda replace it.  
  Commits da3e6046. Tags nobrakekey2pnw.

- **F165 Steering-only mode: a brake signal that arrives late does not stop the steering** (ported, both cars, Steering-only mode (MADS))  
  The cruise control can stop some milliseconds before the brake pedal signal arrives (measured on the truck: 321 and 361 ms). openpilot waits up to 450 ms for it, or 750 ms when the panda already confirmed the steering. The panda itself keeps the steering when the brake follows within 600 ms. So a normal brake press ends in steering only and not in a full stop of openpilot. *Note:* A fault inside this time stops the steering.  
  Last change 2026-09-24. Commits 5a993719 a1f745a7 3c7592b6 668607ca 4cada51f 9500e309 0dae2c85. Code `mads_pnw.py:panda_lateral_view`, `mads.h:MADS_BRAKE_RELATCH_US`. Tags madsbrakerace2pnw madsbrake2pnw.

- **F167 Steering-only mode: cruise comes back by itself after a brake (Resume press)** (ported, Lightning, Steering-only mode (MADS))  
  After you brake and let go, openpilot switches the cruise control on again with your old speed. It waits 0.5 s to 3.0 s after the brake, needs at least 5 m/s and enough space to the car in front (2 s and 20 m), and tries for at most 20 s. Two brake presses within 1 s cancel it. The car code then presses Resume once; it does not use an offer that is older than 0.5 s. *Row:* "Disengage on brake" (`DisengageOnBrake`, default off). *Other settings:* `MadsResumeTarget`.  
  Commits 7569781e 9c2c88f5 32049e5f 212c7e21. Code `madsresume_pnw.py:MadsResumeBrain`, `icbm_pnw.py:ResumePress`. Tags madsresume2pnw brakeretry2pnw.

- **F168 Steering-only mode: one button or stalk push switches everything off** (ported, both cars, Steering-only mode (MADS))  
  One press on the truck's cruise ON/OFF button, or one push of the Tesla cruise stalk, stops speed control and steering together. The screen says "Cruise off / openpilot off - press SET or RES to turn back on". A pull of the Tesla stalk starts cruise again. A stalk value that the car marks as invalid is ignored.  
  Last change 2026-09-29. Commits 68a3c002 cd03ba91 88bf5d8f fdaad201 df77bba0 bfce4ac9 7579a70a 66439dfd a071387d. Code `mads_pnw.py:off_request_latches`, `ford/carstate.py:ButtonType.mainCruise`, `tesla/carstate.py:stalk_button_code`. Tags onebutton2pnw teslastalk2pnw teslastalk2b.

- **F169 Steering-only mode: the accelerator sets the new speed (SET press)** (ported, Lightning, Steering-only mode (MADS))  
  After a brake, accelerate with the pedal and let go: openpilot presses SET and the cruise control starts at the speed you drive then. It waits 0.5 s when your foot was still on power and 1.0 s else, so a stop with the brake wins. Only the first press after a brake counts, and a press that stays below 5 m/s does not. The car code also reports the driver's own Resume and Set presses.  
  Last change 2026-09-15. Commits 7579a70a 88bf5d8f 271a4b7d 11388568 d46ba613 6cd0ce7c d5ca7811 03c9c30b 3b07240c d444e38b b92c798e b1288f50 63278b8f d7409df4 efaf4591 03948085 5f04847a db1bc5ed. Code `madsresume_pnw.py:MadsResumeBrain`, `ford/carcontroller.py:_resume_button`. Tags gasset2pnw engagegoal2pnw gassetwait2pnw gassettel2pnw units2pnw.

#### 2026-09-07

- **F140 Cooperative steering: the wheel gives way when you push** (ported, Raven, Steering and lane changes)  
  Push on the steering wheel and openpilot moves its line toward your push, in place of holding against your hands. It starts at 0.5 Nm and is full at 3.0 Nm. The yield is at most 12 degrees of steering wheel and 1.5 m/s2 of side force, fades away in some seconds if you keep pushing, and goes back when you let go. *Note:* Idea from Penduras. A push of more than about 3.1 Nm still switches the steering of the car off, as before. Only a log until 2026-09-27. *Row:* "Disable Cooperative Steering (Tesla)" (`DisableCoopSteer`, default off).  
  Last change 2026-09-28. Commits 4b706740 ec6dd71a 1fb29be8 841a4bd0. Code `coopsteer_pnw.py:COOP_FULL_NM`. Tags coopsteer2pnw coopsteer-shadow2pnw coopsteerfix2pnw.

- **F256 Pro Power Onboard turns itself on again** (ported, Lightning, Ford F-150 Lightning)  
  openpilot turns the truck's power outlets on again at any standstill. It presses for 0.5 s, waits 8 s and checks for 3 s, at most 3 times. It repeats this every 15 minutes. *Row:* "Disable Ford Convenience Features" (`DisableFordConvenience`, default off).  
  Last change 2026-09-09. Commits ab0fca0f 9ada10ec c139c91a 31b9252a 78477c72 536e3784 9039750d d5301daf c31acd45. Code `lightning_extra_pnw.py:ProPowerArmer`. Tags lightning-extra2pnw ppostandstill2pnw pporearm2pnw.

- **F297 Panda: Pro Power message only at standstill** (ported, Lightning, Car detection and panda safety)  
  The panda lets the Pro Power message through only when the truck stands and only with the one permitted content.  
  Last change 2026-09-09. Commits ab0fca0f c139c91a. Code `ford.h:ford_pro_power_check`. Tags lightning-extra2pnw.

- **F348 LTE modem port is shared with the eSIM tool** (upstream, device, Wi-Fi, LTE and remote access)  
  The eSIM tool and the modem service use one lock for the modem port. A device without an eSIM chip is not stopped any more in its modem setup. *Note:* 0.11.3 has a newer eSIM tool with the same lock. The tool of 0.11.3 waits for the lock without a time limit.  
  Last change 2026-12-17. Commits 2a7f769d 6a186281 afa0902e 200b33fa. Code `lpa.py:LPA`. Tags agnos20pnw.

- **F500 Tests: own tests run with pytest beside the tests of openpilot** (ported, both cars, Tests and developer tools)  
  openpilot 0.11.3 uses a new test runner. We keep pytest for our own tests, and each test gets its own clean settings.  
  Last change 2026-12-25. Commits aad54601 1f9a3525 baa24829 586446b6 550f8ede f3f19d2c 77a022cc e7ae9229. Code `conftest.py:openpilot_function_fixture`. Tags channeltest2pnw flakefix2pnw uploadtest2pnw port0113.

#### 2026-09-11

- **F368 Wi-Fi: the cheapest network wins** (ported, both cars, Wi-Fi, LTE and remote access)  
  All saved networks in range are ranked: unmetered first, then unknown, then metered, and last the own hotspot with LTE. Between equal ones a preferred network wins, in the order of the list. On a costly link the comma looks for a better one each 120 s. *Note:* DisableNetworkCostLadder has no row in the settings. It brings back the old simple rule. *Other settings:* `DisableNetworkCostLadder`.  
  Last change 2026-09-13. Commits eedddfa6 67eacc66 43036409 989427d3 8546e172. Code `network_arbiter.py:choose_wifi`. Tags netcosttier2pnw netscanpin2pnw netrank2pnw.

#### 2026-09-13

- **F78 Curve slowdown and a new speed zone at the same time** (ported, Lightning, Curves)  
  When a lower speed limit begins during a curve slowdown, the curve ends at the speed for the new zone and not at the old set speed.  
  Commits 64b707ec 16dbe723. Code `ces_pnw.py:note_sa_zone`. Tags zonefollow2pnw sazoneset2pnw.

- **F85 Curve slowdown: follow the lead through the curve** (ported, Lightning, Curves)  
  A lead that is tracked for 3 s shows which speed works in the curve. The truck may then keep the lead's speed, up to 2.5 m/s2 to the side, and not under 25 mph.  
  Commits 2bfdce95. Code `ces_pnw.py:icbm_lead_pace`. Tags curvelead2pnw.

- **F93 Curve slowdown: position between two GPS fixes** (ported, Lightning, Curves)  
  The truck moves its position forward from the time of the last GPS fix, for 5 s at most. An old fix holds a running slowdown for up to 60 s and does not restore the speed toward the curve. *Other settings:* `LastGPSPositionPnw`.  
  Last change 2026-09-14. Commits bdf3094c 62987f7e 1c5ea1d9 3871d127. Code `ces_pnw.py:icbm_project_position`. Tags gpsdrgate2pnw gpslag2pnw.

- **F94 Curve slowdown: restore stays near the speed limit** (ported, Lightning, Curves)  
  When the limit became lower during the curve, the set goes back to the posted limit + 5 mph at most. A higher limit counts after 3 s. An unknown limit keeps the last one for 30 s.  
  Commits a0429c3f. Code `ces_pnw_constants.py:ICBM_RESTORE_LIMIT_MARGIN_MS`. Tags icbmrestorecap2pnw.

- **F129 Speed limit drop: set once, then forgotten** (ported, both cars, Speed limits)  
  A lower zone sets your speed once. At the end of the zone the car does not speed up by itself with the stock cruise. A curve inside the zone goes back to the zone speed. *Row:* "Auto speed reduce" (`AutoSpeedReduce`, default Off).  
  Commits e5c155ff 5eb5fd48 64b707ec. Code `speedadjust_controller.py:_end_zone`. Tags sanorestore2pnw sazoneset2pnw.

- **F160 Steering only: no chimes when only the speed control changes** (ported, both cars, Steering-only mode (MADS))  
  No engage or disengage sound when the car changes between full control and steering only. A full stop of openpilot still gives the sound.  
  Last change 2026-10-01. Commits 15a4786d acc42b5a. Code `madsquiet_pnw.py:MadsQuiet`. Tags madsquiet2pnw.

- **F214 GPS place kept while parked** (ported, both cars, Maps and location)  
  After the ignition goes off, the last fresh position stays valid for the network choice. So the comma knows that it is at home also when the GPS is off.  
  Commits fd91a95d. Code `network_arbiterd.py:_carry_parked_fix`. Tags gpscarry2pnw.

- **F215 GPS position only from a real fix** (changed, both cars, Maps and location)  
  A position is used only when the GPS receiver has a real fix, and it carries the time of the fix. Positions that were kilometers off can no longer reach the speed limits or the alerts. *Note:* Changed only inside: the shared position has a new parameter name, because 0.11.3 uses the old name for another format. *Other settings:* `LastGPSPositionPnw`.  
  Commits 501ecfcc bdf3094c. Code `mapd_configd.py:gps_fix_state`. Tags gpsfix2pnw gpslag2pnw.

- **F362 Wi-Fi network that you pick by hand stays** (ported, both cars, Wi-Fi, LTE and remote access)  
  A network that you tap in the settings is kept. It ends only when a preferred network that is marked unmetered arrives, or when the link is lost. *Other settings:* `WifiManualPick`.  
  Last change 2026-09-15. Commits 67eacc66 43036409 989427d3 b1a901c0 4f84801a. Code `network_arbiter.py:judge_pin`. Tags netscanpin2pnw pinunmetered2pnw pinconfigured2pnw netrank2pnw.

- **F375 No recording while in Park** (ported, both cars, Uploads and recording)  
  The comma records nothing while the lever is in Park. It stops after 30 s in Park and starts at once when you leave it. An electric truck that charges for hours no longer fills the disk (about 750 MB each hour). *Note:* RecordWhileParked=1 records also in Park. It has no row in the menu. *Other settings:* `GearPark` `RecordWhileParked`.  
  Last change 2026-09-14. Commits e747976d 9f6ca9f0 f93e8763. Code `park_record_gate.py:ParkRecordGate`. Tags parknorec2pnw gearunknown2pnw gearparkcan2pnw.

- **F429 Updates over any connection** (ported, both cars, Updates, start and system)  
  Software updates load also over LTE or another metered link. The log says which link it was. Large drive files still wait for Wi-Fi. *Note:* The stock software skips a metered link for 3 days.  
  Commits 2a26c4b0. Code `updated.py:NETWORK_TYPE_NAMES`. Tags updatemetered2pnw.

- **F430 Updates: a finished download stays ready** (ported, both cars, Updates, start and system)  
  An update that is ready to install stays ready when a later check fails. Before, a short network fault threw it away.  
  Commits 4ceac1f7. Code `updated.py:withdraw_staged_update`. Tags keepstaged2pnw.

- **F433 Updates: longer breaks after a failure** (ported, both cars, Updates, start and system)  
  After a failed download the updater waits 5, 10, 20, 40 and then 80 minutes. The alert "Unable to download updates" comes at the 5th failure, after about 75 minutes.  
  Commits 0e3956dc 95dd1d96. Code `updated.py:WaitTimeHelper`. Tags updatebackoff2pnw.

- **F439 Cruise drop: log of the reason** (ported, Lightning, Logs and measurement)  
  Each change of the truck's cruise state is logged with the values that explain it, 10 times per second around the event (record accDrop).  
  Last change 2026-09-14. Commits 98404249 67011d2f 0167cd25. Code `accdrop_pnw.py:AccDropLogger`. Tags accdroplog2pnw accdropfix2pnw.

#### 2026-09-14

- **F42 CES mode is kept when the setting cannot be read** (ported, both cars, Speed control, following and stopping)  
  If the CES setting cannot be read, the last good mode stays for 10 s. Then CES falls back and says so on the screen and in the log. The old on/off setting counts only when the new one is really 0.  
  Last change 2026-09-15. Commits b53650cf 16e8ebb5 97476719. Code `ces_pnw_constants.py:CES_MODE_HOLD_S`. Tags cesmodehold2pnw.

- **F81 Curve slowdown: a curve behind the car does not count** (ported, both cars, Curves)  
  Map points that the car has already passed cannot start a slowdown, cannot lower a running one, and cannot hold the set speed down. The same filter works for CES and the curve database on both cars.  
  Last change 2026-09-30. Commits 365d2870 a8a923d8 275b0aa5 57d79657 d5714f3e f6b14f5c 0bda2336. Code `ces_pnw.py:icbm_passed_points`. Tags behindgate2pnw behindrun2pnw upcgate2pnw.

- **F158 Steering only: cancel after a too high set speed** (retired, Lightning, Steering-only mode (MADS))  
  openpilot switched the cruise control off when its own button press gave a speed more than 3 mph too high. The owner removed this; the difference is only written to the log. *Note:* Removed on the owner's wish. The message number of the old alert stays reserved.  
  Commits 52b6fc8a. Tags nosetcancel2pnw.

- **F229 Maps are not downloaded again at each start** (ported, both cars, Maps and location)  
  A place counts as "no map" only after 10 s with a steady position. Before, each start could load the whole state again (about 170 MB) although it was on the device.  
  Commits c0ecc9db. Code `mapd_configd.py:CoverageGrace`. Tags mapdgrace2pnw.

- **F254 Gear: unknown until the truck has sent it** (ported, Lightning, Ford F-150 Lightning)  
  After a start the gear is "unknown" until the first gear message arrives. Before, openpilot took a default value for a real gear. A missing message is logged after 10 s.  
  Last change 2026-09-19. Commits 7163a855 a68eea33 9f6ca9f0. Code `ford/carstate.py:_gear_from_can`. Tags gearunknown2pnw.

- **F257 Set speed is right when the cluster shows km/h** (ported, Lightning, Ford F-150 Lightning)  
  The truck sends the set speed in the unit of its cluster. openpilot now reads this unit and converts, so the set speed is right in mph and km/h. One press of a button is 1 mph or 1 km/h.  
  Commits 8f3548e5 6bc7347d 2063b773 7ff5d541 63278b8f 79c62521 e69cf192 b04baa53. Code `ford/carstate.py:_cluster_unit`. Tags truckdecode2pnw units2pnw.

- **F265 Truck GPS: the "estimated position" flag** (ported, Lightning, Ford F-150 Lightning)  
  The truck says when its position is only calculated (tunnel, no satellites). openpilot reads this flag with each position.  
  Commits 4fd9826c 79c62521. Code `ford/carstate.py:GPS_Actual_vs_Infer_pos`. Tags truckdecode2pnw.

- **F366 Wi-Fi: a failed join costs seconds, not minutes** (ported, both cars, Wi-Fi, LTE and remote access)  
  After a short failure the comma tries once more at the next look, 20 s later. A network that fails again is left alone for 1, 5 and then 15 minutes. A network is not blamed when the state could not be read.  
  Last change 2026-09-15. Commits f65fdbda 944f5680. Code `network_arbiter.py:classify_join_failure`. Tags hotspotretry2pnw arbiterfu2pnw.

- **F367 Wi-Fi: an unreadable state never moves the radio** (ported, both cars, Wi-Fi, LTE and remote access)  
  When the active network cannot be read, the comma keeps the link for up to 120 s and does not change the network.  
  Commits ff811dea a0dd8097. Code `network_arbiterd.py:ACTIVE_UNREADABLE_HOLD_S`. Tags unreadhold2pnw.

- **F447 Drive log: quiet in Park** (ported, both cars, Logs and measurement)  
  After 30 s in Park the log writes only one line per minute. When the gear is not known it goes on logging.  
  Last change 2026-09-19. Commits f93e8763 8b75cd1b 0e4f446a cbed0294 1dd8a1a3. Code `park_tick_gate.py:ParkTickGate`. Tags parkgate2pnw gearparkcan2pnw.

- **F450 Failures in curve and speed code are always logged** (ported, both cars, Logs and measurement)  
  Places that hid an error now log it and name the fallback: setting reads, map data, GPS, rain mode, camera path. *Note:* The port adds about 50 more places with one common helper.  
  Commits fe4bf311 b011fdb7 cbb95a21 e70f5275 131349b3 646fc13c 6dce8b11 78bce4a0 b53650cf 7f9d3e41 c919f6a9 13518480. Code `lib/pnw_vehicle.py:note_fail`. Tags silentexc2pnw silentexc3pnw.

- **F452 Lane change: log of a driver who steers against it** (changed, both cars, Logs and measurement)  
  Only a measurement: when the driver steers against a lane change of openpilot for 0.3 s, a record shows when an automatic stop of the change would have acted. The car does not act on it. *Note:* The record no longer has the field lane_change_ll_prob, because the base removed that value.  
  Commits d1d2a87d. Code `desire_helper.py:lane_change_abort_shadow`. Tags lcabort2pnw.

- **F462 Steering limit of the truck: log record** (ported, Lightning, Logs and measurement)  
  Each change of the steering computer's limit report is written to the drive log (record pscmLim).  
  Commits 97be35a7 c1f3ffd1 03ee7fc3 d379b4a0 f1d2ca0d. Code `pscmlim_pnw.py:PscmLimitLogger`. Tags pscmlimlog2pnw.

- **F464 System log is kept longer, the oldest file goes first** (ported, device, Logs and measurement)  
  The system log keeps up to 20,000 files or 200 MiB. It deletes the oldest file first and says so when a file younger than 24 hours must be deleted. *Note:* The fix "delete the oldest first" is also in 0.11.3. The larger limits and the message are ours.  
  Last change 2026-09-15. Commits 81aba515 acb5a21f fa540a8c db2cec0d. Code `swaglog.py`, `swaglog.py:_warn_if_young`. Tags swaglogrot2pnw swaglogcap2pnw.

- **F468 Wi-Fi changes are logged** (ported, device, Logs and measurement)  
  Each change of the active network is in the log, also a change that the system made by itself, with the reason why a costly network was chosen.  
  Commits 6ee95bac f65fdbda. Code `network_arbiter.py:explain_fallback`. Tags smallfix0914pnw arbiterfu2pnw.

#### 2026-09-15

- **F163 Steering only: the ON/OFF button does nothing while you press the gas** (ported, both cars, Steering-only mode (MADS))  
  A press on the cruise ON/OFF button is ignored for the full stop while the driver presses the accelerator. This stopped unwanted full stops while the driver was only accelerating.  
  Commits 341e1ee1. Code `mads_pnw.py:off_request_gas_input`. Tags onoffgas2pnw.

- **F380 System logs to connect wait on a paid link** (ported, both cars, Uploads and recording)  
  The system logs (up to 200 MB after a long time offline) wait until the network is allowed. No file is lost or sent twice.  
  Last change 2026-12-26. Commits f02d6864 a27bc7d3. Code `athenad.py:LOG_FORWARD_RECHECK_S`. Tags athenalogmeter2pnw uploadpref2pnw.

#### 2026-09-16

- **F236 Truck GPS: sent to the map program** (ported, Lightning, Maps and location)  
  The chosen GPS position is also sent to the map program, by default. The toggle turns this off, but only for the next start of the relay. *Row:* "Disable Ford GPS for Maps" (`DisableMapdCarGps`, default off).  
  Last change 2026-10-04. Commits 23f0f47d 0afce6f6 975cfbc0 b2c7e40c. Code `mapd_configd.py:car_gps_ext_msg`. Tags mapdcargps2pnw mapdcargpsdefault2pnw.

- **F444 Drive log: learned curve data** (ported, both cars, Logs and measurement)  
  For each curve the log keeps the highest curvature, the measured yaw and the reasons why a drive does not count. The curve database is built from it.  
  Last change 2026-09-17. Commits 2d350728 d7095b9d a0ca8197 91d3945a fa1d5de4 8d408dcf 36f914a1 837326fe. Code `ces_pnw.py:CurvePeak`. Tags curvedbtel2pnw.

- **F457 Own logs: old files go to an archive and are uploaded** (ported, both cars, Logs and measurement)  
  A full event, network or curve log goes to an archive folder with a size limit (2 GiB for the drive log) and is not deleted. The archive is uploaded with the drives, also over LTE with 50 MB per day at most.  
  Last change 2026-09-23. Commits b4dca6f4 bf9889c4 4b901737 0217c78d aa2c045b 4c1cc390 c2ac9399 1090a083 3a96f0bf 2d350728. Code `ces_pnw.py:prune_ces_archive`, `pnw_log_archive.py`, `pnw_log_archive.py`. Tags cesarchive2pnw ceslogup2pnw curvedbtel2pnw.

- **F476 Curve log check tool** (ported, device, Tests and developer tools)  
  This tool checks after a drive that each curve field in the log is there and true.  
  Last change 2026-09-23. Commits d7095b9d a0ca8197 91d3945a fa1d5de4 8d408dcf 837326fe 465e0a69. Code `curvedb_telemetry_check.py`. Tags curvedbtel2pnw clockvalid2pnw.

#### 2026-09-17

- **F83 Curve slowdown: ends when the map was wrong** (ported, Lightning, Curves)  
  When the truck drives where the curve should be and measures less than half of the map's curvature for 2 s, the slowdown ends.  
  Commits d5714f3e 267f6656 903eb775. Code `ces_pnw.py:icbm_falsify_tick`. Tags icbmfalsify2pnw.

- **F391 Uploads: small device logs always arrive** (ported, both cars, Uploads and recording)  
  The curve and event logs of the device are sent from 3 fixed folders and only with fixed file names. A key file can never be sent by mistake. On a paid link only these small files go, at most 50 MB for each Pacific day.  
  Last change 2026-09-23. Commits b4dca6f4 bf9889c4 4b901737 0217c78d 4c1cc390 c2ac9399 1090a083. Code `uploader.py:step_metered`. Tags ceslogup2pnw cesarchive2pnw.

- **F472 Curve database: build tools, version 2** (ported, both cars, Tests and developer tools)  
  These programs build the real curve table from many drives: they read the logs, test each row against drives that were left out, replay old drives, and write the table for the car. The weekly build in the cloud uses them. *Note:* Moved from tools to openpilot/tools.  
  Last change 2026-10-15. Commits a46b90f2 8f2247b0 d3b7242a b4f25881 756b5383 8d7059d8 4131dac7 cecd8d6d 9d9de83b. Code `v2_build.py:build(`, `v2_build.py`. Tags cdbscope2pnw curvedb2pnw tablepin2pnw curvedb curvedblive2pnw dbfirst2pnw.

- **F473 Curve database: first tools, version 1** (ported, device, Tests and developer tools)  
  Programs for the laptop read the logs, collect the curves and replay them, to test the idea of a learned curve table. *Note:* Moved from tools to openpilot/tools.  
  Last change 2026-09-19. Commits a46b90f2 fc1102ed 8f2247b0 d3b7242a. Code `ingest.py`. Tags curvedb2pnw.

#### 2026-09-18

- **F89 Curve slowdown: never lower than the map says** (ported, Lightning, Curves)  
  The extra slowdown of the truck cannot bring the target below the speed that the map itself gives for the curve.  
  Commits a9329c6d 01eb35b5 1c373748 d0a6b08a. Code `lib/pnw_vehicle.py:icbm_curve_target`. Tags icbmslow2pnw.

- **F509 Evidence data for the truck's curve slowdown** (ported, Lightning, Documentation)  
  The numbers behind the choice when the truck slows down too much or too little in a curve, with an example settings file.  
  Commits 1c373748. Code `icbmslow-evidence/README.md`. Tags icbmslow2pnw.

#### 2026-09-19

- **F245 EverDrive box: charging power and range on the screen** (ported, Lightning, Ford F-150 Lightning)  
  A box at the lower right shows the power of the EverDrive auxiliary charger, the energy in the battery and the range of the truck. It shows only when the charger is connected. The car code reads its meter once per second. A "?" marks an estimate. Generator on, off and no power have their own colours and a 5 s message. *Note:* The next EverDrive entries describe each number. *Row:* "Disable EverDrive Display" (`DisableEverDrive`, default off). *Other settings:* `EverDriveStatus`.  
  Last change 2026-12-24. Commits 85248f33 5f839970 37f35199 9e3351b3 cf4956e6 d025920e d6b46b75 98a6fdc1 ef2636da 98b83e05 a1626070 34968ab0 99c50088 274da5a7 b8a3150e 73d1a407 9b144ea9 23a7cb8a 93cd7c4b a951e531 a9e7ec1e d7ae0ce4 7ee73b47 63557d96 48a0e81e a24f905e 80d0477b a5910d43 c1dccd89 bcc48a41 7f282cb9 b7ec8dbb 9bdf2d52 dc798a55 506b7064 d77ffaf7 599eff83 29738ced d3a5f4b0 424128c4. Code `everdrive_status.py:EverDriveStatus`, `everdrive_status.py:EverDriveStatusRenderer`. Tags everdrive2pnw everdriveinstant2pnw everdrivesoc2pnw everdrivegen2pnw everdrivemile2pnw everdrivetwoline2pnw everdrive131pnw.

- **F440 Curve database: observer that only logs** (ported, both cars, Logs and measurement)  
  The first version of the learned table logs what it would do at each curve and writes its observations to a file of 512 KB at most. It has no control over the car. *Note:* The file work runs outside the control loop since 2026-10-14.  
  Last change 2026-12-25. Commits b10a7241 fc1102ed fed2e52d 520d1a2e 66c9f736 73d9aa77. Code `curvedb_shadow.py:CurveDBShadow`. Tags curvedbasync2pnw curvedbshadow2pnw.

- **F498 Tests: a test cannot disturb the next test** (ported, both cars, Tests and developer tools)  
  One test replaced a module for all other tests, and some changed the shared alert list. 319 tests failed because of it. They now work on a copy. Two test folders that were left out by mistake run again.  
  Commits baa24829 586446b6 550f8ede. Code `test_state_machine.py`. Tags channeltest2pnw.

- **F510 Evidence data for the upload tests** (ported, both cars, Documentation)  
  A small tool changed the upload code on purpose, and the page shows that the tests notice each change.  
  Last change 2026-09-30. Commits 1f9a3525 4a70c83d. Code `uploadtest-evidence/README.md`. Tags uploadtest2pnw.

- **F516 Vision give-back study** (ported, Lightning, Documentation)  
  A measurement with 11 scripts: may the camera make a curve slowdown weaker? The answer was no for the simple version. No car code came from it.  
  Commits f9accf96 fe038e7c 559d8863 3378def3 3890ff40 7800ae59 8f7ae19c f9dbf1f2 915a0302. Code `VISIONBACK2PNW.md`. Tags visionback2pnw.

#### 2026-09-20

- **F246 EverDrive box: energy in the battery in kWh** (ported, Lightning, Ford F-150 Lightning)  
  The box shows the energy in the battery in kWh. The capacity comes from the truck's own numbers, with a measured value of 125.96 kWh for the calculations when those are missing.  
  Last change 2026-10-31. Commits 4d591b38 0a6c616e f2614c0d b8a3150e 73d1a407 9b144ea9 93cd7c4b a9e7ec1e a24f905e. Code `everdrive_pnw.py:125.96`. Tags everdrive2pnw everdriveinstant2pnw.

- **F248 EverDrive box: range at the present speed** (ported, Lightning, Ford F-150 Lightning)  
  While the truck drives, the first number is the range at the present speed and load. Below 10 mph the box shows the range on the dash and the growth per hour.  
  Last change 2026-10-31. Commits 285b3451 23a7cb8a 256862fe 546e5a9a a951e531 7ee73b47 80d0477b a5910d43 c1dccd89 7f282cb9. Code `everdrive_pnw.py:EverDrive`. Tags everdrive2pnw everdriveinstant2pnw.

- **F496 Tests that failed at random are repaired** (ported, device, Tests and developer tools)  
  Tests that depended on a free port, a fast computer or a leftover thread are repaired. The test server now takes any free port.  
  Last change 2026-12-25. Commits f3f19d2c e7ae9229. Code `tests/helpers.py:EchoSocket`. Tags flakefix2pnw tests.

#### 2026-09-21

- **F404 Fork messages have their own place in the log format** (changed, both cars, Updates, start and system)  
  All own events and values are in custom.capnp and not in the message file of openpilot. So a new version of openpilot does not use the same numbers and cannot read them as something else. The own messages are for events, steering only, panda state, radar state, curve speed, car state, Experimental mode, map and Jetlink. *Note:* New in the port: selfdriveStatePnw carries the state of Experimental mode, and more values of the car state are in carStatePnw, because the base now uses their old numbers.  
  Commits f71061a5 6e0f49c4 674e0df1. Code `custom.capnp:OnroadEventsPnw`, `custom.capnp:PandaStatesPnw`. Tags capnpfork2pnw.

- **F479 Event counter tool counts own events too** (ported, both cars, Tests and developer tools)  
  The script that counts the alerts of a drive also counts our own events.  
  Commits f71061a5 674e0df1. Code `count_events.py:onroadEventsPnw`. Tags capnpfork2pnw.

- **F482 Old drives can still be read** (ported, both cars, Tests and developer tools)  
  The replay tool finds out which version wrote a log and gives the right names to the old own events. If it cannot be sure it stops with an error and does not guess. *Note:* The port adds the change from 0.11.1 logs: car state, panda safety model and Experimental mode.  
  Commits f71061a5 674e0df1. Code `migration.py:migrate_pnwOnroadEvents`. Tags capnpfork2pnw.

- **F492 Test for the speed control reset at a car change** (ported, device, Tests and developer tools)  
  A test breaks the reset on purpose and checks that openpilot tries again.  
  Commits 27ce8b58. Code `test_oplong_carswap.py:TestOpLongResetFailureRetry`. Tags oplongtest2pnw.

#### 2026-09-23

- **F400 Clock: a date is used only when it can be real** (ported, both cars, Updates, start and system)  
  The device has no working battery clock. A time before the build date of the system plus one day is not trusted. This holds for file names, for the daily data limit, and for prices, ages and daily files of the location services.  
  Commits 37206c2d 465e0a69. Code `time_helpers.py:wall_time_valid`. Tags clockvalid2pnw.

- **F442 Drive log: bad clock is marked** (ported, both cars, Logs and measurement)  
  A line that was written before the clock was right gets a mark. The clock counts as right one day after the build date of the system.  
  Last change 2026-10-19. Commits 37206c2d 465e0a69 b79e928c 21536615. Code `ces_pnw.py:clock_bad`. Tags clockfloor2pnw clockvalid2pnw.

#### 2026-09-24

- **F77 Curve database: speeds learned from own drives** (ported, Lightning, Curves)  
  The truck uses a table with the curvature that was measured on own drives. The speed comes from 2.5 m/s2 to the side. It may go lower than the map, and higher by 15 mph at most and 10 mph over the posted limit at most. It rides through a map flicker of 2 s. *Note:* The table is private and not in the repo. curve.json can change the value and switch it off. The Model S uses the same table through the curve brain.  
  Commits 4131dac7 80dd5896 26378bea d0cfe3c7 3829160f dd45576f bc7a7016 37fbc494. Code `curvedb_live.py:CurveDbLive`. Tags curvedblive2pnw terwilliger2pnw.

- **F86 Curve slowdown: gas pedal pauses it** (ported, Lightning, Curves)  
  Gas during a curve slowdown pauses it. After you lift your foot the set speed is still given back, when the press was 120 s or shorter. A longer press ends it.  
  Commits 540dca46 a6bdca43. Code `ces_pnw_constants.py:ICBM_GAS_RESUME_MAX_S`. Tags terwilliger2pnw gaswin2pnw.

- **F90 Curve slowdown: no restore into the next curve** (ported, Lightning, Curves)  
  The set speed does not go back up while the curve ahead is too sharp for it. It goes up only to the speed that is safe there. Late taps of our own do not count as the driver.  
  Commits 7aade6a3 0a5cb972 e910cf16 5cd59751. Code `ces_pnw.py:icbm_restore_ahead_hold`. Tags restorehold2pnw restorehold3pnw.

- **F95 Curve slowdown: right direction and a floor for camera curves** (ported, both cars, Curves)  
  The camera's turn direction was mirrored; left and right are now correct on both cars. On the Lightning a camera curve cannot ask for less than its speed at 2.5 m/s2.  
  Commits 62a671fd 07a13d16 cc49bd8d. Code `vtsc_pnw.py:apex_turn_direction`. Tags curvefix2pnw rule2fixes2pnw.

- **F116 Left curves: extra slowdown of the Lightning removed** (ported, Lightning, Curves)  
  At first the truck took left curves 15 % more carefully. A measuring error had caused that rule, so the factor is now 1.0 and left and right are the same.  
  Commits fa47790d 6d309cad a538e0ed 4594a94f 0ae2b37e. Code `lib/pnw_vehicle.py:left_factor`. Tags noleftdoc2pnw noleftfactor2pnw.

- **F126 Slow down before a lower speed limit (only logs by default)** (ported, both cars, Speed limits)  
  The map knows the next limit. By default this only logs what it would do and does not change the speed. When it is made live, the car slows down before the sign, with 0.6 m/s2 and 3 s of lead time. *Note:* LimitAheadMode is 1 (log only). 2 makes it live. It has no row in the settings. *Row:* "Auto speed reduce" (`AutoSpeedReduce`, default Off). *Other settings:* `LimitAheadMode` `NextMapSpeedLimit`.  
  Commits 855e9132 f77ea930. Code `speedadjust_controller.py:_la_step`. Tags limitahead2pnw.

- **F128 Speed limit drop: exactly the new limit when you were not over** (ported, both cars, Speed limits)  
  Were you at or under the old limit, the car goes to exactly the new limit. Were you over it, it keeps the same percent over. *Row:* "Auto speed reduce" (`AutoSpeedReduce`, default Off).  
  Commits afbf4c81 0d240530. Code `speedadjust_controller.py:_limit_drop_cap`. Tags limitdropexact2pnw.

- **F183 Police on all fast roads, not only on freeways** (ported, both cars, Police alerts)  
  Reports are shown on each road where you drive fast enough. Off a freeway they are only shown, they do not slow the car.  
  Commits 968e078a 2c33ad09. Code `location_servicesd.py:_police_payload`. Tags policemiss2pnw policeoffway2pnw.

- **F207 Rest area list: missing places and directions** (ported, both cars, Chargers and rest areas)  
  Missing rest areas on I-5 were added, and rest areas that are on one side of I-5 only are shown only in that direction.  
  Commits a0a47b51. Code `i5_rest_areas.json`. Tags restarea2pnw.

- **F226 Map: next speed limit ahead** (ported, both cars, Maps and location)  
  The bridge gives the next speed limit and its distance, so the car can slow down before the sign. *Note:* The speed feature that uses it is in the group Speed limits. *Other settings:* `NextMapSpeedLimit`.  
  Commits 855e9132. Code `mapd_configd.py:next_limit_payload`. Tags limitahead2pnw.

- **F372 Full disk: alert when unsent recordings are deleted** (ported, both cars, Uploads and recording)  
  When the disk is full and drives are deleted before their upload, an alert on the home screen and a log record say how much was lost since the start. *Other settings:* `Offroad_UnuploadedDataDeleted`.  
  Last change 2026-10-14. Commits ff8a50aa c7aa027d 43f7021e. Code `alerts_offroad.json:Offroad_UnuploadedDataDeleted`, `deleter.py:report_unuploaded_loss`. Tags deleterloss2pnw.

- **F374 Full disk: the clean-up cannot stop by itself** (ported, both cars, Uploads and recording)  
  One folder that cannot be read does not end the clean-up, and the mark "keep this drive" is read new each time.  
  Commits ff8a50aa 6f373671 3f47edf9. Code `deleter.py:getxattr_uncached`. Tags deleterrain2pnw rule2fixes2pnw.

#### 2026-09-25

- **F275 Yaw rate of the Raven: real value from the car** (ported, Raven, Tesla Model S (Raven))  
  openpilot reads how fast the car turns from the stability computer of the Raven. Before, this value was always 0, so steering measurements were wrong. The drive log uses it as the measured curvature. A car without the sensor logs an empty value and not zero.  
  Commits 4069b861 3376696a de7345c3. Code `tesla/carstate.py:ESP_yawRate`, `ces_pnw.py:_pose_curvature`, `controlsd.py:_yaw_rate_source`. Tags teslayaw2pnw.

#### 2026-09-26

- **F88 Curve slowdown: measured shape of the curve from the map line (only logs)** (ported, Lightning, Curves)  
  It measures the shape of a curve from the map line. When that agrees with the map speed within a factor of 1.35, it gives a price at 2.5 m/s2. Only for curves of 50 mph or more. It only logs; curve.json can switch it live.  
  Commits f33b86ea e622b877 bdaff474 6714716e 15ec45a7 de7345c3. Code `icbm_shape.py:ShapePricer`. Tags curveshape2pnw.

- **F446 Drive log: path of the map program** (ported, both cars, Logs and measurement)  
  The path ahead from the map program is logged when it changes, with a limit on size.  
  Commits 5eb7692c. Code `ces_pnw.py:mapd_path_encode`. Tags mapdpathlog2pnw.

- **F478 Curve shape replay tool** (ported, device, Tests and developer tools)  
  This tool replays recorded curves with the real functions of the car to test the price of a curve by its shape.  
  Commits bdaff474 15ec45a7. Code `curveshape/replay.py`. Tags curveshape2pnw.

#### 2026-09-27

- **F74 Curve brain: the Model S uses the learned curve speeds** (ported, Raven, Curves)  
  The curve brain gives the Model S a speed for the next curves up to 500 m ahead, from the curve database. It can only lower the speed. It uses up to 3.6 m/s2 to the side, or less when the steering limit of the car is lower. *Other settings:* `CurveBrain`.  
  Last change 2026-09-29. Commits 1556124d 3af22956 bd01610f 92495f29 13aed5d5 0b0a347f d411e574 199425b3 59cb0aba 8e3c0b16 2b2c9cc9 9778d34d 8a955b8d 1a2e2994 b966d7b8 9a7d78e8. Code `curve_brain.py:CurveBrain`. Tags curvebrain2pnw curvebrain2b2pnw.

- **F130 Speed limit from the truck's camera (signs)** (ported, Lightning, Speed limits)  
  The truck's own camera reads speed limit signs, and openpilot takes the value from the car network. It counts beside the map limit: a lower sign after 3 s, a higher one only when the map has no limit for 10 s. A value older than 2 s is not used. It is used in the USA only, and signs under 15 mph are ignored. *Note:* The value moved to the message carStatePnw. When that message is late or invalid, the map limit is used and the log says so. *Row:* "Disable Ford Camera Speed Limit" (`DisableFordSignSpeedLimit`, default off).  
  Last change 2026-10-01. Commits 1fa40d96 7241248f dcaf2bbe 067b7803 60db827c. Code `sign_limit.py:SignLimitSelector`, `ford/carstate.py:_sign_speed_limit`. Tags fordtsr2pnw.

- **F480 Golden replay of the curve logic** (ported, both cars, Tests and developer tools)  
  A tool runs recorded drives through the curve logic and compares each number with a stored result. It proves that a change does not alter the curve speed by accident.  
  Last change 2026-10-25. Commits f4a330ef a6f838ae 848d115f ad5941df. Code `golden.py:canon(`, `golden.py`. Tags curvebrain2pnw.

#### 2026-09-28

- **F164 Steering-only mode on the Raven** (ported, Raven, Steering-only mode (MADS))  
  The panda in the comma may keep the steering of the Raven through a brake press. The second panda in the car does not have this permission. *Row:* "Disengage on brake" (`DisengageOnBrake`, default off).  
  Commits c0d12514 c53bae6e 22d2a544. Code `safety.h:mads_capable`. Tags teslamads2pnw.

- **F268 Raven steering that does not follow: alert** (ported, Raven, Tesla Model S (Raven))  
  In steering-only mode openpilot checks that the car's steering really follows. When it does not for 0.5 s, the driver gets a steering alert and the log gets a record (epsRef).  
  Last change 2026-09-29. Commits 66439dfd a071387d fdaad201 df77bba0. Code `tesla/carstate.py:next_eps_refusal`. Tags teslastalk2pnw.

- **F460 Slow control loop: measured and logged** (ported, both cars, Logs and measurement)  
  When one step of the main program takes more than 50 ms, the log says which part was slow and which files were written last, at most once in 5 s.  
  Commits ee3fb55f f0fcd785. Code `loopdiag_pnw.py:LoopDiag`. Tags loopdiag2pnw.

#### 2026-09-29

- **F104 Curve speed: lower floor when map and camera agree** (retired, Raven, Curves)  
  A trial let the map slowdown go deeper when the map and the camera both saw a sharp curve. It never had an effect and was removed after one day. *Note:* The release rule of the same work stayed (own entry).  
  Last change 2026-09-30. Commits d25aebca 460b0fc5 0e5d80aa e020b22d. Tags vtscfloor2pnw.

- **F106 Curve speed: no early acceleration while the curve tightens** (ported, Raven, Curves)  
  After the apex the car waits with the acceleration while the curve ahead still gets tighter, for 5 s at most. *Note:* curve.json can switch it off.  
  Commits ed6080a2 b6a0e317. Code `vtsc_controller.py:_release_freeze`. Tags vtscfloor2pnw.

- **F115 Known bad curves: own limit per car and direction** (ported, both cars, Curves)  
  A file on the device can hold a lower limit for up to 50 curves, per car and per direction. When the file is broken, all curves use 2.8 m/s2 and the log says so.  
  Last change 2026-12-10. Commits 8a955b8d 848d115f 9ada1c1d b7287cc9 da1e5b7e cf6f6c65. Code `curve_brain.py:Overrides`. Tags ovrcar2pnw curvebrain2b2pnw.

- **F326 MAX box keeps the driver's own speed during a curve slowdown** (ported, Lightning, Screen and alerts)  
  When openpilot lowers the set speed of the truck for a curve, the MAX box still shows the speed that you chose, and it shows that a curve slowdown runs. A speed that you lower yourself is shown at once.  
  Commits 8d9b14e9 dd08b1b2 9dd93d3b 65db8d76. Code `icbm_display.py:IcbmMaxDisplay`, `icbm_display.py:icbmC`. Tags uimax2pnw.

- **F336 Small screen (comma 4): same rules for the settings** (ported, device, Screen and alerts)  
  The pages for the small screen have the same locks while openpilot steers, the same maximum speed display, the same connect server, and a check of the APN text. *Note:* Our device is a comma 3X, so the small screen was not tested on a device.  
  Last change 2026-12-17. Commits 8d9b14e9 ae25ba4e 5a3ac9be. Code `network_layout.py:valid_apn`. Tags agnos20pnw reviewfix2pnw uimax2pnw.

#### 2026-09-30

- **F107 Curve speed: nothing left over after cruise off** (ported, Raven, Curves)  
  The car ignores map curves that it has passed. When cruise is off, all held curve speeds are cleared, so an old curve cannot brake the car after the next engage.  
  Commits df0ebcc2 6b789798 f57372d9 3fa76e11 ed04d209. Code `vtsc_controller.py:_drop_latched`. Tags vtscpass2pnw.

- **F110 Curves of the Model S: more careful from 80 mph** (ported, Raven, Curves)  
  From 80 mph the Model S takes curves at 3.3 m/s2 and not at 3.6. The steering limits can be set per car, and the speed of a curve follows them.  
  Last change 2026-10-26. Commits 83c152e3 c0b4bd44 5cb56be9 d797693d d0d0ebb2 30ca9db8. Code `lib/pnw_vehicle.py:curve_lat_a_hi`. Tags curvehi2pnw latcar2pnw latmargin2pnw.

- **F155 Side force limit: own limits for each car** (ported, both cars, Steering and lane changes)  
  The limits file can hold a different table for each car, so a value for the truck does not change the Tesla. A misspelled car name in the file is reported in the log. A car with its own table does not get the extra 0.3 m/s2 margin of the curve code.  
  Commits 83c152e3 c0b4bd44 5cb56be9 b557bc5c. Code `drive_helpers.py:lat_accel_report_platform`. Tags latcar2pnw latmargin2pnw curvebrain2pnw.

- **F174 Driver monitoring: no relaxed times after the map lost the road** (ported, both cars, Driver monitoring)  
  When the map no longer knows the road, the road type, one way state and lane count are cleared, so the longer times end and do not stay by mistake. *Other settings:* `RoadContext` `MapOneWay` `MapLanes`.  
  Commits e3590707. Code `test_dm_cleared_road.py`. Tags mapsl2pnw.

- **F227 Map: old data is cleared when the map program is silent** (ported, both cars, Maps and location)  
  The speed limit, the road type and the sign on the screen go away when the map program stops. An old limit cannot stay in use, also not for a slowdown. The police box keeps the last road type so that no report is lost.  
  Commits de119770 e3590707 124426db 0bda2336. Code `mapd_configd.py:MapConditionalSpeedLimit`, `mapd_configd.py:MapSpeedLimit`. Tags mapsl2pnw.

- **F359 Remote SSH over Tailscale** (ported, both cars, Wi-Fi, LTE and remote access)  
  You can reach the comma by SSH from anywhere through your own Tailscale network. It is on by default but does nothing before you put a key file on the device. The toggle row shows the state. *Note:* From 2026-09-30 to 2026-10-01 this was an opt-in toggle. The key is never written to a log. *Row:* "Disable Remote SSH (Tailscale)" (`DisableTailscale`, default off). *Other settings:* `TailscaleStatus`.  
  Last change 2026-10-01. Commits 1610cd2a a47a1de7 27a734b0 e39bcb44 5cef4ab8 60db827c 62d4569f. Code `tailscale_pnw.py:TailscaleDaemon`. Tags tailscale2pnw toggles2pnw.

- **F360 Tailscale program: fixed version and checksum** (ported, both cars, Wi-Fi, LTE and remote access)  
  Tailscale 1.102.4 (about 36 MB) is downloaded once, never while driving, and used only when the checksum is right.  
  Commits 1610cd2a. Code `tailscale/installer.py:sha256`. Tags tailscale2pnw.

- **F515 Vehicle numbers removed from pages, tests and comments** (ported, both cars, Documentation)  
  The vehicle number of the truck was removed from the public pages. In tests and comments its last digits are XXXX.  
  Commits 53e72e5b c602973c 1afb551f. Code `openpilot/SKILL.md`, `test_vin_fallbacks.py:XXXX`. Tags docs.

### October 2026

#### 2026-10-01

- **F108 Curve speed: the curve database decides before the map** (ported, Raven, Curves)  
  At a curve with a good learned value, that value decides. At a curve that was never driven the limit is 1.15 times the posted limit. In all other cases the map slowdown of 10 mph stays. *Note:* curve.json can switch it off.  
  Commits cecd8d6d 9d9de83b 00b58cd8. Code `vtsc_controller.py:_db_first_inputs`. Tags dbfirst2pnw.

- **F109 Curve speed: the hold at the apex follows the curve** (ported, Raven, Curves)  
  At the apex the held speed goes down with the need of the curve. Before, it could stay too high. *Note:* curve.json can switch it off.  
  Commits 4c48ef40 788010a4. Code `vtsc_controller.py:hold_envelope`. Tags vtschold2pnw.

- **F118 Map curves measured from the real speed** (ported, Raven, Curves)  
  The 10 mph of a map curve are counted from the lower of the set speed and the real speed. With a high set speed the car still slows down enough. *Note:* curve.json can switch it off.  
  Commits 6a5e4fa0 fd2d8cd8 a0372787 0bda2336. Code `vtsc_pnw.py:notch_reference`. Tags vtscnotch2pnw.

- **F179 Police ahead and a lower limit soon (no effect by default)** (ported, both cars, Police alerts)  
  When a lower speed limit lies between the car and the police report, the slowdown already aims at that lower limit + 5 mph. It works only when the slow down before a lower limit is live; by default that only logs. *Note:* Needs LimitAheadMode 2. The default is 1 (log only), so it has no effect with the default settings.  
  Commits 35cdb620 216618b1 9e4e32a9 00b58cd8. Code `speedadjust_controller.py:_pol_ahead_tgt`. Tags policeahead2pnw.

- **F209 Rest areas up to 50 miles ahead** (ported, both cars, Chargers and rest areas)  
  On a listed highway the next rest area is shown from 50 miles. The direction comes from the last miles that you drove, so a bend in the road does not change it, and a U-turn starts it new.  
  Commits 6b741a0e 672ba1c1 252bf043. Code `location_servicesd.py:HeadingTrack`. Tags restfar2pnw.

- **F252 Ford convenience features: one switch turns them all off** (ported, Lightning, Ford F-150 Lightning)  
  One toggle stops every message to the truck that is not for driving (now this is Pro Power). When the toggle cannot be read, the last good value stays. *Note:* The row can also be set while the comma is in the Tesla. *Row:* "Disable Ford Convenience Features" (`DisableFordConvenience`, default off).  
  Last change 2026-10-04. Commits c2bd3fd4 7109dccd 0b3d0012 bf9fb16f 8e517639 f53fbcbb 66bb15bb. Code `lightning_extra_pnw.py:ConvenienceGate`. Tags toggles2pnw.

- **F513 Rules for toggles** (ported, both cars, Documentation)  
  One page says how settings rows must work: the normal state is OFF, rows for one car are grey on the other car and never hidden.  
  Commits 61418263. Code `TOGGLE-CONVENTIONS.md`. Tags toggles2pnw.

#### 2026-10-03

- **F71 Stop and go hand-off: follow the lead when the model still says stop (Model S; only logs on the Lightning)** (ported, both cars, Speed control, following and stopping)  
  On the Model S the lead decides the start when the model still holds the stop: the lead must be 8 m away and 1 m further within 1 s. The hand-off allows 0.8 m/s2 at most, lasts 5 s at most, and happens once per stop. On the Lightning it is only logged; there auto start does the work. *Note:* curve.json can switch it off on the Model S. Works only in Experimental with openpilot longitudinal. *Other settings:* `StopGoStatus`.  
  Last change 2026-12-26. Commits ccbac3ad 8d3d1ef9 56f242e1 4607e7af 0c91c4dd 81c1a739 b43c20f3 b2775dd2 d8600049 8874caa1 33da8673 69435990 5e024045 195ce702. Code `stopgo_pnw.py:StopGoHandoff`. Tags stopgo2pnw stopgotruck2pnw.

#### 2026-10-13

- **F343 Guest Wi-Fi: log in again when the session ends** (ported, both cars, Wi-Fi, LTE and remote access)  
  The comma checks the guest Wi-Fi each 5 minutes and logs in again when the session is over, with at most 6 tries in a row.  
  Commits 46c6ab9f f7dd4393. Code `network_arbiterd.py:PORTAL_RECHECK_S`. Tags portalrecheck2pnw.

#### 2026-10-14

- **F156 Steering limit: Take Control only for a real limit** (ported, Lightning, Steering and lane changes)  
  In angle steering mode the truck cannot follow the model exactly in small curves, and this gave false "Take Control" alerts. Now the alert needs a demand of more than 2.2 m/s2 (before 1.0). An angle error of 10 degrees, or 2.0 s without improvement, still gives the alert at any demand.  
  Commits 6dc4c9a2 501dd7a5 1af89be3. Code `selfdrived.py:steer_sat_verdict`. Tags steersatfloor2pnw.

- **F448 Drive log: written by a separate thread** (ported, both cars, Logs and measurement)  
  The log file is written by its own thread, so a slow disk cannot delay the control loop. Lost lines are counted and logged. The records are saved when the program ends.  
  Last change 2026-12-25. Commits 85faf968 20255402 73d9aa77. Code `ces_pnw.py:_event_writer_main`, `test_cesasyncwrite2pnw.py`. Tags cesasyncwrite2pnw.

#### 2026-10-15

- **F76 Curve database: raise only rows and ramps** (ported, both cars, Curves)  
  A curve with few or old drives can only raise a speed, never lower it, and not more than 5 mph over the fastest drive there. Ramps get rows only with a build switch that is off by default.  
  Last change 2026-10-20. Commits 2d76dda7 e1d905a9 d979c621 f71df4d8 d6e907d1 c9f09922 e0059cc1 162c2308 ed5f4b87. Code `curvedb_live.py:RAISE_ONLY_OVER_FASTEST_MS`. Tags curvedbraiseonly2pnw curvedbramps2pnw.

- **F87 Curve slowdown: later start for a big drop on an open road** (ported, Lightning, Curves)  
  For a drop of 18 mph or more to a curve of 30 mph or less, for example a roundabout, the slowdown starts later, so the truck does not crawl for a long time. It brakes with 0.8 m/s2.  
  Commits a3832eed 7ad1b8c8 974cd42a f5daaa5b c2ba6d9a. Code `ces_pnw.py:icbm_late_start_gate`. Tags icbmlatestart2pnw.

- **F393 Uploads: wait for the right time** (ported, both cars, Uploads and recording)  
  Uploads start only when the clock is valid, because a wrong time gives a wrong signature. After 10 minutes with a wrong clock the screen says so.  
  Commits 6f432e2a 85d8b812. Code `uploader.py:clock_valid`. Tags uploadauth2pnw.

- **F475 Curve database: tool for rows that may only raise the speed** (ported, device, Tests and developer tools)  
  Curves with few days of data go into the table as "raise only" rows. They can end a slowdown that is too strong but never start one.  
  Commits 2d76dda7 e1d905a9. Code `v2_live_export.py:raise`. Tags curvedbraiseonly2pnw.

#### 2026-10-19

- **F75 Curve database: proof of the table that is in use** (ported, both cars, Curves)  
  When the car starts, openpilot writes which curve table it loaded. The update program reads this and the settings row shows it, so "installed" and "in use" are two known facts.  
  Last change 2026-10-25. Commits 09d98a36 a8a6b565 ad5941df 40624893. Code `curvedb_live.py:LOADED_MARKER`, `swap.py:verify`. Tags curvedbloaded2pnw curvedbmarker2pnw.

- **F98 Curve slowdown: the curve database may lift a running slowdown** (ported, Lightning, Curves)  
  When the learned speed of the curve is higher than the running target, the target goes up to it.  
  Commits 97cfcdce 870b6de2. Code `ces_pnw.py:_db_raise`. Tags icbmdbraise2pnw.

- **F212 Curve table comes by itself** (ported, both cars, Maps and location)  
  The device looks once an hour for a new approved curve table and loads it over an unmetered network. It installs it only when the car is not driving, checks it first and keeps the last 5 tables. The toggle row shows the state. *Note:* No restart: the new table is used from the next start of the car. A table that was changed by hand is not overwritten. *Row:* "Disable Curve DB Auto-Install" (`DisableCurveDbAutoInstall`, default off). *Other settings:* `CurveDbAutoInstallStatus`.  
  Commits 5c3e3554 40624893 93fd741c ed23fe26. Code `curvedb_updated.py:Updater`. Tags curvedbpull2pnw.

- **F213 Curve table swap that cannot lose the old table** (ported, both cars, Maps and location)  
  The new table is checked with the car's own loader, then exchanged in one step under a lock. If the live table is missing, the last backup comes back.  
  Commits 5c3e3554 93fd741c ed23fe26. Code `swap.py:recover`. Tags curvedbpull2pnw.

- **F474 Curve database: tool for ramps** (ported, device, Tests and developer tools)  
  Ramps and links can get rows in the table when an option is given (off by default). They use the sharpest drive, and a ramp that ends within 25 m of the main road is refused.  
  Last change 2026-10-20. Commits f71df4d8 d6e907d1 c9f09922 e0059cc1 162c2308 ed5f4b87. Code `v2_live_export.py:allow_ramps`. Tags curvedbramps2pnw.

#### 2026-10-21

- **F97 Curve slowdown: the camera may lift a running slowdown** (ported, Lightning, Curves)  
  When the map asked for too much and the camera sees a wider curve, the target goes up. It needs a gain of more than 5 mph for 1 s, and it does not lift past a map curve that the camera cannot see yet.  
  Commits 41ee11b9 0ff01b09. Code `ces_pnw.py:icbm_vis_raise`. Tags icbmvisraise2pnw.

- **F466 Wheel buttons: names in the drive log** (ported, both cars, Logs and measurement)  
  The log names the cruise buttons that the driver pressed, so a change of the set speed can be explained. This includes buttons that openpilot itself does not use. *Other settings:* `WheelRocker`.  
  Commits 0e59f4cd 45eb60b4. Code `accdrop_pnw.py:WheelRocker`, `wheel_buttons_pnw.py:WheelButtons`. Tags wheelbtnlog2pnw.

#### 2026-10-22

- **F137 Angle steering: smoother exit from curves** (ported, Lightning, Steering and lane changes)  
  There is no release pulse while the wheel turns back at the end of a curve (for at most 3 s). The limit on the difference to the measured curvature works above 9 m/s only, as in the panda. An earlier unwind is computed and logged, but not used.  
  Commits 13396ff2 72ad413c c29ff553 0417422c cbeefbe6 a1796a29. Code `lateral_angle_pnw.py:_EXIT_EPISODE_MAX_S`. Tags curveexit2pnw.

#### 2026-10-23

- **F144 Hands alert before a sharp turn** (ported, Lightning, Steering and lane changes)  
  The screen shows "Keep hands ready: sharp turn" about 2 s before a curve with a radius of 50 m or less, at 3 to 15 m/s, when the lane lines are hard to see. It comes again after 10 s at the earliest. *Row:* "Disable Sharp-Turn Hands Alert" (`DisableSharpTurnHandsAlert`, default off).  
  Commits fa761c04. Code `sharp_turn_pnw.py:SharpTurnHands`. Tags handsready2pnw.

#### 2026-10-26

- **F105 Curve speed: no acceleration into a curve** (ported, Raven, Curves)  
  Within 200 m of a curve that is not comfortable at the set speed, the car speeds up only to the comfortable speed of that curve. *Note:* curve.json can switch it off.  
  Last change 2026-10-27. Commits 5e84b504 8145b1df cf351385. Code `vtsc_controller.py:_no_accel_curve`. Tags noaccelcurve2pnw.

- **F111 Curves with a weight on the steering wheel** (ported, Raven, Curves)  
  A weight on the wheel moves the learned steering angle and leaves less angle to one side. Curves to that side get a lower speed, with a margin of 0.1 m/s2. *Note:* The alert about the weight is its own entry.  
  Last change 2026-10-27. Commits 32b1fe23 d9abdaf5 923cb946. Code `ww_price_pnw.py:offset_speed`. Tags wheelweight2pnw.

- **F274 Wheel weight: message on the Tesla** (ported, Raven, Tesla Model S (Raven))  
  openpilot sees a weight on the steering wheel from the constant torque on straight roads above 60 mph (more than 0.10 Nm left or 0.30 Nm right, middle value of 60 s). It shows "Wheel weight detected: left" or "right" for 6 s, because the weight takes away steering to one side. *Note:* Two of the commits also make the car slower in curves toward the weight; that is part of the curve features.  
  Last change 2026-10-30. Commits 07ef7117 32b1fe23 d9abdaf5 923cb946 83f3eacd a93475aa df14e8b1 70a13820. Code `wheel_weight_pnw.py:WheelWeight`. Tags wheelweight2pnw wheelweightthr2pnw wheelweightcal2pnw.

#### 2026-10-31

- **F244 EverDrive box: a question mark means an estimate** (ported, Lightning, Ford F-150 Lightning)  
  A number with "?" is an estimate from the speed. A number without it is measured. Values above 999 miles show as ">999m".  
  Commits bcc48a41 7f282cb9 b7ec8dbb 9bdf2d52 63557d96 48a0e81e d7ae0ce4 a5910d43. Code `everdrive_status.py:>999m`. Tags everdriveinstant2pnw.

- **F249 EverDrive box: range from the last mile** (ported, Lightning, Ford F-150 Lightning)  
  A second number uses the average of the last mile, so it is steadier than the present range.  
  Last change 2026-11-02. Commits 256862fe 8870fe01 d583b91c ad85c48a e2cccf07 8d416ce5 d77ffaf7 a951e531. Code `everdrive_pnw.py:1609.34`. Tags everdriveinstant2pnw everdrivemile2pnw.

### November 2026

#### 2026-11-02

- **F247 EverDrive box: generator on, off or no power** (ported, Lightning, Ford F-150 Lightning)  
  The box shows the state of the generator. It is "on" from 100 V. "GEN 0kw!" in orange-red means that it runs but gives less than 0.5 kW for 10 s (60 s after its start). A banner of 5 s shows each change.  
  Commits 15c52028 ad85c48a e2cccf07 506b7064 256116ab d77ffaf7. Code `everdrive_pnw.py:genState`. Tags everdrivegen2pnw.

- **F250 EverDrive box: truck load from the battery charge** (ported, Lightning, Ford F-150 Lightning)  
  The load of the truck is measured from the fall of the battery charge over 25 to 180 s. An older method from the power of one motor was removed.  
  Commits f39a2966 dc798a55 256116ab. Code `everdrive_pnw.py:grossKw`. Tags everdrivesoc2pnw.

- **F251 EverDrive box: two lines while the generator charges on the road** (ported, Lightning, Ford F-150 Lightning)  
  While the truck drives and the generator charges, the box has two lines: generator power, truck load and battery energy, then three ranges (now, last mile, from the dash).  
  Last change 2026-11-03. Commits aec9f02f 599eff83 29738ced d3a5f4b0. Code `everdrive_pnw.py:mileNetKwh`. Tags everdrivetwoline2pnw.

#### 2026-11-23

- **F266 FSD guard: openpilot does not start against Tesla's own Autosteer or FSD** (changed, Raven, Tesla Model S (Raven))  
  The car code reads if Tesla's own Autosteer or FSD is selected or steers, so two systems never steer together. openpilot starts on the Tesla only when the car itself is set to TACC only (normal cruise). Else the screen says "Unplug comma to use FSD, or select TACC only for comma". With the toggle ON openpilot also starts then and says "The comma is steering, not FSD". If the setting of the car cannot be read, that has its own alert. *Note:* The message field that holds the state of the car has a new place, because the base used the old number. The reaction comes one 10 ms step later at start. A missing status has its own alert. *Row:* "Tesla: Comma overrides FSD" (`TeslaCommaOverridesFsd`, default off).  
  Commits 23306595 d44d703b fb5c79c5. Code `selfdrived.py:fsd_guard_events`, `tesla/carstate.py:tesla_autopilot_state`. Tags fsdguard2pnw.

#### 2026-11-24

- **F139 Bad model output never steers the Ford** (ported, Lightning, Steering and lane changes)  
  A model message with an invalid number, or a dead or short one, is dropped. For at most 5 frames (0.25 s) the last good one is used, then steering goes neutral. It is logged.  
  Commits 7d1f61f5 8c438411 2f15a049. Code `fordlat_pnw.py:FiniteModelGate`. Tags bp71items2pnw.

- **F151 Lane change: not toward the edge of the road** (ported, both cars, Steering and lane changes)  
  No automatic lane change starts when the model sees the road edge on that side (probability 0.6 or more, less than 3.7 m of space). The screen then says "Road Edge: Steer to Change Lanes". You can still change the lane with a push on the wheel. *Note:* Idea from sunnypilot.  
  Last change 2026-12-20. Commits 218eeeec b07d02d0 90519cb3. Code `road_edge_pnw.py:RoadEdgeLaneChange`. Tags roadedge2pnw.

- **F283 F-150 Lightning: five more firmware versions from BluePilot** (ported, Lightning, Car detection and panda safety)  
  Five firmware versions that BluePilot collected are in the list: NL38-2D053-AF, RL38-2D053-BC, ML3T-14D049-AH, NL38-14D003-AA and NL38-14D003-AC. More model years of the Lightning are recognised at once.  
  Commits 9725e5e1 2f15a049. Code `ford/fingerprints.py:NL38-2D053-AF`. Tags bp71items2pnw.

#### 2026-11-26

- **F469 Badges and prebuilt jobs once a day** (dropped, device, Tests and developer tools)  
  Two GitHub jobs of openpilot ran once a day and not each hour. *Note:* comma removed both jobs in 0.11.3.  
  Commits 1b58a29a. Tags ci.

#### 2026-11-28

- **F241 Cruise buttons: no automatic press while the driver holds one** (ported, Lightning, Ford F-150 Lightning)  
  While the driver holds a set or resume button, openpilot starts no press of its own. It logs that it waits.  
  Commits fbfda1ac 1fa3ee1b. Code `ford/carcontroller.py:_note_cc_held`. Tags setgate2pnw.

- **F242 Cruise buttons: openpilot sends only its own press** (ported, Lightning, Ford F-150 Lightning)  
  openpilot's copy of the wheel button message carries only the button that openpilot presses. Before, it could repeat a button that the driver held.  
  Commits bfa60f77 1aa58c87. Code `fordcan.py:create_button_msg`. Tags setgate2pnw.

- **F301 Panda: Set and Resume presses need permission** (ported, Lightning, Car detection and panda safety)  
  The panda lets openpilot send Resume and SET- only while steering or cruise is allowed. The other set buttons need full cruise permission.  
  Commits 6c0886ea d54cba25. Code `ford.h:CcAslButtnSetDecPress`. Tags setgate2pnw.

#### 2026-11-29

- **F197 Charger list from AFDC, November 2026** (ported, both cars, Chargers and rest areas)  
  The list of fast chargers was made new from the US government's AFDC data on 2026-11-29.  
  Commits 412622c0. Code `ev_dc_fast.geojson`. Tags juiceprice2pnw.

- **F198 Charger price box CHEAPER CHARGING AHEAD** (ported, both cars, Chargers and rest areas)  
  On I-5 a steady green box comes for 15 s when a charger in the next 60 minutes of driving is at least $0.05 per kWh cheaper. It counts a wait of up to 20 minutes for a cheaper time and lists the 3 cheapest chargers on the way. The 15 s count only while the box can be seen; the red speed limit warning, the police banner and alerts of openpilot go first. *Row:* "Disable Charger Prices" (`DisableChargerPrices`, default off).  
  Last change 2026-12-01. Commits 7138e9a5 08c7ed4a 0b613a8d e001c356 412622c0. Code `charger_prices.py:best_offer`, `location_services_status.py:_JUICE_SHOW_S`. Tags juiceprice2pnw juicebox2pnw.

- **F199 Charger prices on the charger line** (ported, both cars, Chargers and rest areas)  
  The charger line shows the present price per kWh and says when it changes, for example "($0.25 in 40m)". The price list is loaded once a day. After 48 h without a new list the box says that it is old. *Row:* "Disable Charger Prices" (`DisableChargerPrices`, default off).  
  Commits 7138e9a5 08c7ed4a. Code `charger_prices.py:line_price`. Tags juiceprice2pnw.

#### 2026-11-30

- **F437 Battery log: charge level and energy counters** (ported, both cars, Logs and measurement)  
  The car code publishes the battery charge once per second, and on the Tesla also the energy counters of the battery. The drive log gets them at the start and end of a drive and once per minute in Park. Each record is saved at once. *Other settings:* `BattStatus`.  
  Commits cfd29815 1dff6441 1f29b5dd 3d22458f 61ce53f3. Code `battlog.py:BattSchedule`, `battstatus_pnw.py:BattStatus`. Tags chargelog2pnw.

### December 2026

#### 2026-12-01

- **F196 Charger box when a price drops** (ported, both cars, Chargers and rest areas)  
  A second box comes when the price at a charger ahead has just gone down by $0.05 per kWh or more. When several prices drop at the same time, it shows the biggest drop. It does not come when the first box told about the same drop in the last 2 minutes.  
  Commits 0b613a8d e001c356. Code `charger_prices.py:change_offer`. Tags juicebox2pnw.

#### 2026-12-17

- **F216 GPS receiver faults are said** (ported, both cars, Maps and location)  
  The GPS program waits at most 30 s for the modem port and then says why GPS does not work. It gives the time to the modem later when the clock becomes valid, and it frees a lock that was left by a stop.  
  Commits d8649e2d 45b1325c 3b009d4e 200b33fa. Code `qcomgpsd.py:AT_LOCK_TIMEOUT`. Tags agnos20pnw.

- **F217 GPS receiver of the comma on AGNOS 20** (upstream, both cars, Maps and location)  
  The program that reads the comma's own GPS shares the modem port with the new modem service and no longer uses the old modem tool. *Note:* 0.11.3 does the same. Our time limits and messages are in the entry about faults of the GPS receiver.  
  Commits 354c04dc. Code `qcomgpsd.py:AT_LOCK`. Tags agnos20pnw.

- **F349 LTE state missing: message in the log** (ported, device, Wi-Fi, LTE and remote access)  
  The log says when the modem service stops and when it is back.  
  Commits dbc26c1e 21e0554b. Code `hardwared.py:report_modem_state`. Tags agnos20pnw.

- **F350 LTE through the modem service of AGNOS 20** (upstream, both cars, Wi-Fi, LTE and remote access)  
  The comma reads the LTE state from the modem service of the new system. The old ModemManager is gone. *Note:* 0.11.3 has this in a simpler form. Our checks are separate entries.  
  Commits dbc26c1e 81e46cdc. Code `comma/hardware.py:get_modem_state`. Tags agnos20pnw.

- **F352 LTE: odd modem values cannot crash the hardware service** (ported, both cars, Wi-Fi, LTE and remote access)  
  Values of the modem with a wrong type are ignored. Channel numbers above 65535 (LTE bands 66 and 71) are sent as 0 and do not stop the hardware service.  
  Commits 21e0554b d511a0d1 6a186281 ba148bb6 7138f0d7 afa0902e. Code `comma/hardware.py:MODEM_STATE_TYPES`. Tags agnos20pnw.

- **F353 Metered or free: an unknown link counts as metered** (ported, both cars, Wi-Fi, LTE and remote access)  
  The comma looks at the link that really carries the data. If the cost of this link is not known, it counts as metered, so no large upload can start by mistake. *Note:* Upstream reads an unknown Wi-Fi as free. *Rows:* "Cellular Metered" (`GsmMetered`, default on), "Wi-Fi Network Metered" (default).  
  Commits d511a0d1 6a186281 ba148bb6 7138f0d7 afa0902e. Code `comma/hardware.py:get_network_metered`. Tags agnos20pnw.

- **F354 Mobile network: access point name (APN) is checked, and the roaming row** (ported, both cars, Wi-Fi, LTE and remote access)  
  The APN Setting row takes only letters, digits, dot, hyphen and underscore, because a wrong character breaks the dial command. "Enable Roaming" is off until you switch it on: the setting GsmRoaming has no default value in the code, and a value that is not set counts as off. *Note:* The modem service of AGNOS reads both settings and dials again when they change. *Rows:* "APN Setting" (`GsmApn`, default empty), "Enable Roaming" (`GsmRoaming`, default off (no default set in the code, not set = off)).  
  Commits ae25ba4e 5a3ac9be. Code `wifi_manager.py:valid_apn`. Tags agnos20pnw.

- **F365 Wi-Fi service starts again after a crash** (ported, both cars, Wi-Fi, LTE and remote access)  
  The program that chooses the network starts again when it crashes. So a parked LTE cannot stay off. A crash does not block openpilot.  
  Commits 4ad611ee. Code `process_config.py:network_arbiterd`. Tags agnos20pnw.

- **F395 AGNOS 20.8 system** (upstream, both cars, Updates, start and system)  
  The comma runs AGNOS 20.8, the operating system of the newest comma software. *Note:* 0.11.3 pins the same version. We changed first on our own on 2026-12-17.  
  Last change 2026-12-20. Commits c341b2f9 dbc26c1e ba5e30a6 0330231e 62861e1b 97cb5087 5ae43293 87f9f3ca 5ad82010 19f8e9a1 c49e7723 4aae45b4 cd0b1a05 261f7102. Code `launch_env.sh:AGNOS_VERSION`. Tags agnos20pnw.

- **F397 AGNOS version mismatch does not trap the device** (ported, both cars, Updates, start and system)  
  When the system version is not the expected one and the system update fails, the comma starts anyway, shows it and stores an error. The stock software tries for ever.  
  Commits ad8da9b3 df76e599. Code `launch_chffrplus.sh:AGNOS_MISMATCH`. Tags agnos20pnw.

- **F407 Motion sensor: fault messages** (ported, both cars, Updates, start and system)  
  The motion sensor runs on core 2 with priority 10. When its interrupt cannot be moved there, the sensor goes on and the log says it. The stock software would end the sensor program. *Note:* The core and the priority are the same upstream. The messages are ours.  
  Commits ba5e30a6 d511a0d1 6a186281 ba148bb6. Code `sensord.py:cloudlog`. Tags agnos20pnw.

- **F412 Processor limits and interrupts for AGNOS 20** (upstream, device, Updates, start and system)  
  The fast cores are capped at 1689 MHz, and the interrupts of the video encoder and the sensors are on core 2. The hardware service goes on when one system thread is missing.  
  Last change 2026-12-19. Commits ba5e30a6 4aae45b4. Code `comma/hardware.py:set_power_save`. Tags agnos20pnw agnos20-audit.

- **F503 AGNOS flash only with a safe way back** (ported, device, Documentation)  
  A document has the tested steps for the change to AGNOS 20 and back to 19.7.  
  Last change 2026-12-20. Commits 0330231e ad8da9b3 df76e599 62861e1b 97cb5087 5ae43293 87f9f3ca 5ad82010 19f8e9a1 cd0b1a05 261f7102. Code `AGNOS20-PORT.md`. Tags agnos20pnw.

#### 2026-12-19

- **F290 Panda USB: found even when the system is slow** (ported, device, Car detection and panda safety)  
  On the new system image the USB entry of the panda can be missing at the start. pandad makes it itself and keeps it, and it logs a missing registration.  
  Commits fec5258a 64c538b5 c81df60f. Code `pandad.py:open_panda_usb_nodes`. Tags agnos20-audit.

- **F355 Old cellular helper script cell.sh** (retired, device, Wi-Fi, LTE and remote access)  
  The script scripts/cell.sh was for the old modem control. *Note:* Removed before the port: it could not work on AGNOS 20, which controls the modem in another way.  
  Commits 99d01c74. Tags agnos20-audit.

- **F409 Panda USB port works at a fast start** (ported, both cars, Updates, start and system)  
  The panda program opens the USB port of the panda itself when the system has not done it yet. Without this the external panda could be missing after the start. *Note:* Important for the Tesla, which has a second panda on USB.  
  Commits fec5258a 64c538b5 c81df60f. Code `pandad.py:chmod`. Tags agnos20-audit.

- **F419 Screen: a slow system service at start does not stop it** (ported, both cars, Updates, start and system)  
  When the system bus or the Wi-Fi service answers late at start, or a Wi-Fi thread fails, the screen program logs it and goes on.  
  Commits ba6fcd29 64c538b5 d200a345 c81df60f. Code `test_wifi_dbus_start_pnw.py`, `wifi_manager.py:_monitor_thread`. Tags agnos20-audit.

#### 2026-12-20

- **F2 Driver monitoring model loads before it gets high priority** (ported, both cars, Driving model and Jetlink)  
  The driver monitoring model loads first and takes its real-time priority after that. The load no longer blocks other programs at the start.  
  Commits 68e82268. Code `dmonitoringmodeld.py:config_realtime_process`. Tags scarab2pnw.

- **F3 Driver monitoring model, newer file of comma** (changed, both cars, Driving model and Jetlink)  
  The model that looks at the driver's face is comma's newer file "Super Leicht 2" from 0.11.3. Our version of the 1.0 port used the file before it. *Note:* Changed: the file of 0.11.3 replaces ours, so alerts can come a little earlier or later than before. Our own time limits stay.  
  Commits 0c409435. Code `dmonitoring_model.onnx:107163fb8f7846310db4e4b1a2354dd9cd19ef707647463225c8049c3b5c2af0`. Tags scarab2pnw.

- **F4 Driver monitoring model: bad output is marked invalid** (ported, both cars, Driving model and Jetlink)  
  If the driver monitoring model gives a value that is not a number, the message is sent as invalid and without driver data. The driver monitoring then cannot act on nonsense.  
  Commits 0c409435 a5000603. Code `dmonitoringmodeld.py:invalid_driverstate_packet`. Tags scarab2pnw.

- **F6 Driving model Scarab** (ported, both cars, Driving model and Jetlink)  
  The car drives with comma's openpilot 1.0 model "Scarab". It sees the road and gives the path and the acceleration 20 times each second. Our file replaces the older model that comes with 0.11.3.  
  Commits 0c409435 a87d665c 012d4bd6 f985fe39 283384b8 99925eef a8052c09 45ffd7a0 b7723ee6. Code `driving_supercombo.onnx:586696c9557db8523c1bf47d21e6dcb6bfd7a6076eab39e550dbaa21cf80840c`. Tags scarab2pnw.

- **F30 Model build one file at a time** (ported, both cars, Driving model and Jetlink)  
  The six model files are compiled one after the other, because the comma 3X has only 4 GB of memory. The build stops with a message if one of the six is missing.  
  Commits f72f5774. Code `modeld/SConscript:SideEffect`. Tags scarab2pnw.

- **F31 Model file check at the start** (ported, both cars, Driving model and Jetlink)  
  When it starts, the model program checks that each part of the "meta" output is there. A wrong model file gives a clear stop and not wrong numbers.  
  Commits 96e2e839. Code `modeld.py:check_meta_slices`. Tags scarab2pnw.

- **F32 Model guard: a bad model frame is never published** (ported, both cars, Driving model and Jetlink)  
  A model output that is not a number is dropped, the model memory is set to zero and the output stays invalid until 20 good frames came. 20 bad frames in 100, 10 separate faults, 100 frames without a steady state or 200 bad frames in total stop the model program with a clear log.  
  Commits 9fbe2ffa 2d4aae9e a5000603 b46b2819 3cbca458 95cb0862 cc1b1557 78159790. Code `modeld/helpers.py:NonFiniteGuard`. Tags scarab2pnw.

- **F33 Model memory swaps only after a good frame** (ported, both cars, Driving model and Jetlink)  
  The model writes its next state to a second buffer. The buffers change places only when the frame was good, so one bad frame cannot poison the next ones. *Note:* Follows comma's later fix e335ebf4cc, which is not in the 0.11.3 base.  
  Commits 0c409435 a5000603. Code `modeld.py:state_pairs`. Tags scarab2pnw.

- **F34 Model messages only after the first good frame** (ported, both cars, Driving model and Jetlink)  
  The model program sends no message before its first good frame, and the camera calibration ignores a camera position that is marked invalid. So a cold start cannot disturb the calibration.  
  Commits b46b2819. Code `modeld.py:publish_fresh`. Tags scarab2pnw.

- **F48 Driving Personality: a button press is not lost** (ported, both cars, Speed control, following and stopping)  
  A press on the distance button no longer jumps back before it is saved. *Note:* From upstream commit 3bf769c86.  
  Commits 51f51673 e308c082. Code `selfdrived.py:LongitudinalPersonality`. Tags personalityflicker2pnw.

- **F53 Lead braking: the model sees it early** (ported, both cars, Speed control, following and stopping)  
  The follow control also uses how the model thinks the lead will brake, down to -4 m/s2. It counts only when it is more careful than the radar value, and only when both see the same car. *Note:* Needs openpilot longitudinal. *Row:* "Disable Model Lead Prediction" (`DisableModelLeadPrediction`, default off).  
  Commits 1be09c98 547dd24d b60c3364 166c5ccd 6a580cb9 e99f5ce9. Code `long_mpc.py:_model_lead_accel`. Tags lead2pnw.

- **F58 Radar fault: openpilot goes on with the camera** (ported, Raven, Speed control, following and stopping)  
  When the car's radar says that it is blocked (snow for example) or has a fault, openpilot goes on with the car ahead that the camera sees. Before, it stopped working until a restart. The box at the lower right says so. The radar is used again after 2 s without a fault. *Note:* No toggle. A CAN error still ends the drive as before. The code is the same for both cars, but only the Raven has a radar that openpilot reads.  
  Commits 6160f0f1 6a89ea96 50666b4b c88ed0e5 8c23962f. Code `radard.py:radar_fallback_reasons`, `selfdrived.py:_radar_fallback_edge`. Tags radarvision2pnw.

- **F73 Stop release waits 0.1 s against a flicker** (ported, both cars, Speed control, following and stopping)  
  At standstill a single frame of go from the plan no longer releases the brakes. The release waits 0.1 s. A stop is never delayed. *Note:* From sunnypilot.  
  Commits 51f51673 e308c082. Code `stop_hold.py:StopHold`. Tags stophold2pnw.

- **F141 Excessive steering check: fewer false stops, and a log line** (changed, both cars, Steering and lane changes)  
  The check that stops openpilot when the car turns much harder than allowed now needs the steering angle to agree with the turn sensor. This stops false alarms from a loose device mount. When the two do not agree, one line goes to the log. *Note:* The check is now the one of the base. The log line is ours.  
  Commits 51f51673 e308c082. Code `selfdrived/helpers.py:excessive_actuation_suppressed`. Tags actuation2pnw.

- **F149 Lane change: a blinker from before engaging does not start one** (ported, both cars, Steering and lane changes)  
  When the blinker is already on, or a hand already pushes the wheel, while openpilot is switched on, this does not start a lane change. A new blinker or a new push is necessary. *Note:* The part for the hand on the wheel comes from openpilot; the part for the blinker is ours.  
  Commits 51f51673 e308c082 77a022cc. Code `desire_helper.py:blinker_predates_active`. Tags lcengage2pnw.

- **F152 Lane keeping message at 40 Hz together with angle steering** (ported, Lightning, Steering and lane changes)  
  In angle mode the lane keeping message goes out just before each steering message, at 40 Hz. So the panda always judges the angle with a fresh shadow curvature.  
  Commits a9e131d5 ff53052e. Code `ford/carcontroller.py:own_lka_frame_wanted`. Tags lkafwd2pnw.

- **F157 Steering limit: Take Control when the truck's steering computer is at its limit** (ported, Lightning, Steering and lane changes)  
  The Ford steering computer reports itself when it can give no more steering. When it does and the truck is really running wide (0.4 m/s2 less than asked for 0.5 s, or 0.1 m from the outer line for 0.3 s), openpilot tells the driver to take control. *Note:* Idea from BluePilot.  
  Commits 7ee696b7 159f1aa9 c966ccd9 0207585d 9b7bf132. Code `steer_limit_pnw.py:SteerLimitPnw`, `card.py:pscmLatCtlLim`. Tags pscmtakecontrol2pnw.

- **F178 Driver monitoring: sleep detection with strict times** (changed, both cars, Driver monitoring)  
  Closed eyes have their own counter. It is always strict, also with the Highway or Relaxed setting. A value that cannot be read counts as asleep. The brake together with open eyes ends the alert. Sleep also stops you from engaging, and after 15 sleep alerts openpilot stays locked until the car is switched off and on. *Note:* The lock after 15 sleep alerts is new and comes from openpilot. So does the rule that a look into a turn is no distraction. *Row:* "Disable Sleep Detection" (`DisableSleepDetection`, default off). *Other settings:* `SleepDetectionStatus`.  
  Commits 08e4c991 28db6c71 c99df518 b804fee7 f0e2c30d 1dd3be74 17df05f0. Code `policy_pnw.py:PnwDriverMonitoring`. Tags dm2pnw sleep2pnw dmturn2pnw dmstop2pnw.

- **F211 Calibration: bad camera poses are not used** (ported, both cars, Maps and location)  
  A camera pose from a lost or wrong model frame does not go into the calibration of the device mount.  
  Commits a5000603 b46b2819. Code `calibrationd.py:sm.valid['cameraOdometry']`. Tags scarab2pnw.

- **F231 Position filter: bad numbers cannot get in** (ported, both cars, Maps and location)  
  The filter that tracks the movement of the car refuses values that are not numbers. If the filter must restart, its output is marked invalid for about 5 s (100 camera messages), so nothing uses the empty state.  
  Commits 9c21acba 4d690669 1c20aeed. Code `locationd.py:RESET_RECOVERY_CAMODO_OBS`, `locationd.py:_validate_sensor_time`. Tags locreset2pnw locodo2pnw.

- **F232 Position filter: camera times are checked** (ported, both cars, Maps and location)  
  A camera message with an impossible time is not used. Before, one such message could move the clock of the filter and block all later input.  
  Commits 1c20aeed. Code `locationd.py:_validate_sensor_time`. Tags locodo2pnw locd2pnw.

- **F253 Ford lane keeping as fallback when openpilot does not steer** (ported, Lightning, Ford F-150 Lightning)  
  With this option, the truck's own lane keeping message passes from the camera to the steering while openpilot does not steer. It is off by default. The row shows what the running drive has. *Row:* "Allow Ford lane keeping as fallback" (`AllowFordLkaFallback`, default off).  
  Last change 2026-12-21. Commits 5d2efb2b 48c79e14 ff53052e e417af9f 2245acd2 9421b045 e180fb24 619189d1 694b6a9c. Code `ford/interface.py:lka_fallback_allowed`. Tags lkafwd2pnw panda2pnw.

- **F255 Lane centering switch: openpilot turns the truck's own mode off reliably** (ported, Lightning, Ford F-150 Lightning)  
  openpilot presses the truck's lane centering button to turn the truck's own steering off. The press is now 0.1 s, once every 1.1 s, and never inside another cruise button press. With openpilot speed control it is not sent.  
  Commits 6bb8aeb0 c9641105 57280b2a. Code `ford/values.py:TJA_PRESS_FRAMES`. Tags cardbc2pnw tjapress2pnw.

- **F258 Speed on the screen is the speed of the truck cluster** (ported, Lightning, Ford F-150 Lightning)  
  openpilot shows the same speed as the truck's own cluster.  
  Commits 6bb8aeb0 c9641105. Code `ford/carstate.py:vEgoCluster`. Tags cardbc2pnw.

- **F259 Stability control active: the right reason** (ported, Lightning, Ford F-150 Lightning)  
  openpilot also sees when the stability control brakes a single wheel. The driver gets the right alert.  
  Commits 6bb8aeb0 c9641105. Code `ford/carstate.py:StabCtlBrkActv`. Tags cardbc2pnw.

- **F264 Truck cluster: stays in standby when openpilot does not steer** (ported, Lightning, Ford F-150 Lightning)  
  When openpilot does not steer, the cluster shows the camera's own state and messages. openpilot's own texts, such as "Cancelled", still win.  
  Commits 66986df2. Code `fordcan.py:tja_status_not_steering`. Tags clusterstock2pnw cardbc2pnw.

- **F270 Raven: no jerk after a gas press above the set speed** (ported, Raven, Tesla Model S (Raven))  
  openpilot sends the car a set speed that fits the wanted acceleration (present speed plus acceleration). Before, it sent 0 or the maximum, which gave a jerk after a gas press. *Note:* Taken from comma (opendbc pull request 3314).  
  Commits 6bb8aeb0. Code `teslacan_legacy.py:ravensetspeed2pnw`. Tags ravensetspeed2pnw cardbc2pnw.

- **F296 Panda: passes the camera's lane keeping message** (ported, Lightning, Car detection and panda safety)  
  The panda forwards the camera's lane keeping message only with the option on, without steering permission, and when openpilot's own message stopped. It holds the forward for 7 camera frames and needs a steering status not older than 150 ms.  
  Commits 5d2efb2b 48c79e14 ff53052e. Code `ford.h:ford_fwd_hook`. Tags lkafwd2pnw.

- **F298 Panda: rate limit for Ford steering messages** (ported, Lightning, Car detection and panda safety)  
  The panda checks how fast the Ford steering command changes, and how many messages come per second, also in angle mode.  
  Commits 5d2efb2b. Code `ford.h:rt_curvature_rate_limit_check`. Tags lmcrate2pnw panda2pnw.

- **F299 Panda: rule for the lane change display message (0x4D6)** (ported, Lightning, Car detection and panda safety)  
  The panda has its own rule for the lane change message. It is allowed only when openpilot asks for it with a safety flag at the start of the drive.  
  Commits 5d2efb2b. Code `ford.h:FORD_LaneChange_Disp`. Tags panda2pnw.

- **F307 Siren when the comma loses power while it drives** (changed, device, Car detection and panda safety)  
  When the supply falls below 6 V or openpilot stops while it steers or drives, the panda sounds its siren at once. It also works in steering-only mode. It stays silent after a normal shutdown. *Note:* Changed in the port: the siren hardware is driven outside the safety timer, so it never delays the safety code, and a siren that openpilot asked for ends after 3 s.  
  Last change 2026-12-27. Commits d1f2d2ab e917cd10 10d6c930 d97de3ae 694b6a9c. Code `board/main.c:siren_enabled`. Tags sirenpowerloss2pnw.

- **F330 Personality text does not flicker** (upstream, both cars, Screen and alerts)  
  The message for a changed following distance is shown once and does not flicker.  
  Commits 51f51673. Code `selfdrived.py:personalityChanged`. Tags personalityflicker2pnw.

- **F351 LTE with a SIM that has only LTE** (ported, both cars, Wi-Fi, LTE and remote access)  
  A small patch of the modem service at start lets it dial when only the LTE data network is registered. Carriers without 2G or 3G voice work with it. If the patch cannot be made, the stock service runs and an error is stored.  
  Commits c57ea806 8f594334 2ce3fb61 836e2682 2a931243 6ccd86df. Code `modem_pnw.py:make_do_searching`. Tags agnos20pnw.

- **F399 Boot errors go to the log** (ported, device, Updates, start and system)  
  Errors that happen before openpilot runs (modem patch, wrong system version) are stored in a file and written to the log at the start.  
  Commits 8f594334 2a931243. Code `manager.py:log_boot_failure_markers`. Tags agnos20pnw.

- **F422 Settings store: a write in the background is not lost** (ported, both cars, Updates, start and system)  
  When two writes come at the same moment, or the writer cannot start, the value is still saved, or an error is in the log. The base can lose such a value silently.  
  Commits 9ddde707 f0b3c666 8f4c654a. Code `params.cc:putNonBlocking`. Tags paramsrace2pnw.

- **F431 Updates: files with a wrong owner are repaired** (ported, both cars, Updates, start and system)  
  Before each check the updater repairs files in the source folder that belong to another user. One such file stopped every update without a word. A repair that fails counts as a failed update, so the update alert comes. When 3 checks in a row need a repair, the log has an error.  
  Commits 120eddb4 f0b3c666 83e7a191 8f4c654a 222ad6d9. Code `updated.py:repair_ownership`. Tags ownerfix2pnw.

- **F432 Updates: large files are checked** (ported, both cars, Updates, start and system)  
  Before an update counts as good, each large file (models, sounds, pictures) is checked by size and hash. An update with only a placeholder for the driving model is refused.  
  Commits 5b6e94a0 6b92b02a e990cd9a 4c1d68bb d3cb9975. Code `updated.py:check_lfs_files`. Tags updlfs2pnw.

- **F434 Updates: message when a ready update was not installed** (ported, device, Updates, start and system)  
  When a ready update is not installed at the start, the start script says why. A local fault is no longer shown as "connect to the internet".  
  Commits f0b3c666 83e7a191 8f4c654a 222ad6d9. Code `launch_chffrplus.sh:overlay_init`. Tags ownerfix2pnw.

- **F436 Updates: the large file tool is found and never asks** (ported, both cars, Updates, start and system)  
  The updater finds git-lfs where AGNOS 20 has it, and it never waits for a password.  
  Commits 95eed237 a43f930f d3cb9975. Code `updated.py:find_git_lfs`. Tags updlfs2pnw.

- **F449 Driver monitoring: sleep records in the event log** (ported, both cars, Logs and measurement)  
  One record each second while the sleep counter runs, so false alerts can be studied. A separate writer with low priority does it.  
  Commits 28db6c71 c99df518. Code `sleeplog_pnw.py:SleepLogger`. Tags sleep2pnw.

- **F487 Replay tool knows our messages** (ported, both cars, Tests and developer tools)  
  The process replay gives our own messages to the programs that need them, so a recorded drive can be played with the new code.  
  Commits 50666b4b fd6f815a. Code `process_replay.py:radarStatePnw`. Tags radarvision2pnw scarab2pnw madsop2pnw.

- **F497 Tests: a bad model frame raises the alert** (ported, both cars, Tests and developer tools)  
  A test proves that an invalid model output stops engaging and is not used.  
  Commits a5000603 b46b2819. Code `test_model_invalid_pnw.py`. Tags scarab2pnw.

#### 2026-12-24

- **F66 Set Speed Assist: reach the set speed in Experimental** (ported, both cars, Speed control, following and stopping)  
  In Experimental the model often stays under the set speed. The assist lifts its acceleration toward the set speed: up to about 1.7 m/s2 in town and 0.65 at 56 mph. It starts at 11 mph, is full at 18 mph, and never lifts while the confidence ball is red, the driver steers, or a lead is near. A curve, a speed cap or the lead still limits it. *Note:* Idea and curve from zoompilot. Upstream 0.11.3 has its own AccelBoost; the port uses our assist and not that one. *Row:* "Disable Speed Assist" (`DisableSetSpeedAssist`, default off).  
  Last change 2026-12-26. Commits 50251292 fb6bb59a 3a3d2607 50b0279c 5acc5902 07f4ce35 b62a5eee 3bef8842 95ec9c79 f71979b5. Code `setspeed_shadow_pnw.py:SetSpeedShadow`. Tags ssaactive2pnw ssaamber2pnw ssashadow2pnw.

- **F123 Gas pedal during a speed limit slowdown keeps your speed** (ported, Raven, Speed limits)  
  Press the gas during a slowdown for a limit, and the car keeps the speed at which you let go until the limit changes. The press must last 0.3 s. *Note:* Needs Auto speed reduce at Police+Limits. *Row:* "Disable Gas Speed Hold" (`DisableGasSpeedHold`, default off).  
  Commits a153f81f 5d056a39. Code `speedadjust_controller.py:_gas_hold`. Tags gashold2pnw.

- **F132 Speed slowdown starts at once** (ported, both cars, Speed limits)  
  With openpilot longitudinal a new slowdown begins at the real speed and not at the higher set speed. Before, the first seconds had no effect.  
  Commits 679c3d13. Code `speedadjust_controller.py:_cap_impl`. Tags capwind2pnw.

- **F239 Brake module refuses to brake: the driver is told** (ported, Lightning, Ford F-150 Lightning)  
  When the truck's brake module refuses or withdraws openpilot's braking, openpilot reports a cruise fault. It works with openpilot speed control only.  
  Commits 771521d7 31efd7e4. Code `ford/carstate.py:AccBrkDeny`. Tags brakefault2pnw.

- **F240 Camera message at a fixed rate** (ported, Lightning, Ford F-150 Lightning)  
  The truck sends one camera message at a changing rate. openpilot now expects it once per second, so there is no false "CAN error".  
  Commits 3624d2cf 31efd7e4. Code `ford/carstate.py:("IPMA_Data", 1)`. Tags ipmarate2pnw.

- **F243 EverDrive box: 131 kWh at a full battery** (ported, Lightning, Ford F-150 Lightning)  
  The kWh number on the screen is 131 at a full charge (95.2 % or more on the truck's raw scale). It is display only. The range calculations use the measured energy, which is about 8.5 % lower.  
  Commits 424128c4. Code `everdrive_status.py:_shown_kwh`. Tags everdrive131pnw.

- **F261 Truck cluster: lane change display** (ported, Lightning, Ford F-150 Lightning)  
  The truck's cluster shows openpilot's lane changes as BlueCruise does, from 20 mph up. The panda permits this message only when the option is on. The row shows if the running panda has it. *Row:* "No Lane Change Display" (`DisableFordLaneChangeDisplay`, default off).  
  Commits a22f86cf d24ea23f ded7ec81 3009efa8 31efd7e4 89092dba 924953c8 73527346 01811d2c. Code `lane_change_ui_pnw.py:LaneChangeUi`. Tags lanechgui2pnw.

- **F263 Truck cluster: no false takeover alarm (checksum)** (ported, Lightning, Ford F-150 Lightning)  
  The checksum of the cluster message now covers the warning that openpilot sends. Before, the cluster could raise a takeover alarm after about 1 s.  
  Commits 9d5a9c2c 31efd7e4. Code `fordcan_pnw.py:HaDsply_No_Cs`. Tags hudchecksum2pnw.

- **F415 Screen drawing: a Wi-Fi search does not slow it** (ported, both cars, Updates, start and system)  
  The screen program no longer receives each signal of a Wi-Fi search, which made short stops of the picture. It reads the list of networks only when the Wi-Fi page is open.  
  Commits 3ad3cedf. Code `test_wifi_scan_signals_pnw.py`, `wifi_manager.py:_monitor_state`. Tags uiprio3pnw.

#### 2026-12-25

- **F7 Jetlink camera frame copy** (ported, Lightning, Driving model and Jetlink)  
  The model program copies each camera frame for the big model in at most 5 ms and never waits for it. A copy that is always too late ends the big model and does not slow the small one.  
  Commits eb6ef99b 6f26db46 4c3a6140 f0bf6ae3 c23de7ec 664b9b87. Code `tap.py:FrameTap`. Tags jltap2pnw.

- **F11 Jetlink library pin** (ported, Lightning, Driving model and Jetlink)  
  The Jetlink library (USB link and client) is part of the source tree as a pinned submodule.  
  Commits da328b07. Code `.gitmodules:jetlink_repo`. Tags jetlink2pnw.

- **F13 Jetlink mark JL on the driving screen** (ported, Lightning, Driving model and Jetlink)  
  A small "JL" at the bottom right shows the state of the big driving model on the external computer: green letters when it runs, a filled green box when it drives, orange when it dropped out, grey without a link. The settings row shows the same state in words. *Note:* The blinking mark for "too slow" and "getting ready" has its own entry.  
  Last change 2026-12-26. Commits 16b51642 44c9ac04 6059e8f8. Code `adapter.py:ui_mark`, `jetlink_mark.py:JetlinkMarkRenderer`. Tags jlmark2pnw.

- **F14 Jetlink practice mode** (ported, Lightning, Driving model and Jetlink)  
  The choice between the two models runs with made-up faults and only writes to the log. The small model drives all the time. *Note:* The practice mode goes away when the branch port0113delta1 is merged. *Row:* "Jetlink: Practice the Switch (Test)" (`JetlinkSwitchTest`, default off).  
  Last change 2026-12-26. Commits 8d4eab3c 414fc232 87f5189b. Code `switch.py:Practice`. Tags jlswitch2pnw.

- **F15 Jetlink processes never stop openpilot** (ported, Lightning, Driving model and Jetlink)  
  The two Jetlink programs start again after a crash. The manager does not wait for them at the end of a drive, and a crash does not block the start of openpilot.  
  Commits da328b07 7d69aeb8. Code `process_config.py:JetlinkProcess`. Tags jetlink2pnw.

- **F17 Jetlink start lock and USB port owner** (ported, Lightning, Driving model and Jetlink)  
  One program holds the USB-C port. It starts only when the car is on and can use Jetlink, no USB panda is connected, ADB is off and the toggle is ON. When it does not start, the settings page says why. The toggle can be changed only in Park or with the car off.  
  Commits da328b07 7d69aeb8 a99d2e5d 664b9b87. Code `adapter.py:start_block`. Tags jetlink2pnw.

- **F18 Jetlink test tools** (ported, device, Driving model and Jetlink)  
  A pretend computer, a replay of recorded links and a tool that measures the time in Park test Jetlink without a car.  
  Last change 2026-12-26. Commits c5b5731c b8438078 989a16a2. Code `loopback.py`. Tags jetlink2pnw jlswitch2pnw.

- **F21 Jetlink: a big driving model on a computer** (ported, Lightning, Driving model and Jetlink)  
  A computer on the comma's USB-C port runs the big driving model at the same time as the small one. With the first toggle its answer is only logged, 5 times a second. It works only in the Lightning, not with a USB panda and not with ADB on. *Note:* A restart of openpilot is needed after a change. When the branch port0113delta1 is merged, one toggle "Disable Jetlink" replaces the three. *Row:* "Jetlink: Log a Big Model (Test)" (`Jetlink`, default off). *Other settings:* `JetlinkSpec` `JetlinkProgress`.  
  Commits da328b07 7d69aeb8 a99d2e5d c5b5731c. Code `shadowd.py:Shadow`. Tags jetlink2pnw.

- **F24 Jetlink: BIG MODEL LOST, sign and tone** (ported, Lightning, Driving model and Jetlink)  
  When the big model stops while it drives, "BIG MODEL LOST / Small model drives" shows for 4 s with a flashing orange border, and a short falling two tone sound plays, once for each loss. A break of more than 10 frames counts as a loss. An openpilot alert always goes first: the tone never plays over an alert sound and not more than 3 s late.  
  Last change 2026-12-26. Commits 67626306 a1d3669c 414fc232 7c46b53e a9cfe296 87f5189b. Code `jetlink_lost.py:JetlinkLostRenderer`, `soundd.py:LOST_FILE`. Tags jlswitch2pnw.

- **F25 Jetlink: the big model drives** (ported, Lightning, Driving model and Jetlink)  
  The big model sets the curvature, the acceleration and the first 10 points of the path. It starts after 40 good frames (2 s). An answer that is not there 46 ms after the frame is replaced by the last one, for at most 4 frames in a row or 80 frames in 10 s, then the small model drives again. *Note:* When the branch port0113delta1 is merged, a late answer is judged by its age (own entry). *Row:* "Jetlink: Big Model Drives (Test)" (`JetlinkDrive`, default off).  
  Last change 2026-12-26. Commits 8d4eab3c 414fc232 7c46b53e 374f644e 84b50fa0 149581d9 b39a3c15 0de99f61 b57e6935 00df808d 94ce2960 1c1b0ad7 d228fd07 adf1218c 1c418e07 09ce895e. Code `switch.py:ModeldSwitch`. Tags jlswitch2pnw.

- **F26 Jetlink: the comma takes no power from the computer** (ported, Lightning, Driving model and Jetlink)  
  While Jetlink runs, the current that the comma draws from the computer's USB port is set to 0. The battery of the laptop then lasts longer and the port does not switch off.  
  Commits da328b07 7d69aeb8 664b9b87. Code `adapter.py:DRAW_CUT`. Tags jetlink2pnw.

- **F52 Gap setting: the truck's gap button sets the following distance** (ported, Lightning, Speed control, following and stopping)  
  With Alpha Long openpilot reads the truck's own gap setting (one to four bars) from the camera and keeps that time to the lead: 1.25, 1.25, 1.60 or 2.10 s, plus 6 m. Setting 1 goes slowly to 1.15 s behind a calm car. A new setting comes in at 0.2 s per second. If the setting is not known for 5 s, the truck uses 1.60 s, or 2.10 s when four bars was the last one, and tells the driver. *Note:* The truck keeps its own bars in the cluster. A lost setting never makes the gap shorter. *Other settings:* `FordLatStatus`.  
  Last change 2026-12-26. Commits ac24eaed c941f828 01200e04 2cee6187 3cbc334e 7e42aea5 f92acc1e a2f606ae fab003e0 57a654c0 3099394a. Code `lib/pnw_vehicle.py:truck_gap_t_follow`, `ford/carstate.py:_read_gap_setting`. Tags fordgap2pnw.

- **F318 Gap text: the screen names the truck's own following gap** (ported, Lightning, Screen and alerts)  
  With openpilot speed control on the Lightning, the gap button of the truck shows "Gap 1 of 4" to "Gap 4 of 4" on the screen. If the setting cannot be read, the screen says so and which gap is used. *Note:* The gap itself is part of the speed control features.  
  Last change 2026-12-26. Commits ac24eaed 01200e04 3cbc334e 7e42aea5 f92acc1e. Code `selfdrived.py:_truck_gap_alert_step`. Tags fordgap2pnw.

- **F417 Screen drawing: in step with the camera** (ported, device, Updates, start and system)  
  Each drawing ends about 32 ms after a camera frame. So the screen and the driving model do not use the graphics chip at the same moment.  
  Commits 1ded57e0 2c9b0d9f. Code `camera_phase.py:CameraPhase`. Tags uiphase2pnw.

#### 2026-12-26

- **F8 Jetlink confidence ball** (ported, Lightning, Driving model and Jetlink)  
  While the big model drives, the confidence ball shows the confidence of the big model and is a little bigger. The Set Speed Assist follows the confidence of the model that sets the speed. A missing value always counts as low confidence.  
  Commits 78c1f7dc c5322ddc e4ac94d9 c9f85ff2. Code `shadowd.py:confidence`. Tags jlball2pnw.

- **F9 Jetlink early frame hand-over** (ported, Lightning, Driving model and Jetlink)  
  The frame goes to the computer about 22 to 30 ms after the camera, before the small model has finished. So the answer of the big model can come in time for the same frame. A small tool measures this in Park.  
  Commits 84b50fa0 b39a3c15 0de99f61. Code `early.py:Early`. Tags jlswitch2pnw.

- **F10 Jetlink gives up after repeated losses** (ported, Lightning, Driving model and Jetlink)  
  After 5 losses in 5 minutes the small model drives for 10 minutes, and there are at most 2 new tries in a drive. A stop in Park starts the count again, and changes made in Park do not count.  
  Commits 84b50fa0 b39a3c15 d7535bba 09ce895e. Code `switch.py:MINUTE`. Tags jlswitch2pnw.

- **F16 Jetlink safety limits and soft change between the models** (ported, Lightning, Driving model and Jetlink)  
  The big model may not differ from the small one by more than 0.5 m/s2 in a turn, 0.3 m/s2 of gas and 1.5 m/s2 of brake. A change takes 0.5 s and has a jerk limit of 3 m/s3. When the small model brakes harder than 1 m/s2 or wants to stop, the harder of the two wins. In a turn above 1.0 m/s2, with the turn signal on or in a lane change the small model drives.  
  Commits 84b50fa0 b39a3c15 0de99f61 b57e6935 2e2ac45e. Code `switch.py:RAIL_LAT`. Tags jlswitch2pnw.

- **F20 Jetlink uses its own processor core** (ported, Lightning, Driving model and Jetlink)  
  The program that talks to the computer runs on core 5, away from the model, the camera and the 100 Hz car loop. If that core is off, it uses a slow core and tries again.  
  Commits 19c77d39 09ce895e. Code `shadowd.py:take_core`. Tags jlswitch2pnw.

- **F27 Jetlink: the small model starts the car from a standstill** (ported, Lightning, Driving model and Jetlink)  
  At a standstill the big model is sometimes too careful to start. When it says stop for 5 answers in a row without braking, and the small model says go, the small model starts the car. A big model that brakes is obeyed at once. Above about 2 m/s the big model takes over again.  
  Commits e8b12b8a a9318d04 b1fd33c6 4e57bb79 5a063914 886fa934 90eb9b72 3fca9500 306045e7 02ffa7bd 91c31078. Code `switch.py:START_GO`. Tags jlswitch2pnw.

- **F38 Auto start behind a car that only the camera sees** (ported, Lightning, Speed control, following and stopping)  
  The comma camera can start the truck too: the lead stood within 14 m for 1 s, is 1 m further, and drives faster than 0.5 m/s. Only a lead in our lane counts. When Ford sees a car within 17 m, that car must move away too.  
  Last change 2026-12-27. Commits 142068c8 1d8016df f9568c81 310e8d2d d6578f2e. Code `autostart_pnw.py:CAM_V`. Tags autostartcam2pnw.

- **F40 Auto start from a stop** (ported, Lightning, Speed control, following and stopping)  
  The truck starts by itself from a stop: when the model's path opens, for example at a green light (from under 20 m to 30 m or more), or when the car ahead moves 1 m further. Ford's own lead object or the comma camera sees the car ahead. The car code reads Ford's object from the truck's camera: only a vehicle at most 1.5 m to the side counts, and a near object that is not a vehicle (within 14 m) stops a start. A start gets at least 0.6 m/s2 and ends at 1.3 m/s or after 4 s. Brake, gas, model braking or a closed path end it at once. *Note:* Needs Alpha Long and Experimental. It does not look at the colour of the light, so the driver must watch. *Row:* "Disable Auto Start" (`DisableAutoStart`, default off).  
  Commits 9bd24d8f 36dd5523 465cbb78 e98a3d5d 7a3d38a0 d2afc3f8 ff774dc9 3d860abc b840d315 0c62e070 00f9dff0 c59d593e 799105e6 8acc7d48 5b72bbbe 87cd781b. Code `autostart_pnw.py:AutoStart`, `ford/carstate.py:_read_lead_object`. Tags autostart2pnw.

- **F65 Set Speed Assist looks at the confidence of the model that drives** (ported, both cars, Speed control, following and stopping)  
  When the big model on another computer sets the speed, the assist uses the confidence of that model. A lost or bad message counts as the careful case: no lift.  
  Commits 78c1f7dc c5322ddc e4ac94d9 c9f85ff2. Code `plannerd.py:customReserved6`. Tags jlball2pnw.

- **F67 Smoother speed control: no pulsing of the motor** (ported, Lightning, Speed control, following and stopping)  
  The P part of the speed loop is smoothed over 0.5 s, so noise of the wheel speed does not reach the motor. When the truck asks for more than 0.5 m/s2 of braking, it acts at once as before. *Note:* Needs Alpha Long. *Row:* "Disable Smoother Speed Control" (`DisableSmoothSpeedControl`, default off).  
  Commits bb349aea a10a8833 f45b8485. Code `longcontrol.py:SMOOTH_P_TAU`. Tags wheelnoise2pnw.

- **F237 Brake lights: no flashing when the motor alone can slow the truck** (ported, Lightning, Ford F-150 Lightning)  
  openpilot set the brake bit for almost every small slowdown, so the brake lights flashed. Now the bit comes only for a request below -0.5 m/s2, or when the motor cannot brake enough by itself (threshold at most -0.43 m/s2). Below 2 m/s the old rule applies, and from 5 m/s the new one is fully active. It works with openpilot speed control only. *Note:* It started as an opt-in test and was made the default on the same day. *Row:* "Disable Smoother Brake Lights" (`DisableFordSmootherBrakeLights`, default off).  
  Commits ae536e3b e3e6923a 97474314 5c70b404 188ab03d 685403c1 a0918e6a 62a8f5fb 2364ccf7 b3e853b2 56425fad e805829f e302402f 3f92e90a. Code `ford/carcontroller.py:motor_first_brake_bit`. Tags brakelamp2pnw brakelampdefault2pnw.

- **F238 Brake lights: stock rule with a full or cold battery** (ported, Lightning, Ford F-150 Lightning)  
  A full or cold battery cannot take motor braking. Above 95 % charge (until 93 %) or below 8 C (until 10 C), the stock brake rule applies. It also applies when the battery message is older than 5 s.  
  Commits 4e7e6cd5 260bdb71 ce318e28 a0918e6a f8f58b3a 8df7bf13 06139b23 79f24499. Code `ford/carstate.py:_read_batt_limit`. Tags brakelamplimits2pnw.

- **F315 Dialogs close when you start to drive** (ported, both cars, Screen and alerts)  
  A question, keyboard or QR code that is still open closes as "Cancel" when the car leaves Park, moves, or openpilot starts. So it cannot cover the driving view and its alerts.  
  Commits 84b50fa0. Code `ui/layouts/main.py:_close_dialog_at_driving`. Tags jlswitch2pnw.

- **F370 Files that connect asks for go over a preferred Wi-Fi only** (ported, both cars, Uploads and recording)  
  A file that you ask for in the connect app waits for a preferred Wi-Fi. A running one stops when that network is lost. The log says once that it waits.  
  Commits a27bc7d3 e5037a7e 2970eb57 19ee1861 bc834b9b 943a410b. Code `athenad.py:note_hold`. Tags uploadpref2pnw.

- **F377 Recorder does not crash at a very short video** (ported, both cars, Uploads and recording)  
  A video that closes before its first picture no longer crashes the recorder.  
  Commits c292141e. Code `video_writer.cc:header_written`. Tags loggerdtrailer2pnw.

- **F381 Uploads give way to the driving programs** (ported, device, Uploads and recording)  
  The uploader runs with the lowest priority (nice 19) and looks at the network again after 5 to 10 s when parked.  
  Commits fcd48160 09ce895e a27bc7d3. Code `uploader.py:nice`. Tags jlswitch2pnw uploadpref2pnw.

- **F384 Uploads only over a preferred Wi-Fi** (ported, both cars, Uploads and recording)  
  Drive files go only over a Wi-Fi in your list of preferred networks, driving or parked. After a change of the network the comma waits 90 s. A file that is being sent stops within about 1 s when the network is lost. *Note:* Owner rule of 2026-12-26. *Other settings:* `OnPriorityNetwork`.  
  Commits a27bc7d3 e5037a7e 2970eb57 19ee1861 bc834b9b 943a410b. Code `uploader.py:UploadLink`. Tags uploadpref2pnw.

#### 2026-12-27

- **F12 Jetlink mark blinks: too slow or getting ready** (pending, Lightning, Driving model and Jetlink)  
  Orange and blinking: the computer answers but too late too often (10 % of the last 200 frames). Green and blinking: the big model gets ready. Steady orange: something is wrong. The mark blinks once per second and never while the big model drives.  
  Commits a10388d1 f47b1c33 3a735f62. Tags jlblink2pnw jlblink3pnw.

- **F19 Jetlink toggle: one row "Disable Jetlink"** (pending, Lightning, Driving model and Jetlink)  
  One opt-out toggle replaces the three test toggles. When it is OFF and a computer is on the USB-C port, the big model drives as soon as it is ready. A damaged setting counts as disabled. The practice mode is gone, and "BIG MODEL LOST" comes only when the big model really drove. *Note:* Until the branch is merged the port has the three opt-in toggles. *Row:* "Disable Jetlink" (`DisableJetlink`, default off).  
  Commits bdbf3ae6 ddd56c96 1ec0b6c4. Tags jltoggle2pnw.

- **F22 Jetlink: a computer that is plugged in late is used at once** (pending, Lightning, Driving model and Jetlink)  
  A cable that is connected minutes after the start is found within about 1 s and is not shown as a fault. Before, the mark could stay orange for up to 60 s.  
  Commits 3a735f62. Tags jlblink3pnw.

- **F23 Jetlink: a late answer is judged by its age** (pending, Lightning, Driving model and Jetlink)  
  An answer that is late but at most 4 frames old is still used, also when many in a row are late. In a replay of 66 minutes the big model drove 75.8 % of the time, before 68.8 %.  
  Commits 9bb6aeaf. Tags jlkeep2pnw.

- **F28 Jetlink: Windows finds its USB driver by itself** (pending, Lightning, Driving model and Jetlink)  
  The comma tells Windows which USB driver to use. No extra driver tool and no administrator rights are needed on the computer.  
  Commits 418b9e7b. Tags jetlink.

- **F39 Auto start behind a car that rolled on and never stood** (pending, Lightning, Speed control, following and stopping)  
  The truck also starts when the car ahead was slow but never fully stood. The same car must have been within 14 m, be 1.5 m further, drive 1 m/s or more, and the path must be open for 30 m. *Note:* In the old fork since 2026-12-27, after the merge point. In a replay of old drives it gave 21 starts in place of 18, with no false one.  
  Commits 4b298344 35c7f69c. Tags autoroll2pnw.

- **F56 Radar and camera lead: no bad numbers from the model** (ported, both cars, Speed control, following and stopping)  
  A lead with NaN or infinite values is dropped before it reaches any filter. After 0.5 s of bad values the filter starts again, and a long bad time is logged as an error. The lead message is marked invalid while the car's own speed is not a number.  
  Commits a14e150f 1dbb18b7 d2da6dd8 c2278806 9e057355. Code `radard.py:model_lead_ok`. Tags reviewfix2pnw.

- **F70 Speed plan starts from the real motion with the car's own cruise** (upstream, both cars, Speed control, following and stopping)  
  With the stock cruise control of the car, openpilot's own plan starts at the measured speed and acceleration in every step. The plan is only used for alerts and logs then. *Note:* Behavior of 0.11.3 that we took over. Logged plan values differ from the old fork with stock cruise; the car does not drive differently. There is no own commit.  
  No own commit in 3devpnw. Code `longitudinal_planner.py:LongitudinalPlanner`. Tags port0113.

- **F72 Stop closer behind a standing car** (pending, Lightning, Speed control, following and stopping)  
  The truck stops nearer to a standing car, by its gap setting: about 9 ft with one bar and 13 ft with two bars. Three and four bars stay as they are. The toggle switches back to the longer distance. *Note:* In the old fork since 2026-12-27, after the merge point. The toggle does not exist yet in the tested port build. Alpha Long and Experimental only. In a simulation the stop was at about 12 ft with one bar. *Row:* "Keep Very Safe Distance Behind Cars" (`KeepSafeStopDistance`, default off).  
  Commits c5f63ee4 e9712045. Tags stopnear2pnw.

- **F79 Curve slowdown of openpilot 0.11.3 is off for our two cars** (changed, both cars, Curves)  
  Upstream 0.11.3 can slow Experimental by up to 0.5 m/s2 more in curves of 2.8 m/s2 or more. The Lightning and the Model S have their own curve speeds from road tests, so it is off for them. All other cars keep it. *Note:* New in the port, so there is no commit of the old fork.  
  No own commit in 3devpnw. Code `lib/pnw_vehicle.py:own_curve_speed`. Tags port0113.

- **F135 Angle steering: full lock never goes to the wrong side** (ported, Lightning, Steering and lane changes)  
  A path angle above the range of the message wrapped around and went out to the other side. The value now stops at 0.5 rad on both sides. *Note:* The port has the same fix (its own commit e225790a). In the replay of 497 truck segments only 15 messages differ from 3devpnw, and those are the wrong-side messages.  
  Commits fd3d6fed c0040467. Code `lateral_angle_pnw.py:FORD_DBC_PATH_ANGLE_MAX = 0.5`. Tags pathwrap2pnw.

- **F146 Invalid numbers never reach the steering** (changed, both cars, Steering and lane changes)  
  A steering or gas command that is not a number is replaced by a safe value and logged, on both cars. Before, it could become full lock or stop the car program. *Note:* New in the port (opendbc commit 98f8dd27).  
  No own commit in 3devpnw. Code `ford/carcontroller.py:_finite`.

- **F269 Raven: a brake pedal signal without a valid value ends control** (changed, Raven, Tesla Model S (Raven))  
  When the brake status is neither "released" nor "applied", openpilot ends speed control and steering and logs it. The panda does the same. *Note:* New in the port (commits 98f8dd27 and 3d36138e). In 3devpnw such a value counted as "not braking".  
  No own commit in 3devpnw. Code `tesla/carstate.py:brake_fault`.

- **F285 Ford: checksums of the car messages are checked** (upstream, Lightning, Car detection and panda safety)  
  openpilot checks the checksum of the Ford messages that it reads. *Note:* Comes with the new base (xnor-dev 0.11.3), not from a commit of our own. 3devpnw did not have it.  
  No own commit in 3devpnw. Code `fordcan.py:ford_checksum`.

- **F286 Leaving openpilot in steering-only mode keeps the steering permission** (ported, both cars, Car detection and panda safety)  
  When pandad ends while openpilot steers only, the panda keeps its safety mode. Before, the steering dropped at once. *Note:* Found in the port (commit d05c795c8) and put back into 3devpnw. The commit has five more small fixes that belong to other parts.  
  Commits a3d61369. Code `pandad.cc:!engaged && !engaged_mads`. Tags reviewfix2pnw.

- **F291 Panda with other firmware is refused and flashed** (changed, device, Car detection and panda safety)  
  When the panda's status message has another size than openpilot expects, openpilot does not use it. After 10 wrong answers (1 s) pandad stops, connects again and flashes the right firmware. *Note:* New in the port (commit 367eadc68). 3devpnw only reported the mismatch.  
  No own commit in 3devpnw. Code `pandad/panda.cc:health_packet_mismatch`.

- **F292 Panda: angle mode needs a clean message** (changed, Lightning, Car detection and panda safety)  
  The wider limits of angle steering apply only when the curvature in the message is 0 and the last one was 0. A refused lane keeping message cannot switch angle mode on. *Note:* New in the port (opendbc commits e225790a, 9a13a8f1).  
  No own commit in 3devpnw. Code `ford.h:ford_lateral_cmd_checks`.

- **F293 Panda: limit on sideways acceleration for Ford curvature steering** (upstream, Lightning, Car detection and panda safety)  
  In curvature mode the panda also limits the sideways acceleration and how fast it changes (about 3.6 m/s2 and 3.6 m/s3). *Note:* Comes with the new base (xnor-dev 0.11.3), not from a commit of our own. 3devpnw did not have it. Angle steering has its own limits.  
  No own commit in 3devpnw. Code `lateral.h:steer_curvature_cmd_checks`.

- **F294 Panda: memory protection also covers the steering permission** (changed, device, Car detection and panda safety)  
  The panda keeps a protected second copy of its safety values. The permission for steering-only mode is now in this copy too. *Note:* New in the port (panda commit 0e891146). The protection itself comes from comma.  
  No own commit in 3devpnw. Code `stm32h7/llmpu.h:mpu_safety_copy`.

- **F295 Panda: one rule for refused Ford steering messages** (changed, Lightning, Car detection and panda safety)  
  A steering message that the panda refuses does not move its reference value any more. After missed messages up to 3 steps are allowed at once, and a reference older than 750 ms is dropped. The old 3 s reset was removed. *Note:* New in the port (opendbc commits e225790a, 3d36138e, 9a13a8f1).  
  No own commit in 3devpnw. Code `ford.h:ford_expire_references`.

- **F300 Panda: safety values are kept twice** (upstream, both cars, Car detection and panda safety)  
  The panda keeps two copies of its safety values and compares them. When they differ, it reports a fault. *Note:* Comes with the new base (xnor-dev 0.11.3), not from a commit of our own. 3devpnw did not have it.  
  No own commit in 3devpnw. Code `board/main.c:safety_redundancy_fault`.

- **F302 Panda: siren never delays the safety code** (changed, device, Car detection and panda safety)  
  A stuck siren chip can no longer hold up the safety timer. Waiting is limited to 20 microseconds, and a stuck part is reported as a fault. *Note:* New in the port (panda commits 0e891146, 1032c4da, 9f3fd264).  
  No own commit in 3devpnw. Code `fake_siren.h:fake_i2c_siren_update`.

- **F303 Panda: speed that does not agree ends the steering (Ford)** (changed, Lightning, Car detection and panda safety)  
  The panda compares two speed messages of the truck. When they do not agree, speed control and steering both end. Before, steering-only mode went on. *Note:* New in the port (opendbc commit 98f8dd27).  
  No own commit in 3devpnw. Code `safety/tests/test_ford.py:test_mads_speed_mismatch_drops_lateral`.

- **F322 Home screen: button with the driving mode** (ported, both cars, Screen and alerts)  
  The home screen shows "CHILL MODE ON" or "EXPERIMENTAL MODE ON". A tap opens the settings. *Note:* openpilot removed this button; the port keeps it.  
  Kept by the port to 0.11.3 itself; there is no own commit in the list. No own commit in 3devpnw. Code `exp_mode_button.py:ExperimentalModeButton`. Tags port0113.

- **F329 Path colour shows Experimental or Chill** (ported, both cars, Screen and alerts)  
  The driving path has different colours in Experimental and in Chill, and it is grey in Chill while the planner allows no gas. *Note:* openpilot now has only one colour rule; the port keeps the old one.  
  Kept by the port to 0.11.3 itself; there is no own commit in the list. No own commit in 3devpnw. Code `ui/onroad/model_renderer.py:NO_THROTTLE_COLORS`. Tags port0113.

- **F333 Settings rows of openpilot that stay as they are** (upstream, both cars, Screen and alerts)  
  The Toggles, Device, Software, Network and Developer pages also have the rows of openpilot itself: pairing, calibration reset, restart, language, updates, network and developer functions. They work as in the base software. All buttons that restart something are locked while openpilot steers. *Note:* New from openpilot: Lateral Maneuver Mode. New name: Cabin Camera (before Driver Camera). "initial max speed" is only on the small screen of the comma 4. *Rows:* "Enable openpilot" (`OpenpilotEnabledToggle`, default on), "Disengage on Accelerator Pedal" (`DisengageOnAccelerator`, default off), "Enable Lane Departure Warnings" (`IsLdwEnabled`, default off), "Always-On Driver Monitoring" (`AlwaysOnDM`, default off), "Use Metric System" (`IsMetric`, default off), "Enable ADB" (`AdbEnabled`, default off), "Enable SSH" (`SshEnabled`, default off), "SSH Keys" (`GithubUsername`, default empty), "Joystick Debug Mode" (`JoystickDebugMode`, default off), "Longitudinal Maneuver Mode" (`LongitudinalManeuverMode`, default off), "Lateral Maneuver Mode" (`LateralManeuverMode`, default off), "UI Debug Mode" (`ShowDebugInfo`, default off), "Pair Device" (button), "Reset Calibration" (button), "Reboot" (button), "Power Off" (button), "Dongle ID" (text), "Serial" (text), "Cabin Camera" (button), "Review Training Guide" (button), "Regulatory" (button), "Change Language" (`LanguageSetting`, default en).  
  Date of the port; these rows are not our own. No own commit in 3devpnw. Code `toggles.py:OpenpilotEnabledToggle`. Tags port0113.

- **F334 Settings rows of the small screen (comma 4)** (upstream, device, Screen and alerts)  
  A comma 4 has other settings pages with these rows. They come from openpilot. Our own rows (Toggles page) are not on the small screen. *Note:* Our device is a comma 3X, which does not use these pages. *Rows:* the 41 rows of the small screen are in the [table](#all-settings-rows).  
  Date of the port; these rows are not our own. No own commit in 3devpnw. Code `driving.py:ExperimentalMode`.

- **F337 Audio feedback with a button** (dropped, both cars, Sound)  
  A button press recorded a short spoken message in the drive log. This was a function of openpilot, not our own. *Note:* openpilot 0.11.3 removed it. *Other settings:* `RecordAudioFeedback`.  
  Date of the port. No own commit in 3devpnw. Tags port0113.

- **F392 Uploads: small fixes of December 2026** (ported, device, Uploads and recording)  
  A review found small faults in the uploader, for example in its messages. They are fixed. *Note:* The commit also has small fixes for steering and alerts.  
  Commits a3d61369. Code `uploader.py:_pnw_log_note`. Tags reviewfix2pnw.

- **F402 Fixes from the port review: small faults in the control programs** (ported, both cars, Updates, start and system)  
  A dead updater or Wi-Fi program does not end a drive any more. A tick without signals ends a curve slowdown cleanly. A zero steering value cannot crash the alert logic. A failed switch read in lane centering or the uploader is logged once.  
  Commits a3d61369. Code `ces_pnw.py:note_fail`. Tags reviewfix2pnw.

- **F414 Restart, power off and install buttons are locked while openpilot steers** (changed, both cars, Updates, start and system)  
  Nothing on the screen can restart, update, uninstall or switch off the device while openpilot controls the car, also when only the steering is on, and also not the alert "Reboot and Update". A refused restart is in the log. If the driving software went silent, the lock ends after 15 s. *Note:* On 0.11.3 the buttons are grey and ask again at the tap; before they were hidden.  
  Commits f662d299 0bc8d9a2 0dd9a22c. Code `in_control.py:in_control`, `ui_state.py:may_restart`. Tags reviewfix2pnw.

- **F435 Updates: only the wanted version is staged and built once** (ported, both cars, Updates, start and system)  
  Only the newest version of the chosen branch stays ready. The same version is not built again at each check.  
  Commits ee295ff8. Code `updated.py:staged`. Tags updater2pnw.

- **F451 Ford steering failures are always logged** (changed, Lightning, Logs and measurement)  
  Each fallback in the Ford steering code now writes the full error. First a neutral steering message goes out, then the simpler method takes over. *Note:* New in the port (opendbc commits 98f8dd27 and 3d36138e).  
  No own commit in 3devpnw. Code `ford/carcontroller.py:_log_failure`.

- **F458 Own message for values of the car (carStatePnw)** (changed, both cars, Logs and measurement)  
  The values that comma's car message does not have go out in our own message: cluster unit, sign speed limit, Tesla Autopilot state, steering limit and Ford's object ahead. It is sent on every car. *Note:* Changed in the port: cluster unit, sign limit and Autopilot state were fields of comma's carState before. Tools that read new logs must read carStatePnw.  
  The message itself is new in the port. The commit named is the same idea for other messages. Commits f71061a5. Code `card.py:_send_car_state_pnw`.

- **F488 Safety tests: every line and every changed line checked** (changed, device, Tests and developer tools)  
  The safety code of the port has 100 % line coverage. A tool changed the code in 2142 places, and the tests found each change. *Note:* Reached in the port (opendbc commit 5740cb3a).  
  No own commit in 3devpnw. Code `mutation.py:`.

- **F489 Safety tests: steering-only mode on each supported car** (changed, device, Tests and developer tools)  
  A shared set of tests checks the steering-only mode of the Ford and the Raven, and that every other car refuses it. *Note:* The tests grew with the steering-only commits; the refuse tests and this shared file belong to the port.  
  No own commit in 3devpnw. Code `mads_common.py:MadsLateralOnBrakeTestBase`.

- **F493 Test: panda sign of life for steering** (changed, device, Tests and developer tools)  
  A test in the panda code checks the second watchdog and the siren rules. *Note:* New in the port.  
  No own commit in 3devpnw. Code `test_heartbeat_pnw.py:`.

- **F494 Tests added by the port** (ported, both cars, Tests and developer tools)  
  New tests for the change to 0.11.3: all message and setting names exist, old settings stay, driver monitoring alerts, restart locks, the lane change pause and the forced slowdown.  
  Made in the port itself; there is no commit in the list. No own commit in 3devpnw. Code `test_schema_names_control_pnw.py`. Tags port0113.

## View 2: by group

The same entries, by group and then by name.

### Driving model and Jetlink

- <a id="f1"></a>**F1 Big model of comma for an external graphics card, not used** (dropped, device)  
  comma's 1.7 GB model for an external graphics card was kept out of the download and out of the release. Here the big model runs on a computer through Jetlink instead. *Note:* Not needed any more: the file is not in this version at all, and the code for that card stays off (chestnut_compiled is False).  
  2026-07-09 to 2026-07-20. Commits 376f0851 f0e467da 7e49a4f5. Tags lfs.

- <a id="f2"></a>**F2 Driver monitoring model loads before it gets high priority** (ported, both cars)  
  The driver monitoring model loads first and takes its real-time priority after that. The load no longer blocks other programs at the start.  
  2026-12-20. Commits 68e82268. Code `dmonitoringmodeld.py:config_realtime_process`. Tags scarab2pnw.

- <a id="f3"></a>**F3 Driver monitoring model, newer file of comma** (changed, both cars)  
  The model that looks at the driver's face is comma's newer file "Super Leicht 2" from 0.11.3. Our version of the 1.0 port used the file before it. *Note:* Changed: the file of 0.11.3 replaces ours, so alerts can come a little earlier or later than before. Our own time limits stay.  
  2026-12-20. Commits 0c409435. Code `dmonitoring_model.onnx:107163fb8f7846310db4e4b1a2354dd9cd19ef707647463225c8049c3b5c2af0`. Tags scarab2pnw.

- <a id="f4"></a>**F4 Driver monitoring model: bad output is marked invalid** (ported, both cars)  
  If the driver monitoring model gives a value that is not a number, the message is sent as invalid and without driver data. The driver monitoring then cannot act on nonsense.  
  2026-12-20. Commits 0c409435 a5000603. Code `dmonitoringmodeld.py:invalid_driverstate_packet`. Tags scarab2pnw.

- <a id="f5"></a>**F5 Driving model lebowski (older model)** (retired, both cars)  
  The model that drove from July to December 2026, copied from comma's development version together with its runtime. Scarab took its place. *Note:* Replaced by Scarab on 2026-12-20, before the port. *Other settings:* `UsbGpuPresent` `UsbGpuCompiled`.  
  2026-07-08. Commits 40cd9cb6 772c02cc 0872ccd8 7aeae76b 09fcf8cf f3889803. Tags lebowski2pnw.

- <a id="f6"></a>**F6 Driving model Scarab** (ported, both cars)  
  The car drives with comma's openpilot 1.0 model "Scarab". It sees the road and gives the path and the acceleration 20 times each second. Our file replaces the older model that comes with 0.11.3.  
  2026-12-20. Commits 0c409435 a87d665c 012d4bd6 f985fe39 283384b8 99925eef a8052c09 45ffd7a0 b7723ee6. Code `driving_supercombo.onnx:586696c9557db8523c1bf47d21e6dcb6bfd7a6076eab39e550dbaa21cf80840c`. Tags scarab2pnw.

- <a id="f7"></a>**F7 Jetlink camera frame copy** (ported, Lightning)  
  The model program copies each camera frame for the big model in at most 5 ms and never waits for it. A copy that is always too late ends the big model and does not slow the small one.  
  2026-12-25. Commits eb6ef99b 6f26db46 4c3a6140 f0bf6ae3 c23de7ec 664b9b87. Code `tap.py:FrameTap`. Tags jltap2pnw.

- <a id="f8"></a>**F8 Jetlink confidence ball** (ported, Lightning)  
  While the big model drives, the confidence ball shows the confidence of the big model and is a little bigger. The Set Speed Assist follows the confidence of the model that sets the speed. A missing value always counts as low confidence.  
  2026-12-26. Commits 78c1f7dc c5322ddc e4ac94d9 c9f85ff2. Code `shadowd.py:confidence`. Tags jlball2pnw.

- <a id="f9"></a>**F9 Jetlink early frame hand-over** (ported, Lightning)  
  The frame goes to the computer about 22 to 30 ms after the camera, before the small model has finished. So the answer of the big model can come in time for the same frame. A small tool measures this in Park.  
  2026-12-26. Commits 84b50fa0 b39a3c15 0de99f61. Code `early.py:Early`. Tags jlswitch2pnw.

- <a id="f10"></a>**F10 Jetlink gives up after repeated losses** (ported, Lightning)  
  After 5 losses in 5 minutes the small model drives for 10 minutes, and there are at most 2 new tries in a drive. A stop in Park starts the count again, and changes made in Park do not count.  
  2026-12-26. Commits 84b50fa0 b39a3c15 d7535bba 09ce895e. Code `switch.py:MINUTE`. Tags jlswitch2pnw.

- <a id="f11"></a>**F11 Jetlink library pin** (ported, Lightning)  
  The Jetlink library (USB link and client) is part of the source tree as a pinned submodule.  
  2026-12-25. Commits da328b07. Code `.gitmodules:jetlink_repo`. Tags jetlink2pnw.

- <a id="f12"></a>**F12 Jetlink mark blinks: too slow or getting ready** (pending, Lightning)  
  Orange and blinking: the computer answers but too late too often (10 % of the last 200 frames). Green and blinking: the big model gets ready. Steady orange: something is wrong. The mark blinks once per second and never while the big model drives.  
  2026-12-27. Commits a10388d1 f47b1c33 3a735f62. Tags jlblink2pnw jlblink3pnw.

- <a id="f13"></a>**F13 Jetlink mark JL on the driving screen** (ported, Lightning)  
  A small "JL" at the bottom right shows the state of the big driving model on the external computer: green letters when it runs, a filled green box when it drives, orange when it dropped out, grey without a link. The settings row shows the same state in words. *Note:* The blinking mark for "too slow" and "getting ready" has its own entry.  
  2026-12-25 to 2026-12-26. Commits 16b51642 44c9ac04 6059e8f8. Code `adapter.py:ui_mark`, `jetlink_mark.py:JetlinkMarkRenderer`. Tags jlmark2pnw.

- <a id="f14"></a>**F14 Jetlink practice mode** (ported, Lightning)  
  The choice between the two models runs with made-up faults and only writes to the log. The small model drives all the time. *Note:* The practice mode goes away when the branch port0113delta1 is merged. *Row:* "Jetlink: Practice the Switch (Test)" (`JetlinkSwitchTest`, default off).  
  2026-12-25 to 2026-12-26. Commits 8d4eab3c 414fc232 87f5189b. Code `switch.py:Practice`. Tags jlswitch2pnw.

- <a id="f15"></a>**F15 Jetlink processes never stop openpilot** (ported, Lightning)  
  The two Jetlink programs start again after a crash. The manager does not wait for them at the end of a drive, and a crash does not block the start of openpilot.  
  2026-12-25. Commits da328b07 7d69aeb8. Code `process_config.py:JetlinkProcess`. Tags jetlink2pnw.

- <a id="f16"></a>**F16 Jetlink safety limits and soft change between the models** (ported, Lightning)  
  The big model may not differ from the small one by more than 0.5 m/s2 in a turn, 0.3 m/s2 of gas and 1.5 m/s2 of brake. A change takes 0.5 s and has a jerk limit of 3 m/s3. When the small model brakes harder than 1 m/s2 or wants to stop, the harder of the two wins. In a turn above 1.0 m/s2, with the turn signal on or in a lane change the small model drives.  
  2026-12-26. Commits 84b50fa0 b39a3c15 0de99f61 b57e6935 2e2ac45e. Code `switch.py:RAIL_LAT`. Tags jlswitch2pnw.

- <a id="f17"></a>**F17 Jetlink start lock and USB port owner** (ported, Lightning)  
  One program holds the USB-C port. It starts only when the car is on and can use Jetlink, no USB panda is connected, ADB is off and the toggle is ON. When it does not start, the settings page says why. The toggle can be changed only in Park or with the car off.  
  2026-12-25. Commits da328b07 7d69aeb8 a99d2e5d 664b9b87. Code `adapter.py:start_block`. Tags jetlink2pnw.

- <a id="f18"></a>**F18 Jetlink test tools** (ported, device)  
  A pretend computer, a replay of recorded links and a tool that measures the time in Park test Jetlink without a car.  
  2026-12-25 to 2026-12-26. Commits c5b5731c b8438078 989a16a2. Code `loopback.py`. Tags jetlink2pnw jlswitch2pnw.

- <a id="f19"></a>**F19 Jetlink toggle: one row "Disable Jetlink"** (pending, Lightning)  
  One opt-out toggle replaces the three test toggles. When it is OFF and a computer is on the USB-C port, the big model drives as soon as it is ready. A damaged setting counts as disabled. The practice mode is gone, and "BIG MODEL LOST" comes only when the big model really drove. *Note:* Until the branch is merged the port has the three opt-in toggles. *Row:* "Disable Jetlink" (`DisableJetlink`, default off).  
  2026-12-27. Commits bdbf3ae6 ddd56c96 1ec0b6c4. Tags jltoggle2pnw.

- <a id="f20"></a>**F20 Jetlink uses its own processor core** (ported, Lightning)  
  The program that talks to the computer runs on core 5, away from the model, the camera and the 100 Hz car loop. If that core is off, it uses a slow core and tries again.  
  2026-12-26. Commits 19c77d39 09ce895e. Code `shadowd.py:take_core`. Tags jlswitch2pnw.

- <a id="f21"></a>**F21 Jetlink: a big driving model on a computer** (ported, Lightning)  
  A computer on the comma's USB-C port runs the big driving model at the same time as the small one. With the first toggle its answer is only logged, 5 times a second. It works only in the Lightning, not with a USB panda and not with ADB on. *Note:* A restart of openpilot is needed after a change. When the branch port0113delta1 is merged, one toggle "Disable Jetlink" replaces the three. *Row:* "Jetlink: Log a Big Model (Test)" (`Jetlink`, default off). *Other settings:* `JetlinkSpec` `JetlinkProgress`.  
  2026-12-25. Commits da328b07 7d69aeb8 a99d2e5d c5b5731c. Code `shadowd.py:Shadow`. Tags jetlink2pnw.

- <a id="f22"></a>**F22 Jetlink: a computer that is plugged in late is used at once** (pending, Lightning)  
  A cable that is connected minutes after the start is found within about 1 s and is not shown as a fault. Before, the mark could stay orange for up to 60 s.  
  2026-12-27. Commits 3a735f62. Tags jlblink3pnw.

- <a id="f23"></a>**F23 Jetlink: a late answer is judged by its age** (pending, Lightning)  
  An answer that is late but at most 4 frames old is still used, also when many in a row are late. In a replay of 66 minutes the big model drove 75.8 % of the time, before 68.8 %.  
  2026-12-27. Commits 9bb6aeaf. Tags jlkeep2pnw.

- <a id="f24"></a>**F24 Jetlink: BIG MODEL LOST, sign and tone** (ported, Lightning)  
  When the big model stops while it drives, "BIG MODEL LOST / Small model drives" shows for 4 s with a flashing orange border, and a short falling two tone sound plays, once for each loss. A break of more than 10 frames counts as a loss. An openpilot alert always goes first: the tone never plays over an alert sound and not more than 3 s late.  
  2026-12-25 to 2026-12-26. Commits 67626306 a1d3669c 414fc232 7c46b53e a9cfe296 87f5189b. Code `jetlink_lost.py:JetlinkLostRenderer`, `soundd.py:LOST_FILE`. Tags jlswitch2pnw.

- <a id="f25"></a>**F25 Jetlink: the big model drives** (ported, Lightning)  
  The big model sets the curvature, the acceleration and the first 10 points of the path. It starts after 40 good frames (2 s). An answer that is not there 46 ms after the frame is replaced by the last one, for at most 4 frames in a row or 80 frames in 10 s, then the small model drives again. *Note:* When the branch port0113delta1 is merged, a late answer is judged by its age (own entry). *Row:* "Jetlink: Big Model Drives (Test)" (`JetlinkDrive`, default off).  
  2026-12-25 to 2026-12-26. Commits 8d4eab3c 414fc232 7c46b53e 374f644e 84b50fa0 149581d9 b39a3c15 0de99f61 b57e6935 00df808d 94ce2960 1c1b0ad7 d228fd07 adf1218c 1c418e07 09ce895e. Code `switch.py:ModeldSwitch`. Tags jlswitch2pnw.

- <a id="f26"></a>**F26 Jetlink: the comma takes no power from the computer** (ported, Lightning)  
  While Jetlink runs, the current that the comma draws from the computer's USB port is set to 0. The battery of the laptop then lasts longer and the port does not switch off.  
  2026-12-25. Commits da328b07 7d69aeb8 664b9b87. Code `adapter.py:DRAW_CUT`. Tags jetlink2pnw.

- <a id="f27"></a>**F27 Jetlink: the small model starts the car from a standstill** (ported, Lightning)  
  At a standstill the big model is sometimes too careful to start. When it says stop for 5 answers in a row without braking, and the small model says go, the small model starts the car. A big model that brakes is obeyed at once. Above about 2 m/s the big model takes over again.  
  2026-12-26. Commits e8b12b8a a9318d04 b1fd33c6 4e57bb79 5a063914 886fa934 90eb9b72 3fca9500 306045e7 02ffa7bd 91c31078. Code `switch.py:START_GO`. Tags jlswitch2pnw.

- <a id="f28"></a>**F28 Jetlink: Windows finds its USB driver by itself** (pending, Lightning)  
  The comma tells Windows which USB driver to use. No extra driver tool and no administrator rights are needed on the computer.  
  2026-12-27. Commits 418b9e7b. Tags jetlink.

- <a id="f29"></a>**F29 Lane change: inputs from the model program** (ported, both cars)  
  The model program gives the lane change logic the car it drives and the road edges that the model sees. The lane change without a push at the wheel and the stop at a road edge are built on this. *Note:* The two features themselves have their own entries.  
  2026-06-22 to 2026-12-20. Commits f7a8c5cd 218eeeec 90519cb3. Code `modeld.py:RoadEdgeLaneChange`. Tags auto2pnw roadedge2pnw.

- <a id="f30"></a>**F30 Model build one file at a time** (ported, both cars)  
  The six model files are compiled one after the other, because the comma 3X has only 4 GB of memory. The build stops with a message if one of the six is missing.  
  2026-12-20. Commits f72f5774. Code `modeld/SConscript:SideEffect`. Tags scarab2pnw.

- <a id="f31"></a>**F31 Model file check at the start** (ported, both cars)  
  When it starts, the model program checks that each part of the "meta" output is there. A wrong model file gives a clear stop and not wrong numbers.  
  2026-12-20. Commits 96e2e839. Code `modeld.py:check_meta_slices`. Tags scarab2pnw.

- <a id="f32"></a>**F32 Model guard: a bad model frame is never published** (ported, both cars)  
  A model output that is not a number is dropped, the model memory is set to zero and the output stays invalid until 20 good frames came. 20 bad frames in 100, 10 separate faults, 100 frames without a steady state or 200 bad frames in total stop the model program with a clear log.  
  2026-12-20. Commits 9fbe2ffa 2d4aae9e a5000603 b46b2819 3cbca458 95cb0862 cc1b1557 78159790. Code `modeld/helpers.py:NonFiniteGuard`. Tags scarab2pnw.

- <a id="f33"></a>**F33 Model memory swaps only after a good frame** (ported, both cars)  
  The model writes its next state to a second buffer. The buffers change places only when the frame was good, so one bad frame cannot poison the next ones. *Note:* Follows comma's later fix e335ebf4cc, which is not in the 0.11.3 base.  
  2026-12-20. Commits 0c409435 a5000603. Code `modeld.py:state_pairs`. Tags scarab2pnw.

- <a id="f34"></a>**F34 Model messages only after the first good frame** (ported, both cars)  
  The model program sends no message before its first good frame, and the camera calibration ignores a camera position that is marked invalid. So a cold start cannot disturb the calibration.  
  2026-12-20. Commits b46b2819. Code `modeld.py:publish_fresh`. Tags scarab2pnw.

- <a id="f35"></a>**F35 Model runtime of openpilot 1.0** (upstream, both cars)  
  The program that runs the driving model (modeld) and its model files are in the openpilot 1.0 form: one big compiled model in place of a vision and a policy part. *Note:* 0.11.3 has the same runtime. The capnp memory leak fix is in it too. Our own guards are separate entries.  
  2026-07-08 to 2026-12-20. Commits 1c70ff42 40cd9cb6 09fcf8cf 0c409435 fd6f815a. Code `modeld.py:ModelState`. Tags scarab2pnw lebowski2pnw.

- <a id="f36"></a>**F36 tinygrad version for the driving model** (upstream, both cars)  
  tinygrad, the library that runs the models on the comma's graphics chip, is at the version that openpilot 1.0 uses. *Note:* 0.11.3 uses the same commit as we did.  
  2026-07-08 to 2026-12-20. Commits 7aeae76b ffa2a24b. Code `.gitmodules:tinygrad`. Tags scarab2pnw lebowski2pnw.

### Speed control, following and stopping

- <a id="f37"></a>**F37 Acceleration: brisker on ramps and highways** (ported, both cars)  
  The highest acceleration of the plan is 1.6 m/s2 from standstill, 1.5 at 22 mph, 1.4 at 56 mph and 1.2 at 90 mph. Less is allowed while the car turns. It makes merges quicker. *Note:* Upstream 0.11.3 took this table out and lifts the plan with its own AccelBoost. The port keeps the table and does not use AccelBoost.  
  2026-06-28 to 2026-07-06. Commits bcbb4ba9 1438571c. Code `longitudinal_planner.py:A_CRUISE_MAX_VALS`. Tags long2pnw.

- <a id="f38"></a>**F38 Auto start behind a car that only the camera sees** (ported, Lightning)  
  The comma camera can start the truck too: the lead stood within 14 m for 1 s, is 1 m further, and drives faster than 0.5 m/s. Only a lead in our lane counts. When Ford sees a car within 17 m, that car must move away too.  
  2026-12-26 to 2026-12-27. Commits 142068c8 1d8016df f9568c81 310e8d2d d6578f2e. Code `autostart_pnw.py:CAM_V`. Tags autostartcam2pnw.

- <a id="f39"></a>**F39 Auto start behind a car that rolled on and never stood** (pending, Lightning)  
  The truck also starts when the car ahead was slow but never fully stood. The same car must have been within 14 m, be 1.5 m further, drive 1 m/s or more, and the path must be open for 30 m. *Note:* In the old fork since 2026-12-27, after the merge point. In a replay of old drives it gave 21 starts in place of 18, with no false one.  
  2026-12-27. Commits 4b298344 35c7f69c. Tags autoroll2pnw.

- <a id="f40"></a>**F40 Auto start from a stop** (ported, Lightning)  
  The truck starts by itself from a stop: when the model's path opens, for example at a green light (from under 20 m to 30 m or more), or when the car ahead moves 1 m further. Ford's own lead object or the comma camera sees the car ahead. The car code reads Ford's object from the truck's camera: only a vehicle at most 1.5 m to the side counts, and a near object that is not a vehicle (within 14 m) stops a start. A start gets at least 0.6 m/s2 and ends at 1.3 m/s or after 4 s. Brake, gas, model braking or a closed path end it at once. *Note:* Needs Alpha Long and Experimental. It does not look at the colour of the light, so the driver must watch. *Row:* "Disable Auto Start" (`DisableAutoStart`, default off).  
  2026-12-26. Commits 9bd24d8f 36dd5523 465cbb78 e98a3d5d 7a3d38a0 d2afc3f8 ff774dc9 3d860abc b840d315 0c62e070 00f9dff0 c59d593e 799105e6 8acc7d48 5b72bbbe 87cd781b. Code `autostart_pnw.py:AutoStart`, `ford/carstate.py:_read_lead_object`. Tags autostart2pnw.

- <a id="f41"></a>**F41 Camera lead: smooth speed for cars without radar** (ported, Lightning)  
  openpilot gets no radar data on the Lightning. A filter smooths the speed and acceleration of the lead that the camera sees, so the gap does not swing. The distance stays unfiltered, so braking is not late.  
  2026-07-18. Commits a46d8749. Code `radard.py:VisionLeadFilter`. Tags radarless2pnw.

- <a id="f42"></a>**F42 CES mode is kept when the setting cannot be read** (ported, both cars)  
  If the CES setting cannot be read, the last good mode stays for 10 s. Then CES falls back and says so on the screen and in the log. The old on/off setting counts only when the new one is really 0.  
  2026-09-14 to 2026-09-15. Commits b53650cf 16e8ebb5 97476719. Code `ces_pnw_constants.py:CES_MODE_HOLD_S`. Tags cesmodehold2pnw.

- <a id="f43"></a>**F43 CES2: second decision core that only compares** (ported, both cars)  
  A newer decision core with graded urgency for stops runs beside CES. It decides nothing while the toggle is off; the drive log only shows where it would differ. An extra rule can count a turn signal under 55 mph as a turn. *Rows:* "CES2 Decision Core (Shadow A/B)" (`Ces2Core`, default off), "CES2 Turn Signal Condition" (`CESTurns`, default off).  
  2026-07-12. Commits 2e4bcec4 aa9e93e3. Code `ces2_core.py:Ces2Core`. Tags ces2core2pnw.

- <a id="f44"></a>**F44 Chill mode kept: speed control without the driving model** (changed, both cars)  
  Upstream 0.11.3 removed Chill, so its speed plan always listens to the driving model. Our planner keeps both: in Chill only the lead and the set speed count, in Experimental the lower of that plan and the model's plan is used. When the mode is not known, the model's limits stay on and nothing speeds the car up. *Note:* Written again for 0.11.3: the mode now travels in the message selfdriveStatePnw, because upstream took the field away. The feel must be the same as before.  
  2026-06-22. Commits 7006410a. Code `longitudinal_planner.py:_experimental`. Tags port0113.

- <a id="f45"></a>**F45 Closer following in Aggressive when the lead is calm** (ported, Lightning)  
  With the closest gap the truck goes from 1.25 s to 1.15 s after 5 s behind a calm lead. It changes by 0.05 s per second and goes back at once when the lead is not calm.  
  2026-08-31. Commits d6c1064e. Code `lib/pnw_vehicle.py:aggressive_t_follow`. Tags tightfollow2pnw.

- <a id="f46"></a>**F46 Closer following, first version with a flat 1.0 s** (retired, Lightning)  
  The first version set a flat following time of 1.0 s. It made the gap swing, and it was switched off the same day. *Note:* Replaced by the version of 2026-08-31 with 1.15 s behind a calm lead.  
  2026-07-16. Commits c425a7c0 ac17e83b 8fff658a. Tags tightfollow2pnw.

- <a id="f47"></a>**F47 Curves switch to Experimental, but not behind a faster lead or on a merge** (ported, both cars)  
  CES goes to Experimental for a curve that needs 1.9 m/s2 or more to the side, and leaves it under 1.3 m/s2. It looks 3.5 s ahead with the camera and 10 s with the map. Above 55 mph only sharp curves count (under 30 m/s). A lead within 100 m that is not slower than you, or a strong acceleration on a ramp, holds the switch back.  
  2026-06-28 to 2026-07-10. Commits f31a5749 0987549a c6285c2e 092ee322 be9c1c4d 29a951db. Code `ces_pnw_constants.py:CURVE_LEAD_PACE_DREL`. Tags ces2pnw.

- <a id="f48"></a>**F48 Driving Personality: a button press is not lost** (ported, both cars)  
  A press on the distance button no longer jumps back before it is saved. *Note:* From upstream commit 3bf769c86.  
  2026-12-20. Commits 51f51673 e308c082. Code `selfdrived.py:LongitudinalPersonality`. Tags personalityflicker2pnw.

- <a id="f49"></a>**F49 Driving Personality: following time** (changed, both cars)  
  The row sets how close the car follows: Aggressive 1.25 s, Standard 1.45 s, Relaxed 1.75 s. On the Lightning with Alpha Long the truck's own gap button does this and the row says so. *Note:* Upstream 0.11.3 uses 1.45 s for Relaxed too. The port keeps our 1.75 s. *Row:* "Driving Personality" (`LongitudinalPersonality`, default Standard).  
  2026-06-22. Commits 7006410a. Code `long_mpc.py:get_T_FOLLOW`. Tags port0113.

- <a id="f50"></a>**F50 Experimental or Chill by itself: CES mode (Off, Light, Standard)** (ported, both cars)  
  CES switches between Chill (steady speed control) and Experimental (the driving model also controls the speed) by itself. Reasons for Experimental are curves, stops, low speed and a slow lead. Low speed means under 40 mph without a lead and under 45 mph with one, but not where the map limit is 50 mph or more. Standard stays at least 8 s in Experimental and 5 s in Chill, Light 12 s and 8 s, and Light brakes more softly. *Note:* The code did not change. Upstream 0.11.3 has no Chill mode any more, so the port also keeps Chill itself (own entry). *Row:* "CES Mode" (`CESMode`, default Off). *Other settings:* `CESCurves` `CESStops` `CESLowSpeed` `CESLead` `CESButtonState` `ConditionalExperimentalSwitching` `ExperimentalMode`.  
  2026-06-13 to 2026-06-27 (First built on the older xnor branch (ces2xnor, 2026-06-13); it came to this fork on 2026-06-22). Commits 7006410a 6898a399 326e5bd7 2627be5b. Code `ces_pnw.py:ConditionalExperimentalSwitching`. Tags ces2pnw ces2xnor light-ces-gentle.

- <a id="f51"></a>**F51 Follow path of BluePilot above 50 mph (removed)** (retired, Lightning)  
  A BluePilot method shaped gas and brake above 50 mph with openpilot speed control. It stopped real braking when there was no car ahead, so it was removed on 2026-12-25. One brake message is now used at every speed. *Note:* Not in the new tree, on purpose.  
  2026-07-11 to 2026-12-25. Commits 45d5b19c 1fb73dce 6bb8aeb0 2bc8cca8 e8f35e3e 2ce441fb 60a4f292 51342f55. Tags fordlong2pnw hwybrake2pnw.

- <a id="f52"></a>**F52 Gap setting: the truck's gap button sets the following distance** (ported, Lightning)  
  With Alpha Long openpilot reads the truck's own gap setting (one to four bars) from the camera and keeps that time to the lead: 1.25, 1.25, 1.60 or 2.10 s, plus 6 m. Setting 1 goes slowly to 1.15 s behind a calm car. A new setting comes in at 0.2 s per second. If the setting is not known for 5 s, the truck uses 1.60 s, or 2.10 s when four bars was the last one, and tells the driver. *Note:* The truck keeps its own bars in the cluster. A lost setting never makes the gap shorter. *Other settings:* `FordLatStatus`.  
  2026-12-25 to 2026-12-26. Commits ac24eaed c941f828 01200e04 2cee6187 3cbc334e 7e42aea5 f92acc1e a2f606ae fab003e0 57a654c0 3099394a. Code `lib/pnw_vehicle.py:truck_gap_t_follow`, `ford/carstate.py:_read_gap_setting`. Tags fordgap2pnw.

- <a id="f53"></a>**F53 Lead braking: the model sees it early** (ported, both cars)  
  The follow control also uses how the model thinks the lead will brake, down to -4 m/s2. It counts only when it is more careful than the radar value, and only when both see the same car. *Note:* Needs openpilot longitudinal. *Row:* "Disable Model Lead Prediction" (`DisableModelLeadPrediction`, default off).  
  2026-12-20. Commits 1be09c98 547dd24d b60c3364 166c5ccd 6a580cb9 e99f5ce9. Code `long_mpc.py:_model_lead_accel`. Tags lead2pnw.

- <a id="f54"></a>**F54 Lead drives away: back to Chill to follow it** (ported, both cars)  
  In town CES leaves Experimental when the lead really drives away: at least 1 m/s faster, 5 to 60 m ahead, and further away in 3 samples. It never fires under 2 m/s and not within 2 s after the model wanted to stop.  
  2026-07-12. Commits d03ffd79. Code `ces_pnw.py:PullAwayTracker`. Tags pullaway2pnw.

- <a id="f55"></a>**F55 Lead probability: seen fast, lost slowly** (upstream, both cars)  
  A lead is taken quickly and given up slowly, so it does not flicker. *Note:* Upstream #37879.  
  2026-07-08. Commits bee61a1b. Code `radard.py:lead_prob_filters`.

- <a id="f56"></a>**F56 Radar and camera lead: no bad numbers from the model** (ported, both cars)  
  A lead with NaN or infinite values is dropped before it reaches any filter. After 0.5 s of bad values the filter starts again, and a long bad time is logged as an error. The lead message is marked invalid while the car's own speed is not a number.  
  2026-12-27. Commits a14e150f 1dbb18b7 d2da6dd8 c2278806 9e057355. Code `radard.py:model_lead_ok`. Tags reviewfix2pnw.

- <a id="f57"></a>**F57 Radar error blocks engaging only with openpilot speed control** (upstream, both cars)  
  With the car's own cruise control a radar error does not stop openpilot from starting.  
  2026-07-08. Commits b9338053. Code `selfdrived.py:radarErrors`. Tags upstream2pnw.

- <a id="f58"></a>**F58 Radar fault: openpilot goes on with the camera** (ported, Raven)  
  When the car's radar says that it is blocked (snow for example) or has a fault, openpilot goes on with the car ahead that the camera sees. Before, it stopped working until a restart. The box at the lower right says so. The radar is used again after 2 s without a fault. *Note:* No toggle. A CAN error still ends the drive as before. The code is the same for both cars, but only the Raven has a radar that openpilot reads.  
  2026-12-20. Commits 6160f0f1 6a89ea96 50666b4b c88ed0e5 8c23962f. Code `radard.py:radar_fallback_reasons`, `selfdrived.py:_radar_fallback_edge`. Tags radarvision2pnw.

- <a id="f59"></a>**F59 Red light: never Chill under 1 m/s** (ported, both cars)  
  A last guard on the speed alone: under 1.0 m/s the car is always in Experimental, and it is released above 1.3 m/s. This fixed a jolt at red lights.  
  2026-08-15. Commits 561699ca. Code `ces_pnw.py:_apply_nochill_latch`. Tags cesnochill2pnw.

- <a id="f60"></a>**F60 Red light: no change to Chill near a stop** (ported, both cars)  
  CES never goes to Chill while the car stops for a red light. The rule for acceleration on a ramp cannot fire on the way to a light, and a clear stop wish of the model switches to Experimental at once.  
  2026-07-11 to 2026-07-12. Commits c7ce7977 d03ffd79 7420120f a3f5fc01. Code `ces_pnw.py:_accelerate_zone`. Tags redlight2pnw stopintent2pnw.

- <a id="f61"></a>**F61 Red light: stop decision without a creep** (upstream, both cars)  
  The rule that decides "now stop fully" looks at the real speed and the asked acceleration, not at a planned future speed. The car creeps less at the end of a stop. A safer way to read the wanted acceleration from the plan came the same way. *Note:* Two upstream changes that the old fork took early. 0.11.3 has them.  
  2026-07-08 to 2026-08-15. Commits 6bf530ea 4bb6a2e2. Code `drive_helpers.py:should_stop`. Tags upstream2pnw.

- <a id="f62"></a>**F62 Red light: stop hold and standstill hold** (ported, both cars)  
  Under 1.5 m/s CES stays in Experimental until the model has not asked for a stop for 2 s. A lead that is stopped keeps the mode too. At standstill (under 0.5 m/s) the mode is locked until about 11 mph, also when the lead drops out of view for a moment.  
  2026-07-12 to 2026-07-13. Commits c579bb87 620fbb0a. Code `ces_pnw_constants.py:STANDSTILL_HOLD_V`. Tags standstill2pnw stophold2pnw.

- <a id="f63"></a>**F63 Regen braking: calmer speed control (part A)** (changed, Lightning)  
  With openpilot's own speed control, the Lightning uses a proportional gain of 0.2 and an integral gain of 0.3. This stops the pumping between motor braking and gas. *Note:* Same values. The gain of 0.2 moved from the car port to openpilot, because comma removed that field from the car description.  
  2026-07-13 to 2026-12-27. Commits 1ea6638d cdc46111. Code `lib/pnw_vehicle.py:LongTuning(kp=0.2`. Tags fordregen2pnw.

- <a id="f64"></a>**F64 Regen braking: the motor brakes less hard at small gas (part B)** (changed, Lightning)  
  When the truck should only coast, the electric motor brakes too much. openpilot adds a small gas bias against it: 0.15, at most 0.4. The file /data/pnw/regen.json changes it, and it is read once per second. *Note:* Changed in the port: an invalid number in regen.json is refused and logged. Before, it could reach the gas command.  
  2026-07-13 to 2026-12-27. Commits 3f6fd4b0 a4a0767f. Code `ford/carcontroller.py:_regen_gas_bias`. Tags fordregenb2pnw.

- <a id="f65"></a>**F65 Set Speed Assist looks at the confidence of the model that drives** (ported, both cars)  
  When the big model on another computer sets the speed, the assist uses the confidence of that model. A lost or bad message counts as the careful case: no lift.  
  2026-12-26. Commits 78c1f7dc c5322ddc e4ac94d9 c9f85ff2. Code `plannerd.py:customReserved6`. Tags jlball2pnw.

- <a id="f66"></a>**F66 Set Speed Assist: reach the set speed in Experimental** (ported, both cars)  
  In Experimental the model often stays under the set speed. The assist lifts its acceleration toward the set speed: up to about 1.7 m/s2 in town and 0.65 at 56 mph. It starts at 11 mph, is full at 18 mph, and never lifts while the confidence ball is red, the driver steers, or a lead is near. A curve, a speed cap or the lead still limits it. *Note:* Idea and curve from zoompilot. Upstream 0.11.3 has its own AccelBoost; the port uses our assist and not that one. *Row:* "Disable Speed Assist" (`DisableSetSpeedAssist`, default off).  
  2026-12-24 to 2026-12-26. Commits 50251292 fb6bb59a 3a3d2607 50b0279c 5acc5902 07f4ce35 b62a5eee 3bef8842 95ec9c79 f71979b5. Code `setspeed_shadow_pnw.py:SetSpeedShadow`. Tags ssaactive2pnw ssaamber2pnw ssashadow2pnw.

- <a id="f67"></a>**F67 Smoother speed control: no pulsing of the motor** (ported, Lightning)  
  The P part of the speed loop is smoothed over 0.5 s, so noise of the wheel speed does not reach the motor. When the truck asks for more than 0.5 m/s2 of braking, it acts at once as before. *Note:* Needs Alpha Long. *Row:* "Disable Smoother Speed Control" (`DisableSmoothSpeedControl`, default off).  
  2026-12-26. Commits bb349aea a10a8833 f45b8485. Code `longcontrol.py:SMOOTH_P_TAU`. Tags wheelnoise2pnw.

- <a id="f68"></a>**F68 Soft launch: no lurch when the car ahead starts** (ported, Lightning)  
  From standstill the Lightning may accelerate with 0.6 m/s2 at most. The limit rises and is gone at 9 mph. It can only make the start softer, never stronger. *Note:* curve.json: launch_accel, launch_v_mph.  
  2026-07-14. Commits 48ec82f8 8c837d60. Code `lib/pnw_vehicle.py:gentle_launch_accel`. Tags standstillsoft2pnw.

- <a id="f69"></a>**F69 Speed control loop: the tuned values of each car are kept** (changed, both cars)  
  Upstream 0.11.3 removed the per-car values of the speed loop. The port keeps ours: the Lightning has a P part of 0.2 and ends a stop with a ramp of 0.8 m/s3, the Model S has no P part and a ramp of 0.3. A stop begins at a planned speed under 0.5 m/s (Lightning) or 0.1 m/s (Model S). *Note:* The values moved from the car port to pnw_vehicle.py. A test compares the result with the old fork.  
  2026-07-13. Commits cdc46111 1ea6638d. Code `lib/pnw_vehicle.py:LONG_TUNING`. Tags fordregen2pnw port0113.

- <a id="f70"></a>**F70 Speed plan starts from the real motion with the car's own cruise** (upstream, both cars)  
  With the stock cruise control of the car, openpilot's own plan starts at the measured speed and acceleration in every step. The plan is only used for alerts and logs then. *Note:* Behavior of 0.11.3 that we took over. Logged plan values differ from the old fork with stock cruise; the car does not drive differently. There is no own commit.  
  2026-12-27. No own commit in 3devpnw. Code `longitudinal_planner.py:LongitudinalPlanner`. Tags port0113.

- <a id="f71"></a>**F71 Stop and go hand-off: follow the lead when the model still says stop (Model S; only logs on the Lightning)** (ported, both cars)  
  On the Model S the lead decides the start when the model still holds the stop: the lead must be 8 m away and 1 m further within 1 s. The hand-off allows 0.8 m/s2 at most, lasts 5 s at most, and happens once per stop. On the Lightning it is only logged; there auto start does the work. *Note:* curve.json can switch it off on the Model S. Works only in Experimental with openpilot longitudinal. *Other settings:* `StopGoStatus`.  
  2026-10-03 to 2026-12-26. Commits ccbac3ad 8d3d1ef9 56f242e1 4607e7af 0c91c4dd 81c1a739 b43c20f3 b2775dd2 d8600049 8874caa1 33da8673 69435990 5e024045 195ce702. Code `stopgo_pnw.py:StopGoHandoff`. Tags stopgo2pnw stopgotruck2pnw.

- <a id="f72"></a>**F72 Stop closer behind a standing car** (pending, Lightning)  
  The truck stops nearer to a standing car, by its gap setting: about 9 ft with one bar and 13 ft with two bars. Three and four bars stay as they are. The toggle switches back to the longer distance. *Note:* In the old fork since 2026-12-27, after the merge point. The toggle does not exist yet in the tested port build. Alpha Long and Experimental only. In a simulation the stop was at about 12 ft with one bar. *Row:* "Keep Very Safe Distance Behind Cars" (`KeepSafeStopDistance`, default off).  
  2026-12-27. Commits c5f63ee4 e9712045. Tags stopnear2pnw.

- <a id="f73"></a>**F73 Stop release waits 0.1 s against a flicker** (ported, both cars)  
  At standstill a single frame of go from the plan no longer releases the brakes. The release waits 0.1 s. A stop is never delayed. *Note:* From sunnypilot.  
  2026-12-20. Commits 51f51673 e308c082. Code `stop_hold.py:StopHold`. Tags stophold2pnw.

### Curves

- <a id="f74"></a>**F74 Curve brain: the Model S uses the learned curve speeds** (ported, Raven)  
  The curve brain gives the Model S a speed for the next curves up to 500 m ahead, from the curve database. It can only lower the speed. It uses up to 3.6 m/s2 to the side, or less when the steering limit of the car is lower. *Other settings:* `CurveBrain`.  
  2026-09-27 to 2026-09-29. Commits 1556124d 3af22956 bd01610f 92495f29 13aed5d5 0b0a347f d411e574 199425b3 59cb0aba 8e3c0b16 2b2c9cc9 9778d34d 8a955b8d 1a2e2994 b966d7b8 9a7d78e8. Code `curve_brain.py:CurveBrain`. Tags curvebrain2pnw curvebrain2b2pnw.

- <a id="f75"></a>**F75 Curve database: proof of the table that is in use** (ported, both cars)  
  When the car starts, openpilot writes which curve table it loaded. The update program reads this and the settings row shows it, so "installed" and "in use" are two known facts.  
  2026-10-19 to 2026-10-25. Commits 09d98a36 a8a6b565 ad5941df 40624893. Code `curvedb_live.py:LOADED_MARKER`, `swap.py:verify`. Tags curvedbloaded2pnw curvedbmarker2pnw.

- <a id="f76"></a>**F76 Curve database: raise only rows and ramps** (ported, both cars)  
  A curve with few or old drives can only raise a speed, never lower it, and not more than 5 mph over the fastest drive there. Ramps get rows only with a build switch that is off by default.  
  2026-10-15 to 2026-10-20. Commits 2d76dda7 e1d905a9 d979c621 f71df4d8 d6e907d1 c9f09922 e0059cc1 162c2308 ed5f4b87. Code `curvedb_live.py:RAISE_ONLY_OVER_FASTEST_MS`. Tags curvedbraiseonly2pnw curvedbramps2pnw.

- <a id="f77"></a>**F77 Curve database: speeds learned from own drives** (ported, Lightning)  
  The truck uses a table with the curvature that was measured on own drives. The speed comes from 2.5 m/s2 to the side. It may go lower than the map, and higher by 15 mph at most and 10 mph over the posted limit at most. It rides through a map flicker of 2 s. *Note:* The table is private and not in the repo. curve.json can change the value and switch it off. The Model S uses the same table through the curve brain.  
  2026-09-24. Commits 4131dac7 80dd5896 26378bea d0cfe3c7 3829160f dd45576f bc7a7016 37fbc494. Code `curvedb_live.py:CurveDbLive`. Tags curvedblive2pnw terwilliger2pnw.

- <a id="f78"></a>**F78 Curve slowdown and a new speed zone at the same time** (ported, Lightning)  
  When a lower speed limit begins during a curve slowdown, the curve ends at the speed for the new zone and not at the old set speed.  
  2026-09-13. Commits 64b707ec 16dbe723. Code `ces_pnw.py:note_sa_zone`. Tags zonefollow2pnw sazoneset2pnw.

- <a id="f79"></a>**F79 Curve slowdown of openpilot 0.11.3 is off for our two cars** (changed, both cars)  
  Upstream 0.11.3 can slow Experimental by up to 0.5 m/s2 more in curves of 2.8 m/s2 or more. The Lightning and the Model S have their own curve speeds from road tests, so it is off for them. All other cars keep it. *Note:* New in the port, so there is no commit of the old fork.  
  2026-12-27. No own commit in 3devpnw. Code `lib/pnw_vehicle.py:own_curve_speed`. Tags port0113.

- <a id="f80"></a>**F80 Curve slowdown vetoed by the map line** (retired, both cars)  
  A first rule dropped a map curve when the shape of the map line did not agree. It was reverted on the same day. *Note:* Replaced later by the check against the measured curve (icbmfalsify2pnw).  
  2026-08-21. Commits b98a0402 b9968e7f. Tags mapveto2pnw.

- <a id="f81"></a>**F81 Curve slowdown: a curve behind the car does not count** (ported, both cars)  
  Map points that the car has already passed cannot start a slowdown, cannot lower a running one, and cannot hold the set speed down. The same filter works for CES and the curve database on both cars.  
  2026-09-14 to 2026-09-30. Commits 365d2870 a8a923d8 275b0aa5 57d79657 d5714f3e f6b14f5c 0bda2336. Code `ces_pnw.py:icbm_passed_points`. Tags behindgate2pnw behindrun2pnw upcgate2pnw.

- <a id="f82"></a>**F82 Curve slowdown: a tight map curve is taken as it is** (ported, both cars)  
  The map speeds are raised on wide curves and hardly on tight ones. For the truck the factor is 1.10 up to 50 mph and 1.35 from 60 mph. On the Model S it goes from 1.35 at 30 mph to 1.8 at 65 mph.  
  2026-07-06 to 2026-08-11. Commits 0ba1692b 4beb96f8 fad4023e. Code `ces_pnw.py:icbm_map_eff_scale`. Tags icbmcurve2pnw sharpcurve2pnw.

- <a id="f83"></a>**F83 Curve slowdown: ends when the map was wrong** (ported, Lightning)  
  When the truck drives where the curve should be and measures less than half of the map's curvature for 2 s, the slowdown ends.  
  2026-09-17. Commits d5714f3e 267f6656 903eb775. Code `ces_pnw.py:icbm_falsify_tick`. Tags icbmfalsify2pnw.

- <a id="f84"></a>**F84 Curve slowdown: far map curves at high speed** (ported, Lightning)  
  At highway speed the truck already looks at map curves up to 500 m ahead, so that a big drop has enough time.  
  2026-07-11. Commits 14da3d28. Code `ces_pnw.py:icbm_far_map_candidate`. Tags descentcurve2pnw.

- <a id="f85"></a>**F85 Curve slowdown: follow the lead through the curve** (ported, Lightning)  
  A lead that is tracked for 3 s shows which speed works in the curve. The truck may then keep the lead's speed, up to 2.5 m/s2 to the side, and not under 25 mph.  
  2026-09-13. Commits 2bfdce95. Code `ces_pnw.py:icbm_lead_pace`. Tags curvelead2pnw.

- <a id="f86"></a>**F86 Curve slowdown: gas pedal pauses it** (ported, Lightning)  
  Gas during a curve slowdown pauses it. After you lift your foot the set speed is still given back, when the press was 120 s or shorter. A longer press ends it.  
  2026-09-24. Commits 540dca46 a6bdca43. Code `ces_pnw_constants.py:ICBM_GAS_RESUME_MAX_S`. Tags terwilliger2pnw gaswin2pnw.

- <a id="f87"></a>**F87 Curve slowdown: later start for a big drop on an open road** (ported, Lightning)  
  For a drop of 18 mph or more to a curve of 30 mph or less, for example a roundabout, the slowdown starts later, so the truck does not crawl for a long time. It brakes with 0.8 m/s2.  
  2026-10-15. Commits a3832eed 7ad1b8c8 974cd42a f5daaa5b c2ba6d9a. Code `ces_pnw.py:icbm_late_start_gate`. Tags icbmlatestart2pnw.

- <a id="f88"></a>**F88 Curve slowdown: measured shape of the curve from the map line (only logs)** (ported, Lightning)  
  It measures the shape of a curve from the map line. When that agrees with the map speed within a factor of 1.35, it gives a price at 2.5 m/s2. Only for curves of 50 mph or more. It only logs; curve.json can switch it live.  
  2026-09-26. Commits f33b86ea e622b877 bdaff474 6714716e 15ec45a7 de7345c3. Code `icbm_shape.py:ShapePricer`. Tags curveshape2pnw.

- <a id="f89"></a>**F89 Curve slowdown: never lower than the map says** (ported, Lightning)  
  The extra slowdown of the truck cannot bring the target below the speed that the map itself gives for the curve.  
  2026-09-18. Commits a9329c6d 01eb35b5 1c373748 d0a6b08a. Code `lib/pnw_vehicle.py:icbm_curve_target`. Tags icbmslow2pnw.

- <a id="f90"></a>**F90 Curve slowdown: no restore into the next curve** (ported, Lightning)  
  The set speed does not go back up while the curve ahead is too sharp for it. It goes up only to the speed that is safe there. Late taps of our own do not count as the driver.  
  2026-09-24. Commits 7aade6a3 0a5cb972 e910cf16 5cd59751. Code `ces_pnw.py:icbm_restore_ahead_hold`. Tags restorehold2pnw restorehold3pnw.

- <a id="f91"></a>**F91 Curve slowdown: not far under a low speed limit** (ported, Lightning)  
  On roads with a limit of 30 mph or less the curve target stays near the limit. A lower limit counts at once, a higher one after 3 s. On faster roads this floor is off, so that sharp curves still get a full slowdown.  
  2026-09-05. Commits e1164f30 69c38a8b d54a88e4. Code `ces_pnw.py:icbm_floor_limit`. Tags curvefloor2pnw.

- <a id="f92"></a>**F92 Curve slowdown: one wild value does not lower the set speed** (ported, Lightning)  
  A sudden drop of more than 3 m/s must stay for 0.6 s before the truck follows it.  
  2026-08-11 to 2026-09-05. Commits 334e44ce 5c33cd4f fe07c932. Code `ces_pnw.py:_ratchet_confirm`. Tags icbmratchet2pnw.

- <a id="f93"></a>**F93 Curve slowdown: position between two GPS fixes** (ported, Lightning)  
  The truck moves its position forward from the time of the last GPS fix, for 5 s at most. An old fix holds a running slowdown for up to 60 s and does not restore the speed toward the curve. *Other settings:* `LastGPSPositionPnw`.  
  2026-09-13 to 2026-09-14. Commits bdf3094c 62987f7e 1c5ea1d9 3871d127. Code `ces_pnw.py:icbm_project_position`. Tags gpsdrgate2pnw gpslag2pnw.

- <a id="f94"></a>**F94 Curve slowdown: restore stays near the speed limit** (ported, Lightning)  
  When the limit became lower during the curve, the set goes back to the posted limit + 5 mph at most. A higher limit counts after 3 s. An unknown limit keeps the last one for 30 s.  
  2026-09-13. Commits a0429c3f. Code `ces_pnw_constants.py:ICBM_RESTORE_LIMIT_MARGIN_MS`. Tags icbmrestorecap2pnw.

- <a id="f95"></a>**F95 Curve slowdown: right direction and a floor for camera curves** (ported, both cars)  
  The camera's turn direction was mirrored; left and right are now correct on both cars. On the Lightning a camera curve cannot ask for less than its speed at 2.5 m/s2.  
  2026-09-24. Commits 62a671fd 07a13d16 cc49bd8d. Code `vtsc_pnw.py:apex_turn_direction`. Tags curvefix2pnw rule2fixes2pnw.

- <a id="f96"></a>**F96 Curve slowdown: set speed follows the curve** (ported, Lightning)  
  The set speed walks down early and follows the shape of the curve, up to 350 m ahead. The wanted braking is 0.8 to 1.4 m/s2.  
  2026-07-12. Commits 5a74a83f. Code `ces_pnw.py:icbm_track_window_m`. Tags icbmtrack2pnw.

- <a id="f97"></a>**F97 Curve slowdown: the camera may lift a running slowdown** (ported, Lightning)  
  When the map asked for too much and the camera sees a wider curve, the target goes up. It needs a gain of more than 5 mph for 1 s, and it does not lift past a map curve that the camera cannot see yet.  
  2026-10-21. Commits 41ee11b9 0ff01b09. Code `ces_pnw.py:icbm_vis_raise`. Tags icbmvisraise2pnw.

- <a id="f98"></a>**F98 Curve slowdown: the curve database may lift a running slowdown** (ported, Lightning)  
  When the learned speed of the curve is higher than the running target, the target goes up to it.  
  2026-10-19. Commits 97cfcdce 870b6de2. Code `ces_pnw.py:_db_raise`. Tags icbmdbraise2pnw.

- <a id="f99"></a>**F99 Curve slowdown: the map comes first** (ported, Lightning)  
  Where the map covers the road, the map starts a slowdown. The camera may start one only when the curve is at least 2.75 s away and the map has none. No new slowdown starts inside a curve.  
  2026-07-12. Commits 42eb15ad. Code `ces_pnw.py:icbm_vision_may_start`. Tags icbmmapfirst2pnw.

- <a id="f100"></a>**F100 Curve slowdown: wild map values are ignored** (ported, both cars)  
  A map speed that is not a number or over 58 m/s is ignored. Map curve points next to noise in the map line do not start a slowdown.  
  2026-07-11 to 2026-07-18. Commits 379b34c3 73a3149e 8ef40584 45047094. Code `ces_pnw.py:_map_v_sane`.

- <a id="f101"></a>**F101 Curve speed does not go under the speed limit on highways** (ported, both cars)  
  On a highway the curve slowdown does not go under the posted limit, except for a sharp curve and except for the extra slowdown of the Lightning.  
  2026-07-01 to 2026-09-14. Commits bb8c0d0e 4ffc7375 c919f6a9. Code `vtsc_controller.py:_is_freeway`. Tags vtsc.

- <a id="f102"></a>**F102 Curve speed from the camera (VTSC)** (ported, both cars)  
  With openpilot longitudinal the car slows for curves that the camera sees up to 8 s ahead. It aims at 2.5 m/s2 to the side and brakes with 1.2 m/s2, up to 2.5 for a sharp curve. It never goes under 15 mph and can only lower the speed. Light mode is softer (1.0 and 1.5). *Note:* Only with openpilot longitudinal. Works with CES mode on. *Row:* "CES Mode" (`CESMode`, default Off). *Other settings:* `VTSCStatus`.  
  2026-06-13 to 2026-07-01 (First built on the older xnor branch (2026-06-13); it came to this fork on 2026-06-22). Commits 7006410a 2391303d b48b81fb c6285c2e bb8c0d0e. Code `vtsc_controller.py:VTSCController`. Tags vtsc.

- <a id="f103"></a>**F103 Curve speed from the map, before the camera sees the curve** (ported, both cars)  
  Map curves up to 12 s and 500 m ahead slow the car early. A map curve counts when it is at least 10 mph under the set speed. A small drop of 1 mph shows every curve that the map knows. *Note:* Only with openpilot longitudinal. The parameter is on by default and has no row in the settings. *Other settings:* `VtscMapCurves`.  
  2026-06-27. Commits 05f8a75c 2bcc1525 21c6458f. Code `vtsc_controller.py:_fold_map_curve`. Tags ces-i90-2pnw.

- <a id="f104"></a>**F104 Curve speed: lower floor when map and camera agree** (retired, Raven)  
  A trial let the map slowdown go deeper when the map and the camera both saw a sharp curve. It never had an effect and was removed after one day. *Note:* The release rule of the same work stayed (own entry).  
  2026-09-29 to 2026-09-30. Commits d25aebca 460b0fc5 0e5d80aa e020b22d. Tags vtscfloor2pnw.

- <a id="f105"></a>**F105 Curve speed: no acceleration into a curve** (ported, Raven)  
  Within 200 m of a curve that is not comfortable at the set speed, the car speeds up only to the comfortable speed of that curve. *Note:* curve.json can switch it off.  
  2026-10-26 to 2026-10-27. Commits 5e84b504 8145b1df cf351385. Code `vtsc_controller.py:_no_accel_curve`. Tags noaccelcurve2pnw.

- <a id="f106"></a>**F106 Curve speed: no early acceleration while the curve tightens** (ported, Raven)  
  After the apex the car waits with the acceleration while the curve ahead still gets tighter, for 5 s at most. *Note:* curve.json can switch it off.  
  2026-09-29. Commits ed6080a2 b6a0e317. Code `vtsc_controller.py:_release_freeze`. Tags vtscfloor2pnw.

- <a id="f107"></a>**F107 Curve speed: nothing left over after cruise off** (ported, Raven)  
  The car ignores map curves that it has passed. When cruise is off, all held curve speeds are cleared, so an old curve cannot brake the car after the next engage.  
  2026-09-30. Commits df0ebcc2 6b789798 f57372d9 3fa76e11 ed04d209. Code `vtsc_controller.py:_drop_latched`. Tags vtscpass2pnw.

- <a id="f108"></a>**F108 Curve speed: the curve database decides before the map** (ported, Raven)  
  At a curve with a good learned value, that value decides. At a curve that was never driven the limit is 1.15 times the posted limit. In all other cases the map slowdown of 10 mph stays. *Note:* curve.json can switch it off.  
  2026-10-01. Commits cecd8d6d 9d9de83b 00b58cd8. Code `vtsc_controller.py:_db_first_inputs`. Tags dbfirst2pnw.

- <a id="f109"></a>**F109 Curve speed: the hold at the apex follows the curve** (ported, Raven)  
  At the apex the held speed goes down with the need of the curve. Before, it could stay too high. *Note:* curve.json can switch it off.  
  2026-10-01. Commits 4c48ef40 788010a4. Code `vtsc_controller.py:hold_envelope`. Tags vtschold2pnw.

- <a id="f110"></a>**F110 Curves of the Model S: more careful from 80 mph** (ported, Raven)  
  From 80 mph the Model S takes curves at 3.3 m/s2 and not at 3.6. The steering limits can be set per car, and the speed of a curve follows them.  
  2026-09-30 to 2026-10-26. Commits 83c152e3 c0b4bd44 5cb56be9 d797693d d0d0ebb2 30ca9db8. Code `lib/pnw_vehicle.py:curve_lat_a_hi`. Tags curvehi2pnw latcar2pnw latmargin2pnw.

- <a id="f111"></a>**F111 Curves with a weight on the steering wheel** (ported, Raven)  
  A weight on the wheel moves the learned steering angle and leaves less angle to one side. Curves to that side get a lower speed, with a margin of 0.1 m/s2. *Note:* The alert about the weight is its own entry.  
  2026-10-26 to 2026-10-27. Commits 32b1fe23 d9abdaf5 923cb946. Code `ww_price_pnw.py:offset_speed`. Tags wheelweight2pnw.

- <a id="f112"></a>**F112 Curves: the Lightning goes slower, more so downhill** (ported, Lightning)  
  The steering of the Lightning is weaker, so its curve speed is lower: 1 mph less up to 30 mph, 5 mph less between 45 and 62 mph, 1.5 mph less from 75 mph. Downhill it takes off more. The sum is 15 mph at most. *Note:* All values can be set in /data/pnw/curve.json.  
  2026-07-11. Commits 175cc193 4ffc7375 19dbd641 14da3d28 de73e7bd. Code `lib/pnw_vehicle.py:curve_speed_penalty_ms`. Tags curveslow-lightning descentcurve2pnw icbmalign2pnw.

- <a id="f113"></a>**F113 ICBM: curve slowdown with the truck's own cruise** (ported, Lightning)  
  With Ford's own cruise control openpilot cannot brake. So the comma lowers the set speed with button presses before a curve, one step of the cluster (1 mph or 1 km/h) per press, and back up after it. One press is 100 ms, the next one comes 300 ms later at the earliest. It presses only while cruise is on and ignores a command older than 2 s. It runs with CES on. *Note:* Used with stock cruise. With Alpha Long the speed plan does the slowdown. *Row:* "CES Mode" (`CESMode`, default Off). *Other settings:* `IcbmTarget`.  
  2026-07-10 to 2026-08-11. Commits 63132bb7 7ea3dfd8 432c9981 db8b3913 7a8248a0 379b34c3 801c77e6 c65152b7 5ba5e080. Code `ces_pnw.py:_icbm_step`, `icbm_pnw.py:decide_press`. Tags icbm2pnw.

- <a id="f114"></a>**F114 ICBM: the driver's set speed comes back after the curve** (ported, Lightning)  
  After the curve the set speed goes back up, but only when the truck itself lowered it. It waits 3 s after the curve (1 s when the way is clear), and 1 s after the last lowering press. It stops when the driver changes the set speed. The try ends after 45 s. *Note:* Used with stock cruise. With Alpha Long the speed plan does the slowdown.  
  2026-07-12. Commits fbc34dc5 abd9477a 808f5733. Code `ces_pnw.py:_restore_target`, `icbm_pnw.py:RestoreGuard`. Tags icbmrestore2pnw.

- <a id="f115"></a>**F115 Known bad curves: own limit per car and direction** (ported, both cars)  
  A file on the device can hold a lower limit for up to 50 curves, per car and per direction. When the file is broken, all curves use 2.8 m/s2 and the log says so.  
  2026-09-29 to 2026-12-10. Commits 8a955b8d 848d115f 9ada1c1d b7287cc9 da1e5b7e cf6f6c65. Code `curve_brain.py:Overrides`. Tags ovrcar2pnw curvebrain2b2pnw.

- <a id="f116"></a>**F116 Left curves: extra slowdown of the Lightning removed** (ported, Lightning)  
  At first the truck took left curves 15 % more carefully. A measuring error had caused that rule, so the factor is now 1.0 and left and right are the same.  
  2026-09-24. Commits fa47790d 6d309cad a538e0ed 4594a94f 0ae2b37e. Code `lib/pnw_vehicle.py:left_factor`. Tags noleftdoc2pnw noleftfactor2pnw.

- <a id="f117"></a>**F117 Map curves always count** (ported, both cars)  
  The factor that raises map speeds can no longer hide a curve that the map marks. Such a curve gets a slowdown of about 10 mph, with a limit on how deep it goes. *Note:* On the Model S the curve database now decides first (own entry).  
  2026-08-17. Commits 62a51a47 2940e032. Code `vtsc_constants.py:MAP_MIN_SLOWDOWN`. Tags curvefloor2pnw.

- <a id="f118"></a>**F118 Map curves measured from the real speed** (ported, Raven)  
  The 10 mph of a map curve are counted from the lower of the set speed and the real speed. With a high set speed the car still slows down enough. *Note:* curve.json can switch it off.  
  2026-10-01. Commits 6a5e4fa0 fd2d8cd8 a0372787 0bda2336. Code `vtsc_pnw.py:notch_reference`. Tags vtscnotch2pnw.

- <a id="f119"></a>**F119 Rain: slower in curves** (ported, both cars)  
  You tell the car that the road is wet. Light takes 3 mph off the curve speed and Heavy 5 mph. It changes curves only. *Note:* The values can be set in /data/pnw/rain.json. *Row:* "Rain slowdown" (`RainMode`, default None).  
  2026-07-12 to 2026-09-24. Commits 0390f1ca 13518480 329901e5. Code `lib/pnw_vehicle.py:RainMode`. Tags rain2pnw.

- <a id="f120"></a>**F120 Sharp curves: slowest at the entry** (ported, both cars)  
  The car reaches the curve speed 2.5 s before the sharpest point, first by lifting off, then by braking. For curves under 67 mph it may brake more firmly. *Note:* Only with openpilot longitudinal.  
  2026-06-29. Commits 39997887. Code `vtsc_constants.py:APEX_FINISH_S`. Tags sharpcurve2pnw.

- <a id="f121"></a>**F121 Winding road downhill: one steady lower speed** (ported, both cars)  
  On a slope of 2 degrees or more with at least three curves ahead, the car keeps a steady speed, down to 82 % of the set speed. *Note:* Only with openpilot longitudinal.  
  2026-07-11 to 2026-09-14. Commits 14da3d28 da0741eb 041a4213 a8a923d8. Code `vtsc_controller.py:twisty_section_cap`. Tags descentcurve2pnw twistyr2pnw.

### Speed limits

- <a id="f122"></a>**F122 Auto speed reduce: slow down for lower speed limits** (ported, both cars)  
  With Police+Limits the car slows down when the posted limit drops. It uses the same percent over the limit that you had before. It can only lower the speed, never below 10 mph, and changes by 1.0 m/s2 at most. It keeps the last limit for 5 s when the map has a gap. *Row:* "Auto speed reduce" (`AutoSpeedReduce`, default Off). *Other settings:* `SpeedAdjustStatus`.  
  2026-07-14 to 2026-08-11. Commits a05ba638 6dd87445 3968f6fe a88f8696 3f8df8df 0d8e3c10 5ba5e080. Code `speedadjust_controller.py:_limit_drop_cap`. Tags speedadjust2pnw speedanchor2pnw.

- <a id="f123"></a>**F123 Gas pedal during a speed limit slowdown keeps your speed** (ported, Raven)  
  Press the gas during a slowdown for a limit, and the car keeps the speed at which you let go until the limit changes. The press must last 0.3 s. *Note:* Needs Auto speed reduce at Police+Limits. *Row:* "Disable Gas Speed Hold" (`DisableGasSpeedHold`, default off).  
  2026-12-24. Commits a153f81f 5d056a39. Code `speedadjust_controller.py:_gas_hold`. Tags gashold2pnw.

- <a id="f124"></a>**F124 ICBM: speed limits, police and curves share the set speed presses** (ported, Lightning)  
  With Ford's cruise control the limits of Auto speed reduce are reached by presses on the set speed too. Curves, speed limits and police can ask for a lower set speed at the same time: the lowest target wins, and only one piece of code presses the buttons. *Row:* "Auto speed reduce" (`AutoSpeedReduce`, default Off). *Other settings:* `SpeedAdjustTarget`.  
  2026-08-11. Commits 074c65f4 54a4b001 5ba5e080 69b3753c 442d4212 5065c199 0d8e3c10. Code `speedadjust_controller.py:_publish_target`, `icbm_pnw.py:arbitrate`. Tags speedadjust-exec2pnw speedadjust-pilot2pnw.

- <a id="f125"></a>**F125 mapd suggested speed as a speed cap** (ported, both cars)  
  The map program can suggest a speed. When it does, 2 m/s or more, the plan takes it as an upper limit. It is off in the default map settings. *Note:* Reduce only. *Other settings:* `MapdSettings`.  
  2026-06-22. Commits 4ce88205. Code `longitudinal_planner.py:MIN_MAPD_SUGGESTED_SPEED`.

- <a id="f126"></a>**F126 Slow down before a lower speed limit (only logs by default)** (ported, both cars)  
  The map knows the next limit. By default this only logs what it would do and does not change the speed. When it is made live, the car slows down before the sign, with 0.6 m/s2 and 3 s of lead time. *Note:* LimitAheadMode is 1 (log only). 2 makes it live. It has no row in the settings. *Row:* "Auto speed reduce" (`AutoSpeedReduce`, default Off). *Other settings:* `LimitAheadMode` `NextMapSpeedLimit`.  
  2026-09-24. Commits 855e9132 f77ea930. Code `speedadjust_controller.py:_la_step`. Tags limitahead2pnw.

- <a id="f127"></a>**F127 Speed limit drop: a wrong map value must stay 2 s** (ported, both cars)  
  A lower limit counts after 2 s and a higher one after 3 s. A short jump in the map does not brake the car.  
  2026-08-17. Commits ca9a8e83. Code `speedadjust_controller.py:_read_speed_limit`. Tags freshness2pnw.

- <a id="f128"></a>**F128 Speed limit drop: exactly the new limit when you were not over** (ported, both cars)  
  Were you at or under the old limit, the car goes to exactly the new limit. Were you over it, it keeps the same percent over. *Row:* "Auto speed reduce" (`AutoSpeedReduce`, default Off).  
  2026-09-24. Commits afbf4c81 0d240530. Code `speedadjust_controller.py:_limit_drop_cap`. Tags limitdropexact2pnw.

- <a id="f129"></a>**F129 Speed limit drop: set once, then forgotten** (ported, both cars)  
  A lower zone sets your speed once. At the end of the zone the car does not speed up by itself with the stock cruise. A curve inside the zone goes back to the zone speed. *Row:* "Auto speed reduce" (`AutoSpeedReduce`, default Off).  
  2026-09-13. Commits e5c155ff 5eb5fd48 64b707ec. Code `speedadjust_controller.py:_end_zone`. Tags sanorestore2pnw sazoneset2pnw.

- <a id="f130"></a>**F130 Speed limit from the truck's camera (signs)** (ported, Lightning)  
  The truck's own camera reads speed limit signs, and openpilot takes the value from the car network. It counts beside the map limit: a lower sign after 3 s, a higher one only when the map has no limit for 10 s. A value older than 2 s is not used. It is used in the USA only, and signs under 15 mph are ignored. *Note:* The value moved to the message carStatePnw. When that message is late or invalid, the map limit is used and the log says so. *Row:* "Disable Ford Camera Speed Limit" (`DisableFordSignSpeedLimit`, default off).  
  2026-09-27 to 2026-10-01. Commits 1fa40d96 7241248f dcaf2bbe 067b7803 60db827c. Code `sign_limit.py:SignLimitSelector`, `ford/carstate.py:_sign_speed_limit`. Tags fordtsr2pnw.

- <a id="f131"></a>**F131 Speed limit sign and red banner on the screen** (ported, both cars)  
  Shows the speed limit of the map beside the set speed. When a lower limit is really there for 2 s and you are more than 30 % over it, a red banner blinks for up to 6 s. After 5 s without the map program the sign goes away. *Row:* "No Speed Limit Display/Warning" (`NoSpeedLimitDisplay`, default off). *Other settings:* `ShowRoadName`.  
  2026-06-01 to 2026-11-29 (First built on 2026-06-01 on the older xnor base (branch mapd2xnor); in this line since 2026-06-22). Commits 4ce88205 7df335de ca9a8e83 de119770 e3590707 7138e9a5. Code `speed_limit.py:SpeedLimitRenderer`. Tags mapd2pnw mapd2xnor mapsl2pnw.

- <a id="f132"></a>**F132 Speed slowdown starts at once** (ported, both cars)  
  With openpilot longitudinal a new slowdown begins at the real speed and not at the higher set speed. Before, the first seconds had no effect.  
  2026-12-24. Commits 679c3d13. Code `speedadjust_controller.py:_cap_impl`. Tags capwind2pnw.

- <a id="f133"></a>**F133 Speed slowdown: your own button press wins** (ported, both cars)  
  When you change the set speed yourself during a slowdown, the slowdown ends and does not come back for the same limit or police report. With the truck's own cruise only a press against the direction of the slowdown counts.  
  2026-08-16. Commits 7a22129f 7c0c9272. Code `speedadjust_controller.py:_is_own_actuation`. Tags setnudgeoverride2pnw.

### Steering and lane changes

- <a id="f134"></a>**F134 Angle steering: correct curvature report while the driver steers** (ported, Lightning)  
  Angle mode sends a hidden "shadow" curvature that the panda checks. While the driver steers, this value now comes from the measured curvature, so steering comes back without a blocked message.  
  2026-08-10. Commits 4d98ae7b 883ad608 2f594c62. Code `fordcan_pnw.py:shadow_curvature`.

- <a id="f135"></a>**F135 Angle steering: full lock never goes to the wrong side** (ported, Lightning)  
  A path angle above the range of the message wrapped around and went out to the other side. The value now stops at 0.5 rad on both sides. *Note:* The port has the same fix (its own commit e225790a). In the replay of 497 truck segments only 15 messages differ from 3devpnw, and those are the wrong-side messages.  
  2026-12-27. Commits fd3d6fed c0040467. Code `lateral_angle_pnw.py:FORD_DBC_PATH_ANGLE_MAX = 0.5`. Tags pathwrap2pnw.

- <a id="f136"></a>**F136 Angle steering: short release when the steering motor is stuck** (ported, Lightning)  
  The Ford steering computer can stay stuck at its limit. After 0.5 s openpilot lets go for 300 ms, at most 3 times, with 2 s between them. It does not do this in a curve (path angle above 0.10 rad).  
  2026-07-19 to 2026-09-05. Commits 05938869 534d4486 e8a361e7. Code `lateral_angle_pnw.py:_STALL_BLIP_FRAMES`. Tags blipguard2pnw.

- <a id="f137"></a>**F137 Angle steering: smoother exit from curves** (ported, Lightning)  
  There is no release pulse while the wheel turns back at the end of a curve (for at most 3 s). The limit on the difference to the measured curvature works above 9 m/s only, as in the panda. An earlier unwind is computed and logged, but not used.  
  2026-10-22. Commits 13396ff2 72ad413c c29ff553 0417422c cbeefbe6 a1796a29. Code `lateral_angle_pnw.py:_EXIT_EPISODE_MAX_S`. Tags curveexit2pnw.

- <a id="f138"></a>**F138 Angle steering: tuning file on the device** (ported, Lightning)  
  The file /data/pnw/angle_tuning.json changes the gains without new software. A value outside its limits is replaced by the default and logged. The default gains are 0.95 and 0.95, with anchors at 15 and 70 mph.  
  2026-07-19. Commits 95b0892b e9a405e6. Code `angle_tuning_pnw.py:load_angle_tuning`. Tags angle2pnw.

- <a id="f139"></a>**F139 Bad model output never steers the Ford** (ported, Lightning)  
  A model message with an invalid number, or a dead or short one, is dropped. For at most 5 frames (0.25 s) the last good one is used, then steering goes neutral. It is logged.  
  2026-11-24. Commits 7d1f61f5 8c438411 2f15a049. Code `fordlat_pnw.py:FiniteModelGate`. Tags bp71items2pnw.

- <a id="f140"></a>**F140 Cooperative steering: the wheel gives way when you push** (ported, Raven)  
  Push on the steering wheel and openpilot moves its line toward your push, in place of holding against your hands. It starts at 0.5 Nm and is full at 3.0 Nm. The yield is at most 12 degrees of steering wheel and 1.5 m/s2 of side force, fades away in some seconds if you keep pushing, and goes back when you let go. *Note:* Idea from Penduras. A push of more than about 3.1 Nm still switches the steering of the car off, as before. Only a log until 2026-09-27. *Row:* "Disable Cooperative Steering (Tesla)" (`DisableCoopSteer`, default off).  
  2026-09-07 to 2026-09-28. Commits 4b706740 ec6dd71a 1fb29be8 841a4bd0. Code `coopsteer_pnw.py:COOP_FULL_NM`. Tags coopsteer2pnw coopsteer-shadow2pnw coopsteerfix2pnw.

- <a id="f141"></a>**F141 Excessive steering check: fewer false stops, and a log line** (changed, both cars)  
  The check that stops openpilot when the car turns much harder than allowed now needs the steering angle to agree with the turn sensor. This stops false alarms from a loose device mount. When the two do not agree, one line goes to the log. *Note:* The check is now the one of the base. The log line is ours.  
  2026-12-20. Commits 51f51673 e308c082. Code `selfdrived/helpers.py:excessive_actuation_suppressed`. Tags actuation2pnw.

- <a id="f142"></a>**F142 Ford angle steering (BluePilot 7.0 method) and the toggle No Ford Angle Steering** (ported, Lightning)  
  openpilot steers the Lightning with the path angle signal: angle = curvature x speed x a factor. Curvature and its rate stay at 0. It holds curves better than the stock curvature mode, and it runs by default. The toggle goes back to the older curvature steering. The change is used from the next start of the car, and the row is grey on the Tesla. *Note:* The method comes from BluePilot. FordAngleLateral is only a mirror of the toggle. The curvature mode has no recorded drive on the new version: make a short test drive before use. *Row:* "No Ford Angle Steering" (`NoFordAngleSteering`, default off). *Other settings:* `FordAngleLateral`.  
  2026-07-18 to 2026-09-05. Commits 05938869 5eea429f 95b0892b eaf6f910 ef765165 a7d47adb 1e3a7b00 8720c7a9 113347c6 e9a405e6 efbc6555. Code `lateral_angle_pnw.py:LateralAngleExt`, `toggles.py:NoFordAngleSteering`. Tags angle2pnw angleenable angleship.

- <a id="f143"></a>**F143 Four-signal steering for the Ford (BluePilot)** (changed, Lightning)  
  With angle steering off, the Lightning uses all four steering signals of the truck: offset, angle, curvature and curvature rate. If this code fails, openpilot logs it and goes back to stock Ford steering. *Note:* Changed in the port: it does not steer in a human turn or at the reset at standstill, its state is cleared then, and a neutral message goes out before the fallback. No drive with it was recorded, so it needs a short test drive. *Row:* "No Ford Angle Steering" (`NoFordAngleSteering`, default off).  
  2026-07-11 to 2026-12-27. Commits 14b0caac 19ad2728 deba3bd4 723e6b29 4353661e ea93519d 98956eca ec8cfad2. Code `lateral_curv_pnw.py:LateralCurvExt`. Tags fordsafety2pnw.

- <a id="f144"></a>**F144 Hands alert before a sharp turn** (ported, Lightning)  
  The screen shows "Keep hands ready: sharp turn" about 2 s before a curve with a radius of 50 m or less, at 3 to 15 m/s, when the lane lines are hard to see. It comes again after 10 s at the earliest. *Row:* "Disable Sharp-Turn Hands Alert" (`DisableSharpTurnHandsAlert`, default off).  
  2026-10-23. Commits fa761c04. Code `sharp_turn_pnw.py:SharpTurnHands`. Tags handsready2pnw.

- <a id="f145"></a>**F145 Human turn: openpilot lets go when the driver turns sharply** (ported, Lightning)  
  When the driver turns the wheel more than 45 degrees for 1.5 s, openpilot stops its steering request and starts again after the turn. If the wheel was already turned that far, the time is 3 s. *Note:* Angle steering uses this file. The simpler Ford steering uses HumanTurnHold in fordlat_pnw.py.  
  2026-07-11. Commits 0ce08fb6 c772c6be. Code `human_turn_pnw.py:HumanTurnDetector`. Tags fordlat2pnw.

- <a id="f146"></a>**F146 Invalid numbers never reach the steering** (changed, both cars)  
  A steering or gas command that is not a number is replaced by a safe value and logged, on both cars. Before, it could become full lock or stop the car program. *Note:* New in the port (opendbc commit 98f8dd27).  
  2026-12-27. No own commit in 3devpnw. Code `ford/carcontroller.py:_finite`.

- <a id="f147"></a>**F147 Lane centering: small correction to the middle of the lane** (ported, both cars)  
  Adds a small steering correction when the car is more than 0.08 m from the middle of the lane. It works only when the model sees both lines well (probability 0.6 or more, lane width 2.6 to 4.8 m). The correction is limited to 0.004 1/m, comes in slowly between 9 and 15 m/s, and lets go in 0.2 s when the blinker is on. It is on by default. *Note:* Idea and base code from StarPilot. The values can be changed in lanecenter_tuning.json on the device; the change is read within 1 s. *Row:* "Disable Lane Centering" (`DisableLaneCentering`, default off). *Other settings:* `LaneCenterStatus`.  
  2026-08-10 to 2026-09-05. Commits fcbb462e e0eb23cb ea552fb9 c52aa003 9a6def19. Code `lane_centering.py:LaneCenteringController`. Tags lanecenter2pnw lcroc2pnw lcramp2pnw.

- <a id="f148"></a>**F148 Lane change without a nudge on the wheel** (changed, both cars)  
  Put the blinker on and the car changes the lane after 0.75 s, with no push on the steering wheel. With the toggle ON you must push the wheel as in the base software. Works on the Tesla Model S and the F-150 Lightning, from 20 mph. *Note:* The base removed the end phase of a lane change. The port keeps the pause between two changes with an own timer of 1.0 s (AUTO_LANE_CHANGE_PAUSE), so a blinker that stays on does not start the next change at once. *Row:* "Nudge for Lane Change" (`NudgeForLaneChange`, default off).  
  2026-06-01 to 2026-06-22 (First built on 2026-06-01 on the older xnor base (branch auto2xnor); in this line since 2026-06-22). Commits f7a8c5cd. Code `desire_helper.py:AUTO_LANE_CHANGE_DELAY`. Tags auto2pnw auto2xnor.

- <a id="f149"></a>**F149 Lane change: a blinker from before engaging does not start one** (ported, both cars)  
  When the blinker is already on, or a hand already pushes the wheel, while openpilot is switched on, this does not start a lane change. A new blinker or a new push is necessary. *Note:* The part for the hand on the wheel comes from openpilot; the part for the blinker is ours.  
  2026-12-20. Commits 51f51673 e308c082 77a022cc. Code `desire_helper.py:blinker_predates_active`. Tags lcengage2pnw.

- <a id="f150"></a>**F150 Lane change: automatic only on highways** (ported, both cars)  
  The automatic lane change works only on a freeway or trunk road of the map. When the map has no answer it needs 45 mph, and it switches off again below 42 mph. The map answer is used for at most 5 s. On other roads you must push the wheel. *Other settings:* `MapHighwayClass`.  
  2026-08-16. Commits 80d80c33 a0b5ea08 fa4ad586. Code `desire_helper.py:HIGHWAY_MIN_SPEED`. Tags nudgelesshighway2pnw.

- <a id="f151"></a>**F151 Lane change: not toward the edge of the road** (ported, both cars)  
  No automatic lane change starts when the model sees the road edge on that side (probability 0.6 or more, less than 3.7 m of space). The screen then says "Road Edge: Steer to Change Lanes". You can still change the lane with a push on the wheel. *Note:* Idea from sunnypilot.  
  2026-11-24 to 2026-12-20. Commits 218eeeec b07d02d0 90519cb3. Code `road_edge_pnw.py:RoadEdgeLaneChange`. Tags roadedge2pnw.

- <a id="f152"></a>**F152 Lane keeping message at 40 Hz together with angle steering** (ported, Lightning)  
  In angle mode the lane keeping message goes out just before each steering message, at 40 Hz. So the panda always judges the angle with a fresh shadow curvature.  
  2026-12-20. Commits a9e131d5 ff53052e. Code `ford/carcontroller.py:own_lka_frame_wanted`. Tags lkafwd2pnw.

- <a id="f153"></a>**F153 Predicted curvature: less late steering out of a turn** (ported, Lightning)  
  The command is a mix of 60 % of the curvature that the planner wants and 40 % of the one that the model expects 0.2 s later. It works above 9 m/s. *Note:* Idea from BluePilot. It is now a reserve: it runs only when both angle steering and the four-signal steering are not active.  
  2026-07-11. Commits 2baaeec0 bbe5e89f. Code `ford/carcontroller.py:PC_BLEND_RATIO = 0.40`. Tags fordlat2pnw.

- <a id="f154"></a>**F154 Side force limit: more steering in curves at lower speed** (ported, both cars)  
  The base software limits the planned sideways acceleration to 3.0 m/s2 at all speeds. This feature allows 6.0 m/s2 up to 50 mph, 5.0 at 60 mph, 4.0 at 70 mph and 3.0 from 80 mph, when a valid limits file is on the device. Without the file, or with a bad file, the limit is the 3.0 of the base. The limit changes by at most 4.0 m/s2 in one second.  
  2026-08-11 to 2026-08-12. Commits b7c868c6 050238e3 f919790b 32f697d5 a63fde26. Code `drive_helpers.py:lat_accel_limit`. Tags lataccel2pnw.

- <a id="f155"></a>**F155 Side force limit: own limits for each car** (ported, both cars)  
  The limits file can hold a different table for each car, so a value for the truck does not change the Tesla. A misspelled car name in the file is reported in the log. A car with its own table does not get the extra 0.3 m/s2 margin of the curve code.  
  2026-09-30. Commits 83c152e3 c0b4bd44 5cb56be9 b557bc5c. Code `drive_helpers.py:lat_accel_report_platform`. Tags latcar2pnw latmargin2pnw curvebrain2pnw.

- <a id="f156"></a>**F156 Steering limit: Take Control only for a real limit** (ported, Lightning)  
  In angle steering mode the truck cannot follow the model exactly in small curves, and this gave false "Take Control" alerts. Now the alert needs a demand of more than 2.2 m/s2 (before 1.0). An angle error of 10 degrees, or 2.0 s without improvement, still gives the alert at any demand.  
  2026-10-14. Commits 6dc4c9a2 501dd7a5 1af89be3. Code `selfdrived.py:steer_sat_verdict`. Tags steersatfloor2pnw.

- <a id="f157"></a>**F157 Steering limit: Take Control when the truck's steering computer is at its limit** (ported, Lightning)  
  The Ford steering computer reports itself when it can give no more steering. When it does and the truck is really running wide (0.4 m/s2 less than asked for 0.5 s, or 0.1 m from the outer line for 0.3 s), openpilot tells the driver to take control. *Note:* Idea from BluePilot.  
  2026-12-20. Commits 7ee696b7 159f1aa9 c966ccd9 0207585d 9b7bf132. Code `steer_limit_pnw.py:SteerLimitPnw`, `card.py:pscmLatCtlLim`. Tags pscmtakecontrol2pnw.

### Steering-only mode (MADS)

- <a id="f158"></a>**F158 Steering only: cancel after a too high set speed** (retired, Lightning)  
  openpilot switched the cruise control off when its own button press gave a speed more than 3 mph too high. The owner removed this; the difference is only written to the log. *Note:* Removed on the owner's wish. The message number of the old alert stays reserved.  
  2026-09-14. Commits 52b6fc8a. Tags nosetcancel2pnw.

- <a id="f159"></a>**F159 Steering only: loud alarm when the panda takes the steering away** (ported, both cars)  
  When openpilot thinks that it steers but the panda no longer permits it for 2 s, the driver gets "TAKE CONTROL IMMEDIATELY" with the loudest sound. A panda with other firmware or a short answer does not cause a false alarm.  
  2026-09-05 to 2026-09-07. Commits 928a314a 6f6a8667 fc659904 1a63ff09. Code `events.py:madsControlsMismatchLateral`. Tags madsheartbeat2pnw.

- <a id="f160"></a>**F160 Steering only: no chimes when only the speed control changes** (ported, both cars)  
  No engage or disengage sound when the car changes between full control and steering only. A full stop of openpilot still gives the sound.  
  2026-09-13 to 2026-10-01. Commits 15a4786d acc42b5a. Code `madsquiet_pnw.py:MadsQuiet`. Tags madsquiet2pnw.

- <a id="f161"></a>**F161 Steering only: old switch "No disengage on brake"** (retired, both cars)  
  The first version of this idea was a hidden switch that kept openpilot on during a brake press without a check in the panda. *Note:* Removed because it was a real hazard. "Disengage on brake" and the check in the panda replace it.  
  2026-09-06. Commits da3e6046. Tags nobrakekey2pnw.

- <a id="f162"></a>**F162 Steering only: the driver camera still watches** (ported, both cars)  
  Driver monitoring counts steering only as "openpilot is on", so alerts for looking away and for sleep come as in full control.  
  2026-09-05 to 2026-12-20. Commits 926c20e6 17df05f0. Code `dmonitoringd.py:madsState`. Tags madsop2pnw.

- <a id="f163"></a>**F163 Steering only: the ON/OFF button does nothing while you press the gas** (ported, both cars)  
  A press on the cruise ON/OFF button is ignored for the full stop while the driver presses the accelerator. This stopped unwanted full stops while the driver was only accelerating.  
  2026-09-15. Commits 341e1ee1. Code `mads_pnw.py:off_request_gas_input`. Tags onoffgas2pnw.

- <a id="f164"></a>**F164 Steering-only mode on the Raven** (ported, Raven)  
  The panda in the comma may keep the steering of the Raven through a brake press. The second panda in the car does not have this permission. *Row:* "Disengage on brake" (`DisengageOnBrake`, default off).  
  2026-09-28. Commits c0d12514 c53bae6e 22d2a544. Code `safety.h:mads_capable`. Tags teslamads2pnw.

- <a id="f165"></a>**F165 Steering-only mode: a brake signal that arrives late does not stop the steering** (ported, both cars)  
  The cruise control can stop some milliseconds before the brake pedal signal arrives (measured on the truck: 321 and 361 ms). openpilot waits up to 450 ms for it, or 750 ms when the panda already confirmed the steering. The panda itself keeps the steering when the brake follows within 600 ms. So a normal brake press ends in steering only and not in a full stop of openpilot. *Note:* A fault inside this time stops the steering.  
  2026-09-06 to 2026-09-24. Commits 5a993719 a1f745a7 3c7592b6 668607ca 4cada51f 9500e309 0dae2c85. Code `mads_pnw.py:panda_lateral_view`, `mads.h:MADS_BRAKE_RELATCH_US`. Tags madsbrakerace2pnw madsbrake2pnw.

- <a id="f166"></a>**F166 Steering-only mode: a second watchdog in the panda** (changed, both cars)  
  openpilot sends the panda a separate sign of life for steering. Without it the panda ends steering after 3 checks of one second. openpilot also sees when the panda has ended steering. *Note:* Changed in the port: a paused steering state and the late brake window need the sign of life too.  
  2026-09-05 to 2026-12-27. Commits 8365cc32 b03d71d0 c5e431e1 928a314a 6f6a8667 fc659904 1a63ff09. Code `mads.h:mads_heartbeat_check`. Tags madsheartbeat2pnw.

- <a id="f167"></a>**F167 Steering-only mode: cruise comes back by itself after a brake (Resume press)** (ported, Lightning)  
  After you brake and let go, openpilot switches the cruise control on again with your old speed. It waits 0.5 s to 3.0 s after the brake, needs at least 5 m/s and enough space to the car in front (2 s and 20 m), and tries for at most 20 s. Two brake presses within 1 s cancel it. The car code then presses Resume once; it does not use an offer that is older than 0.5 s. *Row:* "Disengage on brake" (`DisengageOnBrake`, default off). *Other settings:* `MadsResumeTarget`.  
  2026-09-06. Commits 7569781e 9c2c88f5 32049e5f 212c7e21. Code `madsresume_pnw.py:MadsResumeBrain`, `icbm_pnw.py:ResumePress`. Tags madsresume2pnw brakeretry2pnw.

- <a id="f168"></a>**F168 Steering-only mode: one button or stalk push switches everything off** (ported, both cars)  
  One press on the truck's cruise ON/OFF button, or one push of the Tesla cruise stalk, stops speed control and steering together. The screen says "Cruise off / openpilot off - press SET or RES to turn back on". A pull of the Tesla stalk starts cruise again. A stalk value that the car marks as invalid is ignored.  
  2026-09-06 to 2026-09-29. Commits 68a3c002 cd03ba91 88bf5d8f fdaad201 df77bba0 bfce4ac9 7579a70a 66439dfd a071387d. Code `mads_pnw.py:off_request_latches`, `ford/carstate.py:ButtonType.mainCruise`, `tesla/carstate.py:stalk_button_code`. Tags onebutton2pnw teslastalk2pnw teslastalk2b.

- <a id="f169"></a>**F169 Steering-only mode: the accelerator sets the new speed (SET press)** (ported, Lightning)  
  After a brake, accelerate with the pedal and let go: openpilot presses SET and the cruise control starts at the speed you drive then. It waits 0.5 s when your foot was still on power and 1.0 s else, so a stop with the brake wins. Only the first press after a brake counts, and a press that stays below 5 m/s does not. The car code also reports the driver's own Resume and Set presses.  
  2026-09-06 to 2026-09-15. Commits 7579a70a 88bf5d8f 271a4b7d 11388568 d46ba613 6cd0ce7c d5ca7811 03c9c30b 3b07240c d444e38b b92c798e b1288f50 63278b8f d7409df4 efaf4591 03948085 5f04847a db1bc5ed. Code `madsresume_pnw.py:MadsResumeBrain`, `ford/carcontroller.py:_resume_button`. Tags gasset2pnw engagegoal2pnw gassetwait2pnw gassettel2pnw units2pnw.

- <a id="f170"></a>**F170 Steering-only mode: the brake stops the speed control, steering goes on** (changed, both cars)  
  Press the brake and only the speed control stops; openpilot keeps steering. The screen says "Steering only" and the border is grey. It works on the Lightning and the Raven. With the toggle ON the brake stops both, as in the base software. The panda safety chip checks the steering on its own the whole time. *Note:* Changed in the port: a speed that does not agree between two messages, a bad checksum or a late message now also ends the steering. When messages from the car are invalid, the state says "late data" and no longer "driver". PandaMadsSafety is set by hand on the device. *Row:* "Disengage on brake" (`DisengageOnBrake`, default off). *Other settings:* `PandaMadsSafety`.  
  2026-09-05 to 2026-12-27. Commits cd14489d 926c20e6 c6fe44ce 7b7c7367 599947ac aad54601 c53bae6e e18d40cf 86b868a5 c0d12514. Code `mads_pnw.py:MadsPnw`, `mads.h:mads_update_control_state`. Tags mads2pnw madsop2pnw teslamads2pnw onetoggle2pnw.

### Driver monitoring

- <a id="f171"></a>**F171 Cabin camera: better picture for driver monitoring** (upstream, both cars)  
  The picture of the cabin camera goes through one more block of the camera chip, which gives driver monitoring a better image.  
  2026-07-08. Commits 110919c6. Code `bps_blobs.h`. Tags upstream2pnw.

- <a id="f172"></a>**F172 Driver monitoring: longer times to look away on highways, or everywhere** (changed, both cars)  
  Three settings. Default: vision alerts at 3, 5 and 11 s, wheel touch alerts at 15, 24 and 30 s. Highway: 30 s of looking away and 60 s of phone, only on a freeway or a one way road with 2 lanes or more, and for 90 s after it. Relaxed: 60 and 120 s, only when the owner unlocked it on the device. *Note:* Rewritten on the new monitoring code of openpilot. New lock: after 2 red alerts, or one red alert of 5 s, openpilot cannot be engaged for 1, 5, 15 and then 30 minutes. Before it was 10 red alerts or 30 s. *Row:* "Driver Monitoring" (`DmMode`, default Default (0)).  
  2026-07-08 to 2026-10-01. Commits 30da50f3 7031f4ef 264124c6 f596d27a 10ef8719. Code `policy_pnw.py:PnwDriverMonitoring`. Tags dmroad2pnw dmtext2pnw.

- <a id="f173"></a>**F173 Driver monitoring: low sun gives fewer false alerts** (changed, both cars)  
  With low sun the camera is unsure where you look. openpilot then waits 30 s before it changes to the wheel touch alerts. *Note:* 0.11.3 has a new camera model, so the limits of the base are used: phone 0.5 (before 0.6) and uncertainty 0.3 (before 0.45). Make a drive with low sun before this is final.  
  2026-07-06. Commits 2fc78f0f 8a692f27. Code `policy_pnw.py:PnwDriverMonitorSettings`. Tags glare2pnw.

- <a id="f174"></a>**F174 Driver monitoring: no relaxed times after the map lost the road** (ported, both cars)  
  When the map no longer knows the road, the road type, one way state and lane count are cleared, so the longer times end and do not stay by mistake. *Other settings:* `RoadContext` `MapOneWay` `MapLanes`.  
  2026-09-30. Commits e3590707. Code `test_dm_cleared_road.py`. Tags mapsl2pnw.

- <a id="f175"></a>**F175 Driver monitoring: own times in a file, and the command dm** (ported, both cars)  
  The file dm.json sets the times for the Highway and Relaxed settings, from 10 s to 4 hours. The command "dm" on the device shows and changes them. Without the file, or with a bad value, the strict times of the source are used. The file is read when the device starts.  
  2026-07-11 to 2026-07-12. Commits edd4dbe5 5afd380a 739330e4 e396b8bf e14f36a1. Code `dm_config.py`, `dm:dm_config`. Tags dm-variable.

- <a id="f176"></a>**F176 Driver monitoring: red alert slows the car at once** (ported, both cars)  
  When the driver does not react and the red alert starts, the car slows down immediately. The base software waits 5 s more.  
  2026-06-22. Commits eecc900e. Code `policy_pnw.py:noResponseForceDecel`. Tags dmon2pnw.

- <a id="f177"></a>**F177 Driver monitoring: separate counters and a fast recovery** (ported, both cars)  
  Looking away and using a phone have separate counters. When you look at the road again for 2 s, the counter is full again. When the camera loses the face there are 30 s before the alerts change to wheel touch.  
  2026-05-31 to 2026-10-01 (First built on 2026-05-31 on the older xnor base (branch dmon2xnor); in this line since 2026-06-22). Commits eecc900e 8a692f27 23fdf366. Code `policy_pnw.py:PnwDriverMonitorSettings`. Tags dmon2pnw.

- <a id="f178"></a>**F178 Driver monitoring: sleep detection with strict times** (changed, both cars)  
  Closed eyes have their own counter. It is always strict, also with the Highway or Relaxed setting. A value that cannot be read counts as asleep. The brake together with open eyes ends the alert. Sleep also stops you from engaging, and after 15 sleep alerts openpilot stays locked until the car is switched off and on. *Note:* The lock after 15 sleep alerts is new and comes from openpilot. So does the rule that a look into a turn is no distraction. *Row:* "Disable Sleep Detection" (`DisableSleepDetection`, default off). *Other settings:* `SleepDetectionStatus`.  
  2026-12-20. Commits 08e4c991 28db6c71 c99df518 b804fee7 f0e2c30d 1dd3be74 17df05f0. Code `policy_pnw.py:PnwDriverMonitoring`. Tags dm2pnw sleep2pnw dmturn2pnw dmstop2pnw.

### Police alerts

- <a id="f179"></a>**F179 Police ahead and a lower limit soon (no effect by default)** (ported, both cars)  
  When a lower speed limit lies between the car and the police report, the slowdown already aims at that lower limit + 5 mph. It works only when the slow down before a lower limit is live; by default that only logs. *Note:* Needs LimitAheadMode 2. The default is 1 (log only), so it has no effect with the default settings.  
  2026-10-01. Commits 35cdb620 216618b1 9e4e32a9 00b58cd8. Code `speedadjust_controller.py:_pol_ahead_tgt`. Tags policeahead2pnw.

- <a id="f180"></a>**F180 Police ahead: ease to the limit + 5 mph** (ported, both cars)  
  About 30 s before a police report the car slows to the posted limit + 5 mph. Without a known limit it does not slow down. The slowdown stays until the report is passed. *Note:* The slowdown is off by default; the row must be at Police or Police+Limits. *Row:* "Auto speed reduce" (`AutoSpeedReduce`, default Off).  
  2026-07-14 to 2026-09-29. Commits a05ba638 1ca141e8 cc036ae2 f0fcd785 b57f7ed8. Code `speedadjust_controller.py:_police_cap`. Tags speedadjust2pnw policecap2pnw policelatch2pnw policedist2pnw.

- <a id="f181"></a>**F181 Police ahead: how sure is the report** (ported, both cars)  
  Reports have a level of trust. Less sure reports are still shown, but only good ones slow the car. A failed read of the police data is logged.  
  2026-08-17 to 2026-09-14. Commits 7ce7de10 da0741eb a8a923d8 e70f5275. Code `speedadjust_controller.py:_read_police`, `location_servicesd.py:_say_once`. Tags policetier2pnw policer2pnw.

- <a id="f182"></a>**F182 Police alerts: blue banner POLICE AHEAD** (ported, both cars)  
  A blue banner "POLICE AHEAD" flashes when a confirmed police report is 0.5 mile ahead or less. It stops after 15 s for each report. An unconfirmed report gives no banner, only a line in the box. *Note:* Banner only, no sound: see the entry of the siren.  
  2026-06-28 to 2026-08-17. Commits ee09e41d d6d4893d 5c329434 a05ba638 7ce7de10. Code `location_services_status.py:_POLICE_BANNER_MAX_S`. Tags location2pnw policetier2pnw.

- <a id="f183"></a>**F183 Police on all fast roads, not only on freeways** (ported, both cars)  
  Reports are shown on each road where you drive fast enough. Off a freeway they are only shown, they do not slow the car.  
  2026-09-24. Commits 968e078a 2c33ad09. Code `location_servicesd.py:_police_payload`. Tags policemiss2pnw policeoffway2pnw.

- <a id="f184"></a>**F184 Police poll slows down only after repeated errors** (ported, both cars)  
  The device waits longer only after 3 failed questions in a row, and at most 15 minutes. A paid limit answer (402 or 429) makes it wait at once. A lost connection of our own does not count.  
  2026-08-31 to 2026-09-14. Commits 7ffe8593 20a98e2f. Code `location_servicesd.py:next_police_backoff`. Tags policebackoff2pnw policemiss2pnw.

- <a id="f185"></a>**F185 Police questions from 20 mph (test)** (retired, both cars)  
  For three days the questions started at 20 mph. *Note:* Set back to 45 mph on 2026-08-16.  
  2026-08-13. Commits e0cd5da0. Tags waze-gate20-2pnw.

- <a id="f186"></a>**F186 Police questions only at highway speed** (ported, both cars)  
  The device asks for reports each 60 s and only at 45 mph or more. It stops below 43 mph and looks at the speed again each 5 s. This keeps the cost of the paid source low.  
  2026-08-13 to 2026-08-17. Commits a5fc7ad9 db199ab8 2de55549 ca9a8e83. Code `location_servicesd.py:POLICE_GATE_MPH`. Tags wazespeedgate2pnw policefix2pnw.

- <a id="f187"></a>**F187 Police reports are kept after they leave the feed** (ported, both cars)  
  A report that disappears from the source stays for 45 minutes as "unconfirmed". Reports also stay on the screen while the questions are paused or fail, and the box says why they are not new.  
  2026-09-04 to 2026-09-24. Commits cc478036 03de92ca 9997c8e6 20a98e2f 47be7e21 968e078a. Code `location_servicesd.py:merge_retained_police`. Tags policeretain2pnw policemiss2pnw policeship2pnw.

- <a id="f188"></a>**F188 Police reports older than 20 minutes hidden (old rule)** (retired, both cars)  
  From 2026-07-01 to 2026-07-08 reports older than 20 minutes were not shown. *Note:* Removed after a week: the Waze app shows older reports too. Now the age is shown.  
  2026-07-01 to 2026-07-08. Commits 5c329434 3a6ed376. Tags location2pnw.

- <a id="f189"></a>**F189 Police reports on the driving screen** (ported, both cars)  
  The box "HAPPENING AHEAD" shows the nearest police report up to 15 miles ahead, with the distance, the age as "(N min)" and if it is on your side of the road. It shows red text when the source has an error and grey text when it waits for speed. *Note:* The toggle turns off the whole box: police, chargers and rest areas. *Row:* "Disable Location Services" (`DisableLocationServices`, default off). *Other settings:* `LocationServices`.  
  2026-06-27 to 2026-08-13. Commits 04742935 3111dfb3 13492c9d ee19608f 0565e31a 3a6ed376 9ecdab62. Code `location_servicesd.py:_line_police`. Tags location2pnw police2pnw waze-reason-display2pnw.

- <a id="f190"></a>**F190 Police source: daily limit and new provider** (ported, both cars)  
  Each device sends a short id to the server, so the server can stop a device that asks too often. The direct way uses the newer provider. After a "limit reached" answer the device does not go around the server.  
  2026-08-13. Commits 24914351 db199ab8 e2c627b3. Code `location_servicesd.py:_parse_proxy_body`. Tags wazespeedgate2pnw.

- <a id="f191"></a>**F191 Police source: first test version** (retired, both cars)  
  In June 2026 the device asked the police source directly, for a test. *Note:* Replaced by the shared server in the same summer.  
  2026-06-27. Commits 045b7678. Tags location2pnw.

- <a id="f192"></a>**F192 Police source: shared server without a key** (ported, both cars)  
  Reports come from our own small server, which asks Waze for all devices and stores the answer for a short time. A device with its own key can ask directly. The answer may be at most 30 minutes old.  
  2026-07-01 to 2026-08-13. Commits 13492c9d caccb03a c84680ae e65b671d 3b19b0ab. Code `location_servicesd.py:PoliceUpdater`. Tags wazeproxy2pnw.

- <a id="f193"></a>**F193 Police: colour shows how sure a report is** (ported, both cars)  
  A report is confirmed when it is younger than 10 minutes plus 10 minutes for each thumbs up. Confirmed is orange, unconfirmed is amber (lighter and more yellow), no police is green. Only confirmed reports flash the banner and can slow the car.  
  2026-08-17. Commits 7ce7de10. Code `location_servicesd.py:_police_tier`. Tags policetier2pnw.

- <a id="f194"></a>**F194 Police: nearest report first** (ported, both cars)  
  The nearest report is shown first. Reports under 1 mile always win. A report must be in front of you (90 degrees to each side, 15 more once it is shown) and goes away when you are 0.3 mile past it.  
  2026-07-06 to 2026-09-08. Commits ee19608f ca9a8e83 5ec331d8 5d456524 a94ca61f 471685bb. Code `location_servicesd.py:_PoliceRecede`. Tags police2pnw policenear2-2pnw freshness2pnw.

- <a id="f195"></a>**F195 Police: reports from the other side of the road** (ported, both cars)  
  A report that is surely for the other direction is not shown. When the direction is not known, the report is shown without a direction, because a missed report is worse than one too many.  
  2026-07-01. Commits 5c329434. Code `location_servicesd.py:_police_dir`. Tags location2pnw.

### Chargers and rest areas

- <a id="f196"></a>**F196 Charger box when a price drops** (ported, both cars)  
  A second box comes when the price at a charger ahead has just gone down by $0.05 per kWh or more. When several prices drop at the same time, it shows the biggest drop. It does not come when the first box told about the same drop in the last 2 minutes.  
  2026-12-01. Commits 0b613a8d e001c356. Code `charger_prices.py:change_offer`. Tags juicebox2pnw.

- <a id="f197"></a>**F197 Charger list from AFDC, November 2026** (ported, both cars)  
  The list of fast chargers was made new from the US government's AFDC data on 2026-11-29.  
  2026-11-29. Commits 412622c0. Code `ev_dc_fast.geojson`. Tags juiceprice2pnw.

- <a id="f198"></a>**F198 Charger price box CHEAPER CHARGING AHEAD** (ported, both cars)  
  On I-5 a steady green box comes for 15 s when a charger in the next 60 minutes of driving is at least $0.05 per kWh cheaper. It counts a wait of up to 20 minutes for a cheaper time and lists the 3 cheapest chargers on the way. The 15 s count only while the box can be seen; the red speed limit warning, the police banner and alerts of openpilot go first. *Row:* "Disable Charger Prices" (`DisableChargerPrices`, default off).  
  2026-11-29 to 2026-12-01. Commits 7138e9a5 08c7ed4a 0b613a8d e001c356 412622c0. Code `charger_prices.py:best_offer`, `location_services_status.py:_JUICE_SHOW_S`. Tags juiceprice2pnw juicebox2pnw.

- <a id="f199"></a>**F199 Charger prices on the charger line** (ported, both cars)  
  The charger line shows the present price per kWh and says when it changes, for example "($0.25 in 40m)". The price list is loaded once a day. After 48 h without a new list the box says that it is old. *Row:* "Disable Charger Prices" (`DisableChargerPrices`, default off).  
  2026-11-29. Commits 7138e9a5 08c7ed4a. Code `charger_prices.py:line_price`. Tags juiceprice2pnw.

- <a id="f200"></a>**F200 Chargers beside the road are not missed** (ported, both cars)  
  A charger within 2.5 miles is shown also when its angle to the road is large. Before, a charger directly at the exit could be left out.  
  2026-07-08. Commits 246eaa7b. Code `location_servicesd.py:EV_NEARFIELD_MI`. Tags location2pnw.

- <a id="f201"></a>**F201 Chargers go away when you have passed them** (ported, both cars)  
  A charger leaves the box when you are 1 mile past it.  
  2026-07-01 to 2026-07-06. Commits bb8c0d0e 0565e31a. Code `location_servicesd.py:_RecedeFilter`. Tags location2pnw.

- <a id="f202"></a>**F202 Chargers in the Tesla: Supercharger and others in turn** (ported, Raven)  
  In the Tesla the line changes every 4 s between the next Supercharger and the next charger of another network.  
  2026-07-01. Commits bb8c0d0e. Code `location_servicesd.py:EV_ALT_S`. Tags location2pnw.

- <a id="f203"></a>**F203 Chargers: fast chargers ahead** (ported, both cars)  
  The box shows the next DC fast charger of any network, with its name, power, distance and compass direction. On a freeway it must be within 1 mile of the road and up to 6 miles ahead. In town all within 3 miles count. *Note:* The list of all US fast chargers is part of the software. Networks are not filtered.  
  2026-06-27 to 2026-07-06. Commits 04742935 fa890c75 0987549a 3111dfb3 13492c9d 0565e31a. Code `location_servicesd.py:_pick_ev`. Tags location2pnw.

- <a id="f204"></a>**F204 Chargers: slow Level 2 chargers** (ported, both cars)  
  With this toggle the box also shows slow Level 2 chargers. Their list (about 3 MB) is downloaded only then. A slow one is hidden when a fast one is within 5 miles of it, and a fast one is preferred when it is at most 3 miles farther. *Row:* "Display slow Level 2 chargers" (`EvIncludeLevel2`, default off).  
  2026-06-28 to 2026-07-08. Commits ee09e41d 93599d73 e0729b26. Code `location_servicesd.py:_annotate_near_fast`. Tags location2pnw.

- <a id="f205"></a>**F205 Location Services toggle is opt-out** (ported, both cars)  
  Location services run by default. The toggle turns them off. *Note:* The old opt-in toggle LocationServicesEnabled is moved over once. *Row:* "Disable Location Services" (`DisableLocationServices`, default off).  
  2026-08-11. Commits fe50f2a3. Code `location_servicesd.py:DisableLocationServices`. Tags toggles-invert2pnw.

- <a id="f206"></a>**F206 Rest area distance in calm steps** (ported, both cars)  
  The distance to a rest area changes in steps of 1 mile when it is far and of 0.2 mile below 3 miles.  
  2026-06-28. Commits 7b1514fe. Code `location_servicesd.py:_line_static`. Tags location2pnw.

- <a id="f207"></a>**F207 Rest area list: missing places and directions** (ported, both cars)  
  Missing rest areas on I-5 were added, and rest areas that are on one side of I-5 only are shown only in that direction.  
  2026-09-24. Commits a0a47b51. Code `i5_rest_areas.json`. Tags restarea2pnw.

- <a id="f208"></a>**F208 Rest areas ahead** (ported, both cars)  
  The box shows the next rest area in your direction. The list has I-5, I-90, I-82, US 12 and US 95. Off these roads it looks up to 15 miles ahead and up to 1.5 miles beside the road.  
  2026-06-27 to 2026-07-08. Commits 04742935 2cba89e1 7b1514fe 13492c9d 56036e21. Code `location_servicesd.py:select_rest`. Tags location2pnw.

- <a id="f209"></a>**F209 Rest areas up to 50 miles ahead** (ported, both cars)  
  On a listed highway the next rest area is shown from 50 miles. The direction comes from the last miles that you drove, so a bend in the road does not change it, and a U-turn starts it new.  
  2026-10-01. Commits 6b741a0e 672ba1c1 252bf043. Code `location_servicesd.py:HeadingTrack`. Tags restfar2pnw.

### Maps and location

- <a id="f210"></a>**F210 Calibration, position and steering delay: fixes of openpilot** (upstream, both cars)  
  Better timing and noise values in the position filter, no learning in reverse, no false "Device Remount Detected" after the first calibration, and tighter limits for the learned steering delay (from 50 mph, at most 0.65 s, old values are dropped after a change). *Note:* Taken early from openpilot. All are part of 0.11.3.  
  2026-07-08 to 2026-12-20. Commits 00f46955 6175401c 86602268 ec9d83b7 20d523f9 4d690669 c90d93de. Code `lagd.py:MIN_VEGO`. Tags locodo2pnw calseed2pnw upstream2pnw locd2pnw.

- <a id="f211"></a>**F211 Calibration: bad camera poses are not used** (ported, both cars)  
  A camera pose from a lost or wrong model frame does not go into the calibration of the device mount.  
  2026-12-20. Commits a5000603 b46b2819. Code `calibrationd.py:sm.valid['cameraOdometry']`. Tags scarab2pnw.

- <a id="f212"></a>**F212 Curve table comes by itself** (ported, both cars)  
  The device looks once an hour for a new approved curve table and loads it over an unmetered network. It installs it only when the car is not driving, checks it first and keeps the last 5 tables. The toggle row shows the state. *Note:* No restart: the new table is used from the next start of the car. A table that was changed by hand is not overwritten. *Row:* "Disable Curve DB Auto-Install" (`DisableCurveDbAutoInstall`, default off). *Other settings:* `CurveDbAutoInstallStatus`.  
  2026-10-19. Commits 5c3e3554 40624893 93fd741c ed23fe26. Code `curvedb_updated.py:Updater`. Tags curvedbpull2pnw.

- <a id="f213"></a>**F213 Curve table swap that cannot lose the old table** (ported, both cars)  
  The new table is checked with the car's own loader, then exchanged in one step under a lock. If the live table is missing, the last backup comes back.  
  2026-10-19. Commits 5c3e3554 93fd741c ed23fe26. Code `swap.py:recover`. Tags curvedbpull2pnw.

- <a id="f214"></a>**F214 GPS place kept while parked** (ported, both cars)  
  After the ignition goes off, the last fresh position stays valid for the network choice. So the comma knows that it is at home also when the GPS is off.  
  2026-09-13. Commits fd91a95d. Code `network_arbiterd.py:_carry_parked_fix`. Tags gpscarry2pnw.

- <a id="f215"></a>**F215 GPS position only from a real fix** (changed, both cars)  
  A position is used only when the GPS receiver has a real fix, and it carries the time of the fix. Positions that were kilometers off can no longer reach the speed limits or the alerts. *Note:* Changed only inside: the shared position has a new parameter name, because 0.11.3 uses the old name for another format. *Other settings:* `LastGPSPositionPnw`.  
  2026-09-13. Commits 501ecfcc bdf3094c. Code `mapd_configd.py:gps_fix_state`. Tags gpsfix2pnw gpslag2pnw.

- <a id="f216"></a>**F216 GPS receiver faults are said** (ported, both cars)  
  The GPS program waits at most 30 s for the modem port and then says why GPS does not work. It gives the time to the modem later when the clock becomes valid, and it frees a lock that was left by a stop.  
  2026-12-17. Commits d8649e2d 45b1325c 3b009d4e 200b33fa. Code `qcomgpsd.py:AT_LOCK_TIMEOUT`. Tags agnos20pnw.

- <a id="f217"></a>**F217 GPS receiver of the comma on AGNOS 20** (upstream, both cars)  
  The program that reads the comma's own GPS shares the modem port with the new modem service and no longer uses the old modem tool. *Note:* 0.11.3 does the same. Our time limits and messages are in the entry about faults of the GPS receiver.  
  2026-12-17. Commits 354c04dc. Code `qcomgpsd.py:AT_LOCK`. Tags agnos20pnw.

- <a id="f218"></a>**F218 Map data for the screen and the speed features** (ported, both cars)  
  A small bridge gives the speed limit, the road name, the kind of road and the curve speeds of the map to the other programs. Curve speeds that are not a number are removed. *Other settings:* `MapSpeedLimit` `RoadName` `WayRef` `RoadContext` `MapTargetVelocities` `MapWayOffset` `MapConditionalSpeedLimit`.  
  2026-06-23 to 2026-08-11. Commits 7df335de 4e2a98d0 2627be5b 73a3149e 4f191ee8. Code `mapd_configd.py:MapSpeedLimit`. Tags mapd2pnw mapready2pnw.

- <a id="f219"></a>**F219 Map download state on the screen** (ported, both cars)  
  The debug box shows the download of the map in percent. *Other settings:* `MapDownloadStatus`.  
  2026-06-28 to 2026-08-15. Commits 93599d73 924babf7. Code `mapd_configd.py:MapDownloadStatus`. Tags location2pnw.

- <a id="f220"></a>**F220 Map program always finds the message queues** (ported, both cars)  
  The map program gets the fixed prefix of the message queues at its start. Without it, a race at boot could leave a whole drive without map data.  
  2026-07-06. Commits 2fc78f0f. Code `mapd/installer.py:USE_MSGQ_PREFIX`. Tags mapd2pnw.

- <a id="f221"></a>**F221 Map program is kept outside the source folder** (changed, both cars)  
  The program file is in the data folder, so an update cannot delete it. It is downloaded again and again until it is there and the checksum is right. *Note:* Changed: the map process itself downloads the file and checks it before each start. Before, a thread of the manager did it once.  
  2026-06-23 to 2026-08-15. Commits 5917a25f aaf8002c ac64af3f. Code `mapd/installer.py:ensure_mapd`. Tags mapd2pnw.

- <a id="f222"></a>**F222 Map program mapd** (changed, both cars)  
  The map program mapd gives speed limits, road names and curve speeds from OpenStreetMap. This version has its own build of mapd v2.3.1, because the message system of 0.11.3 has 25 reader slots and not 15. The version and the checksum are fixed. *Note:* Changed: new file name mapd-r25 beside the old one. The old program is refused, because it would damage the messages of this version.  
  2026-06-01 to 2026-09-13 (First written on an older branch on 2026-06-01, moved to this line on 2026-06-22). Commits 4ce88205 7df335de 4f191ee8 8f944c89 848f9004 35282a24 60550eee. Code `mapd/installer.py:start_refusal`. Tags mapd2pnw mapd220-2pnw mapd230pin2pnw mapd231pin2pnw.

- <a id="f223"></a>**F223 Map program restarts when it is silent** (ported, both cars)  
  If the map program sends nothing for about 45 s, it is started again.  
  2026-07-14. Commits 47a99c9e. Code `mapd_configd.py:MAPD_WATCHDOG_LOOPS`. Tags mapdheal2pnw.

- <a id="f224"></a>**F224 Map program: own test build** (changed, both cars)  
  A flag file lets the owner keep a test build of the map program across restarts and updates. If the flag hides a newer pinned version, the log says so. *Note:* Changed: the flag file has a new name, so an old flag has no effect here.  
  2026-07-13 to 2026-09-13. Commits 5046a0f1 0715e411 42ea1c38 6e6af00f. Code `mapd/installer.py:MAPD_OVERRIDE_FLAG`. Tags mapdpin2pnw mapdinstaller2pnw mapdlog2pnw mapdlogmgr2pnw.

- <a id="f225"></a>**F225 Map road type for driver monitoring and lane changes** (ported, both cars)  
  The bridge also gives one-way, number of lanes and road class, with a time stamp. Driver monitoring and the lane change use it to know a highway, and old data does not count. *Other settings:* `MapOneWay` `MapLanes` `MapHighwayClass` `MapHighwayClassTs`.  
  2026-07-08 to 2026-08-16. Commits 30da50f3 a0b5ea08. Code `mapd_configd.py:MapHighwayClassTs`. Tags dmroad2pnw.

- <a id="f226"></a>**F226 Map: next speed limit ahead** (ported, both cars)  
  The bridge gives the next speed limit and its distance, so the car can slow down before the sign. *Note:* The speed feature that uses it is in the group Speed limits. *Other settings:* `NextMapSpeedLimit`.  
  2026-09-24. Commits 855e9132. Code `mapd_configd.py:next_limit_payload`. Tags limitahead2pnw.

- <a id="f227"></a>**F227 Map: old data is cleared when the map program is silent** (ported, both cars)  
  The speed limit, the road type and the sign on the screen go away when the map program stops. An old limit cannot stay in use, also not for a slowdown. The police box keeps the last road type so that no report is lost.  
  2026-09-30. Commits de119770 e3590707 124426db 0bda2336. Code `mapd_configd.py:MapConditionalSpeedLimit`, `mapd_configd.py:MapSpeedLimit`. Tags mapsl2pnw.

- <a id="f228"></a>**F228 Map: which road the map program chose** (ported, both cars)  
  The number of the chosen road and how sure the map program is go to the log. So it can be seen if a curve speed belongs to our own road. *Other settings:* `MapWaySel` `MapWayId`.  
  2026-09-03. Commits c8bfce5b b8a069a9 be6319a0. Code `mapd_configd.py:MapWaySel`. Tags waysel2pnw.

- <a id="f229"></a>**F229 Maps are not downloaded again at each start** (ported, both cars)  
  A place counts as "no map" only after 10 s with a steady position. Before, each start could load the whole state again (about 170 MB) although it was on the device.  
  2026-09-14. Commits c0ecc9db. Code `mapd_configd.py:CoverageGrace`. Tags mapdgrace2pnw.

- <a id="f230"></a>**F230 Maps download by themselves for the state you are in** (ported, both cars)  
  When there is no map for the present place, the whole state is downloaded, over any connection. Outside the US the whole country is downloaded. A failed download is tried again after 60 s, then with longer breaks up to 30 minutes. *Other settings:* `MapForLocationCovered`.  
  2026-08-15 to 2026-09-03. Commits d10e5a1a 6ffaec08 0a4e27e4 3620d573 e156586c. Code `mapd_configd.py:RegionRetry`. Tags mapdstate2pnw mapdgate2pnw.

- <a id="f231"></a>**F231 Position filter: bad numbers cannot get in** (ported, both cars)  
  The filter that tracks the movement of the car refuses values that are not numbers. If the filter must restart, its output is marked invalid for about 5 s (100 camera messages), so nothing uses the empty state.  
  2026-12-20. Commits 9c21acba 4d690669 1c20aeed. Code `locationd.py:RESET_RECOVERY_CAMODO_OBS`, `locationd.py:_validate_sensor_time`. Tags locreset2pnw locodo2pnw.

- <a id="f232"></a>**F232 Position filter: camera times are checked** (ported, both cars)  
  A camera message with an impossible time is not used. Before, one such message could move the clock of the filter and block all later input.  
  2026-12-20. Commits 1c20aeed. Code `locationd.py:_validate_sensor_time`. Tags locodo2pnw locd2pnw.

- <a id="f233"></a>**F233 Position filter: one bad message gives no alert** (ported, both cars)  
  The alert for a temporary position error needs 3 bad messages in a row (150 ms).  
  2026-08-20. Commits 41a60a16. Code `selfdrived.py:LOCATIOND_INVALID_FRAMES`. Tags locdebounce2pnw.

- <a id="f234"></a>**F234 Refresh this location map** (ported, both cars)  
  This toggle deletes the map of the present state and loads it new. It switches itself off after that. *Row:* "Refresh this location map" (`RefreshLocationMap`, default off).  
  2026-08-15. Commits d10e5a1a 6ffaec08. Code `mapd_configd.py:_delete_region_tiles`. Tags mapdstate2pnw.

- <a id="f235"></a>**F235 Truck GPS: position source on the Lightning** (ported, Lightning)  
  openpilot reads position, speed and direction of the truck's own GPS from its network. This GPS gives the position while it is live, because it is about two times more exact. When the truck only estimates (HDOP 3.8 or worse for 10 s) and the car moves, the comma's GPS takes over. It goes back after 5 good seconds. *Note:* The toggle "Disable Ford GPS for Maps" does not change this choice, only what the map program gets (next entry). *Other settings:* `CarGps`.  
  2026-09-05 to 2026-09-14. Commits 5f9bb8b3 0c0a1e54 62987f7e 1c5ea1d9 3871d127 cafe8628 6e096a61 951c7725 f75e560e ddb15254 f89c273e 3513ef2d. Code `mapd_configd.py:CarGpsSource`, `ford/carstate.py:_publish_car_gps`. Tags gpssel2pnw gpsdr2pnw gpsdrgate2pnw truckdecode2pnw cargps2pnw cargpsbus2pnw.

- <a id="f236"></a>**F236 Truck GPS: sent to the map program** (ported, Lightning)  
  The chosen GPS position is also sent to the map program, by default. The toggle turns this off, but only for the next start of the relay. *Row:* "Disable Ford GPS for Maps" (`DisableMapdCarGps`, default off).  
  2026-09-16 to 2026-10-04. Commits 23f0f47d 0afce6f6 975cfbc0 b2c7e40c. Code `mapd_configd.py:car_gps_ext_msg`. Tags mapdcargps2pnw mapdcargpsdefault2pnw.

### Ford F-150 Lightning

- <a id="f237"></a>**F237 Brake lights: no flashing when the motor alone can slow the truck** (ported, Lightning)  
  openpilot set the brake bit for almost every small slowdown, so the brake lights flashed. Now the bit comes only for a request below -0.5 m/s2, or when the motor cannot brake enough by itself (threshold at most -0.43 m/s2). Below 2 m/s the old rule applies, and from 5 m/s the new one is fully active. It works with openpilot speed control only. *Note:* It started as an opt-in test and was made the default on the same day. *Row:* "Disable Smoother Brake Lights" (`DisableFordSmootherBrakeLights`, default off).  
  2026-12-26. Commits ae536e3b e3e6923a 97474314 5c70b404 188ab03d 685403c1 a0918e6a 62a8f5fb 2364ccf7 b3e853b2 56425fad e805829f e302402f 3f92e90a. Code `ford/carcontroller.py:motor_first_brake_bit`. Tags brakelamp2pnw brakelampdefault2pnw.

- <a id="f238"></a>**F238 Brake lights: stock rule with a full or cold battery** (ported, Lightning)  
  A full or cold battery cannot take motor braking. Above 95 % charge (until 93 %) or below 8 C (until 10 C), the stock brake rule applies. It also applies when the battery message is older than 5 s.  
  2026-12-26. Commits 4e7e6cd5 260bdb71 ce318e28 a0918e6a f8f58b3a 8df7bf13 06139b23 79f24499. Code `ford/carstate.py:_read_batt_limit`. Tags brakelamplimits2pnw.

- <a id="f239"></a>**F239 Brake module refuses to brake: the driver is told** (ported, Lightning)  
  When the truck's brake module refuses or withdraws openpilot's braking, openpilot reports a cruise fault. It works with openpilot speed control only.  
  2026-12-24. Commits 771521d7 31efd7e4. Code `ford/carstate.py:AccBrkDeny`. Tags brakefault2pnw.

- <a id="f240"></a>**F240 Camera message at a fixed rate** (ported, Lightning)  
  The truck sends one camera message at a changing rate. openpilot now expects it once per second, so there is no false "CAN error".  
  2026-12-24. Commits 3624d2cf 31efd7e4. Code `ford/carstate.py:("IPMA_Data", 1)`. Tags ipmarate2pnw.

- <a id="f241"></a>**F241 Cruise buttons: no automatic press while the driver holds one** (ported, Lightning)  
  While the driver holds a set or resume button, openpilot starts no press of its own. It logs that it waits.  
  2026-11-28. Commits fbfda1ac 1fa3ee1b. Code `ford/carcontroller.py:_note_cc_held`. Tags setgate2pnw.

- <a id="f242"></a>**F242 Cruise buttons: openpilot sends only its own press** (ported, Lightning)  
  openpilot's copy of the wheel button message carries only the button that openpilot presses. Before, it could repeat a button that the driver held.  
  2026-11-28. Commits bfa60f77 1aa58c87. Code `fordcan.py:create_button_msg`. Tags setgate2pnw.

- <a id="f243"></a>**F243 EverDrive box: 131 kWh at a full battery** (ported, Lightning)  
  The kWh number on the screen is 131 at a full charge (95.2 % or more on the truck's raw scale). It is display only. The range calculations use the measured energy, which is about 8.5 % lower.  
  2026-12-24. Commits 424128c4. Code `everdrive_status.py:_shown_kwh`. Tags everdrive131pnw.

- <a id="f244"></a>**F244 EverDrive box: a question mark means an estimate** (ported, Lightning)  
  A number with "?" is an estimate from the speed. A number without it is measured. Values above 999 miles show as ">999m".  
  2026-10-31. Commits bcc48a41 7f282cb9 b7ec8dbb 9bdf2d52 63557d96 48a0e81e d7ae0ce4 a5910d43. Code `everdrive_status.py:>999m`. Tags everdriveinstant2pnw.

- <a id="f245"></a>**F245 EverDrive box: charging power and range on the screen** (ported, Lightning)  
  A box at the lower right shows the power of the EverDrive auxiliary charger, the energy in the battery and the range of the truck. It shows only when the charger is connected. The car code reads its meter once per second. A "?" marks an estimate. Generator on, off and no power have their own colours and a 5 s message. *Note:* The next EverDrive entries describe each number. *Row:* "Disable EverDrive Display" (`DisableEverDrive`, default off). *Other settings:* `EverDriveStatus`.  
  2026-09-19 to 2026-12-24. Commits 85248f33 5f839970 37f35199 9e3351b3 cf4956e6 d025920e d6b46b75 98a6fdc1 ef2636da 98b83e05 a1626070 34968ab0 99c50088 274da5a7 b8a3150e 73d1a407 9b144ea9 23a7cb8a 93cd7c4b a951e531 a9e7ec1e d7ae0ce4 7ee73b47 63557d96 48a0e81e a24f905e 80d0477b a5910d43 c1dccd89 bcc48a41 7f282cb9 b7ec8dbb 9bdf2d52 dc798a55 506b7064 d77ffaf7 599eff83 29738ced d3a5f4b0 424128c4. Code `everdrive_status.py:EverDriveStatus`, `everdrive_status.py:EverDriveStatusRenderer`. Tags everdrive2pnw everdriveinstant2pnw everdrivesoc2pnw everdrivegen2pnw everdrivemile2pnw everdrivetwoline2pnw everdrive131pnw.

- <a id="f246"></a>**F246 EverDrive box: energy in the battery in kWh** (ported, Lightning)  
  The box shows the energy in the battery in kWh. The capacity comes from the truck's own numbers, with a measured value of 125.96 kWh for the calculations when those are missing.  
  2026-09-20 to 2026-10-31. Commits 4d591b38 0a6c616e f2614c0d b8a3150e 73d1a407 9b144ea9 93cd7c4b a9e7ec1e a24f905e. Code `everdrive_pnw.py:125.96`. Tags everdrive2pnw everdriveinstant2pnw.

- <a id="f247"></a>**F247 EverDrive box: generator on, off or no power** (ported, Lightning)  
  The box shows the state of the generator. It is "on" from 100 V. "GEN 0kw!" in orange-red means that it runs but gives less than 0.5 kW for 10 s (60 s after its start). A banner of 5 s shows each change.  
  2026-11-02. Commits 15c52028 ad85c48a e2cccf07 506b7064 256116ab d77ffaf7. Code `everdrive_pnw.py:genState`. Tags everdrivegen2pnw.

- <a id="f248"></a>**F248 EverDrive box: range at the present speed** (ported, Lightning)  
  While the truck drives, the first number is the range at the present speed and load. Below 10 mph the box shows the range on the dash and the growth per hour.  
  2026-09-20 to 2026-10-31. Commits 285b3451 23a7cb8a 256862fe 546e5a9a a951e531 7ee73b47 80d0477b a5910d43 c1dccd89 7f282cb9. Code `everdrive_pnw.py:EverDrive`. Tags everdrive2pnw everdriveinstant2pnw.

- <a id="f249"></a>**F249 EverDrive box: range from the last mile** (ported, Lightning)  
  A second number uses the average of the last mile, so it is steadier than the present range.  
  2026-10-31 to 2026-11-02. Commits 256862fe 8870fe01 d583b91c ad85c48a e2cccf07 8d416ce5 d77ffaf7 a951e531. Code `everdrive_pnw.py:1609.34`. Tags everdriveinstant2pnw everdrivemile2pnw.

- <a id="f250"></a>**F250 EverDrive box: truck load from the battery charge** (ported, Lightning)  
  The load of the truck is measured from the fall of the battery charge over 25 to 180 s. An older method from the power of one motor was removed.  
  2026-11-02. Commits f39a2966 dc798a55 256116ab. Code `everdrive_pnw.py:grossKw`. Tags everdrivesoc2pnw.

- <a id="f251"></a>**F251 EverDrive box: two lines while the generator charges on the road** (ported, Lightning)  
  While the truck drives and the generator charges, the box has two lines: generator power, truck load and battery energy, then three ranges (now, last mile, from the dash).  
  2026-11-02 to 2026-11-03. Commits aec9f02f 599eff83 29738ced d3a5f4b0. Code `everdrive_pnw.py:mileNetKwh`. Tags everdrivetwoline2pnw.

- <a id="f252"></a>**F252 Ford convenience features: one switch turns them all off** (ported, Lightning)  
  One toggle stops every message to the truck that is not for driving (now this is Pro Power). When the toggle cannot be read, the last good value stays. *Note:* The row can also be set while the comma is in the Tesla. *Row:* "Disable Ford Convenience Features" (`DisableFordConvenience`, default off).  
  2026-10-01 to 2026-10-04. Commits c2bd3fd4 7109dccd 0b3d0012 bf9fb16f 8e517639 f53fbcbb 66bb15bb. Code `lightning_extra_pnw.py:ConvenienceGate`. Tags toggles2pnw.

- <a id="f253"></a>**F253 Ford lane keeping as fallback when openpilot does not steer** (ported, Lightning)  
  With this option, the truck's own lane keeping message passes from the camera to the steering while openpilot does not steer. It is off by default. The row shows what the running drive has. *Row:* "Allow Ford lane keeping as fallback" (`AllowFordLkaFallback`, default off).  
  2026-12-20 to 2026-12-21. Commits 5d2efb2b 48c79e14 ff53052e e417af9f 2245acd2 9421b045 e180fb24 619189d1 694b6a9c. Code `ford/interface.py:lka_fallback_allowed`. Tags lkafwd2pnw panda2pnw.

- <a id="f254"></a>**F254 Gear: unknown until the truck has sent it** (ported, Lightning)  
  After a start the gear is "unknown" until the first gear message arrives. Before, openpilot took a default value for a real gear. A missing message is logged after 10 s.  
  2026-09-14 to 2026-09-19. Commits 7163a855 a68eea33 9f6ca9f0. Code `ford/carstate.py:_gear_from_can`. Tags gearunknown2pnw.

- <a id="f255"></a>**F255 Lane centering switch: openpilot turns the truck's own mode off reliably** (ported, Lightning)  
  openpilot presses the truck's lane centering button to turn the truck's own steering off. The press is now 0.1 s, once every 1.1 s, and never inside another cruise button press. With openpilot speed control it is not sent.  
  2026-12-20. Commits 6bb8aeb0 c9641105 57280b2a. Code `ford/values.py:TJA_PRESS_FRAMES`. Tags cardbc2pnw tjapress2pnw.

- <a id="f256"></a>**F256 Pro Power Onboard turns itself on again** (ported, Lightning)  
  openpilot turns the truck's power outlets on again at any standstill. It presses for 0.5 s, waits 8 s and checks for 3 s, at most 3 times. It repeats this every 15 minutes. *Row:* "Disable Ford Convenience Features" (`DisableFordConvenience`, default off).  
  2026-09-07 to 2026-09-09. Commits ab0fca0f 9ada10ec c139c91a 31b9252a 78477c72 536e3784 9039750d d5301daf c31acd45. Code `lightning_extra_pnw.py:ProPowerArmer`. Tags lightning-extra2pnw ppostandstill2pnw pporearm2pnw.

- <a id="f257"></a>**F257 Set speed is right when the cluster shows km/h** (ported, Lightning)  
  The truck sends the set speed in the unit of its cluster. openpilot now reads this unit and converts, so the set speed is right in mph and km/h. One press of a button is 1 mph or 1 km/h.  
  2026-09-14. Commits 8f3548e5 6bc7347d 2063b773 7ff5d541 63278b8f 79c62521 e69cf192 b04baa53. Code `ford/carstate.py:_cluster_unit`. Tags truckdecode2pnw units2pnw.

- <a id="f258"></a>**F258 Speed on the screen is the speed of the truck cluster** (ported, Lightning)  
  openpilot shows the same speed as the truck's own cluster.  
  2026-12-20. Commits 6bb8aeb0 c9641105. Code `ford/carstate.py:vEgoCluster`. Tags cardbc2pnw.

- <a id="f259"></a>**F259 Stability control active: the right reason** (ported, Lightning)  
  openpilot also sees when the stability control brakes a single wheel. The driver gets the right alert.  
  2026-12-20. Commits 6bb8aeb0 c9641105. Code `ford/carstate.py:StabCtlBrkActv`. Tags cardbc2pnw.

- <a id="f260"></a>**F260 Truck cluster: blue BlueCruise display** (ported, Lightning)  
  When openpilot steers, the cluster shows the blue hands-free display of BlueCruise.  
  2026-07-11. Commits ccbce016 07c60d09. Code `fordcan_pnw.py:status = 7`. Tags bluecruise2pnw.

- <a id="f261"></a>**F261 Truck cluster: lane change display** (ported, Lightning)  
  The truck's cluster shows openpilot's lane changes as BlueCruise does, from 20 mph up. The panda permits this message only when the option is on. The row shows if the running panda has it. *Row:* "No Lane Change Display" (`DisableFordLaneChangeDisplay`, default off).  
  2026-12-24. Commits a22f86cf d24ea23f ded7ec81 3009efa8 31efd7e4 89092dba 924953c8 73527346 01811d2c. Code `lane_change_ui_pnw.py:LaneChangeUi`. Tags lanechgui2pnw.

- <a id="f262"></a>**F262 Truck cluster: messages such as Resume Control and hands on wheel** (ported, Lightning)  
  openpilot's alerts also show in the cluster: "Cancelled", "Resume Control", hands-on requests and lane departure. It is display only.  
  2026-07-11. Commits 38979a5d b4783d19. Code `fordcan_pnw.py:compute_dm_msg_values`. Tags fordlat2pnw.

- <a id="f263"></a>**F263 Truck cluster: no false takeover alarm (checksum)** (ported, Lightning)  
  The checksum of the cluster message now covers the warning that openpilot sends. Before, the cluster could raise a takeover alarm after about 1 s.  
  2026-12-24. Commits 9d5a9c2c 31efd7e4. Code `fordcan_pnw.py:HaDsply_No_Cs`. Tags hudchecksum2pnw.

- <a id="f264"></a>**F264 Truck cluster: stays in standby when openpilot does not steer** (ported, Lightning)  
  When openpilot does not steer, the cluster shows the camera's own state and messages. openpilot's own texts, such as "Cancelled", still win.  
  2026-12-20. Commits 66986df2. Code `fordcan.py:tja_status_not_steering`. Tags clusterstock2pnw cardbc2pnw.

- <a id="f265"></a>**F265 Truck GPS: the "estimated position" flag** (ported, Lightning)  
  The truck says when its position is only calculated (tunnel, no satellites). openpilot reads this flag with each position.  
  2026-09-14. Commits 4fd9826c 79c62521. Code `ford/carstate.py:GPS_Actual_vs_Infer_pos`. Tags truckdecode2pnw.

### Tesla Model S (Raven)

- <a id="f266"></a>**F266 FSD guard: openpilot does not start against Tesla's own Autosteer or FSD** (changed, Raven)  
  The car code reads if Tesla's own Autosteer or FSD is selected or steers, so two systems never steer together. openpilot starts on the Tesla only when the car itself is set to TACC only (normal cruise). Else the screen says "Unplug comma to use FSD, or select TACC only for comma". With the toggle ON openpilot also starts then and says "The comma is steering, not FSD". If the setting of the car cannot be read, that has its own alert. *Note:* The message field that holds the state of the car has a new place, because the base used the old number. The reaction comes one 10 ms step later at start. A missing status has its own alert. *Row:* "Tesla: Comma overrides FSD" (`TeslaCommaOverridesFsd`, default off).  
  2026-11-23. Commits 23306595 d44d703b fb5c79c5. Code `selfdrived.py:fsd_guard_events`, `tesla/carstate.py:tesla_autopilot_state`. Tags fsdguard2pnw.

- <a id="f267"></a>**F267 Raven blind spot warning from the car** (ported, Raven)  
  openpilot reads the car's own blind spot warning. A lane change does not start into an occupied lane. If the car stops sending it, openpilot shows a CAN error and does not take it as "free".  
  2026-07-10 (An earlier version ran in June 2026 on an older branch (listed in the state of 2026-06-20)). Commits e0a3b6e3 2b1c941d 29e4711f. Code `tesla/carstate.py:DAS_blindSpotRearLeft`. Tags bsm2pnw.

- <a id="f268"></a>**F268 Raven steering that does not follow: alert** (ported, Raven)  
  In steering-only mode openpilot checks that the car's steering really follows. When it does not for 0.5 s, the driver gets a steering alert and the log gets a record (epsRef).  
  2026-09-28 to 2026-09-29. Commits 66439dfd a071387d fdaad201 df77bba0. Code `tesla/carstate.py:next_eps_refusal`. Tags teslastalk2pnw.

- <a id="f269"></a>**F269 Raven: a brake pedal signal without a valid value ends control** (changed, Raven)  
  When the brake status is neither "released" nor "applied", openpilot ends speed control and steering and logs it. The panda does the same. *Note:* New in the port (commits 98f8dd27 and 3d36138e). In 3devpnw such a value counted as "not braking".  
  2026-12-27. No own commit in 3devpnw. Code `tesla/carstate.py:brake_fault`.

- <a id="f270"></a>**F270 Raven: no jerk after a gas press above the set speed** (ported, Raven)  
  openpilot sends the car a set speed that fits the wanted acceleration (present speed plus acceleration). Before, it sent 0 or the maximum, which gave a jerk after a gas press. *Note:* Taken from comma (opendbc pull request 3314).  
  2026-12-20. Commits 6bb8aeb0. Code `teslacan_legacy.py:ravensetspeed2pnw`. Tags ravensetspeed2pnw cardbc2pnw.

- <a id="f271"></a>**F271 Raven: no steering alert at each start** (ported, Raven)  
  At the start of steering the car reports "not ready" for about 40 ms. openpilot now waits about 100 ms before it shows an alert, but only for a report without an error code. Real faults show at once.  
  2026-09-03. Commits bc46d96f 97ffdc07 9cba7fb9 2570f158 9e70377f. Code `tesla/carstate.py:next_steer_fault_temporary`. Tags steerdebounce2pnw.

- <a id="f272"></a>**F272 Tesla Model S and X with old Autopilot hardware (xnor)** (upstream, Raven)  
  xnor added the older Tesla Model S and X with hardware 1, 2 and 3. This is the base for the Raven.  
  2026-03-19 to 2026-04-17. Commits 6ea37181 b6547b2e 3444894f. Code `tesla/values.py:TESLA_MODEL_S_HW3`.

- <a id="f273"></a>**F273 Tesla radar at 8 Hz (xnor)** (upstream, Raven)  
  The Bosch radar of the Tesla sends 8 times per second, slower than openpilot expects. The last values are repeated, so there is no radar fault.  
  2026-04-17. Commits 49da64f3 c954f400. Code `tesla/radar_interface.py:Bosch trigger is 8 Hz`.

- <a id="f274"></a>**F274 Wheel weight: message on the Tesla** (ported, Raven)  
  openpilot sees a weight on the steering wheel from the constant torque on straight roads above 60 mph (more than 0.10 Nm left or 0.30 Nm right, middle value of 60 s). It shows "Wheel weight detected: left" or "right" for 6 s, because the weight takes away steering to one side. *Note:* Two of the commits also make the car slower in curves toward the weight; that is part of the curve features.  
  2026-10-26 to 2026-10-30. Commits 07ef7117 32b1fe23 d9abdaf5 923cb946 83f3eacd a93475aa df14e8b1 70a13820. Code `wheel_weight_pnw.py:WheelWeight`. Tags wheelweight2pnw wheelweightthr2pnw wheelweightcal2pnw.

- <a id="f275"></a>**F275 Yaw rate of the Raven: real value from the car** (ported, Raven)  
  openpilot reads how fast the car turns from the stability computer of the Raven. Before, this value was always 0, so steering measurements were wrong. The drive log uses it as the measured curvature. A car without the sensor logs an empty value and not zero.  
  2026-09-25. Commits 4069b861 3376696a de7345c3. Code `tesla/carstate.py:ESP_yawRate`, `ces_pnw.py:_pose_curvature`, `controlsd.py:_yaw_rate_source`. Tags teslayaw2pnw.

### Car detection and panda safety

- <a id="f276"></a>**F276 Calibration starts again when the comma moves to the other car** (changed, both cars)  
  The comma remembers for which car it is calibrated. In another car it deletes the camera calibration and the learned steering values and learns them again. *Note:* Changed in the port: four saved values are cleared, not five, because the new base no longer has the fifth one (LiveParameters). *Other settings:* `CalibrationCar`.  
  2026-07-12 to 2026-12-27. Commits 83090418. Code `card.py:_maybe_reset_calibration_on_car_change`. Tags calswap2pnw.

- <a id="f277"></a>**F277 Car detection by a list of own cars on the device** (changed, both cars)  
  A file on the device can name the own cars. If a car sends new firmware after an update, it is still recognised. One car can be named for the case that no vehicle number can be read. The file stays on the device and is not in the public code. *Note:* Changed in the port: a damaged or unreadable file is logged.  
  2026-07-10 to 2026-12-27. Commits 05cc6174 ff58bc94. Code `car_helpers.py:pnw_fleet_config`. Tags fleet2pnw.

- <a id="f278"></a>**F278 Car detection from the vehicle number** (ported, Lightning)  
  When the firmware matches no car, openpilot reads maker, model series and year from the vehicle number. Now it knows the F-150 Lightning, and it does not mix it up with the E-Transit.  
  2026-08-10. Commits 965fb3f0 4e4f44ea 2d040baa 2f594c62. Code `vin_fallbacks.py:decode_vin_platform`. Tags vinfp2pnw.

- <a id="f279"></a>**F279 Car detection: a car without firmware data can never match** (ported, both cars)  
  A car model with an empty firmware list matched every car. This made the Raven an unknown car. Such a model now never matches.  
  2026-07-10. Commits 2236bcd5 daad1f70. Code `opendbc/car/fw_versions.py:match_fw_to_car_exact`. Tags bsm2pnw.

- <a id="f280"></a>**F280 Car detection: a damaged memory is repaired** (ported, both cars)  
  When the saved firmware data matches no car, openpilot asks the car again. Before, the truck stayed a dashcam until the memory was cleared, for example after a change of the speed control switch.  
  2026-07-11. Commits a0781fac acbe87fa 1bcdfb27. Code `car_helpers.py:fingerprint`. Tags fpcache2pnw.

- <a id="f281"></a>**F281 Car detection: an unknown car never replaces the last good car** (ported, both cars)  
  When the car is asleep and not recognised, the saved car stays. The home screen keeps the name of the last car.  
  2026-07-10 (A first idea was written down in June 2026). Commits 193e3066. Code `card.py:fingerprint2pnw`. Tags fingerprint2pnw.

- <a id="f282"></a>**F282 F-150 Lightning 2025: the truck is recognised** (ported, Lightning)  
  The firmware list has the brake computer TL38-2D053-AD and the radar RB5T-14D049-AB of the 2025 Lightning Flash. Without them openpilot showed "dashcam" on this truck.  
  2026-05-31 to 2026-07-10 (First made on 2026-05-31 on an older branch (commit 09ae61394b), added to this line on 2026-07-10). Commits 027aa721 f13922e6. Code `ford/fingerprints.py:TL38-2D053-AD`. Tags lightning2pnw.

- <a id="f283"></a>**F283 F-150 Lightning: five more firmware versions from BluePilot** (ported, Lightning)  
  Five firmware versions that BluePilot collected are in the list: NL38-2D053-AF, RL38-2D053-BC, ML3T-14D049-AH, NL38-14D003-AA and NL38-14D003-AC. More model years of the Lightning are recognised at once.  
  2026-11-24. Commits 9725e5e1 2f15a049. Code `ford/fingerprints.py:NL38-2D053-AF`. Tags bp71items2pnw.

- <a id="f284"></a>**F284 F-150 Lightning: no false "SecOC" dashcam mode** (ported, Lightning)  
  Ford trucks with signed messages (SecOC) cannot be driven, and openpilot detects them by the size of two camera messages. The old check also fired when a message had not arrived yet, so the truck came up as a dashcam now and then. Now only a message that is present and not 8 bytes long counts. *Note:* Commit 63132bb7f3 also started the curve slowdown in log-only mode on the Lightning; that has its own entries in the group Curves.  
  2026-07-10 (An earlier version was made in June 2026 on an older branch; its exact date is not proved). Commits 765a1f57 63132bb7. Code `ford/interface.py:dashcamOnly`. Tags fordsecoc2pnw.

- <a id="f285"></a>**F285 Ford: checksums of the car messages are checked** (upstream, Lightning)  
  openpilot checks the checksum of the Ford messages that it reads. *Note:* Comes with the new base (xnor-dev 0.11.3), not from a commit of our own. 3devpnw did not have it.  
  2026-12-27. No own commit in 3devpnw. Code `fordcan.py:ford_checksum`.

- <a id="f286"></a>**F286 Leaving openpilot in steering-only mode keeps the steering permission** (ported, both cars)  
  When pandad ends while openpilot steers only, the panda keeps its safety mode. Before, the steering dropped at once. *Note:* Found in the port (commit d05c795c8) and put back into 3devpnw. The commit has five more small fixes that belong to other parts.  
  2026-12-27. Commits a3d61369. Code `pandad.cc:!engaged && !engaged_mads`. Tags reviewfix2pnw.

- <a id="f287"></a>**F287 MG ZS 2025 car port** (upstream, device)  
  Support for the MG ZS with a petrol engine, with its own safety option and the indicator signals. The owner does not use this car. *Note:* The first version made the Raven an unknown car, so it was taken out for a short time (3d87fe685b) until empty firmware lists could not match any more.  
  2026-06-08 to 2026-06-27. Commits beb1c767 a6be780f d9aec556 534ac1f2 19460eba 3d87fe68. Code `mg.h:MG_PARAM_NON_EV`.

- <a id="f288"></a>**F288 Older panda type F4 and Tesla ignition (xnor)** (upstream, Raven)  
  The panda code supports the older panda type (F4) and detects that the Tesla is on from its network. *Note:* The new base builds this firmware from source. The ready-made file panda_f4.bin.signed of 3devpnw is no longer needed. The ignition rule moved to opendbc/safety/ignition.h.  
  2026-03-19 to 2026-04-11. Commits 56920ec6 b6547b2e. Code `panda/SConscript:panda_f4`.

- <a id="f289"></a>**F289 openpilot Longitudinal Control stays on until the comma moves to another car** (ported, both cars)  
  The choice "openpilot Longitudinal Control (Alpha)" stays after a restart in the same car. In another car it is switched off for safety. *Row:* "openpilot Longitudinal Control (Alpha)" (`AlphaLongitudinalEnabled`, default off). *Other settings:* `AlphaLongitudinalEnabled`.  
  2026-07-18 to 2026-08-17. Commits 1976f560 281f6584 672503d5 924546d5 e737c120. Code `manager.py:oplongpersist2pnw`, `card.py:car_swapped_for_oplong`. Tags oplongfix2pnw oplongpersist2pnw.

- <a id="f290"></a>**F290 Panda USB: found even when the system is slow** (ported, device)  
  On the new system image the USB entry of the panda can be missing at the start. pandad makes it itself and keeps it, and it logs a missing registration.  
  2026-12-19. Commits fec5258a 64c538b5 c81df60f. Code `pandad.py:open_panda_usb_nodes`. Tags agnos20-audit.

- <a id="f291"></a>**F291 Panda with other firmware is refused and flashed** (changed, device)  
  When the panda's status message has another size than openpilot expects, openpilot does not use it. After 10 wrong answers (1 s) pandad stops, connects again and flashes the right firmware. *Note:* New in the port (commit 367eadc68). 3devpnw only reported the mismatch.  
  2026-12-27. No own commit in 3devpnw. Code `pandad/panda.cc:health_packet_mismatch`.

- <a id="f292"></a>**F292 Panda: angle mode needs a clean message** (changed, Lightning)  
  The wider limits of angle steering apply only when the curvature in the message is 0 and the last one was 0. A refused lane keeping message cannot switch angle mode on. *Note:* New in the port (opendbc commits e225790a, 9a13a8f1).  
  2026-12-27. No own commit in 3devpnw. Code `ford.h:ford_lateral_cmd_checks`.

- <a id="f293"></a>**F293 Panda: limit on sideways acceleration for Ford curvature steering** (upstream, Lightning)  
  In curvature mode the panda also limits the sideways acceleration and how fast it changes (about 3.6 m/s2 and 3.6 m/s3). *Note:* Comes with the new base (xnor-dev 0.11.3), not from a commit of our own. 3devpnw did not have it. Angle steering has its own limits.  
  2026-12-27. No own commit in 3devpnw. Code `lateral.h:steer_curvature_cmd_checks`.

- <a id="f294"></a>**F294 Panda: memory protection also covers the steering permission** (changed, device)  
  The panda keeps a protected second copy of its safety values. The permission for steering-only mode is now in this copy too. *Note:* New in the port (panda commit 0e891146). The protection itself comes from comma.  
  2026-12-27. No own commit in 3devpnw. Code `stm32h7/llmpu.h:mpu_safety_copy`.

- <a id="f295"></a>**F295 Panda: one rule for refused Ford steering messages** (changed, Lightning)  
  A steering message that the panda refuses does not move its reference value any more. After missed messages up to 3 steps are allowed at once, and a reference older than 750 ms is dropped. The old 3 s reset was removed. *Note:* New in the port (opendbc commits e225790a, 3d36138e, 9a13a8f1).  
  2026-12-27. No own commit in 3devpnw. Code `ford.h:ford_expire_references`.

- <a id="f296"></a>**F296 Panda: passes the camera's lane keeping message** (ported, Lightning)  
  The panda forwards the camera's lane keeping message only with the option on, without steering permission, and when openpilot's own message stopped. It holds the forward for 7 camera frames and needs a steering status not older than 150 ms.  
  2026-12-20. Commits 5d2efb2b 48c79e14 ff53052e. Code `ford.h:ford_fwd_hook`. Tags lkafwd2pnw.

- <a id="f297"></a>**F297 Panda: Pro Power message only at standstill** (ported, Lightning)  
  The panda lets the Pro Power message through only when the truck stands and only with the one permitted content.  
  2026-09-07 to 2026-09-09. Commits ab0fca0f c139c91a. Code `ford.h:ford_pro_power_check`. Tags lightning-extra2pnw.

- <a id="f298"></a>**F298 Panda: rate limit for Ford steering messages** (ported, Lightning)  
  The panda checks how fast the Ford steering command changes, and how many messages come per second, also in angle mode.  
  2026-12-20. Commits 5d2efb2b. Code `ford.h:rt_curvature_rate_limit_check`. Tags lmcrate2pnw panda2pnw.

- <a id="f299"></a>**F299 Panda: rule for the lane change display message (0x4D6)** (ported, Lightning)  
  The panda has its own rule for the lane change message. It is allowed only when openpilot asks for it with a safety flag at the start of the drive.  
  2026-12-20. Commits 5d2efb2b. Code `ford.h:FORD_LaneChange_Disp`. Tags panda2pnw.

- <a id="f300"></a>**F300 Panda: safety values are kept twice** (upstream, both cars)  
  The panda keeps two copies of its safety values and compares them. When they differ, it reports a fault. *Note:* Comes with the new base (xnor-dev 0.11.3), not from a commit of our own. 3devpnw did not have it.  
  2026-12-27. No own commit in 3devpnw. Code `board/main.c:safety_redundancy_fault`.

- <a id="f301"></a>**F301 Panda: Set and Resume presses need permission** (ported, Lightning)  
  The panda lets openpilot send Resume and SET- only while steering or cruise is allowed. The other set buttons need full cruise permission.  
  2026-11-28. Commits 6c0886ea d54cba25. Code `ford.h:CcAslButtnSetDecPress`. Tags setgate2pnw.

- <a id="f302"></a>**F302 Panda: siren never delays the safety code** (changed, device)  
  A stuck siren chip can no longer hold up the safety timer. Waiting is limited to 20 microseconds, and a stuck part is reported as a fault. *Note:* New in the port (panda commits 0e891146, 1032c4da, 9f3fd264).  
  2026-12-27. No own commit in 3devpnw. Code `fake_siren.h:fake_i2c_siren_update`.

- <a id="f303"></a>**F303 Panda: speed that does not agree ends the steering (Ford)** (changed, Lightning)  
  The panda compares two speed messages of the truck. When they do not agree, speed control and steering both end. Before, steering-only mode went on. *Note:* New in the port (opendbc commit 98f8dd27).  
  2026-12-27. No own commit in 3devpnw. Code `safety/tests/test_ford.py:test_mads_speed_mismatch_drops_lateral`.

- <a id="f304"></a>**F304 Park signal for background programs** (ported, both cars)  
  A small flag says that the car is in Park. Background programs use it, for example to stop recording. It needs valid gear data, also while the camera network of the truck sleeps. *Note:* The recording stop in Park is its own entry. *Other settings:* `GearPark`.  
  2026-07-13 to 2026-09-14. Commits 081c256f e747976d f93e8763 8b75cd1b. Code `gear_park.py:GearParkWriter`. Tags uploadgate2pnw parknorec2pnw gearparkcan2pnw.

- <a id="f305"></a>**F305 PnwVehicle: one place for what each car can do** (ported, both cars)  
  Features ask one table what the car can do (button presses for stock cruise, steering-only mode, angle steering, Pro Power, gap setting and so on) and never ask for the car name. There is one half in openpilot and one in the car code. The openpilot half also reads curve.json and rain.json, checks the values, and logs a broken file. *Note:* In the port it also holds the speed loop values and one log helper for failures (note_fail).  
  2026-07-11 to 2026-09-24. Commits 4a059e50 d6ba8f10 1976f560 2f28b2b2 329901e5 2baaeec0. Code `lib/pnw_vehicle.py:PnwVehicle`, `car/pnw_vehicle.py:PnwVehicle`. Tags pnw_vehicle rule2fixes2pnw fordlat2pnw.

- <a id="f306"></a>**F306 Second panda in the car (xnor)** (upstream, Raven)  
  openpilot can use a second, external panda. The Raven needs it for the gas and brake network. *Note:* The firmware question also goes to the networks of the second panda.  
  2026-04-15 to 2026-04-25. Commits 6ea37181 7ddf6559 73d72471 eae878da. Code `tesla/interface.py:FLAG_EXTERNAL_PANDA`.

- <a id="f307"></a>**F307 Siren when the comma loses power while it drives** (changed, device)  
  When the supply falls below 6 V or openpilot stops while it steers or drives, the panda sounds its siren at once. It also works in steering-only mode. It stays silent after a normal shutdown. *Note:* Changed in the port: the siren hardware is driven outside the safety timer, so it never delays the safety code, and a siren that openpilot asked for ends after 3 s.  
  2026-12-20 to 2026-12-27. Commits d1f2d2ab e917cd10 10d6c930 d97de3ae 694b6a9c. Code `board/main.c:siren_enabled`. Tags sirenpowerloss2pnw.

### Screen and alerts

- <a id="f308"></a>**F308 Border is grey in steering only** (ported, both cars)  
  When only the steering is on, the border of the driving view is grey and not blue, because the car still steers itself.  
  2026-09-05. Commits 926c20e6. Code `ui_state.py:mads.lateralOnly`. Tags madsop2pnw.

- <a id="f309"></a>**F309 CAN bus alert with a clear text** (ported, both cars)  
  The alert "Likely Faulty Cable" was wrong when the car was only switched off. It now says "CAN Bus Disconnected" with "Vehicle Off or Wiring".  
  2026-07-14 to 2026-09-19. Commits 28e0800f baa24829. Code `events.py:canBusMissing`. Tags canoff2pnw.

- <a id="f310"></a>**F310 Car ahead is leaving: alert at a stop** (ported, both cars)  
  When the car ahead drives off and you still stand, a green banner "Car ahead is leaving" and a sound come for 3 s, at most once in 20 s. It is held back when driver monitoring clearly sees that you look at the road. *Note:* Reads the new driver monitoring message of 0.11.3. The rule is the same.  
  2026-07-13. Commits f2bdd6df ea26f995. Code `green_light.py:attentive_now`, `events.py:leadDeparting`. Tags dmgate2pnw greenlead2pnw.

- <a id="f311"></a>**F311 CES box: a changed speed limit flashes** (ported, both cars)  
  A new map speed limit is shown in the CES box at the lower right for 6 s, also when the limit sign is off. *Row:* "Hide CES Debug Information" (`HideCESDebug`, default off).  
  2026-07-16. Commits 31705f50. Code `ces_status.py:_SPDLIM_FLASH_S`, `ces_status.py:spdLim`. Tags speedlimitdebug2pnw.

- <a id="f312"></a>**F312 Confidence ball at the right edge** (ported, both cars)  
  A ball shows how sure the driving model is: high and green is sure, amber is less sure, low and red means that you may have to take over soon. While the Jetlink big model drives, the ball is bigger and shows the confidence of that model. *Note:* Idea from the comma 4 and sunnypilot.  
  2026-07-11 to 2026-12-26. Commits cc0c33d7 78c1f7dc c5322ddc e4ac94d9 c9f85ff2. Code `ui/onroad/confidence_ball.py:ConfidenceBallRenderer`. Tags ball2pnw jlball2pnw.

- <a id="f313"></a>**F313 Cruise fault: always an alert** (upstream, both cars)  
  When the cruise control of the car fails, openpilot stops with an alert and not silently.  
  2026-07-08. Commits 70724fe8. Code `car_events.py:accFaulted`. Tags upstream2pnw.

- <a id="f314"></a>**F314 Developer page: openpilot speed control with safe switching** (ported, both cars)  
  The row "openpilot Longitudinal Control (Alpha)" shows the truth for each car: always on and grey on the Tesla, a real choice on the Lightning. It switches only at a stop and with openpilot not engaged. The choice stays after a restart or when the device was in the other car. *Row:* "openpilot Longitudinal Control (Alpha)" (`AlphaLongitudinalEnabled`, default off).  
  2026-07-11 to 2026-12-27. Commits acbe87fa d6f78464 c13e342b 1976f560 281f6584 672503d5 924546d5 e737c120 91a1f01e f662d299. Code `ui/layouts/settings/developer.py:compute_alpha_long_toggle_state`. Tags oplongui2pnw oplongpersist2pnw oplongfix2pnw.

- <a id="f315"></a>**F315 Dialogs close when you start to drive** (ported, both cars)  
  A question, keyboard or QR code that is still open closes as "Cancel" when the car leaves Park, moves, or openpilot starts. So it cannot cover the driving view and its alerts.  
  2026-12-26. Commits 84b50fa0. Code `ui/layouts/main.py:_close_dialog_at_driving`. Tags jlswitch2pnw.

- <a id="f316"></a>**F316 Driver face symbol in the top row** (ported, both cars)  
  The symbol of the driver camera moved from the lower left to the top row beside the speed limit sign, to make room for the lower left box.  
  2026-06-27 to 2026-07-06. Commits ec018ce6 8a692f27. Code `ui/onroad/driver_state.py:UI_CONFIG`. Tags location2pnw.

- <a id="f317"></a>**F317 Driving Model Lagging alert only above 5 % lost frames** (ported, both cars)  
  The alert came too early on this device: one short delay in stop-and-go traffic gave a false take-control alert. It now needs more than 5 % lost camera frames; the base software uses 1 %.  
  2026-07-08. Commits 205ca5c3 d5ce883e. Code `selfdrived.py:frameDropPerc`, `selfdrived.py:modeldLagging`. Tags lebowski2pnw upstream2pnw.

- <a id="f318"></a>**F318 Gap text: the screen names the truck's own following gap** (ported, Lightning)  
  With openpilot speed control on the Lightning, the gap button of the truck shows "Gap 1 of 4" to "Gap 4 of 4" on the screen. If the setting cannot be read, the screen says so and which gap is used. *Note:* The gap itself is part of the speed control features.  
  2026-12-25 to 2026-12-26. Commits ac24eaed 01200e04 3cbc334e 7e42aea5 f92acc1e. Code `selfdrived.py:_truck_gap_alert_step`. Tags fordgap2pnw.

- <a id="f319"></a>**F319 Green banner for start alerts** (ported, both cars)  
  The two alerts for a green light and a leaving car have a green background, so they do not look like a warning.  
  2026-07-12 to 2026-07-13. Commits 94048354 f2bdd6df. Code `ui/onroad/alert_renderer.py:GREEN_LIGHT_COLOR`. Tags greenlight2pnw greenlead2pnw.

- <a id="f320"></a>**F320 Green light alert** (ported, both cars)  
  After at least 2 s at a stop without a car ahead, a green banner "Light is green" and a sound come for 3 s when the model's path opens: from under 15 m to over 30 m for 0.3 s. It works with CES off too and only informs. The driver starts the car, or auto start does it. *Note:* No toggle. It sees the open path, not the colour of the light.  
  2026-07-12 to 2026-07-13. Commits 94048354 f2bdd6df. Code `green_light.py:GreenLightDetector`, `events.py:greenLight`. Tags greenlight2pnw greenlead2pnw.

- <a id="f321"></a>**F321 HAPPENING AHEAD: box for police, rest areas and chargers** (ported, both cars)  
  One box at the lower left of the screen shows police reports, the next rest area and the next fast charger with distances. In town its title is "NEARBY (3 MI)". It keeps the width of its title, gets wider only when there is no more height, and makes the text smaller only as the last step. A line stays for 8 s when its data is lost for a moment, so the box does not flicker. *Note:* The box only shows, it never controls the car. The search for police, rest areas and chargers has its own entries. *Row:* "Disable Location Services" (`DisableLocationServices`, default off). *Other settings:* `LocationServices`.  
  2026-06-27 to 2026-12-25. Commits 04742935 ec018ce6 fa890c75 0987549a 3111dfb3 13492c9d 62b9254c 045b7678 2cba89e1 7b1514fe ee09e41d 93599d73 d6d4893d c0e70379 b9e0184f 5c329434 c6285c2e bb8c0d0e 8a692f27 86182b14 4bd1c98a 56036e21 e0729b26 246eaa7b 3a6ed376 fe50f2a3 9ecdab62 e0cd5da0 7ce7de10 5ec331d8 47be7e21 968e078a 7138e9a5 08c7ed4a 0b613a8d e001c356 67626306. Code `location_services_status.py:LocationServices`, `location_services_status.py:LocationServicesStatusRenderer`. Tags location2pnw locdebounce2pnw.

- <a id="f322"></a>**F322 Home screen: button with the driving mode** (ported, both cars)  
  The home screen shows "CHILL MODE ON" or "EXPERIMENTAL MODE ON". A tap opens the settings. *Note:* openpilot removed this button; the port keeps it.  
  2026-12-27 (Kept by the port to 0.11.3 itself; there is no own commit in the list). No own commit in 3devpnw. Code `exp_mode_button.py:ExperimentalModeButton`. Tags port0113.

- <a id="f323"></a>**F323 Lower right box: calibration, steering mode and rain** (ported, both cars)  
  Extra marks show that the device calibrates, that the angle steering of the truck really works or fails, and that a rain setting is on. *Other settings:* `FordLatStatus`.  
  2026-07-12. Commits 720d5eb2. Code `ces_status.py:_STEERFAULT_TRIP`. Tags fordlatui2pnw.

- <a id="f324"></a>**F324 Lower right box: red warning when speed control and setting do not agree** (ported, Lightning)  
  "LONG MISMATCH - RESTART" comes when the setting says openpilot speed control, but this drive still runs with the cruise control of the truck.  
  2026-07-12. Commits e694ca58. Code `ces_status.py:LONG MISMATCH - RESTART`. Tags oplongui2pnw.

- <a id="f325"></a>**F325 Lower right box: what the automatic Experimental mode does** (ported, both cars)  
  While driving, a small box shows 2 to 5 lines: the mode, three dots for map, GPS and speed control, and only what happens now, such as a slowdown and its reason. At a stop it becomes a card with all values in fixed places, so you can check the system. *Row:* "Hide CES Debug Information" (`HideCESDebug`, default off). *Other settings:* `CESStatus` `VTSCStatus`.  
  2026-06-22 to 2026-12-26. Commits 7006410a 7df335de 6898a399 326e5bd7 05f8a75c 2627be5b 93599d73 c6285c2e 8a692f27 86182b14 118f602a 5d380e97 4816a48a 261cc6ad c7ce7977 379b34c3 cc0c33d7 e694ca58 fbc34dc5 c579bb87 d3c34acc 0e19b44e 720d5eb2 6d3b3e21 3f2da967 9063aae0 73a3149e 31705f50 fe50f2a3 924babf7 b53650cf 16e8ebb5 cf4956e6 6160f0f1 6a89ea96 50666b4b c88ed0e5 84b50fa0. Code `ces_status.py:CesStatusRenderer`. Tags ces2pnw cesui2pnw dumpui2pnw dumpnarrow2pnw.

- <a id="f326"></a>**F326 MAX box keeps the driver's own speed during a curve slowdown** (ported, Lightning)  
  When openpilot lowers the set speed of the truck for a curve, the MAX box still shows the speed that you chose, and it shows that a curve slowdown runs. A speed that you lower yourself is shown at once.  
  2026-09-29. Commits 8d9b14e9 dd08b1b2 9dd93d3b 65db8d76. Code `icbm_display.py:IcbmMaxDisplay`, `icbm_display.py:icbmC`. Tags uimax2pnw.

- <a id="f327"></a>**F327 Mode button on the driving screen: CES, Experimental or Chill** (changed, both cars)  
  Tap the wheel symbol at the top right to change between automatic (CES) and Chill, and with openpilot longitudinal also Experimental. The choice stays for this drive. Yellow means that CES chose Experimental by itself, orange that you chose it, white means CES in Chill. With Ford's cruise, Chill switches the curve slowdown off. *Note:* openpilot 0.11.3 no longer has Experimental mode as a setting. We keep the setting and send the state in an own message. *Other settings:* `CESButtonState` `ConditionalExperimentalSwitching` `ExperimentalMode` `ExperimentalModeConfirmed`.  
  2026-06-08 to 2026-12-27 (First built on 2026-06-08 on the older xnor base (branch ces2xnor); in this line since 2026-06-22). Commits 7006410a 261cc6ad db8b3913 7a8248a0 b95a9e79 d6f78464 c13e342b 2b0d7370 0a7e615a 3ce88b29 e282a2f2 91a1f01e f662d299 379b34c3 801c77e6. Code `exp_button.py:select_ces_cycle`. Tags ces2pnw icbm2pnw uicpu2pnw.

- <a id="f328"></a>**F328 Mode button: switch openpilot speed control on or off on the truck** (ported, Lightning)  
  On the Lightning the button can switch the openpilot speed control on with two taps within 3 s, and off with one. It works only at a stop, with openpilot not engaged and with live data from the car. A short text says why it does not work now. *Other settings:* `AlphaLongitudinalEnabled`.  
  2026-07-18 to 2026-08-31. Commits 2b0d7370 0a7e615a 3ce88b29 e282a2f2 91a1f01e. Code `exp_button.py:decide_confirm_outcome`. Tags oplongexp2pnw oplongdisable expbtnguard2pnw.

- <a id="f329"></a>**F329 Path colour shows Experimental or Chill** (ported, both cars)  
  The driving path has different colours in Experimental and in Chill, and it is grey in Chill while the planner allows no gas. *Note:* openpilot now has only one colour rule; the port keeps the old one.  
  2026-12-27 (Kept by the port to 0.11.3 itself; there is no own commit in the list). No own commit in 3devpnw. Code `ui/onroad/model_renderer.py:NO_THROTTLE_COLORS`. Tags port0113.

- <a id="f330"></a>**F330 Personality text does not flicker** (upstream, both cars)  
  The message for a changed following distance is shown once and does not flicker.  
  2026-12-20. Commits 51f51673. Code `selfdrived.py:personalityChanged`. Tags personalityflicker2pnw.

- <a id="f331"></a>**F331 Settings page: a missing setting does not crash the screen** (ported, both cars)  
  If a row uses a setting that is not registered, the row is hidden and the log says so. Before, the whole screen restarted again and again.  
  2026-06-23 to 2026-08-11. Commits d349db0a 326e5bd7 0872ccd8 901f2995. Code `toggles.py:not registered in params_keys.h`. Tags ces2pnw lebowski2pnw.

- <a id="f332"></a>**F332 Settings page: own rows, live state, and grey rows for the other car** (ported, both cars)  
  The Toggles page has the rows of all own features. A default is always OFF, so a feature that runs by default has a row "Disable ...". Rows that are only for one car are grey on the other car, with the reason. Some rows show the live state in the title or text.  
  2026-06-23 to 2026-10-04. Commits 6898a399 e694ca58 3f8df8df fe50f2a3 61418263 60db827c 8becdc00 bf9fb16f 62d4569f 8e517639 f53fbcbb. Code `toggles.py:CAR_GATED`. Tags toggles2pnw toggles-invert2pnw.

- <a id="f333"></a>**F333 Settings rows of openpilot that stay as they are** (upstream, both cars)  
  The Toggles, Device, Software, Network and Developer pages also have the rows of openpilot itself: pairing, calibration reset, restart, language, updates, network and developer functions. They work as in the base software. All buttons that restart something are locked while openpilot steers. *Note:* New from openpilot: Lateral Maneuver Mode. New name: Cabin Camera (before Driver Camera). "initial max speed" is only on the small screen of the comma 4. *Rows:* "Enable openpilot" (`OpenpilotEnabledToggle`, default on), "Disengage on Accelerator Pedal" (`DisengageOnAccelerator`, default off), "Enable Lane Departure Warnings" (`IsLdwEnabled`, default off), "Always-On Driver Monitoring" (`AlwaysOnDM`, default off), "Use Metric System" (`IsMetric`, default off), "Enable ADB" (`AdbEnabled`, default off), "Enable SSH" (`SshEnabled`, default off), "SSH Keys" (`GithubUsername`, default empty), "Joystick Debug Mode" (`JoystickDebugMode`, default off), "Longitudinal Maneuver Mode" (`LongitudinalManeuverMode`, default off), "Lateral Maneuver Mode" (`LateralManeuverMode`, default off), "UI Debug Mode" (`ShowDebugInfo`, default off), "Pair Device" (button), "Reset Calibration" (button), "Reboot" (button), "Power Off" (button), "Dongle ID" (text), "Serial" (text), "Cabin Camera" (button), "Review Training Guide" (button), "Regulatory" (button), "Change Language" (`LanguageSetting`, default en).  
  2026-12-27 (Date of the port; these rows are not our own). No own commit in 3devpnw. Code `toggles.py:OpenpilotEnabledToggle`. Tags port0113.

- <a id="f334"></a>**F334 Settings rows of the small screen (comma 4)** (upstream, device)  
  A comma 4 has other settings pages with these rows. They come from openpilot. Our own rows (Toggles page) are not on the small screen. *Note:* Our device is a comma 3X, which does not use these pages. *Rows:* the 41 rows of the small screen are in the [table](#all-settings-rows).  
  2026-12-27 (Date of the port; these rows are not our own). No own commit in 3devpnw. Code `driving.py:ExperimentalMode`.

- <a id="f335"></a>**F335 Sidebar: name of the car** (ported, both cars)  
  While parked, the sidebar shows the last known car (Tesla or Lightning) in place of "ONLINE".  
  2026-07-18. Commits b849579d 10e56d6a. Code `sidebar.py:display_name`. Tags fpsidebar2pnw.

- <a id="f336"></a>**F336 Small screen (comma 4): same rules for the settings** (ported, device)  
  The pages for the small screen have the same locks while openpilot steers, the same maximum speed display, the same connect server, and a check of the APN text. *Note:* Our device is a comma 3X, so the small screen was not tested on a device.  
  2026-09-29 to 2026-12-17. Commits 8d9b14e9 ae25ba4e 5a3ac9be. Code `network_layout.py:valid_apn`. Tags agnos20pnw reviewfix2pnw uimax2pnw.

### Sound

- <a id="f337"></a>**F337 Audio feedback with a button** (dropped, both cars)  
  A button press recorded a short spoken message in the drive log. This was a function of openpilot, not our own. *Note:* openpilot 0.11.3 removed it. *Other settings:* `RecordAudioFeedback`.  
  2026-12-27 (Date of the port). No own commit in 3devpnw. Tags port0113.

- <a id="f338"></a>**F338 Police alerts: siren sound (switched OFF in the code, banner only)** (ported, both cars)  
  The police siren does not sound. It is switched OFF in the code (SIREN_ENABLED = False) since 2026-07-01, on the owner's wish: only the banner shows. The sound file and the code are still there: with the switch in the source at True, a short siren would sound once for each report 0.5 mile ahead, never over an alert sound of openpilot. *Note:* Same in 3devpnw and in the port. There is no toggle for it.  
  2026-06-28 to 2026-09-05. Commits c0e70379 b9e0184f 5c329434 03de92ca. Code `soundd.py:SIREN_ENABLED`. Tags location2pnw.

### Wi-Fi, LTE and remote access

- <a id="f339"></a>**F339 Connect Backend: choose the server for routes and pairing** (ported, both cars)  
  Four choices on the Network page: PNW (our own server, default), Konik, Custom with an own address that starts with https, and Offline, where nothing leaves the device. The comma keeps one device identity for each server, so you can go back without a new pairing. A change works after a restart. *Note:* Idea from BluePilot. *Rows:* "Connect Backend" (`ConnectBackend`, default PNW), "Custom URL" (`ConnectCustomUrl`, default empty). *Other settings:* `ConnectActiveBackend` `DongleIdCachePnw` `DongleIdCacheKonik` `DongleIdCacheCustom`.  
  2026-07-18. Commits 4f9ac8a2 2b73cf0b 27701c0e. Code `connect_backend.py:reconcile_backend`. Tags connectsel2pnw.

- <a id="f340"></a>**F340 Connect pairing: code and texts for the chosen server** (ported, both cars)  
  The QR code and the texts for pairing show the address of the server that is selected under Connect Backend, by default our own.  
  2026-07-13 to 2026-07-18. Commits 91bd6717 2b73cf0b. Code `connect_backend.py:pairing_host`, `pairing_dialog.py:_pairing_host`. Tags connect-url2pnw connectsel2pnw url2pnw.

- <a id="f341"></a>**F341 Device can be found in the network** (ported, both cars)  
  The comma sends a 1 KB message each 5 minutes on any link and tells our own server its address in the local network. So the owner finds a comma that changes networks.  
  2026-07-08 to 2026-10-15. Commits 19bedc17 081c256f 85d8b812. Code `uploader.py:LOCATOR_PING_S`. Tags connect2pnw uploadgate2pnw.

- <a id="f342"></a>**F342 Guest Wi-Fi terms page** (ported, both cars)  
  The comma accepts the terms page of a known guest Wi-Fi by itself: it opens the page, sends the form and logs in at the gateway. Then it checks for real internet. This runs beside the normal work and never blocks LTE or the hotspot.  
  2026-06-22 to 2026-07-08. Commits e74f1ffa 2b9a7500 bf25dfb3 01fcddf3 3efcef25 ac392881 2ad702ff 761878c7. Code `captive_portal.py:_gateway_login_url`. Tags network2pnw.

- <a id="f343"></a>**F343 Guest Wi-Fi: log in again when the session ends** (ported, both cars)  
  The comma checks the guest Wi-Fi each 5 minutes and logs in again when the session is over, with at most 6 tries in a row.  
  2026-10-13. Commits 46c6ab9f f7dd4393. Code `network_arbiterd.py:PORTAL_RECHECK_S`. Tags portalrecheck2pnw.

- <a id="f344"></a>**F344 Hotspot gives internet over LTE** (ported, both cars)  
  Phones and laptops on the hotspot get internet through the LTE of the comma. The comma sets the needed network rules itself, because the stock software turns them off without a comma prime plan.  
  2026-06-15 to 2026-06-23 (First written on an older branch on 2026-06-15, moved to this line on 2026-06-22). Commits e74f1ffa 8e3c4e24. Code `wifi_manager.py:_set_tethering_nat`. Tags network2pnw.

- <a id="f345"></a>**F345 Hotspot password, address and hidden network rows** (upstream, both cars)  
  The network page also has rows for the password of the hotspot, the address of the comma and a hidden network. *Rows:* "Tethering Password" (set by the device), "IP Address" (display only), "Hidden Network" (button).  
  2026-06-22. Commits e74f1ffa. Code `network.py:Tethering Password`. Tags network2pnw.

- <a id="f346"></a>**F346 Hotspot that stays on** (ported, both cars)  
  The comma keeps its own hotspot on, also after a restart. The row "Enable Tethering" stores the wish, and a small service brings the hotspot back if it goes down. *Row:* "Enable Tethering" (`TetheringEnabled`, default off).  
  2026-06-15 to 2026-06-23 (First written on an older branch on 2026-06-15, moved to this line on 2026-06-22). Commits e74f1ffa 8e3c4e24. Code `network_arbiterd.py:HOTSPOT_SUBNET`. Tags network2pnw network2xnor.

- <a id="f347"></a>**F347 LTE comes back after a carrier block** (ported, both cars)  
  After 4 failed dials the comma stops the modem service for 30 s, then 2, 5 and 10 minutes. Without this pause the carrier never lifts its block. It does not do this in a place without coverage, and it always starts the modem again.  
  2026-06-15 to 2026-12-19 (First written on an older branch on 2026-06-15, moved to this line on 2026-06-22). Commits e74f1ffa 9553c7a1 5e648823 da5c86b0 c42992e7 87767d7a 97ddfa3e f13afde5 4b271233 80de5e64 a08d6d8c 64c538b5 d200a345 c81df60f. Code `lte_guard.py:decide_lte_guard`. Tags network2pnw agnos20pnw.

- <a id="f348"></a>**F348 LTE modem port is shared with the eSIM tool** (upstream, device)  
  The eSIM tool and the modem service use one lock for the modem port. A device without an eSIM chip is not stopped any more in its modem setup. *Note:* 0.11.3 has a newer eSIM tool with the same lock. The tool of 0.11.3 waits for the lock without a time limit.  
  2026-09-07 to 2026-12-17. Commits 2a7f769d 6a186281 afa0902e 200b33fa. Code `lpa.py:LPA`. Tags agnos20pnw.

- <a id="f349"></a>**F349 LTE state missing: message in the log** (ported, device)  
  The log says when the modem service stops and when it is back.  
  2026-12-17. Commits dbc26c1e 21e0554b. Code `hardwared.py:report_modem_state`. Tags agnos20pnw.

- <a id="f350"></a>**F350 LTE through the modem service of AGNOS 20** (upstream, both cars)  
  The comma reads the LTE state from the modem service of the new system. The old ModemManager is gone. *Note:* 0.11.3 has this in a simpler form. Our checks are separate entries.  
  2026-12-17. Commits dbc26c1e 81e46cdc. Code `comma/hardware.py:get_modem_state`. Tags agnos20pnw.

- <a id="f351"></a>**F351 LTE with a SIM that has only LTE** (ported, both cars)  
  A small patch of the modem service at start lets it dial when only the LTE data network is registered. Carriers without 2G or 3G voice work with it. If the patch cannot be made, the stock service runs and an error is stored.  
  2026-12-20. Commits c57ea806 8f594334 2ce3fb61 836e2682 2a931243 6ccd86df. Code `modem_pnw.py:make_do_searching`. Tags agnos20pnw.

- <a id="f352"></a>**F352 LTE: odd modem values cannot crash the hardware service** (ported, both cars)  
  Values of the modem with a wrong type are ignored. Channel numbers above 65535 (LTE bands 66 and 71) are sent as 0 and do not stop the hardware service.  
  2026-12-17. Commits 21e0554b d511a0d1 6a186281 ba148bb6 7138f0d7 afa0902e. Code `comma/hardware.py:MODEM_STATE_TYPES`. Tags agnos20pnw.

- <a id="f353"></a>**F353 Metered or free: an unknown link counts as metered** (ported, both cars)  
  The comma looks at the link that really carries the data. If the cost of this link is not known, it counts as metered, so no large upload can start by mistake. *Note:* Upstream reads an unknown Wi-Fi as free. *Rows:* "Cellular Metered" (`GsmMetered`, default on), "Wi-Fi Network Metered" (default).  
  2026-12-17. Commits d511a0d1 6a186281 ba148bb6 7138f0d7 afa0902e. Code `comma/hardware.py:get_network_metered`. Tags agnos20pnw.

- <a id="f354"></a>**F354 Mobile network: access point name (APN) is checked, and the roaming row** (ported, both cars)  
  The APN Setting row takes only letters, digits, dot, hyphen and underscore, because a wrong character breaks the dial command. "Enable Roaming" is off until you switch it on: the setting GsmRoaming has no default value in the code, and a value that is not set counts as off. *Note:* The modem service of AGNOS reads both settings and dials again when they change. *Rows:* "APN Setting" (`GsmApn`, default empty), "Enable Roaming" (`GsmRoaming`, default off (no default set in the code, not set = off)).  
  2026-12-17. Commits ae25ba4e 5a3ac9be. Code `wifi_manager.py:valid_apn`. Tags agnos20pnw.

- <a id="f355"></a>**F355 Old cellular helper script cell.sh** (retired, device)  
  The script scripts/cell.sh was for the old modem control. *Note:* Removed before the port: it could not work on AGNOS 20, which controls the modem in another way.  
  2026-12-19. Commits 99d01c74. Tags agnos20-audit.

- <a id="f356"></a>**F356 Registration waits for the modem number** (ported, both cars)  
  The comma registers only when the modem number (IMEI) can be read. In offline mode it goes on without a registration and does not wait for ever. A missing registration is shown in the log.  
  2026-07-18 to 2026-12-20. Commits 4f9ac8a2 dbc26c1e d200a345 c81df60f 8f594334. Code `comma/hardware.py:get_imei`. Tags agnos20pnw connectsel2pnw.

- <a id="f357"></a>**F357 Remote commands "list networks" and "take a photo"** (dropped, both cars)  
  The connect server could ask the comma for the list of Wi-Fi networks and for a photo. These commands were part of the stock software. *Note:* Removed by comma in 0.11.3 (getNetworks and takeSnapshot). We did not bring them back.  
  2026-03-19. Commits b6547b2e. Tags athena.

- <a id="f358"></a>**F358 Remote commands: quick answer to connect** (upstream, both cars)  
  An answer to the connect server is not held back by a large low priority message.  
  2026-07-08. Commits 7e959434. Code `athenad.py:send_queue_push`. Tags upstream2pnw.

- <a id="f359"></a>**F359 Remote SSH over Tailscale** (ported, both cars)  
  You can reach the comma by SSH from anywhere through your own Tailscale network. It is on by default but does nothing before you put a key file on the device. The toggle row shows the state. *Note:* From 2026-09-30 to 2026-10-01 this was an opt-in toggle. The key is never written to a log. *Row:* "Disable Remote SSH (Tailscale)" (`DisableTailscale`, default off). *Other settings:* `TailscaleStatus`.  
  2026-09-30 to 2026-10-01. Commits 1610cd2a a47a1de7 27a734b0 e39bcb44 5cef4ab8 60db827c 62d4569f. Code `tailscale_pnw.py:TailscaleDaemon`. Tags tailscale2pnw toggles2pnw.

- <a id="f360"></a>**F360 Tailscale program: fixed version and checksum** (ported, both cars)  
  Tailscale 1.102.4 (about 36 MB) is downloaded once, never while driving, and used only when the checksum is right.  
  2026-09-30. Commits 1610cd2a. Code `tailscale/installer.py:sha256`. Tags tailscale2pnw.

- <a id="f361"></a>**F361 Wi-Fi connects by itself again after the hotspot** (ported, both cars)  
  The hotspot switches automatic connection off for the other networks. When the hotspot is off, the comma switches it on again, also after a crash.  
  2026-08-22. Commits 6c92e476. Code `network_arbiterd.py:_wifi_autoconnect_repair`. Tags wifirepair2pnw.

- <a id="f362"></a>**F362 Wi-Fi network that you pick by hand stays** (ported, both cars)  
  A network that you tap in the settings is kept. It ends only when a preferred network that is marked unmetered arrives, or when the link is lost. *Other settings:* `WifiManualPick`.  
  2026-09-13 to 2026-09-15. Commits 67eacc66 43036409 989427d3 b1a901c0 4f84801a. Code `network_arbiter.py:judge_pin`. Tags netscanpin2pnw pinunmetered2pnw pinconfigured2pnw netrank2pnw.

- <a id="f363"></a>**F363 Wi-Fi preferred networks** (ported, both cars)  
  You can save preferred networks. When one is in range, the comma leaves its hotspot and joins it. Names are compared without a difference between capital and small letters. *Note:* "Add Network Here" saves the network with the present place. "Priority Networks" shows the list and removes entries. *Rows:* "Add Network Here" (`TetheringPriorityNetworks`, default empty list), "Priority Networks" (`TetheringPriorityNetworks`, default empty list). *Other settings:* `TetheringPriorityWifi`.  
  2026-06-15 to 2026-08-20 (First written on an older branch on 2026-06-15, moved to this line on 2026-06-22). Commits e74f1ffa bfb6d9e1 d8282512. Code `priority_networks.py:select_available`. Tags network2pnw.

- <a id="f364"></a>**F364 Wi-Fi search only near saved places** (ported, both cars)  
  The comma looks for a preferred network only within 250 m of its saved place, because each search disturbs the hotspot. It learns the place by itself. A network that moves with the car has no place. *Other settings:* `TetheringHomeLocation`.  
  2026-06-15 to 2026-08-20 (First written on an older branch on 2026-06-15, moved to this line on 2026-06-22). Commits e74f1ffa 081c256f d8282512. Code `geo_gate.py:HOME_GEOFENCE_M`. Tags network2pnw uploadgate2pnw2.

- <a id="f365"></a>**F365 Wi-Fi service starts again after a crash** (ported, both cars)  
  The program that chooses the network starts again when it crashes. So a parked LTE cannot stay off. A crash does not block openpilot.  
  2026-12-17. Commits 4ad611ee. Code `process_config.py:network_arbiterd`. Tags agnos20pnw.

- <a id="f366"></a>**F366 Wi-Fi: a failed join costs seconds, not minutes** (ported, both cars)  
  After a short failure the comma tries once more at the next look, 20 s later. A network that fails again is left alone for 1, 5 and then 15 minutes. A network is not blamed when the state could not be read.  
  2026-09-14 to 2026-09-15. Commits f65fdbda 944f5680. Code `network_arbiter.py:classify_join_failure`. Tags hotspotretry2pnw arbiterfu2pnw.

- <a id="f367"></a>**F367 Wi-Fi: an unreadable state never moves the radio** (ported, both cars)  
  When the active network cannot be read, the comma keeps the link for up to 120 s and does not change the network.  
  2026-09-14. Commits ff811dea a0dd8097. Code `network_arbiterd.py:ACTIVE_UNREADABLE_HOLD_S`. Tags unreadhold2pnw.

- <a id="f368"></a>**F368 Wi-Fi: the cheapest network wins** (ported, both cars)  
  All saved networks in range are ranked: unmetered first, then unknown, then metered, and last the own hotspot with LTE. Between equal ones a preferred network wins, in the order of the list. On a costly link the comma looks for a better one each 120 s. *Note:* DisableNetworkCostLadder has no row in the settings. It brings back the old simple rule. *Other settings:* `DisableNetworkCostLadder`.  
  2026-09-11 to 2026-09-13. Commits eedddfa6 67eacc66 43036409 989427d3 8546e172. Code `network_arbiter.py:choose_wifi`. Tags netcosttier2pnw netscanpin2pnw netrank2pnw.

### Uploads and recording

- <a id="f369"></a>**F369 Cabin and microphone recording rows** (upstream, both cars)  
  Two rows of the stock software choose if the cabin camera and the sound are recorded and sent. *Rows:* "Record and Upload Cabin Camera" (`RecordFront`, default off), "Record and Upload Microphone Audio" (`RecordAudio`, default off).  
  2026-03-19. Commits b6547b2e. Code `toggles.py:RecordAudio`. Tags upstream.

- <a id="f370"></a>**F370 Files that connect asks for go over a preferred Wi-Fi only** (ported, both cars)  
  A file that you ask for in the connect app waits for a preferred Wi-Fi. A running one stops when that network is lost. The log says once that it waits.  
  2026-12-26. Commits a27bc7d3 e5037a7e 2970eb57 19ee1861 bc834b9b 943a410b. Code `athenad.py:note_hold`. Tags uploadpref2pnw.

- <a id="f371"></a>**F371 Firehose page: the real upload state** (ported, both cars)  
  The page says ACTIVE only when files can really upload now, else that it waits for a preferred Wi-Fi. An error is shown as UNKNOWN and not as active. *Note:* The upload rules themselves are in the upload entries.  
  2026-08-20 to 2026-12-26. Commits d8282512 a27bc7d3. Code `mici/layouts/settings/firehose.py:upload_pause_reason`. Tags uploadgate2pnw2 uploadpref2pnw.

- <a id="f372"></a>**F372 Full disk: alert when unsent recordings are deleted** (ported, both cars)  
  When the disk is full and drives are deleted before their upload, an alert on the home screen and a log record say how much was lost since the start. *Other settings:* `Offroad_UnuploadedDataDeleted`.  
  2026-09-24 to 2026-10-14. Commits ff8a50aa c7aa027d 43f7021e. Code `alerts_offroad.json:Offroad_UnuploadedDataDeleted`, `deleter.py:report_unuploaded_loss`. Tags deleterloss2pnw.

- <a id="f373"></a>**F373 Full disk: files that are already sent go first** (ported, both cars)  
  When less than 5 GB or 10 % is free, the comma first deletes files that are already in the storage. After that it deletes HD video that was not sent, and logs that were not sent only at the very end.  
  2026-06-22 to 2026-10-14. Commits 81ef0776 702487b1 0fd1791e 43f7021e. Code `deleter.py:strip_hd_video`. Tags uploadprio2pnw deleterhdfirst2pnw.

- <a id="f374"></a>**F374 Full disk: the clean-up cannot stop by itself** (ported, both cars)  
  One folder that cannot be read does not end the clean-up, and the mark "keep this drive" is read new each time.  
  2026-09-24. Commits ff8a50aa 6f373671 3f47edf9. Code `deleter.py:getxattr_uncached`. Tags deleterrain2pnw rule2fixes2pnw.

- <a id="f375"></a>**F375 No recording while in Park** (ported, both cars)  
  The comma records nothing while the lever is in Park. It stops after 30 s in Park and starts at once when you leave it. An electric truck that charges for hours no longer fills the disk (about 750 MB each hour). *Note:* RecordWhileParked=1 records also in Park. It has no row in the menu. *Other settings:* `GearPark` `RecordWhileParked`.  
  2026-09-13 to 2026-09-14. Commits e747976d 9f6ca9f0 f93e8763. Code `park_record_gate.py:ParkRecordGate`. Tags parknorec2pnw gearunknown2pnw gearparkcan2pnw.

- <a id="f376"></a>**F376 No video while in Park (optional)** (ported, both cars)  
  With this setting the logs go on in Park, but no camera file is written. *Note:* No row in the menu. Has an effect only when recording in Park is on or in the first 30 s. *Other settings:* `SkipVideoWhenParked`.  
  2026-08-21 to 2026-08-22. Commits da614e29 5ff1f8c5 29005da6. Code `loggerd.cc:SkipVideoWhenParked`. Tags parkedvideo2pnw.

- <a id="f377"></a>**F377 Recorder does not crash at a very short video** (ported, both cars)  
  A video that closes before its first picture no longer crashes the recorder.  
  2026-12-26. Commits c292141e. Code `video_writer.cc:header_written`. Tags loggerdtrailer2pnw.

- <a id="f378"></a>**F378 Sidebar: upload state and speed** (ported, both cars)  
  The word CONNECT is green while the small log files upload and blue while video and full logs upload, with the speed in Mbps. It goes back to normal within about a second when the network is lost. *Other settings:* `FirehoseActive` `FirehoseSpeed` `Pass1UploadActive`.  
  2026-06-23 to 2026-07-09. Commits 8144fdbb 6122bef6 0ad255cd 4b5cdac8 c591b1f0. Code `sidebar.py:FirehoseSpeed`, `uploader.py:_firehose_network_guard`. Tags connect-upload-status connect2pnw.

- <a id="f379"></a>**F379 Smaller log while in Park (optional)** (ported, both cars)  
  With this setting the full log keeps only few messages while the car is in Park. *Note:* No row in the menu. *Other settings:* `ThinRlogWhenParked`.  
  2026-09-05. Commits 627a9c4b. Code `loggerd.cc:ThinRlogWhenParked`. Tags parkedlog2pnw.

- <a id="f380"></a>**F380 System logs to connect wait on a paid link** (ported, both cars)  
  The system logs (up to 200 MB after a long time offline) wait until the network is allowed. No file is lost or sent twice.  
  2026-09-15 to 2026-12-26. Commits f02d6864 a27bc7d3. Code `athenad.py:LOG_FORWARD_RECHECK_S`. Tags athenalogmeter2pnw uploadpref2pnw.

- <a id="f381"></a>**F381 Uploads give way to the driving programs** (ported, device)  
  The uploader runs with the lowest priority (nice 19) and looks at the network again after 5 to 10 s when parked.  
  2026-12-26. Commits fcd48160 09ce895e a27bc7d3. Code `uploader.py:nice`. Tags jlswitch2pnw uploadpref2pnw.

- <a id="f382"></a>**F382 Uploads go to the owner's own storage** (ported, both cars)  
  All drive files go to our own server by default, also when the setting is lost after a new install. With comma's address the files would be marked as sent without being stored.  
  2026-06-23 to 2026-07-13. Commits d089369d 91bd6717. Code `common/api.py:API_HOST`. Tags connect2pnw.

- <a id="f383"></a>**F383 Uploads of the full logs and the HD road video** (ported, both cars)  
  The comma also sends the full logs and the HD video of the two road cameras by itself, not only the small files. The order is: small device logs, small drive logs, small video, full logs, and last the HD video. The video of the cabin camera is never sent by itself.  
  2026-06-15 to 2026-09-23 (First written on an older branch on 2026-06-15, moved to this line on 2026-06-22). Commits 81ef0776 d089369d 702487b1 c2ac9399. Code `uploader.py:uploadable_firehose_files`. Tags connect2pnw uploadprio2pnw cesarchive2pnw.

- <a id="f384"></a>**F384 Uploads only over a preferred Wi-Fi** (ported, both cars)  
  Drive files go only over a Wi-Fi in your list of preferred networks, driving or parked. After a change of the network the comma waits 90 s. A file that is being sent stops within about 1 s when the network is lost. *Note:* Owner rule of 2026-12-26. *Other settings:* `OnPriorityNetwork`.  
  2026-12-26. Commits a27bc7d3 e5037a7e 2970eb57 19ee1861 bc834b9b 943a410b. Code `uploader.py:UploadLink`. Tags uploadpref2pnw.

- <a id="f385"></a>**F385 Uploads: errors on the screen** (ported, both cars)  
  The debug box shows UP ERR with the reason: not allowed (401), refused again and again (412) or a wrong clock. Lost connections are not shown. *Other settings:* `LastUploadError`.  
  2026-07-13 to 2026-10-15. Commits 9063aae0 06e50c9e d3f03a0b 85cbd7e5 9b366858 6f432e2a 85d8b812. Code `uploader.py:_record_upload_error`. Tags uploadretry2pnw upload412ui2pnw uploadauth2pnw.

- <a id="f386"></a>**F386 Uploads: hold the HD video** (ported, both cars)  
  With this toggle the HD video stays on the device. Logs and the small video still go. *Row:* "Defer HD Video Upload" (`DeferHDVideoUpload`, default off).  
  2026-07-06. Commits 5db7e686. Code `uploader.py:DEFER_HD_PARAM`. Tags connect2pnw.

- <a id="f387"></a>**F387 Uploads: no file is lost without a word** (ported, both cars)  
  Only the answer 200 or 201 counts as sent. A failed file is tried again after 15 minutes and is never marked as sent. *Note:* The stock software counts the answers 401, 403 and 412 as sent.  
  2026-07-13 to 2026-10-15. Commits 9063aae0 06e50c9e 6f432e2a 85d8b812. Code `uploader.py:RETRY_COOLDOWN_S`. Tags uploadretry2pnw uploadauth2pnw.

- <a id="f388"></a>**F388 Uploads: older rules for the network** (retired, both cars)  
  Earlier rules: only when parked, only at home, or on each free Wi-Fi. *Note:* Replaced by "Uploads only over a preferred Wi-Fi" on 2026-12-26.  
  2026-06-25 to 2026-09-10. Commits 3679a5b0 31198198 081c256f d8282512 6ad65ca2 718079e7. Tags uploadgate2pnw uploadgate2pnw2 uploadanywifi2pnw uploadgate3pnw connect2pnw.

- <a id="f389"></a>**F389 Uploads: one HD video between small files** (retired, both cars)  
  The uploader sent one HD file after some small files, so that video was not left behind. *Note:* Removed on 2026-09-23: now each log goes before any video.  
  2026-06-23 to 2026-09-23. Commits d089369d 702487b1 c2ac9399. Tags connect2pnw.

- <a id="f390"></a>**F390 Uploads: skip the wide camera** (ported, both cars)  
  A setting without a row in the menu leaves the wide camera video on the device. It is not marked as sent, so it can go later. *Other settings:* `SkipWideCameraUpload`.  
  2026-08-27 to 2026-09-24. Commits 702487b1 572e3424 1b6b9556. Code `uploader.py:SKIP_WIDE_PARAM`. Tags uploadprio2pnw rule2fixes2pnw.

- <a id="f391"></a>**F391 Uploads: small device logs always arrive** (ported, both cars)  
  The curve and event logs of the device are sent from 3 fixed folders and only with fixed file names. A key file can never be sent by mistake. On a paid link only these small files go, at most 50 MB for each Pacific day.  
  2026-09-17 to 2026-09-23. Commits b4dca6f4 bf9889c4 4b901737 0217c78d 4c1cc390 c2ac9399 1090a083. Code `uploader.py:step_metered`. Tags ceslogup2pnw cesarchive2pnw.

- <a id="f392"></a>**F392 Uploads: small fixes of December 2026** (ported, device)  
  A review found small faults in the uploader, for example in its messages. They are fixed. *Note:* The commit also has small fixes for steering and alerts.  
  2026-12-27. Commits a3d61369. Code `uploader.py:_pnw_log_note`. Tags reviewfix2pnw.

- <a id="f393"></a>**F393 Uploads: wait for the right time** (ported, both cars)  
  Uploads start only when the clock is valid, because a wrong time gives a wrong signature. After 10 minutes with a wrong clock the screen says so.  
  2026-10-15. Commits 6f432e2a 85d8b812. Code `uploader.py:clock_valid`. Tags uploadauth2pnw.

### Updates, start and system

- <a id="f394"></a>**F394 AGNOS 19.6 and 19.7 (older system versions)** (retired, both cars)  
  From August to December 2026 our 0.11.1 version ran on AGNOS 19.6 and then 19.7. *Note:* Replaced by AGNOS 20.8.  
  2026-08-15 to 2026-09-05. Commits 20944530 c96e18f9 b96c62f0. Tags agnos.

- <a id="f395"></a>**F395 AGNOS 20.8 system** (upstream, both cars)  
  The comma runs AGNOS 20.8, the operating system of the newest comma software. *Note:* 0.11.3 pins the same version. We changed first on our own on 2026-12-17.  
  2026-12-17 to 2026-12-20. Commits c341b2f9 dbc26c1e ba5e30a6 0330231e 62861e1b 97cb5087 5ae43293 87f9f3ca 5ad82010 19f8e9a1 c49e7723 4aae45b4 cd0b1a05 261f7102. Code `launch_env.sh:AGNOS_VERSION`. Tags agnos20pnw.

- <a id="f396"></a>**F396 AGNOS package overlay for openpilot 0.11.1** (dropped, device)  
  A folder with extra Python packages let openpilot 0.11.1 start on AGNOS 19.6 and later. It installed itself and said loudly when it was missing. *Note:* Not needed: 0.11.3 is made for the packages of its own AGNOS version. The page AGNOS19-COMPAT.md stays for the old version, the script is gone. The folder stays on the device for the way back.  
  2026-08-15 to 2026-12-19. Commits 8c59e3e5 b9732b23 5846570b f25d041d 17928722 b96c62f0 d5ccb023 6a97849d 64c538b5 d200a345. Tags agnos19-compat overlayassert2pnw agnos20-audit.

- <a id="f397"></a>**F397 AGNOS version mismatch does not trap the device** (ported, both cars)  
  When the system version is not the expected one and the system update fails, the comma starts anyway, shows it and stores an error. The stock software tries for ever.  
  2026-12-17. Commits ad8da9b3 df76e599. Code `launch_chffrplus.sh:AGNOS_MISMATCH`. Tags agnos20pnw.

- <a id="f398"></a>**F398 Background work on the screen has low priority** (upstream, device)  
  The helper programs of the screen for alerts and prime status no longer run with real-time priority.  
  2026-07-08. Commits 00e274e7. Code `realtime.py:drop_realtime`. Tags upstream2pnw.

- <a id="f399"></a>**F399 Boot errors go to the log** (ported, device)  
  Errors that happen before openpilot runs (modem patch, wrong system version) are stored in a file and written to the log at the start.  
  2026-12-20. Commits 8f594334 2a931243. Code `manager.py:log_boot_failure_markers`. Tags agnos20pnw.

- <a id="f400"></a>**F400 Clock: a date is used only when it can be real** (ported, both cars)  
  The device has no working battery clock. A time before the build date of the system plus one day is not trusted. This holds for file names, for the daily data limit, and for prices, ages and daily files of the location services.  
  2026-09-23. Commits 37206c2d 465e0a69. Code `time_helpers.py:wall_time_valid`. Tags clockvalid2pnw.

- <a id="f401"></a>**F401 Extra programs cannot stop driving** (ported, both cars)  
  A crash of the map programs, the location service, the curve table updater, remote access, Jetlink, the software updater or the network program does not block or stop openpilot. Only the feature itself is off then. All other programs still count.  
  2026-06-23 to 2026-12-27. Commits e511771d e39bcb44 96fad9fd. Code `selfdrived.py:NON_ESSENTIAL_PROCS`, `selfdrived.py:curvedb_updated`. Tags mapd2pnw tailscale2pnw reviewfix2pnw.

- <a id="f402"></a>**F402 Fixes from the port review: small faults in the control programs** (ported, both cars)  
  A dead updater or Wi-Fi program does not end a drive any more. A tick without signals ends a curve slowdown cleanly. A zero steering value cannot crash the alert logic. A failed switch read in lane centering or the uploader is logged once.  
  2026-12-27. Commits a3d61369. Code `ces_pnw.py:note_fail`. Tags reviewfix2pnw.

- <a id="f403"></a>**F403 Ford angle steering choice survives a change of the car** (ported, Lightning)  
  At each start the comma sets the steering choice for the truck again from the toggle. A stay in the Tesla cannot switch it off any more. *Note:* The toggle itself is in the group Ford F-150 Lightning. *Other settings:* `FordAngleLateral`.  
  2026-08-11. Commits efbc6555. Code `manager.py:NoFordAngleSteering`. Tags toggles-invert2pnw.

- <a id="f404"></a>**F404 Fork messages have their own place in the log format** (changed, both cars)  
  All own events and values are in custom.capnp and not in the message file of openpilot. So a new version of openpilot does not use the same numbers and cannot read them as something else. The own messages are for events, steering only, panda state, radar state, curve speed, car state, Experimental mode, map and Jetlink. *Note:* New in the port: selfdriveStatePnw carries the state of Experimental mode, and more values of the car state are in carStatePnw, because the base now uses their old numbers.  
  2026-09-21. Commits f71061a5 6e0f49c4 674e0df1. Code `custom.capnp:OnroadEventsPnw`, `custom.capnp:PandaStatesPnw`. Tags capnpfork2pnw.

- <a id="f405"></a>**F405 Important programs start again after a crash** (ported, both cars)  
  The screen, the car program, the network choice, the map bridge, Tailscale, Jetlink and the curve table updater start again when they crash. comma removed this from 0.11.3, we brought it back. *Note:* Before the port the stock manager had this function.  
  2026-07-11 to 2026-12-17. Commits 47be4783 23f0f47d 4ad611ee. Code `process.py:restart_if_crash`. Tags manager.

- <a id="f406"></a>**F406 Large files come from our own repository** (changed, both cars)  
  Models, pictures and sounds load from the file store of our own GitHub repository. The tool for this is changed from comma's own client to git-lfs, because comma's client reads only comma's store. *Note:* Changed inside: comma's lfs client is replaced by git-lfs. The driver sees no difference.  
  2026-07-09 to 2026-12-20. Commits 376f0851 dcda290d 95eed237. Code `lfs.sh:git-lfs`. Tags updlfs2pnw.

- <a id="f407"></a>**F407 Motion sensor: fault messages** (ported, both cars)  
  The motion sensor runs on core 2 with priority 10. When its interrupt cannot be moved there, the sensor goes on and the log says it. The stock software would end the sensor program. *Note:* The core and the priority are the same upstream. The messages are ours.  
  2026-12-17. Commits ba5e30a6 d511a0d1 6a186281 ba148bb6. Code `sensord.py:cloudlog`. Tags agnos20pnw.

- <a id="f408"></a>**F408 Old toggle values are taken over** (ported, both cars)  
  Four toggles changed from "turn on" to "turn off". The old choice of the driver is carried over once. *Note:* Lane change without a push, Ford angle steering, location services and the speed limit display. *Other settings:* `TogglesInvertedMigrated` `NudgelessLaneChange` `LocationServicesEnabled` `ShowSpeedLimit`.  
  2026-08-11. Commits fe50f2a3. Code `manager.py:TogglesInvertedMigrated`. Tags toggles-invert2pnw.

- <a id="f409"></a>**F409 Panda USB port works at a fast start** (ported, both cars)  
  The panda program opens the USB port of the panda itself when the system has not done it yet. Without this the external panda could be missing after the start. *Note:* Important for the Tesla, which has a second panda on USB.  
  2026-12-19. Commits fec5258a 64c538b5 c81df60f. Code `pandad.py:chmod`. Tags agnos20-audit.

- <a id="f410"></a>**F410 Pause Updates: row that stops the updater at once** (ported, both cars)  
  The row "Pause Updates" on the Software page stops and starts the updater within about a minute, without a restart. While it is ON the device loads and installs no updates. *Row:* "Pause Updates" (`DisableUpdates`, default off).  
  2026-06-22 to 2026-07-11. Commits ee09e41d ccec4259 e74f1ffa. Code `updated.py:DisableUpdates`, `ui/layouts/settings/software.py:DisableUpdates`. Tags location2pnw network2pnw update2pnw.

- <a id="f411"></a>**F411 Processor cores that are switched off cannot stop a program** (changed, device)  
  Cores 4 to 7 can be off to save power. A program that asks for such a core keeps the cores that it has. Before, driver monitoring stopped again and again with "Process Not Running". *Note:* The port also writes an error to the log when this happens; before it was silent. The port adds the log line.  
  2026-05-31 to 2026-06-22 (First built on 2026-05-31 on the older xnor base; in this line since 2026-06-22). Commits eecc900e. Code `realtime.py:sched_getaffinity`, `realtime.py:set_core_affinity`. Tags dmon2pnw.

- <a id="f412"></a>**F412 Processor limits and interrupts for AGNOS 20** (upstream, device)  
  The fast cores are capped at 1689 MHz, and the interrupts of the video encoder and the sensors are on core 2. The hardware service goes on when one system thread is missing.  
  2026-12-17 to 2026-12-19. Commits ba5e30a6 4aae45b4. Code `comma/hardware.py:set_power_save`. Tags agnos20pnw agnos20-audit.

- <a id="f413"></a>**F413 Release: the unused large model is left out** (ported, device)  
  The release branch does not hold model files that this device does not use.  
  2026-07-20. Commits f0e467da. Code `build_stripped.sh`. Tags release.

- <a id="f414"></a>**F414 Restart, power off and install buttons are locked while openpilot steers** (changed, both cars)  
  Nothing on the screen can restart, update, uninstall or switch off the device while openpilot controls the car, also when only the steering is on, and also not the alert "Reboot and Update". A refused restart is in the log. If the driving software went silent, the lock ends after 15 s. *Note:* On 0.11.3 the buttons are grey and ask again at the tap; before they were hidden.  
  2026-12-27. Commits f662d299 0bc8d9a2 0dd9a22c. Code `in_control.py:in_control`, `ui_state.py:may_restart`. Tags reviewfix2pnw.

- <a id="f415"></a>**F415 Screen drawing: a Wi-Fi search does not slow it** (ported, both cars)  
  The screen program no longer receives each signal of a Wi-Fi search, which made short stops of the picture. It reads the list of networks only when the Wi-Fi page is open.  
  2026-12-24. Commits 3ad3cedf. Code `test_wifi_scan_signals_pnw.py`, `wifi_manager.py:_monitor_state`. Tags uiprio3pnw.

- <a id="f416"></a>**F416 Screen drawing: exact 20 pictures a second** (upstream, device)  
  The wait between two pictures no longer drifts away from the display.  
  2026-07-08. Commits 59a96e02. Code `application.py:vblank_control`. Tags upstream2pnw.

- <a id="f417"></a>**F417 Screen drawing: in step with the camera** (ported, device)  
  Each drawing ends about 32 ms after a camera frame. So the screen and the driving model do not use the graphics chip at the same moment.  
  2026-12-25. Commits 1ded57e0 2c9b0d9f. Code `camera_phase.py:CameraPhase`. Tags uiphase2pnw.

- <a id="f418"></a>**F418 Screen drawing: main thread on its own core, helpers with low priority** (changed, both cars)  
  Only the drawing thread of the screen has high priority and runs on core 0. Its helper threads, the Wi-Fi ones too, run on cores 0 to 3 with normal priority, so they cannot delay the driving model and the picture stays smooth. *Note:* 0.11.3 has an own solution on core 5. We kept ours, because it was measured on this device.  
  2026-07-08 to 2026-12-24. Commits 00e274e7 342f2fac. Code `ui/ui.py:make_renderer_realtime`, `helper_cores.py:use_helper_cores`. Tags uiprio2pnw uicore2pnw.

- <a id="f419"></a>**F419 Screen: a slow system service at start does not stop it** (ported, both cars)  
  When the system bus or the Wi-Fi service answers late at start, or a Wi-Fi thread fails, the screen program logs it and goes on.  
  2026-12-19. Commits ba6fcd29 64c538b5 d200a345 c81df60f. Code `test_wifi_dbus_start_pnw.py`, `wifi_manager.py:_monitor_thread`. Tags agnos20-audit.

- <a id="f420"></a>**F420 Screen: settings are read twice a second** (ported, device)  
  The mode button and the screen state read their settings 2 to 5 times a second and not at each picture. This saves processor time while driving.  
  2026-07-13. Commits b95a9e79. Code `exp_button.py:_PARAM_POLL_S`. Tags uicpu2pnw.

- <a id="f421"></a>**F421 Settings calls fit the base version** (retired, device)  
  Early ports used a call form that the base version did not know, and the screen crashed. The calls were changed. *Note:* Only for the old base. 0.11.3 knows the form with block=True, and all our calls use it now.  
  2026-06-23. Commits d349db0a. Tags fix.

- <a id="f422"></a>**F422 Settings store: a write in the background is not lost** (ported, both cars)  
  When two writes come at the same moment, or the writer cannot start, the value is still saved, or an error is in the log. The base can lose such a value silently.  
  2026-12-20. Commits 9ddde707 f0b3c666 8f4c654a. Code `params.cc:putNonBlocking`. Tags paramsrace2pnw.

- <a id="f423"></a>**F423 Settings store: all own settings are registered** (ported, both cars)  
  All own settings have a type and a default. A test compares them with the list of the old version, so no setting of the owner is lost at the switch to 0.11.3. *Note:* The settings listed here are still registered, but nothing reads them any more. *Other settings:* `ApiCache_Device` `IsOnroad` `IsTakingSnapshot` `LiveParameters` `OSMDownloadBounds` `OSMDownloadLocations` `Offroad_IsTakingSnapshot` `Offroad_NeosUpdate` `Offroad_NoFirmware` `Offroad_OSMUpdateRequired` `OsmAutoRequested` `OsmDbUpdatesCheck` `OsmDownloadedDate` `OsmLocal` `OsmLocationName` `OsmStateName` `PandaSignatures` `PandaSomResetTriggered`.  
  2026-06-23 to 2026-08-21. Commits d349db0a 326e5bd7 4712fd77 901f2995 b658c4b9 68335967 3c89ed04. Code `test_params_keys_pnw.py`. Tags port0113.

- <a id="f424"></a>**F424 Speed control setting stays when the car is not recognized** (ported, both cars)  
  A start without a car, or with an unknown car, no longer deletes the choice for openpilot speed control or Experimental mode. A bad recognition is also not saved over a good one.  
  2026-07-10 to 2026-07-11. Commits 193e3066 acbe87fa. Code `test_param_preservation.py`. Tags fpcache2pnw fingerprint2pnw.

- <a id="f425"></a>**F425 Start from other places: the base version** (upstream, device)  
  This line of the software starts from the xnor version of openpilot, which supports the Tesla Raven with two pandas. *Note:* Now based on xnor-dev 0.11.3.  
  2026-03-19 to 2026-04-05. Commits b6547b2e e2db4321. Code `.gitmodules:panda`. Tags xnor.

- <a id="f426"></a>**F426 System files are read without a shell** (upstream, device)  
  A small security fix from openpilot for reading protected files.  
  2026-07-08. Commits 1430d44a. Code `common/utils.py:sudo_read`. Tags upstream2pnw.

- <a id="f427"></a>**F427 Update rows of the settings page** (ported, both cars)  
  The software page shows the version, looks for updates, installs them, chooses the branch and removes openpilot. The text says that updates load in the background and are installed at the next restart of the car. *Note:* The rows are from the stock software. The text about the download is ours. *Rows:* "Current Version" (display only), "Download" (button), "Install Update" (button), "Target Branch" (`UpdaterTargetBranch`, default present branch), "Uninstall" (button).  
  2026-07-11. Commits ccec4259. Code `ui/layouts/settings/software.py:_on_select_branch`. Tags update2pnw.

- <a id="f428"></a>**F428 Updates download also while you drive** (ported, both cars)  
  The updater runs all the time, not only when parked, because an electric car can be on for days. It installs only at a restart.  
  2026-07-10 to 2026-07-11. Commits 574c6388 ccec4259. Code `process_config.py:always_run`. Tags update2pnw.

- <a id="f429"></a>**F429 Updates over any connection** (ported, both cars)  
  Software updates load also over LTE or another metered link. The log says which link it was. Large drive files still wait for Wi-Fi. *Note:* The stock software skips a metered link for 3 days.  
  2026-09-13. Commits 2a26c4b0. Code `updated.py:NETWORK_TYPE_NAMES`. Tags updatemetered2pnw.

- <a id="f430"></a>**F430 Updates: a finished download stays ready** (ported, both cars)  
  An update that is ready to install stays ready when a later check fails. Before, a short network fault threw it away.  
  2026-09-13. Commits 4ceac1f7. Code `updated.py:withdraw_staged_update`. Tags keepstaged2pnw.

- <a id="f431"></a>**F431 Updates: files with a wrong owner are repaired** (ported, both cars)  
  Before each check the updater repairs files in the source folder that belong to another user. One such file stopped every update without a word. A repair that fails counts as a failed update, so the update alert comes. When 3 checks in a row need a repair, the log has an error.  
  2026-12-20. Commits 120eddb4 f0b3c666 83e7a191 8f4c654a 222ad6d9. Code `updated.py:repair_ownership`. Tags ownerfix2pnw.

- <a id="f432"></a>**F432 Updates: large files are checked** (ported, both cars)  
  Before an update counts as good, each large file (models, sounds, pictures) is checked by size and hash. An update with only a placeholder for the driving model is refused.  
  2026-12-20. Commits 5b6e94a0 6b92b02a e990cd9a 4c1d68bb d3cb9975. Code `updated.py:check_lfs_files`. Tags updlfs2pnw.

- <a id="f433"></a>**F433 Updates: longer breaks after a failure** (ported, both cars)  
  After a failed download the updater waits 5, 10, 20, 40 and then 80 minutes. The alert "Unable to download updates" comes at the 5th failure, after about 75 minutes.  
  2026-09-13. Commits 0e3956dc 95dd1d96. Code `updated.py:WaitTimeHelper`. Tags updatebackoff2pnw.

- <a id="f434"></a>**F434 Updates: message when a ready update was not installed** (ported, device)  
  When a ready update is not installed at the start, the start script says why. A local fault is no longer shown as "connect to the internet".  
  2026-12-20. Commits f0b3c666 83e7a191 8f4c654a 222ad6d9. Code `launch_chffrplus.sh:overlay_init`. Tags ownerfix2pnw.

- <a id="f435"></a>**F435 Updates: only the wanted version is staged and built once** (ported, both cars)  
  Only the newest version of the chosen branch stays ready. The same version is not built again at each check.  
  2026-12-27. Commits ee295ff8. Code `updated.py:staged`. Tags updater2pnw.

- <a id="f436"></a>**F436 Updates: the large file tool is found and never asks** (ported, both cars)  
  The updater finds git-lfs where AGNOS 20 has it, and it never waits for a password.  
  2026-12-20. Commits 95eed237 a43f930f d3cb9975. Code `updated.py:find_git_lfs`. Tags updlfs2pnw.

### Logs and measurement

- <a id="f437"></a>**F437 Battery log: charge level and energy counters** (ported, both cars)  
  The car code publishes the battery charge once per second, and on the Tesla also the energy counters of the battery. The drive log gets them at the start and end of a drive and once per minute in Park. Each record is saved at once. *Other settings:* `BattStatus`.  
  2026-11-30. Commits cfd29815 1dff6441 1f29b5dd 3d22458f 61ce53f3. Code `battlog.py:BattSchedule`, `battstatus_pnw.py:BattStatus`. Tags chargelog2pnw.

- <a id="f438"></a>**F438 Crash of the car program is written to the log** (ported, both cars)  
  When the program that talks to the car crashes, the full error goes to the log first.  
  2026-07-11. Commits cc8d0c54. Code `card.py:card: fatal crash`.

- <a id="f439"></a>**F439 Cruise drop: log of the reason** (ported, Lightning)  
  Each change of the truck's cruise state is logged with the values that explain it, 10 times per second around the event (record accDrop).  
  2026-09-13 to 2026-09-14. Commits 98404249 67011d2f 0167cd25. Code `accdrop_pnw.py:AccDropLogger`. Tags accdroplog2pnw accdropfix2pnw.

- <a id="f440"></a>**F440 Curve database: observer that only logs** (ported, both cars)  
  The first version of the learned table logs what it would do at each curve and writes its observations to a file of 512 KB at most. It has no control over the car. *Note:* The file work runs outside the control loop since 2026-10-14.  
  2026-09-19 to 2026-12-25. Commits b10a7241 fc1102ed fed2e52d 520d1a2e 66c9f736 73d9aa77. Code `curvedb_shadow.py:CurveDBShadow`. Tags curvedbasync2pnw curvedbshadow2pnw.

- <a id="f441"></a>**F441 Drive log ces_events** (ported, both cars)  
  A drive writes about one line per second with speed, set speed, lead, curve, limit, mode and reasons to /data/pnw/ces_events.jsonl. The file rotates at 20 MB and keeps 8 parts. *Note:* Logging only. The names of some source messages changed with 0.11.3.  
  2026-07-06 to 2026-09-24. Commits 0565e31a 0ba1692b 29e4711f 7a8248a0 610697bd 2e4bcec4 7124b705 b658c4b9 68335967 3c89ed04 702487b1 86b868a5 60550eee b72bed40. Code `ces_pnw.py:_event_record`. Tags vtsctele2pnw satele2pnw bsm2pnw.

- <a id="f442"></a>**F442 Drive log: bad clock is marked** (ported, both cars)  
  A line that was written before the clock was right gets a mark. The clock counts as right one day after the build date of the system.  
  2026-09-23 to 2026-10-19. Commits 37206c2d 465e0a69 b79e928c 21536615. Code `ces_pnw.py:clock_bad`. Tags clockfloor2pnw clockvalid2pnw.

- <a id="f443"></a>**F443 Drive log: lead distance and closing speed** (ported, both cars)  
  The log has the distance, speed and closing rate of the lead and the peak steering rates.  
  2026-08-12. Commits 143c8494 853ca02d. Code `ces_pnw.py:lead_metrics`. Tags leadrate2pnw.

- <a id="f444"></a>**F444 Drive log: learned curve data** (ported, both cars)  
  For each curve the log keeps the highest curvature, the measured yaw and the reasons why a drive does not count. The curve database is built from it.  
  2026-09-16 to 2026-09-17. Commits 2d350728 d7095b9d a0ca8197 91d3945a fa1d5de4 8d408dcf 36f914a1 837326fe. Code `ces_pnw.py:CurvePeak`. Tags curvedbtel2pnw.

- <a id="f445"></a>**F445 Drive log: map way and curve source** (ported, both cars)  
  The log says which source set a curve speed, on which map way the car was, how old the GPS fix is, and the curvature from the map line and from the camera. It shows why a slowdown happened. *Note:* Logging only.  
  2026-08-11 to 2026-09-19. Commits 4f191ee8 ae2db030 c8bfce5b b8a069a9 be6319a0 f89c273e c4aab71d 8899aeca efe8f87d 8678df74 275b0aa5 ed02e0a2 705c74b9 6dce8b11 beb4f54c 21f723d2 bc7ff5d9. Code `ces_pnw.py:waySel`. Tags waysel2pnw viskvis2pnw icbmcurv2pnw icbmconsist2pnw mapcurv2pnw vtscgpsage2pnw foldlog2pnw cargps2pnw.

- <a id="f446"></a>**F446 Drive log: path of the map program** (ported, both cars)  
  The path ahead from the map program is logged when it changes, with a limit on size.  
  2026-09-26. Commits 5eb7692c. Code `ces_pnw.py:mapd_path_encode`. Tags mapdpathlog2pnw.

- <a id="f447"></a>**F447 Drive log: quiet in Park** (ported, both cars)  
  After 30 s in Park the log writes only one line per minute. When the gear is not known it goes on logging.  
  2026-09-14 to 2026-09-19. Commits f93e8763 8b75cd1b 0e4f446a cbed0294 1dd8a1a3. Code `park_tick_gate.py:ParkTickGate`. Tags parkgate2pnw gearparkcan2pnw.

- <a id="f448"></a>**F448 Drive log: written by a separate thread** (ported, both cars)  
  The log file is written by its own thread, so a slow disk cannot delay the control loop. Lost lines are counted and logged. The records are saved when the program ends.  
  2026-10-14 to 2026-12-25. Commits 85faf968 20255402 73d9aa77. Code `ces_pnw.py:_event_writer_main`, `test_cesasyncwrite2pnw.py`. Tags cesasyncwrite2pnw.

- <a id="f449"></a>**F449 Driver monitoring: sleep records in the event log** (ported, both cars)  
  One record each second while the sleep counter runs, so false alerts can be studied. A separate writer with low priority does it.  
  2026-12-20. Commits 28db6c71 c99df518. Code `sleeplog_pnw.py:SleepLogger`. Tags sleep2pnw.

- <a id="f450"></a>**F450 Failures in curve and speed code are always logged** (ported, both cars)  
  Places that hid an error now log it and name the fallback: setting reads, map data, GPS, rain mode, camera path. *Note:* The port adds about 50 more places with one common helper.  
  2026-09-14. Commits fe4bf311 b011fdb7 cbb95a21 e70f5275 131349b3 646fc13c 6dce8b11 78bce4a0 b53650cf 7f9d3e41 c919f6a9 13518480. Code `lib/pnw_vehicle.py:note_fail`. Tags silentexc2pnw silentexc3pnw.

- <a id="f451"></a>**F451 Ford steering failures are always logged** (changed, Lightning)  
  Each fallback in the Ford steering code now writes the full error. First a neutral steering message goes out, then the simpler method takes over. *Note:* New in the port (opendbc commits 98f8dd27 and 3d36138e).  
  2026-12-27. No own commit in 3devpnw. Code `ford/carcontroller.py:_log_failure`.

- <a id="f452"></a>**F452 Lane change: log of a driver who steers against it** (changed, both cars)  
  Only a measurement: when the driver steers against a lane change of openpilot for 0.3 s, a record shows when an automatic stop of the change would have acted. The car does not act on it. *Note:* The record no longer has the field lane_change_ll_prob, because the base removed that value.  
  2026-09-14. Commits d1d2a87d. Code `desire_helper.py:lane_change_abort_shadow`. Tags lcabort2pnw.

- <a id="f453"></a>**F453 Lead lost for a moment: detector that only logs** (ported, both cars)  
  It logs when a close lead disappears while the car closes in on it: 50 m or nearer, more than 2 m/s faster, over 5 m/s, and less than 8 s to contact. It changes nothing in how the car drives.  
  2026-07-14 to 2026-09-14. Commits 47a99c9e e21b51ec 83ac3eb1 7b3d92cf 21581b9c df5733e6 3a361964 041a4213. Code `leadloss_pnw.py:LeadLossHoldShadow`. Tags leadloss2pnw leadlossr2pnw leadlossgate2pnw.

- <a id="f454"></a>**F454 Log of the network and signal on the road** (ported, both cars)  
  Each 15 s the comma logs the link, the operator, the signal and the place. The file turns at 10 MB and the archive holds at most 100 MB. This gives a map of the LTE coverage.  
  2026-07-06 to 2026-12-17. Commits 0ba1692b e81140f0 aa2c045b 81e46cdc. Code `location_servicesd.py:NetLogger`. Tags location2pnw cesarchive2pnw.

- <a id="f455"></a>**F455 LTE signal log** (ported, device)  
  Changes of the LTE signal, the band and the operator are written to the log.  
  2026-06-22 to 2026-12-17. Commits e74f1ffa 9553c7a1. Code `network_arbiterd.py:_log_signal_if_changed`. Tags network2pnw.

- <a id="f456"></a>**F456 Own logs have one folder, /data/pnw** (ported, device)  
  All own logs and files of the device are in one folder for the project, /data/pnw, and not in a folder with a person's name.  
  2026-08-15. Commits 7124b705. Code `ces_pnw.py:/data/pnw/ces_events.jsonl`, `location_servicesd.py:NET_EVENT_LOG`. Tags pnw.

- <a id="f457"></a>**F457 Own logs: old files go to an archive and are uploaded** (ported, both cars)  
  A full event, network or curve log goes to an archive folder with a size limit (2 GiB for the drive log) and is not deleted. The archive is uploaded with the drives, also over LTE with 50 MB per day at most.  
  2026-09-16 to 2026-09-23. Commits b4dca6f4 bf9889c4 4b901737 0217c78d aa2c045b 4c1cc390 c2ac9399 1090a083 3a96f0bf 2d350728. Code `ces_pnw.py:prune_ces_archive`, `pnw_log_archive.py`, `pnw_log_archive.py`. Tags cesarchive2pnw ceslogup2pnw curvedbtel2pnw.

- <a id="f458"></a>**F458 Own message for values of the car (carStatePnw)** (changed, both cars)  
  The values that comma's car message does not have go out in our own message: cluster unit, sign speed limit, Tesla Autopilot state, steering limit and Ford's object ahead. It is sent on every car. *Note:* Changed in the port: cluster unit, sign limit and Autopilot state were fields of comma's carState before. Tools that read new logs must read carStatePnw.  
  2026-12-27 (The message itself is new in the port. The commit named is the same idea for other messages). Commits f71061a5. Code `card.py:_send_car_state_pnw`.

- <a id="f459"></a>**F459 Police forensics log** (ported, device)  
  For each report the log says why it was shown or not shown. The file is at most 2 MB.  
  2026-07-08 to 2026-08-20. Commits 4bd1c98a 5fb1c732. Code `location_servicesd.py:_police_debug_log`. Tags police2pnw policedbguuid2pnw.

- <a id="f460"></a>**F460 Slow control loop: measured and logged** (ported, both cars)  
  When one step of the main program takes more than 50 ms, the log says which part was slow and which files were written last, at most once in 5 s.  
  2026-09-28. Commits ee3fb55f f0fcd785. Code `loopdiag_pnw.py:LoopDiag`. Tags loopdiag2pnw.

- <a id="f461"></a>**F461 Steering event recorder: seconds before and after a steering limit** (ported, both cars)  
  When the steering error passes 8 degrees or the steering is at its limit, about 2.4 s before and 3 s after the event are saved. The record holds the reached side force, the heading, the lead car and the reason that started it. *Other settings:* `SteerEvent`.  
  2026-08-11 to 2026-08-21. Commits de4a61f5 901f2995 999cdf5a 70c80dd0 3928a734 143c8494 853ca02d 4a4d8faa. Code `controlsd.py:SteerEvent`. Tags steerevent2pnw steerpower2pnw leadrate2pnw steertrig2pnw.

- <a id="f462"></a>**F462 Steering limit of the truck: log record** (ported, Lightning)  
  Each change of the steering computer's limit report is written to the drive log (record pscmLim).  
  2026-09-14. Commits 97be35a7 c1f3ffd1 03ee7fc3 d379b4a0 f1d2ca0d. Code `pscmlim_pnw.py:PscmLimitLogger`. Tags pscmlimlog2pnw.

- <a id="f463"></a>**F463 Steering record: limits, errors and curvature 5 times a second** (changed, both cars)  
  The drive log holds the steering state 5 times a second: limit reached or not, angle error, asked and reached curvature, side acceleration, the Take Control alert and the lane centering state. It is also written when CES is off. *Note:* New on 0.11.3: the first failure of each of these records is written to the log (function _telemetry_failed); before it was silent. *Other settings:* `SteerLimitStatus` `SteerEvent`.  
  2026-08-10 to 2026-08-21. Commits 119c5289 c18e73d7 277a48a3 31d49e42 ea552fb9 4f3f9687 de4a61f5 901f2995 999cdf5a 1091b16a 70c80dd0 3928a734 4a4d8faa. Code `controlsd.py:SteerLimitStatus`, `ces_pnw.py:_steer_log_step`. Tags steerlimit-log2pnw steertele2pnw fordkappalog2pnw cessteerlog2pnw steerevent2pnw takecontrol2pnw steerpower2pnw steertrig2pnw.

- <a id="f464"></a>**F464 System log is kept longer, the oldest file goes first** (ported, device)  
  The system log keeps up to 20,000 files or 200 MiB. It deletes the oldest file first and says so when a file younger than 24 hours must be deleted. *Note:* The fix "delete the oldest first" is also in 0.11.3. The larger limits and the message are ours.  
  2026-09-14 to 2026-09-15. Commits 81aba515 acb5a21f fa540a8c db2cec0d. Code `swaglog.py`, `swaglog.py:_warn_if_young`. Tags swaglogrot2pnw swaglogcap2pnw.

- <a id="f465"></a>**F465 Take Control alerts are written to the event log** (ported, both cars)  
  Each "Take Control" alert because of a steering limit gets its own record with start and end, so it can be found after the drive.  
  2026-08-12. Commits 1091b16a. Code `selfdrived.py:_log_take_control_edge`. Tags takecontrol2pnw.

- <a id="f466"></a>**F466 Wheel buttons: names in the drive log** (ported, both cars)  
  The log names the cruise buttons that the driver pressed, so a change of the set speed can be explained. This includes buttons that openpilot itself does not use. *Other settings:* `WheelRocker`.  
  2026-10-21. Commits 0e59f4cd 45eb60b4. Code `accdrop_pnw.py:WheelRocker`, `wheel_buttons_pnw.py:WheelButtons`. Tags wheelbtnlog2pnw.

- <a id="f467"></a>**F467 Which Ford steering method is live** (ported, Lightning)  
  The car code publishes which steering method runs now (angle, four signals or stock), the gap setting and the brake light state. The screen warns when it is not the one that was chosen. *Note:* Commit 720d5eb29f also added the calibration and rain marks on the screen (own entry). 4712fd774b is a build check fix that also registers the param. *Other settings:* `FordLatStatus`.  
  2026-07-12 to 2026-07-20. Commits 402b8aa4 720d5eb2 4712fd77. Code `ford/carcontroller.py:FordLatStatus`. Tags fordlatui2pnw.

- <a id="f468"></a>**F468 Wi-Fi changes are logged** (ported, device)  
  Each change of the active network is in the log, also a change that the system made by itself, with the reason why a costly network was chosen.  
  2026-09-14. Commits 6ee95bac f65fdbda. Code `network_arbiter.py:explain_fallback`. Tags smallfix0914pnw arbiterfu2pnw.

### Tests and developer tools

- <a id="f469"></a>**F469 Badges and prebuilt jobs once a day** (dropped, device)  
  Two GitHub jobs of openpilot ran once a day and not each hour. *Note:* comma removed both jobs in 0.11.3.  
  2026-11-26. Commits 1b58a29a. Tags ci.

- <a id="f470"></a>**F470 Build check for the 3pnw release branch on ARM** (ported, both cars)  
  GitHub builds the software on an ARM computer for each change of the branch 3pnw. The camera and video parts are left out, because they build only on the device. A short document says how a release is made.  
  2026-06-23 to 2026-07-20. Commits d67f0f10 7f874a08. Code `3pnw-release.yaml:3pnw compile check`, `3pnw-release.yaml`. Tags 3pnw ci.

- <a id="f471"></a>**F471 Build on a normal computer and on AGNOS 20** (upstream, device)  
  Extra libraries for the video encoder and USB were linked by hand, so the recorder and the panda program built off the device. *Note:* 0.11.3 solves it in another way: it brings its own ffmpeg and libusb.  
  2026-04-05 to 2026-12-19. Commits e2db4321 7f874a08 42f1677e 4638b97d c49e7723. Code `loggerd/SConscript:ffmpeg_libs`. Tags ci agnos20-audit.

- <a id="f472"></a>**F472 Curve database: build tools, version 2** (ported, both cars)  
  These programs build the real curve table from many drives: they read the logs, test each row against drives that were left out, replay old drives, and write the table for the car. The weekly build in the cloud uses them. *Note:* Moved from tools to openpilot/tools.  
  2026-09-17 to 2026-10-15. Commits a46b90f2 8f2247b0 d3b7242a b4f25881 756b5383 8d7059d8 4131dac7 cecd8d6d 9d9de83b. Code `v2_build.py:build(`, `v2_build.py`. Tags cdbscope2pnw curvedb2pnw tablepin2pnw curvedb curvedblive2pnw dbfirst2pnw.

- <a id="f473"></a>**F473 Curve database: first tools, version 1** (ported, device)  
  Programs for the laptop read the logs, collect the curves and replay them, to test the idea of a learned curve table. *Note:* Moved from tools to openpilot/tools.  
  2026-09-17 to 2026-09-19. Commits a46b90f2 fc1102ed 8f2247b0 d3b7242a. Code `ingest.py`. Tags curvedb2pnw.

- <a id="f474"></a>**F474 Curve database: tool for ramps** (ported, device)  
  Ramps and links can get rows in the table when an option is given (off by default). They use the sharpest drive, and a ramp that ends within 25 m of the main road is refused.  
  2026-10-19 to 2026-10-20. Commits f71df4d8 d6e907d1 c9f09922 e0059cc1 162c2308 ed5f4b87. Code `v2_live_export.py:allow_ramps`. Tags curvedbramps2pnw.

- <a id="f475"></a>**F475 Curve database: tool for rows that may only raise the speed** (ported, device)  
  Curves with few days of data go into the table as "raise only" rows. They can end a slowdown that is too strong but never start one.  
  2026-10-15. Commits 2d76dda7 e1d905a9. Code `v2_live_export.py:raise`. Tags curvedbraiseonly2pnw.

- <a id="f476"></a>**F476 Curve log check tool** (ported, device)  
  This tool checks after a drive that each curve field in the log is there and true.  
  2026-09-16 to 2026-09-23. Commits d7095b9d a0ca8197 91d3945a fa1d5de4 8d408dcf 837326fe 465e0a69. Code `curvedb_telemetry_check.py`. Tags curvedbtel2pnw clockvalid2pnw.

- <a id="f477"></a>**F477 Curve recorder for the tuning of the angle steering** (ported, Lightning)  
  A small script waits for a real curve and then writes the wanted and the reached steering angle, the frames on the wire and the place in the lane. Straight driving is not saved, which cuts the data by about 65 %.  
  2026-07-19 to 2026-08-15. Commits 6922e507 71ad3545 b73c510d 7124b705. Code `angle_curve_logger.py`. Tags angle2pnw angle_curve_logger.

- <a id="f478"></a>**F478 Curve shape replay tool** (ported, device)  
  This tool replays recorded curves with the real functions of the car to test the price of a curve by its shape.  
  2026-09-26. Commits bdaff474 15ec45a7. Code `curveshape/replay.py`. Tags curveshape2pnw.

- <a id="f479"></a>**F479 Event counter tool counts own events too** (ported, both cars)  
  The script that counts the alerts of a drive also counts our own events.  
  2026-09-21. Commits f71061a5 674e0df1. Code `count_events.py:onroadEventsPnw`. Tags capnpfork2pnw.

- <a id="f480"></a>**F480 Golden replay of the curve logic** (ported, both cars)  
  A tool runs recorded drives through the curve logic and compares each number with a stored result. It proves that a change does not alter the curve speed by accident.  
  2026-09-27 to 2026-10-25. Commits f4a330ef a6f838ae 848d115f ad5941df. Code `golden.py:canon(`, `golden.py`. Tags curvebrain2pnw.

- <a id="f481"></a>**F481 Large model files in parts** (dropped, device)  
  A helper that cut large model files into parts. *Note:* The base removed it and nothing uses it.  
  2026-07-08. Commits 40cd9cb6. Tags lebowski2pnw.

- <a id="f482"></a>**F482 Old drives can still be read** (ported, both cars)  
  The replay tool finds out which version wrote a log and gives the right names to the old own events. If it cannot be sure it stops with an error and does not guess. *Note:* The port adds the change from 0.11.1 logs: car state, panda safety model and Experimental mode.  
  2026-09-21. Commits f71061a5 674e0df1. Code `migration.py:migrate_pnwOnroadEvents`. Tags capnpfork2pnw.

- <a id="f483"></a>**F483 Panda, car code and Jetlink come from our own repositories** (changed, device)  
  The panda, opendbc and Jetlink parts are pinned to our own public copies with a fixed version, so a release depends only on them. *Note:* Changed: the panda and opendbc copies have a new branch for this version (master-pnw-0113).  
  2026-06-27 to 2026-12-25. Commits 68d74569 623c4c0f 0a795f46 da328b07. Code `.gitmodules:../pnw-opendbc.git`, `.gitmodules:master-pnw-0113`. Tags pnw.

- <a id="f484"></a>**F484 Release build script does not stop without a message** (upstream, device)  
  The script that makes the release tree failed without a message when the list of files was too long. *Note:* 0.11.3 copies the files in the same safe way.  
  2026-07-20. Commits 483c011a. Code `build_stripped.sh:xargs`. Tags release.

- <a id="f485"></a>**F485 Release check for the friends and release branches** (ported, both cars)  
  Before a release a GitHub job checks four things: the car list is current, the software builds, all pinned parts are really published, and all settings of the screen are registered.  
  2026-07-20. Commits c4ca4926 4712fd77 42f1677e 4638b97d. Code `pnw-release-prep.yaml:release_ready`, `pnw-release-prep.yaml`. Tags release-prep ci.

- <a id="f486"></a>**F486 Replay tool for the CES decisions** (ported, both cars)  
  Plays old event logs through the two versions of the automatic mode choice (CES and CES2) and shows where they would differ.  
  2026-07-12. Commits aa9e93e3. Code `ces2_replay.py`. Tags ces2core2pnw.

- <a id="f487"></a>**F487 Replay tool knows our messages** (ported, both cars)  
  The process replay gives our own messages to the programs that need them, so a recorded drive can be played with the new code.  
  2026-12-20. Commits 50666b4b fd6f815a. Code `process_replay.py:radarStatePnw`. Tags radarvision2pnw scarab2pnw madsop2pnw.

- <a id="f488"></a>**F488 Safety tests: every line and every changed line checked** (changed, device)  
  The safety code of the port has 100 % line coverage. A tool changed the code in 2142 places, and the tests found each change. *Note:* Reached in the port (opendbc commit 5740cb3a).  
  2026-12-27. No own commit in 3devpnw. Code `mutation.py:`.

- <a id="f489"></a>**F489 Safety tests: steering-only mode on each supported car** (changed, device)  
  A shared set of tests checks the steering-only mode of the Ford and the Raven, and that every other car refuses it. *Note:* The tests grew with the steering-only commits; the refuse tests and this shared file belong to the port.  
  2026-12-27. No own commit in 3devpnw. Code `mads_common.py:MadsLateralOnBrakeTestBase`.

- <a id="f490"></a>**F490 Skills for the AI assistant are part of the code** (ported, both cars)  
  The working rules for the AI coding assistant (how to build, deploy, test and review) are saved with the source code.  
  2026-07-10 to 2026-12-17. Commits afcfd41b 623c4c0f 371e56dd 0a795f46 fafd6f41 b13a0f16 ec8cfad2 e79c5d20 4a576a0f 63e46c14 e694ca58 a9bb7cf0 a096f2fa 4d68beaa 96b0f058 d2ce0ed6 4853fded b067b22d 2c614186. Code `pnw-pilot-deploy/SKILL.md`. Tags skills.

- <a id="f491"></a>**F491 Speed control test bench with a lead car seen by the model** (ported, both cars)  
  The simulated drives for the speed control can now have a lead car that the model sees right or wrong, and a radar track.  
  2026-07-08 to 2026-12-27. Commits 6bf530ea 586446b6 51f51673 e308c082 1be09c98 547dd24d b60c3364 5acc5902 c5322ddc f9568c81. Code `plant.py`. Tags lead2pnw stophold2pnw autostartcam2pnw ssaactive2pnw.

- <a id="f492"></a>**F492 Test for the speed control reset at a car change** (ported, device)  
  A test breaks the reset on purpose and checks that openpilot tries again.  
  2026-09-21. Commits 27ce8b58. Code `test_oplong_carswap.py:TestOpLongResetFailureRetry`. Tags oplongtest2pnw.

- <a id="f493"></a>**F493 Test: panda sign of life for steering** (changed, device)  
  A test in the panda code checks the second watchdog and the siren rules. *Note:* New in the port.  
  2026-12-27. No own commit in 3devpnw. Code `test_heartbeat_pnw.py:`.

- <a id="f494"></a>**F494 Tests added by the port** (ported, both cars)  
  New tests for the change to 0.11.3: all message and setting names exist, old settings stay, driver monitoring alerts, restart locks, the lane change pause and the forced slowdown.  
  2026-12-27 (Made in the port itself; there is no commit in the list). No own commit in 3devpnw. Code `test_schema_names_control_pnw.py`. Tags port0113.

- <a id="f495"></a>**F495 Tests for speed and curves run in the channel check** (ported, both cars)  
  Tests that were left out or had fixed dates now run again, for example the test of the following distance.  
  2026-08-27 to 2026-09-19. Commits 572e3424 586446b6. Code `test_following_distance.py:TestFollowingDistance`. Tags testbaseline2pnw.

- <a id="f496"></a>**F496 Tests that failed at random are repaired** (ported, device)  
  Tests that depended on a free port, a fast computer or a leftover thread are repaired. The test server now takes any free port.  
  2026-09-20 to 2026-12-25. Commits f3f19d2c e7ae9229. Code `tests/helpers.py:EchoSocket`. Tags flakefix2pnw tests.

- <a id="f497"></a>**F497 Tests: a bad model frame raises the alert** (ported, both cars)  
  A test proves that an invalid model output stops engaging and is not used.  
  2026-12-20. Commits a5000603 b46b2819. Code `test_model_invalid_pnw.py`. Tags scarab2pnw.

- <a id="f498"></a>**F498 Tests: a test cannot disturb the next test** (ported, both cars)  
  One test replaced a module for all other tests, and some changed the shared alert list. 319 tests failed because of it. They now work on a copy. Two test folders that were left out by mistake run again.  
  2026-09-19. Commits baa24829 586446b6 550f8ede. Code `test_state_machine.py`. Tags channeltest2pnw.

- <a id="f499"></a>**F499 Tests: log fields that must reach the event log** (ported, both cars)  
  Some values were calculated but never arrived in the event log. Tests now check the fields of each record.  
  2026-09-05. Commits 86b868a5. Code `test_ces_record_fields.py`. Tags pnw.

- <a id="f500"></a>**F500 Tests: own tests run with pytest beside the tests of openpilot** (ported, both cars)  
  openpilot 0.11.3 uses a new test runner. We keep pytest for our own tests, and each test gets its own clean settings.  
  2026-09-07 to 2026-12-25. Commits aad54601 1f9a3525 baa24829 586446b6 550f8ede f3f19d2c 77a022cc e7ae9229. Code `conftest.py:openpilot_function_fixture`. Tags channeltest2pnw flakefix2pnw uploadtest2pnw port0113.

- <a id="f501"></a>**F501 Uploader tests work again** (ported, device)  
  The tests of the uploader were red for two weeks. They work again and were shown to find real faults.  
  2026-08-27 to 2026-09-30. Commits 572e3424 1f9a3525 c6348ad7 4a70c83d. Code `test_uploader.py`. Tags uploadtest2pnw testbaseline2pnw.

- <a id="f502"></a>**F502 Washout list: curves where the truck ran wide or the driver had to help** (ported, Lightning)  
  A tool searches the drive logs for places where the driver took the wheel at speed in a curve or the truck ran wide. The tests check that the curve code is slower at each of them.  
  2026-07-11 to 2026-09-26. Commits 14da3d28 702487b1 ef558400 1c373748 6d309cad b72bed40 15ec45a7 6922e507 71ad3545 b73c510d. Code `washouts.py`, `washouts.py:_clusters(`, `washouts.py`. Tags descentcurve2pnw rule2fixes2pnw washouts.

### Documentation

- <a id="f503"></a>**F503 AGNOS flash only with a safe way back** (ported, device)  
  A document has the tested steps for the change to AGNOS 20 and back to 19.7.  
  2026-12-17 to 2026-12-20. Commits 0330231e ad8da9b3 df76e599 62861e1b 97cb5087 5ae43293 87f9f3ca 5ad82010 19f8e9a1 cd0b1a05 261f7102. Code `AGNOS20-PORT.md`. Tags agnos20pnw.

- <a id="f504"></a>**F504 Angle steering papers** (ported, Lightning)  
  A folder with the design of the Ford angle steering, the tuning rules, three drive reports, two reviews and saved articles of its inventor.  
  2026-07-19 to 2026-09-23. Commits 6922e507 975cf193 9aefef90 d29df4cd 71f0cfca. Code `angle-steering/README.md`. Tags angle2pnw.

- <a id="f505"></a>**F505 Car list CARS.md with our two cars** (ported, both cars)  
  CARS.md is made from our car list and shows the F-150 Lightning and the Tesla Model S. The car definition says that the truck needs the BluePilot Lightning Coupler in addition to the Ford Q4 harness.  
  2026-07-20. Commits 27ca72d8 5b7bb7d6 17fe96b2 d6f8024c. Code `docs/CARS.md:Lightning`, `ford/values.py:REQUIRES the BluePilot Lightning Coupler`. Tags docs.

- <a id="f506"></a>**F506 Change logs for each day** (ported, both cars)  
  28 pages tell what was changed, why, how it was reviewed and when it was installed, from July to October 2026.  
  2026-07-12 to 2026-10-15. Commits b62b87aa 5fdbf832 a9ae01f7 f3ade079 3f1d4e23 8aaf1abd 7b3d92cf 21581b9c 6835ab11 8b75cd1b 3a361964 041a4213 a8a923d8 275b0aa5 ed02e0a2 71b0e916 8b08366e 1ba30254 d379b4a0 f1d2ca0d 26b89643 be4f1d87 b011fdb7 9516df57 cbb95a21 705c74b9 b04baa53 1538f95d a97bbbe5 ed66cc6e ec0dd378 85235a3e 6896f85b a733c374 1a42159c f4592c93 5fa1fd44 810f9fdb dff1e461 4fa6f7f7 18a023cf d46de581 a00d1777 903eb775 49b67973 6caf4f22 7c40d800 cfcbf1cf 3a6538e8 827ab691 c6348ad7 4658cb06 a1f22cb6 5075a280 6681b1e1 cad7d45b 7f4aa36a f4e4be91 69f0c526 614dfd50 bc5c2ba8 71f0cfca 3a96f0bf b79e928c c6bb0b2a 4594a94f 0ae2b37e de7345c3 4712c913 78f4482d 22d2a544 f0fcd785 3fa76e11 ea86c99f 0bda2336 788010a4 d4510acd 00b58cd8 4607e7af 66bb15bb 5b112af2 d979c621. Code `CHANGELOG-2026-09-13.md`. Tags docs.

- <a id="f507"></a>**F507 Documentation: feature pages** (ported, both cars)  
  44 pages, one for each larger feature, with the design, the measurements and how to go back, for example the police source, the Wi-Fi and LTE rules, uploads and the driving models. All were moved into the source on 2026-07-18, and each page shows its last update.  
  2026-07-08 to 2026-12-26. Commits b62b87aa 5fdbf832 488a6066 ed9c8813 2b0d7370 3b19b0ab d10e5a1a 80d80c33 a1c66de9 dd3d1f7f fb3869bc c519b70b 01eb35b5 d0a6b08a a538e0ed 4594a94f 3fa76e11 00b58cd8 4607e7af 0c91c4dd 256116ab 51342f55 b3e853b2 e805829f 06139b23 772c02cc f3889803 b1c31dd0 a87d665c. Code `pnw/README.md`, `WIFI-NETWORK-POLICY.md`. Tags docs.

- <a id="f508"></a>**F508 Documents: small corrections** (ported, both cars)  
  Corrected version numbers and explanations in pages about the map program, the large model file and the base software.  
  2026-07-08 to 2026-09-13. Commits 7da896db 7e49a4f5 35282a24. Code `MAPD-SYSTEM.md`. Tags docs.

- <a id="f509"></a>**F509 Evidence data for the truck's curve slowdown** (ported, Lightning)  
  The numbers behind the choice when the truck slows down too much or too little in a curve, with an example settings file.  
  2026-09-18. Commits 1c373748. Code `icbmslow-evidence/README.md`. Tags icbmslow2pnw.

- <a id="f510"></a>**F510 Evidence data for the upload tests** (ported, both cars)  
  A small tool changed the upload code on purpose, and the page shows that the tests notice each change.  
  2026-09-19 to 2026-09-30. Commits 1f9a3525 4a70c83d. Code `uploadtest-evidence/README.md`. Tags uploadtest2pnw.

- <a id="f511"></a>**F511 Feature list, front page and credits** (ported, both cars)  
  PNW-PILOT-FEATURES.md lists the features with dates, README.md is the front page with the install addresses, and CREDITS.md names the inventors of each idea.  
  2026-06-25 to 2026-09-23. Commits 34fb2046 38f94584 6d052822 d7160be8 49e5a2c2 e3c3f102 022e222d 6ac17225 8d7984f7 a9ae01f7 71f0cfca. Code `PNW-PILOT-FEATURES.md`. Tags docs.

- <a id="f512"></a>**F512 Pages for the base software and AGNOS** (ported, both cars)  
  Pages about the AGNOS 20 change, the driving models Lebowski and Scarab, the taken openpilot changes and the message numbers, each with a way back.  
  2026-07-08 to 2026-12-20. Commits b45c967b 7da896db 772c02cc f3889803 6e0f49c4 0330231e 62861e1b 97cb5087 5ae43293 87f9f3ca 5ad82010 19f8e9a1 cd0b1a05 261f7102 a87d665c 012d4bd6 f985fe39 283384b8 99925eef a8052c09 45ffd7a0 b7723ee6. Code `AGNOS20-PORT.md`. Tags agnos20pnw scarab2pnw lebowski2pnw upstream2pnw.

- <a id="f513"></a>**F513 Rules for toggles** (ported, both cars)  
  One page says how settings rows must work: the normal state is OFF, rows for one car are grey on the other car and never hidden.  
  2026-10-01. Commits 61418263. Code `TOGGLE-CONVENTIONS.md`. Tags toggles2pnw.

- <a id="f514"></a>**F514 Supported cars list: automatic update** (upstream, device)  
  A scheduled job keeps docs/CARS.md up to date.  
  2026-06-28 to 2026-08-11. Commits 4d1d6a57 1f82c983. Code `opendbc_repo/docs/CARS.md:F-150 Lightning`.

- <a id="f515"></a>**F515 Vehicle numbers removed from pages, tests and comments** (ported, both cars)  
  The vehicle number of the truck was removed from the public pages. In tests and comments its last digits are XXXX.  
  2026-09-30. Commits 53e72e5b c602973c 1afb551f. Code `openpilot/SKILL.md`, `test_vin_fallbacks.py:XXXX`. Tags docs.

- <a id="f516"></a>**F516 Vision give-back study** (ported, Lightning)  
  A measurement with 11 scripts: may the camera make a curve slowdown weaker? The answer was no for the simple version. No car code came from it.  
  2026-09-19. Commits f9accf96 fe038e7c 559d8863 3378def3 3890ff40 7800ae59 8f7ae19c f9dbf1f2 915a0302. Code `VISIONBACK2PNW.md`. Tags visionback2pnw.

## All settings rows

Rows without a setting are buttons or text. The small screen is the one of the comma 4; our device is a comma 3X.

| Row | Page | Setting | Default | Cars | Entries |
|---|---|---|---|---|---|
| Allow Ford lane keeping as fallback | Toggles | `AllowFordLkaFallback` | off | Lightning | [F253](#f253) |
| Always-On Driver Monitoring | Toggles | `AlwaysOnDM` | off | both cars | [F333](#f333) |
| Auto speed reduce | Toggles | `AutoSpeedReduce` | Off | both cars | [F122](#f122), [F124](#f124), [F126](#f126), [F128](#f128), [F129](#f129), [F180](#f180) |
| CES Mode | Toggles | `CESMode` | Off | both cars | [F50](#f50), [F102](#f102), [F113](#f113) |
| CES2 Decision Core (Shadow A/B) | Toggles | `Ces2Core` | off | both cars | [F43](#f43) |
| CES2 Turn Signal Condition | Toggles | `CESTurns` | off | both cars | [F43](#f43) |
| Defer HD Video Upload | Toggles | `DeferHDVideoUpload` | off | both cars | [F386](#f386) |
| Disable Auto Start | Toggles | `DisableAutoStart` | off | Lightning | [F40](#f40) |
| Disable Charger Prices | Toggles | `DisableChargerPrices` | off | both cars | [F198](#f198), [F199](#f199) |
| Disable Cooperative Steering (Tesla) | Toggles | `DisableCoopSteer` | off | Raven | [F140](#f140) |
| Disable Curve DB Auto-Install | Toggles | `DisableCurveDbAutoInstall` | off | both cars | [F212](#f212) |
| Disable EverDrive Display | Toggles | `DisableEverDrive` | off | Lightning | [F245](#f245) |
| Disable Ford Camera Speed Limit | Toggles | `DisableFordSignSpeedLimit` | off | Lightning | [F130](#f130) |
| Disable Ford Convenience Features | Toggles | `DisableFordConvenience` | off | Lightning | [F252](#f252), [F256](#f256) |
| Disable Ford GPS for Maps | Toggles | `DisableMapdCarGps` | off | Lightning | [F236](#f236) |
| Disable Gas Speed Hold | Toggles | `DisableGasSpeedHold` | off | Raven | [F123](#f123) |
| Disable Lane Centering | Toggles | `DisableLaneCentering` | off | both cars | [F147](#f147) |
| Disable Location Services | Toggles | `DisableLocationServices` | off | both cars | [F189](#f189), [F205](#f205), [F321](#f321) |
| Disable Model Lead Prediction | Toggles | `DisableModelLeadPrediction` | off | both cars | [F53](#f53) |
| Disable Remote SSH (Tailscale) | Toggles | `DisableTailscale` | off | both cars | [F359](#f359) |
| Disable Sharp-Turn Hands Alert | Toggles | `DisableSharpTurnHandsAlert` | off | Lightning | [F144](#f144) |
| Disable Sleep Detection | Toggles | `DisableSleepDetection` | off | both cars | [F178](#f178) |
| Disable Smoother Brake Lights | Toggles | `DisableFordSmootherBrakeLights` | off | Lightning | [F237](#f237) |
| Disable Smoother Speed Control | Toggles | `DisableSmoothSpeedControl` | off | Lightning | [F67](#f67) |
| Disable Speed Assist | Toggles | `DisableSetSpeedAssist` | off | both cars | [F66](#f66) |
| Disengage on Accelerator Pedal | Toggles | `DisengageOnAccelerator` | off | both cars | [F333](#f333) |
| Disengage on brake | Toggles | `DisengageOnBrake` | off | both cars | [F164](#f164), [F167](#f167), [F170](#f170) |
| Display slow Level 2 chargers | Toggles | `EvIncludeLevel2` | off | both cars | [F204](#f204) |
| Driver Monitoring | Toggles | `DmMode` | Default (0) | both cars | [F172](#f172) |
| Driving Personality | Toggles | `LongitudinalPersonality` | Standard | both cars | [F49](#f49) |
| Enable Lane Departure Warnings | Toggles | `IsLdwEnabled` | off | both cars | [F333](#f333) |
| Enable openpilot | Toggles | `OpenpilotEnabledToggle` | on | both cars | [F333](#f333) |
| Hide CES Debug Information | Toggles | `HideCESDebug` | off | both cars | [F311](#f311), [F325](#f325) |
| Jetlink: Big Model Drives (Test) | Toggles | `JetlinkDrive` | off | Lightning | [F25](#f25) |
| Jetlink: Log a Big Model (Test) | Toggles | `Jetlink` | off | Lightning | [F21](#f21) |
| Jetlink: Practice the Switch (Test) | Toggles | `JetlinkSwitchTest` | off | Lightning | [F14](#f14) |
| No Ford Angle Steering | Toggles | `NoFordAngleSteering` | off | Lightning | [F142](#f142), [F143](#f143) |
| No Lane Change Display | Toggles | `DisableFordLaneChangeDisplay` | off | Lightning | [F261](#f261) |
| No Speed Limit Display/Warning | Toggles | `NoSpeedLimitDisplay` | off | both cars | [F131](#f131) |
| Nudge for Lane Change | Toggles | `NudgeForLaneChange` | off | both cars | [F148](#f148) |
| Rain slowdown | Toggles | `RainMode` | None | both cars | [F119](#f119) |
| Record and Upload Cabin Camera | Toggles | `RecordFront` | off | both cars | [F369](#f369) |
| Record and Upload Microphone Audio | Toggles | `RecordAudio` | off | both cars | [F369](#f369) |
| Refresh this location map | Toggles | `RefreshLocationMap` | off | both cars | [F234](#f234) |
| Tesla: Comma overrides FSD | Toggles | `TeslaCommaOverridesFsd` | off | Raven | [F266](#f266) |
| Use Metric System | Toggles | `IsMetric` | off | both cars | [F333](#f333) |
| Disable Jetlink | Toggles (pending) | `DisableJetlink` | off | Lightning | [F19](#f19) |
| Keep Very Safe Distance Behind Cars | Toggles (pending) | `KeepSafeStopDistance` | off | Lightning | [F72](#f72) |
| Cabin Camera | Device |  | button | both cars | [F333](#f333) |
| Change Language | Device | `LanguageSetting` | en | both cars | [F333](#f333) |
| Dongle ID | Device |  | text | both cars | [F333](#f333) |
| Pair Device | Device |  | button | both cars | [F333](#f333) |
| Power Off | Device |  | button | both cars | [F333](#f333) |
| Reboot | Device |  | button | both cars | [F333](#f333) |
| Regulatory | Device |  | button | both cars | [F333](#f333) |
| Reset Calibration | Device |  | button | both cars | [F333](#f333) |
| Review Training Guide | Device |  | button | both cars | [F333](#f333) |
| Serial | Device |  | text | both cars | [F333](#f333) |
| Add Network Here | Network | `TetheringPriorityNetworks` | empty list | both cars | [F363](#f363) |
| APN Setting | Network | `GsmApn` | empty | both cars | [F354](#f354) |
| Cellular Metered | Network | `GsmMetered` | on | both cars | [F353](#f353) |
| Connect Backend | Network | `ConnectBackend` | PNW | both cars | [F339](#f339) |
| Custom URL | Network | `ConnectCustomUrl` | empty | both cars | [F339](#f339) |
| Enable Roaming | Network | `GsmRoaming` | off (no default set in the code, not set = off) | both cars | [F354](#f354) |
| Enable Tethering | Network | `TetheringEnabled` | off | both cars | [F346](#f346) |
| Hidden Network | Network |  | button | both cars | [F345](#f345) |
| IP Address | Network |  | display only | both cars | [F345](#f345) |
| Priority Networks | Network | `TetheringPriorityNetworks` | empty list | both cars | [F363](#f363) |
| Tethering Password | Network |  | set by the device | both cars | [F345](#f345) |
| Wi-Fi Network Metered | Network |  | default | both cars | [F353](#f353) |
| Current Version | Software |  | display only | both cars | [F427](#f427) |
| Download | Software |  | button | both cars | [F427](#f427) |
| Install Update | Software |  | button | both cars | [F427](#f427) |
| Pause Updates | Software | `DisableUpdates` | off | both cars | [F410](#f410) |
| Target Branch | Software | `UpdaterTargetBranch` | present branch | both cars | [F427](#f427) |
| Uninstall | Software |  | button | both cars | [F427](#f427) |
| Enable ADB | Developer | `AdbEnabled` | off | both cars | [F333](#f333) |
| Enable SSH | Developer | `SshEnabled` | off | both cars | [F333](#f333) |
| Joystick Debug Mode | Developer | `JoystickDebugMode` | off | both cars | [F333](#f333) |
| Lateral Maneuver Mode | Developer | `LateralManeuverMode` | off | both cars | [F333](#f333) |
| Longitudinal Maneuver Mode | Developer | `LongitudinalManeuverMode` | off | both cars | [F333](#f333) |
| openpilot Longitudinal Control (Alpha) | Developer | `AlphaLongitudinalEnabled` | off | both cars | [F289](#f289), [F314](#f314) |
| SSH Keys | Developer | `GithubUsername` | empty | both cars | [F333](#f333) |
| UI Debug Mode | Developer | `ShowDebugInfo` | off | both cars | [F333](#f333) |
| adb | small screen | `AdbEnabled` | off | device | [F334](#f334) |
| alpha longitudinal | small screen | `AlphaLongitudinalEnabled` | off | device | [F334](#f334) |
| always-on driver monitor | small screen | `AlwaysOnDM` | off | device | [F334](#f334) |
| apn settings | small screen | `GsmApn` | empty | device | [F334](#f334) |
| cellular metered | small screen | `GsmMetered` | on | device | [F334](#f334) |
| check for update | small screen |  | button | device | [F334](#f334) |
| device ID | small screen |  | text | device | [F334](#f334) |
| driver camera preview | small screen |  | button | device | [F334](#f334) |
| driving personality | small screen | `LongitudinalPersonality` | standard | device | [F334](#f334) |
| enable openpilot | small screen | `OpenpilotEnabledToggle` | on | device | [F334](#f334) |
| enable roaming | small screen | `GsmRoaming` | off | device | [F334](#f334) |
| enable tethering | small screen | `TetheringEnabled` | off | device | [F334](#f334) |
| esim | small screen |  | button | device | [F334](#f334) |
| experimental mode | small screen | `ExperimentalMode` | off | device | [F334](#f334) |
| firehose mode | small screen |  | button | device | [F334](#f334) |
| initial max speed | small screen | `InitialCruiseSpeedKph` | 40 km/h | device | [F334](#f334) |
| install now | small screen |  | button | device | [F334](#f334) |
| joystick debug mode | small screen | `JoystickDebugMode` | off | device | [F334](#f334) |
| lane departure warnings | small screen | `IsLdwEnabled` | off | device | [F334](#f334) |
| lateral maneuver mode | small screen | `LateralManeuverMode` | off | device | [F334](#f334) |
| longitudinal maneuver mode | small screen | `LongitudinalManeuverMode` | off | device | [F334](#f334) |
| navigation (alpha) | small screen | `NavigationEnabled` | off | device | [F334](#f334) |
| network usage | small screen |  | default | device | [F334](#f334) |
| pair to connect | small screen |  | button | device | [F334](#f334) |
| power off | small screen |  | button | device | [F334](#f334) |
| reboot | small screen |  | button | device | [F334](#f334) |
| record & upload cabin camera | small screen | `RecordFront` | off | device | [F334](#f334) |
| record & upload mic audio | small screen | `RecordAudio` | off | device | [F334](#f334) |
| regulatory info | small screen |  | button | device | [F334](#f334) |
| reset calibration | small screen |  | button | device | [F334](#f334) |
| review training guide | small screen |  | button | device | [F334](#f334) |
| ssh | small screen | `SshEnabled` | off | device | [F334](#f334) |
| ssh keys | small screen | `GithubUsername` | empty | device | [F334](#f334) |
| target branch | small screen | `UpdaterTargetBranch` | present branch | device | [F334](#f334) |
| terms & conditions | small screen |  | button | device | [F334](#f334) |
| tethering password | small screen |  | button | device | [F334](#f334) |
| ui debug mode | small screen | `ShowDebugInfo` | off | device | [F334](#f334) |
| uninstall openpilot | small screen |  | button | device | [F334](#f334) |
| use metric units | small screen | `IsMetric` | off | device | [F334](#f334) |
| version | small screen |  | text | device | [F334](#f334) |
| wi-fi | small screen |  | button | device | [F334](#f334) |

## Retired and dropped features

| Feature | State | First, last | Reason |
|---|---|---|---|
| [Big model of comma for an external graphics card, not used](#f1) | dropped | 2026-07-09, 2026-07-20 | Not needed any more: the file is not in this version at all, and the code for that card stays off (chestnut_compiled is False). |
| [Driving model lebowski (older model)](#f5) | retired | 2026-07-08, 2026-07-08 | Replaced by Scarab on 2026-12-20, before the port. |
| [Closer following, first version with a flat 1.0 s](#f46) | retired | 2026-07-16, 2026-07-16 | Replaced by the version of 2026-08-31 with 1.15 s behind a calm lead. |
| [Follow path of BluePilot above 50 mph (removed)](#f51) | retired | 2026-07-11, 2026-12-25 | Not in the new tree, on purpose. |
| [Curve slowdown vetoed by the map line](#f80) | retired | 2026-08-21, 2026-08-21 | Replaced later by the check against the measured curve (icbmfalsify2pnw). |
| [Curve speed: lower floor when map and camera agree](#f104) | retired | 2026-09-29, 2026-09-30 | The release rule of the same work stayed (own entry). |
| [Steering only: cancel after a too high set speed](#f158) | retired | 2026-09-14, 2026-09-14 | Removed on the owner's wish. The message number of the old alert stays reserved. |
| [Steering only: old switch "No disengage on brake"](#f161) | retired | 2026-09-06, 2026-09-06 | Removed because it was a real hazard. "Disengage on brake" and the check in the panda replace it. |
| [Police questions from 20 mph (test)](#f185) | retired | 2026-08-13, 2026-08-13 | Set back to 45 mph on 2026-08-16. |
| [Police reports older than 20 minutes hidden (old rule)](#f188) | retired | 2026-07-01, 2026-07-08 | Removed after a week: the Waze app shows older reports too. Now the age is shown. |
| [Police source: first test version](#f191) | retired | 2026-06-27, 2026-06-27 | Replaced by the shared server in the same summer. |
| [Audio feedback with a button](#f337) | dropped | 2026-12-27, 2026-12-27 | openpilot 0.11.3 removed it. |
| [Old cellular helper script cell.sh](#f355) | retired | 2026-12-19, 2026-12-19 | Removed before the port: it could not work on AGNOS 20, which controls the modem in another way. |
| [Remote commands "list networks" and "take a photo"](#f357) | dropped | 2026-03-19, 2026-03-19 | Removed by comma in 0.11.3 (getNetworks and takeSnapshot). We did not bring them back. |
| [Uploads: older rules for the network](#f388) | retired | 2026-06-25, 2026-09-10 | Replaced by "Uploads only over a preferred Wi-Fi" on 2026-12-26. |
| [Uploads: one HD video between small files](#f389) | retired | 2026-06-23, 2026-09-23 | Removed on 2026-09-23: now each log goes before any video. |
| [AGNOS 19.6 and 19.7 (older system versions)](#f394) | retired | 2026-08-15, 2026-09-05 | Replaced by AGNOS 20.8. |
| [AGNOS package overlay for openpilot 0.11.1](#f396) | dropped | 2026-08-15, 2026-12-19 | Not needed: 0.11.3 is made for the packages of its own AGNOS version. The page AGNOS19-COMPAT.md stays for the old version, the script is gone. The folder stays on the device for the way back. |
| [Settings calls fit the base version](#f421) | retired | 2026-06-23, 2026-06-23 | Only for the old base. 0.11.3 knows the form with block=True, and all our calls use it now. |
| [Badges and prebuilt jobs once a day](#f469) | dropped | 2026-11-26, 2026-11-26 | comma removed both jobs in 0.11.3. |
| [Large model files in parts](#f481) | dropped | 2026-07-08, 2026-07-08 | The base removed it and nothing uses it. |
