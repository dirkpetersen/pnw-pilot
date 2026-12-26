---
updated: 2026-12-25
status: branch uiphase2pnw, not pushed, never run on a comma
---

# uiphase2pnw: the onroad drawing follows the camera

**Problem.** `ui`, the driving model and driver monitoring use the same graphics chip. `ui` drew at 20 Hz on its own clock and drifted against
the camera. When a drawing ended between -8 and +4 ms around the next camera frame ("the bad place"), the driving model and driver monitoring
took about 2 ms longer. On 2026-12-25 this was 20 % of the drawings in the full logs, and up to 60 % in one segment.

**Change.** At the end of each onroad drawing, `ui` compares the time with `timestampEof` of the newest `roadCameraState` (it had this
subscription already). The goal is an end 32 ms after the camera frame.

- More than 2 ms too late: raylib waits as for 21 fps this one time (47.6 ms from start to start).
- More than 2 ms too early: as for 19 fps (52.6 ms).
- In between: 20 fps, as before.

There is no second wait. The longest wait is raylib's own 52.6 ms. From any start place it locks in less than one second.
Why 32 and not 34 (the middle of the best 30 to 38): long drawings end up to 10 ms later, and the bad place starts at 42.

**How others do it** (code read on 2026-12-25). Nobody ties the drawing to the camera or the models, so there was nothing to port.

- comma `master` `8acf04083f`: the comma 3X has the same fixed 20 fps as we have (`openpilot/system/ui/lib/application.py:27` and `:321`).
  Only the comma four follows its screen's own clock (`fd37cd1d03`, #37970); at 20 fps on a 60 Hz screen this does not help against the camera.
- xnor `xnor-dev` `63f31ee315`, BluePilot `bp-dev` `973f603648`, sunnypilot `master` `2cad5d01de`: the same lines, no change of the pacing.
- In 2022 comma chose the camera picture that belongs to the newest `modelV2` (`8d83408ace`) and turned it off a month later "until more stable"
  (`403266fdb1`). That was about which picture is shown, not when it is drawn.

**When it does nothing** (fixed 20 fps, as before): offroad, no camera frame for 300 ms, a time stamp from the future, and after an error
(logged once, until `ui` restarts; the error handling itself cannot stop `ui`). It runs only where raylib itself waits for 20 fps (`gui_app.paced_fps`): the comma 3X, not the
comma four and not with `OFFSCREEN`. A settings screen opened while onroad also follows the camera.

**Clock.** camerad's time stamp is `CLOCK_BOOTTIME` (`nanos_since_boot()`; `spectra.cc` compares the two directly). Python's
`time.monotonic()` is another clock, equal only if the device never slept. The code reads `CLOCK_BOOTTIME`.

**Alerts and touch.** `ui` reads the messages at the end of one drawing and shows them in the next one, as before. While it corrects, a drawing can
come up to 2.6 ms later. When it is locked there is no added time. Alerts come at 100 Hz, so the place does not matter for them.
The lines of the driving model are different: `modelV2` comes at about 38 ms, after `ui` has read its messages. So the lines are always from the
frame before. This was already so in the normal place (20 to 30 ms). Compared with a drifting `ui` they are up to one frame older, on average about half a frame.

## Result (calculated, not measured on a comma)

| Case | Bad place before | after |
|---|---|---|
| 9 segments of 2026-12-25 (8,942 drawings): real camera times and real drawing times, new pacing | 19.8 % | 0.2 % |
| simulation, drawings 15 to 30 ms, most about 19 ms; clocks 0 to 2000 ppm apart, camera 19.9 or 20.1 Hz | 23 to 95 % | 0.2 to 1.2 % |
| the same, all lengths from 15 to 30 ms equally often (worse than any drive) | 23 to 81 % | 0.8 to 4.4 % |

The first commit had lower numbers in the two simulation rows (15 to 71 %, 0.2 to 0.9 %; 15 to 54 %, 1.1 to 3.8 %): its test did not count
0 to +4 ms. The first row always counted the full -8 to +4 ms and was calculated again with the same result (19.82 % to 0.21 %).
The worst "after" value of the two simulation rows is a camera at 20.1 Hz.

The first row assumes that a drawing takes the same time at the new place. Tests: `selfdrive/ui/tests/test_camera_phase_pnw.py`.

## Check on the comma, in Park

1. Ignition on, shifter in Park, driving screen visible for 3 minutes.
2. `grep -h "drawing ends after the camera frame" /data/log/swaglog.*` gives one line for each minute onroad, for example
   `ui: drawing ends after the camera frame: mean 32.3 ms, in the bad place 4 of 1200, no new camera frame 0, wrong age 0, last rejected age 0 ms, boot clock ahead by 0.0 ms`.
   Good: mean 30 to 36, bad place under 1 %, the two rejected counts near 0. No line at all is a failure, not a good result.
3. `grep -hE "no longer follows the camera|does not follow the camera" /data/log/swaglog.*` must give nothing. The second text is a warning for each
   minute without a usable camera time. "No new camera frame" means that the camera stands still; "wrong age" means that frames come with a time
   of another clock.

For a drive, from the full log: place = `uiDebug.logMonoTime` + offset - the last `roadCameraState.timestampEof` before it. `uiDebug` is stamped with
`CLOCK_MONOTONIC` and the camera with `CLOCK_BOOTTIME`, so the offset is needed: it is "boot clock ahead by" in the minute line of the same drive
(0 if the device did not sleep since it started; the `clocks` message has no boot time). Then compare
`modelV2.modelExecutionTime` and the time of `driverStateV2` with the drive of 2026-12-25. This also shows if the place is really the cause.
