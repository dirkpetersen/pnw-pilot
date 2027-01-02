---
updated: 2026-12-27
status: current. On the road since 2026-12-26; the default on a Lightning since 2026-12-27 (jltoggle2pnw)
---

# jlswitch2pnw: the change between the big and the small model

No toggle of its own: with `DisableJetlink` OFF (the default; Lightning, and since `teslanet3pnw` a Tesla with a network adapter, see [JETLINK2PNW.md](JETLINK2PNW.md)) the big model drives when it is ready:
see [The big model drives](#the-big-model-drives).

The dry run with practice faults (`JetlinkSwitchTest`) and the toggle `JetlinkDrive` were removed on 2026-12-27 (`jltoggle2pnw`). The measurements below that say
"dry run" or "practice fault" were made with them; the choice and its numbers are the same.

## How it works

1. The small model runs on every frame, first, and its history stays warm.
2. When everything for `modelV2` is ready, modeld waits for the big model's answer (`customReserved7`) to **this** frame, at most until 46 ms after the camera's end of
   frame. It sleeps in steps of 0.5 ms, because driver monitoring uses the same core. It waits when the big model drives, and on the way back from its first good answer on, and not when the wait is known to be
   useless: frame not handed over early, `carState` not valid, a pause, link lost, or right after a wait in vain. When it waited, the messages get a new stamp right before they go out.
3. An answer that is late: the last one is used again, when its frame number is at most 4 before the present one. An older one is a loss (so with no answer at all the 5th frame), and so are more than 80 held ones in 10 s (one that is 2, 3 or 4 frames old counts as 2, 3 or 4), or one that is 3 frames old in the
   first 20 frames after a change to the big model. How many answers in a row are late does not matter while it drives (`jlkeep2pnw`, [below](#late-in-a-row-is-no-loss-jlkeep2pnw)). Jetlink's own numbers are 20, and one in the first 20 frames (see [Where the rules come from](#where-the-rules-come-from)):
   in the drive of 2026-12-26 with an Impala up to 18 % of the answers in a minute came after 46 ms, and nearly every change was lost again within 0.7 s. Ours on top: a held answer is
   compared with the small model of the **current** frame like any other, so an old answer cannot steer away or let go of the brake.
4. The big model starts to drive with a good answer to the current frame, after a count of 40 good ones (2 s; 20 after "too far" or a turn signal with a good link, [see](#back-after-too-far-jlhandover2pnw)): finite, inside plain limits, with a history of 100 frames.
   An answer that came within the 46 ms counts also when nobody waited for it and it was after `modelV2`. Else the small model drives, at this same frame.
   modeld reads **every** answer, in order, not only the newest. While the big model does not drive, each one is compared with the small model of its own frame only. "Came in time"
   and "inside the rails" are two answers: one on a rail is never called late, so a healthy link gives no loss and no sign in a lane change. One that is late or missing takes 4 off the count, and the third in a row all:
   with 10 % late it takes about 4 s, with 18 % about 20 s, with much more it never comes. That is only for an answer with nothing wrong but its time: one
   outside the limits, on a rail of its own frame, dropped, too old to be compared, or with a wrong clock starts from zero, also when it is late, and so does a `carState` that is not valid; one outside the plain limits is a loss while the big model drives, also when a good one came right after it.
5. From the big model come only the action and the first 10 points (0.79 s) of `orientationRate.z`, each behind a rail. All the rest of `modelV2` is always the small model's:
   [Which parts](#which-parts-come-from-the-big-model).
6. "This frame" is the frame number. An answer to a later frame, or to one more than 4 frames before, is refused with its own `reason`. The age counts from the camera's end of the
   answer's own frame (`timestampEof`, it goes with the frame to `jetlink_shadowd` and back; camerad's clock also counts the time that
   the comma slept, so `tap.py` changes it to the monotonic clock first): under 100 ms, and 50 more for each frame that it is held. When the frame number goes back,
   camerad has started again and modeld forgets the answers.
7. After 5 changes back to the small model within 5 minutes the small model stays for 10 minutes. A change in Park does not count
   (gear Park and standstill: the cable is put in there and the engine starts), but it is in `changes`. When the car leaves Park the count and the two retries start again, and
   the pause ends, as after 10 minutes: the big model comes back after 2 s of good answers and not in a turn, and until then `reason` says what is missing. `carState` that is not valid, or an unknown gear, changes nothing: the change counts, and Park is not left. With openpilot and
   MADS off each change counts: it is the only warning before the big model steers. The other reasons to give up last for the drive.

| Limit (`switch.py`) | Value | Why |
|---|---|---|
| lateral acceleration, curvature | 6 m/s2, 0.2 1/m | the largest that openpilot's own limits allow |
| acceleration | -10 to +3 m/s2 | only garbage. If a real emergency stop were refused, the change could let go of the brake |
| fade to the side, curvature and path | 0.5 s, always | see [The fade](#the-fade) |
| fade of the acceleration | 0.5 s, longer when it would pass 3 m/s3 | extra braking of the big model fades in and out. **Braking of the small model is never late.** `shouldStop` is always the new source's |

The rails, the lane change rule and "too far" (see [The big model drives](#the-big-model-drives)) work before it drives too, so the log shows them.
Any error, or 20 frames in one minute where the choice takes over 2 ms, ends the switch for the drive with one line in the log. The shadow and modeld go on.

The wait ends later than 47 ms after the camera more than 5 times in a minute, or the early hand-over ends for this drive: then no answer can come in time any more. The switch ends
for the drive too, with the fade and one line in the log. The orange mark and the Status line tell the driver, and the sign and the tone when the big model drove.

### Late in a row is no loss (jlkeep2pnw)

Until 2026-12-27 the 5th frame in a row without an answer in 46 ms was a loss (Jetlink's rule; `bp-jetlink` `7c27266` and zoompilot `f90e949` have it still, comma has no such rule).
That was 37 of 96 losses. One stall of 100 ms in the laptop makes a queue: the next 5 to 17 answers are late, but each is only 1 or 2 frames old. Now only the age counts.

Replay of the recordings with every answer (12-26 and 12-27, 66 min engaged; the old rule gives 68.8 % there, the log says 68.4 %):

| | Old rule | New rule | New rule and `GOOD_FRAMES` 20 |
|---|---|---|---|
| Impala drives | 68.8 % | **75.8 %** | 77.5 % |
| Losses, all | 49 | **40** | 48 |
| late / over 80 held | 25 / 0 | **8 / 2** | 14 / 2 |
| lost again within 5 s | 15 | **7** | 11 |
| Pause of 10 minutes | 3.5 min | **0** | 0 |

`GOOD_FRAMES` stays 40: with 20 there are more changes back and forth. The 80 held ones in 10 s are the next limit in 2 cases, both in bad spells of a slow laptop.
Is an old answer good enough? Compared at the same 55970 moments over 2 m/s, m/s2:

| Age, frames | To its own answer of now, side 95 / 99 % | the same, acceleration 95 / 99 % | Error to the driver who steers | who uses the pedals |
|---|---|---|---|---|
| 0 | 0 | 0 | 0.093 | 0.338 |
| 1 | 0.04 / 0.07 | 0.04 / 0.09 | 0.092 | 0.341 |
| 2 | 0.06 / 0.11 | 0.07 / 0.18 | 0.091 | 0.345 |
| 3 | 0.08 / 0.14 | 0.10 / 0.26 | 0.092 | 0.348 |
| 4 | 0.09 / 0.18 | 0.13 / 0.33 | 0.093 | 0.352 |
| small model of now | | | 0.147 | 0.340 |

So to the side an answer 4 frames old is still better than the small model, and in speed it is about equal. The longest row at 3 or 4 frames was 5 frames. No further limit:
80 in 10 s ends 4 frames old after 20 frames, and the rails are those of the small model of now.

### The fade

At a change the output is `new + w x (old - new)`, and w goes from 1 to 0. So it is always between the two models.

- `old` is what the other model wants **at this frame**, inside its rails. When it has no usable value (lost, late, refused, not finite) it stays at its last one until the end of the fade: a
  value that comes back in would be a step. A change in the middle of a fade, and the first good frame after the small model was out, start from what was sent last.
- The acceleration never goes up faster than 3 m/s3 in a fade, and is never over both models. When both let go of the brake at the same time, this limit wins: the output is
  below both for a moment, and the limit goes on until the driving model's value is reached.
- To the side there are 11 values, the curvature and the 10 near points of the path. They are one set: the same `w`, the same `old`, the same start after an outage of the small model.
- To the side `old` is moved into the rail around the small model of **this frame** before it is mixed, and it stays where the rail put it. So the output is always inside the rail, and the fade
  goes on when the small model turns away. On the way to the small model the two ends are then at most 1 m/s2 apart, so 3 m/s3 never makes this fade longer. (On the way to the big one, under 25 mph, they can be up to 2 m/s2 apart: 0.7 s.) **A loss is over to the side in 0.5 s: from the 10th frame
  with small model values on, the output is the small model's**, whatever that does. A new change in this time starts a new 0.5 s.
- When the speed is not a finite number, the small model's values go out unchanged, without a fade, and no answer to that frame counts for the way back.

## Where the rules come from

Read on 2026-12-25 after a fetch:

| Part | From | What |
|---|---|---|
| wait for the answer, `drivingModelData` made from the message that drives, small model on any error | `commaai/openpilot` master `8acf04083f`, `selfdrive/modeld/modeld.py`, `run()` and the publish part | used, with the differences below |
| wait until 46 ms, hold the last answer, 5 in a row, 20 in 10 s, 20 frames of proof | Jetlink, `jetlink/openpilot/model_state.py` (`HOLD_FRAME` to `PROVING_FRAMES`, `_note_hold()`), our pin `c4261f1`; zoompilot and BluePilot have the same code | used, but 80 in 10 s, and 2 in a row are held in the frames of proof. Since 2026-12-27 not "5 in a row": the age of the answer counts |

Where we differ from comma, and why:

- A frame number for each answer: comma's and Jetlink's model run inside modeld, so an answer cannot belong to another frame. Ours come from another process.
- 46 ms instead of up to 3 s: our small model has its answer already, so a longer wait only makes `modelV2` late.
- No soft disable and no frame without `modelV2` at a change: comma's small model starts cold, ours is warm.
- Only the action and the near path come from the big model, not the whole message: see [Which parts](#which-parts-come-from-the-big-model).
- The desire and the lane change come from the small model: modeld's `DesireHelper` must not get another model in the middle of one.
- Limits around the small model and a fade: the two models run side by side here, so a wrong answer can be seen. comma has nothing to compare with.

With the late copy (the frame goes out after the small model) no answer is ever there for its own frame, so the big model never drives. **The early hand-over is needed.**

## The early hand-over

`early.py`. modeld starts the warp and the small model on the graphics chip and then waits about 20 ms. In that wait, the frame is
copied and sent to `jetlink_shadowd`:

- it waits for the warp's own number on tinygrad's timeline, not for the small model (`as_memoryview()` and `synchronize()` wait for both);
- the warp must be ready 22 ms after the frame's arrival. The copy takes 5 ms at most. With the longest message (3.1 ms) it ends at 30.1 ms, and the small
  model is ready at 33.3 ms at the earliest;
- a frame that misses the limit takes the late copy, as today. Five copies that were given up or ended after 30.5 ms, a warp that was 100 times more often late
  than ready, or one error end the early way for the drive (`earlyStopped`), and modeld's own functions are put back.

It runs before `modelV2` is out, so a long message can delay `modelV2`, and the copy can delay driver monitoring (same core, lower priority) by about 2.4 ms. **Not
measured on the comma.** The message goes out before the small model is ready, so `smallCurvature` and `smallAcceleration` in `customReserved15` are
NaN for these frames; take them from `modelV2.action`. If the small model's answer is not finite, the frame is already out: it is only
camera pixels, and the big model has its own history.

## The sign and the tone

A black box with a flashing orange border (1.5 Hz, 4 s): "BIG MODEL LOST / Small model drives". One short falling two-tone with it. Orange and
not red: the driver need not do anything. Only when the big model drove before: when it refuses before that,
the mark is orange and the Status line of "Disable Jetlink" says why. So a truck without a computer, or with ADB, a USB panda or a phone in the port, never gets it.

- When: more than 0.5 s in all without a usable answer after the big model "drove" (a frame that is "too far" counts the same), or the big model is out for 6 s, whatever the reason, or 1 s on a
  rail, or giving up. A turn signal, a lane change, a `carState` that is not valid and "too far" at low speed stop the clock of the 6 s and do not set it back. A shorter outage is only logged.
- How often: once in 30 s; one that comes sooner is told when it still lasts then. The big model's return is told by nothing.
- Order: an openpilot alert, then the speed-limit warning and the police, then this sign, then the price box. A covered sign waits up to 15 s; one that
  was never shown is in the log. Nothing of it is on the screen later than 19 s after the loss.
- The tone is silent while an openpilot sound plays, and an openpilot sound ends it. It is as loud as openpilot's own sounds. Any fault in it is logged once and ends the tone only.
- modeld writes `/dev/shm/pnw_jetlink_lost` (rule: `Loss` in `switch.py`); the screen (`jetlink_lost.py`) and `soundd` read it 5 times a second. `DisableJetlink` ON: no file.

## The log

`customReserved8`, from modeld, at each change and else at 5 Hz (fields: `cereal/custom.capnp`). It is its own message, because `customReserved15` comes from
`jetlink_shadowd` and msgq allows one sender for each message. `customReserved15` comes at 20 Hz; the path is still in every 4th one.

| Look at | For |
|---|---|
| `big`, `reason` | who drives, and why. `practice` and `droveWithoutPause` are not written any more |
| `jumpLatAccel` / `fadedLatAccel`, `jumpAccel` / `fadedAccel` | the step at a change, without and with the fade |
| `sinceGoodMs` | last new good answer to the change: 50 ms, or 250 when answers did not come |
| `switchMs` | time the choice takes from modeld. 0.26 ms (50 %), 0.35 ms (99 %) on the comma in Park, an older version |
| the last message | when the switch ends, one more message goes out with `reason` "gave up: ...", `waits`, `earlyStopped` and the times of that frame |
| `reason` "gave up: ..." | too many changes (it tries again); too slow, no more frames, frames too late, wait too late (for the rest of the drive) |
| `waitMs` | the part of it before `modelV2`, without the wait for the answer |
| `answerWaitMs`, `waitEndMs`, `waits`, `waitPossible` | the wait for the answer, the longest since the message before; its latest end after the camera's end of frame; `waits` false: it ended too late too often. `waitPossible` with 0 ms: each answer was there already |
| `reused`, `heldByAge` | how many frames used the last answer again, and how old it was: 1, 2, 3 or 4 frames |
| `gapFrames`, `gapOpen`, `gapReason` | every gap in the answers: length and cause (frame not handed over early, answer late, link) |
| `pathLatAccel` | how far the two models' paths are apart to the side in the first 0.8 s, m/s2. Over the rail to the side (0.5, or 1.0 under 20 mph): the small model drives. It belongs to `held` of the same message; NaN: nothing was compared |
| `submitMs`, `warpMs`, `handedMs`, `earlyMissed` | the early hand-over |
| `drives`, `drove`, `held` | was the result published; one bit for each of the last 32 frames: the big model; the rail that held it |

The "JL" mark is bright green only while the big model really drives, and dark green while it is ready and the small one drives. It is green only when the modeld that runs now has said that the big model may drive
(`/dev/shm/pnw_jetlink_refused`, written last at the start). No such file, one that cannot be read or one of a dead modeld: steady orange (one exception, while the computer loads: JETLINK2PNW.md). All looks of the mark: JETLINK2PNW.md.  `customReserved15` is sent before modeld chooses, so it cannot
say who drove. Every `customReserved8` is also in the qlog, and `drove` names the source of every frame between two of them.

## Replay of the drive of 2026-12-25

15 minutes in the city. `python -m openpilot.system.jetlink_pnw.tests.replay_switch <extract.z> --same-frame W [--never-give-up]`; W: the warp is ready W ms after the camera's end
of frame, and the hand-over is 2.4 ms later. In Park the warp was ready 9.7 ms after the frame's arrival, which is about 3 ms after the camera's end of frame: the 12 ms row is the nearest. Only every 4th answer is in the data, so the values between are a straight line and the times of the early way are taken from the late one: **an estimate.** Turn
signals are not in it. For 25 % of the drive the link was lost.

| Warp ready at | Big model drives | Real losses | of them: late answer or link, too far (acceleration) | Changes at low speed that are no loss | Held frames, age 1 / 2 / 3 / 4 |
|---|---|---|---|---|---|
| late copy | 0 % | 0 | | | |
| 15 ms | 19.4 %, without the pause 58.2 % | 6 (13) | 6, 0 | 10 | 39 / 1 / 1 / 1 |
| 12 ms | 62.8 % | 7 | 4, 3 | 12 | 40 / 4 / 2 / 2 |
| 8 ms | 64.4 % | 6 | 3, 3 | 12 | 8 / 4 / 2 / 2 |
| **as measured in Park** (`--measured`), 6 draws | **63 to 64 % in 4 draws, 21 and 23 % in 2**; without the pause 62 to 64 % | 6 to 9 (13) | first draw: 6, 1 | 7 | 45 / 1 / 1 / 1 |

- The last row takes the arrival times from [Measured in Park](#measured-in-park). Only 75 % of the frames have an answer at all,
  because of the lost link. **Assumed:** the road is like the Park; late answers come alone, by chance; the link is lost as often as on 2026-12-25; between two logged answers
  the values are a straight line; the path test and the turn signal are not in it.
- The 10 minute pause decides: 5 real losses in the first 3 minutes, and the big model drives for a fifth of the time. That happens in the 15 ms row and in 2 of the 6 draws. While the big model was cut to the lateral rail and not refused, the drive had 8 or 9 losses, the 5th after 3 minutes,
  and the 10 minute pause cost more than half of the time (25 to 29 % in place of 65 to 71 %).
- The path (`orientationRate`) is not in this data, so its test is not in the table. See "How much of its steering arrives".
- The largest step at a change, without / with the fade: 0.44 / 0.07 m/s2 to the side (before the crossfade 0.13), 1.08 / 0.32 m/s2 of acceleration (0.31;
  this is braking, up it is 0.15 at most, before 0.17).
- The wait: 0 to 1.6 ms (median), 1.5 to 6 ms (99 %), 7.5 ms at most.
- Less braking than the model that drives: 45 to 79 frames, each while the big model's extra braking fades in (0.5 s, before the crossfade 0.1 s for a small difference). The small model's braking is never late.

The "too far" losses, all on the acceleration rail, against what the truck did 0.5 s later:

| At | Speed | Who drove | Small model | Big model | Truck | Nearer |
|---|---|---|---|---|---|---|
| 29 s | 26 mph | openpilot | -0.12 m/s2 | +0.44 | -0.09 | small, by 0.3 |
| 701 s | 31 mph | openpilot | +0.01 | +0.55 | +0.41 | big, by 0.1 |
| 712 s | 33 mph | openpilot | -0.10 | +0.35 | -0.10 | small, by 0.1 |

Where openpilot drove, the truck followed the small model and the car in front, so this is no proof that the small model was right.

## Parked, before the road

1. Computer connected as in JETLINK2PNW.md, `DisableJetlink` OFF, truck on, in Park. The row must say "the big model runs".
2. Run `python3 -m openpilot.system.jetlink_pnw.measure_early` (openpilot's Python and `PYTHONPATH`; 4 minutes). It turns the early way off and on every 30 s, and ends with FAIL when
   modeld gives anything up (it waits for one message after the end of each block), when one of the three messages stops, or when a series is empty, also the answers that can be used. "Done"
   is no pass: compare the numbers with the table. It prints how often the small model came back as a loss: none is normal. Its own changes to the LATE blocks do
   not count in Park (`reason` "turn signal, lane change, or a measurement in Park"), so modeld does not give up because of them; in any other gear each one counts. The sign "BIG MODEL LOST" can come in
   a LATE block, because the answers really are late there. A killed script leaves nothing: its file is valid for 2 s only.

| Pass | Limit |
|---|---|
| `modelExecutionTime`, 99 %, early against late | not more than 0.5 ms higher |
| driver monitoring execution, 99 % | not more than 2.5 ms higher, and under 40 ms. **Measured 2.64 ms higher: over this limit**, see below |
| warp seen ready, 99 % | under 22 ms; under 7 ms for "same frame" at 99 % |
| small model started | a few ms: it says that the start does not wait |
| the choice, its part before `modelV2`, 99 %, EARLY blocks alone | under 1 ms, else the script ends with FAIL. With the time to read and check the answers, only the sleep is not in it |
| end of the wait for the answer, 99 % | under 47 ms after the camera's end of frame. The script fails when modeld stops waiting |
| answer there for the same frame, EARLY blocks | over 90 %. Under that, look at the warp's time first |

If one fails, switch `DisableJetlink` ON before you drive.

### Measured in Park

**Park, 45 s and 2 minutes, 2026-12-25, not on the road.** Laptop on USB 3 with nothing else running on it. The comma had an older dry run without the wait. Milliseconds, 99 % (50 % in brackets):

| | late copy | early hand-over |
|---|---|---|
| small model, `modelExecutionTime` | 35.3 | 35.0 |
| `modelV2` after the camera's end of frame | 39.4 | 39.2 |
| driver monitoring, execution | 29.0 | 31.6 |
| warp seen ready, after the frame's arrival | | 10.3 (9.7) |
| copy and message | | 2.5 (2.4) |
| handed over, after the frame's arrival | | 12.8 (12.1) |

- No hand-over was missed.
- **Driver monitoring is 2.64 ms slower (2.68 in a first run). The limit above is 2.5: it fails by a little.** It is far under 40. The limit is not changed; the owner decides.
  Its cause is not known. A cheaper copy without a new risk is not known: one copy less would lose the check of the time between its parts.

The answer to the same frame, 890 frames in 45 s, after the camera's end of frame:

| By | 38 ms | 40 | 42 | 44 | **46** | 50 |
|---|---|---|---|---|---|---|
| laptop quiet | 6.7 % | 79.0 % | 92.9 % | 97.4 % | **98.0 %** | 98.9 % |
| laptop busy with other work | | | | | **73.4 %** | |

The misses with a quiet laptop: 8 single frames, and one run of 10 that fits the practice fault of 0.5 s. With a busy one: runs of up to 13 frames. So 46 ms is enough, and the
last answer bridges the single misses.

### 2026-12-26, with an Impala

Park with `JetlinkDrive` ON, 80 s: the choice's own time (`waitMs`) 0.70 ms at most, the limit is 1.0; the wait ended (`waitEndMs`) at 46.17 ms (99 %), 46.18 at most, the limit is 47.
`modelV2` went out 47.15 ms (99 %) after the camera: 0.15 over the limit of 47 for the first road test. Driver monitoring 31.94 ms (99 %), 32.44 at most. 2 changes that count as a loss in 40 s
with the early hand-over.

First dry run on the road, 13 min, with the rules before (one late answer in the first 20 frames is a loss, 40 good ones in a row): an answer was there 41.5 ms (50 %), 45.3 (90 %) and
54.2 (99 %) after the camera, and 2 to 18 % of them in a minute after 46 ms. The big model would have driven about a fifth of the time without the pause, over 5 m/s only 2 %. The first 5 losses came
within 20 s, each by one late answer 0.2 to 0.7 s after the change. The Impala is not the cause: its round trip was 24.0 ms (50 %) and 28.2 (95 %), Fairy Tale's on 2026-12-25 23.2 and 27.9.
So the rules for late answers changed: up to 2 in a row are held right after a change, one late answer takes 4 off the count of 40, and 40 held ones in 10 s were allowed (80 since the drives below).

First two drives with `JetlinkDrive` ON, 2026-12-26: it gave up after 3.5 and 2 minutes. The limit of 40 held ones in 10 s ended six of the stretches (7 to 59 mph). In the last 200 frames before,
20 to 22 % of the frames held an answer in four of them, 26 and 36 % in the two shorter ones; in the last 100 frames 21 to 36 %. All were one frame old, and it was the rate and not a gap that
ended it. `jetlink_shadowd` had 5 to 22 % of those answers after 46 ms, and 15 to 30 % after 45 ms: modeld sees them about 1 ms later. From that log (every 5th answer, so rough), over
5 m/s, in drive: 60 of 200 would have been passed in 11 % and 1 % of the 10 s windows of the two drives, 80 in 4 % and none. So the limit is 80.

## On the road

Same rules as the first shadow drive. 30 minutes, known road, daylight. Nothing about the truck may feel different.
**Nothing heavy may run on the laptop during a drive:** no tests, builds, updates, backups or agents. A busy laptop makes a quarter of the answers late.

| Pass | Limit |
|---|---|
| `modelV2`: gaps, 99 % of the time after the camera, `commIssue` | as in a drive with `DisableJetlink` ON |
| `sinceGoodMs` | under 260 ms |
| `waitEndMs` | under 47 ms, `waits` stays true |
| `fadedLatAccel`; `fadedAccel` upwards | not over 0.15 m/s2 |
| `acceleration` over the source's value | never |
| real changes back | under 1 in 30 minutes, each explained |
| log lines "jetlink switch: ... no more" | none |

## The big model drives

The default on a Lightning since 2026-12-27 (owner), without a confirmation. The one toggle is "Disable Jetlink"; it can be switched only in Park with openpilot
off. Its Status line says who drives, and why the small model does.
When the big model refuses (too slow, an error, too many changes), or is
refused for more than 10 s for one of the other reasons, also before it ever drove, the JL mark is orange (it blinks when the computer is too slow, and stays dark green when the two models are only too far apart), the Status line shows the true reason, and the log has one line for each reason. A lane change or a turn signal is no such reason.
The refusal in `/dev/shm/pnw_jetlink_refused` carries the number and the start
time of its modeld and counts only while that one runs. Without it the Status line says "modeld is starting, it is dead, or it cannot tell", and without frames "no frames, modeld is too late or gave up".

A dialog that was opened in Park is closed as Cancel when the car leaves Park or starts to move (in any gear), or when openpilot or MADS starts to drive, and the driving view comes back
(`selfdrive/ui/layouts/main.py`, for every `ConfirmDialog` of the screen): on this screen it would hide the driving view and its alerts. One that the driver opens after that stays.

Panda, controls and all limits are unchanged.

### Which parts come from the big model

Only what has a rail. `jetlink_shadowd` sends the 10 points with the answer in one message (`customReserved7`, not logged), so the parts cannot come from two frames.

| Big model | Small model, always |
|---|---|
| `action` (curvature, acceleration, stop), with the fade and the rails | everything else in `modelV2`: `leadsV3`, `position`, `velocity`, `acceleration`, `orientation`, lane lines, road edges, `meta`, `confidence`, frame numbers and times |
| `orientationRate.z` at the first 10 points (to 0.79 s), with the same fade | `orientationRate.x` and `.y`, and `.z` from point 11 on |
| | `cameraOdometry`, driver monitoring, the desire and the lane change |

**We deviate here from comma, BluePilot and zoompilot.** They use the whole message of the big model, with its own leads: they have one model at a time, so its parts fit together. Here the small model always runs beside
it and is the reference for the rails and the source of the leads. The parts of one message belong together: `radard` subtracts `velocity.x[0]` from the speed of the model's leads, so the big model's `velocity`
with the small model's leads would give a wrong lead speed. And lane lines, `velocity` and `meta` of the big model have no rail: an empty or wrong `gasPressProbs` changes what the planner may do. So leads, lane
centering, road edges, VTSC speed, `allow_throttle` and the planner get exactly what they get without Jetlink. The price: less of the big model arrives (see [How much](#how-much-of-its-steering-arrives)).
Read on 2026-12-26 after a fetch: `commaai` master (`modeld` last changed in `be1122d0cb`), BluePilot `bp-dev` `ee70bc08a8`, zoompilot `10c075371`: nothing newer speaks against this.

There is a joint in `orientationRate.z` after the 10th point. Its step is at most the lateral rail, 0.5 m/s2 (1.0 under 20 mph). The Ford steering reads 0.33 s ahead at most (0.7 s for a log value), so never over the joint.
VTSC, CES and the set speed logic take `|z|` x speed or the curvature over the whole length: they see at most this much difference in the first 0.79 s. The sharp turn alert (3 to 15 m/s) can
begin or end by it at the lowest speeds; it only shows something. Set Speed Assist only makes its lift shorter by it.

Every number must be finite and there must be exactly 10 points, else there is no answer: the small model drives. Without the big model, `modelV2` is the small model's to the last byte. An error while writing gives
the small model's values back. The choice before `modelV2` takes 0.08 to 0.09 ms on the laptop (50 %, driving and dry run; 99 % 0.2 to 0.3); on the comma it is **not measured**, the limit is 1 ms.

### The rails

One place: `rails()` in `switch.py`, around the small model's value for the same frame.

| Rail | Value | Why |
|---|---|---|
| lateral acceleration | 0.5 m/s2 to each side, **under 20 mph (9 m/s) 1.0**, between 20 and 25 mph (11.2 m/s) on a straight line between them ([why](#slow-turns-jlhandover2pnw)), for the curvature of the action **and** for `orientationRate` x speed at every point of the first 0.79 s; under 5 m/s the room of 5 m/s | a lane change needs about 1, so a wrong answer can be corrected by hand. The car steers with both (Ford reads the path at most 0.3 s ahead) |
| more acceleration | +0.3 m/s2 | a wrong "go" is a slow creep |
| harder braking | 1.5 m/s2 more, never under -3.5 | a wrong stop is firm, not an emergency stop |
| the small model brakes harder than -1.0, or says stop; under 5 m/s: brakes at all | the harder of the two, and stop | the big model can never take real braking away |
| `shouldStop` of the big model | counts only at 2 m/s or slower | it opens the way to -2 m/s2 past the rail. In 9,016 recorded frames the small model set it only under 0.5 m/s (3,640 frames), and it began at 0.29 m/s or slower. Its braking inside the rails stays |

**To the side nothing is cut:** the action and the path must fit together, so outside the rail the small model takes over at that same frame, with the fade.
At 5 m/s or faster this is a loss ("too far"), but not while a turn signal is on or in a lane change: the driver often steers such a turn himself. Slower, mostly at a stop or in a slow turn where the curvature means little, it is no loss and no sign, like a lane change
(its own `reason`, and the JL mark is dark green). The way back takes 1 s of agreement, and both changes fade.
**The acceleration** is held at its rail and `held` says it, for gas and for braking. For more than 1 s at 5 m/s or faster: "too far", the small model drives, it counts as a loss, sign and tone.
One exception, [merging](#merging-lane-changes-and-strong-acceleration-jlmerge2pnw): the big model already drives, the small one does not slow down (0 or more, no `shouldStop`), and the big one wants at most 1.0 m/s2 more (`MERGE_GAS`). Then it drives on, cut at +0.3, for as long as that lasts.
Slower than that it is "too far from the small model at low speed": the small model drives, but no loss and no sign. But the big model never takes over while a rail holds it, at any speed: 1 s of answers inside all rails comes first, 2 s after a real loss. The output never leaves the lateral rail around the small model of this frame, also in a fade, while the small model
drives, and in the first frame after the small model was out. See [The fade](#the-fade).

### Slow turns (jlhandover2pnw)

Since 2026-12-28 the rail to the side is 1.0 m/s2 under 20 mph (`side_limit()`; it was 0.5). Four parts use it: the action, the path, the values that a fade keeps, and the check of an answer on
the way back. At 11:14:50 and 11:14:57 on that day (15 mph) the two models were 0.54 and 0.52 apart, and the small model took over for 6.1 and 10.5 s.

Which one was right? The driver had his hand on the wheel at the first moment and 0.1 s after the second one. What he then steered, 1/m:

| | Big | Small | Driven 0.4 s later | 0.6 to 1 s later |
|---|---|---|---|---|
| 11:14:50 | -0.0220 | -0.0347 | -0.0203 | -0.022 to -0.026 |
| 11:14:57 | -0.0233 | -0.0356 | -0.0106 | -0.013 to -0.017 |

Both times the big model was nearer; at the second one both wanted more than was driven. Two moments prove little, so the same in all recorded Impala drives (19 drives, 12-26 to 12-28, 5 to 20 mph, only
moments where the driver steered: hand on the wheel or openpilot's steering off). Curvature driven 0.4 s after the frame, which is where both models fit best:

| The two are apart by | Curves (radius under 83 m) | Big nearer in | Mean error big / small, m/s2 |
|---|---|---|---|
| 0.5 to 1.0 | 52 | **48** | 0.18 / 0.58 (5 to 11 mph), 0.34 / 0.78 (11 to 20 mph) |
| over 1.0 | 7 | 7 | 0.21 / 0.91, 0.24 / 1.51 |
| 0.5 to 1.0, nearly straight | 5 | 5 | 0.33 / 0.88 |

- With 0.6 s it is 46 of 52. In 130 whole turns the big model is 0.12 (openpilot off) and 0.17 m/s2 (hand on the wheel) nearer to the driver.
- **It does not turn too wide in slow turns:** it is 0.08 to 0.10 m/s2 wider than the driver, the small model 0.16 to 0.22. In the 11 turns where the two were 0.5 to 1.0 apart and the big one was the wider one, it was
  nearer in all 11 (0.4 s) and in 9 of 12 (0.6 s).
- Where it was wrong, it mostly wanted **more** curvature than the driver, in parking turns at 5 to 9 mph with the wheel far over.
- From 20 to 25 mph there are only 2 such moments, so the limit goes back to 0.5 there.
- **Limits:** the driver, not a map, is the measure. Without his hand on the wheel the two were never over 0.5 apart in this data. Every 4th frame only. One driver, one truck.

### Back after "too far" (jlhandover2pnw)

Since 2026-12-28 the big model drives again 20 good frames (1 s, `AGREE_FRAMES`) after the two agree again, when it went only because they were too far apart (to the side or in speed), or with a turn signal
or lane change. All 20 must be new, in time and inside all rails; one on a rail starts them again.

Everything else still takes the whole 40: a late or missing answer that was the loss, three late in a row, a dropped link, not finite, outside the plain limits, a wrong clock, `carState` not valid, a bad frame
of the small model, or after giving up. This also counts when it happens while the two are apart. One or two late answers on the way back only take 4 each off the count, as before.

Why it took 5 to 10 s on 2026-12-28: the two were apart again and again in the same turn (for the first 8.5 s of the 10.5), and each time the 2 s began from zero. The fade is only 0.5 s and costs nothing here.
Replay of the 14 hand-overs of that drive with the 5 Hz log. The old code gives the logged times (one was joined to the next), so the replay can be believed. Seconds out:

| PT | mph | Logged | New limit only | New limit and 1 s |
|---|---|---|---|---|
| 11:08:13 | 7 | 3.2 | 2.6 | 1.6 |
| 11:08:27 | 7 | 3.4 | 2.4 | 1.4 |
| 11:14:44 (openpilot on) | 7 | 5.0 | 2.7 | 1.7 |
| 11:14:50 (openpilot on) | 15 | 6.2 | 2.6 | 1.6 |
| 11:14:57 (openpilot on) | 15 | 10.5 | 2.4 | 1.4 |
| 11:15:09 | 8 | 2.0 | 0 | 0 |
| 11:15:14 | 0 | 4.5 | 2.5 | 1.4 |
| 11:15:30 | 16 | 3.8 | 0 | 0 |
| 11:15:36 | 15 | 9.5 | 4.8 | 4.8 (outside the plain limits: 2 s) |
| 11:15:45 | 2 | 5.1 | 3.0 | 2.0 |
| 11:15:51 | 1 | 6.2 | 5.7 | 4.7 |
| 11:15:59 | 9 | 3.6 | 0 | 0 |
| 11:16:31 | 4 | 3.6 | 2.4 | 1.4 |
| 11:16:48 | 16 | 4.2 | 0 | 0 |
| **all** | | **71** | **31** | **22** |

Does it change back and forth? While the truck moves, changes to the small model per minute / lost again within 5 s:

| | Before | New limit only | 1 s only | **Both** |
|---|---|---|---|---|
| 12-28, 8 min | 1.5 / 7 | 1.3 / 3 | 5 losses, a pause of 10 min | **1.3 / 3** |
| 12-26 to 12-28 from the 5 Hz log, 139 min | 0.86 / 27 | 0.59 / 11 | | **0.64 / 17** |
| 12-26 and 12-27, every answer logged, 61 min | 1.04 / 15 | 0.77 / 7 | 1.28 / 29 | **0.84 / 11** |
| Big model drives, the same 61 min | 73.5 % | 79.2 % | 75.3 % | **80.3 %** |

The most in one minute went from 5 to 7 in the last set (at parking speed) and from 7 to 6 on 12-28. A smaller limit for the way back (0.8 to 0.5 of the rail) was tried: 0.61 to 0.64 a minute in place of
0.64, and a later return. So there is none. **The 1 s needs the new limit:** alone it changes more often than before.

Read on 2026-12-28 after a fetch: nobody else compares two models. commaai `8acf04083f`, BluePilot `e689f92af1` and zoompilot `10c075371` run one at a time; Jetlink (`3b31fb1`, `joining.py`) changes to the big model
only while nothing is in control, 1 to 60 s after a lost link.

### The start from a standstill

`Choice.start()` in `switch.py`. On 2026-12-26 Impala drove at 4 stops and the driver had to press the gas at all 4. At 3 of them the small model had said "go" for 1.4 to 2.5 s before.
Impala's acceleration was 0.05 to 0.3 m/s2 under the small model's, against the same limit (`shouldStop` under 0.3 m/s and 0.1 m/s2). At the fourth both said "stop": this change does not help there.
Nobody else has two models at once: commaai `8acf04083f`, BluePilot `9397a34e58`, zoompilot `10c075371` and Jetlink `f90e949` have the same limit and nothing for a start with the big model.

- A start begins only while the truck stands (under 0.05 m/s). When only the big model says "stop", and does not brake, in 5 new answers, the acceleration and `shouldStop` come from the
  small model: what the truck does without the computer. The acceleration goes up by at most 0.15 m/s2 a frame (3 m/s3). The steering stays the big model's.
- The count of 5 begins again when the truck moves, an answer is lost, the big model brakes, the small model says "stop", or the big model has just taken over.
  One or two answers with "go" of the big model between them do not matter: near its limit it changes its mind from frame to frame, and the truck stayed. 3 in a row begin the count again.
- It ends when the big model wants 0.1 m/s2 or more in 3 answers in a row, or over 2 m/s: 0.5 s of fade to its value. When the small model says "stop": at once.
- **While the truck moves, a "stop" of the big model is a stop, also in this fade.** Then the truck stops, and starts again after the 5 answers. That can be felt as a short jolt. On 2026-12-26
  the big model never said "stop" again after its first "go" in the 6 times that the truck drove off.
- **The big model may still brake.** When it wants -0.3 m/s2 or less, its value counts at once, without a fade (only in the 0.5 s after the big model took over, the fade of that change goes on).
  Both its acceleration and the same before the smoothing count (`bigAccelerationRaw`): the smoothing over 0.3 s says a sudden braking 0.1 to 0.3 s late. On 2026-12-26 at a standstill the wish before the
  smoothing was never under -0.29, so that is the line between its bias and braking. When the wish is not known (NaN), that is taken for braking: it may be one, and the big model's own values
  are never more than it wants.
  When this braking has ended a start, the next one also needs 1 s without braking (20 new answers, they do not have to be in a row), so the truck does not start and brake again and again
  before something that only the big model sees. Nothing else is remembered: how the truck came to its stop does not matter.
- Each new answer counts once, in order. One that comes late, with the next one, can end a start (braking) or its fade ("stop"), but it is not one of the 5: the speed and
  the small model were others at its frame. So with 20 to 25 % late answers the start comes a little later. A held answer (up to 4 frames) moves no count, but its "stop" also ends the fade. A start that runs goes on over it.
- Without `bigAccelerationRaw` (another model or another `jetlink_shadowd`) there is no start. That is in the log once per drive.
- The other way round is as before: when the small model says "stop", the car stays, whatever the big one says.
- It is no change and no loss. `reason` is "start by the small model" with `big` true, the "JL" mark is dark green, and the Status line says that the big model only steers.

### Merging, lane changes and strong acceleration (jlmerge2pnw)

2026-12-27, 19:58 to 20:51 PT: 27 changes to the small model in 43 min, none by the link: 19 by a turn signal, 2 because the big model wanted 0.36 to 0.43 m/s2 more gas on an
on-ramp, 6 when parking. "Without a blinker" in 6 of the 19: the blinker came less than 0.2 s later, the log of `carState` is thinned.

- **The turn signal does not take it off any more.** comma (`8acf04083f`), BluePilot `bp-dev` (`e689f92af1`) and zoompilot (`10c075371`) give the desire to the model that drives
  and keep it for the whole lane change. Ours gets it too: `desire_pulse` goes with each frame to `jetlink_shadowd`, from the one `DesireHelper` in modeld, which still reads the small model.
  With a signal or in a lane change over 29 mph the two were at most 0.45 m/s2 apart (123 s in both sets of recordings), never outside of the rail.
  In real turns with the signal on they can be: then the small model drives, with this `reason`, no loss, no sign and no count for the pause. Each answer is judged with the signal and the speed of its
  own frame, and what the signal excused does not count for the 1 s after it. When one second on the acceleration rail had the signal on in any of its frames, the small model
  takes over as always, but without a loss. The hazard lights (both blinkers) block the big model as before. A signal excuses for 20 s of driving at 5 m/s or
  faster (`SIGNAL_FRAMES`; the time at a red light does not count). After that it is a forgotten one, and "too far" is a loss again.
- **More gas is only cut** while both models want to go, see [The rails](#the-rails). Steering does not change hands because of it. So the big model can now have +0.3 m/s2 more than the small one for
  longer than 1 s, but not while the small one slows down. While it was at least 0, the big one wanted at most 0.43 more on that evening, and 1.18 in the older recordings (3 frames over 1.0).
- **Set Speed Assist** lifts nothing on top of a cut value that the small model would not get: `customReserved6.cutSmall` has the small model's acceleration while the big one's is cut, and then this one and
  the lower of the two confidences decide. Before, a small model at -0.35 with the big one cut to -0.05 looked like "no braking", and the lift made up to +0.59 of it.
- **Known limit:** when `DesireHelper` drops the desire for only one frame between two lane changes, and `jetlink_shadowd` misses exactly that frame, the big model does not see the second lane change. The
  small one does. The two are then too far apart, and the small one drives. Not fixed: the edge would have to be found in modeld and be kept until it is sent.
- **modeld waits on the way back too.** While nobody waited, `modelV2` went out some ms earlier and more answers were late, in the 10 s before and after a change by a turn signal: tonight
  2 % and 11 % over 46 ms, in the recordings of 12-26 and 12-27 0.6 % and 8 %. The usual one came at the same 39 ms. Each late one takes 4 of the 40 off, so the way back took up to 49 s.

Replay:

| | 12-27 evening, 39 min: before | after | 12-26 and 12-27, 66 min: before | after |
|---|---|---|---|---|
| Impala drives | 77 % | **92 %** | 76 % | **79 %** |
| ... while the turn signal is on | 0 % | 77 % | 0 % | 63 % |
| Changes to the small model per hour | 48 | **31** | 36 | 33 |
| ... that count for the pause, in all | 3 | 3 | 17 | 18 |
| Back after, median / longest | 12 / 65 s | **6 / 31 s** | 12 / 78 s | 9 / 78 s |
| Largest step at a change, with the fade: side / speed, m/s2 | 0.04 / 0.31 | 0.08 / 0.31 | 0.05 / 0.16 | 0.10 / 0.27 |

The replay keeps the late answers as they were logged, also those that came late because nobody waited. When they are thinned to the rate while Impala drove, the evening gives 95 %, 31 per hour and
4 s, and the older recordings 85 % and 41 per hour, with one pause (it is back sooner, so 5 losses fit into 5 minutes). Of the evening only the 5 Hz messages of the choice are known, so its
answers between them are a straight line. `GOOD_FRAMES` 20 gives more changes (40 and 42 per hour), so it stays 40.

### When it drives

- After 2 s of new good answers inside the rails, with the fade. After "too far" or a turn signal 1 s ([below](#back-after-too-far-jlhandover2pnw)). openpilot may be engaged or off.
- Also while a turn signal is on and in lane changes, inside the same rails (`jlmerge2pnw`, [below](#merging-lane-changes-and-strong-acceleration-jlmerge2pnw)).
- Never when `carState` is missing or not valid, or with the hazard lights on. The small model drives for that time; that is no loss and no
  sign, also when the answer to that frame is not there yet, because nobody waits for it. After it the 2 s of good answers start from zero.
- While openpilot does not steer, the big model's curvature starts from the steered one (`steeredCurvature`), as modeld does it for the small model. So turned wheels in Park are no difference.
- When the small model gives a bad frame (not finite), modeld sends its last output again for 21 frames, as always. The big model is out from the first of them, nothing is
  handed over early, and the loss is told after 0.5 s. It comes back when the small model's history is full (36 good frames), plus the 2 s.
- 5 real changes back within 5 minutes: it gives up, the small model drives. After 10 minutes it may try again, at most twice in a drive, after 2 s of good
  answers and never in a turn (over 1.0 m/s2 to the side, or a radius under 100 m). Then the 5 changes count from zero.
- Its return makes no tone and no sign: only the JL mark is bright green again.
- Steering and speed change together, except in [the start from a standstill](#the-start-from-a-standstill).
- The choice itself takes time before `modelV2`, besides the wait. More than 5 frames in one minute with over 1 ms of it: the small model drives for the rest of the drive, with one line in the log
  ("it takes too long"). It is counted from modeld's start, before the big model may drive, so a comma that is too slow refuses by itself.
  Nothing is logged and no file is written before `modelV2` is out.
- `/dev/shm/pnw_jetlink_drives` goes away at the change itself, is written once a second, and is not believed after 1.5 s: when modeld dies, the mark is wrong for 1.5 s at most.
  The mark and the sign look 5 times a second.
- An error in the choice gives the small model's values back at that same frame, without a fade. The rails limit that step.

### Who reads it

| Reader | Effect |
|---|---|
| `controlsd` (curvature), `longitudinal_planner` (acceleration, stop) | what drives, then lane centering and all car limits as always. Without experimental mode the planner does not take the acceleration. With the truck's own cruise control (no Alpha Long) openpilot sends no acceleration at all: then the big model only steers |
| `selfdrived` | the steering limit alert compares with the published value, which is right |
| Ford steering | the action and the near path of the model that drives, both with the fade |
| lane centering, lane departure warning, road edges | the small model's, always |
| VTSC, CES, sharp turn, set speed logic | speed and the far path of the small model. In the first 0.79 s `orientationRate.z` of the model that drives |
| VTSC also | bigcurve3pnw: the big model's whole path from `customReserved7`. Shadow: only logged, until `curve.json` says `act` (`CURVEBIG3PNW.md`) |
| CES, set speed logic | read `shouldStop` |
| modeld itself | its smoothing goes on with the small model's own action, so the small model stays as if it drove. Only `lagd` sees what really drove, as with any model |
| collision warning, leads | the small model's, always. No restart of it is needed |
| confidence ball | jlball2pnw: while the JL mark is bright green it shows the big model's confidence (`customReserved6`, from its own `meta`) and is bigger, 30 px and not 24. A value that is missing, not finite or older than 0.5 s: the small model's, at the old size, with one log line. `modelV2.meta` stays the small model's |
| Set Speed Assist | jlball2pnw: its confidence is that of the model whose speed is in this `modelV2` (same message, same frame number; `src` and the count `miss` in the `ssa` log). Up to 3 frames in a row without that message use the lowest of all known values (small model, last value of the big one, value in the newest message), because nobody knows then who drives; after that, or when a value of the big model that counts is not a number from 0 to 1: no lift. After a change it starts from the lower of the two values. In a start by the small model the small model counts. All its other brakes stay the small model's |

### How much of its steering arrives

The Ford angle steering makes the command from the action **and** from the path of `modelV2` (`orientationRate`), half each. Measured with the real lane centering,
`clip_curvature` and `LateralAngleExt` on the drive of 2026-12-25, 20 Hz, where the truck was really steered (about 2,550 frames, warp at 8 ms), against the small model alone:

| | only the action from the big model | the whole message (**not used any more**) |
|---|---|---|
| part of the big model's difference in steering that arrives | 51 % | 56 % |
| difference of the path angle, 50 % / 99 % / largest, rad | 0.0015 / 0.0088 / 0.0119 | 0.0016 / 0.0089 / 0.0158 |
| the same as lateral acceleration (path angle x speed), m/s2 | 0.017 / 0.041 / 0.074 | 0.018 / 0.057 / 0.079 |
| largest step in 50 ms, 0.25 s around a change, m/s2 (small model alone: 0.019) | 0.019 | 0.019 |
| largest step in 50 ms anywhere, m/s2 (small model alone: 0.089) | 0.050 | 0.045 |
| how often "is the curve getting tighter ahead?" flips (small model alone: 288) | 153 | 218 |

Now it is the action and the near path: **not measured on its own.** The Ford steering reads only the near path, but lane centering now gets the small model's path. So it lies near these two columns.
The whole message brought only a little more of it. In the first 0.3 s, a path says mostly how the car turns **now**, and that is the same in both models.
The path test (0.5 m/s2): never reached where openpilot steered (largest 0.28, 99 % 0.15), over it in 5.7 % of all frames, each time while the driver steered.

**Limits of this measurement:**

- The big model's `orientationRate` and lane lines are not in the data. Its path rate was calculated from its logged positions (every 4th answer) as a difference to the small model's.
  On the small model this calculation is wrong by 0.013 m/s2 (50 %) and 0.76 (99 %). Lane centering got the big model's path but the small model's lane lines.
- Two thirds of the logged answers have no small model path beside them (the recorded files are damaged).
- The car followed the small model, and the models never differed by more than 0.21 m/s2 while openpilot steered.

With steering assumed ON also where the driver steered, the earlier difference of 0.59 m/s2 (12 mph, 0.3 s) is not there any more: the lateral test gives such moments to
the small model. The largest is 0.13 m/s2, at 8 mph, also as a step at a change. It is only in this assumed case.

### Before the first road test

1. All limits of "Parked, before the road" passed.
2. The time before `modelV2`: in Park, openpilot off, computer answering, run `measure_early` again (as in "Parked, before the road"). The line
   "... its part before modelV2" must stay under 1 ms at 99 %, `modelV2 stamp after the camera's end of frame` must not be over 47 ms at 99 %, and
   the log must have no "it takes too long". The script and the driving mode use the same number (`CHOOSE_S`). It is wall time from modeld itself, so waiting
   for the core counts too.
3. Still in Park: the JL mark must become bright green about 7 s after the first answers.
4. Pull the cable. The mark must not be bright green any more, the sign "BIG MODEL LOST" and the tone must come within 1 s. `customReserved8`: `big` false at the 5th
   frame after the last answer, `reason` "no answer in time" or "link lost". No `commIssue`, no gap in `modelV2`.
5. Plug it in again only as JETLINK2PNW.md says. The mark is bright green again after about 7 s.
6. Do 4 and 5 with MADS on too (in Park it stays off: then this is open, say so).

### First road test

Nothing heavy runs on the laptop. Quiet roads that the driver knows, daylight, dry, hands on the wheel, under 45 mph, about 15 minutes. A second person watches the mark. First with openpilot off, so that the mark
and the log can be checked, then engaged. Do not pull the cable while driving.

**Stop the test and switch `DisableJetlink` ON** when: the truck pulls to one side or moves within the lane at a change; it brakes without a reason or brakes late; the sign comes more
than once in 5 minutes; any openpilot alert that is not normal; in a lane change it pulls back to the old lane.

### Still open

- Every number on the comma. In Park the processor has less to do than on the road: look at `waitMs` in the log of a drive too.
- MADS alone, on the real loop.
- Under 0.3 m/s with openpilot engaged the big model repeats its own last curvature. The rail holds it within 0.02 1/m of the small model's.
- Values that are wrong but inside the rails pass.
- `jetlink_shadowd` takes the real-time priority away from Jetlink's USB reader, made for a shadow. Now a late answer matters.
- The computer's heat, power and bursts.
