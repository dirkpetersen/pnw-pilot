---
updated: 2027-01-01
status: current. On the road since 2026-12-26; the default on a Lightning since 2026-12-27 (jltoggle2pnw)
---

# jlswitch2pnw: the change between the big and the small model

No toggle of its own: with `DisableJetlink` OFF (the default; Lightning, and since `teslanet3pnw` a Tesla with a network adapter, see [JETLINK2PNW.md](JETLINK2PNW.md)) the big model drives when it is ready:
see [The big model drives](#the-big-model-drives).

The dry run with practice faults (`JetlinkSwitchTest`) and the toggle `JetlinkDrive` were removed on 2026-12-27 (`jltoggle2pnw`). The measurements below that say
"dry run" or "practice fault" were made with them; the choice and its numbers are the same.

**Since 2027-01-01 (`bigdrive3pnw`, owner): the big model decides whenever it is available, as with comma, BluePilot and zoompilot. The small model may only brake harder.** That is the whole `modelV2`: leads, lane lines, path, lane
change probability, confidence. The rails around the
small model, "too far", the quick way back after it and the excuse of the turn signal are gone. Measurements below from before that day were made with them.

## How it works

1. The small model runs on every frame, first, and its history stays warm.
2. When everything for `modelV2` is ready, modeld waits for the big model's answer (`customReserved7`) to **this** frame, at most until 46 ms after the camera's end of
   frame. It sleeps in steps of 0.5 ms, because driver monitoring uses the same core. It waits when the big model drives, and on the way back from its first good answer on, and not when the wait is known to be
   useless: frame not handed over early, `carState` not valid, a pause, link lost, or right after a wait in vain. When it waited, the messages get a new stamp right before they go out.
3. An answer that is late: the last one is used again, when its frame number is at most 4 before the present one. An older one is a loss (so with no answer at all the 5th frame), and so are more than 80 held ones in 10 s (one that is 2, 3 or 4 frames old counts as 2, 3 or 4), or one that is 3 frames old in the
   first 20 frames after a change to the big model. How many answers in a row are late does not matter while it drives (`jlkeep2pnw`, [below](#late-in-a-row-is-no-loss-jlkeep2pnw)). Jetlink's own numbers are 20, and one in the first 20 frames (see [Where the rules come from](#where-the-rules-come-from)):
   in the drive of 2026-12-26 with an Impala up to 18 % of the answers in a minute came after 46 ms, and nearly every change was lost again within 0.7 s. Ours on top: the small model of the
   **current** frame may brake harder than a held answer too, so an old answer cannot let go of the brake.
4. The big model starts to drive with a good answer to the current frame, after a count of 40 good ones (2 s): finite, inside plain limits, with a history of 100 frames.
   An answer that came within the 46 ms counts also when nobody waited for it and it was after `modelV2`. Else the small model drives, at this same frame.
   modeld reads **every** answer, in order, not only the newest. While the big model does not drive, each one is checked with the speed of its own frame. One that is late or missing takes 4 off the count, and the third in a row all:
   with 10 % late it takes about 4 s, with 18 % about 20 s, with much more it never comes. That is only for an answer with nothing wrong but its time: one
   outside the limits, dropped, too old to be compared, or with a wrong clock starts from zero, also when it is late, and so does a `carState` that is not valid; one outside the plain limits is a loss while the big model drives, also when a good one came right after it.
5. While the big model drives, `modelV2` is its own, all of it: [Which parts](#which-parts-come-from-the-big-model).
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
| the 10 points of the path | 6 m/s2 (turn rate x speed), and never over 1.1 rad/s | the car steers with them too. 1.1 rad/s is where the two limits above meet (12 mph): no car turns faster, so a slow turn or a start is never refused |
| acceleration | -10 to +3 m/s2 | only garbage. If a real emergency stop were refused, the change could let go of the brake |
| fade to the side, curvature and path | 0.5 s, longer when it would pass 3 m/s3: 2 m/s2 apart is 0.7 s, 6 is 2 s | see [The fade](#the-fade) |
| fade of the acceleration | 0.5 s, longer when it would pass 3 m/s3 | extra braking of the big model fades in and out. **Braking of the small model is never late.** `shouldStop` is always the new source's |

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
80 in 10 s ends 4 frames old after 20 frames.

### The fade

At a change the output is `new + w x (old - new)`, and w goes from 1 to 0. So it is always between the two models.

- `old` is what the other model wants **at this frame**. When it has no usable value (lost, late, refused, not finite) it stays at its last one until the end of the fade: a
  value that comes back in would be a step. A change in the middle of a fade, and the first good frame after the small model was out, start from what was sent last.
- The acceleration never goes up faster than 3 m/s3 in a fade, and is never over both models. When both let go of the brake at the same time, this limit wins: the output is
  below both for a moment, and the limit goes on until the driving model's value is reached.
- To the side there are 11 values, the curvature and the 10 near points of the path. They are one set: the same `w`, the same `old`, the same start after an outage of the small model.
- Nothing keeps the two models near each other, so the time of the fade goes with their distance: never under 0.5 s, and never over 3 m/s3 from the distance. What the two models themselves do comes on top.
  **After a loss** the output to the side is the small model's after 0.5 s when they were up to 1.5 m/s2 apart, and after 2 s at 6.
- When the small model lets go of a brake that won ([How they decide together](#how-they-decide-together-bigdrive3pnw)), the big model's gas comes back with at most 3 m/s3 too.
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
- A fade, and the small model's harder braking: the two models run side by side here. comma has one at a time.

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

- When: more than 0.5 s in all without a usable answer after the big model "drove" or the big model is out for 6 s, whatever the reason, or giving up. The hazard lights
  and a `carState` that is not valid stop the clock of the 6 s and do not set it back. A shorter outage is only logged.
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
| `pathLatAccel` | how far the two models' paths are apart to the side in the first 0.8 s, m/s2. Only for the log; NaN: nothing was compared |
| `submitMs`, `warpMs`, `handedMs`, `earlyMissed` | the early hand-over |
| `drives`, `drove`, `held` | was the result published; one bit for each of the last 32 frames: the big model; "the small model brakes harder" while its braking is in the result |

The "JL" mark is bright green only while the big model really drives, and dark green while it is ready and the small one drives. It is green only when the modeld that runs now has said that the big model may drive
(`/dev/shm/pnw_jetlink_refused`, written last at the start). No such file, one that cannot be read or one of a dead modeld: steady orange (one exception, while the computer loads: JETLINK2PNW.md). All looks of the mark: JETLINK2PNW.md.  `customReserved15` is sent before modeld chooses, so it cannot
say who drove. Every `customReserved8` is also in the qlog, and `drove` names the source of every frame between two of them.

## Replay of the drive of 2026-12-25

With the rails of that time.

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
   not count in Park (`reason` "hazard lights, no valid carState, or a measurement in Park"), so modeld does not give up because of them; in any other gear each one counts. The sign "BIG MODEL LOST" can come in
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
refused for more than 10 s for one of the other reasons, also before it ever drove, the JL mark is orange (it blinks when the computer is too slow), the Status line shows the true reason, and the log has one line for each reason. The hazard lights are no such reason.
The refusal in `/dev/shm/pnw_jetlink_refused` carries the number and the start
time of its modeld and counts only while that one runs. Without it the Status line says "modeld is starting, it is dead, or it cannot tell", and without frames "no frames, modeld is too late or gave up".

A dialog that was opened in Park is closed as Cancel when the car leaves Park or starts to move (in any gear), or when openpilot or MADS starts to drive, and the driving view comes back
(`selfdrive/ui/layouts/main.py`, for every `ConfirmDialog` of the screen): on this screen it would hide the driving view and its alerts. One that the driver opens after that stays.

Panda, controls and all limits are unchanged.

### Which parts come from the big model

`jetlink_shadowd` makes the whole `modelV2` of the big model with modeld's own code (`fill_model_msg`) and sends it in one message (`customReserved7`, about 8 kB, not logged). modeld publishes it instead of the
small model's. All or nothing: no answer, or one that is refused, is the small model's message, to the last byte.

| Part of the published messages | While the big model drives |
|---|---|
| `modelV2`: leads, lane lines, road edges, path, speed, turn rates, `meta` (gas and brake predictions, lane change probability, desire), `confidence` | the big model |
| `modelV2.action` | the big model, with the fade, and the small one may brake harder ([How they decide](#how-they-decide-together-bigdrive3pnw)) |
| the first 10 points (0.79 s) of `orientationRate.z` | the big model, with the fade: the Ford steering reads them |
| `meta.hardBrakePredicted` | **either model** |
| frame numbers, times, drops, `valid` | modeld's own frame |
| `meta.laneChangeState`, `laneChangeDirection` | `DesireHelper`, with the lane change probability of the big model |
| `drivingModelData` | a copy of parts of `modelV2`, so the big model |
| `cameraOdometry` (calibration, `locationd`), driver monitoring | the small model and the driver camera's model. There is one pose for the calibration, and it must not change with the cable |
| `modelV2.big` | true. In a start by the small model too; there `customReserved6.big` is false, because that one sets the speed |

- This is what comma, BluePilot and zoompilot do (`fill_model_msg` with the output of the model that drives; read on 2027-01-01 after a fetch: `commaai` `df68acc52d`, `bp-dev` `a6a0a57b1e`,
  zoompilot `794133263`). Our difference: the small model runs beside it and may brake.
- An answer that is held (at most 4 frames old) is the whole old message: its leads are up to 0.2 s old then. The small model's braking is always of this frame.
- **A car that only the small model sees brakes too**, also in Chill, and it can raise the collision warning. modeld sends the small model's two leads beside the big `modelV2` (`customReserved6.smallLeads`). `radard`
  treats them as it treats the big model's (the same radar tracks, its own filters, which go on over every change of the model) and puts them into `radarStatePnw.smallOne` and `smallTwo`. In the MPC they are more obstacles:
  at every point in time the nearest one counts, so there is no choice between the two leads that could jump. The collision warning needs 0.9 of that lead's own probability, as always.
  Steady following counts them as more cars ahead, and the near stop does not run when one is over 0.7 m nearer than the car it stops for. `radarState`, and so the car on the screen, is the big model's only.
  These leads use the radar or the camera's filter alone, without the model's own forecast of the lead (`lead2pnw`).
- An answer is refused when a number of it is not finite, when its path is not possible (`possible()` in `shadowd.py`: over 2 rad/s, slower than -10 or faster than 70 m/s, nearer than -50 or farther than 700 m), or when the action
  is outside the limits above. A model whose outputs do not have the expected form can not drive at all.
- The log: `modelV2` has the big model's values and the same size. The small model's path is not in the log while the big one drives; its leads (`radarStatePnw`, about 2 kB/s more) and its action (`customReserved8`) are.

**Time.** The choice before `modelV2`, with the small model's path for the curves, takes 0.035 ms on the laptop while the big model drives (50 %; 99 % 0.09), where the code before took 0.046 (99 % 0.13). On the comma the choice before took
0.26 ms (50 %), 0.35 (99 %), 0.70 (largest). So about 0.2 to 0.3 ms is expected there; **not measured**. The limit is 1 ms: more than 5 frames in one minute over it, and the small model drives for the rest of the
drive, with the orange mark, the sign and a line in the log. It never waits longer. `jetlink_shadowd` needs 0.03 ms more on the laptop for the whole message, about 0.1 to 0.2 ms on the comma.

### How they decide together (bigdrive3pnw)

One place: `harder_brake()` in `switch.py`, for each frame in which the big model drives.

| What | Who decides |
|---|---|
| steering (curvature and near path) | the big model alone, also in lane changes, with the turn signal and in slow turns |
| gas: the small model wants 0 or more and no stop | the big model alone. The small model's gas limits nothing |
| the small model wants less than 0, or a stop | **the lower of the two accelerations** |
| the big model brakes harder than the small one | the big model. The only bound is the planner's own `ACCEL_MIN` |
| `shouldStop` | either one |

- **Why not simply the lower of the two:** then the small model would also limit the gas of the big one, which is what the owner does not want. Under 0 the small model slows down; there the harder one wins.
- The small model's braking counts at once, also in a fade. When it ends, the gas of the big model comes back with at most 3 m/s3. When the small model goes under 0 while the big one wants gas, the acceleration
  drops to the small one's in one frame. In 44 min of driving that was over 0.3 m/s2 ten times, 0.8 at most.
- `customReserved8.held` is "the small model brakes harder" and `customReserved6.cutSmall` has its acceleration while that is so. Set Speed Assist then uses the lower of the two confidences.
- There is no check against the small model any more: a wrong answer that is finite and inside the plain limits (6 m/s2, 0.2 1/m, -10 to +3 m/s2) reaches the truck, as it does with comma. What is left behind it: the
  steering limits of `controlsd` and of the panda, the planner's limits, and the driver.

Replay of the recordings, old rules against new. "Apart" is the published steering against the small model's, engaged:

| | 12-26 and 12-27, every answer | 12-27 evening, 5 Hz | 12-28, 5 Hz |
|---|---|---|---|
| Minutes moving / engaged | 61 / 50 | 42 / 35 | 8 / 6 |
| Big model drives, moving | 80.3 % -> **83.8 %** | 94.4 -> **97.0 %** | 95.5 -> **99.3 %** |
| Changes to the small model | 55 -> **16** | 24 -> **3** | 10 -> **1** |
| Apart, 99 % / largest, m/s2, before | 0.31 / 0.73 | 0.27 / 0.71 | 0.54 / 0.95 |
| Apart, 99 % / largest, m/s2, now | 0.40 / **1.56** | 0.31 / 0.89 | 0.65 / 1.32 |
| Over 0.5 m/s2 apart | 2.2 -> 12.4 s | 1.7 -> 7.3 s | 4.8 -> 7.0 s |
| More gas than the small model, largest | 0.30 -> 0.68 | 0.30 -> 0.44 | 0.30 -> 0.79 |
| The small model brakes harder, of the time moving | 18 % | 14 % | 23 % |

All differences over 1 m/s2 were at 7 to 14 mph; the largest one was at 10 mph, where the small model wanted a sharp turn (radius 12 m) and the big one went straight. The truck followed the rules of its day, so
the replay cannot say what it would have done after such a moment. What is left of the changes comes from late answers and the link.

### Slow turns (jlhandover2pnw)

Which model is right when they are apart? All recorded Impala drives (19 drives, 12-26 to 12-28, 5 to 20 mph, only moments where the driver steered: hand on the wheel or openpilot's steering off). Curvature driven 0.4 s
after the frame, which is where both models fit best:

| The two are apart by | Curves (radius under 83 m) | Big nearer in | Mean error big / small, m/s2 |
|---|---|---|---|
| 0.5 to 1.0 | 52 | **48** | 0.18 / 0.58 (5 to 11 mph), 0.34 / 0.78 (11 to 20 mph) |
| over 1.0 | 7 | 7 | 0.21 / 0.91, 0.24 / 1.51 |
| 0.5 to 1.0, nearly straight | 5 | 5 | 0.33 / 0.88 |

- **It does not turn too wide in slow turns:** it is 0.08 to 0.10 m/s2 wider than the driver, the small model 0.16 to 0.22.
- Where it was wrong, it mostly wanted **more** curvature than the driver, in parking turns at 5 to 9 mph with the wheel far over.
- **Limits:** the driver, not a map, is the measure. Every 4th frame only. One driver, one truck. Only 2 such moments from 20 to 25 mph.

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
- The other way round: when the small model says "stop", the car stays, whatever the big one says. When the big model goes by itself, its own gas is used in full.
- It is no change and no loss. `reason` is "start by the small model" with `big` true, the "JL" mark is dark green, and the Status line says that the big model only steers.

### Lane changes

- comma (`8acf04083f`), BluePilot `bp-dev` (`e689f92af1`) and zoompilot (`10c075371`) give the desire to the model that drives and keep it for the whole lane change. Ours gets it too: `desire_pulse`
  goes with each frame to `jetlink_shadowd`, from the one `DesireHelper` in modeld. Since 2027-01-01 it reads the lane change probability and the road edges of the model that drives, so that model says when its lane change is over.
- **Known limit 1:** when `DesireHelper` drops the desire for only one frame between two lane changes to the same side, and `jetlink_shadowd` misses exactly that frame, the big model does not see the second one and
  stays in its lane. Before 2027-01-01 the small model took over then. Signal again.
- **Known limit 2:** when 10 or more frames in a row are missed in a lane change, the big model's history starts again, and a desire that is still on gives no new pulse. It cannot drive for the next 5 s (history), so the small model ends that lane change.
- **modeld waits on the way back too.** While nobody waited, `modelV2` went out some ms earlier and more answers were late.

### When it drives

- After 2 s of new good answers, with the fade. openpilot may be engaged or off. It may be far from the small model then: the fade takes as long as 3 m/s3 needs.
- Also while a turn signal is on and in lane changes.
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
- An error in the choice gives the small model's values back at that same frame, without a fade. `clip_curvature` in `controlsd` limits that step to 5 m/s3.

### Who reads it

| Reader | Effect |
|---|---|
| `controlsd` (curvature), `longitudinal_planner` (acceleration, stop) | what drives, then lane centering and all car limits as always. Without experimental mode the planner does not take the acceleration. With the truck's own cruise control (no Alpha Long) openpilot sends no acceleration at all: then the big model only steers |
| `selfdrived` | the steering limit alert compares with the published value, which is right |
| Ford steering | the action and the near path of the model that drives, both with the fade |
| lane centering, lane departure warning, road edges, sharp turn alert, lane change | the model that drives, lanes and path of the same one. A jump of the lanes at a change is limited by lane centering's own filter and rate limit |
| VTSC, CES, ICBM, the curve speed of the other cars (`CurveSpeed`) | **both models, the slower speed counts.** The small model's path comes beside the big `modelV2` in `customReserved6` (`CURVEBIG3PNW.md`) |
| auto start, near stop | both models must see the way open, or the stop behind the car. In a start by the small model only its own path |
| modeld itself | its smoothing goes on with the small model's own action, so the small model stays as if it drove. Only `lagd` sees what really drove, as with any model |
| `radard` (leads) | the model that drives. At a change both lead probability filters start at 0, so the new model's own probability counts at once: a car that only the other model saw does not stay for some frames at a wrong place |
| planner (MPC), collision warning, steady following, near stop | **the leads of both models**, the nearest obstacle counts. `hardBrakePredicted`: **either model** |
| driver monitoring | its own model and camera, as before. The policy reads `brakeDisengageProbs` of `modelV2`, so now of the model that drives, as at comma |
| confidence ball | the value of `modelV2.meta`, so of the model that drives. While the JL mark is bright green it is bigger, 30 px and not 24 |
| Set Speed Assist | jlball2pnw: its confidence is that of the model whose speed is in this `modelV2` (the small model's comes in `customReserved6.smallConfidence` then; same frame number; `src` and the count `miss` in the `ssa` log). Up to 3 frames in a row without that message use the lowest of all known values (small model, last value of the big one, value in the newest message), because nobody knows then who drives; after that, or when a value of the big model that counts is not a number from 0 to 1: no lift. After a change it starts from the lower of the two values. In a start by the small model the small model counts |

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

**Limits of this measurement:**

- The big model's `orientationRate` and lane lines are not in the data. Its path rate was calculated from its logged positions (every 4th answer) as a difference to the small model's.
  On the small model this calculation is wrong by 0.013 m/s2 (50 %) and 0.76 (99 %). Lane centering got the big model's path but the small model's lane lines.
- Two thirds of the logged answers have no small model path beside them (the recorded files are damaged).
- The car followed the small model, and the models never differed by more than 0.21 m/s2 while openpilot steered.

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

### What the small model's leads cost

The recordings have no leads of the big model, so this is an upper limit: 67.9 min of moving truck (12-27, 12-31, 01-01) with answers of both. Counted: the small model's lead needs more than that braking, while the big model
neither brakes (over -0.3 m/s2) nor stops. The big model may see the same car, so the true number is lower.

| Braking that the lead needs | Seconds | Share | Events | of these without a car in Ford's own camera |
|---|---|---|---|---|
| over 0.5 m/s2 | 34 | 0.8 % | 34 | 30 |
| over 1 m/s2 | 19 | 0.5 % | 23 | 20 |
| over 2 m/s2 | 17 | 0.4 % | 16 | 14 |

About 17 of the 23 events were under 8 m/s, most with a probability just over 0.5 and a car at 6 to 11 m; no event was over 13 m/s. Ford's object is often missing for a real car too, so "without" is not "false".

### First road test

Nothing heavy runs on the laptop. Quiet roads that the driver knows, daylight, dry, hands on the wheel, under 45 mph, about 15 minutes. A second person watches the mark. First with openpilot off, so that the mark
and the log can be checked, then engaged. Do not pull the cable while driving.

**Stop the test and switch `DisableJetlink` ON** when: the truck pulls to one side or moves within the lane at a change; it brakes without a reason or brakes late; the sign comes more
than once in 5 minutes; any openpilot alert that is not normal; in a lane change it pulls back to the old lane.

### Still open

- Every number on the comma. In Park the processor has less to do than on the road: look at `waitMs` in the log of a drive too.
- MADS alone, on the real loop.
- Under 0.3 m/s with openpilot engaged the big model repeats its own last curvature. Nothing compares it with the small model's any more.
- Values that are wrong but inside the plain limits pass, see [How they decide together](#how-they-decide-together-bigdrive3pnw).
- `jetlink_shadowd` takes the real-time priority away from Jetlink's USB reader, made for a shadow. Now a late answer matters.
- The computer's heat, power and bursts.
