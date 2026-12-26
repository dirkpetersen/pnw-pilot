---
updated: 2026-12-25
status: branch jlswitch2pnw (dry run) and jlswitch2pnw-drive (the big model drives), never run on a comma
---

# jlswitch2pnw: the change between the big and the small model

Toggle "Jetlink: Practice the Switch (Test)", param `JetlinkSwitchTest`, default OFF, Lightning only. It works only with `Jetlink` ON
([JETLINK2PNW.md](JETLINK2PNW.md)), and it can be switched only in Park, like that one.

**With this toggle it is a dry run.** The switch runs in modeld at every frame and logs which model would drive and what it would publish. The small
model on the comma drives, always. The content of `modelV2` is never changed, but it can come later: the wait for the big model's answer is the same as in the driving mode
(until 46 ms after the camera at the latest, else about 40).

A second toggle, "Jetlink: Big Model Drives (Test)" (`JetlinkDrive`), uses the same code and really lets the big model drive: see
[The big model drives](#the-big-model-drives). With both ON the big model drives, and no practice faults are made.

## How it works

1. The small model runs on every frame, first, and its history stays warm.
2. When everything for `modelV2` is ready, modeld waits for the big model's answer (`customReserved15`) to **this** frame, at most until 46 ms after the camera's end of
   frame. It sleeps in steps of 0.5 ms, because driver monitoring uses the same core. It waits only when the big model drives or is ready to, and not when the wait is known to be
   useless: frame not handed over early, turn signal, link lost, practice fault.
3. An answer that is late: the last one is used again, for up to 4 frames in a row. The 5th in a row is a loss, and so are more than 20 of them in 10 s, or one in the
   first 20 frames after a change to the big model. These are Jetlink's own rules and numbers (see [Where the rules come from](#where-the-rules-come-from)). Ours on top: a held answer is
   held against the small model's values of the **current** frame like any other, so an old answer cannot steer away or let go of the brake.
4. The big model starts to drive with a good answer to the current frame, after 40 good ones without a gap (2 s): finite, inside plain limits, with a history of 100 frames.
   On that way nobody waits, so an answer that came within the 46 ms counts also when it was after `modelV2`. Else the small model drives, at this same frame.
5. Only the curvature, the acceleration and `shouldStop` are chosen. Lanes, leads, path and lane change stay with the small model.
6. After 5 changes back to the small model within 5 minutes (practice faults do not count) the small model stays for 10 minutes.

| Limit (`switch.py`) | Value | Why |
|---|---|---|
| lateral acceleration, curvature | 6 m/s2, 0.2 1/m | the largest that openpilot's own limits allow |
| acceleration | -10 to +3 m/s2 | only garbage. If a real emergency stop were refused, the change could let go of the brake |
| fade of the curvature | 0.5 s, longer when it would pass 3 m/s3 (3 m/s2 takes 1 s) | only the difference of the two models at the same frame fades. The new model's own steps pass at once |
| fade of the acceleration | the same, 3 m/s3 | extra braking of the big model fades in and out. **Braking of the small model is never late.** What is left of the big one's is not added to it: no harder than the harder of the two. `shouldStop` is always the new source's |

The rails, the lane change rule and "too far" (see [The big model drives](#the-big-model-drives)) work in the dry run too, so its log shows them.
Any error, or 20 frames in one minute where the choice takes over 2 ms, ends the switch for the drive with one line in the log. The shadow and modeld go on.

The wait ends later than 47 ms after the camera more than 5 times in a minute: no more waiting in this drive, with a line in the log.

## Where the rules come from

Read on 2026-12-25 after a fetch:

| Part | From | What |
|---|---|---|
| wait for the answer, one model for a whole frame, small model on any error | `commaai/openpilot` master `8acf04083f`, `selfdrive/modeld/modeld.py`, `run()` and the publish part | used, with the differences below |
| wait until 46 ms, hold the last answer, 5 in a row, 20 in 10 s, 20 frames of proof | Jetlink, `jetlink/openpilot/model_state.py` (`HOLD_FRAME` to `PROVING_FRAMES`, `_note_hold()`), our pin `c4261f1`; zoompilot and BluePilot have the same code | used as it is |

Where we differ from comma, and why:

- 46 ms instead of up to 3 s: our small model has its answer already, so a longer wait only makes `modelV2` late.
- No soft disable and no frame without `modelV2` at a change: comma's small model starts cold, ours is warm.
- `cameraOdometry` and the leads always come from the small model: calibration and the collision warning must not change their source while driving.
- Limits around the small model and a fade: the two models run side by side here, so a wrong answer can be seen. comma has nothing to compare with.

With the late copy (the frame goes out after the small model) no answer is ever there for its own frame, so the big model never drives. **The early hand-over is needed.**

## The early hand-over

`early.py`, only with one of the two toggles. modeld starts the warp and the small model on the graphics chip and then waits about 20 ms. In that wait, the frame is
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

## Practice faults

Only in the dry run. About once a minute `jetlink_shadowd` makes one fault, in turn: answers held back for 0.1, 0.5 and 3 s, one not finite, one out of limits. The one of 0.1 s
is bridged by the last answer: no change, only `heldByAge` and the gap in the log show it. The computer still
calculates, so its history stays full. Each is marked in `practice`, for its planned time only: when the answers are not back 0.4 s after it, the fault is
real and counts. Do not touch the cable while driving.

## The sign and the tone

A black box with a flashing orange border (1.5 Hz, 4 s): "PRACTICE: BIG MODEL LOST / Small model drives as always". One short falling two-tone with it. Orange and
not red: the driver need not do anything. With the driving mode it says "BIG MODEL LOST / Small model drives", also when the big model refuses before it
ever drove; the reason is in the Status line of "Big Model Drives".

- When: more than 0.5 s in all without a usable answer after the big model "drove", or the big model is out for 6 s, whatever the reason, or 1 s on a rail (also when it is out already), or giving up. A shorter
  outage is only logged. One that began with a practice fault stays practice until the big model is back. But when more than 0.5 s is missing
  outside the fault's own time, or the big model is out for 6 s after it, it is told as a real one, also when the practice sign was shown before.
- How often: practice faults once in 5 minutes, a real loss once in 30 s; one that comes sooner is told when it still lasts then. The big model's return is told by nothing.
- Order: an openpilot alert, then the speed-limit warning and the police, then this sign, then the price box. A covered sign waits up to 15 s; one that
  was never shown is in the log. Nothing of it is on the screen later than 19 s after the loss.
- The tone is silent while an openpilot sound plays, and an openpilot sound ends it. It is as loud as openpilot's own sounds. Any fault in it is logged once and ends the tone only.
- modeld writes `/dev/shm/pnw_jetlink_lost` (rule: `Loss` in `switch.py`); the screen (`jetlink_lost.py`) and `soundd` read it 5 times a second. Toggle OFF: no file.

## The log

`customReserved8`, from modeld, at each change and else at 5 Hz (fields: `cereal/custom.capnp`). It is its own message, because `customReserved15` comes from
`jetlink_shadowd` and msgq allows one sender for each message. With the toggle ON, `customReserved15` comes at 20 Hz instead of 5; the path is still in every 4th one.

| Look at | For |
|---|---|
| `big`, `reason`, `practice` | who would drive, and why |
| `jumpLatAccel` / `fadedLatAccel`, `jumpAccel` / `fadedAccel` | the step at a change, without and with the fade |
| `sinceGoodMs` | last new good answer to the change: 50 ms, or 250 when answers did not come |
| `switchMs` | time the choice takes from modeld. 41 us (median), 184 us (99 %) on the laptop; on the comma to measure |
| `waitMs` | the part of it before `modelV2`, without the wait for the answer |
| `answerWaitMs`, `waitEndMs`, `waits` | the wait for the answer, the longest since the message before; its latest end after the camera's end of frame; false: it ended too late too often |
| `reused`, `heldByAge` | how many frames used the last answer again, and how old it was: 1, 2, 3 or 4 frames |
| `gapFrames`, `gapOpen`, `gapReason` | every gap in the answers: length and cause (frame not handed over early, answer late, link) |
| `droveWithoutPause` | dry run: as `drove`, but nothing ever gives up. The difference is what the 10 minute pause costs |
| `submitMs`, `warpMs`, `handedMs`, `earlyMissed` | the early hand-over |
| `drives`, `drove`, `held` | was the result published; one bit for each of the last 32 frames: the big model; the rail that held it |

The "JL" mark is filled only while the big model really drives. The dry run does not change it. `customReserved15` is sent before modeld chooses, so it cannot
say who drove. Every `customReserved8` is also in the qlog, and `drove` names the source of every frame between two of them.

## Replay of the drive of 2026-12-25

15 minutes in the city. `python -m openpilot.system.jetlink_pnw.tests.replay_switch <extract.z> --same-frame W [--never-give-up]`; W: the warp is ready W ms after the camera's end
of frame. Only every 4th answer is in the data, so the values between are a straight line and the times of the early way are taken from the late one: **an estimate.** Turn
signals are not in it. For 25 % of the drive the link was lost.

| Warp ready at | Big model drives | without the 10 minute pause | Real losses, without the pause | of them: 5th late answer or link, late in the first 20 frames, too far | Held frames, age 1 / 2 / 3 / 4 |
|---|---|---|---|---|---|
| late copy | 0 % | 0 % | 0 | | |
| 15 ms | 25.5 % | 64.5 % | 9 | 6, 3, 0 | 190 / 1 / 1 / 1 |
| 12 ms | 24.7 % | 67.3 % | 9 | 3, 2, 4 | 47 / 4 / 2 / 2 |
| 8 ms | 28.6 % | 71.2 % | 8 | 4, 0, 4 | 17 / 4 / 2 / 2 |

- **The 10 minute pause costs more than half of the time.** The 5th loss comes about 3 minutes after the start of the drive in all three cases.
- The largest step at a change, without / with the fade: 0.56 / 0.11 m/s2 to the side, 0.51 / 0.31 m/s2 of acceleration.
- The wait: 0 to 1.8 ms (median), 1.6 to 6 ms (99 %), 7.6 ms at most.
- Braking later than the model's that drives: 1 to 5 frames, each while the big model's extra braking fades in. The small model's braking is never late.

The four "too far" losses, all on the acceleration rail, against what the truck did 0.5 s later:

| At | Speed | Who drove | Small model | Big model | Truck | Nearer |
|---|---|---|---|---|---|---|
| 29 s | 26 mph | openpilot | -0.12 m/s2 | +0.44 | -0.09 | small, by 0.3 |
| 89 s | 16 mph | the driver, in a turn | to the side -1.18, acceleration +0.69 | -2.01, +1.00 | -0.83, +0.13 | small, by 0.8 to the side and 0.3 |
| 701 s | 31 mph | openpilot | +0.01 | +0.55 | +0.41 | big, by 0.1 |
| 712 s | 33 mph | openpilot | -0.10 | +0.35 | -0.10 | small, by 0.1 |

Where openpilot drove, the truck followed the small model and the car in front, so this is no proof that the small model was right.

## Parked, before the road

1. Computer connected as in JETLINK2PNW.md, both toggles ON, truck on, in Park. The row must say "the big model runs".
2. Run `python3 -m openpilot.system.jetlink_pnw.measure_early` (openpilot's Python and `PYTHONPATH`; 4 minutes). It turns the early way off and on every 30 s, and ends with FAIL when
   modeld gives the early way up, when one of the three messages stops, or when there is no data. A killed script leaves nothing: its file is valid for 2 s only.

| Pass | Limit |
|---|---|
| `modelExecutionTime`, 99 %, early against late | not more than 0.5 ms higher |
| driver monitoring execution, 99 % | not more than 2.5 ms higher, and under 40 ms |
| warp seen ready, 99 % | under 22 ms; under 7 ms for "same frame" at 99 % |
| small model started | a few ms: it says that the start does not wait |
| the choice, its part before `modelV2`, 99 % | under 1 ms, else the script ends with FAIL |
| end of the wait for the answer, 99 % | under 47 ms after the camera's end of frame. The script fails when modeld stops waiting |
| answer there for the same frame, EARLY blocks | over 90 %. Under that, look at the warp's time first |

If one fails, do not drive with this toggle ON.

## On the road

Same rules as the first shadow drive. 30 minutes, known road, daylight. Nothing about the truck may feel different.

| Pass | Limit |
|---|---|
| `modelV2`: gaps, 99 % of the time after the camera, `commIssue` | as in a drive with the toggle OFF |
| each practice fault has a change with the same `practice` text (0.5 s and longer) | all |
| `sinceGoodMs` | under 260 ms |
| `waitEndMs` | under 47 ms, `waits` stays true |
| `fadedLatAccel`; `fadedAccel` upwards | not over 0.15 m/s2 |
| `acceleration` over the source's value | never |
| real changes back | under 1 in 30 minutes, each explained |
| log lines "jetlink switch: ... no more" | none |

## The big model drives

Toggle "Jetlink: Big Model Drives (Test)", param `JetlinkDrive`, default OFF, Lightning only, with a confirmation, only in Park with openpilot off. It needs `Jetlink`
ON: without it the row is grey, with the reason. Owner decision of 2026-12-25. Never run on a comma yet. The row has its own Status line: who drives, and why the small
model does. When the big model refuses (too slow, an error, too many changes), the JL mark is orange.

Only `desiredCurvature`, `desiredAcceleration` and `shouldStop` in `modelV2.action` (and its copy in `drivingModelData`) come from the big model. Lanes, path,
leads, lane change, the collision warning, the pose and driver monitoring stay with the small model. Panda, controls and all limits are unchanged.

### The rails

One place: `rails()` in `switch.py`, around the small model's value for the same frame.

| Rail | Value | Why |
|---|---|---|
| lateral acceleration | 0.5 m/s2 to each side; under 5 m/s the curvature room of 5 m/s | a lane change needs about 1, so a wrong answer can be corrected by hand |
| more acceleration | +0.3 m/s2 | a wrong "go" is a slow creep |
| harder braking | 1.5 m/s2 more, never under -3.5 | a wrong stop is firm, not an emergency stop |
| the small model brakes harder than -1.0, or says stop; under 5 m/s: brakes at all | the harder of the two, and stop | the big model can never take real braking away |
| `shouldStop` of the big model | counts only at 2 m/s or slower | it opens the way to -2 m/s2 past the rail. In 9,016 recorded frames the small model set it only under 0.5 m/s (3,640 frames), and it began at 0.29 m/s or slower. Its braking inside the rails stays |

On a rail the value is held and `held` says it. On a rail for more than 1 s at 5 m/s or faster: "too far", the small model drives, it counts as a loss, sign and tone.
Slower than that the rail only holds. But the big model never takes over while a rail holds it, at any speed: 2 s of answers inside all rails come first. The fade cannot leave the lateral rail either.

### When it drives

- After 2 s of new good answers inside the rails, with the fade. openpilot may be engaged or off.
- Never while a turn signal is on (hazard lights too), in a lane change, or when `carState` is missing. The small model drives for that time; that is no loss and no
  sign. After it the 2 s of good answers start from zero.
- When the small model gives a bad frame (not finite), modeld sends its last output again for 21 frames, as always. The big model is out from the first of them, nothing is
  handed over early, and the loss is told after 0.5 s. It comes back when the small model's history is full (36 good frames), plus the 2 s.
- 5 real changes back within 5 minutes: it gives up, the small model drives. After 10 minutes it may try again, at most twice in a drive, after 2 s of good
  answers and never in a turn (over 1.0 m/s2 to the side, or a radius under 100 m) or a lane change. Then the 5 changes count from zero.
- Its return makes no tone and no sign: only the JL mark is filled again.
- Steering and speed change together, always.
- The choice itself takes time before `modelV2`, besides the wait. More than 5 frames in one minute with over 1 ms of it: the small model drives for the rest of the drive, with one line in the log
  ("it takes too long"). It is counted from modeld's start, before the big model may drive, so a comma that is too slow refuses by itself.
  Nothing is logged and no file is written before `modelV2` is out.
- `/dev/shm/pnw_jetlink_drives` goes away at the change itself, is written once a second, and is not believed after 1.5 s: when modeld dies, the mark is wrong for 1.5 s at most.
  The mark and the sign look 5 times a second.
- An error in the choice gives the small model's action back at that same frame, without a fade. The rails limit that step.

### Who reads the action

| Reader | Effect |
|---|---|
| `controlsd` (curvature), `longitudinal_planner` (acceleration, stop) | what drives, then lane centering and all car limits as always. Without experimental mode the planner does not take the acceleration. With the truck's own cruise control (no Alpha Long) openpilot sends no acceleration at all: then the big model only steers |
| `selfdrived` | the steering limit alert compares with the published value, which is right |
| CES, set speed logic | read `shouldStop` |
| modeld itself | its smoothing goes on with the small model's own action, so the small model stays as if it drove. Only `lagd` sees what really drove, as with any model |
| collision warning, leads | the small model's, always. No restart of it is needed |

### How much of its steering arrives

The Ford angle steering makes the command from the action **and** from the path of `modelV2` (`orientationRate`), half each. The path stays the small model's. So of
the big model's difference in steering **about half arrives** (0.50). Measured with the real lane centering, `clip_curvature` and `LateralAngleExt` on the drive of 2026-12-25,
small action against switched action, 20 Hz, only where the truck was really steered (2,569 frames; warp at 8 ms, before the rule for held answers, which changes little here):

| | 50 % | 99 % | largest |
|---|---|---|---|
| difference of the action, m/s2 | 0.034 | 0.081 | 0.211 |
| difference of the path angle, rad | 0.0015 | 0.0087 | 0.0119 |
| the same as lateral acceleration (path angle x speed), m/s2 | 0.017 | 0.042 | 0.074 |
| step of the path angle in 50 ms, 0.25 s around a change, small / switched, rad | 0.0002 / 0.0002 | 0.0012 / 0.0017 | 0.0012 / 0.0021 |

The steering extension asks "is the curve getting tighter ahead?" by comparing the path with the action. The answer differs in 25 % of these frames, and flips less often with the big
model (147 times against 288). This does not make a step larger than the small model's own largest one (0.050 against 0.089 m/s2 in 50 ms).
**Limits of this measurement:** the car in the data followed the small model, and the models never differed by more than 0.21 m/s2 while openpilot steered, so the rail of 0.5 was not tested.
With steering assumed ON also where the driver steered, one difference was 0.59 m/s2, for 0.3 s at 12 mph: the extension's short release of the steering
came with the small model's action and not with the big one's. Without those moments the largest was 0.27.

### Before the first road test

1. All limits of "Parked, before the road" passed, and one dry run on the road with the table above passed.
2. The time before `modelV2`: in Park, openpilot off, `JetlinkDrive` ON, computer answering, run `measure_early` again (as in "Parked, before the road"). The line
   "... its part before modelV2" must stay under 1 ms at 99 %, `modelV2 stamp after the camera's end of frame` must not be over 47 ms at 99 %, and
   the log must have no "it takes too long". The script and the driving mode use the same number (`CHOOSE_S`). It is wall time from modeld itself, so waiting
   for the core counts too.
3. Still in Park: the JL mark must become filled about 7 s after the first answers.
4. Pull the cable. The mark must not be filled any more, the sign "BIG MODEL LOST" and the tone must come within 1 s. `customReserved8`: `big` false at the 5th
   frame after the last answer, `reason` "no answer in time" or "link lost". No `commIssue`, no gap in `modelV2`.
5. Plug it in again only as JETLINK2PNW.md says. The mark is filled again after about 7 s.
6. Do 4 and 5 with MADS on too (in Park it stays off: then this is open, say so).

### First road test

Quiet roads that the driver knows, daylight, dry, hands on the wheel, under 45 mph, about 15 minutes. A second person watches the mark. First with openpilot off, so that the mark
and the log can be checked, then engaged. Do not pull the cable while driving.

**Stop the test and switch the toggle OFF** when: the truck pulls to one side or moves within the lane at a change; it brakes without a reason or brakes late; the sign comes more
than once in 5 minutes; any openpilot alert that is not normal; the mark is filled in a lane change.

### Still open

- Every number on the comma. In Park the processor has less to do than on the road: look at `waitMs` in the log of the first dry run too.
- MADS alone, on the real loop.
- Under 0.3 m/s the big model repeats its own last curvature, not the wheel's. The rail holds it within 0.02 1/m of the small model's.
- Values that are wrong but inside the rails pass.
- Whether the big model's own path should go into the steering too, not only its action: half of its steering is lost now.
- With `JetlinkDrive` left ON and `Jetlink` OFF, switching `Jetlink` ON lets the big model drive again without a new confirmation.
- `jetlink_shadowd` takes the real-time priority away from Jetlink's USB reader, made for a shadow. Now a late answer matters.
- The computer's heat, power and bursts.
