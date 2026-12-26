---
updated: 2026-12-25
status: branch jlswitch2pnw, not pushed, never run on a comma
---

# jlswitch2pnw: practice the change between the big and the small model

Toggle "Jetlink: Practice the Switch (Test)", param `JetlinkSwitchTest`, default OFF, Lightning only. It works only with `Jetlink` ON
([JETLINK2PNW.md](JETLINK2PNW.md)), and it can be switched only in Park, like that one.

**It is a dry run.** The switch runs in modeld at every frame and logs which model would drive and what it would publish. The small model on
the comma drives, always. The switch runs after modeld has published, and nothing goes back to modeld.

## How it works

1. The small model runs on every frame, first, and its history stays warm. modeld never waits for an answer of the big model.
2. After it has published, modeld reads once, without waiting, the newest answer of the big model (`customReserved15`). An answer that comes later is late.
3. The big model "drives" when its answer is for this camera frame or the one before it, made less than 0.1 s ago, finite, inside plain limits, with
   a history of 100 frames, and after 40 new good answers (2 s). Else the small model, at this same frame.
   An answer counts once. It may be used for a second frame when no new one is there (`newAnswer`, `reused` in the log), but such a frame takes 2 off the 40:
   with every second answer missing the big model never starts, and one that drives is out after 4 s.
4. Only the curvature, the acceleration and `shouldStop` are chosen. Lanes, leads, path and lane change stay with the small model.
5. After 5 changes back to the small model within 5 minutes (practice faults do not count) the small model stays until modeld starts again.

| Limit (`switch.py`) | Value | Why |
|---|---|---|
| lateral acceleration, curvature | 6 m/s2, 0.2 1/m | the largest that openpilot's own limits allow |
| acceleration | -10 to +3 m/s2 | only garbage. If a real emergency stop were refused, the change could let go of the brake |
| fade of the curvature | 0.5 s, longer when it would pass 3 m/s3 (3 m/s2 takes 1 s) | the difference fades; the new source's own steering is not held back |
| fade of the acceleration | up by 3 m/s3 at most | **down at once**: the output is never above the new source, at any frame. `shouldStop` is always the new source's |

Any error, or 20 frames where the choice takes over 2 ms, ends the test for the drive with one line in the log. The shadow and modeld go on.

## Same frame, or the frame before?

Today the frame is copied after the small model, so the big answer is always for the frame before. Numbers from the drive of 2026-12-25 (city, 17,960 frames):

| | Same frame | Frame before |
|---|---|---|
| In time when modeld publishes (40.0 ms median, 42.4 ms 99 %) | depends on when the warp is ready, **not measured**: at 5 ms 99.7 %, 8 ms 98 %, 10 ms 95 %, 12 ms 84 %, 15 ms 8 % (calculated) | 99.97 % of the answers, 23 ms to spare (median) (calculated) |
| Age | as the small model | 50 ms more: 1.6 m at 70 mph |
| Error when a curve starts, lateral acceleration rising by 1 / 3 / 5 m/s3 | 0 | 0.05 / 0.15 / 0.25 m/s2 for that moment |
| Small model against itself one frame before, over 3 m/s | 0 | 0.007 (median), 0.11 (99 %), 0.49 m/s2 (max) |

In a steady curve the age costs nothing. A truck that turns in 50 ms late to a 3 m/s2 curve moves sideways about 0.15 m/s slower, 15 cm in 1 s if nothing corrects it.
Telling the big model the longer time (`action_t` + 50 ms) would take most of it away; that is not built.

**The switch takes both ages.** The log says which one it had (`answerAge`).

## The early hand-over

`early.py`, only with this toggle. modeld starts the warp and the small model on the graphics chip and then waits about 20 ms. In that wait, the frame is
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

About once a minute `jetlink_shadowd` makes one fault, in turn: answers held back for 0.1, 0.5 and 3 s, one not finite, one out of limits. The computer still
calculates, so its history stays full. Each is marked in `practice`, for its planned time only: when the answers are not back 0.4 s after it, the fault is
real and counts. Do not touch the cable while driving.

## The sign and the tone

A black box with a flashing orange border (1.5 Hz, 4 s): "PRACTICE: BIG MODEL LOST / Small model drives as always". One short falling two-tone with it. Orange and
not red: the driver need not do anything.

- When: more than 0.5 s in all without a usable answer after the big model "drove", or the big model is out for 6 s, whatever the reason, or giving up. A shorter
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
| `sinceGoodMs` | last new good answer to the change: 50 ms, or 100 when that answer was used for a second frame |
| `switchMs` | time the choice takes from modeld. 41 us (median), 184 us (99 %) on the laptop; on the comma to measure |
| `submitMs`, `warpMs`, `handedMs`, `earlyMissed` | the early hand-over |

The "JL" mark does not change: it says nothing about who would drive.

## Replay of the drive of 2026-12-25

`system/jetlink_pnw/tests/replay_switch.py <extract.z>`. Only every 4th answer is in the data, so the values between are a straight line, and which frames of a gap
were skipped comes from their times. The round trip of the early way is taken from the late one.

| | Late copy | Late copy, never give up | Early, warp at 15 ms | the same with practice faults |
|---|---|---|---|---|
| changes back to small, real | 5, then gave up after about 2 min | 47 | 3 | 3 and 9 practice |
| largest lateral step at a change, m/s2, without / with fade | 0.21 / 0.02 | 0.30 / 0.03 | 0.08 / 0.01 | 0.13 / 0.01 |
| largest acceleration step, m/s2, without / with fade | 0.47 / 0.47 (down) | 0.47 / 0.47 (down) | 0.58 / 0.40 (down) | 0.58 / 0.40 (down) |
| frames with braking or `shouldStop` later than the source | 0 | 0 | 0 | 0 |

A step up is never over 0.15 m/s2. The steps down are more braking, which is not faded on purpose. With the late copy the skipped frames make the switch useless: the early way is needed.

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
| the choice, longest | under 1 ms |

If one fails, do not drive with this toggle ON.

## On the road

Same rules as the first shadow drive. 30 minutes, known road, daylight. Nothing about the truck may feel different.

| Pass | Limit |
|---|---|
| `modelV2`: gaps, 99 % of the time after the camera, `commIssue` | as in a drive with the toggle OFF |
| each practice fault has a change with the same `practice` text (0.1 s and longer) | all |
| `sinceGoodMs` | under 110 ms |
| `fadedLatAccel`; `fadedAccel` upwards | not over 0.15 m/s2 |
| `acceleration` over the source's value | never |
| real changes back | under 1 in 30 minutes, each explained |
| log lines "jetlink switch test: ... no more" | none |

## Before the big model may drive

1. **The driving code itself.** The choice must move before `fill_model_msg()` in modeld and its `action` must be used; every rule here is tested only as a log.
   Its time then counts before `modelV2`.
2. **The numbers above on the comma**, parked and on the road; the skipped frames under 0.2 %.
3. The five open findings of the refused version. A small model that is always warm removes their causes; each needs its own test in a version that drives:

   | Finding | Here |
   |---|---|
   | MADS alone stopped steering without warning | the small answer goes out at the same frame. To test with MADS on the real loop |
   | the "lost" alert hid others | there is no openpilot alert |
   | old answers published as valid | an answer serves its own frame and the next, never a third |
   | one change counted twice | counted once, tested |
   | `commIssue` at each change | no invalid frame, tested on modeld's loop |
4. **No change to the big model** in a curve, while braking, or in a lane change (proposal of the study of 2026-12-25). Here the dry run does it at any time.
5. **At standstill.** Below 0.3 m/s the big model repeats its own last curvature, not the wheel's. And a change from "stop" to "go" lets go of the stop at once.
6. The collision warning counts over 5 frames: start it again at a change. The rest of the message (path, leads, lanes) is the small model's, so the planner sees both.
7. **Values that are wrong but plausible** pass every check here. A fence around the small model's values is a decision for the owner.
8. The stages 0 to 5 of the study, the computer's bursts, heat and power, and the owner's decision.
