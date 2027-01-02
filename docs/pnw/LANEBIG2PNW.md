---
updated: 2026-12-28
status: the Lightning's own values and the tuning file per car are in use. The new error for the big model is NOT in use (review findings)
---

# lanebig2pnw: lane centering when the big model steers

**Owner, 2026-12-27, highway with the big model (Impala):** the truck drives on the rumble strip at the left in left curves and hugs the right line in right curves.

## Not in use: the new error for the big model (2026-12-28)

**Since 2027-01-01 (`bigdrive3pnw`) it is not needed:** lane lines and path in `modelV2` are both of the model that steers, so cause 2 below is gone.

`controlsd` does not pass `other_model`, so lane centering uses the same error for both models, as before: the path of the small model against the lane centre.
Only the values and the file per car are new. The code and its unit tests stay in `lane_centering.py`. The review before the push found, and none of it is fixed:

1. **It can pull the truck to the side at merges and exits.** The new error uses the lines at 0, 10 and 20 m, but the lane width is checked only one look-ahead away. A lane that
   gets wider or narrower beside the truck reads as a course error. Calculated examples at 67 mph: 0.41 m/s2 to the left after a merge, 0.52 m/s2 to the right at an exit, where the old error
   gives 0. Fix: check the width at 0, 10 and 20 m too, and reject a width that changes fast.
2. **The damper can go off** (finding 3). `e2e_authority` works only while the small model is sure of its path (`position.yStd`), also when that path is not used. Fix: do not ask for it then.
3. **"The big model steers" can stay true too long** (finding 4), when the frame numbers do not match. Fix: false when they are more than one frame apart, and log it.

To use it again: fix these three, then bring back the `customReserved6` part of `controlsd.py` from commit 08169614d8. `test_who_reads_the_source` (jetlink_pnw) must then name `controlsd.py`.

## Cause

1. **The model's veto was strongest where the truck was farthest from the centre.** `e2e_authority` 1.0 takes the error out from 0.15 m on, and fully at 0.50 m. So the
   largest error that got through was 0.126 m, a correction of about 0.08 m/s2. In a 20 s long right curve at 58 mph the truck stood 0.7 to 0.8 m right of the centre and
   lane centering did nothing (`lcErr` = -0.0, a cancelled error).
2. **It looked at the wrong model** (until 2027-01-01). `modelV2.position` and the lane lines were the small model's, also while the big model steered. So the error did not
   say where the truck really goes.
3. **Narrow lines switched it off.** The small model reads this truck's highway lanes as 2.5 to 2.9 m (10 to 90 %, 2026-12-27) and 2.97 to 3.28 m (older drives). The limit was 2.6 m.
   A usual US highway lane is 3.66 m, so the model probably reads too narrow in the truck. The real width of these roads is not known to us, and there is no comparison with the Tesla.

The small model also cuts curves: 0.34 m right of the centre in right curves, 0.40 m left in left curves (median, 82 minutes with good lines, October).

## Change

- **The Lightning's own built-in values** (`PnwVehicle.lane_centering_tuning`): `e2e_authority` 0.5, `min_lane_width` 2.3, `max_raw_correction` 0.0025,
  `authority_ramp_start` / `full` 16 / 20 m/s. Every other car keeps `DEFAULT_TUNING`. Below 36 mph the model alone decides, so that it stays free to go around
  parked cars and cyclists; the small trim that was there before is gone too. The hard limits (`_CLAMPS`) are unchanged.
- **A tuning file still wins**, key by key. The Lightning reads `/data/pnw/lanecenter_tuning.lightning.json`, every other car `/data/pnw/lanecenter_tuning.json`, chosen by the detected car
  (`PnwVehicle.lane_centering_file`). So nobody has to change a file when the comma moves. A deleted file now goes back to the built-in values within a second. Before, the old values stayed until the
  next start. Only a missing file counts as deleted: with any other error the last good values stay, and the log has it.
- **Not in use, see above: when the big model steers** (`customReserved6.big`), the error is the truck's place in the lane plus its course against the lane, one look-ahead further. The small model's
  path does not count. When the small model steers, the error is the same as before.

## Which error is right?

23452 samples of the October drives: what each error says, against where the truck was one look-ahead later.

| Error | r | Bias in left / right curves |
|---|---|---|
| the path of the model that steers (as before) | 0.969 | -0.05 / +0.04 m |
| the arc of the commanded curvature | 0.949 | -0.08 / +0.05 m |
| **place + course** (the new error, not in use) | 0.952 | 0.00 / -0.01 m |
| place only | 0.932 | 0.00 / +0.02 m |

The path is good only for the model that steers. With the big model it was not measured, because no full highway log with the big model is here yet.

## Numbers

Simulation (real controller, 45, 58 and 75 mph, a model that pulls back weakly or hard, 24 runs per row). Right curve: the model wants 0.78 m from the centre, left curve 0.28 m.

| | Right curve, median / worst | Left curve | Past the centre after a curve, slow truck (0.95 s) | Largest swing, slow truck, right / left | Correction at most |
|---|---|---|---|---|---|
| before | 0.77 / 0.81 m | 0.18 m | 0.19 m | 1.02 / 0.71 m | 0.08 m/s2 |
| **in use:** JSON of 2026-12-27 (now built in), old error | 0.39 / 0.62 m | 0.18 m | 0.37 m | 0.78 / 0.80 m | 0.42 m/s2 |
| with the new error (not in use) | 0.36 / 0.59 m | 0.17 m | 0.30 m | 0.82 / 0.80 m | 0.52 m/s2 |
| new error with `e2e_authority` 0 (not in use) | 0.30 / 0.48 m | 0.16 m | 0.54 m | 1.05 / 1.01 m | 0.83 m/s2 |

- **On the road, JSON with the old error** (20:46 to 20:52 PT, few samples, other road pieces than before): right curves 0.77 to 0.21 m, left curves 0.21 to 0.34 m, straight 0.12 m right to 0.12 m left.
  The owner: it takes the curves very well.
- **Left curves do not get better by much.** The model's wish there is within 0.3 m, where the correction is small. All three road numbers moved about 0.1 to 0.5 m to the left together, so a part of
  0.34 m is not from the curve. If left curves still go too near the line, `"offset": 0.1` moves the aim 0.1 m to the right.
- With a slow truck the largest swing in left curves is 0.80 m, before 0.71 m (with the old and the new error).

## What is lost

Above 36 mph the model can move away less from a truck beside us. At an exit or a merge the truck can follow a line that leads away until the lane reads wider than 4.8 m or
the line is unsure. The turn signal and a lane change still switch lane centering off.

## Others (fetched 2026-12-27)

BluePilot `bp-dev` e689f92af1: `docs/jetlink/README.md` describes the same lane width effect of big models and has no fix yet; its Blendful adds the correction
inside modeld (`bluepilot/jetlink_adapter/__init__.py`, `with_blendful`), for both models. Not taken: our controller already runs after the switch between the models and has its own limits.
