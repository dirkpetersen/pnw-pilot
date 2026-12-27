---
updated: 2026-12-20          # git-derived; bump when you edit this file
status: unreviewed     # current | drifted | superseded | unreviewed
---

# SCARAB-PORT: openpilot 1.0 driving model "Scarab" in pnw-pilot

**STATUS: committed locally on `scarab2pnw`, rebased onto `2devpnw` 6ccd86dfa (AGNOS 20 + the LTE-only
modem fix). Not pushed, not built on the device, not driven.** Analysis that led to this port: `~/mnt/d/TEMP/comma/model10/REPORT.md`.

## What changed

Three commits:

1. `tinygrad_repo` pin `e6fbede15` -> `9ae5c0bd3` (the pin of openpilot 1.0, comma master `5df3948e3`).
   The 1.0 runtime needs APIs that the old pin does not have (`Tensor.export`, `Tensor.compile`,
   `lower_and_compile`, `examples/openpilot/compile_onnx.py` and `compile_warp.py`). The new pin deletes
   `examples/openpilot/compile3.py`, so the old DM build path breaks with it. That is why the pin and
   the port must ship together.
2. The modeld port, copied from 1.0 where possible:
   - `selfdrive/modeld/modeld.py`: 1.0 runtime. History (image, desire, feature queues) now lives
     inside the ONNX; the runtime swaps the `state_*` buffers after each run. Both camera frames are
     copied into one host buffer each cycle and uploaded once (lebowski used zero-copy blobs).
     Chestnut (USB GPU, big model) code removed; 1.0 forces the small model anyway.
     Names changed back to ours: `liveCalibration`, `roadCameraState`, `liveDelay`,
     `VISION_STREAM_ROAD`, `dc.fcam/ecam`. pnw hooks kept: `DesireHelper(CP)` (auto2pnw) and
     `RoadEdgeLaneChange` (roadedge2pnw). New from 1.0: modeld subscribes to `controlsState` and,
     while lateral is not active, seeds the previous curvature with `controlsState.curvature`.
   - Lateral: curvature now comes from the model's `action` head:
     `desiredCurvature = action[0,0] / max(2.5, vEgo)^2`, `desiredAcceleration = action[0,1]`.
     lebowski had no `action` output, so curvature and accel came from the plan
     (`get_curvature_from_plan` / `get_accel_from_plan`). That code path stays as a fallback for a model
     without an `action` head.
   - `selfdrive/modeld/dmonitoringmodeld.py`: 1.0 loader (pkl from `compile_onnx.py`, output buffers).
     **Our DM model `dmonitoring_model.onnx` is unchanged** (same `driverStateV2` layout incl.
     `sleepProb`). The DM policy code (`selfdrive/monitoring/*`) is not touched.
   - `selfdrive/modeld/helpers.py`, `selfdrive/modeld/SConscript`: 1.0 versions without Chestnut.
     SConscript uses `larch64` (our SConstruct's name for the comma device; 1.0 says `comma_arm64`).
   - Deleted: `compile_modeld.py`, `compile_dm_warp.py`, `get_model_metadata.py`,
     `models/big_driving_supercombo.onnx`, and the big-model exclusions in `.lfsconfig` and
     `release/release_files.py`.
   - `models/driving_supercombo.onnx`: the 1.0 model (LFS oid `586696c9...840c`, 69.7 MB).
   - New test: `selfdrive/controls/lib/tests/test_modeld_action_scarab.py` (curvature floor, shouldStop).
3. `.lfsconfig`: `lfs.url` points at pnw-pilot's own GitHub LFS (next section).

Not changed: cereal (no `modelV2.big`), `fill_model_msg.py`, `parse_model_outputs.py`, `constants.py`
(1.0 only removes unused constants), `common/file_chunker.py` (now unused, left in place).

Build outputs (in `selfdrive/modeld/models/`, git-ignored): `driving_tinygrad.pkl`,
`driving_warp_{1928x1208,1344x760}_tinygrad.pkl`, `dmonitoring_model_tinygrad.pkl`,
`dm_warp_{1928x1208,1344x760}_tinygrad.pkl`. No chunked files anymore. A missing pkl makes modeld or
dmonitoringmodeld raise `FileNotFoundError` at start (process not running alert); a failed compile
fails the scons build.

## LFS host

The 1.0 model blob (oid `586696c9...840c`) is **not** on commaai's GitLab LFS
(`gitlab.com/commaai/openpilot-lfs`): the batch API answers 404 (checked again 2026-12-20). All 249 LFS
objects this branch needs were uploaded to pnw-pilot's own GitHub LFS, so `.lfsconfig` now has
`lfs.url = https://github.com/dirkpetersen/pnw-pilot.git/info/lfs` and no GitLab `pushurl` (pushes go to the
same GitHub LFS). The GitHub workflows use `git lfs pull` with `.lfsconfig`. Until this branch the device updater
(`system/updated/updated.py`) got the LFS objects through the git-lfs smudge filter during its
`git checkout`; the smudge filter passes the whole object through git's memory, and on the 3X that ran out
of memory on the 60.9 MB lebowski model (LEBOWSKI2PNW.md). Now, as in openpilot 1.0, the updater checks out
with the smudge filter off and then runs `git lfs pull`, which writes the objects to disk directly and reads
the `.lfsconfig` of the new tree. The device runs the updater that is INSTALLED, so these updater changes
are their own commits (`updlfs2pnw:`, before the tinygrad bump) and ship FIRST, alone, on the lebowski
models: the device installs and boots them, and one full pass is watched (`UpdaterState` back to idle,
`LastUpdateException` empty, a count of "LFS check passed" lines in swaglog of at least 1). Only then is
Scarab pushed, so the update that delivers Scarab already runs on the new path. Then watch the staged
`driving_supercombo.onnx` size (69699274).

Staged-tree check (`check_lfs_files`, in `finalize_update` before the update is marked consistent): every
`filter=lfs` file of the tree (models, `third_party` libraries, sounds, assets) must have the size and
sha256 of its LFS pointer in git; a file committed as a plain blob must equal it, a symlink its target.
Files that the staged tree's `lfs.fetchexclude` matches may stay pointers (the big lebowski model; without
this, every update to a lebowski tree, a rollback included, would fail). No LFS file at all is an error.
A pointer left by a skipped or failed download fails the update loudly, and the device stays on the
installed version, instead of a build failure on the next boot. 253 files take 0.2 s on the laptop (2.4 s
with the repo on the slow Windows drive); 1 to 3 s estimated on the 3X, not measured. `finalize_update` also
resets with the smudge filter off and then runs `git lfs checkout` (local store, no download), and `git lfs
pull`/`checkout` get the LFS filter with `-c`: without it in git's config they skip the files and exit 0.
Tested end to end (`system/updated/tests/test_lfs_model_check_pnw.py`): three real updates on one toy
device (lebowski with the excluded big model, to Scarab, git revert back), with the LFS filter installed,
with a smudge that fails, and with no LFS filter. Which files may stay pointers is asked from git-lfs
(`git lfs ls-files --include/--exclude` with `lfs.fetchinclude`/`lfs.fetchexclude` from git config, else
`.lfsconfig`), so it matches what `git lfs pull` skipped. AGNOS 20.8 has git-lfs only at
`/usr/local/venv/bin/git-lfs`: the updater finds it (PATH, else that path), puts its directory first on
PATH for every git command, and if it is missing fails before it writes anything, with `LastUpdateException`
and the `Offroad_UpdateFailed` alert at once. Every git command runs with `GIT_TERMINAL_PROMPT=0`,
`GIT_ASKPASS=echo` and stdin `/dev/null`, so a 401 fails instead of waiting for a password on the tmux tty.
All 250 LFS objects of c88ed0e54, 3devpnw, 4devpnw and 3testpnw, and all 249 of Scarab, are downloadable
from the pnw-pilot GitHub LFS (LFS batch API, download, checked 2026-12-20), so a rollback after
`git lfs prune` can fetch the lebowski model again.

Push order: step 1 (`updlfs2pnw:`) alone; Scarab only after the device has REBOOTED onto step 1 (the running
updater is the one loaded at boot) and shows: installed commit = step 1, at least one swaglog line
"updated: LFS check passed: 249 real, 4 plain, 1 excluded", `LastUpdateException` empty, `UpdaterState` idle.

Verified 2026-12-20: a fresh clone of `scarab2pnw` under `~/mnt/d/TEMP/comma/model10/lfs-anon-test/`, with an
empty `HOME`, no system git config, an empty credential helper and no prompts (`git lfs env` shows
`auth=none`), ran `git lfs pull` with exit 0. All 249 pointers were downloaded, 0 missing, and the
Scarab file hashes to `586696c9...840c`. The lebowski oid `659727c4...` is also on the GitHub LFS.

Not changed (stale text, not used by the device or the workflows): `docs/pnw/LEBOWSKI2PNW.md` and
`docs/pnw/CHANGELOG-2026-09-21.md` (historical), and `docs/pnw/WIFI-NETWORK-POLICY.md`, which names
`gitlab.com` as the updater's LFS host in the IPv6-over-LTE note. Whether GitHub's LFS download host is
IPv6-reachable (and so leaks over LTE the same way) was not checked.

## Verified on the laptop (after the rebase onto 6ccd86dfa)

- `scons --cache-disable selfdrive/modeld/models/`: all six pkls build from scratch (CPU:LLVM), 0 errors.
- Smoke script `~/mnt/d/TEMP/comma/model10/scripts/smoke_modeld.py`: the ported `ModelState` runs both
  camera sizes (1928x1208, 1344x760), outputs are finite, the recurrent state changes the output, and
  `modelV2.action` is filled; our DM model fills `driverStateV2` incl. `sleepProb` for both sizes.
- Tests (with `GLIBC_TUNABLES=glibc.rtld.execstack=2` for acados): Scarab tests 4 passed;
  `selfdrive/controls` 3903 passed, 7 skipped; `selfdrive/monitoring` 64; `selfdrive/selfdrived/tests` 384;
  `system/hardware/tests` 149. Mutation: the curvature floor set back to 1.0 fails 1 Scarab test.
- `taskset -c 0-7` in the model build (`selfdrive/modeld/SConscript`) with cores 4-7 offline in power
  save: the kernel accepts an affinity mask if at least one CPU in it is active (from the kernel code; on the
  laptop only checked with CPUs that do not exist, not with offline ones), and power save only takes
  cores 4-7 offline (`hardware.py set_power_save`), so cores 0-3 keep the mask valid. `build.py` already
  does the same with `sched_setaffinity(0, range(8))`. If no CPU in the mask were online, taskset exits
  with `Invalid argument` and the scons build fails loudly. No change made.

## pnw lateral consumers that read the curvature (retune list)

All of these were tuned on plan-derived curvature from lebowski; they now see the action-head value:

- `selfdrive/controls/controlsd.py`: `new_desired_curvature = modelV2.action.desiredCurvature`, then
  lane centering, `clip_curvature` (lataccel cap, lataccel2pnw), steer-saturation demand
  (`lat_accel_demand = new_desired_curvature * v^2`), angle command telemetry, `controlsState.desiredCurvature`.
- `selfdrive/controls/lib/lane_centering.py` (lanecenter2pnw): trims the model curvature.
- `selfdrive/controls/lib/pnw_vehicle.py` (steersatfloor2pnw): floor on `action.desiredCurvature * v^2`.
- `selfdrive/selfdrived/sharp_turn_pnw.py`: `abs(action.desiredCurvature)`.
- `selfdrive/selfdrived/selfdrived.py`: steer-saturation alert on `action.desiredCurvature * v^2`.
- `selfdrive/controls/lib/ces_pnw/ces_pnw.py` and `ces_pnw/curvedb_shadow.py`: read
  `controlsState.desiredCurvature` (telemetry and curve DB shadow).
- `selfdrive/locationd/lagd.py`: lag estimate from `controlsState.desiredCurvature`.
- Ford: `opendbc/car/ford/{lateral_curv_pnw,lateral_angle_pnw,fordlat_pnw,carcontroller}.py` consume
  `actuators.curvature` (downstream of the above).

Plan-based consumers (values change with the new model, formula unchanged): `vtsc_pnw` and
`speedadjust_pnw` (`orientationRate`), `road_edge_pnw` and lane centering (lane lines, road edges),
`ces_pnw` (`action.shouldStop`, plan), `longitudinal_planner.py` (e2e via `combine_stop_plan`).

`road_edge_pnw.EDGE_PROB` is 0.6 with Scarab (was 0.35, the sunnypilot value). Scarab is more confident of
road edges: at 0.35 the edge gate was open in 74 to 100 % of frames (lebowski: 34 to 62 %), so it would
hold off almost every auto lane change (offline comparison, owner decision 2026-12-20).
Full gate (all terms and timers) on highway frames, share of frames that block an auto lane change
toward either side: lebowski 0.35 = 60 %, Scarab 0.35 = 70 %, Scarab 0.6 = 63 %. Edge confidence alone:
67 / 93 / 72 %. A too-high threshold misses an edge (the change toward a shoulder is not held off), so
the hold-off stays an on-car check (test step 5).

Throttle gate (`longitudinal_planner.py`: `allow_throttle = gasPressProbs[1] > 0.4` above 2.5 m/s) and the
other `meta` heads (`disengagePredictions`, `brakeDisengageProbs`, FCW): no threshold change. Offline
comparison (8 HD segments): Scarab's `gasPressProbs[1]` is the same as or higher than lebowski's on every
segment (p5 and p50), so it cuts the throttle less often: 0 % on all highway segments for both, 13 vs
15 % in the city, 0 vs 2 % on the sharp curve. Not covered: snow, long downhill grades, highway
stop-and-go. modeld checks at start that every `meta` slice `fill_model_msg` reads is full for the loaded
model (`check_meta_slices`; Scarab's `meta` is 55 values) and raises if not, so a short `meta` cannot
publish empty `gasPressProbs` (the planner would then read the throttle as always allowed).

Non-finite model output (`NonFiniteGuard`, `selfdrive/modeld/helpers.py`), in modeld and dmonitoringmodeld:
- One frame with a NaN/inf (modeld also checks its float recurrent state `state_desire_q`, `state_feat_q`):
  the frame is not parsed. modeld re-sends its last good `modelV2`, `drivingModelData` and
  `cameraOdometry` with `valid=False` and zeros the recurrent state (before its first good frame it sends
  nothing: a default message has empty lists, which calibrationd would index and crash on). For its next 20
  good frames (about 1 s) it re-sends the same last good output again, frozen, with `valid=False`:
  controlsd and plannerd use modelV2 whatever its `valid`, also in softDisabling, so a plan from the nearly
  empty history (frames 1 to 4: 6 to 12 % of the right curvature, some with the wrong sign) is never used.
  The history is full only after 36 frames (Fable, measured on 20 resets): frames 20 to 35 are published as
  valid with 81 to 95 % of the full-history curvature in curves (lat accel error at most 0.3 m/s2, about
  0.1 m of drift). `SETTLE_FRAMES` stays 20 on purpose: a 1.8 s frozen plan is worse at a curve entry or exit.
  The desire edge (`prev_desire`) is kept over the reset, so a lane change in progress does not get a second
  pulse. The model does lose the pulse already in its history: a reset early in a lane change can abort it,
  and the car may go back to the first lane (Fable, open loop: 0.6 s into a change the first frames plan away
  from it; 2 s or more into it the difference is small). What the car does in closed loop is not known. calibrationd now
  skips an invalid `cameraOdometry`; locationd already did; dmonitoringmodeld sends an empty
  `driverStateV2` with `valid=False` (dmonitoringd then skips it and its own output goes invalid), also until
  20 good frames in a row.
  selfdrived raises `commIssue` (test: `selfdrive/selfdrived/tests/test_model_invalid_pnw.py`).
  swaglog gets "model output not finite ... N in a row" for each frame.
- The process raises `RuntimeError` on 20 bad frames within the last 100 (about 5 s; 20 in a row is about
  1 s), on 3 bad episodes (a bad frame after the output had settled) within 1200 frames (about 60 s), or on
  10 episodes in the life of the process, on 100 frames in a row (about 5 s) without settling (a NaN every
  6 to 20 frames), or on 200 bad frames in the life of the process. So a NaN that comes and goes cannot flip
  the car between enabled and softDisabling, or let it engage again after a short clean spell, for the rest
  of the drive. Frequent NaNs (more than one in 20 frames) keep the output
  invalid without a pause, so selfdrived's 3 s soft disable runs out. modeld and dmonitoringmodeld have
  no `restart_if_crash`, so they stay down for the rest of the drive (processNotRunning, no
  engagement); an ignition cycle or reboot recovers.
- MADS lateral-only (openpilot not engaged): `commIssue` and `processNotRunning` carry only
  SOFT_DISABLE and NO_ENTRY. In the `disabled` state selfdrived shows only PERMANENT alerts, so MADS
  drops lateral with the disengage chime and NO banner that says why. Not changed here.

Speed floor: below 2.5 m/s the curvature is now `action / 6.25` (was `action / max(1, v)^2` in the
old unused branch). Low-speed turns (parking lots, tight intersections) may feel weaker.

## What to test on the car

1. Build on boot: time it; all six pkls exist; no scons error. The first boot after deploy is longer.
2. Parked, ignition on: `modelV2` and `driverStateV2` at 20 Hz; `modelV2.modelExecutionTime`
   p50 and p99 (budget p99 < 50 ms; 1.0 copies both frames each cycle, so this may rise);
   `frameDropPerc` near 0; no "model lagging" alert. Parked soak before the first drive: some
   minutes with ignition on, the modeld pid stays the same, and in the same swaglog files COUNT both: at least
   1 "models loaded" line from modeld (proves the right log was searched) and 0 "not finite" lines.
3. DM plausibility: face, eyes, blink, phone and `sleepProb` react as before; distraction alerts still fire.
4. Both cars: Lightning (narrow + wide road camera) and Tesla.
5. Supervised drives on known roads: lane centering, curves (VTSC, lataccel cap), lane changes with
   road-edge hold-off, stop-and-go and red lights (`shouldStop`), experimental-mode e2e. Compare
   `ces_events` steering telemetry with lebowski drives on the same roads.

## Rollback

Revert to lebowski: put the channel back on the commit before the scarab commits, or revert them
newest first in ONE command. The command finds the commits by SUBJECT (not body lines), only after the
parent of the newest tinygrad bump commit (so an earlier revert and re-apply is not picked up), skips merge
commits (a merge cannot be reverted without `-m`) and `Revert "..."` commits. The updater and `.lfsconfig`
commits (`updlfs2pnw:`) come before the tinygrad bump, so they are never reverted, and the command checks
that the revert did not change `system/updated` or `.lfsconfig` url lines. It reverts the doc commits too
(the port commit adds this file). Every step is
chained with `&&`: it stops at the first failure, and `ROLLBACK OK` prints only if the revert ran and
`tinygrad_repo` is back at `e6fbede15`.

```bash
base=$(git log --no-merges --format='%H%x09%s' | awk -F'\t' '$2 ~ /^scarab2pnw: bump tinygrad_repo e6fbede15/ {print $1; exit}') &&
[ -n "$base" ] && base="$base^" &&
shas=$(git log --no-merges --format='%h%x09%s' "$base..HEAD" |
  awk -F'\t' '$2 ~ /^scarab2pnw: / || $2 ~ /^docs: SCARAB-PORT/ {print $1}') &&
[ -n "$shas" ] && echo "reverting $(echo $shas | wc -w) commits: $shas" &&
head=$(git rev-parse HEAD) && git revert --no-edit $shas &&
git diff --quiet "$head" HEAD -- system/updated &&
[ "$(git config -f .lfsconfig lfs.url)" = https://github.com/dirkpetersen/pnw-pilot.git/info/lfs ] &&
[ "$(git ls-tree HEAD tinygrad_repo | awk '{print $3}')" = e6fbede1576f0a201e0b2c112499552a61280abd ] &&
echo "files still different from before scarab:" && git diff --name-only "$base" HEAD &&
echo "ROLLBACK OK"
```

The file list must show only files of other features' commits made after scarab (none, if there are
none).

If it stops on a conflict: `git revert --abort` and reset the channel to `base` (the last `updlfs2pnw:` commit), never to an older commit. Never
push a half-done revert (old modeld with the new tinygrad pin does not build). A later commit from
another feature that changes the same files (`modeld.py`, `SConscript`) can still conflict.
Getting the rollback onto the device:
- OTA (push the revert to the channel): the updater does the rest. It runs `git submodule update --init
  --recursive` and `git lfs pull`, checks every LFS file (`check_lfs_files`; the big model stays a pointer by
  `lfs.fetchexclude`, which the revert restores), and the build on boot
  makes the lebowski pkls.
- Manual over SSH: only if the OTA way cannot work. Prefer: move the channel first (the revert above,
  pushed), then let the OTA do it. The manual target is ALWAYS the last step-1 `updlfs2pnw:` commit, the
  parent of the commit "scarab2pnw: bump tinygrad_repo e6fbede15" (the same `base` as the rollback command),
  never an older SHA such as c88ed0e54 or 6ccd86dfa: those have the old updater (smudge on, no LFS check, no
  `check_lfs_files` for the last step below). With the device NOT engaged, in `/data/openpilot`, not as root
  (root-owned `__pycache__` breaks the updater's `git clean`; only the two staging commands need sudo):
  ```bash
  export PATH=/usr/local/venv/bin:$PATH GIT_TERMINAL_PROMPT=0 GIT_ASKPASS= &&
  PY="env PYTHONPATH=/data/openpilot:/data/pnw/agnos19-compat/site-packages /usr/local/venv/bin/python3" &&
  # 1. pause the updater and wait until it is idle, so nothing changes the tree under a live overlay
  $PY -c "from openpilot.common.params import Params; Params().put_bool('DisableUpdates', True)" &&
  until [ "$($PY -c "from openpilot.common.params import Params; print(Params().get('UpdaterState'))")" = "updates paused" ]; do sleep 5; done &&
  # 2. no overlay on top of /data/openpilot, and no staged (Scarab) update to swap in at the next boot
  { ! mountpoint -q /data/safe_staging/merged || sudo umount /data/safe_staging/merged; } &&
  sudo rm -rf /data/safe_staging/finalized &&
  # 3. the target: the last updlfs2pnw commit before the Scarab commits
  base=$(git log --no-merges --format='%H%x09%s' HEAD | awk -F'\t' '$2 ~ /^scarab2pnw: bump tinygrad_repo e6fbede15/ {print $1; exit}') &&
  [ -n "$base" ] && target=$(git rev-parse "$base^") &&
  git log -1 --format=%s "$target" | grep -q '^updlfs2pnw: ' && echo "target $target: $(git log -1 --format=%s $target)" &&
  # 4. reset with the smudge off, LFS files from the venv git-lfs, then the updater's check of every LFS file
  git -c filter.lfs.smudge= -c filter.lfs.process= -c filter.lfs.required=false reset --hard "$target" &&
  git submodule update --init --recursive &&
  git -c filter.lfs.clean='git-lfs clean -- %f' -c filter.lfs.smudge='git-lfs smudge -- %f' \
    -c filter.lfs.process='git-lfs filter-process' -c filter.lfs.required=true lfs pull &&
  $PY -c "from openpilot.system.updated.updated import check_lfs_files; print(check_lfs_files('.'))"
  ```
  It must print 254 (the big model stays a pointer) and no traceback. Then reboot. Leave `DisableUpdates`
  on until the channel no longer has Scarab (push the revert): with updates on, the next pass fetches the
  channel again and stages Scarab for the reboot after that.

The lebowski model blob is on both the GitLab LFS server and the pnw-pilot GitHub LFS.
