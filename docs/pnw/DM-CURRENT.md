---
updated: 2026-12-27          # git-derived; bump when you edit this file
status: unreviewed     # current | drifted | superseded | unreviewed
---

# DM-CURRENT — as-deployed driver monitoring (single source of truth)

**STATUS (2026-07-12): dm-variable SHIPPED** — merged to **`3devpnw`** (`d0cc222be4` + UI follow-ups
`264124c6cf`/`f596d27af7`/`e396b8bf9b`), riding the device's auto-update channel. **The long
personal timeout magnitudes are GONE FROM SOURCE** (a source-purity test pins them out forever);
strict tier defaults live in `selfdrive/monitoring/dm_config.py`, personal values live ONLY in the
device-local **`/data/pnw/dm.json`** via the **`dm` CLI**. Canonical design doc:
`pnw-pilot:DM-VARIABLE.md` (`git -C pnw/pnw-pilot show 3devpnw:DM-VARIABLE.md`).

This doc resolves the ambiguity between `DMON.md` / `DMON2XNOR.md` (superseded values, a gate that
no longer exists) and `DMROAD2PNW.md` (the `DmMode` selector — **its 900/1800 s + 3 h/1 h magnitudes
are superseded in part** by dm-variable). When in doubt, trust this file and the code.

## On openpilot 0.11.3 (port0113, owner decision 2026-12-27)

The driver monitoring is the one of `3devpnw` 0.11.1, not upstream's new one. `openpilot/selfdrive/monitoring/policy_pnw.py` is the
old `helpers.py` (9e057355b) with a new output, so where this file or another one says `helpers.py`, read `policy_pnw.py`.
Upstream's `policy.py` stays in the tree unchanged and does not run. `policy_pnw.py` does not build on it, so a merge of upstream
cannot change our numbers or rules.

- **Camera model:** the old file `dmonitoring_model.onnx` (LFS `3e7b31df`, 7494962 bytes), because the thresholds belong to it.
  Upstream has `107163fb` ("Super Leicht 2"). Inputs, outputs, `dmonitoringmodeld.py`, the compile flags and the tinygrad version are
  the same, so no other code was needed. **A merge of upstream may bring its model back:** `test_dm_golden_pnw.py` then fails.
- **Lockout:** 10 red alerts, or 30 s of red alerts in total, or 15 sleep alerts: no engagement until the next ignition cycle.
  Upstream's lockout of 1/5/15/30 minutes and its `DriverLockoutCount` are not used.
- **Forced slow down:** as soon as a counter is below zero (red alert), as before. Upstream waits 5 s.
- **Not used from upstream:** alerts off below 2.8 m/s (ours: standstill), the always-on sleep warning (`sleepWarning`), the sound of
  alert 1, the "minutes left" text.
- **Message:** 0.11.3 has no events in `driverMonitoringState`. `selfdrived` makes them from `alertLevel`, `activePolicy`, `lockout`
  and `alwaysOnLockout`. New names: `preDriverDistracted` is `driverDistracted1`, `promptDriverDistracted` is `driverDistracted2`,
  `driverDistracted` is `driverDistracted3`, the same for `driverUnresponsive`. `awarenessStatus < 0` is `noResponseForceDecel`,
  `isActiveMode` is `activePolicy == vision`.
- **A sleep alert while the wheel touch rules are active** is sent as `activePolicy = vision` with `isDistracted = true`: the event is
  then the same as before (`driverDistracted`), and the lead departure sound is not held back.
- **Proof:** `test_dm_golden_pnw.py` runs random drives through the port and compares every frame with what the old code did
  (`dm_golden_0111.json`), for each `DmMode` and for good, missing and broken `dm.json` files.
- **Lockout param:** `policy_pnw.py` writes `DriverTooDistracted` once, when the lockout starts, as `helpers.py` did. Upstream writes it in
  `selfdrived`; taken out, because it brought a lockout from before the ignition cycle back (review of 0c8e9d527).
- **Camera preview (`dmpreview2pnw`, owner 2026-12-27, the same fix is on its way to `3devpnw`):** the preview counts nothing and locks
  nothing. In 9e057355b, 30 s of red in the preview, or a lockout of the last drive, could block engagement for the whole next drive,
  because `dmonitoringd` stays alive when the preview closes at the start of a drive. Now it starts clean when the device goes onroad
  and reads `DriverTooDistracted` again (cleared at ignition on), so a real lockout stays until the next ignition cycle. The demo mode
  runs only offroad; in a drive the normal monitoring goes on. `driver-view` in `dm_golden_0111.json` is from the fixed `helpers.py`.
- **Known, inherited** (same code in 9e057355b, kept on purpose):
  - Highway mode: the last road verdict stays frozen while `DmMode` is not 1, so after a switch back on an unknown road the Highway
    times can apply for up to 90 s (`_refresh_dm_mode`).
  - A valid `driverStateV2` with empty face lists skips the frame: the last face result stays and nothing is logged (`_update_states`).
    `dmonitoringmodeld` always fills the lists.
  - `AlwaysOnDM`, not engaged: engagement is refused at the standard orange point (6/11 of the counter), which is before the first alert
    of the Highway and Relaxed times (`_update_distraction_events`).
- **Sounds:** the sound files and the rising volume of the red alert are those of 0.11.3 for every alert of openpilot.

## The tiers (strict in source; personal values external-only)

| Tier | Pose / phone timeout | Gate |
|---|---|---|
| **default** | openpilot-standard timeouts (`_DISTRACTED_TIME` = 11 s) with the fork recovery rules (2 s snap-back from orange/red, wheel/pedal clears alerts, standstill freeze at green, 30 s face-loss grace; NOT stock behaviour, see `test_monitoring.py` header) | none — the fallback, independent of any JSON |
| **highway** (`DmMode=1` or JSON `mode:"highway"`) | **30 s / 60 s** strict defaults | **road-gated to freeways** (mapd bridge: `RoadContext=="freeway"` OR `MapOneWay && MapLanes>=2`, 90 s hold); off a qualifying road → Default timeouts, never a looser regime |
| **relaxed** (`DmMode=2` or JSON `mode:"relaxed"`) | **60 s / 120 s** strict defaults | **opt-in only**: `relaxed.enabled == true` (literal JSON boolean) in `dm.json`; without it, relaxed runs the strict 60/120 defaults and JSON `mode:"relaxed"` falls back to default |

- JSON-supplied timeouts clamped to **[10 s, 14400 s]** (4 h ceiling — long personal values are
  configurable on-device but never appear in the repo). Pre/prompt leads capped at t/2 and t/4.
- JSON tier, when active, takes precedence over the `DmMode` param. Read once at dmonitoringd start
  (change → ignition cycle / dmonitoringd restart); the `DmMode` param + road gate poll ~1 Hz live.
- Loader hardened per Gemini review: single `os.stat` gate — only a regular file ≤ 64 KiB is ever
  opened (a FIFO/char-device or huge file can't hang/OOM dmonitoringd); never raises.

## The `dm` CLI + UI policy (driver directives 2026-07-11)

- CLI at `/data/openpilot/tools/dm` with a **`/usr/local/bin/dm` symlink** (symlink-resolving,
  `e396b8bf9b`): `dm show` / `dm mode default|highway|relaxed` / `dm highway <pose> <phone>` /
  `dm relaxed <pose> <phone>` / `dm relaxed --enable|--disable`. Atomic writes, creates `/data/pnw`.
- **Relaxed is INVISIBLE in the UI unless unlocked** via the CLI (`relaxed.enabled=true` in
  `dm.json`): without it the Settings selector offers Default/Highway only and clamps a stale
  `DmMode=2` back to 0 (`264124c6cf`). Unlock → visible after the next UI restart.
- **Help-text policy:** the DM help describes Default + Highway only, numbers printed live from
  `dm_config` source constants (can never drift); **no mention of the third tier or any tooling**
  (`f596d27af7`).
- `/data/pnw/dm.json` is persistent (outside the git tree — survives the auto-updater's git clean)
  and never committed.

## Architecture: dual-counter relaxed DM (unchanged — the DMON2XNOR design)

Two independent awareness counters run in active mode; the more-severe one drives the UI:
`awareness_pose` (pose+blink) and `awareness_phone`, separate decay steps, combined via
`min()`, snap-back to 1.0 after 2 s clean (`_RECOVERY_DEBOUNCE_FRAMES`). Passive mode (face lost /
model uncertain) falls through to stock single-counter wheel-touch logic. `_PHONE_THRESH=0.6`,
`_MAX_TERMINAL_ALERTS=10` remain as before.

### Sleep counter (sleep2pnw, 2026-12-20) and maneuver/stop rules (dmturn2pnw, dmstop2pnw)

**Sleep detection on this model is UNPROVEN.** The threshold 0.5 is commaai's value (`f14f4ca60`) for "Super Leicht 2",
a DM model two generations newer than ours (ours is the 2026-05-17 model from `2ed88a1dff`, which commaai only used to
LOG sleepProb). Nobody has checked what our model outputs for closed eyes. On our model an awake driver reads at most
0.025 in 10 laptop log segments; that says nothing about real sleep. If our sleep head stays under 0.5 for a sleeping
driver, this guard does nothing and nothing reports it.

Measurement plan (do before calling this a guard):
1. Parked, ignition on, eyes closed for 20 s, head still and then nodding. Read
   `driverStateV2.leftDriverData.sleepProb` with `scripts/device-probe.sh`. Repeat with sunglasses and at night.
2. Read the `{"ev":"dmSleep"}` records in `ces_events.jsonl` after normal drives (awake `spMax` distribution, any
   `n1` > 0 for an awake driver).
3. Set `_SLEEP_THRESH` from that data. Lower than 0.5 is the safe direction if awake values stay near 0.025.

How it works. A third counter, `awareness_sleep`, runs next to the pose/phone counters, in active AND passive mode.
Each `driverStateV2` frame is one of three kinds:
- ASLEEP: face seen, low pose std, `sleepProb > 0.5`; or `sleepProb` invalid (NaN, inf, outside 0..1), with any face
  state, so an all-NaN model output counts as asleep. Invalid values are logged with `cloudlog.error`.
- AWAKE: face seen, low pose std, valid `sleepProb <= 0.5`.
- UNKNOWN: anything else (no face, high pose std).

Its timers are fixed to the strict stock values in every `DmMode` and every `dm.json` tier: green 3 s, orange 5 s,
red 11 s (`_DISTRACTED_TIME`). The relaxed tiers never stretch it.
- ASLEEP frames count down. UNKNOWN frames hold the counter, but once it has reached green they count down too, so a
  sleeping head that drops out of view does not stop the alarm.
- It recovers only after 2 s of continuous AWAKE frames, at the stock recovery rate. A red sleep alert stays until a
  wheel/pedal touch with 2 s of AWAKE frames, or a disengage. A touch with no face never clears it.
- Red while MADS steers: the brake ends cruise but MADS keeps steering, so DM stays engaged and a brake was not a
  "disengage". A brake press during red, after the last ASLEEP frame, now counts as the touch: brake (even a tap) and
  be seen awake for 2 s, and red clears before the 30 s terminal lockout. A driver still seen asleep stays red; a brake
  while asleep followed by no brake once awake stays red. (Carbon round 4, finding 1.)
- At standstill it holds at the green threshold (commaai policy), but an orange or red sleep alert does not go away
  when the car stops.
- AlwaysOnDM, disengaged: the counter runs but stops just above red; an orange sleep alert also gives `tooDistracted`
  (no engagement while orange). A red sleep alert is cleared by the disengage, as stock does for the other counter.
- MADS steering alone (`madsState.lateralOnly`, `selfdriveState.enabled` False): the counter runs (openpilot steers), and
  an orange or red sleep alert gives `tooDistracted` (`NO_ENTRY`) also with AlwaysOnDM off. So a RES/SET press cannot
  re-engage openpilot, and `madsresume2pnw` does not auto-resume (its `noEntry` gate reads `selfdriveState.engageable`).
  Fully engaged, sleep gives no `tooDistracted` (stock). (Carbon review of wt-merge, finding 1.)
  Not changed, flagged: the pose/phone/wheel-touch counter has the same gap. Its `tooDistracted` is still emitted only
  with AlwaysOnDM (`helpers.py` `_update_distraction_events`), so an orange/red pose or phone alert while MADS steers
  alone does not block RES/SET or the auto-resume.
- Driver View (demo mode) does not run the sleep counter: no lockout and no telemetry from a parked preview.
- Driver View counts nothing at all since 2026-12-27 (`dmpreview2pnw`): before, 30 s of red in the preview, or a lockout of the last
  drive, could block engagement for the whole next drive, because `dmonitoringd` stays alive when the preview closes at the start of a
  drive. Now it starts clean when the device goes onroad and reads `DriverTooDistracted` again (cleared at ignition on), so a real
  lockout stays until the next ignition cycle. The demo mode runs only offroad; in a drive the normal monitoring goes on.
- 15 sleep green alerts (one count per 20 s at most, commaai `ad0171a72`) set `DriverTooDistracted`: no engagement
  until the next ignition cycle.
- It shows as the normal `preDriverDistracted` / `promptDriverDistracted` / `driverDistracted` alert when it is more
  severe than the pose/phone/wheel-touch alert. `awarenessStatus` is the minimum with the sleep counter, so a sleep red
  also gives `forceDecel`. Sleep is bit `1 << 3` of `distractedType`.
- Telemetry: dmonitoringd appends `{"ev":"dmSleep"}` to `ces_events.jsonl` once per second while the counter runs
  (engaged, or always-on in a driving gear; only in frames where dmonitoringd ran its step; never in Park): `spMax`,
  `spN`, `spBad`, `asleepN`, `drop`, `face`, `aw`, `lvl`, `n1`, `lock`, `off`
  (`selfdrive/monitoring/sleeplog_pnw.py`). `spMax`/`spN` use only frames with a face and low pose std (the frames the
  counter uses); the model outputs a sleepProb also with no face, and those values are not in `spMax` (Carbon finding 5).
- **Opt-out toggle `DisableSleepDetection`** (Settings > Toggles, "Disable Sleep Detection", default `"0"` = sleep
  detection ON, both cars, never greyed, no restart; dmonitoringd re-reads it every 2 s). ON: the sleep counter does
  not run (held at 1, no alert count), so nothing builds up that fires when the toggle is turned OFF again; `dmSleep`
  still logs the raw evidence (`spMax`, `spN`, `asleepN`, with `"off": true`). Sleep then gives no alert, no
  `distractedType` sleep bit, no `forceDecel`, no `tooDistracted` and no 15-alert lockout. A lockout that was already
  set stays until the ignition cycle. Pose/phone/wheel-touch monitoring is unchanged. The row shows the live
  `SleepDetectionStatus` written by dmonitoringd (`on, 2 of 15 sleep alerts this drive` / `off, sleep is only logged`
  / `on|off, engagement blocked by driver monitoring until the next ignition cycle` whenever `DriverTooDistracted` is
  set, from any cause). An unreadable key keeps sleep detection ON and logs an error. (Carbon finding 2, round 4
  findings 2 and 3.)
- Not ported: commaai `fa789752b` always-on sleep warning while disengaged (it needs a new `sleepWarning` event in
  `log.capnp`).

Turning (commaai `5dcaf3bef`): above 30 deg steering angle, 0.15 of the extra angle (max 0.39 rad) is taken off
the head yaw error toward the turn, so looking into a turn is not pose distraction. At a stop (commaai `19d56f685`)
an orange pose or phone alert is lifted back to the green threshold, so it goes away (also when the driver looks back at the road at the stop); in the passive wheel-touch
path the stock commaai change applies (hold at green, recover at a stop, no always-on low-speed exemption).

### GLARE Layer-C knobs (unchanged, apply in every mode)

`_POSESTD_THRESHOLD=0.45` · `_HI_STD_FALLBACK_TIME=30 s` · `_DCAM_UNCERTAIN_RESET_COUNT=2 s` ·
`_FACE_THRESHOLD=0.7` (untouched) · `_FACE_LOST_GRACE_TIME=30 s`. See `GLARE.md` §10–11. Upstream
Layers A (driver-cam BPS ISP) + B (sleep-prob model): Layer B effectively arrived with the lebowski
bundle's 0.11.1 DM model (`LEBOWSKI2PNW.md`); Layer A via the upstream2pnw Tier-1 picks.

## History (how we got here — don't act on these)

1. **Ungated 3 h / 1 h** (dmon2pnw era, ≤2026-07-07) — no toggle at all. Superseded.
2. **`DmMode` selector, road-gated** (`DMROAD2PNW.md`, deployed 2026-07-08) — 0=Default (standard timeouts + fork recovery) /
   1=Highway 900/1800 s / 2=Relaxed 3 h/1 h. The selector + road gate survive; **the long
   magnitudes were deleted from source by dm-variable** (2026-07-12).
3. **dm-variable** (this doc's current state).
4. Removed params (do not grep for them): `SensitiveDriverMonitoring`, `BPRelaxedDriverMonitoring`,
   `AllowSoftwareUpdates`. `AlwaysOnDM` (stock) is unrelated (DM-while-disengaged only).

## See also

`pnw-pilot:DM-VARIABLE.md` (canonical) · `DMROAD2PNW.md` (selector + road gate; magnitudes
superseded) · `DMON2XNOR.md` (dual-counter architecture) · `GLARE.md` · `DMON.md` (history).
