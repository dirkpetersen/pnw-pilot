---
name: pnw-pilot-deploy
description: >-
  How to deploy code to the PNW comma 3X (Tesla Raven / Ford Lightning) and verify it — the auto-update
  promote channel (primary path), the manual git-deploy loop (urgent path), the build-on-boot model,
  LFS/submodule handling, persistence guards, the reboot gate (openpilot disengaged; a panda-safety reflash also needs Park) and the tap-reset guard, and the recurring
  verification gotchas. Use whenever pushing code to the car at ~/gh/comma/pnw/pnw-pilot, debugging a
  deploy, or deciding auto-update vs manual.
---

# PNW on-device deploy / update

Distribution: `~/gh/comma/pnw/pnw-pilot`. The car runs `/data/openpilot` as a **git checkout**
(origin = `dirkpetersen/pnw-pilot`), NOT the classic overlay. Device = one comma 3X moved between the
Tesla Model S Raven and the Ford F-150 Lightning.

## 🔴 CODE vs SETTINGS reload — get this right or mislead the driver (learned 2026-07-11 evening)

This manager **preimports every process module at DEVICE BOOT** and forks children from that
snapshot. Consequences that MUST drive what you tell the driver:
- **CODE changes (any .py) need a DEVICE REBOOT.** Truck-off/ignition cycles restart the onroad
  processes but they resume with boot-time code. Telling the driver "cycle the ignition to get the
  fix" is WRONG for code — it cost a whole evening leg on stale tuning.
- **SETTINGS reload on an ignition cycle**: CarParams-affecting toggles (Alpha Long), and
  construction-time data files (/data/pnw/*.json) ARE re-read when processes restart at ignition-on.
- The UI version label reads at manager start — after a files-only install it shows the OLD commit
  until the device reboots. Not a failed deploy; just the label.

**THE REBOOT GATE = openpilot DISENGAGED. Nothing else. (owner rule 2026-09-03, restated
2026-09-22 — supersedes the old "wait for gearShifter == park" gate that used to be here.)**
Deploying (push, fetch, finalize, staging, swapping a non-control binary) is safe at ANY time, even
mid-drive while engaged. Only the **reboot / manager restart** drops control, so it waits for
**`selfdriveState.enabled == False`** — and that is the ONLY condition. Not parked, not stationary,
not `vEgo≈0`, not "a good moment": if openpilot is disengaged a human is driving and cycling the
device takes nothing from anyone (rebooting disengaged at 62 mph is fine). Do not add conditions.
Read `enabled` LIVE, and **gate the reboot on it in a SEPARATE tool call** — never
`print(enabled); sudo reboot` in one command (that rebooted a moving, ENGAGED car once):
```bash
ssh comma@$COMMA_IP "PYTHONPATH=/data/openpilot:/data/openpilot/opendbc_repo timeout 5 /usr/local/venv/bin/python3 -c \"
from openpilot.cereal.messaging import SubMaster
import time
sm = SubMaster(['selfdriveState']); t0 = time.monotonic()
while time.monotonic() - t0 < 4:
    sm.update(100)
    if sm.updated['selfdriveState']:
        print('enabled=', sm['selfdriveState'].enabled); break
else:
    print('NO selfdriveState in 4 s -- cannot tell; do NOT treat as disengaged')
\""
```
No message is **not** "disengaged" (Rule 2) — if the read fails, you don't know; retry or ask.
**One exception:** a reboot that **reflashes panda safety** (a pin bump that changes safety code)
waits for the truck STOPPED + in Park (`gearShifter == park`), because the new safety model must be
verified before the car moves — see the DEPLOY GATE under panda safety below.

**AGGRESSIVE-REBOOT POLICY (driver directive 2026-07-12, after a stale session drove a whole leg
on the wrong longitudinal authority):** whenever ANY pending state exists — code installed but not
loaded, a toggle changed after session start, a param restored after boot — deploy and REBOOT
AUTOMATICALLY at the FIRST moment openpilot is disengaged, unprompted. Keep a background watcher
after every deploy that fires the reboot as soon as `enabled == False` is read, then verifies and
tells the driver GO. Never leave a pending reboot waiting for the driver to ask.

**Driver choreography rule (driver directive: "it needs to be automatic, tell me what to do"):**
the driver must never have to reason about any of this. After ANY change: (1) Claude does the
reboot HIMSELF the moment openpilot is disengaged (live `selfdriveState.enabled == False` read, as
above) — + `touch /tmp/booted`; never ask the driver to do ignition dances for code; (2) tell the
driver exactly ONE thing in one sentence ("openpilot is restarting — drive normally, don't engage
until I say GO"), then verify (version + car recognized + safety model + nothing down) and give an
explicit **GO**; (3) if something needs a driver action that Claude cannot do (e.g. flip a Settings
toggle), say the exact button and when. One instruction, one confirmation — nothing else.

## 🔴 OVERRIDING RULE — PRE-DRIVE SYNC (driver directive 2026-07-11)

**Every time the driver is about to get on the road, the device MUST be running the latest pushed
state — no version lag, ever.** A drive on stale code is a wasted drive. Before any drive:

1. **Push everything first**: any fix that exists only in a local working tree or as a device
   hot-patch does NOT count. Companion repo (`pnw-opendbc`/`pnw-panda` on `master-pnw`) pushed
   FIRST, then the submodule pin bump on `3devpnw`, pushed. GitHub is the single source of truth.
2. **Install to the latest on the device and VERIFY** `git -C /data/openpilot rev-parse HEAD` ==
   `origin/3devpnw` (and the opendbc/panda pins match). If the auto-updater hasn't staged it in
   time, do a **manual git deploy immediately** (see below) — do not make the driver wait for the
   1.5 h poll or the next reboot cycle.
3. **Metered connections are NOT a reason to delay a code update.** The metered/WiFi gate exists for
   VIDEO/drive-data UPLOADS only. A code fetch is a few hundred KB; fetching it over hotspot/LTE is
   always fine and always wanted. Never let an updater metered-gate (or "waiting for WiFi" logic)
   block shipping a fix to the car — bypass it with the manual path.
4. **NEVER hot-patch (scp/cp files onto the device) — not even "urgently", not even "identical
   content" (driver directive 2026-07-11, after it happened twice that day).** A hot-patch is
   unverifiable from the driver's seat, blocks later submodule checkouts (dirty-tree "Unable to
   checkout"), splits running state from git state, and re-litigates every diagnosis ("which code
   was actually running?"). The urgent path is the SAME SPEED and fully verifiable: commit → push →
   manual git install of the pushed SHA (step 2 above). If a fix isn't worth a commit, it isn't
   worth deploying.

**Manual pre-drive install (proven 2026-07-11, safe even while onroad — files only; running
processes keep their in-memory code until restarted/rebooted):**
```bash
ssh comma@$COMMA_IP '
  cd /data/openpilot &&
  git -C opendbc_repo checkout -- . &&              # discard any hot-patch so checkout cannot be blocked
  git fetch origin 3devpnw && git reset --hard origin/3devpnw &&
  git -C opendbc_repo fetch origin master-pnw &&    # submodule commits are NOT fetched by the parent
  git submodule update --checkout opendbc_repo &&
  find . -path "*__pycache__*" -name "*.pyc" -delete
  git rev-parse --short HEAD && git -C opendbc_repo rev-parse --short HEAD'
```
Gotchas hit live: (a) `git submodule update` fails with "Unable to checkout" if the submodule has
no fetch of the pinned SHA (fetch inside `opendbc_repo` first) or if a dirty file would be
overwritten (discard hot-patches first); (b) the UI's version label is read once at manager start —
after a manual install it lags until the next ignition cycle/reboot even though the tree is correct.
Python-only changes need no rebuild; a reboot (or process restart) makes running code match the tree.

**⚠️ Preparing the submodule PIN-BUMP COMMIT on the DEV HOST (bit us 2026-08-11 — cost real time):**
after pushing the companion `master-pnw`, the pin bump on `3devpnw` is a superproject commit. Do it
with `-C <worktree>` paths and **NEVER `cd` into `opendbc_repo`** — a failed submodule checkout leaves
the shell cwd corrupted (`fatal: Unable to read current working directory`), and every later git
command then silently runs against the SUBMODULE repo, not the superproject (you'll see opendbc
history where you expected pnw-pilot). Also, a FRESH `git worktree`'s `opendbc_repo` often has a
WRONG/default remote (saw `commaai`, not `pnw-opendbc`) and has NOT fetched the new `master-pnw` SHA,
so `checkout <sha>` fails. **CLEAN method — set the gitlink without touching the submodule worktree:**
```bash
git -C <wt> update-index --cacheinfo 160000,<FULL-40char-sha>,opendbc_repo
git -C <wt> commit -m "bump opendbc pin to master-pnw <sha>"
```
The SHA only needs to be on **origin/master-pnw** (device-fetchable) — the dev-host submodule need not
have it. If `update-index` errors, the fallback is `git -C <wt>/opendbc_repo fetch <path-to-local-pnw-opendbc> master-pnw && git -C <wt>/opendbc_repo checkout <sha> && git -C <wt> add opendbc_repo` (all `-C`,
no interactive cd). **Never mix** the two: `git add opendbc_repo` records the submodule worktree's
CHECKED-OUT commit and silently clobbers an `update-index` pin. ALWAYS verify after:
`git -C <wt> ls-tree HEAD opendbc_repo` shows the intended SHA, and `git -C <wt> diff --name-only
origin/3devpnw..HEAD` lists only your files + `opendbc_repo`. This mechanical surgery is error-prone
mid-deploy — worth farming to a fresh-context subagent that only PREPARES the branch (no push), then
you push to the channel + reboot.

## 🔴 KNOW WHAT'S ACTUALLY DEPLOYED — never reason from local branches or assume `master-pnw` (learned 2026-08-10, the hard way)

Deploy state lives on **origin** and the **device** — NEVER your local branches. Local `master-pnw` /
`3devpnw` can be hours/days behind origin; reasoning from them tells you the wrong thing is deployed
(2026-08-10 this caused a real detour: concluded angle-steering "wasn't live on the truck" when it
was, off a stale local `3devpnw`/`master-pnw` both stuck at an old SHA).

### Local MUST mirror origin — GitHub is the source of truth (driver directive 2026-08-10)
There must NEVER be a different history on GitHub than local; local is only a mirror. **Sync + inspect
before any deploy reasoning:**
```bash
for d in ~/gh/comma/pnw/pnw-pilot ~/gh/comma/pnw/pnw-opendbc ~/gh/comma/pnw/pnw-panda; do
  git -C "$d" fetch origin --prune
  git -C "$d" for-each-ref --format='%(refname:short) %(upstream:track)' refs/heads   # spot drift
done
# what the car's channel ACTUALLY pins, and which branch that SHA is on:
git -C ~/gh/comma/pnw/pnw-pilot   ls-tree origin/3devpnw opendbc_repo
git -C ~/gh/comma/pnw/pnw-opendbc branch -a --contains <that-sha>
```
Per branch you care about: **behind origin -> fast-forward/reset local to origin. Ahead (unpushed) ->
push FIRST (GitHub must hold everything or it is not deployed, see PRE-DRIVE SYNC). Diverged (both) ->
stop and reconcile; never let a local branch carry a different history than its origin counterpart.**
A worktree sitting on an old SHA is stale, not "a version".

### THE MODEL (invariant — restored 2026-08-10)
`master-pnw` in each companion repo is the **single deploy source of truth**, and **every channel
pins a commit OF `master-pnw`**: `3devpnw` (car) pins the tip / latest promoted commit; `3testpnw`
(friends) and `3pnw` (release) pin older commits of `master-pnw` (promotion = bump a channel's
`opendbc_repo` pin forward to a newer `master-pnw` commit); `4devpnw` pins a known-good older commit.
**Verify the invariant whenever you touch deploy:** `git -C pnw-opendbc merge-base --is-ancestor
<channel-pin> master-pnw` must be TRUE for every channel. A channel pin NOT on `master-pnw` means the
invariant is broken — fix it before deploying.

### History: the 2026-08-10 divergence (fixed)
The channels had been pinning `angle2pnw-faithful2` (`d6f8024c`, the DEPLOYED faithful angle port)
while `master-pnw` (`8796ceaf`) carried a DIFFERENT, un-deployed angle line (`angle2pnw`/
`angleenable`); they diverged from ancestor `3f6fd4b0`, so `master-pnw` tip was NOT what ran on the
car. Back then a naive `push origin master-pnw` + pin bump to master-pnw tip would have **swapped the
car's angle implementation AND reflashed the panda** (`ford.h` differs). Reconciled 2026-08-10:
`master-pnw` force-moved onto the deployed faithful line + shadow-fix + VIN (`2d040baa`); old line
archived to `angleenable-archived`.

**RECONCILE (open TODO):** merge the deployed `angle2pnw-faithful2` into `master-pnw` (or retire the
divergent master-pnw angle line) so `master-pnw` == deployed again — otherwise every "ship an opendbc
change" step is a landmine.

**Ground truth is the DEVICE, not even origin:** `git -C /data/openpilot rev-parse HEAD` ==
`origin/3devpnw`, the `opendbc_repo` submodule pin matches, and `CarParamsPersistent.carFingerprint`
is the real car (see Verification).

## ⚡ CHANNEL MAP (2026-07-10 — auto-update is ON and e2e-validated)

| Branch | Role |
|---|---|
| **`3devpnw`** | **The car's channel.** Device checked out here; `UpdaterTargetBranch=3devpnw`, `DisableUpdates=0`. Ongoing dev (incl. Tesla opendbc/panda work) lands here. |
| **`4devpnw`** | **FROZEN known-good fallback** (`261cc6ad90`, the fully-validated 2026-07-10 state). Reinstall/reset target if opendbc/panda experiments break the car. Do not advance casually. |
| **`3testpnw`** | **The FRIENDS' install channel — NEVER experiment on it** (mistake made + reverted 2026-07-09). Promote only truly validated states. |
| `3pnw` / `pnwprod` | Release; untouched by day-to-day work. |

## 🔴 REVIEW BEFORE PUSH — non-negotiable (driver directive 2026-09-05)

**A review agent MUST have run before code is pushed.** Not before deploy, not before reboot —
**before `git push`**. Pushing to a channel branch is the ship action; the device auto-updates from it.

**The reviewer is GEMINI 4 CARBON — and only it** (owner directive 2026-12-17; supersedes Argon of 2026-10-19 and "Fable only",
2026-09-13): `scripts/gemini-review.sh --repo <path> --range <sha|range> [--focus "<text>"]`, run in the
background. **No more Fable reviews.** The script fails loudly if another model answers or the CLI errors;
a review that did not run is not a pass. Full policy — including Opus/Sonnet roles — in `~/gh/comma/docs/CODING-POLICY.md`.

**The review may complete asynchronously**: you may start the next coding task while it runs. What
you may NOT do is push before it has reported. Its verdict is final.

### Why this rule exists
- **2026-09-03:** `waysel2pnw` (`c8bfce5b6e`) shipped unreviewed. All 8 telemetry fields read `null`
  on the car — three separate defects, one of them an `except: pass` of the author's own that hid it.
- **2026-09-05:** SIX commits shipped unreviewed in one session (`overlayassert2pnw`, `lcramp2pnw`,
  `uploadanywifi2pnw`, `curvefloor2pnw`, `parkedlog2pnw`, `cargps2pnw`) — including C++ in the
  logging path and a change to a CAR PORT where a mistake makes `canValid` false and the vehicle
  undriveable. The driver had to ask "did you use a fable background review?" (the reviewer was Fable then; it is Gemini 4 Carbon since 2026-12-17) That is the failure
  this rule prevents.

### What to give the reviewer
The diff (`git show <sha>`), the surrounding code, the project rules it must hold the change against,
and **the specific claim you want tested** — the load-bearing safety argument, stated plainly. A
review told "check this commit" finds less than one told "the author claims X makes a missing CAN
message harmless; verify that, including the bus_timeout path."

### Also ask, every time
- Which test would FAIL if this change were reverted? If none, the change is untested.
- Which mutations survive? Report survivors rather than hiding them.

---

## 🔴 WIDE-CAMERA UPLOAD — quiet it for the deploy, re-arm it after (driver directive 2026-09-05)

`SkipWideCameraUpload` gates `ecamera.hevc` (the wide road camera — roughly HALF the video bytes the
device produces). It is `skipped-not-marked`: a skipped file never gets the `user.upload` xattr, so
flipping the toggle back makes those segments uploadable again with no bookkeeping and nothing lost.

**The rule — do this around EVERY deploy:**

| when | value | meaning |
|---|---|---|
| **BEFORE** you deploy / restart / reboot | `SkipWideCameraUpload=1` | wide-camera upload OFF — the device is not fighting a 30 GB video backlog while it fetches, builds and restarts |
| **AFTER** the deploy AND the device verifies healthy | `SkipWideCameraUpload=0` | wide-camera upload ON |

```bash
# before deploying
ssh comma@$COMMA_IP 'printf 1 > /data/params/d/SkipWideCameraUpload'
# after the deploy is verified healthy (see Verification below)
ssh comma@$COMMA_IP 'printf 0 > /data/params/d/SkipWideCameraUpload'
```

**No restart is needed either way** — `list_upload_files()` re-reads the param once per listing cycle
(`self._skip_wide = self.params.get_bool(SKIP_WIDE_PARAM)`), so the change takes effect within one
pass. Do NOT bounce the uploader for this.

**"Healthy" means the Verification section below actually passed** — manager PIDs stable (not
cycling), no exception in `tmux capture-pane -t comma -p`, `UnknownKeyName` count zero, params
seeded, UI up. Re-arming on a device that is crash-looping just adds upload load to a sick device.
If you cannot verify health, LEAVE IT AT 1 and say so — a deferred upload costs bandwidth, a wrong
"it's fine" costs the driver's trust.

> **Why this exists:** on 2026-09-05 `SkipWideCameraUpload` had been left at `1` long enough to
> accumulate 456 un-uploaded `ecamera.hevc` files (30.9 GB) while `/data` sat at 90% full. It was
> deliberate and correct as a bandwidth measure, but nothing ever turned it back on, and nothing
> surfaced that it was still engaged. Tying both flips to the deploy cycle means it is re-armed
> routinely by a step that already happens, instead of depending on someone remembering.
>
> **Report the state in your deploy summary either way** (CLAUDE.md Rule 2 — nothing fails
> silently). If you leave it at `1`, say so explicitly and say why; a silently-suppressed upload is
> exactly the failure this rule exists to prevent.

Interaction to know: pass 2 also needs `UploadLink.pause_reason()` to be None. Since `uploadpref2pnw`
(2026-12-26) that is a Wi-Fi in the list of preferred networks, only — the car's motion state is not
a factor. On a device still running the OLDER gate, pass 2 additionally needs parked-or-offroad, so
flipping to `0` while the car is driving will appear to do nothing until it parks.

---

## Deploy path 1 — AUTO-UPDATE (THE deploy path — including test deploys)

**Driver directive (2026-07-10): ALL deploys — including "just testing" new code on the device — go
through GitHub (push to `3devpnw`) followed by a reboot.** Do not scp/patch files onto the device to
try code out; the git checkout must stay == origin/3devpnw so every on-car state is reproducible and
the updater never fights manual edits. Path 2 below is for RECOVERY, not for shipping.

1. Commit on `3devpnw`, **Gemini-review** (see REVIEW BEFORE PUSH above), push.
2. The updater checks ~every **1.5 h**. Immediate: `pkill -HUP -f system.updated.updated`
   (SIGHUP = user-requested fetch; SIGUSR1 = check only).
3. Watch: `UpdaterState` → `checking...` → `finalizing update...` → `idle`.
4. **REBOOT-TIMING GOTCHA (cost a wasted reboot 2026-07-10):** do NOT reboot the moment
   `git -C /data/safe_staging/finalized rev-parse` shows the new SHA — `.overlay_consistent` is written
   LAST in finalize; a reboot before it lands makes launch SKIP the staging (updater self-heals and
   re-finalizes after boot, but the update didn't install). Reboot only when **`UpdateAvailable=1`
   AND `/data/safe_staging/finalized/.overlay_consistent` exists**.
   **SHORT-HASH MATCH GOTCHA (stalled two deploys 2026-08-12):** an auto-poll watcher that decides
   "finalized == my target" by string-matching an 8-char target against `git rev-parse --short`
   output (which this repo emits as **7 chars**, e.g. `3928a73`) will NEVER match, so the loop polls
   forever and never reboots even though the update is ready. **Match on the FULL sha prefix**
   (`git -C /data/safe_staging/finalized rev-parse HEAD` → `case "$FINFULL" in ${TARGET}*)`), not a
   guessed short length. Same fix for the "already-installed?" check on the live tree.
5. Reboot (or wait for the driver's next ignition-off) → swap runs → **build-on-boot** makes everything
   consistent (libparams_c.so for new keys, camerad C++, even the model compile — no manual rebuild steps
   on this path). Verify (section below).
- Validated through the updater 2026-07-09/10: LFS models arrive as REAL blobs (not pointers), tinygrad
  submodule content carried, param keys rebuilt, branch switches honored. Still unverified once: an
  update whose commit CHANGES a model LFS pointer — babysit the first one.

## Deploy path 2 — MANUAL (urgent fixes; also the rollback tool)

1. **Gate: deploy any time; REBOOT only when openpilot is DISENGAGED** — a live
   `selfdriveState.enabled == False` read in its own tool call (snippet at the top of this skill). Not
   parked, not stationary — disengaged is the only condition. Never restart while ENGAGED — that
   drops control mid-maneuver.
   - **EV-SPECIFIC NOTE (2026-07-16 incident) — only for when you genuinely need "is it parked"**
     (e.g. recording/upload questions, NOT the reboot gate): on the Ford F-150 Lightning, `IsOnroad` (0.11.3: `IsOffroad` inverted)
     is driven by the ignition/12V line (`docs/ONROAD-CHARGING.md`), which reads `1` even when the
     truck is PARKED and simply charging — routine on this car, indefinitely while plugged in; it also
     LAGS ~15 s after parking. **Never trust a verbal "I'm parked" or `IsOnroad`** for parked-ness —
     read `CarState.gearShifter`/`vEgo`, the actual signal:
     ```bash
     ssh comma@$COMMA_IP "source /usr/local/venv/bin/activate; PYTHONPATH=/data/openpilot:/data/openpilot/opendbc_repo timeout 5 python3 -c \"
     from openpilot.cereal.messaging import SubMaster
     import time
     sm = SubMaster(['carState']); t0 = time.monotonic()
     while time.monotonic() - t0 < 4:
         sm.update(100)
         if sm.updated['carState']:
             cs = sm['carState']
             print('gearShifter=', cs.gearShifter, 'vEgo=', cs.vEgo, 'standstill=', cs.standstill)
             break
     \""
     ```
     **This gear check is INFORMATIONAL, never the reboot gate — corrected 2026-09-03 by the owner.**
     The old text here said to proceed only at `gearShifter=park` / `vEgo ≈ 0`; that blocked
     legitimate work. Deploying is safe at any time, including mid-drive engaged (staging, `git fetch`,
     finalizing into `/data/safe_staging/finalized`, swapping a non-control binary like mapd). The
     REBOOT waits only for disengagement, and Claude does it (choreography rule above). Printing the
     gear is still useful so the log records what the car was doing.
2. `cd /data/openpilot && git fetch --no-tags origin 3devpnw && GIT_LFS_SKIP_SMUDGE=1 git reset --hard <sha>
   && git lfs pull` — **always skip-smudge + separate lfs pull**: smudge-during-checkout of the ~61 MB
   model OOM'd git on the 3X (`fatal: Out of memory, realloc failed`, 2026-07-08) and left a half-reset
   tree + stale submodule pin. `.lfsconfig` fetchexcludes the 1.7 GB `big_driving_supercombo.onnx`
   (USB-GPU-only; `git lfs pull --include big_driving_supercombo.onnx` if ever needed).
3. **If the delta bumps a submodule pin** (opendbc_repo/panda/tinygrad_repo/msgq_repo):
   `git submodule update --init <path>` — `reset --hard` does NOT update submodule content.
   (Host-side gotcha: `git add <submodule-path>` records the LOCAL worktree's checkout, silently
   clobbering a `git update-index --cacheinfo` pin — check out the intended commit in the submodule
   dir first.)
4. `find /data/openpilot -name '*.pyc' -delete`. If `params_keys.h` changed and you can't wait for
   build-on-boot: `PATH=/usr/local/venv/bin:$PATH scons -j4 openpilot/common/libparams_c.so` (else the restart's
   boot-build covers it). New key without rebuild → `UnknownKeyName` → UI crash-loop.
5. **Offline self-test in the venv** before restart: `Params().get_bool("<new key>")` + import the changed
   modules. venv is `/usr/local/venv` (`source /usr/local/venv/bin/activate;
   PYTHONPATH=/data/openpilot:/data/openpilot/opendbc_repo python3 ...`) — forgetting it =
   `No module named 'zmq'`.
6. Guards + restart: `sudo rm -rf /data/safe_staging/finalized; touch /tmp/booted;
   tmux kill-session -t comma; sudo systemctl restart comma`. `touch /tmp/booted` BEFORE the restart or
   comma.sh tap-resets the launch (recoverable: touch + restart; a real `sudo reboot` resets touch_count
   so cold reboots are safe). Note: with auto-update ON, removing `finalized` just discards staged work —
   the updater re-stages on its next cycle.
7. Note the device's checked-out branch is **`3devpnw`** — a manual reset to a different branch will be
   "corrected" by the next auto-update unless `UpdaterTargetBranch` is changed too.

## Shipping a driving-model update (lebowski-class)

The PORTING method (snapshot-port of commaai modeld, capnp minimal-delta, param audit) is
`docs/LEBOWSKI2PNW.md` — this section is only the DEPLOY mechanics:

1. Model onnx files are **git-LFS pointers**; `.lfsconfig` fetchexcludes the 1.7 GB
   `*big_driving_supercombo.onnx` (USB-GPU only — never needed on the 3X/comma-four class).
   **Standing rule: any future multi-GB model variant not used on our hardware gets added to
   `.lfsconfig` `fetchexclude` IN THE SAME COMMIT that introduces it** — otherwise every device
   (and every friend on 3testpnw) downloads gigabytes it will never load, over whatever network the
   update catches it on. Escape hatch if ever needed: `git lfs pull --include <file>`.
   A modeld change usually pairs with a **tinygrad_repo pin bump** — same ordering rules as any
   submodule (and the `git add <submodule>` clobber gotcha applies).
2. **Pre-reboot, verify the STAGED tree has REAL LFS blobs, not pointers**: the main supercombo is
   ~61 MB (`stat -c %s .../finalized/selfdrive/modeld/models/driving_supercombo.onnx` — a pointer
   file is ~130 bytes). The 2026-07-09 e2e validation confirmed the updater fetches LFS correctly,
   but an update whose commit CHANGES a model pointer is **still an unverified updater case — babysit
   the first one** (this check is exactly how).
3. **Expect a LONG first boot** (~4 min observed for lebowski): build-on-boot runs the tinygrad model
   compile → pkls. A silent spinner is compiling, not hung — check
   `ps -eo etimes,pcpu,args | grep -E "[s]cons|[b]uild.py"` before assuming failure.
4. Manual path (recovery only): `GIT_LFS_SKIP_SMUDGE=1 git reset --hard <sha> && git lfs pull` —
   smudge-during-checkout OOMs git on the 3X.
5. First drive after a model change: watch modeld frame drops + execution time (lebowski baseline:
   ~27 ms, 0% drops) and treat CES/VTSC tuning as suspect until re-validated — the tunes are
   calibrated against a specific model's behavior.

## Companion repos — pnw-opendbc / pnw-panda (real submodules, `master-pnw`)

`opendbc_repo` and `panda` are **real git submodules on ALL channel branches** (`3devpnw`, `4devpnw`,
`3testpnw`, `3pnw` — wiring aligned 2026-07-10), pinned by SHA. `.gitmodules` points at
`../pnw-opendbc.git` / `../pnw-panda.git` with `branch = master-pnw`; the relative URLs resolve
against the superproject origin → `github.com/dirkpetersen/pnw-{opendbc,panda}`. (The old
"work branches vendor opendbc/panda inline" claim is obsolete — don't act on it.)

- **The work branch in each companion repo is `master-pnw`** — Tesla-era opendbc/panda modifications
  land there. Local clones: `~/gh/comma/pnw/pnw-opendbc` and `~/gh/comma/pnw/pnw-panda` (checked out
  on `master-pnw`). `master-xnor` = xnor upstream mirror; each fork also has a `4devpnw` branch
  snapshotting the frozen-fallback pins. The pin may deliberately LAG the `master-pnw` tip (frozen
  validated state) — a pin behind tip is not an error. **⚠️ And the pinned SHA can be on a DIFFERENT
  branch than `master-pnw` entirely** — always `git -C pnw-opendbc branch -a --contains <pin>` to see
  which (see the 🔴 "KNOW WHAT'S ACTUALLY DEPLOYED" section up top). Verify the
  channel-pin-is-on-master-pnw invariant every time — it was broken 2026-08-10 (channels on a
  divergent `angle2pnw-faithful2`) and reconciled so `master-pnw` == deployed again.
- **Shipping an opendbc/panda change:**
  1. Commit on `master-pnw` in the companion repo and **`git push origin master-pnw` FIRST**. A pin
     not reachable from the pushed branch makes the device's `git submodule update --init` fail
     mid-update.
  2. Bump the pin in pnw-pilot: `cd opendbc_repo && git fetch origin && git checkout <sha> && cd ..
     && git add opendbc_repo` (checking out the intended commit first avoids the add-clobbers-pin
     gotcha above). Commit on `3devpnw`, Gemini-review, push.
- The updater runs `git submodule sync` + `update --init --recursive` + `foreach reset --hard` on
  every fetch (`openpilot/system/updated/updated.py:397`), so URL changes AND pin bumps flow through
  auto-update with no manual step.
- **A panda pin bump = a panda FLASH at next start** (pandad reflashes when the FW hash differs).
  Babysit the first one per era; a bad flash on the Raven is the matched-set/no-panda failure mode
  (memory `raven-matched-set-no-panda`). Keep the opendbc and panda pins a **MATCHED SET** — never
  advance one past compatibility with the other (`CAN_PACKET_VERSION_HASH` discipline).

## Panda SAFETY-C changes (steering/accel limits) — the strictest deploy (fordsafety2pnw, 2026-07-11)

Per-car safety RULES live in **`opendbc/safety/modes/*.h`** (moved out of the panda repo — `pnw-panda`
needs NO edit for a safety-mode change). But the panda FIRMWARE compiles them: `panda/board/can.h`
`#include`s `opendbc/safety/`, `panda/SConscript` uses `opendbc.INCLUDE_PATH`, and build-on-boot
rebuilds the firmware → **pandad reflashes the panda with the new safety at the next boot.** So an
opendbc-only safety edit still reflashes the panda.
- **Protocol/matched-set check FIRST:** the CAN version hash keys off `opendbc/safety/can.h`. If you
  changed ONLY a mode file (e.g. `ford.h`) and not `can.h`, the protocol hash is unchanged → no
  panda↔pandad matched-set break, contained reflash. If you touched `can.h`/declarations broadly,
  treat it as a matched-set event.
- **The controller/safety coupling trap:** if the new controller sends signals the OLD panda safety
  blocks (e.g. 4-signal lateral's nonzero `curvature_rate`), a pin bump that DOESN'T reflash the panda
  = lateral goes DEAD (panda TX-block). Verify the reflash actually happened post-boot.
- **MANDATORY gates before shipping safety C:**
  1. Compiled safety suite green: `cd pnw-opendbc && uv run python -m pytest opendbc/safety/tests/test_<brand>.py -q` (compiles the C, replays CAN — the real gate). Full suite: `.../tests/ -q`.
     Note: the MISRA-mutation test is RED on master-pnw baseline (pre-existing tesla_legacy/mg C) — ignore that one, it's not yours; diff against a clean checkout to be sure.
  2. **Tesla proof:** `git diff master-pnw -- 'opendbc/safety/modes/*tesla*'` must be EMPTY (0 lines).
  3. Tests must PIN the safety guarantee, not the feature: a hole-closing test asserts the panda
     BLOCKS the bad case (e.g. `test_reset_latch_blocked_when_disengaged` — arm latch engaged,
     disengage, prove a nonzero steer command is still blocked). Never write a test that pins a hole
     ("allowed even with controls_allowed=False") — rewrite the C.
  4. Gemini 4 Carbon adversarial review of the safety diff.
- **Ported safety is NOT validated safety.** BluePilot's road-validated `ford.h` FAILS its own CI
  suite and shipped a `controls_allowed` bypass (the reset latch, ~permanently armed when disengaged
  because openpilot sends neutral frames continuously while off). We hardened it (gate the latch on
  `controls_allowed`) — feature preserved, hole closed. Audit any ported safety for `violation=false`
  paths that skip the disengaged-steering / value / controls_allowed checks.
- **DEPLOY GATE (never auto-flash steering safety) — the ONE exception to the disengaged-only reboot
  gate (owner, 2026-09-22):** truck STOPPED + in Park (verify via carState
  vEgo≈0/gearShifter, not just IsOnroad), engine on, driver in the seat ready to take over, safe
  low-traffic area. Stage → reboot (parked) → the panda reflashes → **verify BEFORE driving**:
  `pandaStates` alive, `safetyModel` correct, `faultStatus none`, no blocked-TX flood, fingerprint
  intact. Then a low-speed controlled first drive. Rollback = restore the pre-safety opendbc pin
  (`backup-<ts>-working-preFordSafety` / `4devpnw`) + reboot; the panda reflashes back to the old
  safety.

### Python-side lessons from the same deploy (the numpy crash day, 2026-07-11)

- **Fork-lineage type trap (cost 3 crashed drives):** BluePilot's BASE `carcontroller.py` casts
  `float()` on every capnp actuator assignment (`new_actuators.curvature = float(...)`) because its
  lateral math returns `numpy.float64`; STOCK openpilot doesn't cast (its math never produces numpy).
  Porting BP's numpy-producing module into a stock-assignment controller = capnp
  `KjException: unsupported type numpy.float64` → card dies. **When porting a feature between forks,
  diff the BASE file lines around the integration point too** (BP is sunnypilot-based which is
  openpilot-based — each layer may have quietly changed "unrelated" lines the feature depends on).
- **Crashes gated on MOTION, not engagement:** the 4-signal path computes live curvature every frame
  even disengaged (bumpless-transfer). At standstill everything is a clean `0.0` — so parked manual
  runs, desk runs, and `test_car_interfaces` (fuzzes at vEgo=0) all pass while the car crashes the
  moment it MOVES. Validate motion paths at speed: the engaged-path smoke test
  (`pnw-opendbc opendbc/car/ford/tests/test_engaged_smoke_pnw.py`) sweeps vEgo × curvature engaged
  AND asserts the 4-signal path is ACTIVE (`ci.CC._latext is not None`) — without that assert, a
  cereal/msgq-less environment silently falls back to stock and green-lights untested code. Dev box
  needs `scons -u msgq/ipc_pyx.so` built in pnw-pilot for the test to exercise the real path.
  **This test is now a mandatory gate for any Ford carcontroller/lateral change.**
- **A ported feature must never take down the car interface:** wrap the feature's per-frame update
  in try/except → `carlog.exception` once → permanently fall back to the STOCK path for the drive
  (`self._latext = None`). Assist survives, no canError, traceback preserved. PROVE the fallback by
  fault injection before shipping (inject a raising stub, assert stock path resumes).

### Crash forensics on this fork (why the traceback was lost for 6 hours)

- This xnor-era manager **discards child stderr** and **does not restart crashed processes** (only
  `restart_if_crash=True` procs — `ui`, and now `card`). A card crash = permanent
  `processNotRunning` + "Unknown Vehicle Variant" (this fork's wording for the **canError** alert)
  for the rest of the drive, with NO traceback anywhere.
- Mitigations now in tree: `card.py` main is wrapped → any fatal exception lands in swaglog as
  `"card: fatal crash"` (grep that FIRST when card is down: `strings /data/log/swaglog.* | grep -A25
  "fatal crash"`), and card has `restart_if_crash=True`.
- The tmux pane is useless for tracebacks: manager prints the full process list EVERY loop, flooding
  ~7k lines of scrollback in minutes.
- Symptom cluster during a crash-restart wave: `canError` ("Unknown Vehicle Variant") +
  `locationdTemporaryError` + `selfdrivedLagging` together usually mean a process died and respawned,
  NOT a CAN/GPS hardware problem — check `managerState` DOWN list before chasing wiring.
- `safetyModel=elm327` for the first ~30-60 s after boot/ignition = the FW-query fingerprint phase,
  flips to the car's safety on its own. Not an error; don't react to it.

## opendbc/panda pin-bump discipline (born 2026-07-10 — the MG_ZS→MOCK dashcam incident)

A pin bump ships EVERY commit between the pins, not just yours. The audit rule that failed and its
replacement:

- **"Different brand = inert for our cars" is FALSE.** Brand code (carstate/interface) only runs for
  the matched car, but several opendbc registries are GLOBAL — every platform in them participates in
  every car's behavior: **`FW_VERSIONS`** (fingerprint matching — all platforms are candidates for
  every car), **`opendbc/safety/modes/*`** (compiled into the panda firmware → hash change → reflash),
  **`torque_data/*.toml`**, shared DBC files. Audit ride-along commits against these, not just
  against "does it touch tesla/ford dirs".
- The incident: xnor's `CAR.MG_ZS: {}` — an EMPTY placeholder in `FW_VERSIONS` — had zero ECUs to
  invalidate it, so it **exact-matched every car on Earth**; every fingerprint became ambiguous
  (`{MG_ZS, real car}` → no unique match → MOCK/dashcam). Guard added in `2236bcd5` (empty FW record
  never matches), but the audit rule stands.
- **MANDATORY pre-reboot smoke test for ANY pin bump that touches opendbc** — run against the STAGED
  tree, takes 5 s, offline, catches every matcher/DB regression for our fleet:
  ```bash
  ssh comma@<ip> 'source /usr/local/venv/bin/activate; F=/data/safe_staging/finalized;
  PYTHONPATH=$F:$F/opendbc_repo python3 - <<EOF
  from opendbc.car.structs import CarParams
  from opendbc.car.fw_versions import match_fw_to_car
  fw = CarParams.CarFw(ecu=CarParams.Ecu.eps, address=0x730, bus=0,
                       fwVersion=b"SX_0.0.0 (99),SR013.7", brand="tesla")  # the Raven EPS answer
  exact, m = match_fw_to_car([fw], "00000000000000000")
  assert m == {"TESLA_MODEL_S_HW3"} or str(m).find("TESLA_MODEL_S_HW3") >= 0 and len(m) == 1, m
  print("fingerprint smoke test OK:", m)
  EOF'
  ```
- **Raven fingerprint facts** (so healthy output is recognizable): it matches on a SINGLE ECU —
  eps `0x730`, `b'SX_0.0.0 (99),SR013.7'` — so `fw: 1` is NORMAL, `carVin` all-zeros is NORMAL,
  `fingerprintSource: fw` is the good path. `source: can` on a MOCK means FW matching fell through.
- **The FW cache hides matcher regressions for WEEKS.** Every normal drive fingerprints from
  `CarParamsCache`, so "it's been detecting fine" is NOT evidence the matcher works — the full query
  only runs when the cache is lost (which is exactly when you least want a surprise). Hence the
  offline smoke test above, which exercises the matcher directly.
- **ECU-wake quirk:** a cold Raven's ECUs may not answer the first query round (it wakes them; the
  second round answers — `fingerprint.sh` docs). A failed fingerprint costs nothing since the
  never-persist-MOCK fix — recovery is simply an ignition cycle with the car awake.
- **Forensics triage for "car not recognized"** (this cracked the incident in minutes): compare the
  three CarParams snapshots — `CarParams` (this session), `CarParamsPersistent` (what offroad UI
  shows), `CarParamsPrevRoute` (last good) — print `carFingerprint | fingerprintSource | carVin |
  len(carFw)` and the raw `carFw` entries. Identical FW bytes between good and failing sessions =
  matcher regression (test `match_fw_to_car` directly); missing/short FW list = query problem (check
  pandaStates: both pandas present, `faultStatus: none`, aux `blackPanda` connected).

## Device access
- **Find the device FIRST via the CloudWatch locator, don't probe/sweep** (roams WiFi segments; guest
  networks have client isolation): `aws --profile dipeit logs filter-log-events --region us-west-2
  --log-group-name /aws/lambda/comma-uploader-api --filter-pattern CLIENT_IP
  --start-time $(( ($(date +%s)-3600)*1000 )) --query 'events[-1].message' --output text`
  (uploader self-reports `local_ip` on every upload_url request). Recent Lambda hits also prove
  "manager is up" without SSH (uploader only runs under manager).
- Common IPs: home `192.168.13.154`, iPhone hotspot `172.20.10.10` (port 22), work/roaming `10.16.x.x`
  (changes constantly). Car-powered: car off = device off. Cell dead zones on mountain passes.

## build-on-boot model
`launch_chffrplus.sh`: if `prebuilt` is absent, boot runs `build.py` (scons, `CacheDir
/data/scons_cache`) BEFORE manager. We run with `prebuilt` removed permanently. Costs: no-op boot
seconds; params_keys.h ~1-2 min; `openpilot/cereal/*.capnp` or camerad C++ = WIDE rebuild; a driving-model change
adds the tinygrad model compile (~4 min total observed for lebowski). **A long-silent boot pane showing
the spinner (`gbm_create_device`) usually means scons/compile is running — check
`ps -eo etimes,pcpu,args | grep -E "[s]cons|[c]lang|[b]uild.py"` before assuming a hang.**
**Build FAILURE shows the text.py screen**: `ps | grep "text.py openpilot failed"` → read the FULL error
with `cat /proc/<pid>/cmdline | tr '\0' ' '` (the real scons error is at the END, after pages of
SyntaxWarnings).

## Verification (after either path)
HEAD == expected sha + expected BRANCH; `tmux capture-pane -t comma -p | grep -ci "got taps"` == 0;
manager/ui/uploader/mapd up with GROWING etimes; zero `UnknownKeyName`; new params resolve; feature
smoke-test. Parse errors properly — `strings` splits long JSON lines, so grep-count "Traceback" matches
fragments; pipe through `python3 json.loads` filtering `levelnum>=40` / `exc_info` per daemon instead.

**CAR RECOGNITION — MANDATORY, the deploy is NOT done until it passes (driver directive 2026-07-10):**
after every deploy+reboot, log back in and verify the car is still detected. With the car powered ON
(ignition/READY — `card` only fingerprints onroad):
```bash
python3 -c "from opendbc.car.structs import car
cp = car.CarParams.from_bytes(open('/data/params/d/CarParamsPersistent','rb').read())
with cp as p: print(p.carFingerprint, len(p.carFw))"   # in the device venv, PYTHONPATH set
```
Must print the real platform (`TESLA_MODEL_S_HW3` / `FORD_F_150_LIGHTNING_MK1`) with a healthy FW
count — **`MOCK` = dashcam mode = FAILED; keep fixing until detected.** Known failure mode: a deploy
reboot while the car sleeps + the driver waking the car mid-boot races the FW query → ~1 FW answer →
MOCK (happened 2026-07-10). Recovery: car fully awake → cycle ignition so card re-fingerprints (the
MOCK cache is skipped by `car_helpers`' `brand != "mock"` check; a fresh query runs). The
never-persist-MOCK fix in `card.py` keeps a flaky read from overwriting the good
`CarParamsCache`/`CarParamsPersistent`, but the CURRENT session still runs passive until re-fingerprinted.

## Verification gotchas (each cost real time)
- **`pgrep -f <pat>` self-matches your SSH command**; use `ps -eo pid,etimes,cmd | grep '[m]apd'`
  (bracketed first char). Processes run as DOTTED MODULES (`system.loggerd.uploader`), not `.py` paths.
- **Empty-grep awk false positive**: `ps | grep X | awk '{exit ($1>=60)?0:1}'` exits **0 when grep
  matches nothing** (awk never runs the block) — a wait-loop on that "succeeds" while the process
  doesn't exist. Require a non-empty match count AND the etimes condition.
- **`grep … | head … && echo FOUND` FALSE-POSITIVE (cost time on the lanecenter2pnw deploy 2026-08-10):**
  a pipeline's exit status is the LAST command's. `grep -rl "UnknownKeyName" /data/log | head -1 && echo
  "FOUND (bad)"` prints "FOUND" **even when grep matches nothing**, because `head` exits 0 on empty
  input and masks grep's exit 1 — so a perfectly healthy deploy looks like it's crash-looping (and a
  false "crash detected" can trigger a needless rollback, its own hazard). **Never gate a bad-condition
  check on `grep | head && echo`.** Check the CROSS-DAEMON COUNT instead and treat 0 as clean:
  `grep -rc "UnknownKeyName" /data/log 2>/dev/null | awk -F: '{s+=$2} END{print s+0}'` → must be `0`.
  (Or `grep -rq … ; echo $?` — but with `set -o pipefail` OFF, keep the count out of any pipe.) Then
  corroborate liveness directly: `get_bool("<newkey>")` returns without raising, and ui/manager hold
  the SAME pid over ~5 s. A key that greps "missing" but whose `get_bool` succeeds = a stale BOOT-WINDOW
  log line (old `libparams_c.so` briefly live while new `toggles.py` loaded), not a live fault.
- **`pkill` a manager child ≠ it comes back**: plain `PythonProcess` entries (e.g. `uploader`) are NOT
  restart-on-crash — pkill leaves them dead until a full comma restart. (And `pkill -f` of a pattern
  contained in your own ssh command kills your shell mid-script.)
- **Crash-loop check**: `grep -c "starting python <module>"` newest swaglog — a few starts in ~3 min =
  boot settling; dozens = loop. Onroad-only crashers (e.g. `Widget._layout` shadowing) never show in
  offline import tests.
- **mem params (`/dev/shm/params`) still need registration in `params_keys.h`**; fast-updating ones →
  `CLEAR_ON_MANAGER_START`. Reading a PERSISTENT key from the mem store returns False forever.
- **soundd is safety-critical**: only guarded, isolated additions; deploy sound changes WITH the user
  (can't audio-verify remotely).
- **mapd boot-wedge** = usually INCOMPLETE OSM data; completing the WA/OR/ID download fixes it.
- Map DATA (`/data/media/0/osm`) + caches (`/data/pnw/location/`, incl. the police-proxy KEY file that
  must never enter the repo) live OUTSIDE the tree and survive resets; a FACTORY reset wipes them.

## Recovery
UI/params crash-loop: `sudo systemctl stop comma`, manually deploy a known-good sha (path 2), restart.
Bricked-feeling ~3-min warm-reboot loop = params/UI mismatch (see memory `params-mismatch-reboot-loop`).
Catastrophic (opendbc/panda era): reinstall from the frozen **`4devpnw`** fallback. AGNOS sshd is
independent of comma.service — SSH survives everything above.

See also: `~/gh/comma/docs/DEVICE-STATE.md` (param registry + channel map), memory notes
(`auto-update-blocked-finalize-no-build` = the validated updater posture, `device-locator-cloudwatch`,
`params-mismatch-reboot-loop`, `device-manager-restart-tmux`).
