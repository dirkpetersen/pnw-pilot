---
updated: 2026-10-01
status: current
---

# Toggle conventions (`toggles2pnw`)

Owner rule, 2026-10-01. Applies to every **pnw** toggle in `selfdrive/ui/layouts/settings/toggles.py`.
Stock openpilot toggles keep their stock semantics (see the audit table) and are not changed by this rule.

## The rule

1. **The default operational state of every toggle is OFF.** A toggle that is OFF means "the shipped behaviour".
   Only a **non-default** setting turns a toggle ON. So most pnw toggles are *opt-out* toggles: a feature that runs by
   default gets a toggle named **`Disable X`** or **`No X`**, and ON means "the driver switched the feature off".
2. **The param default in `common/params_keys.h` is `"0"`** for every bool toggle. A param whose default is `"1"`
   is a violation of the rule (the toggle would show ON in the default state).
3. **Status text shows the live state.** If a toggle governs a service with an observable state (Tailscale), the row
   shows that state in words (`connected`, `disconnected`, `unconfigured`, `connecting`, `installing`, `error ...`), not just a switch.
4. **Car-specific toggles are greyed on the other car, never hidden**, with a short reason in the description
   (for example `Ford F-150 Lightning only`). Greying is **by capability** (`PnwVehicle`), never by fingerprint, and it
   is **display only**: the stored param is never written by the greying. The device moves between a Tesla and a
   Lightning; a clamp that persisted a value would silently rewrite the setting for the other car.
5. **Unknown car** (nothing was ever fingerprinted, so there is no last-known `CarParams`): **everything is enabled.**
   The owner must be able to set troubleshooting toggles while the device sits parked at home. See "Unknown car" below.

## How to add a toggle

1. `common/params_keys.h`: `{"DisableX", {PERSISTENT, BOOL, "0"}}`. Rebuild `params_pyx.so`
   (`scons -u -j$(nproc) common/params_pyx.so`); defaults seed only at manager start, and a missing key raises
   `UnknownKeyName` in the UI (the UI hides a toggle whose key is unregistered rather than crash-looping).
2. `DESCRIPTIONS["DisableX"]` in `toggles.py`: say what runs **by default**, then "Turn this ON to disable it".
3. A `self._toggle_defs["DisableX"]` entry `(title, description, icon, needs_restart)`. Title `Disable X` / `No X`.
   A plain `toggle_item` with a description is fine; only an `action_item` combined with a description is
   non-tappable (raylib trap).
4. Car-specific? Add one row to the module-level `CAR_GATED` table in `toggles.py` (param, capability predicate, reason). `_update_toggles` applies it; rows with no extra logic also need their param added to the small enable loop there.
5. Read the param where the feature runs. Controllers re-read at about 1 Hz so no restart is needed; if a read fails,
   keep the **default** behaviour (the feature runs) **and log** it (Rule 2).
6. A test: default value, the reader, the greying row, and a mutation check of the new branch.

## Caveats

- **Two-param bridge.** `NoFordAngleSteering` is the only param the driver sees. The opendbc side
  (`opendbc/car/pnw_vehicle.py`) still reads the older positive-sense `FordAngleLateral`, so `toggles.py` and
  `system/manager/manager.py` mirror it (`FordAngleLateral = not NoFordAngleSteering`). Do not add new bridges: read the
  new param directly. When a pin bump moves the opendbc reader, delete the mirror.
- **Renaming/inverting a param does not migrate the stored value.** A stale param file for a key that is no longer
  registered is **DELETED at manager start** (the manager's clear_all removes unregistered files), and the new key seeds to its
  default. State the migration decision in the commit and make sure no code path still reads the old key. toggles2pnw
  (verified read-only on the owner's device: `FordSignSpeedLimit=1`, `TailscaleEnabled=1`): no migration needed, behaviour
  identical. **One hazard:** any device that had `FordSignSpeedLimit=0` (camera off) gets the camera back ON; the manual step
  is to set `DisableFordSignSpeedLimit=1`. Likewise a `TailscaleEnabled=0` device becomes enabled (inert without a key).
- **`needs_restart` toggles** request an onroad cycle; avoid for troubleshooting toggles where possible.
- **Convenience CAN TX rule (Ford).** Anything the comma **writes** to the Ford over CAN that is not driving control
  (Pro Power re-arm today; any future chime, tailgate or body-comfort write) must be gated by
  `DisableFordConvenience`. Details and the inventory: "Disable Ford Convenience Features" below.
- The multi-button selectors (`CESMode`, `RainMode`, `AutoSpeedReduce`, `DmMode`, `LongitudinalPersonality`) are INT
  params, not bool toggles; the polarity rule does not apply to them.

## Car graying and the unknown car (implemented)

- One table, `CAR_GATED` in `selfdrive/ui/layouts/settings/toggles.py`: `param -> (capability predicate on PnwVehicle,
  reason)`. `car_gate(veh, param)` is the pure function behind it; `_update_toggles` applies it. Rows today:
  `DisableCoopSteer` (Tesla), `NoFordAngleSteering`, `DisableFordSignSpeedLimit`, `DisableEverDrive`, `DisableFordConvenience` (Lightning), `DisableMapdCarGps` (Lightning and Tesla HW3, `PnwVehicle.car_gps`), `DisableFordLaneChangeDisplay` (Lightning), `DisableGasSpeedHold` (Tesla with openpilot longitudinal), `DisableSetSpeedAssist` (openpilot longitudinal control), `DisableSmoothSpeedControl` (Lightning with openpilot longitudinal, `smooth_long_p`), `DisableFordSmootherBrakeLights` (the same cars, `motor_first_braking`), `DisableAutoStart` (openpilot longitudinal control, `auto_start`), `KeepSafeStopDistance` and `DisableSteadyFollowing` (Lightning with openpilot longitudinal, `truck_gap`), `StartInAutomaticMode` (openpilot longitudinal control),
  `NudgeForLaneChange` (both cars), `DisengageOnBrake` (both cars, plus its MADS-panda condition). The reason is
  appended to the description (`Greyed out: Ford F-150 Lightning only.`).
- Greying is **display only**. The stored param is never written by it. Two older forced *displays* are kept as they were
  (the angle-steering row paints ON, and clears the inert `FordAngleLateral` mirror, on a known non-Lightning car).
- **Unknown car**: `ui_state.CP` comes from the persistent `CarParamsPersistent` param (not the onroad-cleared
  `CarParams`), so while parked at home it is the **last-fingerprinted** car. `PnwVehicle.car_known` is False when it is
  `None` (never fingerprinted), the fingerprint is empty or the brand is `mock`; then **every row is enabled and no
  display is forced**, so troubleshooting toggles can always be set.
  A *known* car without the capability (a third car) is greyed.

## Disable Ford Convenience Features (`DisableFordConvenience`)

A troubleshooting switch (default OFF, no restart): ON = the comma transmits **nothing** on the Ford CAN bus that is not
driving control. The row is greyed off the Lightning (`PnwVehicle.ford_convenience`), as every car-specific row. Owner 2026-12-28: this ended his
exception of 2026-10-04, when the row was operable on every car. The stored value is kept.

**Why the first start is clean (traced, `test_convenience_toggle_pnw.py`):** `CarController.__init__` builds the `ConvenienceGate`
and immediately calls `_conv_disabled()`. The gate's `_read_at` starts `None`, so that first call reads the persistent param
(`/data/params`) synchronously, not after the 1 Hz interval. With the param persisted ON the armer is never constructed, so no
`0x455` goes out on any cycle. Even with the param OFF the armer's own settle delay (`PPO_SETTLE_S`, 8 s) means the first frame
is at least 8 s after the first `update()`. Residual, by design: if the first read FAILS (store unreadable) or the gate cannot be
built, the features run (fail-open) and the failure is logged loudly.

**Inventory of non-driving CAN writes the comma makes on the Ford (2026-10-01, pin `c602973c`):**

| What | Where | Gated now |
|---|---|---|
| **Pro Power Onboard re-arm**: the `0x455` "ON" press, at a standstill, once per ignition and again every 15 min, verified, at most 3 presses per window; payload and `!vehicle_moving` also pinned in the panda | `opendbc/car/ford/carcontroller.py` -> `lightning_extra_pnw.ProPowerArmer` | **yes** |

That is the complete list. Searched: the Ford carcontroller, `lightning_extra_pnw.py`, `everdrive_pnw.py` (read only, no TX),
every `sendcan` publisher in the tree. **There is no tailgate or chime CAN write today**: the tailgate/fob chime and the
ajar chime are As-Built (FORScan) configuration, not comma TX (see the separate CANbus effort's notes); the comma's own
chimes (engagement sounds, `madsquiet`) are on-device audio, not CAN. The manual UDS diagnostic tools in the CANbus effort
(As-Built reads) are run by hand with openpilot stopped and are not a background write.

**Not gated, on purpose (driving control, never behind this toggle):** steering/lateral (LKA/LMC frames), ACC and
longitudinal, cruise-button taps (ICBM SET+/-, auto-resume), MADS, and the HUD/alt-experience frames (LKAS-UI, ACC-UI).

**How the flag reaches opendbc:** the persistent param `DisableFordConvenience`, read by `ConvenienceGate`
(`lightning_extra_pnw.py`) at about 1 Hz with `Params().get_bool` (same runtime-guarded `openpilot.common.params` import the
other Ford pnw features use). **Takes effect within about a second, no reboot.** ON: the armer is not constructed (or is
dropped), so nothing is sent and nothing is armed; OFF again: a fresh armer. **Rule 2:** the first time the toggle is seen ON
the controller logs once `Ford convenience features are DISABLED`; a failed read keeps today's behaviour (the features
run) and logs `DisableFordConvenience unreadable ... keep RUNNING` (first failure, then at most once per minute); a gate that
cannot be built logs and leaves the features running.

**Rule for the future:** ANY new convenience write to the Ford over CAN (a chime, a tailgate or body-comfort write, a keep-alive)
MUST be gated by `ConvenienceGate` and listed in the table above. A new convenience TX that ignores this toggle defeats its
purpose, which is to rule the comma out when something odd happens on the truck. Never put driving CAN behind it.

## Behaviours worth knowing

- **Disable Remote SSH, ON:** the row can read `disconnected` for up to 30 s before the daemon's next tick actually stops
  `tailscaled` (same delay as before the inversion). There is no leftover-process scan while the device is `unconfigured`.
- **Convenience toggle ON then OFF builds a fresh armer:** the 3-press budget and the 15-min window reset and it presses again
  about 9 s later at any standstill, including in Drive and engaged at a red light. It is rate-limited only by how fast the toggle is
  flipped; a card restart behaves the same. The setting is persistent: it stays ON while the device sits in the Tesla (where the row is
  greyed), and Pro Power is not re-armed the next time it is in the Lightning until it is turned OFF.
- **Read failure of `DisableFordConvenience`** (opendbc side): before any successful read the features run (fail-open, logged); after
  a successful read the last good value is kept, so a transient read error cannot re-enable CAN writes during troubleshooting.
- **No network link** (Tailscale row) means two consecutive `NetworkType.none` reads (about 60 s) -- also what a NetworkManager read
  timeout looks like; a single read changes nothing and a running `tailscaled` is never stopped for it.

## Audit (2026-10-01, `origin/3devpnw` at `788010a427`)

Bool toggles in `TogglesLayout._toggle_defs`. "Default" is the `params_keys.h` value.

### pnw toggles

| Param | Default | Car | Complies | Note |
|---|---|---|---|---|
| `HideCESDebug` | 0 | both | yes | opt-out (hide) |
| `Ces2Core` | 0 | both | yes | opt-in experiment, OFF = shadow |
| `CESTurns` | 0 | both | yes | opt-in experiment |
| `NudgeForLaneChange` | 0 | Tesla + Lightning (greyed elsewhere) | yes by polarity | ON = non-default (require nudge); name is positive |
| `DisengageOnBrake` | 0 | Lightning + Tesla with MADS panda (greyed otherwise) | yes by polarity | ON = stock behaviour; name is positive |
| `DisableLaneCentering` | 0 | both | yes | |
| `DisableCoopSteer` | 0 | Tesla only (greyed on Lightning) | yes | |
| `NoFordAngleSteering` | 0 | Lightning only (greyed) | yes | two-param bridge |
| `TailscaleEnabled` | 0 | both | **NO** | feature OFF by default; ON = default behaviour wanted. Fixed in phase 1 -> `DisableTailscale` (no migration; old key removed; see TAILSCALE.md) |
| `NoSpeedLimitDisplay` | 0 | both | yes | |
| `FordSignSpeedLimit` | **1** | Lightning only (greyed) | **NO** | default ON. Fixed in phase 1 -> `DisableFordSignSpeedLimit` (default 0; behaviour unchanged by default; description tells the owner to turn it ON in BC / km/h countries until the camera's km/h limit is measured; honest scope: mainland BC already resolves to Canada = camera off, and in the residual bbox holes (Prince Rupert/Stewart AK, Windsor MI, Niagara NY) the toggle protects only while a MAP limit exists, because the no-map branch of `sign_limit.py` runs before `use_camera`) |
| `RefreshLocationMap` | 0 | both | yes | momentary action, greyed when no map here |
| `DisableLocationServices` | 0 | both | yes | |
| `EvIncludeLevel2` | 0 | both | yes | opt-in sub-option |
| `DisableEverDrive` | 0 | **Lightning only, but NOT greyed on the Tesla before phase 2** | yes | greying added in phase 2 (`PnwVehicle.everdrive`, display only) |
| `DisableJetlink` | 0 | opt-OUT (jltoggle2pnw, owner 2026-12-27): OFF = with a computer on the USB-C port the big driving model steers and brakes when it is ready, inside rails around the small one (see `JETLINK2PNW.md`, `JLSWITCH2PNW.md`). ON = no process, no USB change, no JL mark. Replaces `Jetlink`, `JetlinkDrive` and `JetlinkSwitchTest`. Lightning over USB, Tesla Model S HW3 over a network adapter on a USB hub (`PnwVehicle.jetlink`, `teslanet3pnw`) | yes | onroad only in Park at standstill with openpilot and MADS off, tested again at the tap, no confirmation; the row says who drives and when to plug in the computer; a second lock in the process start condition, because the param is stored across cars |
| `DeferHDVideoUpload` | 0 | both | yes | opt-in |
| `DisableUploads` (uploadsdefault3pnw, 2026-12-30) | 0 | both (never greyed) | yes | opt-out of every upload of the user's data, which runs by default; replaces the opt-in `UploadMyDrives` (2026-12-28, no migration). Not set = uploads run; a read that FAILS = nothing is sent until it works again (exception to rule 5 of "How to add a toggle": the user may have opted out); the title shows the state, a refusal of the server and how many files wait; no restart; see UPLOADPREF2PNW.md |
| `DisableFordSignSpeedLimit` (row "Disable Car Speed Limit" since teslalimit2pnw, 2026-12-30) | 0 | Lightning and Tesla HW3 (greyed elsewhere, `camera_speed_limit`) | yes | opt-out of the car's own speed limit; one toggle for both cars, the key keeps its old name. ON: on the Tesla its limit is not used at all; on the Lightning the sign is still used where the map has no limit; see [TESLALIMIT2PNW.md](TESLALIMIT2PNW.md) |
| `DisableMapdCarGps` (mapdcargpsdefault2pnw, 2026-10-04) | 0 | Lightning and, since teslagps2pnw, Tesla HW3 (greyed elsewhere, `car_gps`) | yes | opt-out of the car-GPS-for-maps relay, which is ON by default; replaces `MapdUseCarGps` (default 0, no UI); gates only the START of the relay, applies at the next start of the comma |
| `DisableFordConvenience` (new, phase 3) | 0 | Lightning only (greyed elsewhere, `ford_convenience`; since 2026-12-28) | yes | troubleshooting switch, see below |
| `DisableCurveDbAutoInstall` (curvedbpull2pnw, 2026-10-19) | 0 | both, device-wide (never greyed) | yes | opt-out of the device pulling the approved curve-DB table; the row shows the live `CurveDbAutoInstallStatus`; see CURVEDB-AUTOINSTALL.md |
| `DisableGasSpeedHold` (gashold2pnw, 2026-12-24) | 0 | Tesla with openpilot longitudinal (greyed elsewhere, `gas_speed_hold`) | yes | opt-out of holding the release speed after gas during a speed-limit slowdown |
| `DisableSetSpeedAssist` (ssaactive2pnw, 2026-12-24) | 0 | openpilot longitudinal: Tesla, Lightning with Alpha Long (greyed with stock ACC, `op_long`) | yes | opt-out by design (owner 2026-12-24): by default the plan speeds up toward the set speed in Experimental; unreadable = no lift until it can be read again (it speeds the car up); every car logs the lift whatever the toggle says |
| `DisableSmoothSpeedControl` (wheelnoise2pnw, 2026-12-26) | 0 | Lightning with Alpha Long (greyed elsewhere, `smooth_long_p`) | yes | opt-out of the smoothed P term in `longcontrol.py`; read at 1 Hz, moves over 1 s, no restart; the row shows what controlsd runs; see WHEELNOISE2PNW.md |
| `DisableFordSmootherBrakeLights` (brakelamp2pnw, 2026-12-26) | 0 | Lightning with Alpha Long (greyed elsewhere, `motor_first_braking`) | yes | opt-out (owner 2026-12-26, was the opt-in `FordSmootherBrakeLights`, not migrated): by default the motor slows alone while it can, the brake bit comes later; unreadable or damaged = the stock rule, not the default (it changes when the brakes come); read at 1 Hz by the Ford carcontroller, no restart; the row shows what it runs; see BRAKELAMP2PNW.md |
| `DisableAutoStart` (autostart2pnw, 2026-12-26; every car since autostartall3pnw, 2026-12-28) | 0 | openpilot longitudinal: Tesla, Lightning with Alpha Long (greyed with stock ACC, `auto_start`) | yes | opt-out: by default the car starts by itself from a stop; unreadable or damaged = off, not the default (it moves the car); read at 1 Hz by plannerd, no restart; the row shows the live state; see AUTOSTART2PNW.md |
| `DisableFullStop` (fullstop3pnw, 2026-12-29) | 0 | openpilot longitudinal: Tesla, Lightning with Alpha Long (greyed with stock ACC, `op_long`) | yes | opt-out: by default the car stops completely where it would roll on at walking pace, then drives on slowly; unreadable or damaged = off, not the default (it moves the car); read at 1 Hz by plannerd, no restart; see [FULLSTOP2PNW.md](FULLSTOP2PNW.md) |
| `KeepSafeStopDistance` (stopnear2pnw, 2026-12-27) | 0 | Lightning with Alpha Long (greyed elsewhere, `truck_gap`) | yes | opt-out, row "Keep Very Safe Distance Behind Cars" (name by the owner): by default the truck stops nearer behind a standing car, by the gap setting, in Experimental; unreadable or damaged = no near stop, not the default (it lets the truck roll nearer); read at 1 Hz by plannerd, no restart; see STOPNEAR2PNW.md |
| `DisableSteadyFollowing` (followgap2pnw, 2026-12-27) | 0 | Lightning with Alpha Long (greyed elsewhere, `truck_gap`) | yes | opt-out, row "Disable Steady Following": by default the truck adjusts the distance by easing off and brakes only when it is necessary, in Experimental above 40 mph; unreadable or damaged = off, not the default (it follows nearer); read at ~1 Hz, no restart ([FOLLOWGAP2PNW.md](FOLLOWGAP2PNW.md)) |
| `StartInAutomaticMode` (expdefault3pnw, 2026-12-28) | 0 | openpilot longitudinal: Tesla, Lightning with Alpha Long (greyed with stock ACC, `op_long`) | yes | opt-out, row "Start in Automatic Mode (CES)": by default a drive starts in Experimental (owner 2026-12-28); no restart, without a tap in this drive a change applies at once; see CES2PNW.md |
| `DisableSleepDetection` (sleep2pnw, 2026-12-20) | 0 | both (never greyed) | yes | opt-out of the DM sleep alerts, forceDecel and lockout; sleep is still logged (`dmSleep`); the row shows the live `SleepDetectionStatus`; see DM-CURRENT.md |

### Stock openpilot toggles (stock semantics, NOT changed)

| Param | Default |
|---|---|
| `OpenpilotEnabledToggle` | 1 |
| `DisengageOnAccelerator` | 0 |
| `IsLdwEnabled` | unset |
| `AlwaysOnDM` | unset |
| `RecordFront` | unset |
| `RecordAudio` | unset |
| `IsMetric` | unset |

