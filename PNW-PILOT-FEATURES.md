# PNW-PILOT — Feature List

**pnw-pilot** is the Pacific Northwest production distribution of openpilot, tuned for the **I-5
corridor between Seattle, WA and central western Oregon** and driven day-to-day on a Tesla Model S (Raven) and
a Ford F-150 Lightning. It is a fork of a fork:

```
commaai/openpilot              upstream
  └─ xnor-tech/openpilot       adds full legacy Tesla HW1/HW2/HW3 (Raven) support
       └─ dirkpetersen/pnw-pilot   ← THIS distribution (Pacific Northwest)
```

xnor is the base because it carries the **proven Tesla Raven** drivers; PNW layers an integrated
feature set on top and stays **panda-safe** (every new toggle defaults **OFF**, no panda-safety code
is weakened). One physical comma 3X is moved between two cars; car-specific code is **capability-gated**
(`pnw_vehicle.py`, never `carFingerprint` string checks) so it's inert on the other car, and the Tesla
is never impaired by Ford work or vice-versa.

The port to openpilot 0.11.3 has its own list, by date and by group: [`PNW-PORT-0113-FEATURES.md`](PNW-PORT-0113-FEATURES.md).

> **Status legend:** ✅ deployed & in use · 🟡 deployed, behavior-neutral until enabled / not yet
> road-proven · 🧪 shadow / staged, not acting. Param names in `code font` are the toggles in
> `openpilot/common/params_keys.h`.
>
> **"Updated" column = each feature's LAST-MODIFICATION date** (YYYY-MM-DD) — the most recent date its
> code changed on the deployed `3devpnw` line, taken from git (the feature's merge/commit date, or the
> primary source file's last-touch date for base infra with no isolated commit). Dates range
> **2026-06-22 → 2026-09-13**. It is *not* the first-shipped date; a mature feature last touched weeks
> ago keeps that older date. Many rows between 2026-07-14 and 2026-09-12 were not individually dated
> here as they shipped — see `docs/pnw/CHANGELOG-2026-09-13.md` and the other dated changelogs for the
> gap.
>
> **Deploy model (since 2026-07-09):** the device runs `/data/openpilot` as a **git checkout of
> `3devpnw` with auto-update enabled** — ship = push to `3devpnw`, the updater fetches and installs at
> the next reboot/ignition-off, build-on-boot handles rebuilds. (`4devpnw` = frozen known-good
> fallback; `3testpnw` = friends' channel.) The old file-overlay + patch-script era is gone.

---

## 1. Cars supported

| Car | Class | Support |
|-----|-------|---------|
| **Tesla Model S Long Range Plus 2021** | Raven, HW3 (primary) | ✅ Full legacy support inherited from xnor: `tesla_legacy.h` panda safety, legacy CAN builder, Continental ARS4-B radar, `GTW_status` 0x348 ignition. Blind-spot via `AutopilotStatus` 0x399 (BSM). |
| **Ford F-150 Lightning Flash 2025** | 131 kWh (secondary) | ✅ Fingerprint + FW; ✅ 4-signal BlueCruise-grade lateral (reflashed panda); 🟡 opt-in openpilot longitudinal (Alpha Long); ✅ ICBM stock-ACC curve slowdowns when Alpha Long is off. |

Both cars **auto-fingerprint** when powered on; no manual pinning. When the device is physically moved
between the two cars it **auto-recalibrates** (see §6).

---

## 2. Longitudinal / curves / speed control

The heart of the distribution. Chill-by-default driving that anticipates curves, stops, and leads —
tuned against real I-5 / I-90 / I-82 drive logs.

| Feature | What it does | Why it exists | Toggle(s) | Status | Updated |
|---------|--------------|---------------|-----------|--------|---------|
| **CES — Conditional Experimental Switching** | Chill by default; auto-switches to Experimental for upcoming curves (map + vision), low speed, stop lights, and slow leads. 3-state top-right button (CES / Chill / Exp). | Chill is smooth on the highway but doesn't slow for curves/stops; Experimental does but is jerky everywhere. CES gets both by switching only when needed. | `CESMode` (0=Off / 1=Light / 2=Standard), `CESCurves`/`CESStops`/`CESLowSpeed`/`CESLead`, `CESButtonState`/`CESStatus` | 🟡 default OFF | 2026-07-13 |
| **VTSC — Vision Turn Speed Control** | Caps cruise speed in curves from the model's predicted path curvature (decel-limited, smooth). Rides the CES master. | Keeps the car from carrying too much speed into a bend the driver can see coming. | (rides `CESMode`); status `VTSCStatus` | 🟡 | 2026-07-12 |
| **Map-curve braking (MTSC)** | Folds pfeiferj OSM map-curve target speeds into VTSC so the car brakes for curves that are still **out of camera sight**. | Vision alone can't see a blind curve; the map can. Turned ON by default after the Snoqualmie I-90 over-brake analysis. | `VtscMapCurves` (default **ON**) | ✅ | 2026-07-08 |
| **Sharp-curve full-horizon + regen-coast** | Scans the full ~500 m the map publishes (was ~370 m) and gets off the gas early so the curve **entrance** is the slowest point, then accelerates out. Braking is EV regen-coast (~0.2 g), not friction, unless a genuinely sharp curve needs a bounded firmer stop. | Recurring blind sharp-curve **"TAKE CONTROL" beep** on I-90 descents — the slowdown started too late because VTSC threw away ~130 m of the map's warning. | (rides `CESMode`) | ✅ | 2026-07-08 |
| **Twisty-descent base trim** | On a packed sequence of curves that is also descending, holds a lower base cruise through the section instead of re-accelerating to full set between blind curves. | Winding downhill stretches were surging between curves; flat twisty roads keep full speed (per-curve VTSC handles them). | (rides `CESMode`) | ✅ | 2026-07-11 |
| **Highway speed-limit floor** | VTSC never trims below the posted highway limit (read from mapd). | A live Snoqualmie retune over-slowed and forced throttle overrides; the floor bounds the downside so a lower lateral target is safe. | (reads mapd `MapSpeedLimit`) | ✅ | 2026-07-11 |
| **Lightning curve penalty (per-car)** | The Lightning slows **more** for curves than the Tesla — a piecewise "hump" (≈1 mph below 30 mph → 5 mph across 45–62 mph → taper by 75+), plus extra on downhill and left-hand curves. | The Lightning's EPS is physically weaker; it washed out of fast sweepers the Tesla holds (91 steering-override clusters on one I-90 drive). Field-calibrated over three same-evening passes. | (rides `CESMode`; optional `/data/pnw/curve.json`) | ✅ | 2026-07-11 |
| **Rain slowdown** | Driver-selected wet-weather margin subtracted from curve targets (Light ≈ 3 mph, Heavy ≈ 5 mph). Applies to **both** cars equally. | Driver wants to dial in extra caution in the wet without touching the dry curve tuning. | `RainMode` (0=None/1=Light/2=Heavy, default None; `/data/pnw/rain.json`) | ✅ | 2026-07-12 |
| **Red-light stop-hold guards** | A1: the "stop" reason fires even with a lead present at a creep, so the light governs; A2: a standstill hold blocks the Experimental→Chill exit at ~0 mph. | Tesla **red-light lurch** — CES adopted Chill at 0.4 mph behind a creeping lead and the Chill MPC launched at up to 1.6 m/s² toward the set speed. | (internal CES) | ✅ | 2026-07-12 |
| **Standstill latch** | No Chill at 0 mph; launches from a standstill behind a close lead are model-governed, not a hard Chill MPC launch. | Stop-and-go **"horse bucking"** + red-light **jolt**: CES flapped Chill↔Experimental at a standstill (radar lead dropout → dwell expiry) and released in Chill into a 9–14 m gap. | (internal CES) | ✅ | 2026-07-13 |
| **Stop-intent fast path + evidence-gated pull-away** | An absolute fast path into Experimental on model stop-intent; a guarded exception lets the car follow a lead pulling away below the red-light floor. | Stop churn is the safe direction; but a genuinely departing lead shouldn't strand the car. | (internal CES) | ✅ | 2026-07-12 |
| **ICBM — stock-ACC curve slowdown (Lightning)** | When Alpha Long is OFF, gives the Lightning curve slow-downs on **stock Ford ACC** by tapping its own SET−/SET+ buttons over CAN (0x083, no panda change) to steer the set speed toward a curve apex target. Map-first (500 m), vision beyond map reach, guarded restore of the set speed after the curve. | The Lightning normally runs stock ACC with no curve awareness; ICBM adds VTSC-grade anticipation without taking longitudinal authority (Ford's radar keeps all braking/accel). The Alpha-Long toggle is the op-long-vs-ICBM A/B switch. | `CESMode` master; A/B = Alpha Longitudinal; `IcbmTarget` (mem) | ✅ | 2026-07-12 |
| **speedadjust2pnw — police/limit auto cruise reduction** | Eases cruise speed toward (posted limit + 5 mph) when a police report is ~30 s ahead (mode 1), and/or proportionally trims your over-limit excess as the posted speed limit drops (mode 2). Reduce-only, smooth-slewed. Works on **both** op-long (feeds the MPC directly) and stock ACC (Lightning, Alpha Long off — taps SET−/SET+ via the SAME shared button-management executor ICBM uses, arbitrated to the more-restrictive of the two targets; bounded SET+ restore once the reduction clears). | Drivers want an automatic ease-off near a reported police location, and to not carry a highway over-limit speed into a lower-limit zone, without babysitting cruise. Was op-long-only until 2026-08 — silently computed-but-discarded on the Lightning's normal stock-ACC mode; the stock-ACC executor closes that gap. | `AutoSpeedReduce` (0=Off/1=Police/2=Police+Limits, default Off); `SpeedAdjustTarget` (mem, stock-ACC only) | 🟡 default OFF; stock-ACC path pending on-road validation | 2026-08-11 |
| **fordtsr2pnw — Lightning camera speed limit** | speedadjust weighs the truck's own traffic-sign limit (0x3CD, camera + Ford nav fusion) against the map: a LOWER camera value held 3 s wins (work zones); one equal to mapd's announced next limit is taken at once; a HIGHER one never raises the working limit, except a hold of a map-agreed value for at most 8 s against a map drop (19:02's false 25) and never against a drop a live look-ahead announced; with no usable map the camera is ALWAYS used (a raise needs 10 s of map-unknown time). Signs under **15 mph are ignored** (lot/driveway 5s and 10s the module carries onto the road). **US states only**: the number is read as mph, so outside a US state (or with no GPS position) it is map only, even with no map. The state test is mapd's region bounding boxes plus two forced-Canada cuts (lat ≥ 59° east of 141°W: Yukon/NWT/Dempster, also switching off the northern AK panhandle; and Vancouver Island, also Neah Bay). **Known residual:** Windsor ON, Niagara Falls ON and Prince Rupert BC still resolve as MI/NY/AK, so there the camera is used as mph -- a real country test is pending. Police +5 and rules 1/1b apply to the result. | Measured 94 % agreement with mapd, ~1.4 s earlier, work-zone 55s mapd lacks; but a stale 50 in the SR 99 tunnel and on-ramp jumps (drives/2026-09-24/ford-tsr-measure). Owner 2026-09-27: "a Ford toggle ... enabled by default ... always enabled if there is no map." | `DisableFordSignSpeedLimit` (default OFF = camera used; replaced `FordSignSpeedLimit` 2026-10-01; in BC / km/h countries turn it ON until the km/h limit is measured; mainland BC is already map-only, and with no map limit the sign number is still used); `PnwVehicle.camera_speed_limit`; telemetry `saSlCam/saSlCamSt/saSlMap/saSlSrc/saSlWhy` | 🟡 default ON, on-road validation pending; BC unmeasured (camera off there) | 2026-09-27 |
| **CES2 decision core (shadow)** | A redesigned decision core: graded stop-urgency from the model trajectory endpoint, precedence rules, ~19 rules → ~12. Runs **shadow-only** (logs `ces2*` telemetry; v1 still decides). | Groundwork for a cleaner, more predictable CES; not road-ready until the stop-distance table is re-anchored on lebowski-model replays. | `Ces2Core` (default OFF), `CESTurns` (default OFF) | 🧪 shadow | 2026-07-12 |
| **Set Speed Assist (`ssashadow2pnw`, `ssaactive2pnw`)** | In Experimental mode, where openpilot controls the speed (Tesla, Lightning with Alpha Long), speeds the car up gently toward the set speed as long as the driving model does not want to slow down. It lifts only the model's own acceleration, so the lead MPC, every speed cap (limit, police, curve) and the acceleration limits stay above it. The lift works while the confidence ball is green or amber (same source and filter as the ball on the screen, owner 2026-12-26). It ends fast on red (at or under 0.2) and comes back over 0.25. It also ends fast on a planned slowdown, a stop request, a closing lead or a lane change, and fades in a bend. It ends at once on a pedal press, driver steering, the car's own AEB or collision warning, a disengage or soft disable, a predicted hard brake, a missing or invalid input. An error or a CPU overrun ends it for the drive. **It does not see stop signs**: when the model finds a stop late, the car arrives faster and must brake harder. With the Lightning's stock ACC it does nothing. ces_events gets one `ssa` value at ~1 Hz: `lift` (formula), `add` (what the sent plan would have gained after the lead MPC and the acceleration ceiling), `floor`, `aMod`, `gap` (m/s under the target), `gain`, `fade`, `conf` (confidence ball, green above 0.5), `stop` (model stop request), `on` (allowed to act), `app` (lift really handed to the plan), `why` (what holds it back most: `stop` / `confidence` / `model` / `plan` / `lead` / `leadMpc` / `bend` / `lowSpeed` / `laneChange` / `noGap`). `ssa.ev` is the last finished event (use `n` to count each once): from the first lifted frame until 10 s without a lift (`app`: it was a real one), cut at 60 s (then `n` ends in `+` and the next event goes on from there), with the lowest plan while openpilot controls the speed (`aMin`) and the seconds to the first near-stop under 2 m/s (`stopT`), model stop request (`mStopT`), driver brake (`drvT`), plan at -1 m/s² or less (`opT`), new lead (`leadT`) and disengage (`disT`). `ssa: null` = Chill, or openpilot is not on the pedals. `ssa.err` = it failed or was too slow, was logged once and is off for the drive. On both cars, also when disabled. | The model often stays well under the set speed on a clear road. The formula is zoompilot's (2169d9bd2), without its launch part. This project uses software from Haibin Wen and SUNNYPILOT LLC and is licensed under a custom license requiring permission for use. (full text: `openpilot/selfdrive/controls/lib/setspeed_shadow_pnw_LICENSE.md`) | Settings → Toggles → *Disable Speed Assist* (default OFF = it runs; greyed when openpilot does not control the speed) | 🧪 active on both cars | 2026-12-24 |
| **Green Light Alert** | Ding + green banner when a held stop releases with **no lead** ("Light is green"); a separate "Car ahead is leaving" note when a close stopped lead departs. Always on, both cars. | Driver request — parity with sunnypilot's green-light chime; refined so a lead blocks the pure green ding (the driver only wants it for actual traffic-light releases). | (no toggle — always on) | ✅ | 2026-07-13 |
| **Nudgeless lane change** | Lane change without a nudge once the blinker is on (timed hold). **Highway/freeway only** (mapd road class, or ≥45 mph fail-safe floor when map data is missing) — on city streets the turn signal alone no longer starts a lane change; a steering-wheel nudge is required there, same as any other road. Manual nudge is unaffected everywhere. | Reduces the hand-torque ritual on long highway drives. Highway gate added after a driver report: flipping the blinker for an ordinary city turn triggered an unwanted auto lane change into cross-traffic. | `NudgelessLaneChange` | 🟡 | 2026-06-22 (highway gate 2026-08-16) |
| **No disengage on brake** | Tapping the brake doesn't disengage. | Lets the driver dab the brake without dropping openpilot. | `NoDisengageOnBrake` | 🟡 | 2026-06-22 |
| **Blind-spot gate (BSM)** | Tesla Raven blind-spot via `AutopilotStatus` 0x399, logged and available to block nudgeless lane changes into an occupied lane. | Groundwork toward safer automated lane changes on the Raven. | (reuses lane-change gate) | ✅ deployed (walk-by flip test pending) | 2026-07-10 |
| **Truck gap button with Alpha Long** (`fordgap2pnw`) | On the Lightning with openpilot longitudinal, the truck's own gap setting (1 to 4 bars) is the following distance, with Ford's own curve over the speed: 1.30 / 1.39 / 1.76 / 2.30 s at highway speed, longer when slower. Gap 1 is longer than Ford's 1.03 s, for fewer brake lights; the values are in `/data/pnw/followgap.json`. The truck shows its own bars, the comma shows `Gap 3 of 4`. When the setting is unknown for 5 s openpilot uses 3 (or 4) and says so; a button without effect is shown too. The Driving Personality then only changes the smoothness with 3 or 4 bars. See [FORDGAP2PNW.md](docs/pnw/FORDGAP2PNW.md). | Owner 2026-12-25: all four gaps as with Ford's cruise control, remembered by the truck. | (no toggle, Alpha Longitudinal) | not yet in the truck | 2026-12-25 |
| **Tesla distance dial** (`tesladial2pnw`) | On the Tesla Model S with openpilot longitudinal, the distance dial of the cruise stalk (1 to 7) is the time gap: 1.25 s at 1 (the same as Aggressive before), 0.10 s more for each position, plus 6 m. Live values in `/data/pnw/tesladial.json`. The Driving Personality then only changes the smoothness from position 3 on. When the dial value is lost, the last one stays; before the first one the personality sets the gap, as before. See [TESLADIAL2PNW.md](docs/pnw/TESLADIAL2PNW.md). | The dial had no effect with openpilot. | (no toggle: the dial is the setting) | 🟡 not driven yet | 2026-12-28 |
| **Smoother speed control** (`wheelnoise2pnw`) | **Gone since 0.11.3 (port0113): the speed controller there has no P term, so nothing is left to smooth.** Before: On the Lightning with openpilot longitudinal, the P term of the speed controller uses the measured acceleration through a 0.5 s low pass while the plan is above -0.2 m/s². At -0.5 and below it is exactly as before, with a blend between. In the simulation the ripple of the command falls from 0.058 to 0.035 m/s². See [WHEELNOISE2PNW.md](docs/pnw/WHEELNOISE2PNW.md). | The wobble in Experimental on 2026-12-24: the wheel noise in `aEgo` reaches the brakes through P. That it removes dips on the road is not proven. | `DisableSmoothSpeedControl` (default 0 = it runs, switches while driving); telemetry `lpOn`, `lpRaw`, `lpUsed`; `PnwVehicle.smooth_long_p` | not yet in the truck | 2026-12-26 |
| **Smoother brake lights** (`brakelamp2pnw`) | On the Lightning with openpilot longitudinal, the motor slows alone while it can. The brake bit comes only for a real braking (below -0.5 m/s²) or when the truck's own motor limit is too weak. No gas against the brakes. See [BRAKELAMP2PNW.md](docs/pnw/BRAKELAMP2PNW.md). | Brake lights and torque that go on and off about once per second in light slowing. That this is the cause of the wobble is not proven. | `DisableFordSmootherBrakeLights` (default 0 = it runs, switches while driving); telemetry `blOn`, `blBit`, `blCap`, `blT`, `blWhy`; the stock rule by itself with the battery over 95 % (no temperature limit since 2027-01-01) or, for 5 minutes, when the truck slowed less than asked; `PnwVehicle.motor_first_braking` | in the truck since 2026-12-26 17:01 PT as an opt-in; on by default from `4d5781add` | 2026-12-26 |
| **Auto start** (`autostart2pnw`) | A car with openpilot longitudinal (until 2026-12-28 the Lightning only) starts by itself from a stop: when the green light alert fires, when the end of the model's path jumps from near to far with no car ahead, or when the car ahead drives off (the comma's camera, on the Lightning also Ford's own lead object). The MPC stays the ceiling; brake or gas ends it. See [AUTOSTART2PNW.md](docs/pnw/AUTOSTART2PNW.md). | The model holds the stop for seconds after the way is free. | `DisableAutoStart` (default 0 = it runs, switches while driving); telemetry `auto`; `PnwVehicle.auto_start` | not yet judged on the road | 2026-12-26 |
| **Full stop** (`fullstop3pnw`) | With openpilot longitudinal in Experimental and no car ahead, the car does not roll through a stop at walking pace: it stops completely, stands for 1 s, and drives on slowly by itself if the model still wants to go. It cannot act where the car does not slow to walking pace. See [FULLSTOP2PNW.md](docs/pnw/FULLSTOP2PNW.md). | The model rolls through stops at 1 to 4 mph. | `DisableFullStop` (default 0 = it runs, switches while driving); telemetry `fullStop`; `PnwVehicle.op_long` | on by default, not driven yet | 2026-12-29 |
| **Front sensors hold a start** (`usshold3pnw`) | On the Tesla Model S with openpilot longitudinal, a standing car does not start by itself while the front ultrasonic sensors see something nearer than 4.5 m. A car ahead that drives off, or the accelerator, ends that at once. It never brakes a moving car. Idea and signal: GitHub user davidadamjeff. See [USSHOLD2PNW.md](docs/pnw/USSHOLD2PNW.md). | Radar and camera can lose a car that stands close in front. | (no toggle: it can only hold a stop); telemetry `sonar`; `PnwVehicle.front_sonar` | not driven yet | 2026-12-30 |
| **Car GPS for the maps on the Tesla** (`teslagps2pnw`) | The Tesla Model S HW3 sends its own GPS position on CAN. openpilot uses it for the map, curves and speed limits, as on the Lightning; the comma's GPS takes over when the car's fix is missing or bad. See [TESLAGPS2PNW.md](docs/pnw/TESLAGPS2PNW.md). | With a USB 3 hub next to the comma its own GPS gets no fix. | On by default; opt-out toggle **Disable Car GPS for Maps** (`DisableMapdCarGps`), at the next start; telemetry `car_gps`, `gpsSrc`; `PnwVehicle.car_gps` | not driven yet | 2026-12-30 |
| **The Tesla's own speed limit** (`teslalimit2pnw`) | The Tesla Model S HW3 sends a speed limit on CAN, in effect from its own map. openpilot uses it only where our map has no limit; it never changes a limit of our map. A value that differs from the last limit waits 10 s. See [TESLALIMIT2PNW.md](docs/pnw/TESLALIMIT2PNW.md). | Our map has no limit in some places, mostly ramps and small streets. | On by default; opt-out toggle **Disable Car Speed Limit** (`DisableFordSignSpeedLimit`, one toggle for both cars); telemetry `saSlCam`, `saSlWhy`; `PnwVehicle.speed_limit_gaps_only` | not driven yet | 2026-12-31 |
| **Near stop behind a standing car** (`stopnear2pnw`) | On the Lightning with openpilot longitudinal in Experimental, the truck rolls up slowly behind a car that surely stands and that the model stops for, toward 5 / 7 / 9 / 11 ft at gap setting 1 / 2 / 3 / 4, in simulation about 9 ft at 1 (estimate, camera offset not measured). See [STOPNEAR2PNW.md](docs/pnw/STOPNEAR2PNW.md). | Both driving models stood 19 to 30 ft behind a car. | On by default (owner 2026-12-27); opt-out toggle **Keep Very Safe Distance Behind Cars** (`KeepSafeStopDistance`); stops without a car ahead stay as before; values live in `/data/pnw/stopnear.json`; telemetry `stopNear`; `PnwVehicle.truck_gap` | not driven yet | 2026-12-27 |
| **Steady following** (`followgap2pnw`) | On the Lightning with openpilot longitudinal in Experimental above 40 mph, the truck adjusts the distance to a moving car by easing off (at most 0.35 m/s2, no brake request on a flat road) and brakes as before when more slowing is necessary. See [FOLLOWGAP2PNW.md](docs/pnw/FOLLOWGAP2PNW.md). | The truck braked 2 to 3 times a minute only to adjust the distance. | On by default (owner 2026-12-27); opt-out toggle **Disable Steady Following** (`DisableSteadyFollowing`); values live in `/data/pnw/followgap.json`; telemetry `follow`; `PnwVehicle.truck_gap` | not driven yet | 2026-12-27 |
| **Ford highway follow (LongitudinalExt), REMOVED** | BluePilot's follow shaping on the Lightning's op-long path, above 50 mph. | Removed by `hwybrake2pnw`: without a lead it stopped all braking above 50 mph (only with curvature steering). One ACC message is now sent at every speed. | (Alpha Longitudinal) | removed | 2026-12-25 |
| **ICBM curve-restore cap** | After ICBM slows for a curve, restoring the stock-ACC set speed afterward can no longer rise above **posted limit + 5 mph** — it holds at that cap and follows the limit back up if it rises during the hold, instead of unconditionally handing back the pre-curve set. | Live driver report: in a 25 mph zone, ICBM's restore walked the set to 60 mph over 13 seconds on a road that had changed under it. | (internal ICBM logic) | ✅ | 2026-09-13 |
| **Speed-limit zone set-once, no auto-restore** | Entering a lower posted speed-limit zone sets the cruise speed **once** — the same percentage above the new limit the driver was running before (**at or under the old limit: exactly the new limit**, owner 2026-09-24, `limitdropexact2pnw`; never below the posted limit; a lower reading — also the first one after a map dropout — must persist 2 s before it counts. Known edge: a bogus HIGH reading that persists ≥3 s re-anchors the baseline, so a driver over the real limit can be trimmed to it) — then stops managing it: no memory of the old set, no restore when the limit rises again. Curves **inside** the zone still restore to the zone-set speed, not the pre-zone speed. The one exception: a **police**-only slowdown still restores in full. | Driver directive: cruise should never creep back up after a limit-driven slowdown on its own; only a cleared police warning should give the speed back. | rides `AutoSpeedReduce` mode 2 (stock ACC) / op-long cap | ✅ | 2026-09-13 |
| **Gas speed hold (Tesla)** (`gashold2pnw`) | The car slows down for the posted limit now in force. Press the gas for at least 0.3 s and release more than 1 mph above the slowdown's target, not slower than when you pressed: the car holds that speed, never above the set speed, **until the speed limit changes**. It also ends on a set-speed change, when cruise goes off, or when the limit is unknown for more than 5 s. After that the normal slowdown applies, with the percentage from the set speed. Gas before the sign (look-ahead) does not start a hold. Police, curve and next-lower-limit slowdowns win when lower, and no hold starts above one of them. | "The accelerator names the speed" (owner, approved 2026-12-24). Before, the car slowed down again after every release. | `DisableGasSpeedHold` (default 0 = hold runs); needs `AutoSpeedReduce` = 2; telemetry `saGasHold`, `saGasHoldWhy`. Only `PnwVehicle.gas_speed_hold` cars: openpilot longitudinal on the Tesla. Off on the Lightning, also with Alpha Long (remove `op_long_native` from that capability to allow it) | 🟡 not yet road-tested | 2026-12-24 |
| **ICBM follows a tracked lead through a curve** | When a lead vehicle has been tracked continuously through a curve, ICBM paces its target to the lead's speed — capped at what the truck itself can comfortably take, and never above the driver's own set — instead of always computing its own, more conservative curve target. Dec-only: can only raise ICBM's target, never lower it. | Driver: "why don't you just follow that instead of making up your own mind" — over-aggressive map-driven slowdowns on rural roads and ramps where a lead was already handling the curve fine. | `PnwVehicle.icbm_lead_lat_accel` capability (Lightning only), tunable in `/data/pnw/curve.json` | ✅ | 2026-09-13 |
| **Gas pedal sets the speed after a steering-only stop** | After a brake-triggered steering-only stop (e.g. a red light past the old 20 s auto-arm window), one accelerator press sets/engages cruise at the current speed — no need to reach for `+`. Only the **first** press after the brake counts (an overtake minutes later does not re-engage); a creep that never reaches ~11 mph doesn't spend it; the press waits **1.0 s** after lift-off so a driver who brakes again wins; regen-only slowing is ignored, not read as a deceleration. | Owner goal: "hit the gas pedal once and it should overwrite [MADS] and set the new speed" instead of requiring the `+` button. | `PnwVehicle.mads_resume` capability | ✅ | 2026-09-13 |
| ~~**Cruise cancels if our own SET/RES overshoots**~~ **REMOVED 2026-09-14** (`nosetcancel2pnw`) | Was: if openpilot's own SET−/RES tap brought the truck's stock cruise set back more than 3 mph above what was asked for, cruise was cancelled outright and steering dropped too ("Cruise set too high - cancelled"). **Now nothing acts on it:** the verify still logs `reason:"setHigher"` loud (ces_events + `cloudlog.error`), and the record keeps `driverBtn` and `cancel` (always false) plus `overshootAction:"none"`. | Its only trigger, the Corvallis 2026-09-13 21:16 "55 mph at 34" event (`drives/2026-09-13/corvallis-resume-55/`), was a 55 km/h set — the owner had switched the speedo to km/h by mistake (`drives/2026-09-14/units-kmh/`), so the truck set the speed it was doing. With the set speed read in true m/s (`units2pnw`), the owner decided on 2026-09-14: "remove it". | `EventName.madsResumeSetTooHigh` (log.capnp `@104`) stays reserved; its `events.py` entry has no alerts and nothing raises it | removed | 2026-09-13 → removed 2026-09-14 |
| **Lane Centering** | Gently nudges the steering curvature toward the middle of the two clearly-detected lane lines — small, rate-limited, confidence-gated, working **alongside** (not replacing) the E2E driving model. **On by default.** Turn off via Settings → "Disable Lane Centering"; advanced tuning (offset, gain, deadband, etc.) lives in a hot-reloaded file per car, hard-clamped to a safe envelope: `/data/pnw/lanecenter_tuning.lightning.json` for the Lightning, `/data/pnw/lanecenter_tuning.json` for every other car. The Lightning also has its own built-in values. The error is the same for the small and the big model ([LANEBIG2PNW.md](docs/pnw/LANEBIG2PNW.md), 2026-12-28). Design and implementation by **u/jc01rho**, integrated into **StarPilot** by **firestar5683**; ported here as `lanecenter2pnw`. | The driving model alone can hug one side of the lane on a straight; this is the first lever in this fork that measures and directly corrects lane position, on both cars. | `DisableLaneCentering` (default OFF = feature ON) | ✅ deployed, validated 2026-08-10 | 2026-08-10 |

See `docs/CES.md`, `docs/VTSC.md`, `docs/pnw/SHARPCURVE2PNW.md`, `docs/pnw/CES_I90.md`, `docs/pnw/CURVESLOW2PNW.md`,
`ICBM2PNW.md`, `docs/pnw/SPEEDADJUST-EXECUTOR.md`, `docs/pnw/FORDLONG2PNW.md`, `docs/AUTO2XNOR.md`, `docs/BSM2XNOR.md`,
`docs/MADS-RESUME-TO-DRIVER-SPEED.md`, `docs/pnw/CHANGELOG-2026-09-13.md`.

---

## 3. Driving model

| Feature | What it does | Why | Status | Updated |
|---------|--------------|-----|--------|---------|
| **lebowski model + commaai master modeld stack** | Ported commaai/master's modeld stack and the "lebowski" driving model onto the PNW line (with USB-GPU / LFS handling for the large weights). | Keep the perception stack current with upstream; better model behavior. First drive 2026-07-08. | ✅ | 2026-07-08 |
| **Upstream cherry-picks** | Selected commaai/master fixes (locationd/lagd timestamps, radar-lead prob filter, camerad driver-cam BPS, cruise-fault-not-silent, athena RPC, etc.). | Fold in upstream stability/safety fixes without a full rebase. | ✅ | 2026-07-08 |
| **Lane centering (curvature-nudge, ported from StarPilot)** | A **car-agnostic** curvature-layer correction nudges the vehicle toward true lane center from the model's lane lines — gain-capped, offset/center-error deadband, low-confidence & signal-loss release, hard-clamped safety envelope. Tunable live via `/data/pnw/lanecenter_tuning.json`; single `DisableLaneCentering` opt-out (ships **ON**). | The model can settle off-center or hug a line; a gentle centering nudge holds a truer lane position. Ported from firestar5683's StarPilot; credited in `CREDITS.md`. | ✅ deployed | 2026-08-10 |

See `docs/pnw/LEBOWSKI2PNW.md`, `docs/pnw/UPSTREAM2PNW.md`, `docs/pnw/LANECENTER2PNW.md`.

---

## 4. Maps, OSM & location services

| Feature | What it does | Why | Toggle(s) | Status | Updated |
|---------|--------------|-----|-----------|--------|---------|
| **OSM data via pfeifer mapd** | Speed limits, road names, and curve speeds from OpenStreetMap (pfeiferj/mapd v2). | Feeds VTSC map-curve braking and the speed-limit display. | `MapdSettings`, `OsmLocal`, `ShowSpeedLimit`, `ShowRoadName` | ✅ | 2026-07-08 |
| **GPS-driven, on-demand, whole-state map download** | Downloads the state you're currently in as soon as it detects no map data there — never a tiny per-tile area, never the whole US as one country; falls back to the whole enclosing nation outside the US. Requests on any network. | Never stranded without maps, wherever you actually drive — no fixed default region to maintain. | `openpilot/system/mapd/coverage.py`+`regions.json`, `MapForLocationCovered` | ✅ | 2026-08-15 |
| **"Refresh this location map"** | Deletes the downloaded map for your current state/nation so it re-downloads fresh; enabled only when there's a map here to refresh. | Recover from a stale/corrupted regional map without a full reset. | `RefreshLocationMap` | ✅ | 2026-08-15 |
| **mapd binary persistence** | Installs the mapd Go binary to persistent `/data/mapd/mapd` (outside the git tree). | Auto-update's `git clean` was **deleting** the in-tree binary → silent "no map data" after every update. | — | ✅ | 2026-06-29 |
| **"Happening Ahead" overlay** | One display-only daemon merges police reports, highway rest areas, and EV DC-fast chargers (opt-in L2) into a right-side overlay. | Situational awareness for long corridor drives. | `LocationServicesEnabled` (ON), `EvIncludeLevel2` (OFF) | ✅ | 2026-07-08 |
| **Police alerts — Waze parity + quieting** | Live distance, clears when passed, drops other-side-of-highway and stale (>20 min) reports; siren OFF, banner only inside 0.25 mi; real poll-error surfaced in red (e.g. `quota (429)`) instead of a false "Clear". | Field tuning — too many alerts / false "Clear" when the feed was down; siren was startling. | (in overlay) | ✅ | 2026-07-08 |
| **EV charger refinements** | Compass direction on each charger; near-field roadside chargers show despite the cone geometry; a slow L2 is suppressed when a DC-fast is within 5 mi of it. | Make the charger hints actually useful on the freeway. | `EvIncludeLevel2` | ✅ | 2026-07-08 |
| **Corridor rest-area data** | Stable 15 mi rest-area previews by corridor identity; added I-82 and US-12/US-95 data. | pfeifer mapd can't surface rest areas (POIs stripped at tile build), so they ship as curated corridor JSON. | — | ✅ | 2026-07-08 |
| **Keyless Waze police source** | The police feed now defaults to a keyless caching **proxy** (AWS Lambda + DynamoDB TTL cache behind API Gateway), with automatic fallback to a device-local direct key. | The shared RapidAPI key kept hitting its monthly quota (429) and doesn't scale per-device; the proxy dedups the whole fleet onto one upstream call per cell per TTL window. Also: the key no longer ships in the repo — it lives only in `/data/pnw/location/police_proxy.json`. | — | ✅ | 2026-07-12 |
| **mapd pin v2.3.1** | Stock mapd binary pin bumped v2.3.0 → v2.3.1 (upstream's own fix for the gomsgq shadow-reader panic, map-extraction and performance fixes). The truck's custom override build stays in place and is unaffected; the "pin bump was ignored because of the override" warning now reliably reaches the device's own logs (it used to be dropped before the log socket came up). | Keep pace with upstream mapd fixes while making the override-vs-pin state actually visible in the logs. | `MapdSettings` (mapd's own settings store); `/data/mapd/.override` controls which build wins | ✅ | 2026-09-13 |

See `MAPD-SYSTEM.md`, `docs/pnw/LOCATION2PNW.md`, `REST_AREA_DATA.md`, `../comma-connect/WAZE-API.md`.

---

## 5. Connectivity — uploads & networking

Self-hosted: drives upload to **AWS S3 (`comma-connect` bucket)** via an API Gateway that issues
presigned PUTs — **not** comma connect.

| Feature | What it does | Why | Toggle / signal | Status | Updated |
|---------|--------------|-----|-----------------|--------|---------|
| **Disable Uploads (opt-out)** | Drives, videos, logs and reports are uploaded by default on every install; ON stops all of it, and the row says how many files wait. It also says when the server refuses the device. In `3devpnw` (0.11.3) only. | The owner wants the drives of every enrolled device; everybody can stop it. Replaces the opt-in `UploadMyDrives` of 2026-12-28. | `DisableUploads` (default OFF) | 🟡 | 2026-12-30 |
| **Self-hosted upload gateway** | `API_HOST` pinned to the gateway so uploads can't silently fall back to comma and 412 (= data loss). | A reflash once dropped `API_HOST`; files got marked uploaded without ever reaching S3. | baked default + `launch_env.sh` | ✅ | 2026-07-13 |
| **Upload at home while charging + no silent data loss (firehose)** | Lets the uploader run pass-2 (rlog/HD) even while **onroad** when on a priority (home / geo-gated) WiFi — so an EV charging at home, which keeps ignition on, still gets its best upload window; the last hard upload failure surfaces in the CES overlay instead of being dropped silently. | An EV charging at home stays onroad, which used to block the HD pass; and a failed upload used to be marked done without reaching S3. | `OnPriorityNetwork`, `LastUploadError` | ✅ | 2026-07-13 |
| **Two-pass upload** | Pass 1 = small files (qlog/qcamera), pass 2 = HD video + rlog. Both only on a Wi-Fi in the list of preferred networks (`uploadpref2pnw`). | Don't burn LTE/hotspot data on drive files. | `OnPriorityNetwork` | ✅ | 2026-12-26 |
| **HD-interleave + offroad-only pass 2** | Forces an HD file after every N small uploads; pass-2 HD uploads run **offroad only**. | Video was starved behind a small-file backlog; HD uploads while driving contended with the drive. | — | ✅ | 2026-07-08 |
| **Upload-phase indicators** | GREEN CONNECT logo during pass 1 (logs), BLUE during pass 2 (HD); Mbps shown next to CONNECT; clears within ~0.5 s on a WiFi drop. | At-a-glance sense of what's uploading and whether it stalled. | `FirehoseActive`, `Pass1UploadActive`, `FirehoseSpeed` | ✅ | 2026-07-09 |
| **Defer HD Video Upload** | ON = hold fcamera/ecamera/dcamera (qlog/rlog/qcam still flow). | Driver request — keep precious WiFi for logs, defer the big video. | `DeferHDVideoUpload` (default OFF) | ✅ | 2026-07-06 |
| **Device locator** | The uploader self-reports its LAN IP on each upload request (logged Lambda-side). | The roaming comma's IP changes by network; this makes it findable via CloudWatch. | — | ✅ | 2026-07-08 |
| **Perpetual tethering + priority-WiFi + geo-gate** | Device keeps its hotspot up; auto-joins known priority networks only near saved home location(s). | Reliable connectivity across home / hotspot / friends' WiFi without manual switching. | `TetheringEnabled`, `TetheringPriorityNetworks`, `TetheringPriorityWifi` | ✅ | 2026-07-13 |
| **Captive-portal auto-accept** | Walks a MikroTik TOS portal (Peak "Visitor", OSU "osuvisitor" T-<MAC> variant) so uploads work behind it; never blocks LTE/tethering. | University/guest WiFi with a click-through was blocking uploads. | (per-network `portal`) | ✅ | 2026-07-08 |
| **LTE throttle guard + NAT fix** | Recovers a throttled/stuck LTE PDN; iptables masquerade so tethered clients get internet. | Keep the pipe alive; tethered phones need a route. | — | ✅ | 2026-06-23 |
| **WiFi cost ladder** | Ranks every saved WiFi network in range by cost (explicitly unmetered beats "default" beats explicitly metered) instead of a binary priority-network-or-hotspot choice; periodically scans for something cheaper while on a paid link; the uploader and the arbiter now agree on one definition of "metered" so a connection can't be blocked for small files while allowed for HD video. | Driver: "the tethering network should be the lowest priority if another WiFi connection is available, because the tethering network is the most expensive." Measured: the truck sat 66 min on metered Starlink with a cheaper, unmetered hotspot never even scanned for. | `DisableNetworkCostLadder` (default 0 = ladder ON) | ✅ | 2026-09-13 |
| **Manual WiFi pick sticks** | A network chosen by hand in Settings now holds the radio instead of being silently reverted by the arbiter on the next tick; it only yields to a stationary, explicitly-unmetered home network that genuinely arrives after the pick. | Driver: "if you can identify that a hand-picked WiFi was selected, we want that to stick." | `WifiManualPick` (internal, CLEAR_ON_MANAGER_START) | ✅ | 2026-09-13 |
| **Truck GPS as the position source (Lightning)** | While the truck's own CAN GPS is live, it supplies the position used for speed limits, police/rest-area alerts and WiFi location. Falls back to the comma's GPS if the truck feed is stale or frozen; every switch is logged. | About 2x more accurate (1.6 m vs 3.0 m median), covers the comma's cold starts and tunnels, stable heading at stops. mapd itself stays on the comma GPS. | `CarGps` (mem-param), `LastGPSPosition.src` | ✅ | 2026-09-13 |
| **No-fix GPS positions are dropped (both cars)** | A GPS sample without a fix is never written as a position. | Stops km-off positions reaching speed limits, alerts and WiFi location. | — | ✅ | 2026-09-13 |
| **GPS fix carried while parked** | Network logic (home-network detection, geo-gated scanning) keeps the device's last fresh GPS fix in memory while the ignition is off, instead of going blind the moment the GPS receiver itself stops. | Without it, a parked-at-home pin could be ended by a scan gap the device had no GPS to veto. Location *learning* is unaffected — it stays on fresh GPS only. | — | ✅ | 2026-09-13 |
| **GPS dead-reckoning yield (Lightning, moving only)** | When the truck's own CAN GPS reads degraded (HDOP ≥ 3.8 for 10 s — dead-reckoning), the device's GPS fix takes over the position **only while the truck is moving**, and only once the device fix has itself been steady for 10 s. The truck's fix takes the position back the moment the device fix stops being fresh. A parked truck is never swapped, even while degraded. | Owner: "prefer the good comma fix" — but a parked degraded truck fix is usually still exactly right, so swapping there (a real weekend case, HDOP 3.8 for 381 s parked) made position accuracy worse, not better. | `CarGpsSource.dr` internal logic | ✅ | 2026-09-13 |
| **GPS position projection for curve slowdowns (ICBM, Lightning)** | ICBM projects the last GPS fix forward to the current tick along its bearing, instead of using the raw ~1 Hz read that could be up to ~1.8 s stale. Curve-slowdown start timing is unchanged by design — the projection amount is calibrated so the median start point doesn't move. A fix older than 5 s (or from a previous boot) counts as no GPS for curve lookups; vision-based slowdowns still start normally. | Owner: "build it, keep curve timing" — removes stale-position error from curve-start distance without changing how early/late a slowdown begins. | `PnwVehicle.ces_shadow` capability (Lightning/ICBM only) | ✅ | 2026-09-13 |
| **Hold the curve speed cap on stale GPS mid-curve** | If GPS goes stale (both truck and device fix gone ≥5 s) while ICBM is holding a curve's speed cap, the truck now holds that cap instead of restoring back up toward a curve it can no longer locate. The hold ends when the fix returns, a new curve is confirmed by vision, the truck has driven well past where the cap was set, or 60 s passes. | Without it, a mid-curve GPS outage read as "curve cleared" and started restoring the cruise set toward a curve the map had rated dangerous, 100+ m before the truck had actually passed it. | `icbmSrc: gpsHold` telemetry | ✅ | 2026-09-13 |
| **Code updates fetch over any link** | Software (and driving-model, and AGNOS) updates now download over metered connections too, not only unmetered WiFi — the metered gate still applies to video/drive-data uploads only. Failed fetches back off exponentially (5 min → 1.5 h cap) instead of retrying every 5 minutes forever, and one offline connectivity check can no longer discard a staged, ready-to-install update. | Driver, standing since 2026-07-11, reaffirmed 2026-09-13: "updating 515 lines over hotspot is absurd." | — (`DisableUpdates` / Pause Updates unaffected) | ✅ | 2026-09-13 |
| **No recording while parked** | The device stops writing new route segments (rlog, qlog, video) once the shifter has read Park for 30 continuous seconds, on **both** cars, and resumes on the first tick it reads a non-Park gear (roughly 1-3 seconds later — the camera/model/car/control processes and video encoders never stop). | Driver requirement: never record while parked. A parked, charging Lightning was measured writing ~180 MB/h even with the existing parked-thinning toggles on. | `RecordWhileParked` (default 0 = gate ON) | ✅ | 2026-09-13 |

Lives in `openpilot/system/networkd/`, `openpilot/system/loggerd/`, `openpilot/system/updated/`. See `docs/NETWORK2XNOR.md`,
`docs/CONNECT2XNOR.md`, `docs/DEFER_HD_UPLOAD.md`, `docs/pnw/PARKNOREC2PNW.md`,
`docs/NETCOST-STARLINK-TO-HOTSPOT.md`, `docs/pnw/GPSSEL2PNW.md`, `docs/pnw/CHANGELOG-2026-09-13.md`.

---

## 6. Cars, fingerprinting & Ford lateral

| Feature | What it does | Why | Status | Updated |
|---------|--------------|-----|--------|---------|
| **4-signal Ford lateral + hardened panda safety** | Ports BluePilot's validated 4-signal steer message (curvature + curvature_rate + path_offset + path_angle) plus matching panda safety onto the Lightning; **requires a panda reflash**. Capability-gated to the Lightning; Tesla safety byte-identical. | Curvature-only control washed out of curves on the Lightning's weaker EPS — this is the difference between "holds the lane" and drifting. The reset-bypass latch was hardened so it can't bypass the disengaged-steering guarantee. | ✅ deployed | 2026-07-11 |
| **Ford lateral refinements** | Predicted-curvature blend (turn-exit wind-up fix), human-turn reset (a sustained manual turn flushes desired curvature cleanly), BlueCruise blue-cluster display on engagement. | Smoother turn exits, no lurch after a manual override, honest cluster feedback. All stock-panda-safe (display/curvature-only). | ✅ | 2026-07-11 |
| **Auto-recalibrate on car swap** | When the device is moved to a **different** car, `card` clears the 5 learned car-specific params (camera extrinsics + LiveParameters/Torque/Delay) before publishing CarParams — no manual Reset Calibration. Same-car reboots do nothing. | The truck "drove weird" after a Tesla→Lightning swap until a manual reset; this makes the swap seamless. | ✅ | 2026-07-12 |
| **Fingerprint hardening** | Never persist a MOCK fingerprint over a known-good car; fleet-identity fallback so an OTA that changes model pointers can't drop the fingerprint; 2025 Lightning fingerprint re-added; poisoned FW-cache DASHCAM-after-toggle fix. | A string of "car shows as MOCK / dashcam" incidents after swaps, toggles, and updates. | ✅ | 2026-07-11 |
| **card crash resilience** | Manager restarts `card` if it crashes (same policy as UI); fatal crashes are logged to swaglog before dying. | A `card` crash used to strand the drive silently. | ✅ | 2026-07-11 |

See `docs/pnw/FORDSAFETY2PNW.md`, `docs/pnw/FORDLONG2PNW.md`, `docs/RAVEN.md`, `docs/BSM2XNOR.md`, `docs/FORD.md`.

> **Known gap:** the 2025 Lightning fingerprint is present on `testing`/`3devpnw` but a clean build
> from a frozen `4devpnw` fingerprints the Lightning as MOCK/dashcam — verify before relying on it.

> **Deviation from BluePilot (bp-dev) — pinion / steering-angle curvature yaw-source measurement NOT
> ported.** BluePilot's bp-dev fork (PR #145) added an opt-in alternative Ford yaw source: instead of
> trusting the RCM's `Yaw_Data_FD1` yaw rate, it can derive curvature from the pinion/steering angle —
> for vehicles whose RCM broadcasts a **sign-inverted / implausible yaw rate** ("bad-yaw bug") while
> the CAN quality flag still reads OK. pnw-pilot **intentionally does not carry this** yet: a
> 2026-08-09/10 diagnostic on our own truck found the Lightning's yaw sensor **healthy** (RCM yaw
> correlates **+0.997** with the independent steering-derived yaw — the bad-yaw signature is a strong
> negative correlation instead; see `../../drives/2026-07-14/lightning-left-curve-toofast/YAW-SENSOR-DIAGNOSTIC.md`),
> so it's unnecessary for this vehicle. It's tracked as **available-but-deferred** rather than dropped,
> because another Lightning (or other Ford) owner running this code could have a bad-yaw RCM and would
> want it — see `docs/PENDING-WORK.md` for the porting-cost note (the safety half needs a manual
> ~144-line `ford.h` re-port, not a clean cherry-pick, since our `ford.h` has diverged from bp-dev's).

---

## 7. UI / overlay

- **Dark-cockpit CES overlay** — a tiered "moving" view with health dots + a full standstill diagnostic
  dump, regrouped into a cockpit card and narrowed (~2/3 width) per driver feedback that the box was too
  wide and the old dump "looked crude". Hardened against `None` values in the CES payload. _(updated 2026-07-13)_
- **Right-side context indicators** (Lightning) — **CALIBRATING x%** (explains why it won't engage,
  especially right after a car-swap recalibration), **STEER: STOCK / NO 4SIG PANDA** (surfaces a
  4-signal fallback or panda-flash mismatch that's otherwise invisible while driving), **RAIN −N**
  (rain-slowdown armed). All silent when healthy. _(updated 2026-07-12)_
- **Confidence ball** — a comma-4-style ball on the right edge showing the model's own confidence in the
  current plan (teal-green high / amber mid / red low). Display-only. _(updated 2026-07-11)_
- **LONG MISMATCH red warning** — flags the dangerous "Alpha Long toggled ON but the session is still in
  shadow" state (the persistent CarParams lags a session). _(updated 2026-07-12)_
- **Live 3-state CES button + Hide-CES-Debug toggle**, **speed-limit / road-name display**, and standard
  update controls (`DisableUpdates`, `SnoozeUpdate`, updater branch/description). _(updated 2026-07-10)_

---

## 8. Device / state

- **Auto-update self-deploy** — `/data/openpilot` is a git checkout of `3devpnw`; the stock updater
  fetches (~1.5 h or via `SIGHUP`) and build-on-boot installs at the next reboot/ignition-off.
  opendbc/panda ride as SHA-pinned submodules (`master-pnw`). _(updated 2026-07-10)_
- **Updater runs onroad** — the update fetch was `only_offroad`; it now runs onroad so a download isn't
  stranded when the car is always in use. _(updated 2026-07-10)_
- **Self-hosted pairing/connect URLs** — the pairing QR and connect URLs point at the self-hosted
  endpoint. _(updated 2026-07-13)_
- **Persistence guards** — `rm -rf /data/safe_staging/finalized`, `prebuilt`, `DisableUpdates` handled
  by the deploy flow so a reboot can't revert the install or reflash the panda to stock. _(updated 2026-07-10)_

---

## 9. Safety posture

- Priority order: **safety > stability > quality > features.**
- New feature toggles default **OFF**; none touch panda safety, with **one deliberate exception**: the
  4-signal Ford lateral **does** ship a custom panda safety mode (reviewed, latch-hardened, Tesla safety
  byte-identical, deployed only after a driver-authorized reflash — see `docs/pnw/FORDSAFETY2PNW.md`).
- Feature code **never** branches on `carFingerprint` — it consumes capability views in `pnw_vehicle.py`
  so the Tesla and Lightning can't corrupt each other's behavior.
- Tesla legacy safety mode is `tesla_legacy.h` (counter + checksum validation load-bearing — never
  weakened). Tesla changes are intentionally **not** submitted upstream (too niche).

---

## Where the detail lives

This file is a high-level index. The authoritative per-feature docs (deploy steps, pitfalls, param
registry) live in the workbench and on the branch:

- `docs/INDEX.md` — complete tree-wide catalog of every doc
- `docs/DEVICE-STATE.md` — source of truth for what's deployed on the 3X (full param registry)
- `docs/CHANGELOG-2026-07-01.md` — the 06-29→07-06 changelog; `CHANGELOG-2026-07-12.md` — the 07-11/12
  "Ford weekend"
- `pnw/CLAUDE.md` — the PNW distribution overview
- Branch-canonical: `docs/pnw/SHARPCURVE2PNW.md`, `docs/pnw/CES_I90.md`, `docs/pnw/CURVESLOW2PNW.md`, `ICBM2PNW.md`,
  `docs/pnw/SPEEDADJUST-EXECUTOR.md` (the unified stock-ACC button-management design: icbm2pnw + speedadjust2pnw),
  `docs/pnw/FORDSAFETY2PNW.md`, `docs/pnw/FORDLONG2PNW.md`, `docs/pnw/LOCATION2PNW.md`,
  `docs/pnw/LEBOWSKI2PNW.md`, `docs/pnw/UPSTREAM2PNW.md`, `CREDITS.md`
- Workbench per-effort: `docs/CES.md`, `docs/VTSC.md`, `docs/MAPD-SYSTEM.md`, `docs/AUTO2XNOR.md`,
  `docs/BSM2XNOR.md`, `docs/NETWORK2XNOR.md`,
  `docs/CONNECT2XNOR.md`, `docs/DEFER_HD_UPLOAD.md`, `docs/FORD.md`, `docs/RAVEN.md`

> **Discrepancy flags (for review):**
> - `DEVICE-STATE.md`'s param registry was last fully audited 2026-07-07 and its "weekend added only
>   `Ces2Core`+`CESTurns`" note (07-12) **omits `RainMode` and `CalibrationCar`**, which are present in
>   `3devpnw:openpilot/common/params_keys.h` — the registry should be re-audited.
> - Green Light Alert ships with **no param** (always on) — intentional, per the 07-12 driver decision.
> - Status tags here are point-in-time; validate "deployed" claims against `docs/DEVICE-STATE.md` and
>   the live device before relying on them.
