---
updated: 2026-12-26
status: current
---

# Stop-and-go handoff (`stopgo2pnw`, op-long on the Tesla; log only on the Lightning)

Shipped 2026-10-03 (`ccbac3ad98`, `8d3d1ef9de`, `56f242e18d`). Tesla (Raven) with openpilot longitudinal. On the Lightning with openpilot
longitudinal ("Alpha Long") this handoff alone starts nothing (`stopgotruck2pnw`, see "The Lightning" below). Since `autostart2pnw` it starts the truck when
Ford's own lead object agrees: [AUTOSTART2PNW.md](AUTOSTART2PNW.md). Where this file says "log only" or "never starts", it means the handoff alone.

## Problem

At a stop, the end-to-end model sometimes keeps holding the car after the lead has clearly pulled away ("not resuming").
A replay of 112 stops found most "not resuming" cases (86) were op-long simply OFF (driver manual, brake cancelled
cruise, gas and steer); those are not this feature's job. The Tesla cannot re-engage longitudinal by itself after a
brake press: panda safety requires the driver's stalk, and a spoofed stalk frame would collide with the real sender.
This feature covers the remaining case: op-long ON, stopped, lead gone.

## Rule

While stopped, the stop decision is handed to the lead-aware MPC when ALL hold:

- the lead is in lane and vision-confirmed, and radar-backed when the car has a radar for openpilot. The Lightning has none
  (`radarUnavailable`), so there the camera alone is enough, with the extra rules below;
- the lead is pulling away: at least 8 m away and opened at least 1 m over 1 s.

Limits while handed off: acceleration cap 0.8 m/s^2; ONE handoff per stop; at most 5 s.

The handoff ends (re-latches to the model) on: lead lost, lead off-lane, gap shrinking, lead stops, brake, forceDecel,
vEgo >= 1.3 m/s, or the e2e model braking (vEgo > 0.3 and e2e accel < -0.3).
It re-arms only after the lead has stopped for 0.5 s, ego is above 3 m/s, the driver presses gas, or op-long or the
switch goes off. Radar glitches ("lead lost", distance jumps) deliberately do NOT re-arm it: in a closed-loop sim they
caused repeated lunges when the model was right to hold.

### The Lightning: log only, with extra rules because it has no radar

The truck never starts by this. It writes what the handoff would have done (see Telemetry). The rules of the gate:

- Only the lead that the truck stood behind can start it: it stood in our lane, clearly seen, at most 12 m ahead for 1 s in this stop. A lost lead,
  a lead beside our lane, a gap that its speed does not explain (2 m) or a step of 1 m to the side in one tick is another car.
- An e2e accel below -0.3, or no number, blocks and ends the handoff at a standstill too.
- The lead's own stop does not re-arm it: vision noise and cross traffic look the same. So in a queue the second start without a drive over
  3 m/s in between needs the driver's gas.
- While the truck still stands, the handoff ends after 4 s, or when the lead is over 20 m ahead: later the light may be red again. The 5 s count
  from when the truck moves (over 0.1 m/s), because its brake takes some time to release.
- An invalid `radarState` or `modelV2` is no lead.

**Why log only.** On 2026-12-26 the gate gave 16 handoffs in 29 stops behind a lead, all with a go of the driver or the truck within 5 s. But in 6 of the 7
after 13:30 PT the model had already released the stop itself, 0.25 to 0.95 s earlier: it was sure to help in 1 of 7. Against that stands a red light: above
0.3 m/s the model has no stop flag and wants about 0, so a truck that the handoff brought to 1.3 m/s rolls on when the lead turns right on red. A guard
against that (`d8600049b`) was removed after the third BLOCK of the reviews.

**Decide with the log.** Count the would-starts where the model still says stop and the driver has not pressed the gas 2 s later. Then look at the lead in the
samples: is it lost, beside our lane, or another car? These are the false starts. The truck judges nothing itself: two reviews found wrong flags, and a
script on the laptop can be corrected without a new version.

#### Cases that a later design must handle

From the reviews of `d8600049b`, each one needs a failing test first:

1. The handoff ends before the truck rolls, but the +0.6 m/s^2 request is still in the brakes and carries it over 0.3 m/s.
2. Our lead turns off, and in the same moment the camera takes a car beyond the red light: "a lead is there" is not "our lead is there".
3. Chill, no lead, green light: the start and the stop for the lost lead repeat without end between 0 and 0.2 m/s.
4. No speed limit: the guard lives on to 22 mph, and a lead that turns off makes the truck brake on a free road.
5. A model accel that is no number makes the target no number (`min(nan, x)`), and controlsd makes 0 of it: no braking.
6. The model wants +0.15 for the last metres to the stop line: this counts as its "go", and in Chill the truck then drives through the red light.
7. One bad `modelV2` frame makes it invalid for 1 s: that looks like a lost lead, and the truck stops in traffic.
8. A slow glide of the gap (up to 4 m/s) from our lead to another car passes the jump check.
9. A closed-loop test must assert that the handoff really ran, and must not read the host's `curve.json`.

The smallest design that we found: IDLE, HANDOFF, GUARD, STOP, HOLD. One check "still our lead" for all. STOP ends only when the truck stood for 1 s or by the
driver; HOLD keeps the model in the minimum, in Chill too, and never starts by itself. About 3 to 5 m of roll at a right turn on red stay.

## Telemetry

New memory param `StopGoStatus`; per-tick fields in the CES event log: `eng`, `lAct`, `e2eStop`, `mpcA`, `mpcStop`,
`stopHand`, `stopHandWhy` (why the handoff started or ended).

Lightning: `stopHand` is always false and `stopHandWhy` begins with `gate:`. Each start that the handoff would have made gives one line
`{"ev": "wouldStart"}` in `ces_events` 6 s later, without coordinates:

- `start`: time of the would-start, UTC epoch. `mono`: when the record was closed; ces_pnw refuses one from before its own start (the drive before) and logs it.
- `s`: about 15 samples, every 0.5 s from 1 s before to 6 s after, each `[t, dRel, yRel, vLead, modelProb, vEgo, model says stop, gas]`. Null = not there, no
  number, or `modelV2` not valid. `t` is real time, so a slow `modeld` gives fewer samples. `gas` = pressed at any time since the sample before.
  Fewer samples after 0 can also mean that a new would-start came first.
- Known limit: ces_pnw reads about once a second. When the next record closes within that second (would-starts
  about 1 s apart), the first one is lost without a log line.

The model has no stop flag at 0.3 m/s or more: "no stop" there says nothing. The camera's gap of a real lead makes steps of 2 to 4 m, so one step is no proof of
another car. The small and the big model apart: `customReserved8` in the qlog at the same time (5 Hz: `smallShouldStop`, `bigShouldStop`).

## Kill switch

`curve.json`, key `tesla.stop_go_handoff` (default ON). Set `false` to restore the previous behaviour.
Lightning: key `lightning.stop_go_handoff` (it switches the log off), read again within about 1 s when the file changes. A file that cannot be used means OFF.
There is no on-screen toggle yet (open owner question).

## Known behaviour change

Behind a creeping lead the car now creeps too (about 10.5 m gap, ends about 6 m behind, never under 4 m), and it follows
a left-turner once the turner is into the crosswalk.

Replay (112 stops, 26 engaged): 3 of 4 stuck stops fixed; the fourth (vision lost the lead for 3 s, longer than the 2 s
grace) is not.
