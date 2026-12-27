---
updated: 2026-12-26
status: current
---

# Stop-and-go handoff (`stopgo2pnw`, op-long on the Tesla and the Lightning)

Shipped 2026-10-03 (`ccbac3ad98`, `8d3d1ef9de`, `56f242e18d`). Tesla (Raven) with openpilot longitudinal. Since 2026-12-26 (`stopgotruck2pnw`) also the Lightning with openpilot
longitudinal ("Alpha Long"); with the truck's own ACC nothing changes.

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

Limits while handed off: acceleration cap 0.8 m/s^2 (Lightning: 0.6 m/s^2 at a standstill, its gentle launch); ONE handoff per stop; at most 5 s.

The handoff ends (re-latches to the model) on: lead lost, lead off-lane, gap shrinking, lead stops, brake, forceDecel,
vEgo >= 1.3 m/s, or the e2e model braking (vEgo > 0.3 and e2e accel < -0.3).
It re-arms only after the lead has stopped for 0.5 s, ego is above 3 m/s, the driver presses gas, or op-long or the
switch goes off. Radar glitches ("lead lost", distance jumps) deliberately do NOT re-arm it: in a closed-loop sim they
caused repeated lunges when the model was right to hold.

### Extra rules without a radar (the Lightning)

- Only the lead that the truck stood behind can start it: it stood in our lane, clearly seen, at most 12 m ahead for 1 s in this stop. A lost lead,
  a lead beside our lane, a gap that its speed does not explain (2 m) or a step of 1 m to the side in one tick is another car.
- An e2e accel below -0.3, or no number, blocks and ends the handoff at a standstill too.
- The lead's own stop does not re-arm it: vision noise and cross traffic look the same. So in a queue the second start without a drive over
  3 m/s in between needs the driver's gas.
- While the truck still stands, the handoff ends after 4 s, or when the lead is over 20 m ahead: later the light may be red again. The 5 s count
  from when the truck moves (over 0.1 m/s), because its brake takes some time to release.
- An invalid `radarState` or `modelV2` is no lead.

A lead that leaves the lane at a red light (right turn on red) can still start the truck, as on the Tesla. The handoff ends when the lead is off-lane or lost.

#### The guard after the handoff (the Lightning only)

Above 0.3 m/s the model has no stop flag, and at a light it wants about 0 there. So a truck that a handoff brought to 1.3 m/s would roll on when the
lead is gone, and in Chill it would drive off. So from the start of a handoff until the model itself wants 0.1 m/s^2 or more for 0.5 s above 0.3 m/s:

- the model stays in the planner's minimum, also when CES goes to Chill, and Set Speed Assist does not lift it;
- when there is no lead in our lane for 0.2 s (up to 0.25 m more roll; one lost frame is not enough), the truck stops, also when a lead comes back. It asks
  for at most -0.8 m/s^2, reached at 1 m/s^3, and for `shouldStop` below 0.3 m/s as always. The truck's normal stops from 1.3 m/s ask for -1.2 (median of 26).

The guard also ends on gas, brake, disengage, the switch, and a new stop in Experimental. In Chill a new stop ends only the braking: the model stays in
the minimum until it goes, because Chill has no model stop of its own.

There is no time limit. If the model never wants to go, the truck stays at about 1.2 m/s, and stops when the camera loses the lead, until the driver
presses the gas. In 27 recorded starts behind a lead (24 with the driver's gas) the model wanted to go 0.5 to 1.7 s after 0.3 m/s.

A car that takes the lead's place in our lane without a break counts as a lead here: the MPC follows it.

## Telemetry

New memory param `StopGoStatus`; per-tick fields in the CES event log: `eng`, `lAct`, `e2eStop`, `mpcA`, `mpcStop`,
`stopHand`, `stopHandWhy` (why the handoff started or ended); `waitForModel` and `leadGone` are the guard. The event `stop_go_lead_gone` marks its stop.

## Kill switch

`curve.json`, key `tesla.stop_go_handoff` (default ON). Set `false` to restore the previous behaviour.
Lightning: key `lightning.stop_go_handoff`, read again within about 1 s when the file changes. A file that cannot be used means OFF.
There is no on-screen toggle yet (open owner question).

## Known behaviour change

Behind a creeping lead the car now creeps too (about 10.5 m gap, ends about 6 m behind, never under 4 m), and it follows
a left-turner once the turner is into the crosswalk.

Replay (112 stops, 26 engaged): 3 of 4 stuck stops fixed; the fourth (vision lost the lead for 3 s, longer than the 2 s
grace) is not.
