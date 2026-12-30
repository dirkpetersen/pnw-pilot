---
updated: 2026-12-29
status: built, on by default on every car with openpilot longitudinal, not driven yet
---

# fullstop3pnw: no "California stop"

**Why.** Owner, 2026-12-29: with no car ahead the car slows to walking pace at a stop and rolls on. It must stop completely, then drive on slowly by itself.

**Cause.** The driving model plans it so. At a stop sign (Lightning, 2026-12-24) its plan never went under 0.8 m/s and its path was always over 28 m long:
it never planned a stop. No limit in the planner is wrong.

## The rule

Only in Experimental with openpilot longitudinal (`PnwVehicle.op_long`), code `fullstop_pnw.py:FullStop`, last step of the plan in `longitudinal_planner.py`.

1. **Begin.** openpilot drove over 5 m/s (11 mph) and is now under 2 m/s (4.5 mph), and for 0.15 s the model's plan does not end in a stop (its path ends 30 m
   away or more, or it wants to speed up). No car that the camera confirms within 20 m for 1 s. Steering wheel under 45 degrees.
2. **Stop.** At least 0.7 m/s² of braking, with a ramp of 2 m/s³, about 2.9 m from 2 m/s. When the model brakes harder, its braking counts.
3. **Stand** for 1 s.
4. **Start.** Only if today's plan goes by itself (no `shouldStop` of the model or the MPC, accel above 0, no braking of the model) and the path ends 30 m away or more, for
   0.5 s. Then 0.7 m/s² (the green light start has 1.0) until 2 m/s, and a limit that rises until 5 m/s. The MPC stays the ceiling.
5. **The model wants to stay:** the car stays, as at every other stop. After 3 s more the rule is over; a later start is the automatic start (AUTOSTART2PNW.md) or the gas.

Gas, brake, openpilot off, Chill, a dead message or a GO of the automatic start end it at once. One time for each stop: the next one only after 5 m/s. So it does
not come again after a tap on the gas. A car that still rolls after 8 s is given up, with an error in the log.

**It never starts where the plan of before would have stayed.** The start needs that plan to go. But it is stronger: 0.15 m/s² does not move the Tesla, 0.7 does.

## Where it can and cannot make a full stop

| Case | Full stop? |
|---|---|
| The model slows to under 2 m/s and goes on, no car near | **yes**, also when the model never planned a stop |
| The model slows, but stays over 2 m/s (4.5 mph) | **no** |
| The model does not see the stop and does not slow down | **no**. Nothing here looks for signs or lights |
| A car within 20 m in the last second (also: we follow it over the line) | **no**, as before |
| Steering wheel over 45 degrees | **no** |
| Automatic mode in Chill, stock cruise control, or the driver's foot on the gas | **no** |

## Replay on real logs (2026-12-29, open loop)

All rlogs on the laptop, both cars: 121 minutes with openpilot speed control in Experimental. Openpilot stood 25 times with no car ahead.

- **3 rolling stops without a car ahead (slowest 0.4, 1.4 and 1.6 m/s). The rule acts at all 3.** It cannot be seen in a log what the model says after the car really stands.
- By the map (OpenStreetMap, no video): one is a stop sign, one is a place with marked crossings only, and **one is a traffic light** (Tesla). There the path jumped
  from 7 to 72 m at 0.9 m/s, so the light probably turned green just before we stood. The rule makes a stop of 1 to 2 s there that nobody needs.
- 4 more times it begins 1 to 2 s before the model stops by itself. The model braked harder than the rule at 3 of them. After these 4 stops the start condition was
  never true: **0 starts**.
- At all 25 stands without a car ahead the start condition was true in the first 4 s only once (after 3.4 s, today's plan released its stop at 3.0 s), and the rule had not acted there.
- Today's Tesla drive (000004f8, 7 minutes): no action. Its slow points were behind a car or driven by the driver.

## Risks

- **It does not look for cross traffic.** The driver must look, as at every start.
- **A stop on a light that just turned green**, with a car behind us. See above.
- **It may not start again.** Standing cars at stop signs mostly get "stay" from the model (stop sign study 2026-12-28). Then the driver taps the gas, as today.
- A place where the car rolls slowly for another reason, on a straight road (a gap for a left turn, a gate, a parking lot after 11 mph) also gets a stop.

## Toggle, log

`Disable Full Stop` (`DisableFullStop`, default 0), read once a second, no restart. Missing or damaged file = off, with a log line, because it moves the car.
Log: event `full_stop` at each change; `fullStop` in `StopGoStatus` and `ces_events`: `state` (`stop`, `hold`, `go`), `n`, `end`, `on`.

## How others do it (fetched 2026-12-29)

- commaai `master` `9a6f7ad53a`, xnor `xnor-dev` `a5b29fc59b`, sunnypilot `master`: nothing, the model's plan as it is.
- FrogPilot `FrogPilot` `4844737bc8`, `frogpilot_vcruise.py:update_force_stop`: when the model's own path has been a stop for 0.5 s and no car ahead matters, it keeps that stop to the
  end, also when the model changes its mind; gas ends it. It holds until the driver resumes. We use its idea of "gas ends it, and not again".
- StarPilot `StarPilot` `0b2061df`, `longitudinal_planner.py:force_stop_handoff`: the same, plus the car's own stop sign message on some brands, and many values for each car.
- **Why not their trigger:** they need a model that planned a stop. Two of our three rolls had none, or only for some ticks. Our trigger is the speed of the car.

Tests: `openpilot/selfdrive/controls/lib/tests/test_fullstop_pnw.py`.
