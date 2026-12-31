# Speed limits and the set speed

<p class="lead">The screen shows the limit of the road. On request, the car follows it when it drops. And in Experimental mode the car really drives the speed that you set.</p>

## What the driver sees

- A **speed limit sign** beside the set speed. The value comes from OpenStreetMap.
- A **red banner** that blinks for up to 6 seconds when you enter a lower limit and are more than 30 % over it.
- With **Auto speed reduce** at *Police + Limits*, the car slows down when the posted limit drops.

## How the slowdown works

| Before the drop | After the drop |
|---|---|
| You drove at the limit or under it | The car goes to exactly the new limit |
| You drove over it, for example 10 % | The car keeps the same percentage over the new limit |

A lower limit must be there for 2 seconds before it counts, and a higher one for 3. So a short jump in the map does not brake the car. The speed changes softly, with 1.0 m/s² at most, and never
goes below 10 mph.

A lower zone sets your speed **once**. With the cruise control of the car itself, it does not speed up at the end of the zone. You do that.

**You can always say no.** Change the set speed, and the slowdown ends for this limit. In the Tesla you can also press the gas: the car then keeps the speed at which you let go, until the limit changes.

## Where the limit comes from

The map gives the limit on both cars. The device loads the map of the state that you are in by itself.

The Lightning also reads signs with **its own camera**, and openpilot takes that value from the car. A lower sign, for example at a work zone, counts after 3 seconds. A higher sign counts only when the
map had no limit for 10 seconds. This is used in the USA only.

The Tesla Model S HW3 sends a limit too, and the same rules use it. It comes from **the Tesla's own map**, not from signs, and it can be old. Where it is lower than our map, the car slows down for it.

## Set Speed Assist

In Experimental mode the driving model controls the speed, and it often stays under the speed that you set. The assist lifts the acceleration toward the set speed.

- It starts at 11 mph and is full at 18 mph.
- It never lifts when the confidence ball is red, when you steer, or when a car is near in front.
- A curve, a lower limit, a police report and the car ahead still hold the speed down.
- It does not see red lights or stop signs. When the driving model wants to slow down, the assist does not work against it.

The idea and the curve come from [Zeph Leggett](https://github.com/zephleggett) of zoompilot.

## Settings and defaults

| Setting | Default | Effect |
|---|---|---|
| Auto speed reduce | Off | *Police + Limits* turns the slowdown on. *Police* is for [reports](police.md) only. |
| Disable Gas Speed Hold | off | Model S. On: the car slows again after you let go of the gas. |
| Disable Car Speed Limit | off | Lightning and Model S HW3. On: only the map counts while the map has a limit. |
| Disable Speed Assist | off | On: the driving model alone chooses the speed. |
| No Speed Limit Display/Warning | off | On: no sign and no red banner. |

## Limits

- The map can be wrong or old. The sign at the road counts, not the sign on the screen.
- The slowdown begins at the new limit, not before it. Looking ahead to the next limit is in the code, but it only writes to the log.
- Without a GPS position there is no limit from the map.

[All entries about speed limits](../list/speed-limits.md){ .more }
