# Curve database

<p class="lead">A map can only guess how fast a curve feels. A car that was there before can know it. PNW Pilot measures the curves on your drives and uses the result the next time.</p>

## Why it is needed

At higher speeds the car must know about a curve early, so that it can slow down gently. The two usual sources are not always good enough for that:

- **The camera sees the curve late.** The faster the car drives, the less time is left after the driving model understands how sharp the curve is. This is true at least for the smaller model that runs on the comma itself.
- **The map is not exact.** The curve speed is calculated from the shape of the road in OpenStreetMap. That shape is often drawn with only a few points, so a mild curve can look sharp, or a sharp one mild.

The curve database fills this gap. The car already knows how sharp the curve really is before the camera can see it. So it comes to the curve in a more stable way at higher speed: it starts to slow down early where that is needed, and it does not brake for a curve that only looks sharp on the map.

## What real drives show

The pictures come from the drives of the owner of this fork, in a Model S and an F-150 Lightning.

<div class="curve-db">
--8<-- "curve-db/map.html"
--8<-- "curve-db/olympia.html"
--8<-- "curve-db/portland.html"
--8<-- "curve-db/passes.html"
--8<-- "curve-db/many.html"
--8<-- "curve-db/totals.html"
</div>

<a class="more" href="../img/curve-database.svg" download>Download the picture</a>

| Curve, posted limit | Map alone | With the database | Why |
|---|---|---|---|
| I-5 at Olympia, northbound, 60 mph | 42 mph | 57 mph | The drives show a much milder curve than the map: 62 mph at the map's own side force. The database adds 15 mph to the map at most. |
| I-5 in Portland, southbound, 50 mph | 44 mph | 50 mph | The map is nearly right. The Lightning allows 2.5 m/s² to the side, the map 2.0, and that gives 52 mph. |

- The speeds are for the Lightning, with the cruise control set to the posted limit. They are calculated from the map and the table, not the speeds that were driven.
- They follow from a side force. They are not a speed recommendation: the posted limits apply.
- Of 55 highway curves that were compared, the map was within 5 mph on 39 and more than 5 mph too low on 11. On 5 the map often had no number, so they are not in the picture.
- The table in the pictures is from October 2026: 70 days with drives, 21,947 road points with a learned value, about 964 km of road with each direction counted.
- The coast and the rivers are from Natural Earth (public domain).

## What the driver sees

You come to a curve with the cruise control at 65. The car slows before the curve, is slowest where it needs to be, and speeds up again after it. On a road that it knows, it slows
less for a bend that only looks sharp on the map.

The box at the lower right of the screen says that a slowdown runs, and why.

## How it works

1. **Measure.** On each drive the log keeps how sharp each curve really was, from the turning rate of the car. It also keeps the reasons why a pass does not count.
2. **Collect.** Programs outside the car put many drives together. One row is one curve, in one direction, on one branch of the road. A row needs drives on more than one day that agree
   with each other.
3. **Approve.** A new table is not used by itself. It must be approved before a device can load it.
4. **Install.** The device looks once an hour, loads the table over an unmetered network, and checks it with the same code that will use it. It installs it only when the car is
   not driving. The last 5 tables stay as a backup. It never restarts the device: the new table counts from the next start of the car.
5. **Drive.** When the map shows a curve ahead, the car looks for a row for this place and this direction. The speed follows from the sharpness and from the side force that is allowed.

## What decides

What was measured goes before what the map says.

| Situation | Model S | Lightning |
|---|---|---|
| Good row for this curve | The row decides, up to 3.6 m/s² to the side (3.3 from 80 mph). | Speed for 2.5 m/s² to the side. It may be lower than the map says, or up to 15 mph higher, but at most 10 mph over the posted limit. |
| Few or old drives | The row is not used, the map decides. | The row can only raise the speed, to at most 5 mph over the fastest drive there. |
| Never driven | A curve that the map marks is taken at 1.15 times the posted limit at most. If the limit is not known, the map decides. | The map decides. |
| Curve that only the camera sees | The camera slows the car. | The camera slows the truck when the curve is at least 2.75 s away. |

Your set speed is always the upper limit. A curve slowdown never makes the car faster than you asked for.

### Two cars, two ways to slow down

- On the **Model S** openpilot controls the gas and the brake, so the curve speed goes into its plan.
- On the **Lightning** with Ford's own cruise control, openpilot cannot brake. It presses the set speed button instead: one step per press, down before the curve and up again after it.
  This idea is called ICBM and comes from sunnypilot; BluePilot brought it to Ford.
- On the **Lightning** with openpilot speed control, the plan slows down with the map and the camera.

## Settings and defaults

| Setting | Default | Effect |
|---|---|---|
| CES Mode | Off | **Curve slowing runs only when this is Light or Standard.** See [Experimental when needed](ces.md). |
| Disable Curve DB Auto-Install | off | The device loads approved tables by itself. |
| Rain slowdown | None | Light takes 3 mph off the curve speed, Heavy 5 mph. You set it by hand. |

## Limits

- **The table is private.** It shows where somebody drives, so it is not in the repository and not on this website, except for the few highway examples above. A new installation has no table and uses the map and the camera.
- The database knows the curve, not the day. It does not see ice, gravel or a closed lane.
- It works where the map program is sure which road the car is on. On a ramp, on an unknown road, or when the position is lost, the car goes back to the map and the camera.
- The camera sees up to about 8 s ahead, the map up to 500 m. A sharp curve after a fast road can still need your brake.

[All entries about curves](../list/curves.md){ .more }
