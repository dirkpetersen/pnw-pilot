# Features

<p class="lead">openpilot steers, brakes and accelerates. These are the parts that PNW Pilot adds, or tunes for two cars and the roads of the Pacific Northwest.</p>

Most ideas come from other openpilot projects. The page [Credits](../credits.md) says who had them first.

!!! note "How new is this version?"
    The base changed to openpilot 0.11.3 on 2026-12-28. Since then it had one short drive, in the Tesla: about 4 minutes, up to 37 mph. There is no drive in the
    Lightning yet. Tests and replays of recorded drives cover the rest. Numbers from real drives on these pages were measured with the version before, 0.11.1.

## On the road

| Topic | In one sentence |
|---|---|
| [Curve database](curves.md) | The car slows for a curve by what it measured there on earlier drives. |
| [Police ahead](police.md) | Waze reports on the driving screen, and an optional slowdown before them. |
| [Chargers and rest areas](chargers.md) | The next fast charger with its price, and the next rest area on your side. |
| [Speed limits](speed-limits.md) | The limit on the screen, an optional slowdown when it drops, and a push up to the set speed. |
| [Experimental when needed](ces.md) | Calm cruise control on the open road, the driving model for lights and curves. |
| [Following, stopping, starting](following.md) | The gap button of the Ford and the stalk dial of the Tesla set the distance. |
| [Steering](steering.md) | Lane centering, lane changes, and a wheel that gives way to your hands. |
| [Steering-only mode](steering-only.md) | The brake ends the speed control. The steering goes on. |
| [Driver monitoring](driver-monitoring.md) | What is different from openpilot, and when the car locks you out. |

## Around the car

| Topic | In one sentence |
|---|---|
| [Big model on a laptop](jetlink.md) | A gaming laptop runs the large driving model, the comma keeps control. |
| [Network and uploads](network.md) | Which network the comma takes, what it sends and where, and SSH from anywhere. |

There is much more. [All features](../list/index.md) has the complete list with a filter.
