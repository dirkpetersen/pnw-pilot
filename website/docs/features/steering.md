# Steering

<p class="lead">Each car has its own way to steer. On top of that, both get lane centering and lane changes that start with the turn signal.</p>

## Both cars

**Lane centering.** When the car is more than 8 cm from the middle and both lines are clearly visible, a small extra correction brings it back. It ends in 0.2 seconds when you signal. The idea and the base code come
from StarPilot. The Lightning has its own values.

**Lane change without a push on the wheel.** Put the signal on, and after 0.75 seconds the car changes the lane. This works on a freeway or trunk road of the map, or above 45 mph where the map has no answer.
On other roads you push the wheel, as in openpilot. A car in the blind spot stops the change, and so does the edge of the road.

**More steering in slow curves.** openpilot limits the side force to 3.0 m/s² at all speeds. With a limits file on the device, PNW Pilot allows more at lower speed, and the 3.0 again from 80 mph. Without that file nothing changes.

## Ford F-150 Lightning

The truck steers by **path angle**, the method of BluePilot 7.0. openpilot sends the angle of the path, and leaves the curvature signals of the Ford at zero. With *No Ford Angle Steering* the older method with four signals comes
back. That one has no recorded drive on the new version.

When you turn the wheel far by yourself, openpilot lets go and comes back after the turn. Before a very sharp turn where the lines are hard to see, the screen asks you to keep your hands ready. If the steering computer of
the truck is at its limit and the truck runs wide, openpilot tells you to take control.
Letting go in your turn and this message also come from BluePilot.

## Tesla Model S

**A wheel that gives way.** Push the wheel, and openpilot moves its line toward your push. It does not hold against your hands. This starts at 0.5 Nm and is full at 3.0 Nm. A push of more than about 3.1 Nm still switches the steering off.
The idea comes from Penduras.

**One system steers.** openpilot reads the Autopilot setting of the car. With *Traffic-Aware Cruise* it starts. With *Autosteer* or *FSD* selected it does not, and the screen says what to do. If the setting cannot be read, openpilot does not start either, and says that.

**Wheel weights cost steering.** A weight on the wheel takes away steering to one side. openpilot sees it on straight roads, says so, and takes curves to that side more slowly.

## Settings and defaults

| Setting | Default | Car | Effect |
|---|---|---|---|
| Disable Lane Centering | off | both | On: no extra correction. |
| Nudge for Lane Change | off | both | On: you must always push the wheel. |
| No Ford Angle Steering | off | Lightning | On: the older method with four signals. |
| Disable Sharp-Turn Hands Alert | off | Lightning | On: no message before a sharp turn. |
| Disable Cooperative Steering (Tesla) | off | Model S | On: the wheel holds its line. |
| Tesla: Comma overrides FSD | off | Model S | On: openpilot starts also when FSD is selected. |

## Limits

- A lane change checks the blind spot signal of the car and the road edge. It does not check for a fast car far behind you. You look, then you signal.
- Lane centering needs two good lines. On a worn or snowy road there is none.

[All entries about steering](../list/steering-and-lane-changes.md){ .more }
