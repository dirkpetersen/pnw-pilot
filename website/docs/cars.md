# What works on which car

<p class="lead">One comma 3X moves between two cars and finds out by itself which one it is in. Each car gets only the parts that it can use.</p>

The **Tesla Model S** is a 2021 Long Range Plus, type Raven, with Autopilot hardware 3. The **Ford <span class="keep">F-150</span> Lightning** is from 2025. Other cars are not tested with this build.

## Two ways to drive the Lightning

The Tesla always drives with openpilot's own speed control. The Lightning has a choice:

- **Ford's cruise control** (default). Ford's radar keeps the distance and stops the truck. openpilot steers, and it can change the set speed with button presses.
- **openpilot speed control**, called *Alpha Long*. openpilot controls the motor and the brakes, with the camera only. It is an alpha function of openpilot, you switch it on yourself.

## The matrix

<div class="wide" tabindex="0" role="region" aria-label="Features by car" markdown="1">

| Feature | Model S | Lightning, Ford's cruise | Lightning, Alpha Long |
|---|---|---|---|
| **Speed** | | | |
| Change between Chill and Experimental (CES) | yes | no | yes |
| Slow down for curves | yes | with button presses | yes |
| Learned speeds from the curve database | yes | yes | no, map and camera |
| Slow down for police or lower limits | yes | with button presses | yes |
| Set Speed Assist | yes | no | yes |
| Following distance | dial on the stalk | Ford's own | gap button |
| Ease off instead of braking | no | no | yes |
| Stop closer | no | Ford's own | yes |
| Start by itself | follows the car ahead | Ford's own | yes |
| **Steering** | | | |
| Lane centering | yes | yes | yes |
| Lane change without a push | yes | yes | yes |
| Blind spot check | yes | yes | yes |
| Steering-only mode after a brake | yes | yes | yes |
| Speed control comes back after a brake | with the stalk | by itself | with the button |
| Wheel gives way to your hands | yes | no | no |
| Path angle steering | no | yes | yes |
| Guard against two systems (FSD) | yes | not needed | not needed |
| **Screen** | | | |
| Police, chargers, rest areas | yes | yes | yes |
| Green light and "car ahead is leaving" | yes | yes | yes |
| Messages in the car's own cluster | no | yes | yes |
| **Data from the car** | | | |
| Radar for the car ahead | yes | Ford's own only | no, camera |
| Speed limit from the car's camera | no | yes | yes |
| GPS of the car for the map | no | yes | yes |
| **Extras** | | | |
| Big model on a laptop (Jetlink) | no | yes | yes |
| Keep the power outlets of the truck on | no | yes | yes |

</div>

A settings row that is only for one car is grey in the other one, with the reason. It is never hidden.

!!! note "Yes means: the code is there"
    It does not mean that a drive with 0.11.3 has tested it. See [how new this version is](features/index.md).

## The comma

Only the **comma 3X** is used and tested. The comma four is not tested and will probably not work.

More about each car: [Tesla Model S](list/tesla-model-s-raven.md), [Ford F-150 Lightning](list/ford-f-150-lightning.md), [car detection and panda safety](list/car-detection-and-panda-safety.md).
