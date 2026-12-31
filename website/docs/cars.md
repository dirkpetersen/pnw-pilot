# What works on which car

## Only on the Ford <span class="keep">F-150</span> Lightning

These need the hardware or the network messages of the truck. The other two columns are [standard openpilot](https://github.com/commaai/openpilot) from comma (branch `master`) and [BluePilot](https://github.com/BluePilotDev/bluepilot) (branch `bp-dev`).

<div class="wide" tabindex="0" role="region" aria-label="Hardware features of the Ford F-150 Lightning" markdown="1">

| Feature | pnw-pilot | openpilot (comma) | BluePilot | Came from |
|---|---|---|---|---|
| The 2025 Lightning Flash is in the firmware list | yes | no | yes | BluePilot |
| Path angle steering | yes | no | yes, a setting, still in development | BluePilot, changed by us |
| Steering with all four values of Ford's steering message | yes | no | yes | BluePilot, changed by us |
| openpilot lets go when you turn sharply | yes | no | yes | BluePilot |
| "Take Control" when the steering computer of the truck is at its limit | yes | no: only a general steering limit warning | yes | BluePilot, changed by us |
| Steering-only mode after a brake | yes | no | yes | sunnypilot, changed by us |
| Cruise control comes back by itself after a brake | yes | no | no | our own |
| Press the accelerator to set a new cruise speed after a brake | yes | no | no | our own |
| openpilot changes Ford's set speed with button presses | yes | no (only cancel and resume) | yes | our own code, idea from sunnypilot and BluePilot |
| Set speed is right when the cluster shows km/h | yes | no (only Fords without CAN FD) | yes | our own |
| Speed limit from the sign camera of the truck | yes | no | yes | our own |
| GPS of the truck | yes | no | partly: only when the comma has no GPS fix | our own |
| Blue hands-free display in the cluster | yes | no | yes, a setting, off by default | BluePilot |
| openpilot messages in the cluster, such as "Resume Control" | yes | partly: only the hands-on-wheel warning | no | BluePilot |
| Lane changes shown in the cluster | yes | no | yes | BluePilot |
| Ford's lane keeping while openpilot does not steer | yes, off by default | no | yes | BluePilot |
| Motor braking first, fewer brake light flashes (Alpha Long) | yes | no | partly: a regen setting, off by default | our own |
| The motor brakes less hard at small gas (Alpha Long) | yes | no | no | our own |
| Warning when the brake module refuses to brake (Alpha Long) | yes | no | no | BluePilot |
| Turns the power outlets of the truck on again | yes | no | no | our own |
| Battery energy, range and charging power on the screen | yes | no | partly: battery values and a fast charge screen | our own |

</div>

## Only on the Tesla Raven Model S and X

A Raven Model X has no separate type in the code. It uses the type of the Raven Model S (hardware 3), so these features are also for the X. [Standard openpilot](https://github.com/commaai/openpilot) from comma cannot drive a Raven at all. "Newer Teslas" means the Model 3, the Model Y and the newest Model X. [xnor](https://github.com/xnor-tech/openpilot) is the branch `xnor-dev`.

<div class="wide" tabindex="0" role="region" aria-label="Hardware features of the Tesla Raven" markdown="1">

| Feature | pnw-pilot | openpilot (comma) | xnor | Came from |
|---|---|---|---|---|
| openpilot drives the Raven | yes | no | yes | xnor |
| Radar of the car for the car ahead | yes | no (newer Teslas only, with extra wiring) | yes | xnor |
| Second panda in the car | yes | no | yes | xnor |
| Steering-only mode after a brake | yes | no | no | sunnypilot, changed by us |
| The dial on the stalk sets the following distance | yes | no | no | our own |
| Push and pull of the speed stalk work as buttons | yes | no | no | our own |
| Guard against Tesla's own Autosteer or FSD | yes | no (newer Teslas only, not the Model X) | no | our own |
| Blind spot warning of the car stops a lane change | yes, Raven | no (newer Teslas only) | no: only the older Model S with hardware 1 | our own |
| Turn rate (yaw rate) from the car | yes | no | no | our own |
| Very short steering faults are ignored | yes | no | no | our own |
| A brake signal with no valid value ends control | yes | no (newer Teslas only, in the safety code) | no | our own |
| The wheel gives way to your hands | yes | no | no | Penduras, changed by us |
| Battery level and energy in the log | yes | no | no | our own |

</div>

!!! note "Only a Model S has been driven"
    No Model X was driven with this build. An X is found only if its firmware version is in the list.

*Came from* says where the code or the method comes from, as the commit history records it. *Our own* means that no commit or note names another source. More on [credits](credits.md).

Checked in the code on 2026-12-29: pnw-pilot `28e1eb9ae`, xnor `a5b29fc59`, BluePilot `6752d6f424`, standard openpilot `47e995718a`.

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
| Start by itself | yes, new | Ford's own | yes |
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
| Speed limit from the car itself | yes, new: only where our map has none | yes, its camera | yes, its camera |
| GPS of the car for the map | yes, new | yes | yes |
| **Extras** | | | |
| Big model on a laptop (Jetlink) | being tested | yes | yes |
| Keep the power outlets of the truck on | no | yes | yes |

</div>

A settings row that is only for one car is grey in the other one, with the reason. It is never hidden.

!!! note "Yes means: the code is there"
    It does not mean that a drive with 0.11.3 has tested it. See [how new this version is](features/index.md).

## The comma

Only the **comma 3X** is used and tested. The comma four is not tested and will probably not work.

More about each car: [Tesla Model S](list/tesla-model-s-raven.md), [Ford F-150 Lightning](list/ford-f-150-lightning.md), [car detection and panda safety](list/car-detection-and-panda-safety.md).
