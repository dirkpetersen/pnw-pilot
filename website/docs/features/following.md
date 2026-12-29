# Following, stopping, starting

<p class="lead">The controls that the car already has set the distance: the gap button on the Ford's wheel and the dial on the Tesla's stalk.</p>

## The distance to the car ahead

### Ford F-150 Lightning: the gap button

The truck shows one to four bars. openpilot reads this setting and keeps the time to the car ahead that belongs to it. The curve follows Ford's own cruise control.

| Speed | Gap 1 | Gap 2 | Gap 3 | Gap 4 |
|---|---|---|---|---|
| 31 mph | 1.57 s | 1.67 s | 2.03 s | 2.53 s |
| 40 mph | 1.45 s | 1.55 s | 1.94 s | 2.44 s |
| 51 mph | 1.40 s | 1.44 s | 1.87 s | 2.30 s |
| 60 mph | 1.36 s | 1.39 s | 1.76 s | 2.30 s |
| 76 mph | 1.30 s | 1.39 s | 1.76 s | 2.30 s |

Gap 1 is a little longer than Ford's from 51 mph. The camera of the comma sees the car ahead with more noise than Ford's radar does, and a longer gap needs fewer brake requests.

### Tesla Model S: the dial on the stalk

| Position | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
|---|---|---|---|---|---|---|---|
| Time | 1.25 s | 1.45 s | 1.65 s | 1.85 s | 2.05 s | 2.25 s | 2.45 s |

When you turn the dial while openpilot is engaged, the screen shows the new position, for example "Gap 3 of 7".

The plan adds 6 m to this. If the comma loses the dial, the last position stays, and the gap never gets shorter by that.

## Easing off instead of braking

<p class="only">Lightning with openpilot speed control</p>

Above 40 mph in Experimental mode the truck keeps its distance with small changes: it lets go of the gas early, mostly with the motor alone. When the car ahead needs more than that, or the driving model
brakes, the full plan takes over in the same step.

In a simulation with 37 minutes of recorded drives, this gave 0.81 brake requests per minute in place of 1.81. It was never driven on the road.

## Stopping closer

<p class="only">Lightning with openpilot speed control, in Experimental mode</p>

Behind a car that stands, the truck aims for a distance that follows the gap setting: **5, 7, 9 or 11 ft** between the bumpers. In a simulation gap 1 stops at 5.0 to 5.6 ft. The real distance also depends on how exactly the camera measures.

If the camera loses the very near car, the truck holds until it sees that the car left, or until you press the gas.

## Starting by itself

<p class="only">Both cars with openpilot speed control, in Experimental mode</p>

The car starts from a stop when the path of the driving model opens, for example at a green light, or when the car ahead moves on. The brake or the gas ends such a start at once.

!!! warning "It does not look at the colour of the light"
    The car sees that the way opens, not that the light is green. If the path opens at red, it starts. Watch the light and be ready to brake.

On **both cars** a green banner with a sound says "Light is green" or "Car ahead is leaving" when you stand. This works also without openpilot speed control.

## Settings and defaults

| Setting | Default | Car | Effect |
|---|---|---|---|
| Driving Personality | Standard | both | With a gap button or dial it does not set the distance any more, only how smoothly gas and brake work. |
| Disable Steady Following | off | Lightning | On: the old way of following. |
| Keep Very Safe Distance Behind Cars | off | Lightning | On: the longer distance at a stop. |
| Disable Auto Start | off | both cars | On: you start the car. |
| Disable Model Lead Prediction | off | both | On: the follow control does not use what the model expects from the car ahead. |

## Limits

- On the Lightning all of this needs **openpilot Longitudinal Control (Alpha)**, which is off by default. Without it, Ford's own cruise control follows, stops and starts.
- When a car stands up to about 33 ft beyond a stop line, a crosswalk or a person, the truck can roll slowly over the line or toward the person. Keep your foot ready at the brake.
- The gap curve, the dial, easing off and the closer stop come from the last days of December 2026. The dial had one short drive, with smaller steps than in the table. The others have no road test yet. The automatic start in the Tesla is not yet judged on the road.

[All entries about speed control](../list/speed-control-following-and-stopping.md){ .more }
