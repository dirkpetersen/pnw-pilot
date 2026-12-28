# Steering-only mode

<p class="lead">In openpilot a touch of the brake ends everything. Here the brake gives you the speed, and openpilot goes on steering.</p>

--8<-- "mads.html"

## What the driver sees

You brake for a car that merges. The speed control stops. The screen says **Steering only** and the border changes from blue to grey. The lane is still held. Then you go on:

- **Lightning with Ford's cruise control, foot off the brake:** openpilot presses Resume for you, and your old speed comes back. It waits 0.5 to 3 seconds, needs a clear road ahead, and never goes over the speed that you had set.
- **The same, but you accelerate and let go:** openpilot presses Set, at the speed that you drive then.
- **Lightning with openpilot speed control:** you press Resume or Set.
- **Model S:** the speed control stays off until you pull the cruise stalk.

No chime sounds when only the speed control goes off or on. A full stop of openpilot has its sound as before.

## How to switch everything off

- Lightning: press the cruise ON/OFF button once.
- Model S: push the cruise stalk once.
- Two brake presses within 1 second stop the automatic Resume. The steering stays.

## What decides

The panda, the safety chip between openpilot and the car, checks the steering on its own. It needs its own sign of life from openpilot for the steering, and it ends the steering when that is missing.
If openpilot thinks that it steers and the panda does not permit it for 2 seconds, you get **TAKE CONTROL IMMEDIATELY** with the loudest sound.

[Driver monitoring](driver-monitoring.md) works as in full control, also while only the steering is on.

## Settings and defaults

| Setting | Default | Effect |
|---|---|---|
| Disengage on brake | off | On: the brake ends both, as in openpilot. |

## Limits

- This mode changes something that openpilot drivers know well. Try it on a quiet road first.
- It needs the panda firmware of this project, and a setting (`PandaMadsSafety`) that is made by hand on the device. Without them the brake ends both, so a new installation starts like that.
- On 0.11.3 more faults end the steering than before, for example two speed messages that do not agree.

The mode is known as MADS and comes from sunnypilot.

[All entries about this mode](../list/steering-only-mode-mads.md){ .more }
