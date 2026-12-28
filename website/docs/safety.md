# Safety

<p class="lead">This is driver assistance. The car does not drive itself. You watch the road, you keep your hands ready, and you are responsible at all times.</p>

## Before you use it

- **It is a personal project.** One person builds it for their own two cars, and shares the code. It is not a product, and it is not made or approved by comma.ai, Tesla or Ford.
- **There is no warranty.** The [licence](https://github.com/dirkpetersen/pnw-pilot/blob/3devpnw/LICENSE) gives the software "as is", and openpilot calls itself [alpha quality software for research](https://github.com/commaai/openpilot#readme). You use it at your own risk.
- **You follow the law** of the place where you drive.
- **It changes often.** What worked yesterday can be different today.

## What it cannot do

- It can miss a red light, a stop sign, a person, an animal, a standing car or a thing on the road.
- It can steer or brake wrong, or stop its help at any moment.
- It does not know ice, snow or deep water.
- Police reports, speed limits and chargers on the screen come from other people. They can be wrong.

## How it is built

- Between openpilot and the car sits the **panda**, a small computer with its own rules. It refuses commands to the car that are outside its limits. PNW Pilot uses a changed version of these rules, for the
  older Tesla, for Ford's steering signals and for [steering-only mode](features/steering-only.md).
- The code is written by an AI, Claude Code. Automatic tests and a second AI review check it before it goes to a car.
- Version 0.11.3 had one short drive so far: about 4 minutes in the Tesla, up to 37 mph. It had none in the Lightning.
- The rules for [driver monitoring](features/driver-monitoring.md) are different from those of openpilot.

If you do not want to live with this, use [openpilot by comma](https://comma.ai) in its release version.
