---
hide:
  - navigation
---
# Settings

<p class="lead">The rows of the settings pages, with their defaults. This table comes from the feature list of the repository, so it changes with the software.</p>

## The rule: a switch in its default position is OFF

A switch that is **off** means: the software does what it was made to do. So a feature that runs by default has a switch with a name like *Disable X* or *No X*. Turn it **on** to stop that feature.

- **Disable Lane Centering**, off: lane centering works.
- **CES Mode**, Off: this is a selector, not a "Disable" switch. The feature is really off.

Some rows show the live state too, for example of Tailscale or of the curve table. A row for the other car is grey, with the reason.

The rows that change most how the car drives: **CES Mode** and **Auto speed reduce** (both start at Off), and on the Lightning **openpilot Longitudinal Control (Alpha)** on the Developer page (off).

--8<-- "generated/settings.md"
