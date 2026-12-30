# Credits

<p class="lead">Almost every idea in PNW Pilot was somebody else's idea first. We ported it, tuned it for two cars and joined it together. If you like something here, thank these people.</p>

## The projects under it

| Project | What it gave |
|---|---|
| [openpilot](https://github.com/commaai/openpilot) by comma.ai | The driver assistance system that everything here builds on, and the driving models |
| [xnor-tech](https://github.com/xnor-tech) | The direct base of this fork: support for older Teslas and for two pandas |
| [sunnypilot](https://github.com/sunnypilot) | Cruise button control (ICBM), steering-only mode (MADS), the green light alert, much of the turn speed control |
| [BluePilot](https://github.com/BluePilotDev) | Steering for Ford, the Ford version of ICBM, the displays in the Ford cluster, Ford's lane keeping as a fallback, the brake module warning, Lightning firmware versions, the choice of a connect server |
| [FrogPilot](https://github.com/FrogAi) | The idea to change to Experimental only when it is needed |
| [StarPilot](https://github.com/firestar5683) | Lane centering |
| [zoompilot](https://github.com/zoompilot/zoompilot) | Set Speed Assist and Jetlink |
| [mapd](https://github.com/pfeiferj/mapd) | Speed limits and curves from OpenStreetMap |

## The people behind the features

| Feature | People |
|---|---|
| Tesla Raven and older Teslas | [Lukas Loetkolben](https://github.com/lukasloetkolben) (xnor-tech), Robbe Derks (comma.ai), and years of earlier Tesla work such as BogGyver's |
| Curve slowdown with the car's own cruise (ICBM) | [Jason Wen](https://github.com/sunnyhaibin) invented it, [alan-polk](https://github.com/alan-polk) brought it to Ford, with [Lukas Loetkolben](https://github.com/lukasloetkolben) and [Anthony Santilli](https://github.com/tonesto7) |
| Ford steering, with curvature and with path angle | [alan-polk](https://github.com/alan-polk) (BluePilot), with Anthony Santilli and John Christman |
| Experimental when needed | [FrogAi](https://github.com/FrogAi) |
| Dynamic Experimental Control, which we studied | Jason Wen, Rick Lan (dragonpilot), [Kumar Desai](https://github.com/rav4kumar), Anthony Santilli |
| Green light alert | Jason Wen and the sunnypilot team, FrogAi |
| Map speed limits and curves | [Jacob Pfeifer](https://github.com/pfeiferj), and the [Move Fast](https://github.com/move-fast) team |
| Lane centering | [firestar5683](https://github.com/firestar5683) (StarPilot), and later ideas of alan-polk |
| Set Speed Assist, and Jetlink with the big model on a computer | [Zeph Leggett](https://github.com/zephleggett) (zoompilot) |
| Wheel that gives way (Tesla) | Penduras |

The repository has [the long version](https://github.com/dirkpetersen/pnw-pilot/blob/3devpnw/CREDITS.md), with files and dates.

## Data

- Map data: [OpenStreetMap](https://www.openstreetmap.org/copyright) contributors, under the Open Database License
- Charging places: the Alternative Fuels Data Center of the US Department of Energy
- Police reports: users of Waze

## Thank you

To everybody above, to the communities of sunnypilot, BluePilot, FrogPilot, dragonpilot, StarPilot, zoompilot and xnor-tech, and to comma.ai for making openpilot open.
