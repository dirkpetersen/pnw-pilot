# Experimental when needed

<p class="lead">openpilot can control the speed in two ways. PNW Pilot changes between them by itself, so you do not have to choose for each road.</p>

--8<-- "ces.html"

## Two ways to drive

**Chill** is a calm cruise control: it keeps the set speed and the distance to the car ahead. It does not know red lights.

**Experimental** also listens to the driving model. It slows for traffic lights, stop signs and curves, as far as the model sees them. On an open highway it can feel nervous.

Conditional Experimental Switching, **CES**, uses Chill as long as nothing is special. This is the **automatic** mode of the wheel symbol. The idea comes from FrogPilot.

## What decides

| Reason for Experimental | Rule |
|---|---|
| Curve | It needs 1.9 m/s² or more to the side. CES looks 3.5 s ahead with the camera and 10 s with the map. Above 55 mph only sharp curves count. |
| Stop | The driving model wants to stop. |
| Low speed | Under 40 mph without a car ahead, under 45 mph with one. Not where the limit is 50 mph or more. |
| Slow car ahead | You come closer to a slower car. |

Some rules hold the change back, so that it does not go to and fro:

- After a change, Experimental stays for at least 8 seconds and Chill for at least 5 (Light: 12 and 8).
- On the way to a stop CES never goes to Chill, and below 1 m/s the car is always in Experimental.
- When the car ahead really drives away in town, CES goes to Chill to follow it.

## What the driver sees

The wheel symbol at the top right is a button. A tap changes between automatic, Experimental and Chill for this drive.

Where openpilot controls the speed, each drive **starts in Experimental** (orange). The first tap goes to automatic. To start in automatic, set the row below. With Ford's own cruise control the drive starts in automatic. On the Lightning with openpilot speed control, a tap out of an Experimental that you chose yourself switches back to Ford's cruise control, and only at a stop with openpilot off.

| Colour | Meaning |
|---|---|
| White | Automatic, now in Chill |
| Yellow | Automatic, CES chose Experimental |
| Orange | Experimental all the time: the start of a drive, or your choice |

A small box at the lower right gives three status dots, warnings and slowdowns, and in automatic also the reason for the mode. In Chill it is hidden. At a stop it opens to a card with all values.

## Settings and defaults

| Setting | Default | Effect |
|---|---|---|
| CES Mode | Off | Light changes less often and brakes more softly in curves. Standard is the full version. [Curve slowing](curves.md) needs one of the two. |
| Start in Automatic Mode (CES) | off | On: each drive starts in automatic and not in Experimental. Grey without openpilot speed control. |
| Hide CES Debug Information | off | On: no box at the lower right. |

Two more rows belong to a second version of the rules, CES2. It runs beside CES and only writes to the log.

## Limits

- CES needs openpilot speed control. On the Lightning with Ford's own cruise control it cannot change the mode. There it only does the curve slowdown.
- openpilot 0.11.3 removed Chill from its own code. PNW Pilot keeps it. This part was written again for the new base and has had few miles.
- Experimental can miss a red light or stop for nothing. It is an aid, and the brake is yours.

[All entries about speed control](../list/speed-control-following-and-stopping.md){ .more }
