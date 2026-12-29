# Big model on a laptop

<p class="lead">comma makes a large driving model that is too big for the comma 3X. With Jetlink a laptop runs it, 20 times a second, and the comma stays in charge.</p>

--8<-- "jetlink.html"

## What the driver sees

A small **JL** at the lower right of the driving screen:

| Mark | Meaning |
|---|---|
| Grey | No computer |
| Green, blinking | The big model gets ready |
| Dark green | The big model is ready, but the small model drives for the moment |
| **Bright green** | **The big model drives** |
| Orange, blinking | The computer answers, but too late too often |
| Orange | Something is wrong. The row *Disable Jetlink* says what. |

When the big model stops while it drives, the screen says **BIG MODEL LOST / Small model drives** and a short falling tone sounds. You do not have to do anything for that: the small model had its answer
ready all the time.

## How it works

1. The comma's own model runs on each camera frame, as always.
2. About 22 to 30 ms after the camera, the same frame goes over USB to the laptop.
3. The answer must be back 46 ms after the frame. If it is not there, an older answer of at most 4 frames counts. After that the small model drives.
4. A chooser in the comma compares the two answers and lets the big model drive only inside narrow limits.

## What decides

The big model may differ from the small one by 0.5 m/s² to the side (1.0 below 20 mph), 0.3 m/s² of gas and 1.5 m/s² of brake. More gas than that is cut. When the small model brakes harder or wants to stop, the harder of the
two wins. A change between the models takes half a second.

After 5 losses in 5 minutes the small model drives for 10 minutes. The panda works the same with both models.

In a replay of one evening's drive with version 0.11.1, the big model drove 92 % of the time.

## What you need

- The Ford F-150 Lightning. For the Model S, where the second panda needs the USB port, a way with a USB hub and a network adapter is in the software. It is being tested and was not tried with the hardware yet.
- A computer with Jetlink. For Windows there is a [ready-made installer](https://github.com/dirkpetersen/jetlink/releases): Windows 11, an NVIDIA RTX 20 or newer with driver 580 or newer, a USB 3 port, 5 GB of
  disk. It needs no administrator. It is not signed, so Windows can warn about it.
- A good USB 3 cable, and power for the laptop.
- The model on the laptop **before** the drive. The comma never downloads one.

!!! warning "Plug the computer in last"
    Start the car first and wait until the row *Disable Jetlink* says "ready: plug in the computer now". If the cable is in before that, the comma can draw power from the laptop and switch off.

## Settings and defaults

| Setting | Default | Effect |
|---|---|---|
| Disable Jetlink | off | Off: with a computer on the port the big model drives when it is ready. On: no link and no mark. You can change it only in Park or with the car off. |

## Limits

- While Jetlink is on, the USB-C port does not charge the comma, and other devices on it may not work until the comma restarts.
- Other work on the laptop makes the answers late. Close other programs.
- Driven with openpilot 0.11.3 on 2026-12-28, with little road time so far.

Jetlink was made by [Zeph Leggett](https://github.com/zephleggett) for [zoompilot](https://github.com/zoompilot/zoompilot). PNW Pilot uses [its own copy](https://github.com/dirkpetersen/jetlink) with a Windows program.

[All entries about the driving model](../list/driving-model-and-jetlink.md){ .more }
