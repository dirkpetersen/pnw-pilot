---
updated: 2026-12-28
status: current
---

# jetlink2pnw: the big driving model on a computer

One toggle, "Disable Jetlink" (`DisableJetlink`), default OFF (owner, 2026-12-27, `jltoggle2pnw`): on a Lightning Jetlink works, and with a computer connected
the big model drives when it is ready. What a Lightning without a computer pays: [below](#a-lightning-without-a-computer). The steps of the parked test are not
all done, and what has no measurement from the comma is tested on a laptop only.

The old toggles `Jetlink`, `JetlinkDrive` and `JetlinkSwitchTest` and the practice mode are gone. A value that a comma still has stored for them is not read by
anything. Text and drive reports from before this date that say "`JetlinkDrive` OFF", "shadow only" or "dry run" are about modes that do not exist any more.

[Jetlink](https://github.com/dirkpetersen/jetlink) (MIT, submodule `jetlink_repo`, tag v0.11.2) runs a large driving model on a
computer on the comma's USB-C port. This page is about the link, the start lock and the port. Who drives, and when: `JLSWITCH2PNW.md`.
The Tesla uses a network adapter in place of the USB link: [The Tesla](#the-tesla-a-network-adapter-on-a-usb-hub). All the rest is about the Lightning.

## How it works

1. modeld runs the small model. Before its answer is ready (the early hand-over, `JLSWITCH2PNW.md`), or after it has published, `FrameTap.send()` (`system/jetlink_pnw/tap.py`) copies the warped
   frame and the small inputs into `customReserved16` (about 400 KB, never logged). No second warp, no GPU work. The wait for the answer is in `switch.py`.
2. `jetlink_shadowd` (`shadowd.py`), its own process on core 6 without real-time priority, takes the newest frame, sends it over
   the link, waits at most 2 s (`ANSWER_S`), and logs `customReserved15`. Jetlink's own limit of 0.2 s is for a model that drives: a computer that was
   idle takes 0.2 to 1.4 s for its first frame, so after one loss the shadow never came back (in the truck, 2026-12-25).
   Core 6 (`take_core()`; 5 until 2026-12-31) is faster than 0 to 3 and has no real-time process, see [Cores](#cores-on-0113). It is checked when
   the link comes up, while there is no link and no frame, and every 3 s, for all threads. When the core is offline or the call fails, one error line and the settings row say so, and it uses cores 0 to 3.
3. `jetlinkd` (`adapter.py`) holds the USB port and its current limit. Only `adapter.py`, `shadowd.py` and the tests import Jetlink.

Jetlink's own modeld hooks (`prepare`, `attach`, the joining model) are not used: they run one model per frame, not two. Nothing in
`jetlink_repo` is changed; what differs here is an override in `adapter.py`.

### Why the link cannot hold modeld back

- modeld never reads from the link. msgq has no back pressure: a reader that hangs loses frames.
- The copy comes after the three messages of the frame. It is skipped when the frame arrived more than 41.5 ms ago (`LATE_S`), and when
  there is no live `jetlink_shadowd` (its heartbeat file is older than 4 s).
- "Arrived" is the camera's time plus the shortest delay seen, so a frame that waited for modeld is already late.
- The copy goes in pieces of 32 KB, into memory that is used again, and is given up after 5 ms (`COPY_S`), or when the frame is 44 ms old
  (`END_S`), whichever comes first. So 6 ms stay for the message before the next frame at 50 ms. The message (3.1 ms at most
  on the comma, parked) cannot be stopped halfway.
- The whole `send()` is timed. Five frames with more than 5 ms for a copy that was given up, or more than 6 ms for copy and message
  (`SEND_S`), or one error, end the copies until modeld starts again, with one line in the log. A frame starts at 41.5 ms at the latest, so
  each end after 47.5 ms counts. One very slow message can still make modeld late for the next frame: this limit only stops it from going on.
- When 100 more copies were given up than sent, the copies end too: near the 44 ms a slow copy is stopped before its 5 ms, so it does
  not count above, but it costs time on core 7 at each frame. A frame that is only too old to start costs nothing and never ends the copies.
- 100 frames in a row (5 s) that are not copied in time give one warning in the log, with the age. A frame that is sent, or a lost link,
  ends the episode.
- A frame that does not fit the queue ends the copies too. msgq would abort modeld.
- The queue's 2 MB in `/dev/shm` are taken at the start. If they are not there, there is no tap, and the log says so.

### The first runs on the comma (Lightning, 2026-12-25)

Measured onroad in Park, 160 to 240 frames each:

| What | Shortest | Median | Longest |
|------|----------|--------|---------|
| camera message, after the camera's own time | 0.4 ms | | 2.4 ms |
| `modelV2.modelExecutionTime` | 33.3 ms | 34.8 ms | 37.0 ms (99 %: 36.6) |
| `modelV2` published, after the camera's own time | 36.8 ms | 37.8 ms | 41.0 ms |
| `driverStateV2` execution time, at 20 Hz | | 27.7 ms | 29.1 ms |

No frame was dropped. `LATE_S` was 35 ms from the arrival, and the small model alone needs about that. So the tap skipped **every** frame,
and the log did not say so. Now a copy may start until 41.5 ms and must end by 44 ms: the longest time above is 40.6 ms from the arrival.

The copy alone was measured the same day, parked, on core 7 at normal priority (384 KB from GPU memory, in pieces of 32 KB): shortest 1.66,
median 1.79, 90 % under 1.97, longest 2.54 ms. The message (build and
write to `/dev/shm`, 150 times, the same conditions): shortest 0.40, median 0.64, 90 % under 0.89, 99 % under 1.30, longest 3.08 ms.

The longest measured times together end the tap at 40.6 + 2.5 + 3.1 = 46.2 ms. A copy that ends just in time, with the longest message, ends it
at 44 + 3.1 = 47.1 ms. **Not measured:** the copy and the message while driving with the recorder on, a hot comma, and the
effect on `driverStateV2`.

With these limits, parked for 60 s: 1199 of 1199 frames sent, round trip 22.9 ms (median), `modelExecutionTime` unchanged. In a drive at 16:38 PT
the small model was slower: `modelExecutionTime` median 36.1, longest 37.6 ms, and `modelV2` out 39.6 (median) and 41.2 ms (longest) after the
camera's own time. About 20 % of the frames were skipped for some seconds, and it recovered by itself.

### Cost

| What | Laptop (i7-1360P), 2026-12-25 | Comma |
|------|-------------------------------|-------|
| `tap.send()` in modeld, no link | 2 to 4 us | to measure |
| `tap.send()` in modeld, one frame | median 0.1 to 1 ms, 99 % under 2 ms | parked: the copy median 1.8 ms, longest 2.5; the message median 0.6 ms, longest 3.1 |
| `jetlink_shadowd` | 3 to 5 % of one core, 77 MB (over TCP, not USB) | to measure |
| `jetlinkd` | 47 MB after its imports | to measure |
| `/dev/shm` | 2.3 MB (frame queue 2 MB, log queue 0.25 MB) | the same |

Of `jetlink_shadowd`'s memory, 22 MB is tinygrad, which comes with `get_action_from_model` of `modeld.py`. To leave it out, that function
has to move to another file: not done, it changes modeld's own code for about 0.5 % of the comma's memory.

modeld runs with Python's garbage collector off. `messaging.new_message()` leaves about 29 KB of reference cycles a time with pycapnp
2.2.2 (laptop), and none with 2.1.0, which AGNOS has. The comma does not leak: in the logs of long drives modeld stays at 270 to 278 MB.
The tap still builds its message field by field, so it does not depend on that version. The other way round: 2.1.0 takes no `memoryview` for
`Data`, so the tap gives it `bytes`. The tests of this directory were run with both versions (2026-12-25).

`warp.make_coherent` of Jetlink would make the copy about 0.2 ms, but it changes the memory the small model reads, so it is not used.

## The log

`customReserved15`: every 4th answer (5 Hz) while a link is up, and at once when `dropReason` changes. About **13 MB per hour** before
compression, and at 1 Hz in the qlog.

| Field | Meaning |
|-------|---------|
| `frameId` | `modelV2.frameId` of the same frame |
| `roundTripMs`, `serverMs`, `maxRoundTripMs` | time on the link, the computer's part of it, the longest since the message before |
| `dropReason` | empty is good; `not finite`, or `link lost: ...` (one message per loss with the last counts, then none until it is back) |
| `missed`, `late`, `bad` | counts since the link came up: frames that never got here, answers after more than 50 ms, answers not finite |
| `modeldSkipped` | count since modeld started: frames it did not copy, because it was late or the copy was slow |
| `history` | frames since the big model's history was reset (10 missed in a row reset it, and a camera that starts again). Compare from about 100 on |
| `smallCurvature`, `smallAcceleration`, `bigCurvature`, `bigAcceleration` | `modelV2.action` of each |
| `bigX`, `bigY`, `bigV`, `bigRate` | the big model's path, speed plan and turn rate (`CURVEBIG3PNW.md`). The small one's is in `modelV2` |

A step in `missed` is a gap in the big model's history, so do not compare the frames just after one. The big model's acceleration
is smoothed over its own last value, the same as the small one's.

## The "JL" mark on the driving screen

A "JL", 88 x 60 px, at the bottom right (comma 3X layout), read 5 times a second (`ui_mark()` in `adapter.py`, `selfdrive/ui/onroad/jetlink_mark.py`):

| Look | Meaning | What to do |
|------|---------|------------|
| none | `DisableJetlink` is ON, the car has no Jetlink, the Tesla has no network adapter, or the car is not identified yet | |
| grey outline | no computer, also when ADB is on and the port is empty, a USB panda is on the bus, or it has not answered yet. Also at the start of a drive, until `jetlinkd` has written its first status | plug it in |
| orange outline, steady | something is wrong: port protection ("unplug it"), ADB is on and something is in the port, `jetlinkd` is dead, Jetlink does not load, something is in the port but the link failed (also when USB never came up, so also a USB PD charger; a plain charger, `real_type` USB_DCP or USB_HVDCP, stays grey), no frames or no finite answers, the big model refuses to drive, or the state cannot be read (then one line in the log) | read the Status line |
| orange outline, **blinking** | the link is up and the computer answers, but too late too often. The big model does not drive now | read the Status line: it says if the computer or the comma and the link need the time |
| green outline, **blinking** | the big model gets ready: the computer loads it, or its history is not full (5 s). Not full for 300 frames (15 s): steady orange | nothing |
| **dark green, filled**, white letters | connected and ready, but the small model drives for the moment: the two models differ, a lane change, the first 10 s after a drop. Also when the big model only steers | nothing |
| **bright green, filled**, dark letters | the big model drives. Never blinks, also with a slow computer | |

The dark green has about a seventh of the brightness of the bright one (owner, 2026-12-28: not grey, that reads as "not available"). The confidence ball follows only the bright one.

It blinks at 1 Hz between bright and 35 % and is never gone. A dim part begins only at a full second of the clock, so a state that jumps does not flash faster.

**Too many late answers is one rule, `Shadow.note()` in `shadowd.py`**, and it only changes the mark and the text; who drives is decided in `switch.py`. An answer is late when its round trip takes more
than 35 ms: modeld hands the frame over about 14 ms after the camera and waits until 46. It takes away as many frames as the link was busy (1 for each full 50 ms, at least 1).
After a restart of the camera or 10 s without late answers the count begins again.
On: 20 or more of the last 200 frames (10 s, 10 %) are lost in this way, by at least 3 late answers, so one long stop is not enough. Off: 10 or fewer (5 %).
Data: on 2026-12-26 99 % of the round trips took 33 ms or less, and in the rlogs the worst normal 10 s had 6 lost frames; on 2026-12-27, with a test suite on the laptop,
25 % took over 35 ms and 17 % over 50. Replayed on the qlogs of these days (only every 5th answer, so an estimate) it is on for 86 % of that drive, and for about 2 % of the time on the day before.
The Status line then names the part that needs the time, by the medians of these late answers (since 2026-12-31; before, it always blamed the computer):

- the computer's own time (`serverMs`) is 30 ms or more: "the computer is too slow, connected over USB 3: 22 % late answers in the last 10 s, it needs 62 ms, close other programs on it";
- else: "answers come late, connected over the network: 22 % late answers in the last 10 s, the computer needs 20 ms, the comma and the network 24 ms", with the
  advice for a USB 2 cable or a slow network when there is one. Time that a busy computer loses before it has read the frame counts here as the link's.

The mark blinks orange for both.

Without a heartbeat (`pnw_jetlink_shadow`) the mark asks the start lock and Jetlink's own `status()`. Only the known loading stages (`LOADS`) are green; any other is orange. There is
no green and no blinking without the word of a living modeld (`pnw_jetlink_refused`). One exception: the file is not there at all (first drive after a restart of the comma) while the computer loads. In a later drive the file of
the last modeld is still there, so the mark is steady orange until the new modeld has started. modeld gives no hint for the mark alone.
The computer may be plugged in long after the start: a try with an empty port (CC pin) is no failure, so the mark is grey, then green, and `jetlink_shadowd` ends its pause (up to 60 s) within about 1 s
of the plug, but not sooner than 5 s after its last try. A try that fails with something in the port stays steady orange. After "gave up: too many changes" the mark is steady orange for the
10 minutes of the pause when the computer is fast again.

While it is there, the CES box and the EverDrive box are 30 px higher. While an openpilot alert is up it has half the size, so that it fits below the alert. The same when a full CES box at a stop would come up
to the wheel button; then the boxes do not move.

**The 12 V supply next to it** (`voltmark2pnw`, 2026-12-30): only in the Tesla, where the computer is fed from the 12 V of the car, and only while the mark is there. For example "12.6 V", as the
panda in the comma measures it (`pandaStates[0].voltage`; the external panda reads 4.5 to 23 V), averaged over 5 s. White; orange below 12.2 V, red below 11.8 V (`VOLTS_ORANGE`, `VOLTS_RED` in
`jetlink_mark.py`); grey "-- V" and one log line when there is no value. The number changes when the average is 0.08 V away from it, so it does not flicker, and the colour follows the number.
Measured on 2026-12-29 in a drive of 7.5 min with the car on: 12.35 to 13.24 V, median 12.84 V, the average never under 12.7 V. In the truck there is no number.

Dark green does not say that every answer is in time. The counts of missed and late frames, and the reason for grey, are under the toggle.

## `DisableJetlink` ON

No `jetlinkd`, no `jetlink_shadowd`, no root script, no USB change, no JL mark, no sign and no tone. modeld asks `adapter.enabled()` and the car once at its start
and loads neither the tap nor the choice; the same on a Tesla without a network adapter. `adapter.disabled()` is the one place that reads the param; Jetlink's own setting `mode` is made from it.
Only a whole `0` on the disk means that Jetlink works. A file that is missing (manager writes the default at its start), damaged or not readable is as `DisableJetlink` ON,
with one line in the log, and the Status line says "error toggle file missing or damaged ...". Repair: switch the toggle ON and OFF.
Known limit: manager takes a file of 0 bytes for one that was never set and writes the default `0` at the next boot. Params writes are atomic, so only a broken disk makes such a file.

The toggle restarts openpilot. Onroad it can be switched only in Park, at standstill, with openpilot and MADS off; the test is made again
at the tap, and an unknown state is a no.

## A Lightning without a computer

The default is that Jetlink works, so this is each Lightning whose owner has no computer. From the code and a laptop; **CPU and memory are not measured on the comma**.

| What | Cost or effect |
|------|----------------|
| Processes, only while the car is on | `jetlinkd` (looks at the port each 0.5 s, about 47 MB on a laptop) and `jetlink_shadowd` (asks for a link after 5 to 60 s, about 77 MB on a laptop) |
| modeld | 2.3 MB in `/dev/shm`; the choice runs at each frame with no answer to choose, and logs `customReserved8` at 5 Hz. No frame is copied without a heartbeat |
| Input current of the port | set to 0 once per boot of the comma, only when the port is empty and the comma does not get its own power there. **Until the comma restarts it does not charge from this port.** In the car it is supplied by the harness |
| USB role | the comma is a USB device for a computer. **Another device on the port may not work until the comma restarts**, also a USB panda that is plugged in after the start |
| A phone or a charger plugged in later | the comma does not charge a phone, and draws nothing from a charger. An Android phone that looks like a computer can give a steady orange mark |
| Something in the port at the start | Jetlink does not start the link: orange mark, "unplug it". It cannot tell a phone from a computer |
| ADB on | Jetlink does not run. Mark: grey with an empty port, orange with something in it |
| USB panda at the start | Jetlink does not run, the port is not touched, mark grey |
| Mark | grey with an empty port |
| "BIG MODEL LOST" and its tone | never: they come only when the big model drove before |

`DisableJetlink` ON and a restart of the comma take all of this away.

## The start lock

The toggle is stored across cars, and its default is that Jetlink works, so it is not enough. `start_block()` also needs all of these, asked twice a second by manager for
both processes. If one is false or unknown, Jetlink does not run and the reason is in the log and under the toggle.
`jetlinkd` has its own condition on top, `owner_should_run()`: only a car with `PnwVehicle.jetlink` "usb".

1. The car is started and `CarParams` of this start is there. Offroad, the stored car can be the one before.
2. `PnwVehicle.jetlink` is "usb" (Lightning).
3. ADB is off (it uses the same port).
4. No panda is on the USB bus, in any mode. A bus that cannot be read counts as a panda; a device that has just left does not.

So a Tesla never starts `jetlinkd`, whatever is stored; `jetlink_shadowd` runs there only with a [network adapter](#the-tesla-a-network-adapter-on-a-usb-hub). Jetlink prepares nothing while the comma is offroad, and there is no root
script at boot. An error in the lock, of any kind, is a reason not to run, logged once. It never gets out into manager, which asks this on
every car, also when it is disabled.

## The Tesla: a network adapter on a USB hub

`teslanet3pnw`, 2026-12-28. Tested on a laptop only (made /sys tree, loopback, network namespaces); **not yet with a hub on the comma**.

The Tesla's external black panda is on the comma's USB-C port and carries the speed control, so the comma must stay the USB host. A USB 3 hub with a gigabit network
port goes into the port, the panda and a network cable to the computer into the hub. `PnwVehicle.jetlink` is "net" there.

- **Nothing touches the port.** `jetlinkd` never runs (`owner_should_run()`), so there is no gadget, port role, current limit, `udc apply` or root helper. `test_net.py`
  runs the real `jetlink_shadowd` with each of these set to fail.
- **Start:** car started and identified, `DisableJetlink` OFF, an adapter there. ADB and the panda lock are about the port and do not count.
- **The adapter** (`net.find()`): an interface with the driver r8152, ax88179_178a, cdc_ncm or cdc_ether that is not under the modem's USB controller (`a800000`).
- **The address:** `169.254.60.1/16`, by `nmcli device set <if> managed no`, `sysctl` (no IPv6), `ip link` and `ip addr`. For this boot only, nothing on the disk, no default
  route, MTU as it is. Done again after a replug. An error is in the log and in the Status line. Without a default route, uploads and the metering do not see it.
- **The computer dials**, port 5599: `jetlink-server serve --usb --dial 169.254.60.1`, with any other address in 169.254.0.0/16 on its own adapter. The comma listens on
  its own address only and refuses a peer from another network or another interface. It listens only while it waits for a dial and says hello at once: the
  computer drops a connection that stays silent for 5 s, so none may wait in a queue. There is no password: who holds the cable is trusted, as with USB.
- **Send buffer** (`jlsndbuf3pnw`): sized by the kernel, not by Jetlink. Jetlink asks for 4 MB; AGNOS cuts that to 458752 bytes, about one frame, and a set size never grows.
  Not set, it grows up to 4 MB. `net._accept()` sets Jetlink's other options and `shadowd.net_link()` switches its `_tune()` off.
- **One connection at a time.** A pulled cable is found out by the 2 s limit for an answer, or after about 5 s when no frame is on its way. The old connection is closed
  before the next dial is taken.
- **Mark and Status line** as in the truck; without an adapter there is no mark. The Status line says so when the network runs at less than 1 Gbit/s or the adapter is on USB 2.
- **modeld looks for the adapter once, at its start.** A hub that is plugged in later needs the toggle ON and OFF in Park; the Status line says so.
- The limits and the choice are the same as in the truck (`JLSWITCH2PNW.md`). They were measured in the truck.

**The UI is on core 1, not 0** (`uicore3pnw`, 2026-12-30, always and in both cars). The USB controller (`a600000`, irq 992) interrupts on core 0, and its network and
panda work runs there too. The UI renderer (`SCHED_FIFO` 51, about 79 % of the core with the car on) held that work back. Measured in Park: 202 Mbit/s out of `eth0` with the
UI on core 0, 900 with the UI stopped, 975 with the car off; an answer took 66 ms, the limit is 50. Do not move irq 992: `eth0` then sent nothing. The result on core 1 is
**not yet measured**. Check on the comma, car on, screen on:

    pid=$(pgrep -of 'selfdrive[.]ui[.]ui'); taskset -pc $pid; ps -L -o tid,psr,cls,rtprio,pcpu,comm -p $pid

The first line must end in `1`, and the thread with `FF 51` must show PSR 1. The log has "ui: renderer not pinned" when the call failed; the UI then runs on, without
real-time priority if that was at its start.

Datagrams are off, so one frame of 400 KB takes about 3.5 ms at 1 Gbit/s and 35 ms at 100 Mbit/s: the second one is too slow.

## The current limit, or: plug in last

A 3X can lose its power when it draws current from a computer (Jetlink's author). So `jetlinkd` sets the port's input current to 0
(`draw off`) **before** it makes the USB device that a computer could talk to, and only when the port is empty and the comma does not get
its own power there. If that fails, there is no link, and the row says "do not plug in a computer". It is tried again every 10 s.

| When | What happens |
|------|--------------|
| Normal | The row says "do not plug in the computer yet", then "ready: plug in the computer now" |
| **The computer is in when the comma boots** | **Not protected**: from power-on until openpilot runs, nothing of ours can set the limit, and the comma can draw from the computer. jetlinkd then refuses: "something was in the USB-C port before the comma was ready for it: unplug it ...". Plug in last |
| Plugged in before the row says ready | The same refusal, until the port was empty once |
| openpilot restarts, a new drive, `jetlinkd` crashes | The limit is still set (mark: `/dev/shm/pnw_jetlink_draw_cut`), so the link goes on |
| Reboot | Limit and mark are both gone: the same as at boot |
| `DisableJetlink` ON, car off, USB panda or ADB | Link closed and gadget removed, so no computer can connect. The limit stays, computer in or not |

**The limit, a held port role and the USB settings are never given back while the comma runs.** An empty port can not be told from one that
is changing its role, and a limit given back at that moment makes the comma draw from the computer. They are in memory only, the comma
has its own supply from the harness, and it loses that supply when it moves to the other car.

What this leaves wrong until **the comma restarts**, also after `DisableJetlink` ON: it draws nothing from this port, also not from a charger, and a
USB panda or any other device on the port may not work. The row and the log say "Restart the comma before you use this USB-C port ...".
Jetlink's own `port off` (at each start, on an empty port, on a port it cannot read) is switched off in `PnwOwner`.

## Stops and errors

- manager never waits for the two processes in a drive (`JetlinkProcess`): a signal, and SIGKILL after 20 s. At a shutdown it waits up to
  5 s for each, as for every process.
- `jetlinkd` stops: the link first, then the gadget. Under 4 s.
- A second `jetlinkd` (an orphan of a killed manager has the port) waits 60 s and logs it, like a process that failed.
- `jetlinkd` was killed: `jetlink_shadowd` borrows the link from the new one.
- A process that fails waits 60 s before it ends, so manager does not restart it twice a second.
- No computer: `jetlink_shadowd` asks again after 5, 10, 20, 40, then every 60 s, and logs each reason once.
  The row keeps the last reason, also when the computer answers and then fails at each frame.
- No openpilot alert, ever. The state is under the toggle: the last round trip, frames missed, late and bad answers, or why there is no link.
- Jetlink's memory settings for the whole system (`vm apply`) are not used: they move the memory use nearer to the low-memory alert.

## Downloads

**The comma downloads no model, on no network**, and it never asks the computer to download one: the computer can be on the comma's own
hotspot. Put the model on the computer first. One small file may be fetched, the list of models: only when the default route's own
NetworkManager profile says `metered=no` (the mobile Starlink says `unknown`, so no), asked right before each request.
What the computer does on its own (its web page, its updates) is not in our hands: keep it off the comma's hotspot.

## The submodule and the updater

`jetlink_repo` comes from `github.com/dirkpetersen/jetlink`, public. The updater's two submodule commands were run against it on a
laptop: the pinned commit arrives, without a login. If that repository is deleted, renamed, private or not reachable, the update that brings
a new Jetlink pin **fails as a whole, on both cars, also with the toggle OFF**. The comma keeps its old version and tries again. Updates
that do not change the pin do not need it once it is on the comma. Never delete or hide that fork while a channel pins it.

## The eight findings of 2026-12-24

The second Gemini review (of `aa3e945f7`) said **BLOCK**. All eight were valid. Each is corrected at its cause, and each test was seen to fail
without the correction (tests in `system/jetlink_pnw/tests/`, number 2 in `selfdrive/ui/tests/test_car_gating.py`).

| # | What was wrong | Now | Test |
|---|----------------|-----|------|
| 1 | The shadow's USB reader gave itself `SCHED_FIFO` 51 on all cores, above `dmonitoringmodeld` | `keep_the_reader_down()`: it stays on the process's cores, normal priority | `test_the_usb_reader_keeps_its_cores...` (the real `FfsTransport`) |
| 2 | The toggle read `started` from a message that may never have come | `deviceState` must be alive, and the car at standstill | `test_jetlink_restarts_openpilot_only_in_park...` |
| 3 | A stop in a drive held manager for up to 10 s, and a USB device that left looked like a panda | `JetlinkProcess` never waits; a device that is gone is skipped | `test_manager_never_waits...`, `test_a_device_that_leaves...` |
| 4 | 43 + 7 ms was the whole camera frame, counted from the wrong moment; a full `/dev/shm` was a SIGBUS | 35 + 5 ms from the arrival (since the first parked run: start by 41.5, end of the copy by 44 ms), the copy can stop halfway, the memory is taken at the start | `test_a_late_frame...`, `test_a_slow_copy...`, `test_the_queue_has_its_memory...` |
| 5 | A metered link could carry the download | No model download at all; the list only with `metered=no`, asked before each request | `test_only_a_network_whose_profile...`, `test_the_computer_is_never_asked...` |
| 6 | The current limit came late, and the gadget was never removed | See "plug in last". The limit stays on purpose | `test_the_current_is_cut_before...`, `test_no_link_unless...`, `test_a_stop_closes_the_link...` |
| 7 | The ready mark of a killed process stayed | A heartbeat, 4 s | `test_no_copy_without_a_live_shadowd` |
| 8 | manager built `PnwVehicle` four times a second | Once per `CarParams` | `test_the_car_is_looked_at_once...` |

## The Neon review of 2026-12-25 (of `cdeb711e9`)

**BLOCK**, two halves, twelve findings. All were valid.

| Finding | Now |
|---------|-----|
| The current limit, the port role and the USB settings were given back at moments that are not safe, late, or never (4 findings) | Nothing is given back until the comma restarts; the code for it is deleted |
| An error of the params store in the start condition stopped manager, **on every car, also with the toggle OFF** | Any error is a reason not to run |
| The time limit of the tap did not cover the whole `send()` | It does, and the memory is used again |
| A frame too large for the queue would abort modeld | Checked before the send |
| A failure that comes back disappeared from the settings row | Reported each time |
| `jetlink_shadowd` stayed on a dead loan after `jetlinkd` was killed | Borrows again |
| An old frame, or a camera that starts again, spoiled the big model's history | The queue is emptied first; the history starts over |
| The restart sentence stood twice on the row | Once |
| `jetlink_shadowd` loads tinygrad, 22 MB | Measured, not changed: see "Cost" |

## Before the big model may drive

The first version could drive and was refused in review (2026-12-24). It is on the local branch `jetlink2pnw-drive`. All of these must be
closed first:

1. **MADS alone needs a warning time (finding 2).** When the link was lost while MADS steered without openpilot, steering stopped on
   the same frame, with no warning before it. With openpilot engaged, the truck was steered for about 1.25 s on a frozen curvature.
2. **The alert must not hide others (finding 3).** `jetlinkLost` was also a permanent alert of the highest priority for 4 s. It hid the
   soft-disable alert, and it stayed after the driver cancelled or engaged again.
3. **Held frames must not be published as valid (finding 4).** When the answer is late, Jetlink gives the last one again, up to five
   times. They went out as valid with new times, into `locationd`, the collision warning and `radard`.
4. **One hand-back must count once (finding 5).** A hand-back for lag counted twice and made the invalid time one frame longer.
5. **No `commIssue` at each change (finding 8).** The 20 invalid frames after every change, in both directions, raised it.

The preferred answer is a **warm small model**: it runs on every frame, also while the big one drives. Shadow mode does that already, so the
small model has its full history and its output for a frame before the big answer is due. By design that solves:

- 1 and 5: a loss can go to the small model on the same frame, with no invalid frames and no stop of steering;
- 2 and 4: no such alert and no settling time are needed;
- 3: a late answer is dropped and the small model's fresh one is used.

Not solved by it, and to be shown first: the jump in the plan at a change (the shadow log can measure it), the time modeld may wait for the
big answer in a frame, and the big model's own cold start before it may take over.

## Cores on 0.11.3

Upstream 0.11.3 moved plannerd and radard from core 5 to 6 and gave core 5 to the UI, at `SCHED_FIFO` 53. **We do not follow that** (`plancore3pnw`,
2026-12-31, every car): our UI is on core 1, so plannerd and radard are back on core 5, as in 0.11.1.

| Core | Upstream 0.11.3 on a 3X | With our port |
|---|---|---|
| 0 to 3 | locationd, calibrationd, paramsd, torqued, lagd, dmonitoringd (5); 2: sensord (10); 3: pandad (54), encoderd (52); loggerd, uploader | the same, and the UI renderer on 1 (on 0 until 2026-12-30); the USB interrupt is on 0 |
| 4 | card, controlsd, selfdrived (53) | the same |
| 5 | UI (53) | plannerd, radard (51); also free for normal work (mapd, `proclogd` ...), and the display and touch interrupts |
| 6 | camerad (normal), plannerd, radard (51) | camerad and `jetlink_shadowd`, both normal priority, and the camera interrupts |
| 7 | modeld (54), dmonitoringmodeld (5) | the same, and the frame copy |

- **Why:** plannerd starts when modelV2 comes and takes 6 to 7 ms of each frame. On camerad's core, a late modelV2 makes camerad wait at the end of the next frame, so that frame
  starts late, its modelV2 too, and so on. Tesla with the big model, 2026-12-31, 3 min: modelV2 later than 46 ms in 24 to 40 % of the frames, and the big model drove 52 % of the time.
  A simulation of this layout gives 82 %. **Not yet measured on the comma.**
- **No priority was changed. Never give camerad or `ksoftirqd` a real-time priority:** a parked test with camerad at one crashed the comma's kernel (2026-12-31).
- `jetlink_shadowd` was moved because plannerd on its core would hold up the answers. It now shares core 6 with camerad at the same priority, which the scheduler divides:
  a late answer (47 to 55 ms after the end of frame) can still delay camerad by its 2 to 4 ms of work. In four truck segments of 2026-12-26 and 12-27 that was 0 to 0.7 % of the answers
  (answer 38 ms after the end of frame), in the Tesla before this change 11 to 13 %.
- The truck drove with plannerd, radard and `jetlink_shadowd` all on core 5 in 0.11.1: modelV2 later than 46 ms in 0.7 to 1.9 % of the frames.
- `test_nothing_real_time_is_on_our_core` fails when a real-time process comes to core 6, or anything but plannerd and radard to core 5.

| Load, % of one core, by process (rlogs) | Core 5 before | after (sum) | Core 6 before | after (sum) |
|---|---|---|---|---|
| Lightning with the big model (0.11.1: camerad alone on 6) | 55 to 65 | 48 to 58 | 9 | 16 |
| Tesla with the big model, 0.11.3 | 36 | 46 | 24 | 14 |
| Tesla without Jetlink, 0.11.3 | 21 | 35 | 23 | 9 |

"Before" is measured, "after" is only the sum of the processes that move. The truck's "before" is 0.11.1, with plannerd and radard on 5; there is no local log of the truck with the big model on 0.11.3.

**Must be measured on the comma before `JetlinkDrive` is turned ON again**, because the UI, the driver monitoring model (bigger, on the same GPU and core 7) and the cores of
plannerd and radard are new:

1. Park, driving screen on, practice mode (`JetlinkSwitchTest`), laptop quiet: `measure_early` with the limits of `JLSWITCH2PNW.md` ("Parked, before the road"). Compare with "Measured in Park"
   there: answer for the same frame by 46 ms 98.0 %, `modelV2` 39.2 ms, driver monitoring 31.6 ms, warp ready 10.3 ms (all but the first 99 %).
2. The same again with the screen off, 2 minutes. If the answers are more than 2 points better, the UI still disturbs the link.
3. `top -H -d 1` for one minute: `jetlink_shadowd` and its USB reader on core 6 (column P), no other busy thread there but camerad; plannerd and radard on core 5.
4. Then `JetlinkDrive` ON in Park, and the 6 points of "Before the first road test".

## Chestnut is off

`chestnut_compiled()` in `selfdrive/modeld/helpers.py` is the one switch, and it is False. Upstream takes any cable without a USB host for a Chestnut that is on its way: that is a Jetlink cable
before the link is up, and the Tesla's black panda. comma turned the switch on again on 2026-12-16 (6c03e6e9c2), so `test_chestnut_off_pnw.py` fails when a merge brings that in.

## First parked test (Lightning)

Before: a passed review; the link by itself tested with the link-test kit; no Tesla panda on the comma. The computer has its own power, the
Jetlink v0.11.2 server runs, the model is on it. **Its cable is out.** Read a state with `scripts/device-probe.sh`, never by hand.

1. Start the truck, stay in Park, openpilot and MADS off, `DisableJetlink` ON for 10 minutes. This is the reference drive log.
   Check: no `jetlinkd` and no `jetlink_shadowd` in `managerState`.
2. Settings: `DisableJetlink` OFF. openpilot restarts. Within a minute the row must say "ready: plug in the computer now". If it says something
   else, **stop, do not plug in**, and write down the text.
3. `ls /dev/shm/pnw_jetlink_draw_cut` must show the file, and `/sys/class/power_supply/usb/present` must read 0.
4. Plug in. The comma must stay on. Within about a minute the row must say "... drives: the big model runs, .. ms".
   Leave it for 10 minutes.
5. Pull the cable: one `link lost` message, `modelV2` goes on without a gap. Plug in again: back within about a minute.
6. Kill `jetlink_shadowd` once: `modeldSkipped` and `modelV2` do not change, the row stops saying "runs" within 4 s, and it comes back.
7. `DisableJetlink` ON with the cable in: the row says off and "Restart the comma ...", both processes end, `/sys/kernel/config/usb_gadget/jetlink`
   is gone, `/dev/shm/pnw_jetlink_draw_cut` is still there, no `commIssue`, and the comma stays on. Pull the cable.
8. Only now, once, with the comma's data saved: cable in, reboot. The row must refuse until the cable was out. Note if the comma loses power.

Compare the log with Jetlink with the reference log. **Pass** is all of these:

| What | Limit |
|------|-------|
| `modelV2` gaps in `frameId`, `frameDropPerc` | not more than the reference |
| `modelV2.modelExecutionTime`, 99 % | not more than 1 ms over the reference |
| `driverStateV2` rate and execution time (it shares core 7 with the copy) | 20 Hz; execution time 99 % under 40 ms |
| `modeldSkipped` | under 1 % of the frames; no "no shadow frames this drive" in the log |
| `managerState` gaps, `commIssue`, any alert | none |
| free memory of modeld, `jetlink_shadowd`, `jetlinkd` over the 10 minutes | flat |
| `deviceState` CPU of each core, temperature, memory | temperature state not worse, memory not more than 3 points up |
| `roundTripMs` median and 99 %, `missed`, `late` | write down. On USB 2 the frame alone takes about 11 ms |

If `modeldSkipped` is high, modeld or the copy is slower than in the first parked run. Do not raise the limits again: only 6 ms
are left for the message before the next frame. Look at the times first.

## First drive

Only after the parked test passed, and with the road test of `JLSWITCH2PNW.md`: the big model drives. The shadow drives of 2026-12 were made with a mode that is gone.

1. Start the truck, cable out, wait for "ready: plug in the computer now", plug in, wait for "the big model runs". Then leave Park.
2. A known road, dry, daylight, 20 to 30 minutes, with a stop, a curve and a part at freeway speed. A second person watches the computer.
3. Any alert that is new, a stutter, or a hot comma: disengage, stop, pull the cable. The toggle works only in Park.
4. After it: the same table as above, then `smallCurvature` against `bigCurvature` and `smallAcceleration` against `bigAcceleration` for
   messages with an empty `dropReason`, `history` over 100 and no step in `missed`. Write it down under `drives/`.
