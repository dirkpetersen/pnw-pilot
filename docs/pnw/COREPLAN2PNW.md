---
updated: 2026-12-31
status: built; the effect of the core changes is not measured on the comma
---

# Which program runs on which CPU core (`coreplan3pnw`)

For the comma 3X, the same in every car: a table of the cores with its test, uploads, maps and location services only on cores 2 and 3, and the CPU display on the driving screen. A new layout (nothing of ours on core 0, only the screen on
core 1) is parked on the branch `corelayout3pnw` and is not in the code: with `plancore3pnw` on the road, answers over 40 ms fell from 5 % to 0.1 %.

**Hard rules, from two crashes and near misses of 2026-12-30 and 12-31:** no program changes its scheduling priority or policy for this plan (camerad at a real-time priority
crashed the kernel; `ksoftirqd` would do the same). Nothing here writes `/proc/irq` or the network's `rps` settings.

## The table

`openpilot/common/core_plan_pnw.py`: program, cores, kind, real-time or not. The programs still set their cores themselves, in about 20 places, as in upstream. The table is
the one place to read, and `common/tests/test_core_plan_pnw.py` reads the code and fails when

- code and table differ, in Python or C++, or a file sets cores and is not in the table;
- a real-time program is on the core of camerad (6), or camerad gets a real-time priority;
- a program is put on core 1 beside the screen; those that may use all of 0 to 3 or 0 to 5 still can run there;
- the uploader, mapd, mapd_configd or location_servicesd leaves cores 2 and 3;
- a process in `process_config.py` has no row.

| Kind | Meaning |
|---|---|
| fixed | driving depends on it |
| screen | the render thread of the UI, on core 1 |
| movable | may be put on other cores; nothing moves it while it runs: sounds, recording, video, maps, uploads, updates, police and weather data, Wi-Fi management, logs, remote access |

A program that has no setting takes the cores of its parent, `manager`. In the rlogs of 2026-12-31 these ran on cores 0 to 5, mostly on 5, never on 6 or 7.

The uploader is on cores 2 and 3 in every car (`upcores3pnw`): core 0 handles the network interrupts, also those of the Jetlink USB link, and core 1 is the screen.
Its thread inherits this and `nice` 19. mapd and mapd_configd are there too, away from plannerd on core 5, at normal priority: curves and speed limits must not wait for uploads.

location_servicesd (police, rest areas, chargers, prices) is there too (`loccore3pnw`), at normal priority. It had no setting, inherited cores 0 to 5 and used about 23 % of core 5
at 69 mph in a 20 s sample on 2026-12-31, beside plannerd and radard. It sets the cores before it starts its threads, so they inherit them, also those that start later.
Its police report is an input of the police slowdown in plannerd. Both work once a second and the slowdown starts 30 s before the report, so some milliseconds of waiting do not matter.

**Others (fetched 2026-12-31):** commaai `master` df68acc52d, xnor `xnor-dev` 1fb3479cce, sunnypilot `master` 8d2909868f and BluePilot `bp-dev` bc390b4168 have no such
table. Each program has its own numbers there, as here. All four keep plannerd and radard on camerad's core 6. BluePilot also has selfdrived there.

## The CPU load on the driving screen (`cpumark3pnw`)

At the bottom right, for example "CPU 93% (1)", in every car, always on the driving screen, with or without Jetlink. From right to left: JL mark, 12 V, CPU
(`selfdrive/ui/onroad/jetlink_mark.py`).

- The number is the highest load of cores 0, 4, 5, 6 and 7 (`deviceState.cpuUsagePercent`, each core averaged with a time constant of 5 s). In brackets: how many of the five
  are over 90 %; no brackets at zero.
- White; orange while one is over 90 %; red while one is over 95 %. A core counts until it is 2 % under the limit, and the number moves when the average is 0.8 away from it.
- Grey "CPU --", and one line in the log, when `deviceState` is old, all five read 0, or a core is offline (`/sys/devices/system/cpu/online` is not `present`): hardwared writes the
  online cores first and then zeros, so with one offline the others are at a wrong place. One 0 alone is an idle core.
- Small while an alert is up or a full CES box needs the place, as the mark. The CES and EverDrive boxes are now 30 px higher in every car, also without a JL mark.
- **Expect orange nearly always while driving:** core 4 (card, controlsd, selfdrived) had a median of 91 % and a peak of 98 % in the Tesla on 2026-12-31.
