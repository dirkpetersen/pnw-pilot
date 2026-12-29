---
updated: 2026-12-28
status: on for both cars, no toggle (not tried in the car yet)
---

# ignwake3pnw: the panda hears the next car start after a drive

**Fault.** After each drive in the Tesla the comma did not see the next car start until it was restarted. The Raven's ignition frame 0x348 comes only on bus 1, and bus 1 was off.

**Cause.** At ignition off pandad asks for power save and then for NO_OUTPUT. Power save turns off bus 1: interrupt and transceiver. NO_OUTPUT starts all CAN buses again, and that turns bus 1 on again.
In 0.11.1 this order was right by luck. Since panda commit fb8db78e (#2497) the panda refuses power save in a car safety mode, so NO_OUTPUT came first and power save 0.1 s later. comma, xnor and BluePilot have the same order in pandad (read on 2026-12-28).

**Fix (`send_panda_states` in `pandad.cc`).** NO_OUTPUT is also sent in each tick that asks for power save, after the request. With ignition on nothing changes. While the panda is in a car mode nothing changes either, NO_OUTPUT was sent then before too.
The panda refuses at most once, because NO_OUTPUT in the same tick ends the car mode. The panda code is not changed.

| In power save | Bus 0 | Bus 1 | Bus 2 |
|---|---|---|---|
| comma 3X (tres) | on | on (fixed) | on, its transceiver has one enable with bus 0 |
| external black panda (F4) | on | on (fixed) | off, as before |

**Log.** One line for each change: `panda 0: power save 1, safety mode 19, rx counts ...` (the counts are per CAN core; a flipped harness swaps 0 and 2).
An error `deaf in power save` comes once per power save when the comma 3X's panda gets 60 s of CAN on bus 0 and nothing on bus 2. Behind the closed relay these two are one wire. The other pandas have no such check, because their bus 2 is off in power save also when all is well.

**Test.** `openpilot/selfdrive/pandad/tests/test_power_save_pnw.py` runs pandad's own block against the panda's own C code, with fake hardware.
