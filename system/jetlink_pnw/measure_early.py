#!/usr/bin/env python3
"""jlswitch2pnw: run on the comma, truck on and in Park, Jetlink and JetlinkSwitchTest (or JetlinkDrive) ON, the computer connected and answering.

Turns the early hand-over off and on in blocks and compares: when the warp is ready, how long the early copy takes, and what it does to the
small model and to driver monitoring. It only listens and makes one file in /dev/shm. Stops when the truck leaves Park.
  PYTHONPATH=... python3 -m openpilot.system.jetlink_pnw.measure_early [--block 30] [--blocks 8]"""
import argparse
import sys
import time

import numpy as np

from openpilot.cereal import car, messaging
from openpilot.system.jetlink_pnw import adapter as J, switch
from openpilot.system.jetlink_pnw.early import OFF, OFF_S, START_S, switch_off

SETTLE_S = 2.0   # after each change
START_WAIT_S = 3.0   # customReserved8 comes every 0.2 s
LAST_WAIT_S = 1.0    # for the one after the end of a block: what modeld gave up in its last frames is in there


def line(name, values, unit="ms"):
  if not len(values):
    return f"  {name:<44} no data"
  p = np.percentile(values, [0, 50, 90, 99, 100])
  return f"  {name:<44} min {p[0]:6.2f}  p50 {p[1]:6.2f}  p90 {p[2]:6.2f}  p99 {p[3]:6.2f}  max {p[4]:6.2f} {unit}  (n={len(values)})"


def block(sm, seconds, got, early: bool) -> str | None:
  """Collects into `got`, or returns why it must stop."""
  missed: list[int] = []
  try:
    return collect(sm, seconds, got, missed, early)
  finally:
    got["missed"] += missed[-1] - missed[0] if missed else 0   # each block by itself: the count goes on in the others


def collect(sm, seconds, got, missed, early: bool) -> str | None:
  refreshed = 0.0
  end = time.monotonic() + seconds
  settled = time.monotonic() + SETTLE_S
  while not (time.monotonic() > end and sm.updated["customReserved8"] and sm.logMonoTime["customReserved8"] > end * 1e9):
    if time.monotonic() > end + LAST_WAIT_S:
      return "FAIL: no message from the choice in modeld after the end of the block"
    if not early and time.monotonic() - refreshed > OFF_S / 4:
      switch_off()   # modeld ignores an old one, so a killed script switches nothing off for long
      refreshed = time.monotonic()
    sm.update(100)
    if not sm.alive["carState"] or sm["carState"].gearShifter != car.CarState.GearShifter.park:
      return "the truck is not in Park, or carState is gone"
    if not J.link_is_up():
      return "no link to the computer"
    if gone := [s for s in ("modelV2", "driverStateV2", "customReserved8") if not sm.alive[s]]:
      return f"FAIL: no more {' and '.join(gone)}"
    s = sm["customReserved8"]
    # also in the first seconds. Each change to a LATE block counts as a loss, so a dry run comes to GAVE_UP by this script alone. It goes on all the
    # same there, and main() prints the number
    if sm.updated["customReserved8"] and s.reason.startswith(switch.ENDED) and (s.drives or s.reason != switch.GAVE_UP):
      return f"FAIL: modeld says: {s.reason}"
    if time.monotonic() < settled:
      continue
    if sm.updated["modelV2"]:
      m = sm["modelV2"]
      got["small"].append(m.modelExecutionTime * 1e3)
      got["out"].append((sm.logMonoTime["modelV2"] - m.timestampEof) * 1e-6)
      got["ids"].append(m.frameId)
    if sm.updated["driverStateV2"]:
      got["dm"].append(sm["driverStateV2"].modelExecutionTime * 1e3)
    if sm.updated["customReserved15"] and not sm["customReserved15"].dropReason:
      got["fill"].append(sm["customReserved15"].fillMs)
    if sm.updated["customReserved8"]:
      got["choice"].append(s.switchMs)
      got["wait"].append(s.waitMs)
      if s.answerWaitMs > 0:
        got["answer wait"].append(s.answerWaitMs)
        got["wait end"].append(s.waitEndMs)
      if not s.waits:
        return "FAIL: modeld does not wait for the answers any more, the log says why"
      missed.append(s.earlyMissed)
      if s.earlyStopped:
        return "FAIL: the early hand-over ended for this drive, the log says why"
      if 0 <= s.answerAge <= switch.HOLDS:   # under 0: none that anyone can use
        got["answers"].append(s.answerAge)
      got["same frame"].append(100.0 * (s.answerAge == 0))
      got["in time"].append(100.0 * (0 <= s.answerAge <= 1))
      if s.handedMs > 0:
        if not early:
          return f"FAIL: an early hand-over in a LATE block, {OFF} does not switch it off"
        got["submit"].append(s.submitMs)
        got["warp"].append(s.warpMs)
        got["copy"].append(s.handedMs - s.warpMs)
        got["handed"].append(s.handedMs)
  return None


def report(name, got) -> None:
  ids = np.array(got["ids"])
  steps = np.diff(ids)   # over 100: the other blocks
  print(f"\n{name}: {len(ids)} frames, {int(np.sum(steps[steps < 100] - 1))} not seen here between them")
  print(line("small model, modelExecutionTime", got["small"]))
  print(line("modelV2 stamp after the camera's end of frame", got["out"]))
  print(line("driver monitoring, execution", got["dm"]))
  print(line("the choice, longest of 4 frames", got["choice"]))
  print(line("... its part before modelV2", got["wait"]))
  print(line("the big model's modelV2, time to fill it in jetlink_shadowd", got["fill"]))
  print(line("wait for the answer, longest of 4 frames", got["answer wait"]))
  print(line("... its end after the camera's end of frame", got["wait end"]))
  for title, key in (("small model started, age", "submit"), ("warp seen ready, age", "warp"),
                     ("early copy and message", "copy"), ("handed over, age", "handed")):
    if got["submit"]:
      print(line(title, got[key]))
  if got["same frame"]:
    print(f"  early hand-overs missed: {got['missed']}")
    print(f"  answer there when modeld published: same frame {np.mean(got['same frame']):.1f} %, same or the frame before {np.mean(got['in time']):.1f} %")


def main() -> int:
  p = argparse.ArgumentParser()
  p.add_argument("--block", type=float, default=30.0)
  p.add_argument("--blocks", type=int, default=8)
  args = p.parse_args()
  sm = messaging.SubMaster(["modelV2", "driverStateV2", "carState", "customReserved8", "customReserved15"])
  end = time.monotonic() + START_WAIT_S
  while not all(sm.seen.values()) and time.monotonic() < end:
    sm.update(100)
  if not all(sm.seen.values()):
    print(f"STOP: no {' and '.join(s for s in sm.seen if not sm.seen[s])}. Are Jetlink and JetlinkSwitchTest (or JetlinkDrive) ON, and is the truck on?")
    return 1
  keys = ("small", "out", "ids", "dm", "choice", "wait", "answer wait", "wait end", "fill", "answers", "same frame", "in time", "submit", "warp",
          "copy", "handed")
  results = {early: {k: [] for k in keys} | {"missed": 0} for early in (False, True)}
  why, changes = None, sm["customReserved8"].changes
  try:
    for n in range(args.blocks):
      early = n % 2 == 1
      if early:
        OFF.unlink(missing_ok=True)
      print(f"block {n + 1} of {args.blocks}: early hand-over {'ON' if early else 'off'}", flush=True)
      if (why := block(sm, args.block, results[early], early)) is not None:
        break
  finally:
    OFF.unlink(missing_ok=True)
  report("LATE copy, as today", results[False])
  report("EARLY hand-over", results[True])
  print(f"\nchanges to the small model that count as a loss: {sm['customReserved8'].changes - changes}. One for each change to a LATE block is normal")
  if not sm["customReserved8"].drives:
    print("This was a dry run: the copy of the big model's message into modelV2 is not in the time of the choice. Measure that again with " +
          "JetlinkDrive ON, in Park, before the first drive")
  names = {"answers": "usable answers", "answer wait": "wait for the answer"}
  empty = [f"{'EARLY' if early else 'LATE'} {names.get(k, k)}" for early, got in results.items()
           for k in ("small", "out", "dm", "choice", "wait", "fill", "answers") + ("answer wait",) * early if not got[k]]
  if why is None and empty:
    why = f"FAIL: no data for {', '.join(empty)}"
  if why is None and not results[True]["warp"]:
    why = f"no frame was handed over early: the warp is not ready at {START_S * 1e3:.0f} ms, or the early hand-over stopped (see the log)"
  # the EARLY blocks alone: in the LATE ones modeld never waits and never writes, so the choice is cheap there
  if why is None and (p99 := np.percentile(results[True]["wait"], 99)) >= switch.CHOOSE_S * 1e3:
    print(f"\nFAIL: modelV2 waits {p99:.2f} ms for the choice (99 %, EARLY blocks), {switch.CHOOSE_S * 1e3:.0f} is the limit: do not turn JetlinkDrive ON")
    return 1
  print(f"\nSTOPPED EARLY: {why}. The numbers above are not complete." if why else "\nAges count from the frame's arrival. Done. This is no pass yet: " +
        "compare the numbers with the table in docs/pnw/JLSWITCH2PNW.md.")
  return 1 if why else 0


if __name__ == "__main__":
  sys.exit(main())
