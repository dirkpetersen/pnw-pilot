"""jlswitch2pnw: the choice of switch.py over a recorded shadow drive. Not a test: the data is not in git.
  replay_switch.py extract.z [--same-frame W] [--practice]
extract.z: zlib(pickle({segment: dict})) of drives/2026-12-25/truck-jetlink-first-drive; only every 4th answer is in it, so:
- which frames were skipped between two logged answers is taken from the times (the latest ones), their NUMBER is in the log;
- the big model's values between two logged answers are a straight line; its shouldStop is not in the log, the small model's is used;
- the longest round trip of each group is given to its first frame, the others get the logged one."""
import argparse
import pickle
import zlib
from collections import Counter

import numpy as np

from openpilot.system.jetlink_pnw import switch as S

SENT_MS = 1.5 + 2.4   # from the stamp of modelV2 to the end of the late copy's message
OVERHEAD_MS = 1.0     # jetlink_shadowd's own work, not measured


def load(path):
  data = pickle.loads(zlib.decompress(open(path, "rb").read()))
  frames, answers, car = {}, [], []
  for name in sorted((n for n in data if n.startswith("0000048d")), key=lambda n: int(n.split("--")[-1])):
    frames |= data[name]["m"]
    answers += data[name]["j"]
    car += data[name]["cs"]
  t = np.array([c[0] for c in car])
  v = np.array([c[1] for c in car])
  return dict(sorted(frames.items())), sorted(answers), lambda at: max(0.0, float(np.interp(at, t, v)))


def rebuild(frames, answers, warp_ms):
  """frame number -> (made at, s; Answer), and the count of skipped frames."""
  made, skipped, last = {}, 0, None
  for j in answers:
    t, frame, rtt, history, longest = j[0], j[1], j[2], j[7], j[17]
    values = np.array([j[10], j[11]])
    if j[4]:   # dropped, or the link lost: its own time
      made[frame + 0.5] = (t, S.Answer(frame, int(t * 1e9), j[4], history, "", 0.0, 0.0, False))
      last = None
      continue
    group = [frame]
    if last is not None and 0 < frame - last[0] < 60:
      between = [f for f in range(last[0] + 1, frame) if f in frames]
      gone = min(max(0, j[5] - last[2]), len(between))
      skipped += gone
      if warp_ms is not None:
        gone = 0
      late = set(sorted(between, key=lambda f: frames[f][4])[len(between) - gone:])
      group = [f for f in between if f not in late] + [frame]
    for n, f in enumerate(group):
      if f not in frames:
        continue
      x = 1.0 if last is None or frame == last[0] else (f - last[0]) / (frame - last[0])
      val = values if last is None else last[1] + x * (values - last[1])
      eof = frames[f][0] - frames[f][4] * 1e-3
      sent = frames[f][4] + SENT_MS if warp_ms is None else warp_ms + 2.4
      at = eof + (sent + (longest if n == 0 else rtt) + OVERHEAD_MS) * 1e-3
      made[f] = at, S.Answer(f, int(at * 1e9), "", max(0, history - (len(group) - 1 - n)), "", float(val[0]), float(val[1]), frames[f][9])
    last = frame, values, j[5]
  return made, skipped


def main():
  p = argparse.ArgumentParser()
  p.add_argument("extract")
  p.add_argument("--same-frame", type=float, metavar="W", help="early hand-over, the warp ready W ms after the camera's end of frame")
  p.add_argument("--practice", action="store_true")
  args = p.parse_args()
  frames, answers, speed = load(args.extract)
  made, skipped = rebuild(frames, answers, args.same_frame)
  queue = sorted(made.values(), key=lambda x: x[0])
  choice, newest, n = S.Choice(), None, 0
  why, jumps, ages, late_brake, late_stop, steps, last = Counter(), [], Counter(), 0, 0, [], None
  practice, clock = None, [0.0]
  if args.practice:
    S.time = type("T", (), {"monotonic": staticmethod(lambda: clock[0])})
    S.cloudlog = type("L", (), {"warning": staticmethod(lambda line: None)})
    clock[0] = queue[0][0]
    practice = S.Practice()
  for f, m in frames.items():
    now = m[0] + 0.0015
    while n < len(queue) and queue[n][0] <= now:
      clock[0], a = queue[n]
      n += 1
      if practice is not None:
        r = type("R", (), dict(history=a.history, dropReason=a.drop, practice="", bigCurvature=a.curvature, bigAcceleration=a.acceleration))()
        if not practice.apply(r):
          continue
        a = a._replace(practice=r.practice, curvature=r.bigCurvature, acceleration=r.bigAcceleration)
      newest = a
    v, small = speed(now), (m[1], m[2], m[9])
    was = choice.big
    choice.step(newest, f, int(now * 1e9), v, small)
    why[choice.reason or "BIG"] += 1
    ages[f - newest.frame_id if choice.big else None] += 1
    source = (newest.curvature, newest.acceleration, newest.stop) if choice.big else small
    late_brake += choice.out[1] > source[1] + 1e-9
    late_stop += choice.out[2] != source[2]
    if choice.big != was:
      jumps.append((*np.abs(choice.jump), choice.big, choice.since_good_ms, bool(newest.practice)))
    if last is not None and v > 3:
      steps.append((abs(choice.out[0] - last[0]) * v * v, abs(small[0] - last[1]) * v * v))
    last = choice.out[0], small[0]
  j, st = np.array(jumps, float).reshape(-1, 7), np.array(steps)
  back = j[j[:, 4] == 0]
  print(f"{len(frames)} frames, {skipped} skipped in the drive, {len(made)} answers")
  print("frames:", dict(why.most_common()), "| age of the answer used:", dict(ages))
  print(f"changes {len(j)}, back to small {len(back)}, practice among them {int(back[:, 6].sum())}, " +
        f"real by the counter {choice.changes}, gave up {choice.gave_up}")
  for name, col in (("lateral, m/s2", 0), ("acceleration, m/s2", 2)):
    if len(j):
      print(f"largest step at a change, {name}: without fade {j[:, col].max():.3f}, with {j[:, col + 1].max():.3f}; median {np.median(j[:, col]):.3f}")
  if len(back):
    print(f"last good answer to the change, ms: median {np.median(back[:, 5]):.0f}, max {back[:, 5].max():.0f}")
  print(f"braking later than the source: {late_brake} frames; shouldStop not the source's: {late_stop} frames")
  print(f"lateral step frame to frame, over 3 m/s: 99 % {np.percentile(st, 99, 0).round(3)}, max {st.max(0).round(3)} (blended, small alone)")


if __name__ == "__main__":
  main()
