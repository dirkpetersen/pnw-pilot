"""The driver monitoring of the port against that of 3devpnw 0.11.1, frame by frame (owner decision 2026-12-27: exactly the same).

dm_golden_0111.json holds what helpers.py of 3devpnw 9e057355b did on the drives that this file makes from a fixed seed. Record it again only
from that old code: PYTHONPATH=<built 3devpnw tree>:<tree>/opendbc_repo python test_dm_golden_pnw.py <out.json>
"""
import functools
import hashlib
import json
import math
import os
import random
import struct
import sys
import tempfile
from types import SimpleNamespace as NS

GOLDEN = os.path.join(os.path.dirname(os.path.abspath(__file__)), "dm_golden_0111.json")
DT = 0.05
OWNER = {"relaxed": {"enabled": True, "phone_s": 900.0, "pose_s": 900.0}}  # the file on the comma
FILES = {
  "owner": json.dumps(OWNER), "none": None, "broken": "{not json!!", "list": "[1]", "empty": "",
  "json_relaxed": json.dumps({"mode": "relaxed", "relaxed": {"enabled": True, "pose_s": 40, "phone_s": 99999}}),   # over the ceiling
  "json_relaxed_locked": json.dumps({"mode": "relaxed", "relaxed": {"enabled": "true", "pose_s": 500}}),
  "json_highway": json.dumps({"mode": "highway", "highway": {"pose_s": 1, "phone_s": 45}}),                        # under the floor
  "bad_values": json.dumps({"mode": "fast", "relaxed": {"enabled": True, "pose_s": "900", "phone_s": None}, "highway": 5}),
}


class FakeParams:
  def __init__(self, dm_mode, locked):
    self.d, self.locked = {"DmMode": dm_mode, "RoadContext": "", "MapOneWay": "0", "MapLanes": "0"}, locked

  def get(self, k, return_default=False):
    if self.d[k] == "ValueError":
      raise ValueError(k)
    return self.d[k]

  def get_bool(self, k):
    assert k == "DriverTooDistracted"
    return self.locked

  def put_bool(self, k, v):
    assert k == "DriverTooDistracted"
    self.locked = v
  put_bool_nonblocking = put_bool  # its name in 0.11.1


# what the driver does: face, pitch, yaw, blink, phone, sleep, std
DRIVER = {
  "attentive": {}, "away_yaw": {"yaw": -.75}, "away_yaw_r": {"yaw": .7}, "away_pitch": {"pitch": -.7}, "edge_yaw": {"yaw": -.52}, "eyes": {"blink": .99},
  "phone": {"phone": .95}, "phone_055": {"phone": .55}, "phone_away": {"phone": .9, "yaw": -.8},
  "asleep": {"sleep": .9, "blink": .95, "pitch": -.3}, "asleep_only": {"sleep": .6}, "asleep_std": {"sleep": .9, "std": .6},
  "sleep_nan": {"sleep": math.nan}, "sleep_inf": {"sleep": math.inf}, "sleep_neg": {"sleep": -.1}, "sleep_nan_noface": {"sleep": math.nan, "face": math.nan},
  "no_face": {"face": .3}, "sun": {"std": .37, "face": .8}, "sun_away": {"std": .37, "yaw": -.8}, "sun_hard": {"std": .7},
  "sun_phone": {"std": .4, "phone": .9},
  "std_02": {"std": .2}, "no_data": {"empty": True}, "sunglasses": {"blink": .99, "sg": .95}, "eyes_hidden": {"blink": .99, "eye": .5},
}


def driver_data(rnd, face=.99, pitch=0., yaw=0., blink=.02, phone=.02, sleep=.01, std=.04, sg=.05, eye=.98, empty=False):
  if empty:
    return NS(faceOrientation=[], facePosition=[], faceOrientationStd=[], facePositionStd=[], faceProb=0.)
  n = rnd.gauss
  return NS(faceProb=face, faceOrientation=[pitch + n(0, .02), yaw + n(0, .02), 0.], facePosition=[n(.05, .01), n(0, .01)],
            faceOrientationStd=[std, std * .8, std], facePositionStd=[std, std], leftEyeProb=eye, rightEyeProb=eye, leftBlinkProb=blink, rightBlinkProb=blink,
            sunglassesProb=sg, phoneProb=phone, sleepProb=sleep)


def switching(rnd, choices, mean_s, frames):
  """The same value for a random time, then another."""
  left = 0
  for _ in range(frames):
    if left <= 0:
      value, left = rnd.choice(choices), rnd.expovariate(1. / mean_s) / DT
    left -= 1
    yield value


def fuzz(seed, minutes, moods, mood_s, engaged, touch_s=60., speeds=(0., 0., 1., 2., 5., 15., 30.), always_on=(False,), sleep_off=(False,), rhd=False,
         roads=("freeway", "", "city", "divided", "bad"), modes=None, gears=("drive",), demo=(False,)):
  rnd, n = random.Random(seed), int(minutes * 60 / DT)
  streams = {
    "mood": switching(rnd, moods, mood_s, n), "engaged": switching(rnd, engaged, 90, n), "speed": switching(rnd, speeds, 40, n),
    "steer": switching(rnd, (0., 0., 3., 60., -60., 250., -250.), 8, n), "road": switching(rnd, roads, 60, n), "gear": switching(rnd, gears, 60, n),
    "always_on": switching(rnd, always_on, 100, n), "sleep_off": switching(rnd, sleep_off, 100, n), "demo": switching(rnd, demo, 100, n),
    "mode": switching(rnd, modes or (None,), 80, n), "brake": switching(rnd, (False,) * 5 + (True,), 3, n), "bp": switching(rnd, (0., .1, .4), 5, n),
  }
  for frame in zip(*streams.values(), strict=True):
    f = dict(zip(streams, frame, strict=True))
    touched = rnd.random() < DT / touch_s
    f |= {"steering": touched and rnd.random() < .6, "wrong_seat": rnd.random() < .001}
    f |= {"gas": touched and not f["steering"], "rhd": rhd, "rnd": rnd}
    yield f


FULL, LATERAL, OFF = "full", "lateral", "off"
ALL, SLEEP = tuple(DRIVER), ("asleep", "asleep", "asleep_only", "attentive", "attentive", "no_face", "asleep_std", "sleep_nan")
AWAY = ("away_yaw", "phone", "eyes", "away_pitch", "phone_away")
SUN = ("sun", "sun", "sun_away", "sun_hard", "no_face", "sun_phone", "attentive", "std_02")

DRIVES = {}
for _mode in (0, 1, 2):
  for _file in FILES:
    DRIVES[f"mixed-{_mode}-{_file}"] = (_mode, _file, {"minutes": 6, "moods": ALL, "mood_s": 9, "engaged": (FULL, FULL, LATERAL, OFF)})
  for _file in ("owner", "none"):
    DRIVES[f"lockout-{_mode}-{_file}"] = (_mode, _file, {"minutes": 8, "moods": AWAY + ("attentive",), "mood_s": 25, "engaged": (FULL, LATERAL), "touch_s": 200,
                                                         "speeds": (15., 30.)})
    DRIVES[f"sleep-{_mode}-{_file}"] = (_mode, _file, {"minutes": 15, "moods": SLEEP, "mood_s": 8, "engaged": (FULL, FULL, LATERAL), "touch_s": 20})
    DRIVES[f"wheel-{_mode}-{_file}"] = (_mode, _file, {"minutes": 10, "moods": ("no_face", "no_face", "sun_hard", "attentive"), "mood_s": 50,
                                                       "engaged": (FULL, LATERAL), "touch_s": 60, "always_on": (True, False)})
    DRIVES[f"sun-{_mode}-{_file}"] = (_mode, _file, {"minutes": 15, "moods": SUN, "mood_s": 40, "engaged": (FULL, FULL, LATERAL, OFF)})
    DRIVES[f"always_on-{_mode}-{_file}"] = (_mode, _file, {"minutes": 8, "moods": ALL, "mood_s": 14, "engaged": (OFF, OFF, LATERAL, FULL),
                                                           "always_on": (True, True, False), "gears": ("drive", "drive", "low", "park", "reverse")})
DRIVES |= {
  "long-phone-owner": (2, "owner", {"minutes": 50, "moods": ("phone",), "mood_s": 9999, "engaged": (FULL,), "touch_s": 1e9, "speeds": (30.,)}),
  "long-away-owner": (2, "owner", {"minutes": 40, "moods": ("away_yaw", "eyes"), "mood_s": 60, "engaged": (LATERAL,), "touch_s": 1e9, "speeds": (30.,)}),
  "long-nobody-owner": (2, "owner", {"minutes": 5, "moods": ("no_face",), "mood_s": 9999, "engaged": (FULL,), "touch_s": 1e9, "speeds": (30.,)}),
  "stops-owner": (2, "owner", {"minutes": 40, "moods": ("phone", "away_yaw"), "mood_s": 300, "engaged": (FULL,), "touch_s": 1e9, "speeds": (0., 2., 15.)}),
  "stops-none": (0, "none", {"minutes": 15, "moods": AWAY + ("asleep", "no_face"), "mood_s": 40, "engaged": (FULL, OFF), "touch_s": 100,
                              "speeds": (0., 1., 2.7, 15.)}),
  "sleep-lockout-owner": (2, "owner", {"minutes": 25, "moods": ("asleep", "attentive"), "mood_s": 10, "engaged": (FULL,), "touch_s": 5}),
  "sleep-in-low-sun": (2, "owner", {"minutes": 40, "moods": ("asleep", "sun_hard", "attentive"), "mood_s": 25, "engaged": (FULL,), "touch_s": 1e9,
                                    "speeds": (30.,)}),
  "rhd": (2, "owner", {"minutes": 15, "moods": ALL, "mood_s": 10, "engaged": (FULL, LATERAL, OFF), "rhd": True}),
  "sleep-toggle": (2, "owner", {"minutes": 20, "moods": SLEEP, "mood_s": 10, "engaged": (FULL, LATERAL), "sleep_off": (True, False)}),
  "mode-changes": (0, "owner", {"minutes": 30, "moods": ALL, "mood_s": 20, "engaged": (FULL,), "modes": (0, 1, 2, "ValueError")}),
  "driver-view": (0, "none", {"minutes": 15, "moods": ALL, "mood_s": 20, "engaged": (OFF,), "demo": (True, False), "gears": ("park",)}),
  "locked-at-start": (2, "owner", {"minutes": 2, "moods": ALL, "mood_s": 10, "engaged": (OFF, FULL)}),
}


def run(new: bool, name: str, seed=0):
  """One drive -> (hash of all frames, changes of what the driver sees, last frame). new: the port, else 3devpnw."""
  mode, file, kw = DRIVES[name]
  params = FakeParams(mode, name == "locked-at-start")
  uncertain = []
  if new:
    from openpilot.cereal import log
    from openpilot.selfdrive.monitoring import policy_pnw as mod
    cls, calib_name, dm_state = mod.PnwDriverMonitoring, "extrinsicsCalibration", log.DriverMonitoringState
  else:
    from openpilot.selfdrive.monitoring import helpers as mod
    cls, calib_name = mod.DriverMonitoring, "liveCalibration"
    mod.set_offroad_alert = lambda k, v: uncertain.append(k)
    old_name = {"preDriverDistracted": "driverDistracted1", "promptDriverDistracted": "driverDistracted2", "driverDistracted": "driverDistracted3",
                "preDriverUnresponsive": "driverUnresponsive1", "promptDriverUnresponsive": "driverUnresponsive2", "driverUnresponsive": "driverUnresponsive3"}
  gear = mod.car.CarState.GearShifter

  saved = mod.Params, mod.load_dm_timeouts, mod.cloudlog
  mod.cloudlog = NS(**dict.fromkeys(("warning", "error", "exception", "info"), lambda *a, **k: None))
  mod.Params = lambda *a, **k: params
  try:
    with tempfile.TemporaryDirectory() as tmp:
      path = os.path.join(tmp, "dm.json")
      if FILES[file] is not None:
        with open(path, "w") as f:
          f.write(FILES[file])
      mod.load_dm_timeouts = functools.partial(saved[1], path)
      DM = cls(rhd_saved=kw.get("rhd", False))

    h, changes, last = hashlib.sha256(), [], None
    for i, f in enumerate(fuzz(f"{name}/{seed}", **kw)):
      if f["mode"] is not None:
        params.d["DmMode"] = f["mode"]
      params.d |= {"RoadContext": f["road"] if f["road"] in ("freeway", "city") else "", "MapOneWay": "1" if f["road"] == "divided" else "0",
                   "MapLanes": {"divided": "2", "bad": "ValueError"}.get(f["road"], "1")}
      DM.always_on, DM.sleep_disabled = f["always_on"], f["sleep_off"]
      mood = dict(DRIVER[f["mood"]])
      if f["rhd"] and "yaw" in mood:
        mood["yaw"] *= -1
      seat, other = driver_data(f["rnd"], **mood), driver_data(f["rnd"], face=.1)
      right = f["rhd"] != f["wrong_seat"]
      v = f["speed"]
      sm = {
        "driverStateV2": NS(wheelOnRightProb=.97 if right else .03, leftDriverData=other if f["rhd"] else seat, rightDriverData=seat if f["rhd"] else other),
        "carState": NS(vEgo=v, standstill=v == 0., gearShifter=getattr(gear, f["gear"]), steeringPressed=f["steering"], gasPressed=f["gas"],
                       brakePressed=f["brake"], steeringAngleDeg=f["steer"]),
        "madsState": NS(available=True, lateralOnly=f["engaged"] == LATERAL), "selfdriveState": NS(enabled=f["engaged"] == FULL),
        "modelV2": NS(meta=NS(disengagePredictions=NS(brakeDisengageProbs=[f["bp"]]))), calib_name: NS(rpyCalib=[0., .01, -.02]),
      }
      DM.run_step(sm, demo=f["demo"])
      m = DM.get_state_packet().driverMonitoringState

      if new:   # what selfdrived and controlsd do with the message
        events = ["tooDistracted"] if m.lockout or m.alwaysOnLockout else []
        if m.alertLevel.raw:
          events.append(f"driver{'Distracted' if m.activePolicy == dm_state.MonitoringPolicy.vision else 'Unresponsive'}{m.alertLevel.raw}")
        if m.visionPolicyState.uncertainOffroadAlertPercent >= 100 and not uncertain:
          uncertain.append("alert")
        locked, decel = params.locked, m.noResponseForceDecel
        assert m.lockout == locked
        attentive = m.activePolicy == dm_state.MonitoringPolicy.vision and m.visionPolicyState.faceDetected and not m.visionPolicyState.isDistracted
        assert not m.visionPolicyState.alwaysOnSleep.warning and m.lockoutUntilRestart == m.lockout
      else:
        events = [old_name.get(str(e.name), str(e.name)) for e in m.events]
        locked, decel = params.locked, m.awarenessStatus < 0.
        attentive = m.isActiveMode and m.faceDetected and not m.isDistracted
      del m
      seen = (sorted(events), bool(locked), bool(decel), bool(uncertain))
      inner = (DM.awareness, DM.awareness_active, DM.awareness_passive, DM.awareness_pose, DM.awareness_phone, DM.awareness_sleep)
      flags = (attentive, DM.active_monitoring_mode, DM.face_detected, DM.driver_distracted, sum(DM.distracted_types), DM.wheel_on_right, DM.sleep_lvl,
               DM.sleep_alert_1_cnt, DM.terminal_alert_cnt, DM.terminal_time, DM.hi_stds)
      h.update(repr(seen).encode() + struct.pack("<6d11i", *inner, *map(int, flags)))
      if seen != last:
        changes.append([i, *seen])
        last = seen
    return {"sha": h.hexdigest(), "changes": changes, "end": [round(x, 9) for x in inner] + [int(x) for x in flags]}
  finally:
    mod.Params, mod.load_dm_timeouts, mod.cloudlog = saved


def settings(new: bool):
  if new:
    from openpilot.selfdrive.monitoring.policy_pnw import PnwDriverMonitorSettings
    return vars(PnwDriverMonitorSettings())
  from openpilot.selfdrive.monitoring.helpers import DRIVER_MONITOR_SETTINGS
  return vars(DRIVER_MONITOR_SETTINGS("tizi"))


if __name__ == "__main__":
  out = {"settings": settings(False), "drives": {}}
  for d in DRIVES:
    out["drives"][d] = run(False, d)
    print(d, len(out["drives"][d]["changes"]), file=sys.stderr)
  with open(sys.argv[1], "w") as fp:
    json.dump(out, fp, separators=(",", ":"))
else:
  import pytest

  @pytest.fixture(scope="module")
  def golden():
    with open(GOLDEN) as fp:
      return json.load(fp)

  def test_the_camera_model_is_the_one_of_3devpnw():
    """The thresholds belong to this model. A merge of upstream can bring another one."""
    with open(os.path.join(os.path.dirname(GOLDEN), "..", "modeld", "models", "dmonitoring_model.onnx"), "rb") as fp:
      data = fp.read()
    oid = data.split(b"sha256:")[1][:64].decode() if data.startswith(b"version https://git-lfs") else hashlib.sha256(data).hexdigest()
    assert oid == "3e7b31dfbc0a5234f1baf196513b77fc6af12204b8a8ffe8ee0417e48352f316"

  def test_every_number_is_the_one_of_3devpnw(golden):
    assert settings(True) == golden["settings"]

  @pytest.mark.parametrize("name", DRIVES)
  def test_every_frame_is_the_one_of_3devpnw(golden, name):
    got, want = run(True, name), golden["drives"][name]
    for a, b in zip(got["changes"], want["changes"], strict=False):
      assert a == b, "frame, [events, locked, force decel, uncertain camera alert]"
    assert got["changes"] == want["changes"]
    assert got["end"] == want["end"]
    assert got["sha"] == want["sha"], "the driver sees the same, but a counter differs in some frame"

  def test_the_drives_reach_every_state(golden):
    """Else equal proves nothing."""
    seen, locked, decel = {}, 0, 0
    for d in golden["drives"].values():
      for _, events, lock, slow, uncertain in d["changes"]:
        locked, decel = locked + lock, decel + slow
        for e in events + ["uncertain"] * uncertain:
          seen[e] = seen.get(e, 0) + 1
    want = {"tooDistracted", "uncertain"} | {f"driver{k}{i}" for k in ("Distracted", "Unresponsive") for i in (1, 2, 3)}
    assert set(seen) == want and min(seen.values()) >= 10 and locked >= 20 and decel >= 20
    ends = [d["end"] for d in golden["drives"].values()]
    assert max(e[13] for e in ends) == 15, "15 sleep alerts"
    assert max(e[14] for e in ends) >= 10, "10 red alerts"
    assert max(e[15] for e in ends) >= 600, "30 s of red alerts"
