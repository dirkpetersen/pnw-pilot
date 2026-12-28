"""dmpreview2pnw: the camera preview (IsDriverViewEnabled) counts nothing, locks nothing and leaves nothing behind for the drive.
dmonitoringd itself runs here, with what manager does to the params around it."""
import time

import pytest

from openpilot.common.params import Params, ParamKeyFlag
from openpilot.selfdrive.monitoring import dmonitoringd, sleeplog_pnw
from openpilot.selfdrive.monitoring.test_dm_sleep_pnw import AWAKE, POSE_DISTRACTED, _sm, at

WHEEL_RIGHT = AWAKE.copy()
WHEEL_RIGHT.wheelOnRightProb = 1.   # the preview learns the wrong side


class Stop(Exception):
  pass


def fields(m):
  alerts = [f"{m.activePolicy} {m.alertLevel}"] if m.alertLevel.raw else []
  v = m.visionPolicyState
  return (["tooDistracted"] if m.lockout else []) + alerts, min(v.awarenessPercent, m.wheeltouchPolicyState.awarenessPercent), v.isDistracted


def locked(seen):
  return "tooDistracted" in seen[0]


@pytest.fixture(autouse=True)
def host(monkeypatch):
  monkeypatch.setattr(sleeplog_pnw, "SleepLogger", lambda: type("L", (), {"step": lambda *a, **k: None})())
  monkeypatch.setattr(dmonitoringd, "config_realtime_process", lambda *a: None)
  Params().put_bool("IsOffroad", True, block=True)


def preview(on):
  Params().put_bool("IsDriverViewEnabled", on, block=True)


def ignition_on():
  Params().clear_all(ParamKeyFlag.CLEAR_ON_IGNITION_ON)


def onroad(on=True):
  Params().put_bool("IsOffroad", not on, block=True)


def run(monkeypatch, *script):
  """script: functions (what manager or the UI does), and (seconds, driver, engaged); engaged None: offroad, no car data.
  Returns what each driverMonitoringState says, one list for each part of the script."""
  parts, frame = [], [0]

  def frames():
    for step in script:
      if callable(step):
        step()
        continue
      parts.append([])
      seconds, driver, engaged = step
      for _ in range(at(seconds)):
        yield driver, engaged

  class Sub:
    def __init__(self, *a, **k):
      self.it, self.updated, self.valid = frames(), {"driverStateV2": True}, {"driverStateV2": True}

    def update(self):
      try:
        driver, self.engaged = next(self.it)
      except StopIteration:
        raise Stop from None
      frame[0] += 1
      self.data = _sm(driver.copy(), bool(self.engaged), False)
      self.data["driverStateV2"].frameId = frame[0]

    def all_checks(self):
      return self.engaged is not None

    def __getitem__(self, k):
      return self.data[k]

  class Pub:
    def __init__(self, *a):
      pass

    def send(self, _, msg):
      parts[-1].append(fields(msg.driverMonitoringState))

  monkeypatch.setattr(dmonitoringd.messaging, "SubMaster", Sub)
  monkeypatch.setattr(dmonitoringd.messaging, "PubMaster", Pub)
  with pytest.raises(Stop):
    dmonitoringd.dmonitoringd_thread()
  return parts


BOOT = (2, AWAKE, None)  # onroad, the car data is not there yet: dmonitoringd sees the change within 40 frames
DRIVE = ((3, AWAKE, True), (6, POSE_DISTRACTED, True), (3, AWAKE, True), (9, POSE_DISTRACTED, False), (60, POSE_DISTRACTED, True))


def lockout_is_stored():
  for _ in range(200):   # written in another thread
    if Params().get_bool("DriverTooDistracted"):
      return
    time.sleep(.01)
  raise AssertionError("DriverTooDistracted was not written")


def new_drive(monkeypatch):
  """The same drive in a process that started with it."""
  onroad()
  drive = run(monkeypatch, BOOT, *DRIVE)[1:]
  assert locked(drive[-1][-1]), "it ends with a real lockout"
  lockout_is_stored()
  Params().remove("DriverTooDistracted")
  onroad(False)
  return drive


def test_preview_counts_nothing_and_the_drive_starts_clean(monkeypatch):
  # review case A: 60 s of looking away in the preview, ignition on, the preview closes, the same process goes on
  want = new_drive(monkeypatch)
  offroad, still_open, _, *drive = run(monkeypatch, lambda: preview(True), (62, POSE_DISTRACTED, None), ignition_on, (5, POSE_DISTRACTED, None),
                                       lambda: (preview(False), onroad()), BOOT, *DRIVE)
  assert {(tuple(s[0]), s[1]) for s in offroad + still_open} == {((), 100)}, "no alert, no lockout, no counting"
  assert offroad[-1][2], "the preview still shows that the driver looks away"
  assert not any(locked(s) for s in drive[0])
  assert drive == want, "every frame of the drive is that of a new process"


def test_lockout_of_the_last_drive_ends_with_the_ignition_also_with_the_preview_open(monkeypatch):
  # review case B
  want = new_drive(monkeypatch)
  Params().put_bool("DriverTooDistracted", True, block=True)
  _, _, _, *drive = run(monkeypatch, lambda: preview(True), (20, WHEEL_RIGHT, None), ignition_on, (5, WHEEL_RIGHT, None),
                        lambda: (preview(False), onroad()), BOOT, *DRIVE)
  assert not any(locked(s) for s in drive[0])
  assert drive == want


def test_preview_in_a_drive_changes_nothing(monkeypatch):
  want = new_drive(monkeypatch)
  onroad()
  script = []
  for part in DRIVE:
    script += [lambda: preview(True), part, lambda: preview(False)]
  assert run(monkeypatch, BOOT, *script)[1:] == want


@pytest.mark.parametrize("in_drive", [True, False])
def test_a_real_lockout_stays_when_the_preview_opens_and_closes(monkeypatch, in_drive):
  onroad()
  away = (60, POSE_DISTRACTED, True)
  if in_drive:
    parts = run(monkeypatch, BOOT, away, lockout_is_stored, lambda: preview(True), (5, AWAKE, True), lambda: preview(False), (5, AWAKE, True))
  else:  # offroad and onroad again without an ignition cycle
    parts = run(monkeypatch, BOOT, away, lockout_is_stored, lambda: (onroad(False), preview(True)), (5, AWAKE, None),
                lambda: (preview(False), onroad()), (5, AWAKE, True))
  assert all(locked(s) for p in parts[2:] for s in p)
  assert Params().get_bool("DriverTooDistracted")
