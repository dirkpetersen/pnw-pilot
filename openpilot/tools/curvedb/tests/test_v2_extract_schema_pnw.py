"""port0113: v2_extract on a real log file of THIS schema. With a renamed event it wrote tracks without curves and no error."""
import pytest

import openpilot.cereal.messaging as messaging
from openpilot.tools.curvedb import v2_extract


def _log(path):
  def add(name, t, **fields):
    m = messaging.new_message(name)
    m.logMonoTime = int(t * 1e9)
    for k, v in fields.items():
      setattr(getattr(m, name), k, v)
    return m
  pose = add("deviceMotion", 1.0)
  pose.deviceMotion.angularVelocityDevice.z = 0.25
  pose.deviceMotion.angularVelocityDevice.valid = True
  msgs = [pose, add("carState", 1.1, vEgo=20.0, gearShifter="park"), add("carControl", 1.2, latActive=True),
          add("gpsLocation", 1.3, hasFix=True, latitude=1.0, longitude=2.0, unixTimestampMillis=1800000000000),
          add("mapdOut", 1.4, wayId=7, speedLimit=25.0), add("carParams", 1.5, carFingerprint="X")]
  path.write_bytes(b"".join(m.to_bytes() for m in msgs))


def test_every_stream_is_read(tmp_path):
  p = tmp_path / "rlog"
  _log(p)
  d = v2_extract.extract(str(p))
  assert d["pose"] == [[1.0, 0.25]]
  assert d["cs"] == [[1.1, 20.0, 0, 0, 1, 0, 0.0]] and d["cc"] == [[1.2, 1]] and d["fp"] == "X"
  assert d["n_fix"] == 1 and d["gps"][0][:4] == [1.3, 1, 1.0, 2.0] and d["mapd"][0][:2] == [1.4, 7]


def test_the_next_rename_is_an_error(tmp_path, monkeypatch):
  _log(tmp_path / "rlog")
  monkeypatch.setattr(v2_extract, "POSE_NAMES", {"oldName"})
  with pytest.raises(RuntimeError, match="renamed again"):
    v2_extract.extract(str(tmp_path / "rlog"))
