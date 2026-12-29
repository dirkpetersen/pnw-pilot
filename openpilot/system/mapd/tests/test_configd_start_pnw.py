"""port0113: mapd_configd starts mapd again with the command that tests the checksum and downloads the right file."""
import json

import pytest

from openpilot.system.mapd import installer, mapd_configd
from openpilot.system.mapd.tests import configd_replay as R


def _silent(monkeypatch, refusal, loops, rc=None, maps_on_disk=True):
  """mapd never publishes, no mapd process."""
  monkeypatch.setattr(installer, "start_refusal", lambda: refusal)
  monkeypatch.setattr(mapd_configd, "_mapd_process_alive", lambda: False)
  res = R.run(monkeypatch, [(float(i), []) for i in range(loops)], maps_on_disk=maps_on_disk, child_rc=rc)
  return res.started, [kw["msg"] for _, kw in res.log.events if "msg" in kw]


@pytest.mark.parametrize("maps_on_disk", [True, False])
def test_self_heal_uses_the_command_with_the_checksum_test(monkeypatch, maps_on_disk):
  # + 15: SubMaster calls a service alive for the first 10 s
  started, lines = _silent(monkeypatch, None, mapd_configd.MAPD_WATCHDOG_LOOPS + 15, maps_on_disk=maps_on_disk)
  assert started == [installer.MAPD_CMD] and "--run" in installer.MAPD_CMD
  assert any("self-heal relaunch" in ln for ln in lines)


@pytest.mark.parametrize("age, said", [(mapd_configd.OVERRIDE_WARN_AFTER_S - 1, 0), (200, 1)])
def test_an_override_that_hides_the_pin_is_said_once_after_logmessaged_runs(monkeypatch, age, said):
  monkeypatch.setattr(installer, "override_active", lambda: True)
  monkeypatch.setattr(installer, "present_status", lambda: "the pin bump was IGNORED")
  _, lines = _silent(monkeypatch, None, int(age) + 1)
  assert lines.count("the pin bump was IGNORED") == said


def test_a_missing_or_old_binary_starts_the_download_command_and_is_said_once(monkeypatch):
  # the download process died (out of memory, kill): nothing else would bring mapd back before the next boot
  loops = 3 * mapd_configd.MAPD_WATCHDOG_LOOPS + 15
  started, lines = _silent(monkeypatch, "wrong checksum", loops, rc=-9)
  assert started == [installer.MAPD_CMD] * 3   # one start for each ~45 s, no tight loop
  assert len([ln for ln in lines if "NO MAP DATA" in ln and "wrong checksum" in ln]) == 1


def test_a_mapd_that_refuses_the_msgq_layout_is_reported_and_not_restarted_in_a_tight_loop(monkeypatch):
  monkeypatch.setattr(installer, "last_log", lambda: "queue carState has 1 bytes")
  started, lines = _silent(monkeypatch, None, 2 * mapd_configd.MAPD_WATCHDOG_LOOPS + 15, rc=78)
  assert len(started) == 2 and len([ln for ln in lines if "exit code 78" in ln and "queue carState" in ln]) == 2
  # the mapd that the manager started: nobody sees its exit code, but its last lines are said at the relaunch
  assert "queue carState" in next(ln for ln in lines if "self-heal relaunch" in ln)


def test_the_process_is_found_by_its_real_file_name(tmp_path, monkeypatch):
  """/data/mapd/mapd-r25 shows as "mapd-r25" in /proc, not as "mapd"."""
  (tmp_path / "1").mkdir()
  real_open = open
  monkeypatch.setattr(mapd_configd.os, "listdir", lambda p: ["1"])
  monkeypatch.setattr("builtins.open", lambda p, *a: real_open(str(p).replace("/proc", str(tmp_path)), *a))
  monkeypatch.setattr(installer, "MAPD_BINARY", "/data/mapd/mapd-r25")
  for comm, alive in (("mapd-r25", True), ("mapd", False), ("python3", False)):
    (tmp_path / "1" / "comm").write_text(comm + "\n")
    assert mapd_configd._mapd_process_alive() is alive, comm
  # it still downloads the binary: a second mapd must not be started beside it
  (tmp_path / "1" / "cmdline").write_text("\0".join(installer.MAPD_CMD) + "\0")
  assert mapd_configd._mapd_process_alive()
  (tmp_path / "1" / "cmdline").write_text("\0".join([*installer.MAPD_CMD[:-1], "--check"]) + "\0")
  assert not mapd_configd._mapd_process_alive()


def test_a_new_message_schema_still_carries_every_field_of_the_bridge(monkeypatch):
  """The bridge reads mapdOut inside one try: a renamed field would stop all its writes with only a log line."""
  res = R.run(monkeypatch, [(0.0, [("mapdOut", {"speedLimit": 20.0, "roadName": "A"}), ("mapdExtendedOut", {}), R.gps_msg(1.0, 2.0)])])
  assert not [kw for _, kw in res.log.events if "failed" in kw.get("msg", "")]
  written = {k for _, k, _ in res.mem.writes}
  assert {"MapSpeedLimit", "NextMapSpeedLimit", "RoadName", "WayRef", "RoadContext", "MapOneWay", "MapLanes", "MapHighwayClass",
          "MapHighwayClassTs", "MapWayId", "MapConditionalSpeedLimit", "MapWaySel", "MapWayOffset", "MapTargetVelocities",
          "MapDownloadStatus", "LastGPSPositionPnw"} <= written
  assert json.loads(res.mem.store["LastGPSPositionPnw"])["src"] == "device"
