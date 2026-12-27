"""ownerfix2pnw: before each pass the updater gives back paths in BASEDIR that another user (root) owns, because
`git clean -xdff` in the overlay cannot empty a root-owned folder. A repair that fails must fail the pass loudly."""
import os
import subprocess

import pytest

from openpilot.common.params import Params
import openpilot.system.updated.updated as updated

UID = 4242  # the updater's uid in these tests: never 0, so the tests also run (and mean something) as root


@pytest.fixture
def tree(mocker, tmp_path):
  base = tmp_path / "openpilot"
  (base / "pkg" / "__pycache__").mkdir(parents=True)
  (base / "pkg" / "__pycache__" / "m.pyc").write_bytes(b"")
  init = base / ".overlay_init"
  init.touch()
  mocker.patch.object(updated, "BASEDIR", str(base))
  mocker.patch.object(updated, "OVERLAY_INIT", init)
  mocker.patch.object(updated, "FINALIZED", str(tmp_path / "finalized"))
  mocker.patch.object(updated, "_repair_streak", 0)
  mocker.patch.object(updated.os, "getuid", return_value=UID)
  calls = []
  mocker.patch.object(updated, "dismount_overlay", side_effect=lambda: calls.append(("dismount", init.exists())))

  result = {"rc": 0, "out": "a\nb\n", "err": ""}

  def fake_chown(uid):
    calls.append(("chown", init.exists()))
    return subprocess.CompletedProcess([], result["rc"], result["out"], result["err"])
  run = mocker.patch.object(updated, "_chown_foreign", side_effect=fake_chown)
  run.result = result
  event = mocker.patch.object(updated.cloudlog, "event")
  return base, init, calls, run, event


def test_finds_only_other_users_paths(tree):
  base = tree[0]
  owner = base.stat().st_uid
  assert updated._foreign_owned(owner) == []
  assert updated._foreign_owned(owner + 1) == [str(base)]  # -quit: the first one only


def test_find_error_is_not_nothing_found(tree, mocker):
  mocker.patch.object(updated, "BASEDIR", str(tree[0] / "missing"))
  with pytest.raises(subprocess.CalledProcessError):
    updated._foreign_owned(UID)


def test_own_tree_is_left_alone(tree, mocker):
  _, init, calls, run, _ = tree
  probe = mocker.patch.object(updated, "_foreign_owned", return_value=[])
  updated.repair_ownership()
  probe.assert_called_once_with(UID)
  assert calls == [] and init.exists()
  run.assert_not_called()


def test_foreign_paths_are_repaired_with_sudo_and_logged(tree, mocker):
  base, init, calls, run, event = tree
  mocker.patch.object(updated, "_foreign_owned", side_effect=[[str(base / "pkg")], []])
  updated.repair_ownership()
  # order: overlay down (init still there), then init gone before the chown runs
  assert calls == [("dismount", True), ("chown", False)]
  assert not init.exists()  # init_overlay() makes the staging area again
  run.assert_called_once_with(UID)
  event.assert_called_once_with("updated: repaired file ownership", count=2, paths=["a", "b"],
                                staged_update_dropped=False, consecutive_passes=1)


def test_a_failed_repair_withdraws_the_staged_update_first(tree, mocker, tmp_path):
  """With .overlay_init gone, launch_chffrplus.sh will not install the staged update, so the UI must not offer it,
  even when the repair then fails (Carbon review)."""
  base, _, _, run, _ = tree
  (tmp_path / "finalized").mkdir()
  (tmp_path / "finalized" / ".overlay_consistent").touch()
  Params().put_bool("UpdateAvailable", True)
  run.result.update(rc=1, out="", err="sudo: a password is required")
  mocker.patch.object(updated, "_foreign_owned", return_value=[str(base / "pkg")])
  with pytest.raises(RuntimeError):
    updated.repair_ownership()
  assert not Params().get_bool("UpdateAvailable")
  assert not (tmp_path / "finalized" / ".overlay_consistent").exists()


def test_dropping_a_staged_update_is_logged(tree, mocker, tmp_path):
  base, _, _, _, event = tree
  (tmp_path / "finalized").mkdir()
  (tmp_path / "finalized" / ".overlay_consistent").touch()
  mocker.patch.object(updated, "_foreign_owned", side_effect=[[str(base / "pkg")], []])
  updated.repair_ownership()
  assert event.call_args.kwargs["staged_update_dropped"] is True


def test_chown_command_runs_as_root_and_keeps_stderr_apart(mocker):
  mocker.patch.object(updated, "BASEDIR", "/data/openpilot")
  sp = mocker.patch.object(updated.subprocess, "run", return_value=subprocess.CompletedProcess([], 0, "", ""))
  updated._chown_foreign(UID)
  assert sp.call_args.args[0] == ["sudo", "-n", "find", "/data/openpilot", "-ignore_readdir_race", "-xdev", "!", "-uid",
                                  str(UID), "-print", "-exec", "chown", "-h", f"{UID}:{os.getgid()}", "{}", "+"]
  assert sp.call_args.kwargs["capture_output"] is True  # stderr is not merged into the path list


def test_a_failed_repair_command_is_logged_and_the_recheck_decides(tree, mocker):
  base, _, _, run, event = tree
  error = mocker.patch.object(updated.cloudlog, "error")
  # a file vanished under chown: find exits 1, but the paths really were repaired, so the pass goes on
  run.result.update(rc=1, out="a\n", err="find: 'gone.pyc.123': No such file")
  mocker.patch.object(updated, "_foreign_owned", side_effect=[[str(base / "pkg")], []])
  updated.repair_ownership()
  assert "returncode=1" in error.call_args.args[0]
  assert event.call_args.kwargs["count"] == 1  # the stderr line is not a repaired path


def test_a_refused_repair_is_never_reported_as_repaired_nor_as_a_streak(tree, mocker):
  base, _, _, run, event = tree
  error = mocker.patch.object(updated.cloudlog, "error")
  run.result.update(rc=1, out="", err="sudo: a password is required")
  mocker.patch.object(updated, "_foreign_owned", return_value=[str(base / "pkg")])
  for _ in range(updated.REPAIR_ALERT_PASSES):
    with pytest.raises(RuntimeError, match="password is required"):
      updated.repair_ownership()
  event.assert_not_called()
  assert updated._repair_streak == 0
  assert not any("passes in a row" in c.args[0] for c in error.call_args_list)


def test_a_path_still_foreign_after_repair_fails_the_pass_with_a_bounded_message(tree, mocker):
  base, _, _, run, _ = tree
  run.result.update(rc=1, out="", err="\n".join(f"chown: /p/{i}: Operation not permitted" for i in range(100_000)))
  mocker.patch.object(updated, "_foreign_owned", return_value=[str(base / "pkg")])
  with pytest.raises(RuntimeError, match="owned by another user") as e:
    updated.repair_ownership()
  assert "Operation not permitted" in str(e.value) and len(str(e.value)) < 2000


def test_repairs_on_consecutive_passes_raise_an_error_at_three(tree, mocker):
  base = tree[0]
  error = mocker.patch.object(updated.cloudlog, "error")
  for _ in range(2):
    mocker.patch.object(updated, "_foreign_owned", side_effect=[[str(base / "pkg")], []])
    updated.repair_ownership()
  error.assert_not_called()
  mocker.patch.object(updated, "_foreign_owned", side_effect=[[str(base / "pkg")], []])
  updated.repair_ownership()
  assert "3 passes in a row" in error.call_args.args[0]
  # a clean pass resets the count
  mocker.patch.object(updated, "_foreign_owned", return_value=[])
  updated.repair_ownership()
  assert updated._repair_streak == 0


def test_root_never_chowns(tree, mocker):
  _, _, calls, run, _ = tree
  mocker.patch.object(updated.os, "getuid", return_value=0)
  probe = mocker.patch.object(updated, "_foreign_owned")
  updated.repair_ownership()
  probe.assert_not_called()
  run.assert_not_called()
  assert calls == []


def test_init_overlay_repairs_first(mocker):
  mocker.patch.object(updated, "repair_ownership", side_effect=RuntimeError("repair"))
  params = mocker.patch.object(updated, "Params")
  with pytest.raises(RuntimeError, match="repair"):
    updated.init_overlay()
  params.assert_not_called()  # nothing of the stock path ran before the repair


class _StopLoop(BaseException):
  """Ends main()'s infinite loop; BaseException so main()'s `except Exception` cannot swallow it."""


def _run_main(mocker, tmp_path, run, time_valid=True):
  mocker.patch.object(updated, "LOCK_FILE", str(tmp_path / "updated.lock"))
  mocker.patch.object(updated, "STAGING_ROOT", str(tmp_path / "staging"))
  mocker.patch.object(updated, "FINALIZED", str(tmp_path / "staging" / "finalized"))
  mocker.patch.object(updated, "OVERLAY_INIT", tmp_path / ".overlay_init")
  mocker.patch.object(updated.os, "nice")
  mocker.patch.object(updated, "set_consistent_flag")
  mocker.patch.object(updated, "system_time_valid", return_value=time_valid)
  mocker.patch.object(updated, "run", side_effect=run)
  alert = mocker.patch.object(updated, "set_offroad_alert")
  params = Params()
  seen = []

  def fake_sleep(helper, t):
    seen.append((params.get("UpdateFailedCount"), t))
    if len(seen) == 5:
      raise _StopLoop
  mocker.patch.object(updated.WaitTimeHelper, "sleep", autospec=True, side_effect=fake_sleep)
  with pytest.raises(_StopLoop):
    updated.main()

  return params, seen, alert


@pytest.mark.parametrize("error", [RuntimeError("ownership repair left /x owned by another user"),
                                   subprocess.CalledProcessError(1, ["find"], output="find: error")])
def test_main_counts_a_failed_repair_as_a_failed_pass_and_alerts(mocker, tmp_path, error):
  """The real main() loop and Updater.set_params(): a repair that raises in init_overlay(), before the stock
  `update_failed_count += 1`, was recorded as a success (UpdateFailedCount=0, LastUpdateTime=now)."""
  mocker.patch.object(updated, "repair_ownership", side_effect=error)
  params, seen, alert = _run_main(mocker, tmp_path, run=lambda cmd, cwd=None: "")
  assert seen == [(n, 300) for n in range(1, 6)]  # counted every pass, and the 5 min retry, not 1.5 h
  assert params.get("LastUpdateTime") is None
  # the connectivity clock is not reset by a failed pass
  assert params.get("LastUpdateUptimeOnroad") is None and params.get("LastUpdateRouteCount") is None
  assert params.get("LastUpdateException")
  assert mocker.call("Offroad_UpdateFailed", True, extra_text=mocker.ANY) in alert.call_args_list


@pytest.mark.parametrize("error", [RuntimeError("repair"), subprocess.CalledProcessError(1, ["find"], output="")])
def test_a_local_failure_never_blocks_onroad_with_connectivity_needed(mocker, tmp_path, error):
  """Past the 27 h / 84 route connectivity limit, a local failure must not set Offroad_ConnectivityNeeded (it blocks
  onroad; at every boot passes 1-4 are below the UpdateFailed limit). A network failure still does."""
  params = Params()
  params.put("UptimeOnroad", 100 * 3600.0, block=True)
  params.put("RouteCount", 200, block=True)
  mocker.patch.object(updated, "repair_ownership", side_effect=error)
  _, _, alert = _run_main(mocker, tmp_path, run=lambda cmd, cwd=None: "")
  assert mocker.call("Offroad_ConnectivityNeeded", True) not in alert.call_args_list


def test_the_pre_check_after_a_local_failure_never_sets_connectivity_needed(mocker, tmp_path):
  """Carbon review: pass 1 fails locally, pass 2's init_overlay() works and its pre-check set_params() runs while the
  clock is not valid yet (every pass then stops there). local_failure was cleared before that call."""
  params = Params()
  params.put("UptimeOnroad", 100 * 3600.0, block=True)
  params.put("RouteCount", 200, block=True)
  mocker.patch.object(updated, "repair_ownership")
  mocker.patch.object(updated, "init_overlay", side_effect=[RuntimeError("init"), None, None, None, None, None])
  _, seen, alert = _run_main(mocker, tmp_path, run=lambda cmd, cwd=None: "", time_valid=False)
  assert [n for n, _ in seen] == [1, 1, 1, 1, 1]  # the pre-check passes ran, and saw the failed count
  assert mocker.call("Offroad_ConnectivityNeeded", True) not in alert.call_args_list


def test_a_network_failure_after_a_local_one_still_sets_connectivity_needed(mocker, tmp_path):
  """The local flag of an earlier pass must not hide a later network failure."""
  params = Params()
  params.put("UptimeOnroad", 100 * 3600.0, block=True)
  params.put("RouteCount", 200, block=True)

  def run(cmd, cwd=None):
    if cmd[:2] == ["git", "ls-remote"]:
      raise subprocess.CalledProcessError(128, cmd, output="Could not resolve host")
    return ""
  mocker.patch.object(updated, "repair_ownership")
  mocker.patch.object(updated, "init_overlay", side_effect=[RuntimeError("init"), None, None, None, None, None])
  _, _, alert = _run_main(mocker, tmp_path, run)
  assert mocker.call("Offroad_ConnectivityNeeded", True) in alert.call_args_list


def test_git_lfs_missing_alerts_at_once_and_never_sets_connectivity_needed(mocker, tmp_path):
  params = Params()
  params.put("UptimeOnroad", 100 * 3600.0, block=True)
  params.put("RouteCount", 200, block=True)
  mocker.patch.object(updated, "repair_ownership")
  mocker.patch.object(updated, "init_overlay")
  mocker.patch.object(updated.Updater, "check_for_update")
  mocker.patch.object(updated.Updater, "update_available", True)   # the branch has a new commit
  mocker.patch.object(updated, "find_git_lfs", return_value=None)
  _, seen, alert = _run_main(mocker, tmp_path, run=lambda cmd, cwd=None: "")
  assert [n for n, _ in seen] == [0, 1, 2, 3, 4]  # the first_run wait, then 4 failed passes
  lfs_alerts = [c for c in alert.call_args_list if c.args[:2] == ("Offroad_UpdateFailed", True)]
  assert len(lfs_alerts) == 4 and all(updated.GIT_LFS_MISSING in c.kwargs["extra_text"] for c in lfs_alerts)
  assert mocker.call("Offroad_ConnectivityNeeded", True) not in alert.call_args_list


def test_a_network_failure_still_sets_connectivity_needed(mocker, tmp_path):
  params = Params()
  params.put("UptimeOnroad", 100 * 3600.0, block=True)
  params.put("RouteCount", 200, block=True)

  def run(cmd, cwd=None):
    if cmd[:2] == ["git", "ls-remote"]:
      raise subprocess.CalledProcessError(128, cmd, output="Could not resolve host")
    return ""
  mocker.patch.object(updated, "repair_ownership")
  mocker.patch.object(updated, "init_overlay")
  _, _, alert = _run_main(mocker, tmp_path, run)
  assert mocker.call("Offroad_ConnectivityNeeded", True) in alert.call_args_list


@pytest.mark.parametrize("error", [RuntimeError("init"), subprocess.CalledProcessError(1, ["git", "fetch"], output="")])
def test_both_invalidations_in_main_use_invalidate_overlay(mocker, tmp_path, error):
  mocker.patch.object(updated, "init_overlay", side_effect=error)
  invalidate = mocker.patch.object(updated, "invalidate_overlay")
  _run_main(mocker, tmp_path, run=lambda cmd, cwd=None: "")
  assert invalidate.call_count == 5  # once per failed pass


def test_update_is_not_offered_without_overlay_init(mocker, tmp_path):
  finalized = tmp_path / "finalized"
  finalized.mkdir()
  (finalized / ".overlay_consistent").touch()
  mocker.patch.object(updated, "FINALIZED", str(finalized))
  mocker.patch.object(updated, "OVERLAY_INIT", tmp_path / ".overlay_init")
  u = updated.Updater()
  mocker.patch.object(updated.Updater, "target_branch", new_callable=mocker.PropertyMock, return_value="3devpnw")
  mocker.patch.object(u, "get_branch", return_value="3devpnw")
  mocker.patch.object(u, "get_commit_hash", return_value="a" * 40)
  u.branches["3devpnw"] = "b" * 40
  (tmp_path / ".overlay_init").touch()
  assert u.update_ready
  (tmp_path / ".overlay_init").unlink()
  assert not u.update_ready  # launch_chffrplus.sh would not install it


def test_invalidate_overlay_withdraws_the_staged_update(mocker, tmp_path):
  """main() removes .overlay_init after a failure; the consistent flag and UpdateAvailable must go with it, or the UI
  offers an update that launch_chffrplus.sh will not install."""
  finalized = tmp_path / "finalized"
  finalized.mkdir()
  (finalized / ".overlay_consistent").touch()
  init = tmp_path / ".overlay_init"
  init.touch()
  mocker.patch.object(updated, "FINALIZED", str(finalized))
  mocker.patch.object(updated, "OVERLAY_INIT", init)
  mocker.patch.object(updated.os, "sync")
  Params().put_bool("UpdateAvailable", True)
  updated.invalidate_overlay()
  assert not init.exists()
  assert not (finalized / ".overlay_consistent").exists()
  assert not Params().get_bool("UpdateAvailable")
