"""ownerfix2pnw: before each pass the updater gives back paths in BASEDIR that another user (root) owns, because
`git clean -xdff` in the overlay cannot empty a root-owned folder. A repair that fails must fail the pass loudly."""
import os
import subprocess

import pytest

import openpilot.system.updated.updated as updated


@pytest.fixture
def tree(mocker, tmp_path):
  base = tmp_path / "openpilot"
  (base / "pkg" / "__pycache__").mkdir(parents=True)
  (base / "pkg" / "__pycache__" / "m.pyc").write_bytes(b"")
  init = base / ".overlay_init"
  init.touch()
  mocker.patch.object(updated, "BASEDIR", str(base))
  mocker.patch.object(updated, "OVERLAY_INIT", init)
  calls = []
  mocker.patch.object(updated, "dismount_overlay", side_effect=lambda: calls.append("dismount"))
  run = mocker.patch.object(updated, "run", return_value="a\nb\n")
  event = mocker.patch.object(updated.cloudlog, "event")
  return base, init, calls, run, event


def test_finds_only_other_users_paths(tree):
  base = tree[0]
  assert updated._foreign_owned(os.getuid()) == []
  assert updated._foreign_owned(os.getuid() + 1) == [str(base)]  # -quit: the first one only


def test_find_error_is_not_nothing_found(tree, mocker):
  mocker.patch.object(updated, "BASEDIR", str(tree[0] / "missing"))
  with pytest.raises(subprocess.CalledProcessError):
    updated._foreign_owned(os.getuid())


def test_own_tree_is_left_alone(tree):
  _, init, calls, run, _ = tree
  updated.repair_ownership()
  assert calls == [] and init.exists()
  run.assert_not_called()


def test_foreign_paths_are_repaired_with_sudo_and_logged(tree, mocker):
  base, init, calls, run, event = tree
  mocker.patch.object(updated, "_foreign_owned", side_effect=[[str(base / "pkg")], []])
  updated.repair_ownership()
  assert calls == ["dismount"]
  assert not init.exists()  # init_overlay() makes the staging area again
  uid, gid = os.getuid(), os.getgid()
  assert run.call_args.args[0] == ["sudo", "-n", "find", str(base), "-xdev", "!", "-uid", str(uid), "-print",
                                   "-exec", "chown", "-h", f"{uid}:{gid}", "{}", "+"]
  event.assert_called_once_with("updated: repaired file ownership", count=2, paths=["a", "b"])


def test_a_sudo_failure_fails_the_pass(tree, mocker):
  base, _, _, run, _ = tree
  mocker.patch.object(updated, "_foreign_owned", return_value=[str(base / "pkg")])
  run.side_effect = subprocess.CalledProcessError(1, ["sudo"], output="sudo: a password is required")
  with pytest.raises(subprocess.CalledProcessError):
    updated.repair_ownership()


def test_a_path_still_foreign_after_repair_fails_the_pass(tree, mocker):
  base = tree[0]
  mocker.patch.object(updated, "_foreign_owned", return_value=[str(base / "pkg")])
  with pytest.raises(RuntimeError, match="owned by another user"):
    updated.repair_ownership()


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
