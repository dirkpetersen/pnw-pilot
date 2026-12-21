"""scarab2pnw: updated refuses to finalize a staged tree whose LFS model file is a pointer or the wrong object."""
import hashlib
import os
import subprocess

import pytest

from openpilot.system.updated.updated import LFS_MODELS_DIR, check_lfs_models

CONTENT = b"real model bytes " * 1000
MODEL = f"{LFS_MODELS_DIR}/driving_supercombo.onnx"


def _git(repo, *args):
  # filters set to cat: the blob in git is exactly the pointer text, with or without git-lfs installed
  subprocess.check_output(["git", "-c", "filter.lfs.clean=cat", "-c", "filter.lfs.smudge=cat", "-c", "filter.lfs.process=",
                           "-c", "filter.lfs.required=false", "-c", "user.name=t", "-c", "user.email=t@t", *args], cwd=repo)


@pytest.fixture
def repo(tmp_path):
  _git(tmp_path, "init", "-q")
  (tmp_path / ".gitattributes").write_text("*.onnx filter=lfs diff=lfs merge=lfs -text\n")
  os.makedirs(tmp_path / LFS_MODELS_DIR)
  pointer = f"version https://git-lfs.github.com/spec/v1\noid sha256:{hashlib.sha256(CONTENT).hexdigest()}\nsize {len(CONTENT)}\n"
  (tmp_path / MODEL).write_text(pointer)
  (tmp_path / LFS_MODELS_DIR / "README.md").write_text("not lfs\n")
  _git(tmp_path, "add", ".")
  _git(tmp_path, "commit", "-q", "-m", "x")
  return tmp_path


def test_pointer_left_in_the_tree_fails(repo):
  with pytest.raises(RuntimeError, match="smudge did not run"):
    check_lfs_models(str(repo))


def test_real_object_passes(repo):
  (repo / MODEL).write_bytes(CONTENT)
  assert check_lfs_models(str(repo)) == 1


def test_wrong_object_of_the_same_size_fails(repo):
  (repo / MODEL).write_bytes(CONTENT[::-1])
  with pytest.raises(RuntimeError, match="sha256"):
    check_lfs_models(str(repo))


def test_finalize_refuses_a_pointer_and_stays_inconsistent(repo, tmp_path, monkeypatch):
  import openpilot.system.updated.updated as updated
  finalized = tmp_path / "finalized"
  monkeypatch.setattr(updated, "OVERLAY_MERGED", str(repo))
  monkeypatch.setattr(updated, "FINALIZED", str(finalized))
  monkeypatch.setattr(updated.os, "sync", lambda: None)
  monkeypatch.setenv("GIT_LFS_SKIP_SMUDGE", "1")  # git reset in finalize must not try to download the fake object
  with pytest.raises(RuntimeError, match="smudge did not run"):
    updated.finalize_update()
  assert not (finalized / ".overlay_consistent").exists()


@pytest.mark.parametrize("has_lfs", [True, False])
def test_fetch_checks_out_without_smudge_then_pulls_lfs(mocker, has_lfs):
  import openpilot.system.updated.updated as updated
  calls = []

  def fake_run(cmd, cwd=None):
    calls.append(cmd)
    return f"{MODEL}\n" if has_lfs and cmd[:2] == ["git", "ls-files"] else ""
  mocker.patch.object(updated, "run", side_effect=fake_run)
  mocker.patch.object(updated, "finalize_update")
  mocker.patch.object(updated, "set_consistent_flag")
  mocker.patch.object(updated, "AGNOS", False)
  mocker.patch.object(updated.Updater, "target_branch", new_callable=mocker.PropertyMock, return_value="3devpnw")
  u = updated.Updater.__new__(updated.Updater)
  u.params = mocker.Mock()
  u.fetch_update()
  checkout = next(c for c in calls if "checkout" in c)
  reset = next(c for c in calls if c[-2:] == ["reset", "--hard"])
  assert "filter.lfs.smudge=" in checkout and "filter.lfs.smudge=" in reset
  pulled = ["git", "lfs", "pull"] in calls
  assert pulled == has_lfs
  if has_lfs:
    assert calls.index(["git", "lfs", "pull"]) > calls.index(checkout)
