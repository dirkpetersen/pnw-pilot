"""updlfs2pnw: the updater gets LFS files with `git lfs pull` (smudge filter off in every work-tree command) and refuses
to finalize a staged tree in which any filter=lfs file is a pointer or the wrong object."""
import hashlib
import os
import shutil
import subprocess

import pytest

import openpilot.system.updated.updated as updated
from openpilot.system.updated.updated import check_lfs_files

MODEL = "openpilot/selfdrive/modeld/models/driving_supercombo.onnx"
LIB = "third_party/acados/lib/libsolver.so"
BIG = "openpilot/selfdrive/modeld/models/big_driving_supercombo.onnx"
ICON = "openpilot/selfdrive/assets/icon.png"
LINK = "third_party/acados/lib/libsolver.so.1"
CONTENT = {MODEL: b"real model bytes " * 1000, LIB: b"\x7fELF real library " * 300, BIG: b"big model " * 2000}
ATTRS = "".join(f"{pat} filter=lfs diff=lfs merge=lfs -text\n" for pat in ("*.onnx", "*.so", "*.so.*", "*.png"))


def _pointer(data: bytes) -> bytes:
  return f"version https://git-lfs.github.com/spec/v1\noid sha256:{hashlib.sha256(data).hexdigest()}\nsize {len(data)}\n".encode()


def _git(repo, *args):
  # filters set to cat: what is written is exactly what is committed, with or without git-lfs installed
  subprocess.check_output(["git", "-c", "filter.lfs.clean=cat", "-c", "filter.lfs.smudge=cat", "-c", "filter.lfs.process=",
                           "-c", "filter.lfs.required=false", "-c", "user.name=t", "-c", "user.email=t@t", *args], cwd=repo)


def _write(root, rel, data: bytes):
  os.makedirs(os.path.dirname(root / rel), exist_ok=True)
  (root / rel).write_bytes(data)


@pytest.fixture
def repo(tmp_path):
  if shutil.which("git-lfs") is None:  # the check asks git-lfs which files may stay pointers
    pytest.skip("git-lfs is not installed on this machine")
  """A tree as git sees it: pointers for the LFS objects, a plain blob with the LFS attribute, a symlink, an excluded model."""
  r = tmp_path / "repo"
  r.mkdir()
  _git(r, "init", "-q")
  (r / ".gitattributes").write_text(ATTRS)
  (r / ".lfsconfig").write_text("[lfs]\n\tfetchexclude = *big_driving_supercombo.onnx\n")
  for rel, data in CONTENT.items():
    _write(r, rel, _pointer(data))
  _write(r, ICON, b"\x89PNG committed as a plain file")
  os.symlink("libsolver.so", r / LINK)
  _write(r, "README.md", b"not lfs\n")
  _git(r, "add", ".")
  _git(r, "commit", "-q", "-m", "x")
  return r


def _download(repo, *rels):
  for rel in rels:
    _write(repo, rel, CONTENT[rel])


def test_all_real_passes_and_counts_every_lfs_file(repo):
  _download(repo, MODEL, LIB)  # BIG stays a pointer: excluded by lfs.fetchexclude
  assert check_lfs_files(str(repo)) == 5


@pytest.mark.parametrize("left_as_pointer", [MODEL, LIB])
def test_any_pointer_fails_not_only_models(repo, left_as_pointer):
  _download(repo, *(r for r in (MODEL, LIB) if r != left_as_pointer))
  with pytest.raises(RuntimeError, match="not downloaded"):
    check_lfs_files(str(repo))


def test_wrong_object_of_the_same_size_fails(repo):
  _download(repo, LIB)
  _write(repo, MODEL, CONTENT[MODEL][::-1])
  with pytest.raises(RuntimeError, match="sha256"):
    check_lfs_files(str(repo))


def test_changed_plain_blob_and_symlink_fail(repo):
  _download(repo, MODEL, LIB)
  _write(repo, ICON, b"\x89PNG changed")
  with pytest.raises(RuntimeError, match="plain blob"):
    check_lfs_files(str(repo))
  _git(repo, "checkout", "--", ICON)
  os.remove(repo / LINK)
  os.symlink("elsewhere.so", repo / LINK)
  with pytest.raises(RuntimeError, match="symlink"):
    check_lfs_files(str(repo))


def test_no_lfs_files_is_an_error_not_a_pass(tmp_path):
  _git(tmp_path, "init", "-q")
  (tmp_path / "README.md").write_text("x\n")
  _git(tmp_path, "add", ".")
  _git(tmp_path, "commit", "-q", "-m", "x")
  with pytest.raises(RuntimeError, match="no filter=lfs files"):
    check_lfs_files(str(tmp_path))


NEEDS_LFS = pytest.mark.skipif(shutil.which("git-lfs") is None, reason="git-lfs is not installed on this machine")


@NEEDS_LFS
@pytest.mark.parametrize("lfsconfig, local", [
  ("[lfs]\n\tfetchexclude = big_driving_supercombo.onnx\n", None),  # basename, any directory
  ("[lfs]\n\tfetchexclude = /openpilot/selfdrive/modeld/models/big_driving_supercombo.onnx\n", None),  # root-anchored
  ("[lfs]\n\tfetchexclude = openpilot/selfdrive/modeld/models/big_*.onnx, *.wav\n", None),  # a list
  ("[lfs]\n\tfetchinclude = openpilot/selfdrive/modeld/models/driving_*,third_party,openpilot/selfdrive/assets\n", None),  # include only
  ("[lfs]\n", "*big_driving_supercombo.onnx"),  # local git config, as git-lfs reads it
])
def test_fetch_filter_is_matched_by_git_lfs_rules(repo, lfsconfig, local):
  (repo / ".lfsconfig").write_text(lfsconfig)
  if local:
    _git(repo, "config", "lfs.fetchexclude", local)
  _download(repo, MODEL, LIB)
  assert check_lfs_files(str(repo)) == 5


@NEEDS_LFS
def test_the_last_fetchexclude_wins_as_in_git_lfs(repo):
  (repo / ".lfsconfig").write_text("[lfs]\n\tfetchexclude = *big_driving_supercombo.onnx\n\tfetchexclude = *.wav\n")
  _download(repo, MODEL, LIB)
  with pytest.raises(RuntimeError, match=r"big_driving_supercombo.onnx .* not downloaded"):  # the first line is not used
    check_lfs_files(str(repo))


def test_cat_file_error_text_reaches_the_exception(repo, mocker):
  real_run = subprocess.run
  mocker.patch.object(updated.subprocess, "run", side_effect=lambda cmd, **kw: real_run(
    ["sh", "-c", "echo fatal: bad pack >&2; exit 128"], **kw) if cmd[:2] == ["git", "cat-file"] else real_run(cmd, **kw))
  with pytest.raises(RuntimeError, match="fatal: bad pack"):
    check_lfs_files(str(repo))


@NEEDS_LFS
def test_a_pointer_outside_the_fetch_filter_still_fails(repo):
  (repo / ".lfsconfig").write_text("[lfs]\n\tfetchexclude = openpilot/selfdrive/modeld/models/big\n")  # a prefix, not a path
  _download(repo, MODEL, LIB)
  with pytest.raises(RuntimeError, match=r"big_driving_supercombo.onnx .* not downloaded"):
    check_lfs_files(str(repo))


@NEEDS_LFS
def test_no_lfsconfig_is_no_filter_not_an_error(repo):
  os.remove(repo / ".lfsconfig")
  _download(repo, MODEL, LIB)
  with pytest.raises(RuntimeError, match=r"big_driving_supercombo.onnx .* not downloaded"):  # not CalledProcessError
    check_lfs_files(str(repo))
  _download(repo, BIG)
  assert check_lfs_files(str(repo)) == 5


def test_git_never_prompts_and_finds_the_venv_git_lfs(mocker):
  mocker.patch.object(updated, "find_git_lfs", return_value="/usr/local/venv/bin/git-lfs")
  r, w = os.pipe()  # stand-in for an inherited tty on fd 0
  saved = os.dup(0)
  os.dup2(r, 0)
  try:
    out = updated.run(["sh", "-c", "echo $GIT_TERMINAL_PROMPT x${GIT_ASKPASS}x; echo ${PATH%%:*}; readlink /proc/self/fd/0"])
  finally:
    os.dup2(saved, 0)
    for fd in (saved, r, w):
      os.close(fd)
  assert out.split("\n")[:3] == ["0 xx", "/usr/local/venv/bin", "/dev/null"]  # stdin: never a tty


@NEEDS_LFS
def test_lfs_pull_fails_fast_on_a_401(repo, monkeypatch):
  """An LFS server that always answers 401 (repo made private, a proxy): `git lfs pull` must fail, not wait for a
  password and not retry without end."""
  import http.server
  import threading
  requests = []

  class Always401(http.server.BaseHTTPRequestHandler):
    def do_POST(self):
      requests.append(self.path)
      self.send_response(401)
      self.send_header("WWW-Authenticate", 'Basic realm="x"')
      self.send_header("Content-Length", "0")
      self.end_headers()
    do_GET = do_POST

    def log_message(self, *args):
      pass

  server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), Always401)
  threading.Thread(target=server.serve_forever, daemon=True).start()
  home = repo.parent / "home"
  home.mkdir()
  monkeypatch.setenv("HOME", str(home))  # no credential helper from the user's config
  monkeypatch.setenv("GIT_CONFIG_NOSYSTEM", "1")
  (repo / ".lfsconfig").write_text(f"[lfs]\n\turl = http://127.0.0.1:{server.server_port}/lfs\n")
  result: list = []

  def pull():
    try:
      updated.run(["git", *updated.LFS_ON, "lfs", "pull"], str(repo))
      result.append("exit 0")
    except subprocess.CalledProcessError as e:
      result.append(e)

  t = threading.Thread(target=pull, daemon=True)
  t.start()
  t.join(15)
  server.shutdown()  # ends a pull that is still looping
  server.server_close()
  t.join(15)
  assert result and isinstance(result[0], subprocess.CalledProcessError), result
  assert 1 <= len(requests) <= 10, f"{len(requests)} requests"


def test_find_git_lfs_falls_back_to_the_venv(mocker, tmp_path):
  fake = tmp_path / "git-lfs"
  fake.write_text("#!/bin/sh\n")
  fake.chmod(0o755)
  mocker.patch.object(updated.shutil, "which", return_value=None)
  mocker.patch.object(updated, "VENV_GIT_LFS", str(fake))
  assert updated.find_git_lfs() == str(fake)
  fake.chmod(0o644)
  assert updated.find_git_lfs() is None


def test_missing_git_lfs_fails_before_anything_and_alerts_at_once(mocker):
  mocker.patch.object(updated, "find_git_lfs", return_value=None)
  run = mocker.patch.object(updated, "run")
  mocker.patch.object(updated, "set_consistent_flag")
  u = updated.Updater.__new__(updated.Updater)
  u.params = mocker.Mock()
  with pytest.raises(RuntimeError, match=updated.GIT_LFS_MISSING) as e:
    u.fetch_update()
  assert run.call_count == 0

  alert = mocker.patch.object(updated, "set_offroad_alert")
  mocker.patch.object(updated.Updater, "target_branch", new_callable=mocker.PropertyMock, return_value="3devpnw")
  for prop in ("update_available", "update_ready"):
    mocker.patch.object(updated.Updater, prop, new_callable=mocker.PropertyMock, return_value=False)
  mocker.patch.object(updated, "parse_release_notes", return_value=b"")
  real = updated.Updater()
  real._has_internet = False
  real.set_params(False, 1, str(e.value))  # first failure, even offline
  assert any(c.args[:2] == ("Offroad_UpdateFailed", True) for c in alert.call_args_list)


def test_finalize_refuses_a_pointer_and_stays_inconsistent(repo, tmp_path, monkeypatch):
  finalized = tmp_path / "finalized"
  monkeypatch.setattr(updated, "OVERLAY_MERGED", str(repo))
  monkeypatch.setattr(updated, "FINALIZED", str(finalized))
  monkeypatch.setattr(updated.os, "sync", lambda: None)
  with pytest.raises(RuntimeError, match="not downloaded"):
    updated.finalize_update()
  assert not (finalized / ".overlay_consistent").exists()


def test_every_work_tree_command_has_the_smudge_filter_off(mocker):
  mocker.patch.object(updated, "find_git_lfs", return_value="/usr/bin/git-lfs")
  calls = []
  mocker.patch.object(updated, "run", side_effect=lambda cmd, cwd=None: calls.append(cmd) or "")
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
  pull = next(c for c in calls if c[-2:] == ["lfs", "pull"])
  assert "filter.lfs.smudge=git-lfs smudge -- %f" in pull  # LFS on for the pull, whatever the device's git config
  assert calls.index(pull) > calls.index(checkout)


def test_finalize_resets_with_the_smudge_filter_off_then_lfs_checkout(mocker, tmp_path):
  # the end-to-end test cannot force git to rewrite a file in finalize (it only does when the content differs)
  calls = []
  mocker.patch.object(updated, "run", side_effect=lambda cmd, cwd=None: calls.append(cmd) or "")
  mocker.patch.object(updated, "check_lfs_files", side_effect=lambda p: calls.append(["check"]) or 1)
  mocker.patch.object(updated, "set_consistent_flag")
  mocker.patch.object(updated.shutil, "copytree")
  mocker.patch.object(updated, "FINALIZED", str(tmp_path / "none"))
  updated.finalize_update()
  reset = next(c for c in calls if c[-2:] == ["reset", "--hard"])
  assert "filter.lfs.smudge=" in reset
  checkout = next(c for c in calls if c[-2:] == ["lfs", "checkout"])
  assert calls.index(reset) < calls.index(checkout) < calls.index(["check"])


# ---------------------------------------------------------------------------------------- end to end, real git-lfs
FILTER_CONFIGS = {
  "installed": ("[filter \"lfs\"]\n\tclean = git-lfs clean -- %f\n\tsmudge = git-lfs smudge -- %f\n" +
                "\tprocess = git-lfs filter-process\n\trequired = true\n"),
  # a smudge that fails loudly: proves no work-tree command runs the smudge filter
  "smudge-trap": ("[filter \"lfs\"]\n\tclean = git-lfs clean -- %f\n\tsmudge = sh -c 'echo SMUDGE RAN >&2; exit 1'\n" +
                  "\trequired = true\n"),
  "uninstalled": "",
}


@NEEDS_LFS
@pytest.mark.parametrize("config", list(FILTER_CONFIGS))
def test_real_updates_lebowski_to_scarab_and_back(tmp_path, monkeypatch, mocker, config):
  """Three real updates (fetch_update + finalize_update) on one device: (1) step 1 alone, a lebowski-like tree with the
  big model left as a pointer by lfs.fetchexclude; (2) to a Scarab-like tree (no big model); (3) the OTA rollback to
  the c88ed0e54-like tree. Each one must stage real files and set .overlay_consistent."""
  home = tmp_path / "home"
  home.mkdir()
  monkeypatch.setenv("HOME", str(home))
  monkeypatch.setenv("GIT_CONFIG_NOSYSTEM", "1")
  monkeypatch.delenv("GIT_LFS_SKIP_SMUDGE", raising=False)
  monkeypatch.delenv("GIT_CONFIG_PARAMETERS", raising=False)
  author = ["-c", "user.name=t", "-c", "user.email=t@t"]

  def git(cwd, *args):
    return subprocess.check_output(["git", *author, *updated.LFS_ON, *args], cwd=cwd, stderr=subprocess.STDOUT, text=True)

  store, origin, src, overlay = tmp_path / "lfsstore.git", tmp_path / "origin.git", tmp_path / "src", tmp_path / "overlay"
  git(tmp_path, "init", "-q", "--bare", str(store))
  git(tmp_path, "init", "-q", "--bare", "-b", "3devpnw", str(origin))
  git(tmp_path, "init", "-q", "-b", "3devpnw", str(src))
  git(src, "remote", "add", "origin", str(origin))
  lebowski_lfsconfig = f"[lfs]\n\turl = file://{store}\n\tfetchexclude = *big_driving_supercombo.onnx\n"

  def push(msg):
    git(src, "add", "-A")
    git(src, "commit", "-q", "-m", msg)
    git(src, "push", "-q", "origin", "3devpnw")
    git(src, "lfs", "push", "--all", "origin")

  (src / ".gitattributes").write_text(ATTRS)
  (src / ".lfsconfig").write_text(lebowski_lfsconfig)
  _write(src, MODEL, b"old lebowski " * 3000)
  _write(src, LIB, CONTENT[LIB])
  _write(src, BIG, CONTENT[BIG])
  push("installed")
  git(tmp_path, "clone", "-q", "-b", "3devpnw", str(origin), str(overlay))  # the installed tree
  assert (overlay / BIG).read_bytes() == _pointer(CONTENT[BIG])  # fetchexclude: a pointer on the device too

  (home / ".gitconfig").write_text(FILTER_CONFIGS[config])  # from here on: the device's git config
  finalized = tmp_path / "finalized"
  monkeypatch.setattr(updated, "OVERLAY_MERGED", str(overlay))
  monkeypatch.setattr(updated, "FINALIZED", str(finalized))
  monkeypatch.setattr(updated.os, "sync", lambda: None)
  monkeypatch.setattr(updated, "AGNOS", False)
  mocker.patch.object(updated.Updater, "target_branch", new_callable=mocker.PropertyMock, return_value="3devpnw")
  u = updated.Updater.__new__(updated.Updater)
  u.params = mocker.Mock()

  def update_and_check(model):
    if finalized.exists():
      shutil.rmtree(finalized)
    u.fetch_update()
    assert (finalized / ".overlay_consistent").exists()
    assert (finalized / MODEL).read_bytes() == model
    assert (finalized / LIB).read_bytes() == CONTENT[LIB]

  # (1) step 1 alone: the updater commits on the lebowski models
  _write(src, "openpilot/system/updated/updated.py", b"# new updater\n")
  push("updlfs2pnw")
  update_and_check(b"old lebowski " * 3000)
  assert (finalized / "openpilot/system/updated/updated.py").exists()
  assert (finalized / BIG).read_bytes() == _pointer(CONTENT[BIG])

  # (2) Scarab: new model, big model and its fetchexclude gone
  _write(src, MODEL, CONTENT[MODEL])
  os.remove(src / BIG)
  (src / ".lfsconfig").write_text(f"[lfs]\n\turl = file://{store}\n")
  push("scarab")
  update_and_check(CONTENT[MODEL])
  assert not (finalized / BIG).exists()

  # (3) OTA rollback (git revert of the Scarab commit): big pointer + fetchexclude are back
  git(src, "revert", "--no-edit", "HEAD")
  git(src, "push", "-q", "origin", "3devpnw")
  update_and_check(b"old lebowski " * 3000)
  assert (finalized / BIG).read_bytes() == _pointer(CONTENT[BIG])
