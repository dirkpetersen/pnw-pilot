"""port0113: tools/lfs.sh is git-lfs with the server of .lfsconfig. The openpilot installer runs it once on a fresh install,
on a device whose git config has no LFS filter."""
import hashlib
import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[4]
SCRIPT = REPO_ROOT / "tools/lfs.sh"
MAX_UPDATE_FILE = 100_000_000
DATA = b"a real sound " * 500


def _pointer(data: bytes) -> str:
  return f"version https://git-lfs.github.com/spec/v1\noid sha256:{hashlib.sha256(data).hexdigest()}\nsize {len(data)}\n"


@pytest.fixture
def fresh_clone(tmp_path, monkeypatch):
  """A checkout as the installer leaves it: an LFS pointer, no filter in any git config, the object only on the server."""
  if shutil.which("git-lfs") is None:
    pytest.skip("git-lfs is not installed on this machine")
  monkeypatch.setenv("HOME", str(tmp_path))
  monkeypatch.setenv("GIT_CONFIG_NOSYSTEM", "1")

  store, repo = tmp_path / "store.git", tmp_path / "repo"
  oid = hashlib.sha256(DATA).hexdigest()
  obj = store / "lfs/objects" / oid[:2] / oid[2:4] / oid
  subprocess.check_call(["git", "init", "-q", "--bare", str(store)])
  obj.parent.mkdir(parents=True)
  obj.write_bytes(DATA)

  subprocess.check_call(["git", "init", "-q", str(repo)])
  (repo / "tools").mkdir()
  shutil.copy2(SCRIPT, repo / "tools/lfs.sh")
  (repo / ".gitattributes").write_text("*.wav filter=lfs diff=lfs merge=lfs -text\n")
  (repo / ".lfsconfig").write_text(f"[lfs]\n\turl = file://{store}\n")
  (repo / "a.wav").write_text(_pointer(DATA))
  subprocess.check_call(["git", "add", "."], cwd=repo)
  subprocess.check_call(["git", "-c", "user.name=t", "-c", "user.email=t@t", "commit", "-q", "-m", "x"], cwd=repo)
  subprocess.check_call(["git", "remote", "add", "origin", str(store)], cwd=repo)
  return repo


def test_pull_writes_the_real_file(fresh_clone):
  subprocess.check_call([fresh_clone / "tools/lfs.sh", "pull"], cwd="/")
  assert (fresh_clone / "a.wav").read_bytes() == DATA


def test_no_git_lfs_fails_loudly(fresh_clone, tmp_path):
  tools = tmp_path / "bin"
  tools.mkdir()
  for name in ("bash", "dirname", "git"):
    os.symlink(shutil.which(name), tools / name)
  r = subprocess.run([shutil.which("bash"), str(fresh_clone / "tools/lfs.sh"), "pull"], env={"PATH": str(tools)}, capture_output=True, text=True)
  assert r.returncode == 1 and "git-lfs not found" in r.stderr


def test_no_lfs_file_is_too_big_for_an_update():
  """A 765 MB model in the tree means that every device downloads 765 MB, on LTE too."""
  ls = subprocess.run(["git", "ls-files", "-s", "-z", ":(attr:filter=lfs)"], cwd=REPO_ROOT, capture_output=True, text=True)
  if ls.returncode != 0:
    pytest.skip("not a git checkout")
  shas = {f: meta.split()[1] for meta, f in (line.split("\t", 1) for line in ls.stdout.split("\0") if line)}
  assert len(shas) > 100  # the check sees the tree
  blobs = subprocess.run(["git", "cat-file", "--batch"], cwd=REPO_ROOT, input="".join(f"{s}\n" for s in shas.values()).encode(),
                         capture_output=True, check=True).stdout
  sizes = [int(s) for s in re.findall(rb"oid sha256:[0-9a-f]{64}\nsize (\d+)", blobs)]
  assert len(sizes) > 100
  assert max(sizes) < MAX_UPDATE_FILE
