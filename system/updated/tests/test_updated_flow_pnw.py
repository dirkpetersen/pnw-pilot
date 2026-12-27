"""updater2pnw: the update flow with REAL git repos, for the pass without a new commit and for a lost link. The real main() loop, its
git commands and the real signals run against a "GitHub" in a folder. Faked: the overlay mount (a copy; needs sudo), git-lfs, the
submodules and the waiting. A reboot does what launch_chffrplus.sh does."""
import os
import shutil
import signal
import subprocess
from pathlib import Path

import pytest

from openpilot.common.params import Params
import openpilot.system.updated.updated as updated

GIT = ["git", "-c", "user.name=t", "-c", "user.email=t@t", "-c", "commit.gpgsign=false"]


updated_run = updated.run


class _StopLoop(BaseException):  # not an Exception: main() must not catch it
  pass


class Device:
  def __init__(self, mocker, root: Path):
    self.root, self.params, self.mounted = root, Params(), False
    self.lost, self.fetches, self.before_fetch = None, 0, None
    self.github, self.base, staging = root / "github", root / "openpilot", root / "safe_staging"
    self.init = self.base / ".overlay_init"
    for name, path in {"BASEDIR": self.base, "STAGING_ROOT": staging, "OVERLAY_UPPER": staging / "upper", "OVERLAY_METADATA": staging / "metadata",
                       "OVERLAY_MERGED": staging / "merged", "FINALIZED": staging / "finalized", "LOCK_FILE": root / "lock"}.items():
      mocker.patch.object(updated, name, str(path))
    mocker.patch.object(updated, "OVERLAY_INIT", self.init)
    mocker.patch.object(updated, "AGNOS", False)
    mocker.patch.object(updated.psutil, "Process")
    mocker.patch.object(updated.os, "sync")
    mocker.patch.object(updated, "repair_ownership")
    mocker.patch.object(updated, "system_time_valid", return_value=True)
    mocker.patch.object(updated, "get_build_metadata", return_value=mocker.Mock(tested_channel=False))
    mocker.patch.object(updated, "set_offroad_alert")
    mocker.patch.object(updated, "find_git_lfs", return_value="/usr/bin/git-lfs")
    mocker.patch.object(updated, "check_lfs_files", return_value=1)
    mocker.patch.object(updated.os.path, "ismount", side_effect=lambda p: self.mounted)
    mocker.patch.object(updated, "run", side_effect=self.run)
    mocker.patch.object(updated.WaitTimeHelper, "sleep", autospec=True, side_effect=self.sleep)
    self.git("init", "-q", "-b", "3devpnw", self.github, cwd=root)
    self.push("one")
    self.git("clone", "-q", self.github, self.base)

  def git(self, *cmd, cwd=None) -> str:
    return subprocess.check_output(["timeout", "120", *GIT, *cmd], cwd=cwd or self.github, encoding="utf8", stderr=subprocess.STDOUT,
                                   stdin=subprocess.DEVNULL, env={**os.environ, "GIT_TERMINAL_PROMPT": "0"}).strip()

  def push(self, name: str, branch="3devpnw") -> str:
    self.git("checkout", "-q", "-B", branch)
    (self.github / "common").mkdir(exist_ok=True)
    (self.github / "common/version.h").write_text(f'#define COMMA_VERSION "{name}"')
    self.git("add", "common")
    self.git("commit", "-q", "-m", name)
    return self.git("rev-parse", "HEAD")

  def real_run(self, cmd, cwd):
    try:
      return updated_run(["timeout", "120", *cmd], cwd)
    except subprocess.CalledProcessError as e:
      e.cmd = cmd   # main() looks at it
      raise

  def run(self, cmd, cwd=None):
    if cmd[0] == "sudo":
      if cmd[1] == "rm":
        shutil.rmtree(cmd[3], ignore_errors=True)
      elif cmd[1] in ("mount", "umount"):
        self.mounted = cmd[1] == "mount"
        if self.mounted:
          shutil.copytree(updated.BASEDIR, updated.OVERLAY_MERGED, symlinks=True, dirs_exist_ok=True)
      return ""
    if "lfs" in cmd or "submodule" in cmd:
      return ""
    if cmd[:2] == ["git", "fetch"] and self.before_fetch:
      self.before_fetch()
    self.fetches += cmd[:2] == ["git", "fetch"]
    if self.lost is None or cmd[:2] != ["git", self.lost]:
      return self.real_run(cmd, cwd)
    away = self.github.rename(self.root / "no_link")   # git itself fails, as without a link
    try:
      return self.real_run(cmd, cwd)
    finally:
      away.rename(self.github)

  def sleep(self, helper, t):
    """The waits of the loop. Here the test goes on: it checks the last pass and says what the next one is."""
    self.wait = t
    if self.todo is None:
      try:
        self.todo = next(self.test)
      except BaseException as e:   # the end, or a failed assert, which main() could catch
        self.end = e
        raise _StopLoop from e
    if self.todo.get("start") and not self.fresh:
      raise _StopLoop
    self.lost, self.fresh, self.fetches = self.todo.get("lost"), False, 0
    if (request := self.todo.get("request")) is not None:
      os.kill(os.getpid(), request)
      assert helper.ready_event.is_set()
    self.todo = None

  def play(self, test):
    self.test, self.todo, self.end = test(self), None, None
    while self.end is None:   # each turn is a new updater process
      self.fresh = True
      with pytest.raises(_StopLoop):
        updated.main()
    if not isinstance(self.end, StopIteration):
      raise self.end

  @property
  def head(self) -> str:
    return self.git("rev-parse", "HEAD", cwd=self.base)

  @property
  def offered(self) -> str | None:
    """The commit that the UI offers. It must be what the next boot installs, whole."""
    if not self.params.get_bool("UpdateAvailable"):
      return None
    assert self.staged is not None
    return self.staged

  @property
  def staged(self) -> str | None:
    """What launch_chffrplus.sh installs"""
    newer = subprocess.check_output(["find", self.base / ".git", "-newer", self.init]) if self.init.is_file() else b"x"
    if newer or not Path(updated.FINALIZED, ".overlay_consistent").is_file():
      return None
    assert self.git("status", "--porcelain", "--untracked-files=no", cwd=updated.FINALIZED) == ""
    return self.git("rev-parse", "HEAD", cwd=updated.FINALIZED)

  def reboot(self) -> str:
    if self.staged is not None:
      shutil.rmtree(self.base)
      shutil.move(updated.FINALIZED, self.base)
    self.mounted = False
    return self.head


@pytest.fixture
def device(mocker, tmp_path):
  handlers = {s: signal.getsignal(s) for s in (signal.SIGHUP, signal.SIGUSR1)}
  yield Device(mocker, tmp_path)
  for s, h in handlers.items():
    signal.signal(s, h)


HUP, CHECK = signal.SIGHUP, signal.SIGUSR1


@pytest.mark.parametrize("request_type", [None, HUP], ids=["timer", "SIGHUP"])
def test_from_a_new_commit_to_the_next_one(device, request_type):
  def test(d):
    yield {"request": request_type}
    assert d.offered is None and d.fetches == 0, "the first start after an install: up to date"
    two = d.push("two")
    yield {"request": CHECK}
    assert d.offered is None and d.fetches == 0 and d.params.get_bool("UpdaterFetchAvailable"), "only a check"
    yield {"request": request_type}
    assert d.offered == two and d.fetches == 1
    yield {"request": request_type}
    assert d.offered == two and d.fetches == 0, "staged already"
    three = d.push("three")
    yield {"request": request_type}
    assert d.offered == three and d.fetches == 1, "a newer one replaces it"
    assert d.reboot() == three
    for start in (True, False):
      yield {"request": request_type, "start": start}
      assert d.offered is None and d.fetches == 0 and not d.params.get_bool("UpdaterFetchAvailable")
      assert d.params.get("UpdateFailedCount") == 0
  device.play(test)


@pytest.mark.parametrize("lost", ["ls-remote", "fetch"])
def test_a_lost_link_keeps_the_right_staged_update(device, lost):
  def test(d):
    two = d.push("two")
    yield {}
    for n in range(1, 9):
      yield {"request": HUP, "lost": lost}
      assert d.offered == two and d.fetches == 0 and d.params.get("UpdateFailedCount") == (n if lost == "ls-remote" else 0)
    three = d.push("three")
    yield {}
    assert d.offered == three and d.params.get("UpdateFailedCount") == 0
  device.play(test)


def test_a_newer_commit_that_cannot_be_fetched(device):
  def test(d):
    d.push("two")
    yield {}
    three = d.push("three")
    yield {"lost": "ls-remote"}
    assert d.offered is not None, "not known yet"
    for failed in (2, 3):
      yield {"lost": "fetch"}
      assert d.offered is None and d.staged is None and d.params.get("UpdateFailedCount") == failed
    yield {}
    assert d.offered == three
  device.play(test)


def test_a_lost_link_with_nothing_staged(device):
  def test(d):
    one, two = d.head, d.push("two")
    yield {"lost": "fetch"}
    assert d.offered is None and d.staged is None and d.params.get("UpdateFailedCount") == 1
    yield {}
    assert d.offered == two and d.head == one
  device.play(test)


LEFT = [{"request": HUP}, {"request": CHECK}, {}, {"request": HUP, "lost": "fetch"}, {"request": CHECK, "lost": "ls-remote"}]


@pytest.mark.parametrize("first", LEFT, ids=str)
@pytest.mark.parametrize("staged", [False, True])
def test_a_branch_switch(device, staged, first):
  """The pass after the switch, also without a link: the next boot may not install the branch that the driver left"""
  def test(d):
    two, other = d.push("two"), d.push("other", "3testpnw")
    if staged:
      yield {}
      assert d.offered == two
    d.params.put("UpdaterTargetBranch", "3testpnw")
    yield first
    assert d.staged in (None, other) and d.offered == d.staged
    yield {"request": HUP}
    assert d.offered == other
    yield {}
    assert d.offered == other and d.fetches == 0
    d.params.put("UpdaterTargetBranch", "3devpnw")
    yield {"request": HUP}
    assert d.offered == two and d.fetches == 1, "and back before the reboot"
  device.play(test)


def test_a_branch_switch_on_the_same_commit(device):
  def test(d):
    d.git("branch", "3testpnw")
    d.params.put("UpdaterTargetBranch", "3testpnw")
    yield {}
    assert d.offered == d.head and d.fetches == 1
    d.reboot()
    assert d.git("rev-parse", "--abbrev-ref", "HEAD", cwd=d.base) == "3testpnw"
    yield {"start": True}
    assert d.offered is None and d.fetches == 0
  device.play(test)


@pytest.mark.parametrize("failed_before", [0, 4])
@pytest.mark.parametrize("request_type", [None, HUP, CHECK])
def test_a_commit_that_the_branch_took_back_is_not_installed(device, request_type, failed_before):
  """Neon, scenario A: with failed fetches of a newer commit before it"""
  def test(d):
    one = d.head
    d.push("two")
    yield {}
    if failed_before:
      d.push("three")
    for _ in range(failed_before):
      yield {"lost": "fetch"}
    d.git("reset", "-q", "--hard", one)
    yield {"request": request_type}
    assert d.offered is None and d.staged is None and d.fetches == 0 and not d.params.get_bool("UpdaterFetchAvailable")
    assert d.reboot() == one
  device.play(test)


@pytest.mark.parametrize("request_type", [HUP, CHECK])
def test_a_branch_that_the_driver_tried_and_left_is_not_installed(device, request_type):
  """Neon, scenario B: 3testpnw is staged, its next commit fails to come, and the driver goes back to the installed branch"""
  def test(d):
    one, _ = d.head, d.push("two", "3testpnw")
    d.params.put("UpdaterTargetBranch", "3testpnw")
    yield {}
    assert d.offered is not None
    d.push("three", "3testpnw")
    for _ in range(4):
      yield {"lost": "fetch"}
    d.params.put("UpdaterTargetBranch", "3devpnw")
    yield {"request": request_type}
    assert d.offered is None and d.staged is None and d.fetches == 0
    assert d.reboot() == one
  device.play(test)


@pytest.mark.parametrize("seen", [False, True])
def test_the_branch_goes_back_to_the_staged_commit(device, seen):
  """Neon, finding 2: a staged update that is the target again stays, if no pass saw the commit in between"""
  def test(d):
    two = d.push("two")
    yield {}
    d.push("three")
    yield {"lost": "fetch" if seen else "ls-remote"}
    d.git("reset", "-q", "--hard", two)
    yield {"lost": "fetch"}
    assert d.staged == (None if seen else two)
    yield {}
    assert d.offered == two and d.fetches == seen
  device.play(test)


def test_a_new_updater_process_stages_again_without_a_reboot(device):
  def test(d):
    two = d.push("two")
    yield {}
    yield {"start": True}
    assert d.offered == two and d.fetches == 1, "its start withdraws the staged update"
  device.play(test)


def test_a_broken_finalized_tree_heals(device):
  def test(d):
    two = d.push("two")
    yield {}
    shutil.rmtree(Path(updated.FINALIZED, ".git"))
    Path(updated.FINALIZED, ".git").write_text("broken")
    yield {}
    yield {}
    assert d.offered == two and d.reboot() == two
  device.play(test)


def lock(git, sha):
  (git / "refs/remotes/origin").mkdir(parents=True, exist_ok=True)
  (git / "refs/remotes/origin/3devpnw.lock").touch()


def no_objects(git, sha):   # the staged commit in the overlay, and what `git fetch` compares
  for f in (git / "objects").rglob("*"):
    if f.is_file():
      f.chmod(0o644)
      f.write_bytes(b"")


def fetch_head(git, sha):
  (git / "FETCH_HEAD").unlink(missing_ok=True)
  (git / "FETCH_HEAD").mkdir()


DAMAGE = {"lock": lock, "objects": no_objects, "FETCH_HEAD": fetch_head, "config lock": lambda git, sha: (git / "config.lock").touch(),
          "config broken": lambda git, sha: (git / "config").write_text("[remote"), "config empty": lambda git, sha: (git / "config").write_text(""),
          "url empty": lambda git, sha: (git / "config").write_text('[remote "origin"]\n\turl =\n'),
          "url damaged": lambda git, sha: (git / "config").write_text('[remote "origin"]\n\turl = /nowhere\n'),
          "url twice": lambda git, sha: (git / "config").write_text((git / "config").read_text().replace("\turl =", "\turl = /nowhere\n\turl =")),
          "branch remote": lambda git, sha: (git / "config").write_text((git / "config").read_text() + '[branch "3devpnw"]\n\tremote = nowhere\n'),
          "HEAD": lambda git, sha: (git / "HEAD").write_text("")}


@pytest.mark.parametrize("newer", [False, True], ids=["then a new commit", "at a new commit"])
@pytest.mark.parametrize("damage", DAMAGE.values(), ids=DAMAGE)
def test_a_damaged_overlay_heals_without_a_reboot(device, damage, newer):
  def test(d):
    target = d.push("two")
    yield {}
    assert d.offered == target
    if newer:
      target = d.push("three")
    damage(Path(updated.OVERLAY_MERGED, ".git"), target)
    if not newer:
      yield {}
      target = d.push("three")
    yield {}
    yield {}   # the first one can fail, and the second one starts with a new overlay
    assert d.offered == target and d.params.get("UpdateFailedCount") == 0
    assert d.reboot() == target
  device.play(test)


@pytest.mark.parametrize("next_pass", [{}, {"lost": "fetch"}, {"request": CHECK}], ids=str)
def test_the_branch_goes_back_to_a_commit_between_installed_and_staged(device, next_pass):
  def test(d):
    two, _ = d.push("two"), d.push("three")
    yield {}
    d.git("reset", "-q", "--hard", two)
    yield next_pass
    assert d.offered == d.staged == (None if next_pass else two)
    yield {}
    assert d.offered == two
  device.play(test)


@pytest.mark.parametrize("damage", ["url empty", "url damaged", "config empty", "config lock"])
def test_a_damaged_overlay_never_asks_for_internet(device, damage):
  """Offroad_ConnectivityNeeded blocks onroad"""
  def test(d):
    yield {}
    d.params.put("UptimeOnroad", 100 * 3600.0)
    d.params.put("RouteCount", 200)
    DAMAGE[damage](Path(updated.OVERLAY_MERGED, ".git"), None)
    updated.run.reset_mock()
    updated.set_offroad_alert.reset_mock()
    yield {}
    assert d.params.get("UpdateFailedCount") == 1
    assert not any(c.args[0][:2] == ["git", "ls-remote"] for c in updated.run.call_args_list)
    assert not [c for c in updated.set_offroad_alert.call_args_list if c.args[1]]
  device.play(test)


def test_a_staged_tree_that_is_installed_already_is_withdrawn(device):
  """The branch goes back between `git ls-remote` and `git fetch`"""
  def test(d):
    one = d.head
    d.push("two")
    d.before_fetch = lambda: d.git("reset", "-q", "--hard", one)
    yield {}
    assert d.staged == one
    for _ in range(2):
      yield {}
      assert d.offered is None and d.staged is None and d.fetches == 0
  device.play(test)


def test_the_installed_tree_still_gets_its_agnos(device, mocker):
  """An offline first boot after an AGNOS bump: the updater flashes it later, without a new commit and without a copy of the tree"""
  from openpilot.system.hardware.tici import agnos
  mocker.patch.object(updated, "AGNOS", True)
  mocker.patch.object(updated.HARDWARE, "get_os_version", return_value="1")
  mocker.patch.object(agnos, "get_target_slot_number", return_value=1)
  flash = mocker.patch.object(agnos, "flash_agnos_update", side_effect=Exception("Maximum retries exceeded"))
  finalize, states = mocker.spy(updated, "finalize_update"), []
  def test(d):
    d.params.put_bool("IsOffroad", True)
    (d.base / "launch_env.sh").write_text("export AGNOS_VERSION=2")
    for failed in (1, 2, 3):
      yield {}
      assert flash.call_count == failed == d.params.get("UpdateFailedCount") and d.wait == 300 * 2**(failed - 1)
      assert [c.args[1] for c in updated.set_offroad_alert.call_args_list if c.args[0] == "Offroad_NeosUpdate"] == [True, False] * failed
    events = mocker.spy(updated.cloudlog, "event")
    flash.side_effect = lambda *args: states.append(d.params.get("UpdaterState"))
    d.params.put_bool("IsOffroad", False)
    yield {}
    assert flash.call_count == 3 and d.params.get("UpdateFailedCount") == 0, "not in a drive"
    d.params.put_bool("GearPark", True)   # parked and charging
    yield {}
    assert states == ["downloading..."]
    assert {"version", "metered", "network_type"} == set(events.call_args_list[-1].kwargs)
    assert flash.call_count == 4 and d.params.get("UpdateFailedCount") == 0
    assert flash.call_args.args[0].startswith(updated.BASEDIR)
    updated.HARDWARE.get_os_version.return_value = "2"
    yield {}
    assert flash.call_count == 4 and finalize.call_count == 0 and d.fetches == 0 and d.staged is None
  device.play(test)
