#!/usr/bin/env python3
"""agnos20pnw: run AGNOS 20's own modem daemon (/usr/comma/modem.py), but let it dial on packet-domain registration.

Stock modem.py goes from SEARCHING to CONNECTING only when AT+CREG? (circuit-switched) AND AT+CGREG? are both
home/roaming. An LTE-only carrier has no CS domain: +CREG says "denied" forever while +CGREG/+CEREG say "home",
so stock never dials (US Mobile on Verizon, 2026-12-20). Here the data registration (CGREG, else CEREG) decides,
and it is also what goes to /dev/shm/modem "registration". Everything else is the stock code.

If modem.py no longer has the structure this patch expects, it says so and runs stock modem.py unchanged.

Two modes, both stdlib only (they run under the system /usr/bin/python3, not the openpilot venv):
  modem_pnw.py            modem.service runs this (through the /run drop-in) instead of /usr/comma/modem.py
  modem_pnw.py --install  launch_chffrplus.sh runs this at every boot, before manager: writes the drop-in
docs/pnw/AGNOS20-PORT.md section 10."""
import importlib.util
import inspect
import logging
import os
import subprocess
import sys
import time

STOCK_PATH = "/usr/comma/modem.py"
WRAPPER_PATH = os.path.realpath(__file__)
DROPIN_PATH = "/run/systemd/system/modem.service.d/pnw-lte-only.conf"
MARKER_PATH = "/data/pnw/MODEM_DROPIN_FAILED"
SETTLE_S = 2.0  # after a restart, before the check
STEP_S = 20.0   # one sudo/systemctl call
WAIT_S = 30.0   # after a timed-out systemctl call, how long modem.service may take to settle
REGISTERED = ("home", "roaming")
REQUIRED = ("_atv", "_parse_reg", "_publish_state", "_searching_idle", "_is_roaming_allowed", "_do_searching")


def say(msg: str) -> None:
  # not logging: a root-logger call before stock main() would configure logging first and could drop its INFO lines
  print(f"modem_pnw: {msg}", file=sys.stderr, flush=True)


def load_stock(path: str = STOCK_PATH):
  # as `python3 /usr/comma/modem.py` would: its directory on sys.path (sibling imports), the module in sys.modules
  d = os.path.dirname(os.path.abspath(path))
  if d not in sys.path:
    sys.path.insert(0, d)
  spec = importlib.util.spec_from_file_location("agnos_modem", path)
  mod = importlib.util.module_from_spec(spec)
  sys.modules[spec.name] = mod
  spec.loader.exec_module(mod)
  return mod


def make_do_searching(State, stock_do_searching):
  def _do_searching(self):
    new_roaming = self._is_roaming_allowed()
    if new_roaming != self._roaming_allowed:
      logging.info(f"roaming changed: {self._roaming_allowed} -> {new_roaming}")  # noqa: LOG015 (the root logger is that of modem.py)
      self._roaming_allowed = new_roaming

    def reg(cmd, pfx):  # None = no AT answer (port busy, modem gone): not a registration result
      v = self._atv(cmd, pfx)
      return self._parse_reg(v) if v else None

    creg = reg("AT+CREG?", "+CREG:")
    if creg is None:
      return self._searching_idle()
    if creg in REGISTERED:
      return stock_do_searching(self)  # CS registered: exactly stock (dial rule, roaming veto, published value)
    # CS not registered (LTE-only carrier): the packet domain decides
    greg = reg("AT+CGREG?", "+CGREG:")
    ereg = None if greg in REGISTERED else reg("AT+CEREG?", "+CEREG:")
    ps = greg if greg in REGISTERED else ereg if ereg in REGISTERED else None
    logging.debug(f"creg={creg} cgreg={greg} cereg={ereg} roaming_allowed={self._roaming_allowed}")  # noqa: LOG015 (the root logger is that of modem.py)

    if ps is None:
      if greg is None or ereg is None:
        return self._searching_idle()  # a PS query got no answer: keep the published registration
      # not registered for data: publish the most telling real answer (LTE first)
      shown = next((r for r in (ereg, greg, creg) if r != "unknown"), "unknown")
      if shown != self.S.get("registration"):
        self._publish_state(registration=shown)
      return self._searching_idle()

    if ps == "roaming" and not self._roaming_allowed:
      self._publish_state(registration="roaming")
      return self._searching_idle()

    logging.warning(f"modem_pnw: CS registration {creg}, packet domain {ps}: dialing on packet-domain registration")  # noqa: LOG015 (the root logger is that of modem.py)
    self._publish_state(registration=ps)
    return State.CONNECTING
  return _do_searching


def stock_problems(mod) -> list[str]:
  """What in modem.py is not the shape the patch expects; [] = patchable."""
  try:
    cls, State = mod.Modem, mod.State
    problems = [f"no {n}" for n in ("SEARCHING", "CONNECTING") if not hasattr(State, n)]
    problems += [] if callable(getattr(mod, "main", None)) else ["no main()"]
    problems += [f"no Modem.{n}()" for n in REQUIRED if not callable(getattr(cls, n, None))]
    probe = cls()  # only sets attributes in 20.8 (no I/O); the replacement uses these two
    problems += [] if isinstance(getattr(probe, "S", None), dict) else ["Modem().S is not a dict"]
    problems += [] if hasattr(probe, "_roaming_allowed") else ["no Modem()._roaming_allowed"]
    if not problems:
      src = inspect.getsource(cls._do_searching)
      problems += [f"_do_searching has no {q} query" for q in ('"AT+CREG?"', '"AT+CGREG?"') if q not in src]
  except Exception as e:  # any surprise means "unknown modem.py": run stock, never crash-loop the modem
    problems = [repr(e)]
  return problems


def patch(mod) -> bool:
  """Swap in the packet-domain _do_searching. False (said loudly) if modem.py is not the shape we know."""
  problems = stock_problems(mod)
  if problems:
    say(f"ERROR {STOCK_PATH} changed ({'; '.join(problems)}), running STOCK modem.py: LTE-only networks may not connect")
    return False
  mod.Modem._do_searching = make_do_searching(mod.State, mod.Modem._do_searching)
  say("patched _do_searching: with CS not registered, packet-domain registration (CGREG/CEREG) is enough to dial")
  return True


# --- install (launch_chffrplus.sh, every boot) ---------------------------------------------------------------

def _run(cmd: list[str], stdin: str | None = None, timeout: float = 10) -> subprocess.CompletedProcess:
  return subprocess.run(cmd, input=stdin, capture_output=True, text=True, timeout=timeout)


def _cmdline(pid: str) -> bytes:
  try:
    with open(f"/proc/{pid}/cmdline", "rb") as f:
      return f.read()
  except OSError:
    return b""  # the process is gone: check_active() reports it as not the wrapper, the retry runs


def check_active(wrapper: str, allow_parked: bool = True) -> str | None:
  """None when modem.service runs the wrapper, or (allow_parked) is cleanly stopped (parked by the LTE guard) with the
  wrapper loaded. Anything else (failed, auto-restart, deactivating, active without a main PID) is a reason string.
  After an explicit `systemctl restart` stopped is not OK: restart always starts the unit."""
  # sudo: talks to PID 1 directly, no D-Bus (may not be up yet this early in boot)
  r = _run(["sudo", "systemctl", "show", "modem", "-p", "ExecStart", "-p", "ActiveState", "-p", "SubState",
            "-p", "Result", "-p", "ExecMainPID"])
  if r.returncode != 0:
    return f"systemctl show rc={r.returncode}: {r.stderr.strip()}"
  props = dict(line.split("=", 1) for line in r.stdout.splitlines() if "=" in line)
  if wrapper not in props.get("ExecStart", ""):
    return f"ExecStart does not name {wrapper}: {props.get('ExecStart', '')!r}"
  state = (props.get("ActiveState"), props.get("SubState"), props.get("Result"))
  pid = props.get("ExecMainPID", "0")
  if state[:2] == ("active", "running") and pid not in ("", "0"):
    if wrapper.encode() in _cmdline(pid):
      return None
    return f"modem.service runs, but pid {pid} is not {wrapper} (restart did not happen)"
  if state == ("inactive", "dead", "success") and allow_parked:
    return None  # stopped cleanly: its next start runs the wrapper
  return f"modem.service is {'/'.join(str(x) for x in state)} pid={pid}, not running the wrapper"


def install(stock: str = STOCK_PATH, dropin: str = DROPIN_PATH, wrapper: str = WRAPPER_PATH,
            marker: str = MARKER_PATH) -> bool:
  if not os.path.isfile(stock):
    print(f"modem_pnw: no {stock} (not AGNOS 20), no drop-in")
    return True

  def fail(reason: str) -> bool:
    print(f"!! modem_pnw --install FAILED: {reason}. LTE-only SIMs will not connect. Marker: {marker}", flush=True)
    try:
      os.makedirs(os.path.dirname(marker), exist_ok=True)
      with open(marker, "w") as f:
        f.write(reason + "\n")
    except OSError as e:
      print(f"!! modem_pnw: cannot write {marker}: {e!r}", flush=True)
    return False

  if not os.path.isfile(wrapper):
    return fail(f"wrapper {wrapper} missing, drop-in not written")
  def rollback() -> str:
    """Back to stock modem.py: remove the drop-in, reload, start stock. Returns what happened.
    restart (not try-restart): a failed or crash-looping wrapper must not leave the modem down. reset-failed first,
    so a hit start limit does not refuse the start. This runs before manager, so no LTE guard park is undone."""
    try:
      for cmd in (["sudo", "rm", "-f", dropin], ["sudo", "systemctl", "daemon-reload"],
                  ["sudo", "systemctl", "reset-failed", "modem.service"], ["sudo", "systemctl", "restart", "modem.service"]):
        r = _run(cmd, timeout=STEP_S)
        if r.returncode != 0:
          return f"; ROLLBACK FAILED at {' '.join(cmd)} rc={r.returncode}: {r.stderr.strip()}"
    except (OSError, subprocess.SubprocessError) as e:
      return f"; ROLLBACK FAILED: {e!r}"
    return "; drop-in removed, modem.service back on stock modem.py"

  def fail_back(reason: str) -> bool:
    """Every failure once the drop-in may be in place: back to stock first, then report."""
    return fail(reason + (rollback() if os.path.exists(dropin) else ""))

  def run_then_check(cmds: list[list[str]], allow_parked: bool) -> str | None:
    """Run the systemctl steps, then check_active(). None = modem.service runs (or will run) the wrapper.
    A step that times out is not a failure yet: systemd may still finish the job. A timed-out prerequisite
    (daemon-reload, reset-failed) goes on to the next step; a timed-out restart waits for the check."""
    for i, cmd in enumerate(cmds):
      try:
        r = _run(cmd, timeout=STEP_S)
      except subprocess.TimeoutExpired:
        if i < len(cmds) - 1:
          print(f"modem_pnw: {' '.join(cmd)} timed out after {STEP_S:.0f} s, going on with the next step", flush=True)
          continue
        print(f"modem_pnw: {' '.join(cmd)} timed out after {STEP_S:.0f} s, waiting up to {WAIT_S:.0f} s for modem.service",
              flush=True)
        deadline = time.monotonic() + WAIT_S
        while (why := check_active(wrapper, allow_parked)) is not None and time.monotonic() < deadline:
          time.sleep(1)
        if why is not None:
          return f"{' '.join(cmd)} timed out, then: {why}"
        break  # it came up: settle and check again below, like the normal path
      if r.returncode != 0:
        return f"{' '.join(cmd)} rc={r.returncode}: {r.stderr.strip()}"
    time.sleep(SETTLE_S)  # a wrapper that dies at start shows as auto-restart/failed only after a moment
    return check_active(wrapper, allow_parked)

  try:  # dry run: if the wrapper would not patch this modem.py, run stock unwrapped (no wrapper risk at all)
    problems = stock_problems(load_stock(stock))
  except Exception as e:
    problems = [f"cannot load {stock}: {e!r}"]
  if problems:
    return fail_back(f"stock modem.py not patchable ({'; '.join(problems)}), drop-in not installed, stock runs")
  content = f"# agnos20pnw: written by {wrapper} --install at boot\n[Service]\nExecStart=\nExecStart=/usr/bin/python3 -u {wrapper}\n"
  try:
    try:
      with open(dropin) as f:
        current = f.read()
    except FileNotFoundError:
      current = None
    if current == content and check_active(wrapper) is None:
      print(f"modem_pnw: {dropin} already current and active")
    else:
      if current != content:
        tmp = dropin + ".tmp"
        for cmd, stdin in ((["sudo", "mkdir", "-p", os.path.dirname(dropin)], None), (["sudo", "tee", tmp], content),
                           (["sudo", "mv", "-f", tmp, dropin], None)):
          r = _run(cmd, stdin)
          if r.returncode != 0:
            return fail_back(f"{' '.join(cmd)} rc={r.returncode}: {r.stderr.strip()}")
      # try-restart: a modem.service the LTE throttle guard parked (stopped) stays stopped
      why = run_then_check([["sudo", "systemctl", "daemon-reload"], ["sudo", "systemctl", "try-restart", "modem.service"]],
                           allow_parked=True)
      if why:
        print(f"modem_pnw: {why}; restarting modem.service once more", flush=True)
        # reset-failed: a crash-looping wrapper hits the start limit fast, and then a plain restart is refused
        why = run_then_check([["sudo", "systemctl", "reset-failed", "modem.service"], ["sudo", "systemctl", "restart", "modem.service"]],
                             allow_parked=False)
      if why:
        return fail_back(why)
      print(f"modem_pnw: installed {dropin}, modem.service runs {wrapper} (restarted if it was running)")
    if os.path.exists(marker):
      os.remove(marker)
  except (OSError, subprocess.SubprocessError) as e:
    return fail_back(repr(e))
  return True


def main():
  if sys.argv[1:] == ["--install"]:
    sys.exit(0 if install() else 1)
  mod = load_stock(STOCK_PATH)  # no fallback possible if stock modem.py itself does not load: let systemd log it
  patch(mod)
  mod.main()


if __name__ == "__main__":
  main()
