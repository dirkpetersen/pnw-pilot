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

STOCK_PATH = "/usr/comma/modem.py"
WRAPPER_PATH = os.path.realpath(__file__)
DROPIN_PATH = "/run/systemd/system/modem.service.d/pnw-lte-only.conf"
MARKER_PATH = "/data/pnw/MODEM_DROPIN_FAILED"
REGISTERED = ("home", "roaming")
REQUIRED = ("_atv", "_parse_reg", "_publish_state", "_searching_idle", "_is_roaming_allowed", "_do_searching")


def say(msg: str) -> None:
  # not logging: a root-logger call before stock main() would configure logging first and could drop its INFO lines
  print(f"modem_pnw: {msg}", file=sys.stderr, flush=True)


def load_stock(path: str = STOCK_PATH):
  spec = importlib.util.spec_from_file_location("agnos_modem", path)
  mod = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(mod)
  return mod


def make_do_searching(State):
  def _do_searching(self):
    new_roaming = self._is_roaming_allowed()
    if new_roaming != self._roaming_allowed:
      logging.info(f"roaming changed: {self._roaming_allowed} -> {new_roaming}")
      self._roaming_allowed = new_roaming

    def reg(cmd, pfx):  # None = no AT answer (port busy, modem gone): not a registration result
      v = self._atv(cmd, pfx)
      return self._parse_reg(v) if v else None

    creg = reg("AT+CREG?", "+CREG:")
    if creg is None:
      return self._searching_idle()
    greg = reg("AT+CGREG?", "+CGREG:")
    ereg = None if greg in REGISTERED else reg("AT+CEREG?", "+CEREG:")
    if greg is None and ereg is None:
      return self._searching_idle()  # keep the published registration
    ps = greg if greg in REGISTERED else ereg if ereg in REGISTERED else None
    logging.debug(f"creg={creg} cgreg={greg} cereg={ereg} roaming_allowed={self._roaming_allowed}")

    if "roaming" in (creg, ps) and not self._roaming_allowed:
      self._publish_state(registration="roaming")
      return State.SEARCHING

    if ps is not None:
      if creg not in REGISTERED:
        logging.warning(f"modem_pnw: CS registration {creg}, packet domain {ps}: dialing on packet-domain registration")
      self._publish_state(registration=ps)
      return State.CONNECTING

    # not registered for data: publish the most telling real answer (LTE first)
    answers = [r for r in (ereg, greg, creg) if r is not None]
    shown = next((r for r in answers if r != "unknown"), answers[0])
    if shown != self.S.get("registration"):
      self._publish_state(registration=shown)
    return self._searching_idle()
  return _do_searching


def patch(mod) -> bool:
  """Swap in the packet-domain _do_searching. False (said loudly) if modem.py is not the shape we know."""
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
  if problems:
    say(f"ERROR {STOCK_PATH} changed ({'; '.join(problems)}), running STOCK modem.py: LTE-only networks may not connect")
    return False
  cls._do_searching = make_do_searching(State)
  say("patched _do_searching, packet-domain registration (CGREG/CEREG) is enough to dial")
  return True


# --- install (launch_chffrplus.sh, every boot) ---------------------------------------------------------------

def _run(cmd: list[str], stdin: str | None = None, timeout: float = 10) -> subprocess.CompletedProcess:
  return subprocess.run(cmd, input=stdin, capture_output=True, text=True, timeout=timeout)


def _cmdline(pid: str) -> bytes:
  with open(f"/proc/{pid}/cmdline", "rb") as f:
    return f.read()


def check_active(wrapper: str) -> str | None:
  """None when modem.service will run (or runs) the wrapper, else why not."""
  r = _run(["systemctl", "show", "modem", "-p", "ExecStart", "-p", "ActiveState", "-p", "ExecMainPID"])
  if r.returncode != 0:
    return f"systemctl show rc={r.returncode}: {r.stderr.strip()}"
  props = dict(line.split("=", 1) for line in r.stdout.splitlines() if "=" in line)
  if wrapper not in props.get("ExecStart", ""):
    return f"ExecStart does not name {wrapper}: {props.get('ExecStart', '')!r}"
  pid = props.get("ExecMainPID", "0")
  if props.get("ActiveState") == "active" and pid not in ("", "0"):
    if wrapper.encode() not in _cmdline(pid):
      return f"modem.service runs, but pid {pid} is not {wrapper} (restart did not happen)"
  return None  # an inactive (LTE guard parked) service runs the wrapper at its next start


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
            return fail(f"{' '.join(cmd)} rc={r.returncode}: {r.stderr.strip()}")
      # try-restart: a modem.service the LTE throttle guard parked (stopped) stays stopped
      for cmd in (["sudo", "systemctl", "daemon-reload"], ["sudo", "systemctl", "try-restart", "modem.service"]):
        r = _run(cmd, timeout=20)
        if r.returncode != 0:
          return fail(f"{' '.join(cmd)} rc={r.returncode}: {r.stderr.strip()}")
      why = check_active(wrapper)
      if why:
        return fail(why)
      print(f"modem_pnw: installed {dropin}, modem.service runs {wrapper} (restarted if it was running)")
    if os.path.exists(marker):
      os.remove(marker)
  except (OSError, subprocess.SubprocessError) as e:
    return fail(repr(e))
  return True


def main():
  if sys.argv[1:] == ["--install"]:
    sys.exit(0 if install() else 1)
  mod = load_stock(STOCK_PATH)  # no fallback possible if stock modem.py itself does not load: let systemd log it
  patch(mod)
  mod.main()


if __name__ == "__main__":
  main()
