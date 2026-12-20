#!/usr/bin/env python3
"""agnos20pnw: run AGNOS 20's own modem daemon (/usr/comma/modem.py), but let it dial on packet-domain registration.

Stock modem.py goes from SEARCHING to CONNECTING only when AT+CREG? (circuit-switched) AND AT+CGREG? are both
home/roaming. An LTE-only carrier has no CS domain: +CREG says "denied" forever while +CGREG/+CEREG say "home",
so stock never dials (US Mobile on Verizon, 2026-12-20). Here the data registration (CGREG, else CEREG) decides,
and it is also what goes to /dev/shm/modem "registration". Everything else is the stock code.

If modem.py no longer has the structure this patch expects, it logs an error and runs stock modem.py unchanged.
Run by modem.service through a /run drop-in that hardware.py writes at boot. Stdlib only: this runs under the
system /usr/bin/python3, not the openpilot venv."""
import importlib.util
import inspect
import logging

STOCK_PATH = "/usr/comma/modem.py"
REGISTERED = ("home", "roaming")
REQUIRED = ("_atv", "_parse_reg", "_publish_state", "_searching_idle", "_is_roaming_allowed", "_do_searching")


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

    v = self._atv("AT+CREG?", "+CREG:")
    if not v:  # no AT answer (port busy, modem gone): not a registration result
      return self._searching_idle()

    reg = self._parse_reg(v)
    ps = self._parse_reg(self._atv("AT+CGREG?", "+CGREG:") or "")
    if ps not in REGISTERED:
      ereg = self._parse_reg(self._atv("AT+CEREG?", "+CEREG:") or "")
      if ereg in REGISTERED:
        ps = ereg
    logging.debug(f"creg={reg} ps={ps} roaming_allowed={self._roaming_allowed}")

    if "roaming" in (reg, ps) and not self._roaming_allowed:
      self._publish_state(registration="roaming")
      return State.SEARCHING

    if ps in REGISTERED:
      if reg not in REGISTERED:
        logging.warning(f"modem_pnw: CS registration {reg}, packet domain {ps}: dialing on packet-domain registration")
      self._publish_state(registration=ps)
      return State.CONNECTING

    if ps != self.S.get("registration"):
      self._publish_state(registration=ps)
    return self._searching_idle()
  return _do_searching


def patch(mod) -> bool:
  """Swap in the packet-domain _do_searching. False (logged as an error) if modem.py is not the shape we know."""
  try:
    cls, State = mod.Modem, mod.State
    State.SEARCHING, State.CONNECTING, mod.main  # noqa: B018 -- they must exist
    missing = [n for n in REQUIRED if not callable(getattr(cls, n, None))]
    src = inspect.getsource(cls._do_searching)
  except (AttributeError, OSError, TypeError):
    logging.exception(f"modem_pnw: {STOCK_PATH} changed, running STOCK modem.py: LTE-only networks will not connect")
    return False
  if missing or '"AT+CREG?"' not in src or '"AT+CGREG?"' not in src:
    logging.error(f"modem_pnw: {STOCK_PATH} changed (missing={missing}, CREG/CGREG query in _do_searching: " +
                  f"{'AT+CREG?' in src}/{'AT+CGREG?' in src}), running STOCK modem.py: LTE-only networks may not connect")
    return False
  cls._do_searching = make_do_searching(State)
  logging.info("modem_pnw: patched _do_searching, packet-domain registration (CGREG/CEREG) is enough to dial")
  return True


def main():
  mod = load_stock()  # no fallback possible if stock modem.py itself does not load: let systemd log it
  patch(mod)
  mod.main()


if __name__ == "__main__":
  main()
