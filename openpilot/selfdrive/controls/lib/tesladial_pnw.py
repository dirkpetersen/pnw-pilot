"""tesladial2pnw: the distance dial of the Tesla's cruise stalk (1 to 7) sets the time gap, with every personality (docs/pnw/TESLADIAL2PNW.md)."""
import json
import math
import os
import stat
import time

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.pnw_vehicle import _TRUCK_GAP_SLEW_S_PER_S

DIAL_T = {1: 1.25, 2: 1.45, 3: 1.65, 4: 1.85, 5: 2.05, 6: 2.25, 7: 2.45}   # s. 1 = Aggressive
T_MIN, T_MAX = 1.0, 2.5
TUNING_PATH = "/data/pnw/tesladial.json"   # {"3": 1.5}: position to s, read at 1 Hz, no restart. A position that is not there = DIAL_T
MAX_BYTES = 64 * 1024
LOG_S = 10.0


class DialGap:
  def __init__(self):
    self.t = dict(DIAL_T)
    self.last: int | None = None    # last valid position
    self.ok: bool | None = None     # False = the position is lost, None = none seen yet
    self._cur: float | None = None  # the T in force, so that a new setting comes in slowly
    self._logged: int | None = None
    self._lost_logged = False
    self._lost_t = self._log_t = -math.inf   # last tick without a position, last fault line
    self._read_t = -math.inf
    self._bad = ""

  def step(self, pos: int, baseline: float, dt: float, active: bool) -> float | None:
    """The T (s) for the MPC. None = the personality's, only when there was no valid position yet. A position that is lost stays, but never
    with a shorter T than the personality's: a loss never makes the gap shorter. pos: 0 = no valid value. baseline: the personality's T.
    active: engaged, and not the tick of SET: only then a new T comes in slowly, as on the truck."""
    self._read_tuning()
    valid = pos in DIAL_T
    if valid:
      self.last = pos
    self.ok = None if self.last is None else valid
    self._log(valid, active)
    if self.last is None:
      return None
    target = self.t[self.last] if valid else max(self.t[self.last], baseline)
    cur = target if not active else baseline if self._cur is None else self._cur
    step = _TRUCK_GAP_SLEW_S_PER_S * dt
    self._cur = min(max(target, cur - step), cur + step)
    return self._cur

  def _log(self, valid: bool, active: bool) -> None:
    """Every new position, a loss at most once per LOG_S, and its end after LOG_S without another one. Only while engaged."""
    now = time.monotonic()
    if not valid:
      self._lost_t = now
      if active and not self._lost_logged and now - self._log_t >= LOG_S:
        self._lost_logged, self._log_t = True, now
        use = "the personality sets the time gap" if self.last is None else f"position {self.last} stays, or the personality when its gap is longer"
        cloudlog.error(f"tesladial2pnw: no distance setting from the car, {use}")
    elif active and (self.last != self._logged or (self._lost_logged and now - self._lost_t >= LOG_S)):
      self._logged, self._lost_logged = self.last, False
      cloudlog.warning(f"tesladial2pnw: distance setting {self.last}, {self.t[self.last]} s")

  def _read_tuning(self) -> None:
    now = time.monotonic()
    if now - self._read_t < 1.0:
      return
    self._read_t, new, bad = now, dict(DIAL_T), []
    try:
      st = os.stat(TUNING_PATH)
      if not stat.S_ISREG(st.st_mode) or st.st_size > MAX_BYTES:
        raise ValueError(f"not a regular file, or more than {MAX_BYTES} bytes")
      with open(TUNING_PATH) as f:
        raw = json.load(f)
      if not isinstance(raw, dict):
        raise ValueError("not an object")
      for k, x in raw.items():
        pos = int(k) if k in map(str, DIAL_T) else None
        if pos is not None and type(x) in (int, float) and T_MIN <= x <= T_MAX:
          new[pos] = float(x)
        else:
          bad.append(f"{k}={x!r}")
          if pos is not None:
            new[pos] = self.t[pos]
    except FileNotFoundError:
      pass   # no file = the built-in values
    except (OSError, ValueError, RecursionError) as e:
      bad.append(f"{type(e).__name__}: {e}")
      new = self.t
    text = ", ".join(bad)
    if text and text != self._bad:
      cloudlog.error(f"tesladial2pnw: {TUNING_PATH}: not used, the last good value stays: {text}"[:400])
    self._bad = text
    if new != self.t:
      cloudlog.warning(f"tesladial2pnw: time gaps {new}")
    self.t = new
