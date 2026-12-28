"""tesladial2pnw: the distance dial of the Tesla's cruise stalk (1 to 7) sets the time gap, with every personality (docs/pnw/TESLADIAL2PNW.md)."""
import json
import math
import time

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.pnw_vehicle import _TRUCK_GAP_SLEW_S_PER_S

DIAL_T = {1: 1.25, 2: 1.35, 3: 1.45, 4: 1.55, 5: 1.65, 6: 1.75, 7: 1.85}   # s. 1 = Aggressive
T_MIN, T_MAX = 1.0, 2.5
TUNING_PATH = "/data/pnw/tesladial.json"   # {"3": 1.5}: position to s, read at 1 Hz, no restart. A position that is not there = DIAL_T


class DialGap:
  def __init__(self):
    self.t = dict(DIAL_T)
    self.pos: int | None = None     # None = no setting: the T of the personality
    self._cur: float | None = None  # the T in force, so that a new setting comes in slowly
    self._logged: int | None = 0
    self._read_t = -math.inf
    self._bad = ""

  def step(self, pos: int, baseline: float, dt: float, active: bool) -> float | None:
    """The T (s) for the MPC, None = the personality's. pos: 0 = no setting. baseline: the personality's T.
    active: engaged, and not the tick of SET: only then a new T comes in slowly, as on the truck."""
    self._read_tuning()
    self.pos = pos if pos in DIAL_T else None
    if active and self.pos != self._logged:
      self._logged = self.pos
      if self.pos is None:
        cloudlog.error("tesladial2pnw: no distance setting from the car, the personality sets the time gap")
      else:
        cloudlog.warning(f"tesladial2pnw: distance setting {self.pos}, {self.t[self.pos]} s")
    target = baseline if self.pos is None else self.t[self.pos]
    cur = target if not active else baseline if self._cur is None else self._cur
    step = _TRUCK_GAP_SLEW_S_PER_S * dt
    cur = min(max(target, cur - step), cur + step)
    self._cur = None if self.pos is None and cur == baseline else cur
    return self._cur

  def _read_tuning(self) -> None:
    now = time.monotonic()
    if now - self._read_t < 1.0:
      return
    self._read_t, new, bad = now, dict(DIAL_T), []
    try:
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
