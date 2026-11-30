"""chargelog2pnw: battery fields for the ces_events log, so charging stops can be measured (owner 2026-11-30).

Sources are mem-params the car's own carstate publishes in `card` (no new subscription here):
  BattStatus       opendbc/car/battstatus_pnw.py, ~1 Hz: SoC on both cars; on the Tesla also the BMS lifetime
                   charge/discharge kWh counters and the nominal energy remaining/full.
  EverDriveStatus  opendbc/car/ford/everdrive_pnw.py, ~5 Hz, ONLY while the EverDrive frame 0x2A7 is live.

Written as small {"ev": "batt"} records (see BattSchedule), from selfdrived's ~1 Hz ces_events tick:
  * once a minute while parked -> a one-minute charge curve on the Lightning, which stays on while it charges;
  * at the start and at the end (shift to Park) of every drive. The Tesla is OFF while it Supercharges and the
    device can lose power with no shutdown, so the end record is written at the shift to Park, while the car is
    still awake, never at shutdown. The next drive's start record has the counters after the charge.

Rule 2: a value that is missing or stale is logged as null WITH the reason (battWhy / edWhy), never as the last
number seen.
"""
import json
import time

FRESH_S = 5.0          # a publish older than this is stale (BattStatus is 1 Hz, EverDriveStatus 5 Hz)
START_WAIT_S = 30.0    # a drive-start record waits this long for the first fresh battery reading
PARK_EVERY_S = 60.0    # one record a minute while parked: a one-minute charge curve, a few KB per hour
ED_KEYS = ("acKw", "acV", "genState")


def _read(mem_params, key: str, now_wall: float) -> tuple[dict | None, str | None]:
  try:
    v = mem_params.get(key, return_default=True)
    if isinstance(v, (bytes, str)):
      v = json.loads(v)
  except Exception as e:
    return None, f"unreadable:{type(e).__name__}"
  if not isinstance(v, dict):
    return None, "absent"
  try:
    age = now_wall - float(v["ts"])
  except (KeyError, TypeError, ValueError):
    return None, "noTs"
  if abs(age) > FRESH_S:
    return None, f"stale{age:.0f}s"
  return v, None


def batt_fields(mem_params, everdrive: bool, now_wall: float | None = None) -> dict:
  """{"batt": {...} | None, "battWhy"?: ..., "ed"?: {...} | None, "edWhy"?: ...}. Never raises."""
  if now_wall is None:
    now_wall = time.time()  # noqa: TID251 -- compared against the producers' wall-clock ts
  b, why = _read(mem_params, "BattStatus", now_wall)
  out: dict = {"batt": None if b is None else {k: v for k, v in b.items() if k not in ("ts", "why")}}
  why = why or (b or {}).get("why") or None   # the producer's per-field reasons ({} when every field is good)
  if why:
    out["battWhy"] = why
  if everdrive:   # capability view: only a car that can carry an EverDrive gets the ed fields
    e, ewhy = _read(mem_params, "EverDriveStatus", now_wall)
    out["ed"] = None if e is None else {k: e.get(k) for k in ED_KEYS}
    if ewhy:
      out["edWhy"] = ewhy   # "absent" = 0x2A7 not live: no AC input to the EverDrive, or no module
  return out


def has_reading(fields: dict) -> bool:
  b = fields.get("batt")
  return isinstance(b, dict) and any(v is not None for v in b.values())


class BattSchedule:
  """When an {"ev": "batt"} record is due, from the gear, once per ~1 Hz ces_events tick:
    "park"        once a minute while parked (the ParkTickGate verdict, which also releases a MOVING car),
                  from the first parked tick -- independent of the breadcrumb gate and its RecordWhileParked switch;
    "driveEnd"    the first parked tick after a real driving gear (not park, not unknown);
    "driveStart"  the first tick in a real driving gear after that, once a fresh reading is there or START_WAIT_S
                  has passed without one (then written anyway, with the reason)."""

  def __init__(self):
    self.driving = False
    self._start_t: float | None = None
    self._park_t: float | None = None

  def step(self, parked: bool, driving_gear: bool, now: float) -> str | None:
    if parked:
      self._start_t = None
      if self.driving:
        self.driving = False
        self._park_t = now
        return "driveEnd"
      if self._park_t is None or now - self._park_t >= PARK_EVERY_S:
        self._park_t = now
        return "park"
      return None
    self._park_t = None
    if driving_gear and not self.driving:
      self.driving = True
      self._start_t = now
    return None

  def start_due(self, have_reading: bool, now: float) -> bool:
    """True once per drive start: when a reading is there, or START_WAIT_S has passed without one."""
    if self._start_t is None:
      return False
    if have_reading or now - self._start_t >= START_WAIT_S:
      self._start_t = None
      return True
    return False

  @property
  def start_pending(self) -> bool:
    return self._start_t is not None
