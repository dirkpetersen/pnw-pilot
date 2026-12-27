"""
network2xnor: LTE PDN-throttle backoff guard (PURE decision logic).

Problem (observed live 2026-06-15): an intense speed test (e.g. Ookla) can trip a carrier/modem PDN
throttle — the modem refuses new IPv4 bearer activations and NetworkManager logs
`pdn-ipv4-call-throttled`. NM then RETRIES the bearer ~once/second, and every failed attempt RESETS
the carrier's tower-side throttle timer, so it NEVER clears — LTE stays dead indefinitely (Verizon
treats the rapid-fire PDN requests like a DoS and keeps the IMEI flagged).

Fix: when we detect the throttle, STOP NM hammering (park the lte connection: autoconnect off + down)
for an exponentially increasing backoff, then bring it back up ONCE. If it's still throttled, back off
longer; once it gets an IP, reset. A silent, parked modem lets the carrier timer age out (~15-30 min),
and a single clean re-attempt then succeeds — so a future speed test self-recovers without locking out.

This module is PURE (no I/O, no time source) so it is unit-testable; `network_arbiterd` supplies the
clock + nmcli I/O. SI: all durations in seconds.

agnos20pnw (AGNOS 20): there is no ModemManager and LTE is not an NM connection any more. AGNOS's
modem.service (/usr/comma/modem.py) dials pppd on ppp0 and re-dials on its own. The NM throttle string
does not exist there; what a refused PDN looks like is pppd exiting again and again, which modem.py logs
as "PPP fail <n>/3". `ppp_throttled()` reads that from the modem.service journal. Parking = stopping
modem.service, unparking = starting it. The state machine below is unchanged.
"""

# agnos20pnw: the one switch for the whole guard (park and journal reads; the daemon-start `systemctl start
# modem` still runs). Kept ON on AGNOS 20: modem.py has no backoff of its own (3 pppd fails -> re-init ->
# dial again, every few seconds), which is the re-dial pattern that kept the 2026-06-15 carrier throttle
# from ever clearing. "PPP fail" alone is not a throttle: driving into a dead zone also ends pppd 3 times in a
# few seconds. So a park needs PPP_FAILS_FOR_THROTTLE fails since LTE last had data. What can still trip it
# falsely is weak coverage that registers but refuses data again and again; each such park keeps LTE off for
# the whole backoff step (30 s up to 10 min), and the count resets only when LTE gets an address.
LTE_THROTTLE_GUARD = True

# exponential backoff: 30 s -> 2 min -> 5 min -> 10 min (cap). Each consecutive throttle steps up.
BACKOFF_SCHEDULE_S = (30.0, 120.0, 300.0, 600.0)


def next_backoff_s(throttle_count: int) -> float:
  """Backoff duration for the Nth consecutive throttle (0-indexed). Clamps at the last (longest) step."""
  idx = max(0, min(throttle_count, len(BACKOFF_SCHEDULE_S) - 1))
  return BACKOFF_SCHEDULE_S[idx]


def decide_lte_guard(now: float, throttled: bool, lte_has_ip: bool,
                     parked: bool, parked_until: float, throttle_count: int):
  """PURE. One step of the LTE-throttle guard state machine.

  Inputs:
    now           monotonic seconds
    throttled     a `pdn-ipv4-call-throttled` error was seen recently (NM hammering the modem)
    lte_has_ip    LTE data is up (AGNOS 20: modem state connected with an address on ppp0)
    parked        are we currently in a backoff park?
    parked_until  monotonic deadline the current park ends at
    throttle_count how many consecutive throttle-parks we've done (drives the backoff length)

  Returns (action, new_parked, new_parked_until, new_throttle_count) where action is one of:
    'park'   -> stop NM hammering: `con down lte` + autoconnect off, stay parked until parked_until
    'unpark' -> backoff elapsed: re-enable autoconnect + `con up lte` ONCE (single clean attempt)
    'noop'   -> do nothing this tick

  Behavior-neutral when LTE is healthy (has IP) and never throttled: always 'noop', count stays 0.
  """
  if parked:
    if now >= parked_until:
      # backoff elapsed -> one clean re-attempt. Keep throttle_count so a re-throttle escalates.
      return "unpark", False, 0.0, throttle_count
    return "noop", True, parked_until, throttle_count

  # not parked
  if lte_has_ip:
    # healthy -> reset the escalation
    return "noop", False, 0.0, 0

  if throttled:
    # trip the backoff: park for the next (escalating) duration
    backoff = next_backoff_s(throttle_count)
    return "park", True, now + backoff, throttle_count + 1

  # no IP but not (yet) seeing the throttle string — let NM's own logic run, don't interfere
  return "noop", False, 0.0, throttle_count


# --- agnos20pnw: AGNOS 20 modem.service inputs (pure) ------------------------------------------------------

PPP_FAIL_TOKEN = "PPP fail"     # modem.py: logging.warning(f"PPP fail {n}/{MAX_FAILS}, retrying|reconnecting")
PPP_UP_TOKEN = "route set up for"  # modem.py logs this when a dial got an address
# One more than modem.py's give-up limit (PPPSession.MAX_FAILS = 3) inside the journal window. After 3 fails modem.py
# re-initializes and dials again only once it is registered, so a 4th fail in a row means "registered and refused".
# One lost session (a dead zone) gives 3.
PPP_FAILS_FOR_THROTTLE = 4


def ppp_throttled(journal_text: str) -> bool:
  """True when the modem.service journal window shows pppd being refused repeatedly: at least
  PPP_FAILS_FOR_THROTTLE "PPP fail" lines since the last dial that got an address."""
  return journal_text.rpartition(PPP_UP_TOKEN)[2].count(PPP_FAIL_TOKEN) >= PPP_FAILS_FOR_THROTTLE


def _bars_from_dbm(dbm: float | None) -> int | None:
  """coarse "bars" buckets from RSSI dBm (matches the spirit of deviceState.networkStrength on screen)."""
  if dbm is None:
    return None
  if dbm >= -75:
    return 4
  if dbm >= -85:
    return 3
  if dbm >= -95:
    return 2
  if dbm >= -105:
    return 1
  return 0


def _num(fields: list[str], i: int) -> float | None:
  try:
    return round(float(fields[i]), 1)
  except (IndexError, ValueError):
    return None


def signal_from_modem_state(ms: dict) -> dict | None:
  """LTE signal metrics from AGNOS modem.py's state (/dev/shm/modem), in the shape the
  `network2xnor_lte_signal` event always had: access_tech, rssi, rsrp, rsrq, snr (dB/dBm), bars.
  None when the modem reports nothing usable (no state, or no signal yet).

  Source fields (modem.py polls them only while CONNECTED):
    extra           'servingcell,<state>,LTE,<FDD|TDD>,<mcc>,<mnc>,<cellid>,<pcid>,<earfcn>,<band>,<ul_bw>,<dl_bw>,
                     <tac>,<rsrp>,<rsrq>,<rssi>,<sinr>,...'  (Quectel AT+QENG="servingcell", quotes removed)
    signal_strength AT+CSQ <rssi> index 0..31 (99 = unknown, which modem.py drops)
  The QENG SINR is in 1/5 dB with a -20 dB offset (Quectel EG25 AT manual): snr = sinr/5 - 20. Not yet
  verified against the old mmcli `snr` on the car (docs/pnw/AGNOS20-PORT.md)."""
  if not ms:
    return None
  tech = ms.get("network_type") or None
  fields = [f.strip() for f in str(ms.get("extra", "")).split(",")]
  if fields and fields[0] == "servingcell":
    fields = fields[1:]
  if len(fields) > 15 and fields[1] == "LTE":
    sinr = _num(fields, 15)
    out = {"access_tech": "lte", "rsrp": _num(fields, 12), "rsrq": _num(fields, 13), "rssi": _num(fields, 14),
           "snr": None if sinr is None else round(sinr / 5.0 - 20.0, 1)}
  else:
    csq = ms.get("signal_strength")
    if not isinstance(csq, int) or not 0 < csq <= 31 or tech is None:
      return None
    out = {"access_tech": tech, "rssi": float(-113 + 2 * csq), "rsrp": None, "rsrq": None, "snr": None}  # 3GPP 27.007 +CSQ
  if out["rssi"] is None and out["rsrp"] is None:
    return None
  out["bars"] = _bars_from_dbm(out["rssi"] if out["rssi"] is not None else out["rsrp"])
  return out
