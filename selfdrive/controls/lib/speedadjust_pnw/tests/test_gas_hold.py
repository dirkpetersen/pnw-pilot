"""gashold2pnw -- the gas pedal declines a speed-limit slowdown on a car with openpilot longitudinal (the Tesla).

A hold is one speed for ONE posted limit: gas during the slowdown for the limit in force, released above its target, holds the
release speed (never above the set) until the limit changes, cruise goes off or the set changes. Nothing is carried to another limit.
The controller runs at 20 Hz against a scripted road, with the params mocked at the mem-param level (real 1 Hz reads, real
confirm/hold/look-ahead timing).
"""
import json
import types

import pytest

import openpilot.selfdrive.controls.lib.speedadjust_pnw.speedadjust_controller as sa
from openpilot.selfdrive.controls.lib.ces_pnw.ces_pnw import SA_TELE_KEYS
from openpilot.selfdrive.controls.lib.pnw_vehicle import PnwVehicle
from openpilot.system.mapd.mapd_configd import next_limit_payload

MPH = sa.MPH_TO_MS
DT = 0.05


def _cp(brand, fp, op_long):
  return types.SimpleNamespace(brand=brand, carFingerprint=fp, flags=1, openpilotLongitudinalControl=op_long,
                               alphaLongitudinalAvailable=True)


TESLA = _cp("tesla", "TESLA_MODEL_S_HW3", True)
LIGHTNING = _cp("ford", "FORD_F_150_LIGHTNING_MK1", False)
LIGHTNING_ALPHA = _cp("ford", "FORD_F_150_LIGHTNING_MK1", True)


class Sim:
  """Everything in mph for the tests; the controller sees m/s."""
  def __init__(self, monkeypatch, cp=TESLA, la_mode=sa.LA_LIVE, mode=2, disable=False, limit=60, set_=75):
    self.t, self.limit, self.nxt, self.police, self.map_age = 1000.0, limit, None, None, 0.0
    self.set, self.v, self.gas, self.enabled, self.curve, self.init = set_, float(set_), False, True, None, True
    self.par = {"AutoSpeedReduce": mode, "LimitAheadMode": la_mode, "DisableGasSpeedHold": disable}
    self.events, self.errors, self.pubs = [], [], []
    monkeypatch.setattr(sa, "time", types.SimpleNamespace(monotonic=lambda: self.t, time=lambda: self.t))
    monkeypatch.setattr(sa.cloudlog, "event", lambda name, **kw: self.events.append((name, kw)))
    monkeypatch.setattr(sa.cloudlog, "error", self.errors.append)
    monkeypatch.setattr(sa.cloudlog, "exception", self.errors.append)
    self.cp = cp
    self.restart()
    self.run(3)

  def restart(self):
    self.c = sa.SpeedAdjustController(self.cp, params=types.SimpleNamespace(get=self._param))
    self.c.mem_params = types.SimpleNamespace(get=self._mem, put_nonblocking=lambda k, v: self.pubs.append((k, v)))

  def _param(self, k, return_default=True):
    v = self.par.get(k)
    if isinstance(v, Exception):
      raise v
    return v

  def _mem(self, k, return_default=True):
    if k == "MapSpeedLimit":
      return str(self.limit * MPH) if self.limit else ""
    if k == "NextMapSpeedLimit":
      n, d = self.nxt or (0.0, 0.0)
      return next_limit_payload(n * MPH, max(d, 0.0), self.t - self.map_age)
    if k == "LocationServices":
      return json.dumps({"police": self.police}) if self.police else "{}"
    return None

  def tick(self):
    self.t += DT
    if self.nxt:
      self.nxt = (self.nxt[0], self.nxt[1] - self.v * MPH * DT)
    cs = types.SimpleNamespace(gasPressed=self.gas, brakePressed=False,
                               cruiseState=types.SimpleNamespace(speed=self.set * MPH, enabled=self.enabled))
    eff = min(self.set, self.curve or 1e9)
    out = self.c.cap({"carState": cs}, self.set * MPH, eff * MPH, self.v * MPH, self.init) / MPH
    assert out <= eff + 1e-6, "reduce-only"
    self.out = out
    return out

  def run(self, s, follow=False):
    outs = []
    for _ in range(round(s / DT)):
      outs.append(self.tick())
      if follow:                             # the car slows to / speeds up to the cap at 0.6 m/s2
        self.v += max(min(self.out - self.v, 0.6 / MPH * DT), -0.6 / MPH * DT)
    return outs

  def press(self, v, s=1.0, v_release=None):
    self.gas, self.v = True, float(v)
    self.run(s)
    self.gas, self.v = False, float(v if v_release is None else v_release)
    return self.tick()

  def why(self):
    return self.c._gh_why


def _slowed(monkeypatch, **kw):
  """75 in a 60 (25 % over), then an unannounced 45 -> the ordinary cap 56.25."""
  s = Sim(monkeypatch, **kw)
  assert s.out == 75
  s.limit, s.v = 45, 56.0
  s.run(20)
  return s


def _ahead(monkeypatch, **kw):
  """75 in a 60, a 45 announced 500 m ahead: the look-ahead slowdown to 56.25 is running."""
  s = Sim(monkeypatch, **kw)
  s.nxt = (45, 500.0)
  s.run(4)
  assert s.c._la is not None and s.out < 75
  return s


def _rows(s):
  return [(k["action"], k.get("reason")) for n, k in s.events if n == "speedadjust_gas_hold"]


# ---- the hold ----------------------------------------------------------------------------------------------------------
def test_release_above_the_cap_holds_that_speed_at_once(monkeypatch):
  s = _slowed(monkeypatch)
  assert s.out == pytest.approx(56.25)
  assert s.press(65) == pytest.approx(65), "no dip toward the declined cap after the release"
  assert s.run(120) == pytest.approx([65] * 2400)
  assert _rows(s) == [("start", None)]


def _release_during_the_ramp(monkeypatch, v):
  """The ramp is still far above the car (a lead or a curve had it slower than the set) when the driver releases at v."""
  s = Sim(monkeypatch, la_mode=sa.LA_OFF)
  s.limit = 45
  s.run(4)
  assert s.out > 70
  s.press(v - 2, s=0.5, v_release=v)
  assert s.c._gh[0] == pytest.approx(v * MPH)
  return s


@pytest.mark.parametrize("v", [58, 62, 68])
def test_release_during_the_ramp_never_goes_above_the_release_speed(monkeypatch, v):
  s = _release_during_the_ramp(monkeypatch, v)
  outs = [s.out]
  for _ in range(400):
    outs += s.run(DT, follow=True)
    assert s.v <= v + 1e-6
  assert outs == pytest.approx([v] * 401)


@pytest.mark.parametrize("by", ["police", "limit"])
def test_a_slowdown_right_after_the_release_starts_from_the_release_speed(monkeypatch, by):
  s = _release_during_the_ramp(monkeypatch, 62)
  s.run(0.5, follow=True)
  if by == "police":
    s.police = _police()
  else:
    s.limit = 35
  outs = s.run(6, follow=True)
  first = next(i for i, o in enumerate(outs) if o < 62 - 0.05)
  assert max(outs) <= 62 + 1e-6 and (first + 1) * DT <= (1.2 if by == "police" else 3.3)   # 1 Hz read (+ 2 s confirm)


def test_never_above_the_set_speed(monkeypatch):
  s = _slowed(monkeypatch)
  assert s.press(82) == 75
  assert max(s.run(30)) == 75 and s.c._gh[0] == pytest.approx(75 * MPH) and s.c._cap_out <= 75 * MPH + 1e-9


def test_disabled_toggle_slows_down_again_and_ends_a_running_hold(monkeypatch):
  s = _slowed(monkeypatch, disable=True)
  s.press(65)
  assert s.run(5)[-1] == pytest.approx(56.25)
  s = _slowed(monkeypatch)
  s.press(65)
  s.par["DisableGasSpeedHold"] = True
  assert s.run(20)[-1] == pytest.approx(56.25) and s.c._gh_why == "toggleOff"


@pytest.mark.parametrize("bad", [None, KeyError("DisableGasSpeedHold")])
def test_unreadable_toggle_keeps_the_default_and_is_logged(monkeypatch, bad):
  s = _slowed(monkeypatch)
  s.par["DisableGasSpeedHold"] = bad
  s.run(2)
  assert s.press(65) == pytest.approx(65) and any("DisableGasSpeedHold unreadable" in e for e in s.errors)


def test_unreadable_toggle_keeps_the_drivers_off(monkeypatch):
  s = _slowed(monkeypatch, disable=True)
  s.par["DisableGasSpeedHold"] = OSError("read")
  s.run(5)
  s.press(65)
  assert s.c._gh is None and s.run(5)[-1] == pytest.approx(56.25)
  assert len([e for e in s.errors if "gas hold stays OFF" in e]) == 1, "said once, not every second"


@pytest.mark.parametrize("sm", [None, {}, {"carState": types.SimpleNamespace(cruiseState=types.SimpleNamespace(speed=30.0, enabled=True))}])
def test_unreadable_pedal_ends_the_hold_and_is_logged_once(monkeypatch, sm):
  s = _slowed(monkeypatch)
  s.press(65)
  s.enabled = True
  for _ in range(100):
    s.t += DT
    out = s.c.cap(sm, 75 * MPH, 75 * MPH, 65 * MPH, True)
  assert s.c._gh is None and s.c._gh_why == "carStateUnreadable" and out < 65 * MPH
  assert len([e for e in s.errors if "gas pedal unreadable" in e]) == 1


@pytest.mark.parametrize("dur,held", [(0.05, False), (0.2, False), (0.5, True)])
def test_a_brush_of_the_pedal_is_not_a_request(monkeypatch, dur, held):
  s = _slowed(monkeypatch)
  s.press(65, s=dur)
  assert s.run(15)[-1] == pytest.approx(65 if held else 56.25)


def test_a_touch_while_the_car_slows_down_does_nothing(monkeypatch):
  """Finding 11: during the ramp the car is far above the target, so only a press that did not lose speed counts."""
  s = _slowed(monkeypatch)
  s.press(72, s=0.5, v_release=71.8)
  assert s.c._gh is None and s.run(20)[-1] == pytest.approx(56.25)


def test_a_second_press_raises_the_hold_and_a_lower_release_does_not_lower_it(monkeypatch):
  s = _slowed(monkeypatch)
  s.press(62)
  assert s.press(68) == pytest.approx(68)
  s.press(50)                                # a lead or a curve had the car at 50
  assert s.run(10)[-1] == pytest.approx(68)


@pytest.mark.parametrize("v", [0, 3, 30, 56, 57])
def test_release_at_or_below_the_cap_changes_nothing(monkeypatch, v):
  """Standstill, creeping, behind a lead, at the cap: no hold, and above all no cap of a few mph."""
  s = _slowed(monkeypatch)
  s.press(v)
  assert s.c._gh is None and s.run(10)[-1] == pytest.approx(56.25)


def test_a_limit_below_the_lowest_cap_starts_no_hold_under_it(monkeypatch):
  """A 5 mph way: the cap stops at MIN_CAP (10 mph), so a release at 7.5 mph is not above it. A release above it still holds."""
  s = Sim(monkeypatch, limit=25, set_=25)
  s.limit, s.v = 5, 7.0
  outs = s.run(12)
  assert s.out == pytest.approx(10)
  outs += [s.press(7.5, s=0.4)] + s.run(5)
  assert min(outs) >= 10 - 1e-6 and s.c._gh is None and _rows(s) == []
  assert s.press(12) == pytest.approx(12) and _rows(s) == [("start", None)]


def test_gas_with_no_slowdown_active_does_nothing(monkeypatch):
  s = Sim(monkeypatch)
  s.press(70)
  assert s.c._gh is None and s.run(5)[-1] == 75


def test_gas_held_through_the_sign_does_not_count(monkeypatch):
  s = Sim(monkeypatch, la_mode=sa.LA_OFF)
  s.gas = True
  s.run(1)
  s.limit = 45
  s.run(6)
  s.gas = False
  assert s.run(25)[-1] == pytest.approx(56.25) and s.c._gh is None


def test_a_press_through_a_limit_change_does_not_count(monkeypatch):
  s = _slowed(monkeypatch)
  s.gas = True
  s.run(1)
  s.limit = 35
  s.run(5)
  s.gas = False
  assert s.run(25)[-1] == pytest.approx(43.75) and s.c._gh is None


def test_a_press_across_another_limit_and_back_does_not_count(monkeypatch):
  s = _slowed(monkeypatch)
  s.v, s.gas = 58.0, True
  s.run(1)
  s.limit = 35
  s.run(5)
  assert s.c._sl == pytest.approx(35 * MPH)
  s.limit = 45
  s.run(6)
  assert s.c._sl == pytest.approx(45 * MPH)
  s.v, s.gas = 60.0, False
  s.run(1)
  assert s.c._gh is None
  s.press(60)                                # a new press does
  assert s.c._gh is not None


# ---- how it ends -------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("limit,after", [(20, 25), (25, 31.25), (35, 43.75), (50, 62.5), (55, 68.75), (60, 75), (70, 75)])
@pytest.mark.parametrize("held", [65, 75])
def test_any_other_limit_ends_it_and_the_sets_percentage_applies(monkeypatch, limit, after, held):
  """Findings 1 and 4: nothing of the hold reaches another limit, and the ramp never winds up above the set."""
  s = _slowed(monkeypatch)
  s.press(held)
  s.limit = limit
  for _ in range(60 * 20):
    s.tick()
    assert s.c._cap_out is None or s.c._cap_out <= 75 * MPH + 1e-9
  assert s.out == pytest.approx(after) and s.c._gh is None and s.c._gh_why == "limitChanged"
  assert s.c._ratio == pytest.approx(75 / limit if limit >= 60 else 1.25)


def test_a_police_cap_after_a_partial_rise_acts_at_once(monkeypatch):
  """Finding 1's scenario: 70 held in a 25, then a 55, then police."""
  s = Sim(monkeypatch)
  s.limit = 25
  s.run(50)
  s.press(70)
  s.limit = 55
  s.run(60)
  assert s.out == pytest.approx(68.75)
  s.police = _police()
  s.run(2)
  assert s.out < 68


def test_cruise_off_ends_it(monkeypatch):
  """The brake switches cruise off on the Tesla. After re-engaging the ordinary slowdown is back."""
  s = _slowed(monkeypatch)
  s.press(65)
  s.enabled = False
  s.tick()
  assert s.c._gh_why == "cruiseOff" and s.c._gh is None
  s.enabled = True
  assert s.run(20)[-1] == pytest.approx(56.25)


def test_cruise_off_during_the_press_leaves_nothing_behind(monkeypatch):
  s = _slowed(monkeypatch)
  s.gas, s.v = True, 65.0
  s.run(1)
  s.enabled = False
  s.run(0.5)
  s.enabled = True
  s.run(0.5)
  s.gas = False
  assert s.run(20)[-1] == pytest.approx(56.25) and s.c._gh is None


def test_set_change_ends_it(monkeypatch):
  s = _slowed(monkeypatch)
  s.press(65)
  s.set = 70
  assert s.run(3)[-1] == 70 and s.c._gh_why == "setChanged"


@pytest.mark.parametrize("end", ["mode0", "mode1", "uninit"])
def test_mode_and_uninitialized_cruise_end_it(monkeypatch, end):
  s = _slowed(monkeypatch)
  s.press(65)
  s.gas = True                               # finding 12: a pedal down across the early returns is not a new press
  if end == "uninit":
    s.init = False
  else:
    s.par["AutoSpeedReduce"] = int(end[-1])
  s.run(2)
  assert s.c._gh is None and s.c._gh_why == ("cruiseUnset" if end == "uninit" else "modeOff")
  s.init, s.par["AutoSpeedReduce"] = True, 2
  s.run(2)
  s.gas = False
  s.run(1)
  assert s.c._gh is None


def test_plannerd_restart_forgets_it_and_a_held_pedal_starts_nothing(monkeypatch):
  s = _slowed(monkeypatch)
  s.press(65)
  s.gas = True
  s.restart()
  s.run(3)
  s.gas = False
  s.run(3)
  assert s.c._gh is None and s.out == 75     # a fresh controller takes the current limit as its baseline, as before


# ---- map gaps ----------------------------------------------------------------------------------------------------------
def test_a_short_map_gap_does_not_end_it(monkeypatch):
  s = _slowed(monkeypatch)
  s.press(65)
  s.limit, s.map_age = 0, 30.0
  assert s.run(3) == pytest.approx([65] * 60)
  s.limit, s.map_age = 45, 0.0
  assert s.run(20) == pytest.approx([65] * 400)


def test_a_long_map_gap_ends_it_also_with_gas_in_the_gap(monkeypatch):
  """Findings 6 and 7: after SL_HOLD_S the hold is over, gas in the gap starts nothing, and the known limit is back to normal."""
  s = _slowed(monkeypatch)
  s.press(65)
  s.limit = 0
  s.run(7)
  assert s.c._gh is None and s.c._gh_why == "limitUnknown"
  s.press(70)
  s.limit = 45
  assert s.run(40)[-1] == pytest.approx(56.25) and s.c._gh is None


# ---- look-ahead --------------------------------------------------------------------------------------------------------
def test_gas_before_the_sign_starts_nothing(monkeypatch):
  """Findings 2, 3, 8, 9: the coming limit is not in force. The look-ahead runs on, untouched."""
  s = _ahead(monkeypatch)
  ep = dict(s.c._la)
  s.press(70)
  assert s.c._gh is None and all(s.c._la[k] == ep[k] for k in ("n", "tgt", "ratio", "pre"))
  s.gas = True                               # ...also when the pedal is still down at the sign
  s.nxt = (45, 1.0)
  s.run(1)
  s.limit, s.nxt = 45, None
  s.run(2)
  s.gas = False
  assert s.run(20)[-1] == pytest.approx(56.25, abs=0.02) and s.c._gh is None


def test_gas_after_the_sign_counts_while_the_look_ahead_still_stands_in(monkeypatch):
  s = _ahead(monkeypatch)
  s.nxt = (45, 1.0)
  s.run(1)
  s.limit, s.nxt = 45, None
  s.run(2)
  ep = dict(s.c._la)
  assert s.press(66) == pytest.approx(66)
  assert s.c._la is not None and s.c._la["tgt"] == ep["tgt"] and s.c._la["ratio"] == ep["ratio"]
  assert s.run(30) == pytest.approx([66] * 600), "through the promote to the permanent zone"
  assert s.c._la is None and s.c._ratio == pytest.approx(1.25)


def test_hold_after_the_sign_ends_with_a_road_not_taken(monkeypatch):
  """The 45 was a false match: the limit is 60 again inside the look-ahead's window."""
  s = _ahead(monkeypatch)
  s.nxt = (45, 1.0)
  s.run(1)
  s.limit, s.nxt = 45, None
  s.run(2)
  s.press(66)
  s.limit = 60
  assert s.run(12)[-1] == 75 and s.c._gh is None


def test_a_lower_announced_limit_starts_its_look_ahead_as_always_and_wins(monkeypatch):
  s = _slowed(monkeypatch)
  s.press(65)
  s.nxt = (35, 600.0)
  s.run(11)
  assert s.c._la["tgt"] == pytest.approx(43.75 * MPH, abs=0.01) and s.c._gh is not None
  assert s.out < 56, "slowing for the 35 while the 45 is still held"
  s.press(60)                                # the reason for the slowdown is now the coming limit: nothing to hold
  assert s.c._gh[0] == pytest.approx(65 * MPH) and s.out < 56
  s.press(70)
  assert s.c._gh[0] == pytest.approx(65 * MPH)


def test_a_still_lower_limit_inside_the_window_ends_the_hold(monkeypatch):
  """Finding 5: 45 held after the sign, then a 20 -- the hold must not carry 66 into it."""
  s = _ahead(monkeypatch)
  s.nxt = (45, 1.0)
  s.run(1)
  s.limit, s.nxt = 45, None
  s.run(2)
  s.press(66)
  s.limit = 20
  s.run(4)
  assert s.c._gh is None and s.out < 66
  assert s.run(50)[-1] == pytest.approx(25)


# ---- police and curves win ---------------------------------------------------------------------------------------------
def _police(d=0.3):
  return {"state": "alert", "dist_mi": d, "tier": "confirmed", "cap": {"dist_mi": d, "key": "p1", "uuid": "p1"}}


def test_police_slowdown_wins_over_a_running_hold(monkeypatch):
  s = _slowed(monkeypatch)
  s.press(65)
  s.police = _police()
  assert s.run(20)[-1] == pytest.approx(50)  # exactly limit + 5
  s.press(70)
  assert max(s.run(10)) <= 50 + 1e-6 and s.c._gh[0] == pytest.approx(65 * MPH), "not raised under the police cap"


@pytest.mark.parametrize("by", ["police", "curve"])
def test_gas_under_a_police_or_curve_cap_arms_nothing(monkeypatch, by):
  """Finding 10."""
  s = _slowed(monkeypatch)
  if by == "police":
    s.police = _police()
  else:
    s.curve = 50
  s.run(20)
  assert s.press(62) == pytest.approx(50) and s.c._gh is None
  s.police = s.curve = None
  assert s.run(20)[-1] == pytest.approx(56.25)


def test_curve_cap_wins_over_the_hold(monkeypatch):
  s = _slowed(monkeypatch)
  s.press(65)
  s.curve = 40
  assert s.run(3)[-1] == 40
  s.curve = None
  assert s.tick() == pytest.approx(65)


# ---- which cars ----------------------------------------------------------------------------------------------------------
def test_capability():
  assert PnwVehicle(TESLA).gas_speed_hold is True
  for cp in (LIGHTNING, LIGHTNING_ALPHA, _cp("tesla", "TESLA_MODEL_S_HW3", False), None):
    assert PnwVehicle(cp).gas_speed_hold is False


def _drive(monkeypatch, cp, disable, never=False):
  s = Sim(monkeypatch, cp=cp, disable=disable)
  if never:
    def boom(*a, **k):
      raise AssertionError("gas hold ran on a car without the capability")
    s.c._gas_hold = s.c._read_gas_hold_on = boom
  outs = []
  s.nxt = (45, 500.0)
  outs += s.run(5)
  outs.append(s.press(70))
  outs += s.run(8)
  s.limit, s.nxt = 45, None
  outs += s.run(12)
  outs.append(s.press(66))
  outs += s.run(10)
  s.police = _police()
  outs += s.run(5)
  s.police, s.limit = None, 60
  outs += s.run(20)
  return outs, [p for p in s.pubs if p[0] == "SpeedAdjustTarget"], s


@pytest.mark.parametrize("cp", [LIGHTNING, LIGHTNING_ALPHA], ids=["stock-acc", "alpha-long"])
def test_the_lightning_is_exactly_as_before(monkeypatch, cp):
  """Output and button targets are the same as with the feature disabled, and none of its code runs."""
  ref = _drive(monkeypatch, cp, True)
  got = _drive(monkeypatch, cp, False, never=True)
  assert got[0] == ref[0] and got[1] == ref[1] and got[2].c._gh is None
  if cp is LIGHTNING:
    assert len(got[1]) > 20, "the scenario must really have driven the button channel"
  tesla = _drive(monkeypatch, TESLA, False)
  assert tesla[0] != _drive(monkeypatch, TESLA, True)[0], "the same scenario does trigger the hold on the Tesla"


# ---- telemetry -----------------------------------------------------------------------------------------------------------
def test_telemetry_reaches_ces_events(monkeypatch):
  s = _slowed(monkeypatch)
  s.press(65)
  s.run(1)
  st = [v for k, v in s.pubs if k == "SpeedAdjustStatus"][-1]
  assert (st["gasHold"], st["gasHoldWhy"]) == (round(65 * MPH, 2), None)
  assert {"gasHold", "gasHoldWhy"} <= set(SA_TELE_KEYS) and set(st) == set(SA_TELE_KEYS)
