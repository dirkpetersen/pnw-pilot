"""capwind2pnw -- a new slowdown must start at once.

1. A target above the set speed (a police cap at limit + 5, or a limit cap after re-engaging at a lower set) leaves the slewed cap
   above the set. The next slowdown then did nothing until the ramp was back at the set (measured: 11.0 s and 8.9 s).
2. A lower limit that comes into force while the look-ahead still stands for a higher announced one was ignored for up to 8 s.
"""
import json
import types

import pytest

import openpilot.selfdrive.controls.lib.speedadjust_pnw.speedadjust_controller as sa
from openpilot.system.mapd.mapd_configd import next_limit_payload

MPH = sa.MPH_TO_MS
DT = 0.05
POLICE = {"state": "alert", "dist_mi": 0.3, "tier": "confirmed", "cap": {"dist_mi": 0.3, "key": "p1", "uuid": "p1"}}


class Sim:
  """The real controller at 20 Hz (mph outside, m/s inside), limits and police scripted at the mem-param level."""
  def __init__(self, monkeypatch, limit, set_, op_long=True):
    self.t, self.limit, self.nxt, self.police, self.set, self.enabled, self.pubs = 1000.0, limit, None, None, set_, True, []
    monkeypatch.setattr(sa, "time", types.SimpleNamespace(monotonic=lambda: self.t, time=lambda: self.t))
    par = {"AutoSpeedReduce": 2, "LimitAheadMode": sa.LA_LIVE}
    self.c = sa.SpeedAdjustController(types.SimpleNamespace(openpilotLongitudinalControl=op_long),
                                      params=types.SimpleNamespace(get=lambda k, return_default=True: par.get(k)))
    self.c.mem_params = types.SimpleNamespace(get=self._mem, put_nonblocking=lambda k, v: self.pubs.append((k, v)))
    self.run(3)

  def _mem(self, k, return_default=True):
    if k == "MapSpeedLimit":
      return str(self.limit * MPH)
    if k == "NextMapSpeedLimit":
      n, d = self.nxt or (0.0, 0.0)
      return next_limit_payload(n * MPH, max(d, 0.0), self.t)
    if k == "LocationServices":
      return json.dumps({"police": self.police}) if self.police else "{}"
    return None

  def run(self, s):
    outs = []
    for _ in range(round(s / DT)):
      self.t += DT
      if self.nxt:
        self.nxt = (self.nxt[0], self.nxt[1] - self.set * MPH * DT)
      cs = types.SimpleNamespace(gasPressed=False, brakePressed=False,
                                 cruiseState=types.SimpleNamespace(speed=self.set * MPH, enabled=self.enabled))
      outs.append(self.c.cap({"carState": cs}, self.set * MPH, self.set * MPH, self.set * MPH, True) / MPH)
    return outs

  def slowing_starts_after(self):
    """Seconds until the output is under the set; also: it leaves the set without a step."""
    outs = self.run(60)
    i = next(i for i, o in enumerate(outs) if o < self.set - 0.05)
    assert all((a - b) * MPH <= sa.CAP_SLEW * DT + 1e-6 for a, b in zip([self.set] + outs, outs, strict=False)), "no step"
    return (i + 1) * DT


def _reengaged_lower(monkeypatch):
  s = Sim(monkeypatch, 60, 75)
  s.limit = 45
  s.run(30)
  s.enabled = False
  s.run(2)
  s.enabled, s.set = True, 50
  s.run(20)
  s.limit = 55
  s.run(60)
  return s


def _police_above_set(monkeypatch):
  s = Sim(monkeypatch, 60, 50)
  s.police = POLICE
  s.run(20)
  return s


@pytest.mark.parametrize("start", [_reengaged_lower, _police_above_set])
def test_the_next_slowdown_starts_as_fast_as_from_a_clean_state(monkeypatch, start):
  s = Sim(monkeypatch, 60, 50)
  s.limit = 35
  clean = s.slowing_starts_after()
  s = start(monkeypatch)
  assert s.run(1)[-1] == 50
  s.limit = 35
  # 1 s: the phase of the 1 Hz limit read
  assert s.slowing_starts_after() <= clean + 1.0 and clean < 3.5


def test_police_after_the_wound_up_ramp_starts_at_once(monkeypatch):
  s = _reengaged_lower(monkeypatch)
  s.limit = 40
  s.run(1)                                   # not yet confirmed
  s.limit, s.police = 40, POLICE
  assert s.slowing_starts_after() < 3.0


def test_a_very_low_set_never_pulls_the_cap_under_its_target(monkeypatch):
  """The Tesla's set reads ~0 in standby and can still do so on the first engaged tick: the cap goes to its target, not to 0."""
  s = Sim(monkeypatch, 60, 75)
  s.limit = 45
  s.run(5)
  s.enabled = False
  s.run(DT)
  s.enabled, s.set = True, 0.001
  s.run(DT)
  assert s.c._cap_out == pytest.approx(56.25 * MPH)


def test_standby_does_not_touch_the_ramp(monkeypatch):
  s = Sim(monkeypatch, 60, 75)
  s.limit = 45
  s.run(5)
  before = s.c._cap_out
  s.enabled, s.set = False, 0.001
  s.run(1)
  assert s.c._cap_out == pytest.approx(before - sa.CAP_SLEW * 1.0)


@pytest.mark.parametrize("op_long", [True, False])
def test_a_lower_limit_in_force_wins_over_the_look_ahead_of_a_higher_one(monkeypatch, op_long):
  s = Sim(monkeypatch, 60, 75, op_long)
  s.nxt = (45, 300.0)
  s.run(300 / (75 * MPH) + 0.2)
  s.limit, s.nxt = 45, None
  s.run(1.5)
  assert s.c._la is not None and s.c._sl == pytest.approx(45 * MPH)
  s.limit = 20
  s.run(5)                                   # 1 s read + 2 s confirm + 2 s of ramp
  assert s.c._la is not None, "still inside the look-ahead's window"
  assert s.c._cap_out <= (56.25 * MPH) - 1.0
  s.run(60)
  assert (s.c._cap_out or s.c._zone_last) == pytest.approx(25 * MPH)
