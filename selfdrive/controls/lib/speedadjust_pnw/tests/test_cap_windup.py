"""capwind2pnw -- with openpilot longitudinal a new slowdown must start at once.

A target above the set speed (a police cap at limit + 5, or a limit cap after re-engaging at a lower set) leaves the slewed cap above
the set. The next slowdown then did nothing until the ramp was back at the set (measured: 11.0 s and 8.9 s).
Stock ACC (button taps) keeps its ramp: there it is the reference that tells a driver SET- from our own taps.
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


@pytest.mark.parametrize("floor", [0.001, 9.0])
def test_a_standby_set_reading_keeps_the_ramp(monkeypatch, floor):
  """The Tesla's set can still read its ~0 standby floor on the first engaged ticks: the ramp must not collapse to the target."""
  s = Sim(monkeypatch, 60, 75)
  s.limit = 25
  s.run(6)
  s.enabled = False
  s.run(DT)
  before = s.c._cap_out
  assert before > 65 * MPH
  s.enabled, s.set = True, floor
  s.run(3 * DT)                              # the first engaged tick and two more
  assert s.c._cap_out == pytest.approx(before - 3 * DT * sa.CAP_SLEW)
  s.enabled = False                          # an engage bounce, then a clean engage: no hard step
  s.run(DT)
  s.enabled, s.set = True, 75
  assert s.run(DT)[0] == pytest.approx((before - 5 * DT * sa.CAP_SLEW) / MPH)


def test_the_first_engaged_tick_does_not_move_the_ramp_to_the_set(monkeypatch):
  s = Sim(monkeypatch, 60, 75)
  s.limit = 25
  s.run(6)
  s.enabled = False
  s.run(DT)
  before = s.c._cap_out
  s.enabled, s.set = True, 40
  s.run(DT)
  assert s.c._cap_out == pytest.approx(before - DT * sa.CAP_SLEW)
  s.run(DT)
  assert s.c._cap_out == pytest.approx(40 * MPH - DT * sa.CAP_SLEW)


@pytest.mark.parametrize("standby_set", [0.001, 30])
def test_standby_does_not_touch_the_ramp(monkeypatch, standby_set):
  s = Sim(monkeypatch, 60, 75)
  s.limit = 45
  s.run(5)
  before = s.c._cap_out
  s.enabled, s.set = False, standby_set
  s.run(1)
  assert s.c._cap_out == pytest.approx(before - sa.CAP_SLEW * 1.0)


def test_a_set_under_the_target_takes_the_ramp_to_the_target_not_lower(monkeypatch):
  s = Sim(monkeypatch, 60, 75)
  s.limit = 45
  s.run(5)
  s.enabled = False
  s.run(DT)
  s.enabled, s.set = True, 50
  for _ in range(100):
    s.run(DT)
    assert s.c._cap_out >= 56.25 * MPH - 1e-6


def test_stock_acc_never_restores_above_a_driver_set_minus_in_the_ramp(monkeypatch):
  """The Lightning: 75 set, police cap 60. The driver presses SET- to 64 half a second into the ramp. After the police is gone the
  restore may not go above his 64. (The reviewer's example: moving the ramp to the set here made it restore to 75.)"""
  s = Sim(monkeypatch, 55, 75, op_long=False)
  s.police = POLICE
  while s.c._cap_out is None:
    s.run(DT)
  s.run(0.5)
  s.set = 64
  s.run(5)
  s.police = None
  s.run(6)
  taps = [v for k, v in s.pubs if k == "SpeedAdjustTarget"]
  assert any(v and v.get("dir") != "inc" for v in taps), "the slowdown must really have been commanded"
  assert max([v["target"] for v in taps if v.get("dir") == "inc"], default=0.0) <= 64 * MPH + 0.01
