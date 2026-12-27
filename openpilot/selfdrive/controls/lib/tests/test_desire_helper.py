"""nudgelesshighway2pnw unit tests — highway/freeway gate on the AUTO (nudgeless) lane-change path.

Driver report: a family member flipped the turn signal to make an ordinary CITY turn and openpilot
auto-lane-changed into cross-traffic. These tests lock in the fix:
  on_highway = (MapHighwayClass in FREEWAY_CLASSES, if its bridged write-ts is FRESH) OR speed-armed
and that it gates ONLY the auto (no-touch) path — the manual steering-torque nudge is untouched and
must still work on any road, including a city street.

Also locks in the two fail-review fixes:
  FIX 1: a dead/stalled mapd must not latch a stale freeway class forever (freshness check on the
         bridged MapHighwayClassTs write-timestamp).
  FIX 2: the auto-lane-change timer only accumulates DURING on_highway (not just checked once it
         crosses the delay) -- a momentary on_highway blip can't fire a timer that armed off-highway.

Params/mem-params are fully mocked (never touch real /data/params or /dev/shm/params) so these tests
run standalone regardless of what's baked into the local params_pyx.so build.
"""
import time

import openpilot.common.params as params_module
import openpilot.selfdrive.controls.lib.desire_helper as dh_module
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_helper import (
  AUTO_LANE_CHANGE_DELAY, MAP_CLASS_TTL_S, DesireHelper, LaneChangeState,
)

V35 = 35 * CV.MPH_TO_MS   # city arterial, above LANE_CHANGE_SPEED_MIN, below the highway speed floor
V30 = 30 * CV.MPH_TO_MS   # moderate speed, below the highway speed floor -- must rely on map class
V44 = 44 * CV.MPH_TO_MS   # one mph below the speed floor -- boundary case, must still be blocked
V50 = 50 * CV.MPH_TO_MS   # above HIGHWAY_MIN_SPEED (45 mph) -- speed floor alone must allow auto


class _CP:
  def __init__(self, brand="tesla", fp=""):
    self.brand = brand
    self.carFingerprint = fp


class _NoopParams:
  """Stand-in used only to get DesireHelper.__init__ past its Params()/mem-Params construction
  without touching real params (this dev host's params_pyx.so may not even have NudgeForLaneChange
  baked in). Overwritten immediately after construction with the real per-test fakes below."""
  def __init__(self, *a, **k):
    pass

  def get_bool(self, *a, **k):
    return False

  def get(self, *a, **k):
    return None


class _Params:
  """Fake of the on-disk Params() the toggle is read from."""
  def __init__(self, nudge_required=False):
    self._nudge_required = nudge_required

  def get_bool(self, key):
    if key == "NudgeForLaneChange":
      return self._nudge_required
    return False


_UNSET = object()  # sentinel: "compute the ts from ts_age normally" vs. an explicit override (incl. None)


class _FakeMem:
  """Fake of the /dev/shm/params mem-Params mapd bridges MapHighwayClass (+ its bridged write-ts,
  MapHighwayClassTs) into. `ts_age` is how many seconds old the bridged write-ts should read as --
  0.0 (default) = fresh/just-written; > MAP_CLASS_TTL_S simulates a dead/stalled mapd (FIX 1);
  negative simulates a ts AHEAD of time.monotonic() (Gemini re-review). `ts_value`, if given,
  overrides the computed ts string entirely -- None simulates the key being absent/unset, a
  non-numeric string simulates a corrupted read (both exercise the reader's fail-safe parsing)."""
  def __init__(self, highway_class="", ts_age=0.0, ts_value=_UNSET):
    self.highway_class = highway_class
    self._ts = time.monotonic() - ts_age
    self._ts_value = ts_value

  def get(self, key, return_default=True):
    if key == "MapHighwayClass":
      return self.highway_class
    if key == "MapHighwayClassTs":
      return self._ts_value if self._ts_value is not _UNSET else str(self._ts)
    return None


class _CS:
  def __init__(self, v_ego, left_blinker=False, right_blinker=False, steering_pressed=False,
               steering_torque=0.0, left_blindspot=False, right_blindspot=False):
    self.vEgo = v_ego
    self.leftBlinker = left_blinker
    self.rightBlinker = right_blinker
    self.steeringPressed = steering_pressed
    self.steeringTorque = steering_torque
    self.leftBlindspot = left_blindspot
    self.rightBlindspot = right_blindspot


def _dh(monkeypatch, highway_class="", nudge_required=False, brand="tesla", fp="", ts_age=0.0, mem=None):
  # __init__ constructs both self.params = Params() and (locally) mem-Params("/dev/shm/params");
  # patch both call sites to the no-op so construction can't blow up on this host, then swap in the
  # real per-test fakes below.
  monkeypatch.setattr(dh_module, "Params", _NoopParams)
  monkeypatch.setattr(params_module, "Params", _NoopParams)
  d = DesireHelper(CP=_CP(brand, fp))
  d.params = _Params(nudge_required)
  d.nudgeless_lane_change = d.nudgeless_supported and not nudge_required
  if mem is not None:
    # explicit fake supplied (e.g. a raw/overridden ts) -- leave the __init__ defaults ("" / -1e9) in
    # place so the test exercises the REAL periodic-read/parse path (_run must run >= 10 ticks, the
    # 0.5s refresh cadence, for this to matter) instead of the immediate-prime shortcut below.
    d.mem_params = mem
    return d
  d.mem_params = _FakeMem(highway_class, ts_age)
  d._map_highway_class = highway_class          # prime immediately -- skip the ~0.5s (10-cycle) read cadence
  d._map_class_ts = time.monotonic() - ts_age    # matches the fake's own bridged write-ts
  return d


def _run(d, cs, seconds, lane_change_prob=0.0):
  for _ in range(int(round(seconds / DT_MDL))):
    d.update(cs, True, lane_change_prob)
  return d.lane_change_state


def _stays_pre(d, cs, seconds, left_edge=False, right_edge=False):
  """True if the state is preLaneChange on EVERY tick. A "blocks auto" test must check every tick, not the final state:
  with lane_change_prob 0 a change that did start wrongly finishes and falls back to preLaneChange within ~1.5 s."""
  states = []
  for _ in range(int(round(seconds / DT_MDL))):
    d.update(cs, True, 0.0, left_edge, right_edge)
    states.append(d.lane_change_state)
  return all(st == LaneChangeState.preLaneChange for st in states)


def test_nudgeless_supported_on_tesla(monkeypatch):
  d = _dh(monkeypatch)
  assert d.nudgeless_supported
  assert d.nudgeless_lane_change


# (a) low-speed city, blocked -----------------------------------------------------------------

def test_city_residential_class_blocks_auto(monkeypatch):
  d = _dh(monkeypatch, highway_class="residential")
  cs = _CS(V35, left_blinker=True)
  assert _stays_pre(d, cs, 3.0)  # well past AUTO_LANE_CHANGE_DELAY; never reaches laneChangeStarting via auto


def test_city_unknown_class_blocks_auto(monkeypatch):
  # fail-safe: no map data at all (mapd not running / stale) still must not auto-change on a city street
  d = _dh(monkeypatch, highway_class="")
  cs = _CS(V35, left_blinker=True)
  assert _stays_pre(d, cs, 3.0)


# (b) freeway class allows auto ----------------------------------------------------------------

def test_freeway_class_allows_auto_below_speed_floor(monkeypatch):
  d = _dh(monkeypatch, highway_class="motorway")
  cs = _CS(V30, left_blinker=True)  # above LANE_CHANGE_SPEED_MIN, below HIGHWAY_MIN_SPEED
  state = _run(d, cs, AUTO_LANE_CHANGE_DELAY + 0.2)
  assert state == LaneChangeState.laneChangeStarting


def test_trunk_class_also_allows_auto(monkeypatch):
  d = _dh(monkeypatch, highway_class="trunk")
  cs = _CS(V30, left_blinker=True)
  state = _run(d, cs, AUTO_LANE_CHANGE_DELAY + 0.2)
  assert state == LaneChangeState.laneChangeStarting


def test_motorwaylink_class_allows_auto(monkeypatch):
  d = _dh(monkeypatch, highway_class="motorwayLink")
  cs = _CS(V30, left_blinker=True)
  state = _run(d, cs, AUTO_LANE_CHANGE_DELAY + 0.2)
  assert state == LaneChangeState.laneChangeStarting


def test_trunklink_class_allows_auto(monkeypatch):
  d = _dh(monkeypatch, highway_class="trunkLink")
  cs = _CS(V30, left_blinker=True)
  state = _run(d, cs, AUTO_LANE_CHANGE_DELAY + 0.2)
  assert state == LaneChangeState.laneChangeStarting


# (c) high speed allows auto regardless of (unknown) class -------------------------------------

def test_high_speed_allows_auto_with_unknown_class(monkeypatch):
  d = _dh(monkeypatch, highway_class="")
  cs = _CS(V50, left_blinker=True)
  state = _run(d, cs, AUTO_LANE_CHANGE_DELAY + 0.2)
  assert state == LaneChangeState.laneChangeStarting


def test_44mph_unknown_class_still_blocked(monkeypatch):
  # one mph below the speed floor, no map data -- the boundary must still be blocked, not allowed
  d = _dh(monkeypatch, highway_class="")
  cs = _CS(V44, left_blinker=True)
  assert _stays_pre(d, cs, 3.0)


# (d) blindspot still blocks, even on a highway -------------------------------------------------

def test_blindspot_blocks_auto_on_highway(monkeypatch):
  d = _dh(monkeypatch, highway_class="motorway")
  cs = _CS(V50, left_blinker=True, left_blindspot=True)
  assert _stays_pre(d, cs, AUTO_LANE_CHANGE_DELAY + 0.5)


def test_blindspot_clearing_needs_the_full_delay(monkeypatch):
  # the timer must not run while the blind spot is occupied: once it clears, a full AUTO_LANE_CHANGE_DELAY is needed
  d = _dh(monkeypatch, highway_class="motorway")
  assert _stays_pre(d, _CS(V50, left_blinker=True, left_blindspot=True), 2.0)
  cs = _CS(V50, left_blinker=True)
  assert _stays_pre(d, cs, AUTO_LANE_CHANGE_DELAY - 0.1)
  assert _run(d, cs, 0.3) == LaneChangeState.laneChangeStarting


# (e) manual torque-nudge path is untouched, works on a city street -----------------------------

def test_manual_nudge_works_on_city_street(monkeypatch):
  d = _dh(monkeypatch, highway_class="residential")
  cs = _CS(V35, left_blinker=True, steering_pressed=True, steering_torque=1.0)
  d.update(cs, True, 0.0)  # rising blinker edge -> preLaneChange
  assert d.lane_change_state == LaneChangeState.preLaneChange
  d.update(cs, True, 0.0)  # torque nudge evaluated -> laneChangeStarting, gate not consulted
  assert d.lane_change_state == LaneChangeState.laneChangeStarting


def test_manual_nudge_works_at_low_speed_offset_city_no_map(monkeypatch):
  # same as above but with no map data at all -- still must not block the manual nudge
  d = _dh(monkeypatch, highway_class="")
  cs = _CS(V35, left_blinker=True, steering_pressed=True, steering_torque=1.0)
  d.update(cs, True, 0.0)
  d.update(cs, True, 0.0)
  assert d.lane_change_state == LaneChangeState.laneChangeStarting


# toggle OFF (nudge required) -- gate is irrelevant, auto path never fires at all ---------------

def test_nudge_required_never_auto_even_on_highway(monkeypatch):
  d = _dh(monkeypatch, highway_class="motorway", nudge_required=True)
  cs = _CS(V50, left_blinker=True)
  assert _stays_pre(d, cs, AUTO_LANE_CHANGE_DELAY + 0.5)


# FIX 1 regression -- a dead/stalled mapd must not latch a stale freeway class ------------------

def test_stale_class_treated_as_unknown(monkeypatch):
  # The cached string still reads "motorway" (mapd's last good report before it died/stalled), but
  # its bridged write-timestamp is older than MAP_CLASS_TTL_S -- exiting a freeway onto a city street
  # with mapd wedged must NOT re-enable the auto path off the last-known class. City low speed with a
  # STALE "motorway" reading must be blocked exactly like an unknown class would be.
  d = _dh(monkeypatch, highway_class="motorway", ts_age=MAP_CLASS_TTL_S + 1.0)
  cs = _CS(V35, left_blinker=True)
  assert _stays_pre(d, cs, 3.0)


def test_fresh_class_just_under_ttl_still_allows_auto(monkeypatch):
  # sanity check the freshness window itself isn't overtightened -- a class reported just under the
  # TTL must still count.
  d = _dh(monkeypatch, highway_class="motorway", ts_age=MAP_CLASS_TTL_S - 1.0)
  cs = _CS(V30, left_blinker=True)
  state = _run(d, cs, AUTO_LANE_CHANGE_DELAY + 0.2)
  assert state == LaneChangeState.laneChangeStarting


# FIX 2 regression -- the timer must not pre-arm off-highway and fire on a momentary on_highway blip --

def test_timer_does_not_prime_off_highway(monkeypatch):
  d = _dh(monkeypatch, highway_class="")  # unknown class, no map data -- off-highway at city speed
  cs_city = _CS(V35, left_blinker=True)

  # Hold the blinker off-highway well past AUTO_LANE_CHANGE_DELAY. Under the pre-fix code the timer
  # would accumulate unconditionally here and sit fully armed; with FIX 2 it must stay at 0.
  assert _stays_pre(d, cs_city, AUTO_LANE_CHANGE_DELAY + 0.3)
  assert d.auto_lane_change_timer == 0.0

  # Flip on_highway true for exactly ONE tick (e.g. a momentary speed blip to the floor). A single
  # 0.05 s tick is nowhere near a full continuous AUTO_LANE_CHANGE_DELAY hold, so this must NOT
  # immediately auto-start the lane change.
  cs_blip = _CS(V50, left_blinker=True)
  d.update(cs_blip, True, 0.0)
  assert d.lane_change_state == LaneChangeState.preLaneChange

  # Back off-highway -- still blocked, timer resets again.
  d.update(cs_city, True, 0.0)
  assert d.lane_change_state == LaneChangeState.preLaneChange
  assert d.auto_lane_change_timer == 0.0


def test_timer_fires_after_continuous_on_highway_hold(monkeypatch):
  # Companion to the above: once on_highway holds CONTINUOUSLY for the full delay, auto still works
  # normally (the fix doesn't just block everything).
  d = _dh(monkeypatch, highway_class="motorway")
  cs = _CS(V30, left_blinker=True)
  state = _run(d, cs, AUTO_LANE_CHANGE_DELAY + 0.2)
  assert state == LaneChangeState.laneChangeStarting


# Gemini re-review -- bound the freshness age both ways -----------------------------------------
# These three exercise the REAL periodic-read/parse path (mem=... skips the immediate-prime
# shortcut in _dh(), so _run() must cross the ~0.5s/10-cycle refresh cadence for the fake's value
# to actually be read and parsed).

def test_future_ts_rejected(monkeypatch):
  # A bridged ts AHEAD of time.monotonic() -- a negative age -- must NOT be trusted as fresh. Only
  # reachable in practice via the Darwin/sim on-disk mem_params fallback (a real /dev/shm tmpfs ts
  # can't outlive the reboot that resets time.monotonic()), but the age bound must hold unconditionally.
  future_ts = str(time.monotonic() + 100.0)
  mem = _FakeMem(highway_class="motorway", ts_value=future_ts)
  d = _dh(monkeypatch, mem=mem)
  cs = _CS(V35, left_blinker=True)
  assert _stays_pre(d, cs, 3.0)


def test_absent_ts_with_class_present(monkeypatch):
  # MapHighwayClass reads "motorway" but MapHighwayClassTs is missing/unset (None) -- e.g. an old
  # mapd_configd build that bridges the class without the new ts field. Fail-safe: treated as unknown.
  mem = _FakeMem(highway_class="motorway", ts_value=None)
  d = _dh(monkeypatch, mem=mem)
  cs = _CS(V35, left_blinker=True)
  assert _stays_pre(d, cs, 3.0)


def test_unparseable_ts(monkeypatch):
  # A corrupted/non-numeric ts must hit the float() parse-exception path and fail safe, not raise.
  mem = _FakeMem(highway_class="motorway", ts_value="not-a-number")
  d = _dh(monkeypatch, mem=mem)
  cs = _CS(V35, left_blinker=True)
  assert _stays_pre(d, cs, 3.0)


# lcengage2pnw: engage edge cases, ported from commaai 8201ea417 (wheel held through engage) and 4532320fb (blinker held
# through engage). A blinker that was on while lateral was not active permits a nudge only, never the auto change.

def _steps(d, cs, seconds, lateral_active=True, left_edge=False):
  for _ in range(int(round(seconds / DT_MDL))):
    d.update(cs, lateral_active, 0.0, left_edge=left_edge)
  return d.lane_change_state


def test_wheel_held_through_engage_is_not_a_nudge(monkeypatch):
  d = _dh(monkeypatch, highway_class="residential", nudge_required=True)
  held = _CS(V35, left_blinker=True, steering_pressed=True, steering_torque=1.0)
  _steps(d, held, 0.5, lateral_active=False)
  assert _stays_pre(d, held, 1.0)  # still held: no lane change
  _steps(d, _CS(V35, left_blinker=True), DT_MDL)                  # driver releases the wheel
  assert _steps(d, held, 2 * DT_MDL) == LaneChangeState.laneChangeStarting  # a new press after engage is a nudge


def test_blinker_held_through_engage_enters_pre_lane_change(monkeypatch):
  d = _dh(monkeypatch, highway_class="residential", nudge_required=True)
  cs = _CS(V35, left_blinker=True)
  _steps(d, cs, 0.5, lateral_active=False)
  assert _steps(d, cs, DT_MDL) == LaneChangeState.preLaneChange


def test_blinker_held_through_engage_never_auto_changes_but_a_nudge_does(monkeypatch):
  # Fable review scenario A: the comfort blink after a manual lane change is still on when the driver engages on the
  # highway. No auto change; the driver can nudge, or cycle the blinker for an auto change.
  d = _dh(monkeypatch, highway_class="motorway")
  cs = _CS(V50, left_blinker=True)
  _steps(d, cs, 1.0, lateral_active=False)
  assert _stays_pre(d, cs, 3.0)
  assert _steps(d, _CS(V50, left_blinker=True, steering_pressed=True, steering_torque=1.0), DT_MDL) == LaneChangeState.laneChangeStarting


def test_blinker_cycled_after_engage_auto_changes_again(monkeypatch):
  d = _dh(monkeypatch, highway_class="motorway")
  cs = _CS(V50, left_blinker=True)
  _steps(d, cs, 1.0, lateral_active=False)
  _steps(d, cs, 1.0)
  _steps(d, _CS(V50), DT_MDL)  # blinker off
  assert _steps(d, cs, AUTO_LANE_CHANGE_DELAY + 0.2) == LaneChangeState.laneChangeStarting


def test_lat_drop_after_a_timed_out_change_does_not_rearm_auto(monkeypatch):
  # Fable review scenario B: a change times out (driver held the wheel), blinker still on, then a one-frame latActive drop
  d = _dh(monkeypatch, highway_class="motorway")
  cs = _CS(V50, left_blinker=True)
  _steps(d, _CS(V50), 0.5)
  assert _steps(d, cs, 1.0) == LaneChangeState.laneChangeStarting
  for _ in range(int(11 / DT_MDL)):
    d.update(cs, True, 1.0)  # the change never completes -> timeout
  assert d.lane_change_state == LaneChangeState.off
  _steps(d, cs, DT_MDL, lateral_active=False)
  assert _stays_pre(d, cs, 3.0)


def test_lat_drop_mid_change_does_not_restart_auto(monkeypatch):
  # Fable review scenario C: a one-frame latActive drop cancels a change; it must not start again by itself
  d = _dh(monkeypatch, highway_class="motorway")
  cs = _CS(V50, left_blinker=True)
  _steps(d, _CS(V50), 0.5)
  _steps(d, cs, 1.0)
  for _ in range(int(2 / DT_MDL)):
    d.update(cs, True, 1.0)
  assert d.lane_change_state == LaneChangeState.laneChangeStarting
  _steps(d, cs, DT_MDL, lateral_active=False)
  assert _stays_pre(d, cs, 3.0)


def test_blinker_held_through_engage_city_still_blocks_auto(monkeypatch):
  d = _dh(monkeypatch, highway_class="residential")
  cs = _CS(V35, left_blinker=True)
  _steps(d, cs, 1.0, lateral_active=False)
  assert _stays_pre(d, cs, 3.0)


def test_blinker_held_through_engage_road_edge_still_blocks_auto(monkeypatch):
  d = _dh(monkeypatch, highway_class="motorway")
  cs = _CS(V50, left_blinker=True)
  _steps(d, cs, 1.0, lateral_active=False)
  assert _stays_pre(d, cs, 3.0, left_edge=True)
