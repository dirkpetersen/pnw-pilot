"""usshold3pnw: while the car stands and its front centre ultrasonic sensors see something close, it does not start by itself (docs/pnw/USSHOLD2PNW.md).
It holds a stop and never makes one: nothing here acts on a moving car. The accelerator always wins. The idea and the signal: GitHub user davidadamjeff.
Pure logic, no I/O except cloudlog on a change."""
import math

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.ces_pnw.green_light import GL_MOVING_V
from openpilot.selfdrive.controls.lib.stopgo_pnw import MIN_MODEL_PROB

HOLD_M = 4.5       # m: the end of the range. Behind a standing car at up to 4.6 m by radar they saw it in 99.7 % of 8805 values
CLEAR_S = 0.5      # s: no start before they see nothing for so long
LEAVE_V = 0.3      # m/s: a car ahead that drives off is no reason to wait. Standing it was at most 0.27 (CAM_V in autostart_pnw)
LEAVE_MATCH_M = 2.5  # m: ... if it is what the sensors see: standing the radar says 0.1 to 0.2 m more, and up to 2.1 m more while it leaves
LEAVE_S = 3.0      # s: and for so long after that, if the radar loses it then: it was out of their range after 0.8 to 3.0 s
STUCK_V, STUCK_S = 5.0, 30.0   # m/s, s: something close for so long at speed without one free value is dirt or a fault. Spray on a highway: up to 23 s


class SonarHold:
  def __init__(self):
    self.near = False          # something is there now
    self.hold = False          # no start now
    self.d = math.nan          # m, inf = nothing, NaN = no message
    self.clear_s = math.inf    # since the last tick with `near`
    self.left_s = math.inf     # since the car ahead was last seen to drive off
    self.stuck_s = 0.0
    self.blocked = False       # this hold kept the car from a start
    self.n = 0                 # ... count

  @property
  def stuck(self) -> bool:
    return self.stuck_s >= STUCK_S

  def step(self, active: bool, v_ego: float, d: float, lead, dt: float) -> bool:
    """active: openpilot drives and nobody presses the accelerator. d: m, inf = nothing, NaN = no message. lead: radarState.leadOne, None = no message."""
    self.d = d
    thing = d < HOLD_M         # False for NaN
    was = self.stuck
    if d >= HOLD_M:
      self.stuck_s = 0.0
    elif thing and v_ego > STUCK_V:
      self.stuck_s += dt
    if self.stuck != was:
      cloudlog.warning("usshold3pnw: the front sensors " + (f"say {d:.2f} m all the time at speed: they hold no start" if self.stuck else "work again"))

    self.left_s += dt
    if thing and lead is not None and lead.present and lead.modelProb >= MIN_MODEL_PROB and lead.dRel <= d + LEAVE_MATCH_M:
      self.left_s = 0.0 if lead.vLead >= LEAVE_V else math.inf   # inf: it stands again

    may = active and v_ego <= GL_MOVING_V and self.left_s >= LEAVE_S
    self.near = may and thing and not self.stuck
    self.clear_s = 0.0 if self.near else self.clear_s + dt if may else math.inf
    self.hold = self.clear_s < CLEAR_S - 1e-6
    self.blocked = self.blocked and self.hold
    return self.hold

  def plan(self, a: float, stop: bool) -> tuple[float, bool]:
    """The plan while it holds: still a stop, with no more braking than the plan's own."""
    if not self.hold:
      return a, stop
    if not stop and not self.blocked:
      self.blocked, self.n = True, self.n + 1
      cloudlog.event("sonar_hold", d=round(self.d, 2), a=round(float(a), 2))
    return min(a, 0.0), True

  def status(self) -> dict:
    # JSON has no inf: 99 = they see nothing, None = no message
    return {"d": None if math.isnan(self.d) else round(min(self.d, 99.), 2), "hold": self.hold, "block": self.blocked, "n": self.n, "stuck": self.stuck}
