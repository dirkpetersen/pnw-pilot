"""fullstop3pnw: no "California stop". When the model alone brings the car down to walking pace and then wants to drive on, the car first stops
completely, stands for a second, and then drives off slowly by itself, if the model still wants to go (docs/pnw/FULLSTOP2PNW.md).
Pure logic, no I/O except cloudlog.event on a change."""
import math

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.ces_pnw.green_light import GL_MOVING_V
from openpilot.selfdrive.controls.lib.autostart_pnw import MODEL_BRAKE_A, PATH_GO_M, PATH_GO_S

DROVE_V = 5.0       # m/s: one stop for each time that openpilot drove faster than this
WALK_V = 2.0        # m/s: slower than this is a rolling stop. The three in our logs had 0.4 to 1.6 as their slowest speed
ROLL_S = 0.15       # s: the model's plan does not end in a stop for so long: it rolls on. One tick of that comes before many real stops
STOP_A = -0.7       # m/s^2: the braking of the last metres, 2.9 m from WALK_V. The model itself had -0.9 to -1.5 just before
STOP_V = 0.3        # m/s: under this LongControl's stop ramp does the rest
STOP_MAX_S = 8.0    # s: from WALK_V it takes about 3 s
RAMP = 2.0          # m/s^3: from the model's plan to STOP_A
LEAD_M = 20.0       # m: a car ahead nearer than this ...
LEAD_CLEAR_S = 1.0  # s: ... now or this short ago: following traffic is not our case
MAX_STEER = 45.0    # deg: in a turn the car is slow because of the turn, or already in the crossing
HOLD_S = 1.0        # s: it stands for this long
WAIT_S = 3.0        # s: after HOLD_S the model must want to go within this time, else the stop is as every other one
GO_A = 0.7          # m/s^2: the start. The green light start has 1.0. With 0.13 to 0.25 the Tesla did not move (2026-12-28)
GO_CAP_SLOPE = 0.5  # 1/s: from WALK_V on the start may be this much stronger for each m/s, 2.2 m/s^2 at DROVE_V, where the state ends


class FullStop:
  def __init__(self):
    self.state = ""        # "", "stop", "hold", "go"
    self.used = True       # nothing to do until openpilot drove faster than DROVE_V
    self.t = 0.0
    self.open_s = 0.0      # the model wants to go, without a break
    self.roll_s = 0.0      # the plan does not end in a stop
    self.lead_s = math.inf # since the last car near ahead
    self.a = 0.0
    self.n = 0
    self.end = ""

  def _to(self, state: str, why: str, v_ego: float) -> None:
    if state != self.state:
      cloudlog.event("full_stop", state=state or "end", why=why, v_ego=round(float(v_ego), 2), dur=round(self.t, 2))
      self.state, self.end, self.t = state, "" if state else why, 0.0

  def off(self, a_plan: float, stop: bool, v_ego: float, why: str = "off") -> tuple[float, bool]:
    """Not ours: openpilot does not drive, a message is missing, or a pedal is pressed. This stop then stays the driver's."""
    self.used = True
    self._to("", why, v_ego)
    return a_plan, stop

  def step(self, driver: bool, v_ego: float, steer: float, lead_d: float, a_model: float, stop: bool, path_end: float, a_plan: float,
           a_mpc: float, a_last: float, dt: float) -> tuple[float, bool]:
    """driver: gas or brake. lead_d: m to the car ahead, inf = none. stop, a_plan: today's plan. a_mpc: the ceiling of a start.
    a_last: the plan of the last tick. path_end: m, NaN = not known. -> (accel, shouldStop) in place of today's plan."""
    self.t += dt
    if driver or not all(map(math.isfinite, (v_ego, a_model, a_plan, a_mpc))):
      return self.off(a_plan, stop, v_ego, "driver" if driver else "noNumber")
    self.lead_s = 0.0 if lead_d < LEAD_M else self.lead_s + dt
    goes = not stop and a_model > MODEL_BRAKE_A and a_plan > 0. and path_end >= PATH_GO_M
    self.open_s = self.open_s + dt if goes else 0.0
    self.roll_s = self.roll_s + dt if path_end >= PATH_GO_M or a_model > 0. else 0.0

    if v_ego > DROVE_V:
      self.used = False
      self._to("", "drives", v_ego)
    elif self.state == "" and not self.used and v_ego < WALK_V:
      if v_ego <= GL_MOVING_V:
        self.used = True   # the model stopped by itself
      elif self.roll_s >= ROLL_S - 1e-6 and self.lead_s >= LEAD_CLEAR_S and abs(steer) < MAX_STEER:
        self.used, self.n, self.a = True, self.n + 1, a_last
        self._to("stop", "rolls", v_ego)

    if self.state == "stop":
      if v_ego <= GL_MOVING_V:
        self._to("hold", "stands", v_ego)
      elif self.t >= STOP_MAX_S:
        cloudlog.error(f"fullstop3pnw: the car still rolls with {v_ego:.2f} m/s after {STOP_MAX_S:.0f} s, given up")
        self._to("", "time", v_ego)
    elif self.state == "hold" and self.t >= HOLD_S:
      if self.open_s >= PATH_GO_S - 1e-6:
        self._to("go", "modelGoes", v_ego)
      elif self.t >= HOLD_S + WAIT_S:
        self._to("", "modelStays", v_ego)
    elif self.state == "go" and stop and v_ego <= GL_MOVING_V:
      self._to("", "modelStops", v_ego)   # the next start is not ours

    if self.state == "stop":
      self.a = max(self.a - RAMP * dt, STOP_A)
      return min(a_plan, self.a), stop or v_ego < STOP_V
    if self.state == "hold" and self.t < HOLD_S:
      return min(a_plan, STOP_A), True
    if self.state in ("hold", "go"):
      if self.state == "go" and v_ego < WALK_V and self.open_s >= PATH_GO_S - 1e-6:
        a_plan = max(a_plan, GO_A)
      a_plan = min(a_plan, a_mpc, max(GO_A, GO_A + GO_CAP_SLOPE * (v_ego - WALK_V)))
    return a_plan, stop

  def status(self) -> dict:
    return {"state": self.state, "n": self.n, "end": self.end}
