"""autostart2pnw: the Lightning with openpilot longitudinal starts by itself from a stop (docs/pnw/AUTOSTART2PNW.md).

A GO replaces the model's stop for some seconds, so that a flicker of the model does not keep the truck standing. The MPC stays the ceiling. It starts by
  green / lead: the detector of the green light alert (GreenLightDetector) fires, also when the ding itself is held back by its cooldown;
  leadAgree:    the camera's lead that we stood behind drives off (StopGoHandoff) and Ford's own lead object (0x3D7) drives off too.
Pure logic, no I/O except cloudlog.event at the start and end of a GO.
"""
import math

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.ces_pnw.green_light import GL_EV_GREEN, GL_EV_LEAD, GL_FIRED, GreenLightDetector
from openpilot.selfdrive.controls.lib.stopgo_pnw import ACCEL_CAP, REARM_V, RELEASE_V, START_V

GO_MAX_S = 4.0         # s: a GO lasts at most this long, or until RELEASE_V (1.3 m/s)
GO_ACCEL = 0.6         # m/s^2: the least accel of a green / lead GO (gentle_launch_accel at 0 m/s has the same value)
MODEL_BRAKE_A = -0.3   # m/s^2: a model accel below this ends a GO
FORD_GAIN = 0.5        # m: Ford's object is this much further away than its nearest in this stop: it leaves
FORD_JUMP = 2.0        # m in one planner tick: another object
FORD_OFFSET = (-1.5, 3.0)   # m: Ford's distance minus the camera's, measured 1 to 2


class AutoStart:
  def __init__(self):
    self.detector = GreenLightDetector()
    self.path: str | None = None    # what the running GO started by
    self.t = 0.0
    self.used = False               # one GO per stop: until REARM_V, the driver's gas or openpilot off
    self.n = 0
    self.last: str | None = None
    self.end = ""                   # why the last GO ended
    self.why = ""                   # why there is no GO now
    self.ford: float | None = None  # m, Ford's object
    self._ford_ref = math.nan

  def event(self, dt, v_ego, gas, model_stop, end_x, lead) -> str | None:
    has = bool(lead.status)
    fired = self.detector.state == GL_FIRED
    ev = self.detector.update(dt, v_ego, gas, model_stop, end_x, has, lead.dRel if has else 0., lead.vLead if has else 0.)
    if ev is None and not fired and self.detector.state == GL_FIRED:   # a "lead" whose ding is held back by the cooldown
      ev = GL_EV_LEAD
    return ev if ev in (GL_EV_GREEN, GL_EV_LEAD) else None

  def ford_leaves(self, ford: float, cam: float, v_ego: float) -> bool:
    """ford: m, NaN = no object. True = it drives off, near where the camera sees the lead."""
    last, self.ford = self.ford, ford if math.isfinite(ford) else None
    if self.ford is None or v_ego >= START_V:
      self._ford_ref = math.nan
      return False
    if last is None or abs(ford - last) > FORD_JUMP or not self._ford_ref <= ford:   # not <=: NaN too
      self._ford_ref = ford
    return ford - self._ford_ref >= FORD_GAIN and FORD_OFFSET[0] <= ford - cam <= FORD_OFFSET[1]

  def step(self, active, stale, v_ego, event, gate_on, ford_ok, brake, gas, force_decel, a_model, a_mpc, stop_mpc, dt) -> float | None:
    """-> the least accel to ask for (the MPC still limits it), None = no GO: today's plan."""
    if not active or gas or v_ego > REARM_V:
      self.used = False
    block = ("off" if not active else "gas" if gas else "brake" if brake else "forceDecel" if force_decel else "stale" if stale else
             "released" if not v_ego < RELEASE_V else "mpc" if stop_mpc or not a_mpc >= 0. else "modelBrakes" if not a_model >= MODEL_BRAKE_A else "")
    if self.path is not None:
      self.t += dt
      end = block or ("time" if self.t >= GO_MAX_S else "leadGate" if self.path == "leadAgree" and not gate_on else "")
      if end:
        self.stop(end, v_ego)
    else:
      path = event or ("leadAgree" if gate_on and ford_ok else None)
      self.why = block or ("used" if self.used else "moving" if v_ego >= START_V else "" if path else
                           "" if not gate_on else "noFordObject" if self.ford is None else "fordNotLeaving")
      if path and not self.why:
        self.path, self.last, self.t, self.used, self.n, self.end = path, path, 0., True, self.n + 1, ""
        cloudlog.event("auto_start", on=True, path=path, ford=self.ford, a_mpc=round(float(a_mpc), 2), a_model=round(float(a_model), 2))
    if self.path is None:
      return None
    return ACCEL_CAP if self.path == "leadAgree" else GO_ACCEL

  def stop(self, end: str, v_ego: float = math.nan) -> None:
    if self.path is not None:
      cloudlog.event("auto_start", on=False, path=self.path, why=end, dur=round(self.t, 2), v_ego=round(float(v_ego), 2))
      self.path, self.end = None, end

  def status(self) -> dict:
    return {"go": self.path, "last": self.last, "n": self.n, "end": self.end, "why": self.why,
            "ford": None if self.ford is None else round(self.ford, 1)}


def go_plan(floor: float, a_e2e: float, a_mpc: float, stop_mpc: bool):
  """The plan of a GO -> (a_target, should_stop, e2e_binds): the model may ask for more than the floor, the MPC limits both."""
  a = max(a_e2e, floor)
  return min(a_mpc, a), bool(stop_mpc), a_e2e >= floor and a_e2e < a_mpc
