"""port0113: forceDecel as in 3devpnw, also in steering only mode (madsop2pnw). There the car has no speed control and does not slow
down, but the planner keeps Set Speed Assist and auto start off. The loud alert is in selfdrived/tests/test_dm_events_pnw.py."""
import ast
import pathlib
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls import controlsd

State = log.SelfdriveState.OpenpilotState


def force_decel(enabled, no_response, state):
  """controlsd's own expression."""
  tree = ast.parse(pathlib.Path(controlsd.__file__).read_text())
  expr, = [n.value for n in ast.walk(tree) if isinstance(n, ast.Assign) and ast.unparse(n.targets[0]) == "cs.forceDecel"]
  me = NS(sm={"driverMonitoringState": NS(noResponseForceDecel=no_response), "selfdriveState": NS(state=state)})
  return eval(compile(ast.Expression(expr), controlsd.__file__, "eval"), {"self": me, "CC": NS(enabled=enabled), "State": State})


@pytest.mark.parametrize("enabled, no_response, state, want", [
  (True, True, State.enabled, True),
  (True, False, State.enabled, False),
  (False, True, State.disabled, True),        # steering only
  (False, False, State.disabled, False),
  (True, False, State.softDisabling, True),
])
def test_force_decel(enabled, no_response, state, want):
  assert force_decel(enabled, no_response, state) is want
