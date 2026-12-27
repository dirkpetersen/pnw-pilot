"""port0113: the lead that selfdrived gives to the auto-resume brain, read from a real radarState."""
from types import SimpleNamespace as NS

import pytest

from opendbc.car.structs import car
from openpilot.cereal import messaging
from openpilot.selfdrive.selfdrived import selfdrived


@pytest.fixture
def step(monkeypatch):
  sd = selfdrived.SelfdriveD(CP=car.CarParams.new_message(brand="ford", carFingerprint="FORD_F_150_LIGHTNING_MK1"))
  seen, logged = [], []

  class Seen(Exception):
    pass

  def update(inputs):
    seen.append(inputs)
    raise Seen   # only the inputs are tested

  sd.mads_resume = NS(update=update)
  monkeypatch.setattr(selfdrived.cloudlog, "exception", lambda msg, *a, **k: logged.append(msg))

  def run(radar):
    sd.sm.data["radarState"], sd.sm.alive["radarState"], sd.sm.valid["radarState"] = radar, True, True
    sd._mads_resume_step(car.CarState.new_message())
    return seen[-1]
  return run, logged


@pytest.mark.parametrize("present", [True, False])
def test_lead_reaches_the_brain(step, present):
  run, _ = step
  msg = messaging.new_message("radarState")
  msg.radarState.leadOne = {"present": present, "dRel": 20., "vLead": 5.}
  got = run(msg.as_reader().radarState)
  assert (got.has_lead, got.d_rel, got.v_lead) == ((True, 20., 5.) if present else (False, None, None))


def test_unreadable_lead_is_unknown_and_logged_once(step):
  run, logged = step
  assert run(None).has_lead is None and run(None).has_lead is None
  assert len([m for m in logged if "leadOne" in m]) == 1
