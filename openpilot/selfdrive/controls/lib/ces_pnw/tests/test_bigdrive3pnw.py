"""bigdrive3pnw: while modelV2 is the big model's, CES and ICBM take the sharper curve of the two models. Through the real experimental_request()."""
import types

import pytest

from openpilot.cereal import messaging
from openpilot.selfdrive.controls.lib.ces_pnw import ces_pnw as m
from openpilot.selfdrive.controls.lib.ces_pnw.tests import test_curvedbtel2pnw as H

T = m.small_path.__globals__["ModelConstants"].T_IDXS
V = 25.


def fill(msg, names, k, reach=250.):
  rate, speed, x = names
  for name, values in ((rate, [k * V if 2. < t < 4. else 0. for t in T]), (speed, [V] * 33), (x, [reach * i / 32 for i in range(33)])):
    part, _, field = name.partition(".")
    setattr(getattr(msg, part) if field else msg, field or part, values)


class SM(dict):
  seen = valid = {"customReserved6": True}


@pytest.fixture
def signals(monkeypatch, tmp_path):
  """-> the signals that CES decides on, for (curvature of modelV2, curvature of the small model, its reach)."""
  got = []

  def ask(big, small, big_drives=True, sent_for=7, reach=250., truck=True):
    modelV2, own = messaging.new_message("modelV2").modelV2, messaging.new_message("customReserved6").customReserved6
    modelV2.big, modelV2.frameId, own.frameId, modelV2.orientationRate.t = big_drives, 7, sent_for, T
    fill(modelV2, ("orientationRate.z", "velocity.x", "position.x"), big)
    if big_drives:
      fill(own, ("smallRate", "smallSpeed", "smallX"), small, reach)
    real = m.CESController.experimental_request
    with monkeypatch.context() as mp:
      mp.setattr(m.CESController, "experimental_request", lambda self, cs, sm: real(self, cs, SM(sm | {"modelV2": modelV2, "customReserved6": own})))
      mp.setattr(m, "_signals_from", lambda *a, f=m._signals_from: got.append(f(*a)) or got[-1])
      fp, brand = (H.LIGHTNING, "ford") if truck else ("TESLA_MODEL_S_HW3", "tesla")
      H._drive(mp, tmp_path, fp, brand, not truck, yaw_of=lambda i: 0., cmd_of=lambda i: 0., ticks=3)
    assert got
    return types.SimpleNamespace(**got[-1])
  return ask


@pytest.mark.parametrize("truck", [True, False])
@pytest.mark.parametrize("big, small", [(.01, 0.), (0., .01), (.004, .01), (.01, -.004), (-.01, .004)])
def test_the_sharper_curve_of_the_two_counts(signals, truck, big, small):
  s, k = signals(big, small, truck=truck), max(big, small, key=abs)
  assert s.curve_lat_accel_vision == pytest.approx(k * V * V) and 2. < s.time_to_curve < 4.
  if truck:
    assert s.vis_k_max == pytest.approx(abs(k))


def test_icbm_sees_as_far_as_the_shorter_path(signals):
  assert signals(.01, .01, reach=90.).vis_reach == pytest.approx(90.) and signals(.01, .01, reach=400.).vis_reach == pytest.approx(250.)
  assert signals(.01, .01, reach=0.).vis_k_max is None, "one path that is not usable: no lead pacing, as with one model"


@pytest.mark.parametrize("kw", [{"big_drives": False}, {"sent_for": 6}])
def test_without_a_path_beside_it_modelv2_counts_alone(signals, kw):
  s = signals(.004, .01, **kw)
  assert s.curve_lat_accel_vision == pytest.approx(.004 * V * V) and s.vis_k_max == pytest.approx(.004)
