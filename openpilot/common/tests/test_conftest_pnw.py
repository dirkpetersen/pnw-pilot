import os

import pytest

from openpilot.common.hardware import PC
from openpilot.common.hardware.hw import Paths
from openpilot.common.test import OpenpilotTestCase

START_PREFIX = os.environ.get("OPENPILOT_PREFIX")


@pytest.mark.parametrize("n", [1, 2])
def test_pytest_style_test_has_its_own_prefix(n):
  prefix = os.environ["OPENPILOT_PREFIX"]
  assert prefix != START_PREFIX
  assert os.path.isdir(Paths.log_root()) and prefix in Paths.log_root()
  assert "CONFTEST_LEAK" not in os.environ
  os.environ["CONFTEST_LEAK"] = "1"  # the fixture must remove it again


@pytest.mark.tici
def test_tici_mark_is_skipped_on_a_pc():
  assert not PC


class TestUpstreamCase(OpenpilotTestCase):
  def test_has_its_own_prefix(self):
    assert os.environ["OPENPILOT_PREFIX"] != START_PREFIX
