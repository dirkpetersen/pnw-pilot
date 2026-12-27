import gc
import os
import pytest

from openpilot.common.hardware import COMMA_HARDWARE
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.common.test import OpenpilotTestCase, clean_env
from openpilot.system.manager import manager

# same as IGNORED in tools/test_runner.py
collect_ignore = [
  "openpilot/selfdrive/test/process_replay/test_processes.py",
  "openpilot/tools/sim",
]


@pytest.fixture(scope="function", autouse=True)
def openpilot_function_fixture(request):
  if isinstance(request.instance, OpenpilotTestCase):
    yield  # it makes its own prefix in run()
    return

  with clean_env():
    # setup a clean environment for each test
    with OpenpilotPrefix():
      prefix = os.environ["OPENPILOT_PREFIX"]

      yield

      # ensure the test doesn't change the prefix
      assert os.environ.get("OPENPILOT_PREFIX") == prefix

    # cleanup any started processes
    manager.manager_cleanup()

    # some processes disable gc for performance, re-enable here
    if not gc.isenabled():
      gc.enable()
      gc.collect()


# If you use setUpClass, the environment variables won't be cleared properly,
# so we need to hook both the function and class pytest fixtures
@pytest.fixture(scope="class", autouse=True)
def openpilot_class_fixture():
  with clean_env():
    yield


def pytest_collection_modifyitems(items):
  if not COMMA_HARDWARE:
    for item in items:
      if "tici" in item.keywords:
        item.add_marker(pytest.mark.skip(reason="Skipping tici test on PC"))
