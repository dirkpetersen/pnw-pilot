"""network2xnor: "Add Network Here" must read the position that mapd_configd writes, from the in-memory store."""
import json
from types import SimpleNamespace

import openpilot.system.ui.widgets.network as net


def position(mocker, raw):
  stores = []

  class FakeParams:
    def __init__(self, path=""):
      stores.append(path)

    def get(self, key):
      assert key == "LastGPSPositionPnw"
      return raw
  log = mocker.patch.object(net, "cloudlog")
  pos = net.AdvancedNetworkSettings._current_gps(SimpleNamespace(_params=FakeParams()))
  assert stores[-1] == "/dev/shm/params"
  return pos, log.exception.call_count


def test_position_for_a_new_preferred_network(mocker):
  assert position(mocker, json.dumps({"latitude": 1.5, "longitude": -2.5})) == ((1.5, -2.5), 0)
  assert position(mocker, None) == (None, 0)
  assert position(mocker, "{}") == (None, 1), "a position that cannot be read is logged"
