"""personalityflicker2pnw: params_thread takes LongitudinalPersonality only when the param CHANGES (commaai 3bf769c86).

The distance button sets self.personality and writes the param without waiting for the disk. Until that write lands, the param still
holds the old value; the old code copied it back and the personality flipped back for a moment.
"""
from types import SimpleNamespace as NS

from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD


class _Params:
  def __init__(self, personality):
    self.personality = personality

  def get_bool(self, key):
    return False

  def get(self, key, return_default=False):
    if key == "ChestnutActive":
      return None
    assert key == "LongitudinalPersonality", key
    return self.personality


class _OneLoop:
  def __init__(self):
    self.n = 0

  def is_set(self):
    self.n += 1
    return self.n > 1


def _sd(param, personality, last_param):
  sd = object.__new__(SelfdriveD)
  sd.params = _Params(param)
  sd.CP = NS(openpilotLongitudinalControl=True)
  sd.personality = personality
  sd._personality_param = last_param
  return sd


def _loop(sd, monkeypatch):
  monkeypatch.setattr("openpilot.selfdrive.selfdrived.selfdrived.time.sleep", lambda s: None)
  sd.params_thread(_OneLoop())


def test_button_press_not_reverted_before_the_write_lands(monkeypatch):
  sd = _sd(param=1, personality=0, last_param=1)   # button set 0, the param still reads the old 1
  _loop(sd, monkeypatch)
  assert sd.personality == 0


def test_a_real_param_change_is_taken(monkeypatch):
  sd = _sd(param=2, personality=1, last_param=1)   # the UI wrote 2
  _loop(sd, monkeypatch)
  assert sd.personality == 2 and sd._personality_param == 2
