"""stophold2pnw: debounce the RELEASE of the planner's stop. Ported from sunnypilot b12d75706a (#2178, carried in BluePilot bp-dev).

A one-frame drop of should_stop while stopped would move longcontrol from stopping to starting. The stop is released only after
should_stop has been False for RELEASE_DEBOUNCE_FRAMES planner frames in a row (0.1 s). A stop is never delayed or created here:
should_stop True passes through at once.
"""
from openpilot.common.realtime import DT_MDL

RELEASE_DEBOUNCE_FRAMES = round(0.1 / DT_MDL)


class StopHold:
  def __init__(self):
    self.should_stop = False
    self.release_frames = 0

  def update(self, should_stop: bool) -> bool:
    self.release_frames = 0 if should_stop else self.release_frames + 1
    self.should_stop = should_stop or (self.should_stop and self.release_frames < RELEASE_DEBOUNCE_FRAMES)
    return self.should_stop
