"""jlswitch2pnw: hand the warped frame to jetlink_shadowd while modeld waits for the small model, not after it. Only with JetlinkSwitchTest.

ModelState.run() starts the warp and then the small model on the GPU, and waits only when it reads the output. The two calls around that
wait are wrapped here, so without the test modeld runs none of this. What is not sent in time takes the late copy, as without it."""
import time
from pathlib import Path

from openpilot.common.swaglog import cloudlog
from openpilot.system.jetlink_pnw import adapter as J, tap as T

# Ages from the frame's arrival. The small model is ready at 33 ms at the earliest (measured): copy (5 at most) and message (3.1 measured) end before
START_S = 0.022       # the warp must be ready by then
END_S = 0.0305        # an end after this counts against SLOW_MAX
POLL_S = 0.0003
SLOW_MAX = 5          # then no more early hand-over in this drive
OFF = Path("/dev/shm/pnw_jetlink_early_off")   # while it is there: the late copy. Only measure_early.py makes it


class Early:
  def __init__(self, tap):
    self.tap = tap
    self.model = self.timeline = None
    self.frame = None       # inputs, frame number and speed of the frame that modeld runs now
    self.mark = 0
    self.done = None        # number of the frame that was handed over
    self.ages = (0.0, 0.0, 0.0)   # small model started, warp seen ready, handed over
    self.missed = self.slow = 0
    self.dead = False

  def before(self, model, inputs, frame_id: int, v_ego: float) -> None:
    """Right before model.run()."""
    self.done, self.frame, self.ages = None, None, (0.0, 0.0, 0.0)
    if self.dead:
      return
    try:
      if self.model is not model:
        self.attach(model)
      if self.tap.sock is not None and J.link_is_up() and not OFF.exists():
        self.frame = inputs, frame_id, v_ego
        self.mark = 0
    except Exception:
      self.stop("it cannot start")

  def attach(self, model) -> None:
    from tinygrad.device import Device
    self.timeline = Device[model.model_device].timeline.host.view(fmt="Q")   # [signal, the value the last submitted work will signal]
    run_warp, copy_outputs = model.run_warp, model.copy_outputs

    def warp(**kwargs):
      submitted = self.timeline[1]
      out = run_warp(**kwargs)
      self.mark = self.timeline[1]
      if self.mark <= submitted:   # not the number we think it is: never copy on it
        self.mark = 0
      return out

    def outputs():
      self.hand_over()
      return copy_outputs()
    model.run_warp, model.copy_outputs = warp, outputs
    self.model = model

  def hand_over(self) -> None:
    """The small model is on the GPU now. Never raises."""
    if self.frame is None or self.dead:
      return
    try:
      (inputs, frame_id, v_ego), self.frame = self.frame, None
      if not self.mark:
        raise RuntimeError("the warp has no number of its own")
      submitted = self.tap.age()
      # not synchronize() or as_memoryview(): they wait for the last work, the small model
      while self.timeline[0] < self.mark:
        if self.tap.age() > START_S:
          self.missed += 1
          return
        time.sleep(POLL_S)
      ready = self.tap.age()
      if ready > START_S:
        self.missed += 1
        return
      frame = self.model.input_queues["new_img"]._buffer()._host_mv()
      if self.tap.copy(frame.cast("B"), time.monotonic() + T.COPY_S):
        self.tap.post(inputs, frame_id, v_ego, None)
        self.done, self.ages = frame_id, (submitted, ready, self.tap.age())
      else:
        self.missed += 1
      self.slow += self.tap.age() > END_S
      if self.slow >= SLOW_MAX:
        self.stop(f"{self.slow} frames ended after {END_S * 1e3:.1f} ms", error=False)
    except Exception:
      self.stop("it failed")

  def stop(self, why: str, error: bool = True) -> None:
    self.dead = True
    try:
      (cloudlog.exception if error else cloudlog.error)(f"jetlink switch test: no early hand-over in this drive, {why}. The late copy goes on")
    except Exception:
      pass   # the log itself is broken, and modeld must live. earlyMissed and handedMs in customReserved8 show it
