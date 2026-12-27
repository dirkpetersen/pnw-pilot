"""jlswitch2pnw: hand the warped frame to jetlink_shadowd while modeld waits for the small model, not after it. Only with
JetlinkSwitchTest or JetlinkDrive.

ModelState.run() starts the warp and then the small model on the GPU, and waits only when it reads the output. The two calls around that
wait are wrapped here, so without them modeld runs none of this. What is not sent in time takes the late copy, as without it."""
import time
from pathlib import Path

from openpilot.common.swaglog import cloudlog
from openpilot.system.jetlink_pnw import adapter as J, tap as T

# Ages from the frame's arrival. The small model is ready at 33 ms at the earliest (measured): copy (5 at most) and message (3.1 measured) end before
START_S = 0.022       # the warp must be ready by then
END_S = 0.0305        # an end after this counts against SLOW_MAX
POLL_S = 0.0003
SLOW_MAX = 5          # copies given up or ended too late, then no more early hand-over in this drive: each cost core 7 up to 5 ms before modelV2
MISSED_MAX = 100      # the same when the warp was so many times more often late than ready: only the wait is lost then
OFF = Path("/dev/shm/pnw_jetlink_early_off")   # measure_early.py keeps it fresh for the late copy; an old one is from a killed script
OFF_S = 2.0


def switch_off() -> None:
  """For the next OFF_S."""
  J._write(OFF, "")


def switched_off() -> bool:
  try:
    written = OFF.stat().st_mtime_ns   # before the clock: the script can write it between the two
    return 0 <= time.monotonic_ns() - written < OFF_S * 1e9
  except FileNotFoundError:
    return False


class Early:
  def __init__(self, tap):
    self.tap = tap
    self.model = self.timeline = None
    self.frame = None       # inputs, frame number and speed of the frame that modeld runs now
    self.mark = 0
    self.done = None        # number of the frame that was handed over
    self.ages = (0.0, 0.0, 0.0)   # small model started, warp seen ready, handed over
    self.missed = self.slow = self.waited = 0
    self.dead = self.off = False
    self.originals = None

  def before(self, model, inputs, frame_id: int, v_ego: float) -> None:
    """Right before model.run()."""
    self.forget()
    if self.dead:
      return
    try:
      if self.model is not model:
        self.attach(model)
      if (off := switched_off()) != self.off:
        self.off = off
        cloudlog.warning(f"jetlink switch test: early hand-over {'switched off by' if off else 'on again,'} {OFF}")
      if self.tap.sock is not None and J.link_is_up() and not off:
        self.frame = inputs, frame_id, v_ego
        self.mark = 0
    except Exception:
      self.stop("it cannot start")

  def forget(self) -> None:
    self.done, self.frame, self.ages = None, None, (0.0, 0.0, 0.0)

  def attach(self, model) -> None:
    from tinygrad.device import Device
    self.timeline = Device[model.model_device].timeline.host.view(fmt="Q")   # [signal, the value the last submitted work will signal]
    run_warp, copy_outputs = self.originals = model.run_warp, model.copy_outputs

    # in both: the original is called once, outside of our code, and only its own errors come out
    def warp(*args, **kwargs):
      submitted = self.number()
      out = run_warp(*args, **kwargs)
      mark = self.number()
      self.mark = mark if mark > submitted else 0   # else it is not the number we think it is: never copy on it
      return out

    def outputs(*args, **kwargs):
      self.hand_over()
      return copy_outputs(*args, **kwargs)
    self.model = model
    model.run_warp, model.copy_outputs = warp, outputs

  def number(self) -> int:
    """Of the last work given to the GPU, or 0. Never raises."""
    if self.dead:
      return 0
    try:
      return int(self.timeline[1])
    except Exception:
      self.stop("the GPU's timeline cannot be read")
      return 0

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
          self.not_ready()
          return
        time.sleep(POLL_S)
      ready = self.tap.age()
      if ready > START_S:
        self.not_ready()
        return
      self.waited = max(0, self.waited - 1)
      frame = self.model.input_queues["new_img"]._buffer()._host_mv()
      if self.tap.copy(frame.cast("B"), time.monotonic() + T.COPY_S):
        self.tap.post(inputs, frame_id, v_ego, None)
        self.done, self.ages = frame_id, (submitted, ready, self.tap.age())
      else:
        self.missed += 1
      self.slow += self.done is None or self.tap.age() > END_S
      if self.slow >= SLOW_MAX:
        self.stop(f"{self.slow} copies took over {T.COPY_S * 1e3:.0f} ms or ended after {END_S * 1e3:.1f}", error=False)
    except Exception:
      self.stop("it failed")

  def not_ready(self) -> None:
    self.missed += 1
    self.waited += 1
    if self.waited >= MISSED_MAX:
      self.stop(f"the warp was not ready at {START_S * 1e3:.0f} ms, {self.waited} times more often than it was", error=False)

  def stop(self, why: str, error: bool = True) -> None:
    self.dead = True
    if self.originals is not None:
      self.model.run_warp, self.model.copy_outputs = self.originals
    try:
      (cloudlog.exception if error else cloudlog.error)(f"jetlink switch test: no early hand-over in this drive, {why}. The late copy goes on")
    except Exception:
      pass   # the log itself is broken, and modeld must live. earlyMissed and handedMs in customReserved8 show it
