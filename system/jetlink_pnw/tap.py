"""jetlink2pnw: modeld's side of the shadow model. It copies the frame the small model has just run on to jetlink_shadowd. It never
waits for anyone and gives nothing back to modeld."""
import os
import time

from openpilot.cereal import log, messaging
from openpilot.cereal.services import SERVICE_LIST
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.pnw_vehicle import PnwVehicle
from openpilot.system.jetlink_pnw import adapter as J

SERVICE = "customReserved16"
# A frame that is already this old is not copied. Measured on the comma (parked, 2026-12-25): modelV2 goes out 36.8 / 37.8 / 41.0 ms (min /
# median / max) after the camera's time, and the frame arrives 0.4 to 2.4 ms after it. So 0.035 skipped every frame. With COPY_S the tap
# ends by 47 ms of the 50 ms of a camera frame. More would take time from the next frame
LATE_S = 0.042
LATE_WARN = 100       # frames in a row too old to copy, 5 s: then the log says it
# For the whole send(). The copy reads GPU memory that the CPU does not cache: about 3 ms by Jetlink's measurement, not measured on our
# comma. It is given up between two chunks; the rest, which cannot be stopped halfway, counts against SLOW_MAX
COPY_S = 0.005
CHUNK = 1 << 15       # about 0.25 ms of it
SLOW_MAX = 5          # frames over COPY_S, then no more shadow frames in this drive


def reserve_queue() -> None:
  """Take the queue's memory now. msgq maps a sparse file: with /dev/shm full, a later write to it is a SIGBUS, which kills modeld and
  cannot be caught. Here it is an OSError."""
  prefix = os.getenv("OPENPILOT_PREFIX")   # as msgq_new_queue names it
  fd = os.open("/dev/shm/msgq_" + (f"{prefix}/" if prefix else "") + SERVICE, os.O_RDWR | os.O_CREAT, 0o664)
  try:
    os.posix_fallocate(fd, 0, SERVICE_LIST[SERVICE].queue_size + 4096)   # and msgq's header, which is smaller; msgq cuts the rest off
  finally:
    os.close(fd)


class FrameTap:
  def __init__(self, CP):
    self.sock = None
    if PnwVehicle(CP).jetlink:   # the toggle is stored across cars
      reserve_queue()
      self.sock = messaging.pub_sock(SERVICE)
    self.skipped = 0
    self.late = 0   # in a row
    self.slow = 0
    self.frame = bytearray()   # used again for each frame: new memory can take 20 ms when the comma is short of it
    self.eof = 0.0
    self.delay = float("inf")

  def arrived(self, timestamp_eof: int) -> None:
    """modeld has just received this frame. The shortest delay seen since the camera's own time is an on-time arrival, so a frame that
    waited for modeld counts from its real arrival and not from now."""
    self.eof = timestamp_eof * 1e-9
    self.delay = min(self.delay, time.monotonic() - self.eof)

  def age(self) -> float:
    return time.monotonic() - self.eof - self.delay

  def send(self, model, inputs, frame_id: int, v_ego: float, action) -> None:
    """After modeld has published the frame. Never raises."""
    if self.sock is None or not J.link_is_up():
      return
    age = self.age()
    if age > LATE_S:
      self.skipped += 1
      self.late += 1
      if self.late == LATE_WARN:
        cloudlog.warning(f"jetlink: {self.late} frames in a row not copied, modeld is too late: {age * 1e3:.1f} ms, the limit is {LATE_S * 1e3:.0f}")
      return
    start = time.monotonic()
    try:
      if self.copy(model.input_queues["new_img"]._buffer().as_memoryview(allow_zero_copy=True).cast("B"), start):
        # field by field: new_message(**kwargs) of pycapnp 2.2.2 leaves reference cycles, and modeld has the garbage collector off.
        # The comma's 2.1.0 leaves none
        msg = log.Event.new_message()
        msg.valid, msg.logMonoTime = True, time.monotonic_ns()
        s = msg.init(SERVICE)
        s.frameId, s.vEgo, s.skipped, s.frame = frame_id, float(v_ego), self.skipped, bytes(self.frame)   # 2.1.0 takes no memoryview
        s.desire, s.trafficConvention, s.actionT = (inputs[k].tolist() for k in ("desire_pulse", "traffic_convention", "action_t"))
        s.smallCurvature, s.smallAcceleration = action.desiredCurvature, action.desiredAcceleration
        dat = msg.to_bytes()
        if 3 * (len(dat) + 16) > SERVICE_LIST[SERVICE].queue_size:   # msgq asserts this, which would kill modeld
          raise ValueError(f"a frame of {len(dat)} bytes does not fit the queue")
        self.sock.send(dat)
        self.late = 0
      if time.monotonic() - start > COPY_S:
        self.slow += 1
        if self.slow >= SLOW_MAX:
          cloudlog.error(f"jetlink: {self.slow} frames took over {COPY_S * 1e3:.0f} ms to copy, no shadow frames this drive")
          self.sock = None
    except Exception:
      cloudlog.exception("jetlink: the frame copy failed, no shadow frames this drive")
      self.sock = None

  def copy(self, frame: memoryview, start: float) -> bool:
    """The frame into self.frame, or False when it took too long."""
    if 3 * (len(frame) + 1024) > SERVICE_LIST[SERVICE].queue_size:   # as in send(), before any work
      raise ValueError(f"a frame of {len(frame)} bytes does not fit the queue")
    if len(self.frame) != len(frame):
      self.frame = bytearray(len(frame))
    for at in range(0, len(frame), CHUNK):
      if time.monotonic() - start > COPY_S:
        break
      self.frame[at:at + CHUNK] = frame[at:at + CHUNK]
    if time.monotonic() - start <= COPY_S:
      return True
    self.skipped += 1
    return False
