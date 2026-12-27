"""jetlink2pnw: modeld's side of the shadow model. It copies the frame the small model has just run on to jetlink_shadowd. It never
waits for anyone. Only choose() gives something back to modeld, and only with JetlinkDrive."""
import os
import time

from opendbc.car.structs import car
from openpilot.cereal import log, messaging
from openpilot.cereal.services import SERVICE_LIST
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.pnw_vehicle import PnwVehicle
from openpilot.system.jetlink_pnw import adapter as J

SERVICE = "customReserved16"
# Ages count from the frame's on-time arrival; the next frame comes at 50 ms, and dmonitoringmodeld needs its share of this core too.
# Measured on the comma (parked, 2026-12-25): modelV2 is out at an age of 40.6 ms at most, the copy takes 1.8 ms (median), 2.5 at
# most, and the message 0.6, 3.1 at most. In a drive the same day modelV2 was out 39.6 ms (median) and 41.2 (max) after the camera's time, and
# about 20 % of the frames were skipped for some seconds: too old to start is normal, and never a reason to stop
LATE_S = 0.0415       # older than this: not started, the copy could not end by END_S
END_S = 0.044         # the copy has ended by this age or is given up. The rest is for the message, which cannot be stopped
COPY_S = 0.005        # and it never takes longer than this. It is given up between two chunks
SEND_S = 0.006        # copy and message. More counts against SLOW_MAX, so every end after LATE_S + SEND_S = 47.5 ms does
LATE_WARN = 100       # frames in a row not copied in time, 5 s: then the log says it
CHUNK = 1 << 15       # about 0.15 ms of it
SLOW_MAX = 5          # frames over COPY_S or SEND_S, then no more shadow frames in this drive
GIVEN_UP_MAX = 100    # the same when so many more copies were given up than sent: at END_S they are under COPY_S, and cost core 7 time too


def reserve_queue(service: str = SERVICE) -> None:
  """Take the queue's memory now, before a socket opens it: a subscriber writes into it too.
  msgq maps a sparse file: with /dev/shm full, a later write to it is a SIGBUS, which kills modeld and cannot be caught. Here it is an
  OSError."""
  prefix = os.getenv("OPENPILOT_PREFIX")   # as msgq_new_queue names it
  fd = os.open("/dev/shm/msgq_" + (f"{prefix}/" if prefix else "") + service, os.O_RDWR | os.O_CREAT, 0o664)
  try:
    os.posix_fallocate(fd, 0, SERVICE_LIST[service].queue_size + 4096)   # and msgq's header, which is smaller; msgq cuts the rest off
  finally:
    os.close(fd)


def to_monotonic(eof_ns: int) -> int:
  """camerad stamps a frame with CLOCK_BOOTTIME, which also counts the time that the comma slept. All of this folder uses time.monotonic()."""
  now = time.monotonic_ns()   # first: a stop between the two makes the frame older, never newer
  return max(0, eof_ns - (time.clock_gettime_ns(time.CLOCK_BOOTTIME) - now))   # 0: no real stamp, far too old for everything


class FrameTap:
  def __init__(self, CP):
    self.sock = self.early = self.switch = None
    try:
      if PnwVehicle(CP).jetlink:   # the toggle is stored across cars
        reserve_queue()
        self.sock = messaging.pub_sock(SERVICE)
    except Exception:
      self.refuse("the way to the big model did not start")
      raise
    self.skipped = 0
    self.late = 0   # in a row
    self.slow = 0
    self.given_up = 0   # copies; each frame sent takes one off, so only more than half of them can reach the limit
    self.frame = bytearray()   # used again for each frame: new memory can take 20 ms when the comma is short of it
    self.eof, self.eof_ns = 0.0, 0
    self.delay = float("inf")
    self.steered = float("nan")   # customReserved16.steeredCurvature
    if self.sock is not None:
      self.start_switch()

  def start_switch(self) -> None:
    """jlswitch2pnw. An error here costs only the choice, not the shadow."""
    try:
      params = Params()
      J.REFUSED.unlink(missing_ok=True)   # from the drive before. While it is not there, the mark is not green
      drives = params.get_bool("JetlinkDrive")   # wins when both are ON
      if drives or params.get_bool("JetlinkSwitchTest"):
        from openpilot.system.jetlink_pnw.early import Early
        from openpilot.system.jetlink_pnw.switch import ModeldSwitch
        self.early, self.switch = Early(self), ModeldSwitch(drives)
        if drives:
          J.tell_refused("")   # last: only what is complete may drive
        cloudlog.warning("jetlink switch: " + ("THE BIG MODEL MAY DRIVE" if drives else "dry run, the small model drives"))
    except Exception:
      self.early = self.switch = None
      cloudlog.exception("jetlink switch: it does not run in this drive, the small model drives")
      self.refuse("the choice between the models did not start")

  def refuse(self, why: str) -> None:
    """Never raises. Tells the driver, when the big model was to drive."""
    for tell in (lambda: J.tell_refused(why), lambda: J.tell_lost(True)):
      try:
        if Params().get_bool("JetlinkDrive"):
          tell()
      except Exception:
        cloudlog.exception("jetlink switch: the driver cannot be told that the big model does not drive")

  def arrived(self, timestamp_eof: int) -> None:
    """modeld has just received this frame. The shortest delay seen since the camera's own time is an on-time arrival, so a frame that
    waited for modeld counts from its real arrival and not from now."""
    self.eof_ns = to_monotonic(timestamp_eof)
    self.eof = self.eof_ns * 1e-9
    self.delay = min(self.delay, time.monotonic() - self.eof)

  def age(self) -> float:
    return time.monotonic() - self.eof - self.delay

  def before(self, model, inputs, frame_id: int, v_ego: float, sm) -> None:
    """Right before the small model runs on the frame. Never raises."""
    self.steered = float("nan") if sm["carControl"].latActive else sm["controlsState"].curvature
    if self.early is not None:
      self.early.before(model, inputs, frame_id, v_ego)

  def choose(self, model_v2, frame_id: int, v_ego: float, action, sm, good_run: int) -> bool:
    """Right before modeld publishes the frame. Never raises. With JetlinkDrive it may put the big model's values into model_v2, and nothing else ever.
    good_run: the small model's good frames in a row. True: it waited for the big model, so the messages need a new stamp."""
    if self.switch is None:
      return False
    try:
      cs = sm["carState"]
      known = sm.alive["carState"] and sm.valid["carState"]
      gears = car.CarState.GearShifter
      parked = cs.gearShifter == gears.park if known and cs.gearShifter != gears.unknown else None
      if parked and not cs.standstill:
        parked = None   # not possible
      signal = cs.leftBlinker or cs.rightBlinker or not known   # not known: as if it were on
      # measure_early.py's own changes are no losses. Only in Park: while driving each one counts
      signal = signal or self.early.off and parked is True
      return self.switch.choose(model_v2, frame_id, v_ego, action, signal, good_run, self.eof_ns if self.early.done == frame_id else 0,
                                parked)
    except Exception as e:
      self.switch.fail(e)   # send() ends the choice and tells it. Nothing was written: model_v2 is still the small model's
      self.switch.tell_source(frame_id, False)
      return False

  def bad_frame(self, frame_id: int, v_ego: float) -> None:
    """After modeld has sent its last messages again, because the small model's frame is bad or not settled. Never raises."""
    self.steered = float("nan")   # before() is not called for the next frames
    if self.switch is not None:
      self.early.forget()
      self.switch.bad_frame(frame_id, v_ego, self.early)

  def send(self, model, inputs, frame_id: int, v_ego: float, action) -> None:
    """After modeld has published the frame. `action` is the small model's. Never raises, gives nothing back."""
    if self.switch is None:
      self.send_late(model, inputs, frame_id, v_ego, action)
      return
    if self.early.done != frame_id:
      self.send_late(model, inputs, frame_id, v_ego, action)
    if self.sock is None:
      self.switch.no_more_frames()
    self.switch.report(frame_id, self.early)
    if self.switch.dead and not self.early.dead:   # nobody uses or logs the early way any more
      self.early.stop("the choice between the models ended", error=False)

  def send_late(self, model, inputs, frame_id: int, v_ego: float, action) -> None:
    if self.sock is None:
      return
    try:
      if not J.link_is_up():
        self.late = 0
        return
      start, limit = time.monotonic(), COPY_S
      if self.age() > LATE_S:
        self.skip()
        return
      deadline = min(start + COPY_S, self.eof + self.delay + END_S)
      if not self.copy(model.input_queues["new_img"]._buffer().as_memoryview(allow_zero_copy=True).cast("B"), deadline):
        self.given_up += 1
        self.skip()
      else:
        limit = SEND_S
        self.post(inputs, frame_id, v_ego, action)
      if time.monotonic() - start > limit:
        self.slow += 1
      if self.slow >= SLOW_MAX or self.given_up >= GIVEN_UP_MAX:
        self.sock = None
        cloudlog.error(f"jetlink: {self.slow} frames took over {COPY_S * 1e3:.0f} ms to copy or {SEND_S * 1e3:.0f} to send, " +
                       f"{self.given_up} more copies given up than sent: no shadow frames this drive")
    except Exception:
      self.sock = None
      try:
        cloudlog.exception("jetlink: the frame copy failed, no shadow frames this drive")
      except Exception:
        pass   # the log itself is broken, and modeld must live. jetlink_shadowd then logs "no frames from modeld"

  def post(self, inputs, frame_id: int, v_ego: float, action) -> None:
    """self.frame to jetlink_shadowd."""
    # field by field: new_message(**kwargs) of pycapnp 2.2.2 leaves reference cycles, and modeld has the garbage collector off.
    # The comma's 2.1.0 leaves none
    msg = log.Event.new_message()
    msg.valid, msg.logMonoTime = True, time.monotonic_ns()
    s = msg.init(SERVICE)
    s.timestampEof, s.steeredCurvature = self.eof_ns, self.steered
    s.frameId, s.vEgo, s.skipped, s.frame = frame_id, float(v_ego), self.skipped, bytes(self.frame)   # 2.1.0 takes no memoryview
    s.desire, s.trafficConvention, s.actionT = (inputs[k].tolist() for k in ("desire_pulse", "traffic_convention", "action_t"))
    small = (float("nan"),) * 2 if action is None else (action.desiredCurvature, action.desiredAcceleration)   # early: not known yet
    s.smallCurvature, s.smallAcceleration = small
    dat = msg.to_bytes()
    if 3 * (len(dat) + 16) > SERVICE_LIST[SERVICE].queue_size:   # msgq asserts this, which would kill modeld
      raise ValueError(f"a frame of {len(dat)} bytes does not fit the queue")
    self.sock.send(dat)
    self.late, self.given_up = 0, max(0, self.given_up - 1)

  def skip(self) -> None:
    self.skipped += 1
    self.late += 1
    if self.late == LATE_WARN:
      cloudlog.warning(f"jetlink: {self.late} frames in a row not copied, modeld or the copy is too late: {self.age() * 1e3:.1f} ms, " +
                       f"the limits are {LATE_S * 1e3:.1f} to start and {END_S * 1e3:.0f} to end")

  def copy(self, frame: memoryview, deadline: float) -> bool:
    """The frame into self.frame, or False when it was not done by the deadline."""
    if 3 * (len(frame) + 1024) > SERVICE_LIST[SERVICE].queue_size:   # as in send(), before any work
      raise ValueError(f"a frame of {len(frame)} bytes does not fit the queue")
    if len(self.frame) != len(frame):
      self.frame = bytearray(len(frame))
    for at in range(0, len(frame), CHUNK):
      if time.monotonic() > deadline:
        break
      self.frame[at:at + CHUNK] = frame[at:at + CHUNK]
    return time.monotonic() <= deadline
