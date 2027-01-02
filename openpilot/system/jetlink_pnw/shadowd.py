"""jetlink2pnw: jetlink_shadowd sends modeld's frames to the big model on the computer and logs what it would have done.

It publishes customReserved15 for the log and customReserved7 for modeld's choice between the two models (switch.py),
with the big model's whole modelV2 in it (bigdrive3pnw). It is its own process,
so a slow, lost or broken link costs modeld nothing. It takes the newest frame only: one that arrives while the link is busy is dropped and counted."""
import os
import statistics
import time
from collections import deque
from types import SimpleNamespace

import capnp
import numpy as np

from openpilot.cereal import log, messaging
from openpilot.common.hardware import PC
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.setspeed_shadow_pnw import model_confidence
from openpilot.selfdrive.modeld.constants import Meta, Plan
from openpilot.selfdrive.modeld.fill_model_msg import PublishState, fill_model_msg
from openpilot.system.jetlink_pnw import adapter as J, net
from openpilot.system.jetlink_pnw.switch import ANSWERS, HISTORY, PATH_POINTS

RETRY_MIN_S, RETRY_MAX_S = 5.0, 60.0
PORT_POLL_S = 1.0
RESET_GAP = 10      # frames missed in a row after which the big model's history is worth nothing: start it over
LOG_EVERY = 4       # answers: 5 Hz
CORE = 6            # a fast one, with camerad at our normal priority. No real-time process may have it (test_nothing_real_time...), so plannerd is on 5
SLOW_CORES = {0, 1, 2, 3}   # else. Never modeld's 7, the 5 of plannerd and radard, or the 4 of the car's 100 Hz loop
CORE_EVERY = 60     # answers, 3 s
FRAME_MS = 50.0
FRAME_TIMEOUT_MS = 1000
# For one frame, send and answer. Jetlink's 0.2 s is for a model that drives. A computer that was idle for some seconds takes 0.2 to 1.4 s for its
# first frame, so with 0.2 each new link was given up at that frame, for ever (in the truck, 2026-12-25)
ANSWER_S = 2.0
NO_FRAMES = "no frames, modeld is too late or gave up"
# Too many late answers, for the JL mark and the settings row only. modeld has a frame ready for the link about 14 ms after the camera and waits
# for the answer until 46: a round trip over 35 ms is too late for it. In the drives of 2026-12-26 99 % took 33 ms at most, on 2026-12-27 with
# a busy laptop 25 % took longer than 35
LATE_MS = 35.0
COMPUTER_MS = 30.0              # its own time from which it is the reason: a good link adds 3 to 6. Normal are 17 to 23, and 62 when it stalls
SLOW_FRAMES = 200               # the memory: 10 s
SLOW_ON, SLOW_OFF = 20, 10      # frames of it without an answer in time: 10 % and the mark says it, until it is 5 % again
FILL_FRAMES = 3 * HISTORY       # so many frames (15 s) without a full history: it is lost again and again, and that is an error
NOT_AS_EXPECTED, IMPLAUSIBLE = "its outputs are not as expected", "its path is not possible"
SLOW_ANSWERS = 3                # and from so many late answers: one long stop, as when the computer wakes up, is not a slow computer


def confidence(meta: np.ndarray) -> float:
  """The confidence ball's value, from the big model's parsed `meta`. NaN: not known."""
  brake, steer = meta[Meta.BRAKE_DISENGAGE].tolist(), meta[Meta.STEER_OVERRIDE].tolist()
  value = model_confidence(SimpleNamespace(brakeDisengageProbs=brake, steerOverrideProbs=steer))
  return float("nan") if value is None else value


def possible(plan: np.ndarray) -> bool:
  """Only garbage is refused: a tight turn at a crossing is 1 rad/s, a car rolls back, and 10 s at 70 m/s are 700 m."""
  x, speed, rate = (plan[:, part.start + at] for part, at in ((Plan.POSITION, 0), (Plan.VELOCITY, 0), (Plan.ORIENTATION_RATE, 2)))
  return bool((abs(rate) <= 2.).all() and (speed >= -10.).all() and (speed <= 70.).all() and (x >= -50.).all() and (x <= 700.).all())


class Shadow:
  """The big model on one link."""
  def __init__(self, client, spec, face):
    self.client, self.spec, self.face = client, spec, face
    self.parser = face.parser()
    self.packed = np.zeros(spec.packed_nelem, np.float32)
    self.inputs = {k: self.packed[at].reshape(shape) for k, (at, shape) in spec.packed_layout.items()}
    for name in spec.extra_inputs or ():
      self.inputs[name][:] = spec.input_values[name]
    self.prev_desire = np.zeros(face.desire_len, np.float32)
    from openpilot.selfdrive.modeld.modeld import check_meta_slices   # here as in jetlink's stock.py: `face` has loaded it already
    self.as_expected = True
    try:
      check_meta_slices(spec.output_slices)
      at = spec.output_slices["meta"]
      if not 0 <= at.start < at.stop <= spec.output_nelem:   # numpy cuts a slice past the end without an error
        raise RuntimeError(f"meta is {at} of {spec.output_nelem} values")
    except (RuntimeError, TypeError) as e:   # TypeError: a slice without a start or an end
      self.as_expected = False
      cloudlog.error(f"jetlink: the big model cannot drive on this link, {NOT_AS_EXPECTED}: {e}")
    self.prev_action = log.ModelDataV2.Action()
    self.publish_state = PublishState()
    self.last_id: int | None = None
    self.seen: dict = {}   # of the last frame, for the log
    self.history = self.missed = self.late = self.bad = 0
    self.path = True     # put the path into the log
    self.rates: list[float] = []   # customReserved7.path
    self.path_end = float("nan")   # customReserved7.pathEnd
    self.whole = b""     # customReserved7.modelV2
    self.longest = 0.0   # round trip in ms, since the last message that was logged
    self.lates: deque[tuple[int, int, float, float]] = deque()   # the late answers in SLOW_FRAMES: frame, how many frames it took away, ms, the computer's part
    self.lost = 0        # the sum of these
    self.too_slow = False
    self.filling = 0     # frames since the history was full. A gap counts for 1 s at most: a longer one is "no frames"
    from jetlink.comma import gadget
    from jetlink.transport.base import USB_MEDIA
    self.usb = USB_MEDIA.get(gadget.usb_speed(), "")   # "usb3", or empty: not known
    self.network: str | None = None   # over the network adapter: net.too_slow() of it

  def run(self, f) -> capnp.lib.capnp._DynamicStructBuilder:
    """One customReserved16 to its customReserved15. Raises LinkError when the link is done."""
    from jetlink.protocol import NotFinite
    msg = messaging.new_message("customReserved15", valid=True)
    self.seen = {"frameId": f.frameId, "timestampEof": f.timestampEof, "modeldSkipped": f.skipped,
                 "smallCurvature": f.smallCurvature, "smallAcceleration": f.smallAcceleration}
    msg.customReserved15 = self.seen
    out = msg.customReserved15
    gap = max(0, f.frameId - self.last_id - 1) if self.last_id is not None else 0
    restarted = self.last_id is not None and f.frameId <= self.last_id   # camerad counts from 0 again
    self.last_id = f.frameId
    self.missed += gap
    if gap >= RESET_GAP or restarted:
      self.history = 0
    if restarted:
      self.lates.clear()

    desire = np.array(f.desire, np.float32)
    # the edge against the last frame that got here, so a dropped frame does not lose a lane change
    self.inputs["desire"][:] = np.where(desire - self.prev_desire > .99, desire, 0)
    self.prev_desire[:] = desire
    self.inputs["traffic_convention"][:] = list(f.trafficConvention)
    self.inputs["action_t"][:] = list(f.actionT)
    if self.history == 0:
      self.prev_action, self.publish_state = log.ModelDataV2.Action(), PublishState()   # the frames before a gap say nothing about now
    if np.isfinite(f.steeredCurvature):   # as modeld for the small model. At a standstill this is the answer: turned wheels are no difference
      self.prev_action.desiredCurvature = f.steeredCurvature
    raw, start = None, time.perf_counter()
    try:
      raw = self.client.infer(f.frame, self.packed, f.frameId, reset=self.history == 0)
    except NotFinite:
      pass   # counted below
    finally:
      out.roundTripMs = (time.perf_counter() - start) * 1e3
      out.serverMs = self.client.last_timings[2] / 1e3
      self.late += out.roundTripMs > FRAME_MS
      self.longest = max(self.longest, out.roundTripMs)
    self.note(f.frameId, out.roundTripMs, out.serverMs)   # not for a lost link
    why = self.read(out, raw, f) if raw is not None and np.isfinite(raw.sum()) else "not finite"
    if not why:
      self.history += 1
    else:
      out.dropReason = why
      self.history = 0
      self.bad += 1
    self.filling = 0 if self.history >= HISTORY else self.filling + 1 + min(gap, 20)
    msg.logMonoTime = time.monotonic_ns()   # the answer is complete now
    out.history = self.history
    out.missed, out.late, out.bad, out.maxRoundTripMs = self.missed, self.late, self.bad, self.longest
    return msg

  def note(self, frame_id: int, ms: float, server_ms: float) -> None:
    """The one rule for "too many late answers". Display only: switch.py has its own rules for who drives."""
    while self.lates and self.lates[0][0] <= frame_id - SLOW_FRAMES:
      self.lates.popleft()
    was = self.too_slow
    stays = was and len(self.lates) > 0   # after a restart or a pause it begins again
    if ms > LATE_MS:
      self.lates.append((frame_id, max(1, int(ms // FRAME_MS)), ms, server_ms))   # the frames that came while the link was busy are lost too
    self.lost = sum(late[1] for late in self.lates)
    self.too_slow = self.lost > SLOW_OFF if stays else self.lost >= SLOW_ON and len(self.lates) >= SLOW_ANSWERS
    if self.too_slow != was:
      cloudlog.warning(f"jetlink: {self.state()}" if self.too_slow else "jetlink: the answers are in time again")

  def state(self) -> str:
    """The start of the heartbeat text while answers are good."""
    if self.too_slow:
      over = f", connected over {self.usb[:3].upper()} {self.usb[3:]}" if self.usb else ""
      todo = ", use a USB 3 cable and port" if self.usb == "usb2" else ""
      if self.network is not None:
        over, todo = ", connected over the network", self.network and f", {self.network}"
      late = f"{over}: {min(100, 100 * self.lost // SLOW_FRAMES)} % late answers in the last {SLOW_FRAMES // 20} s"
      computer = statistics.median(server_ms for *_, server_ms in self.lates)
      if computer >= COMPUTER_MS:
        return f"{J.SLOW}{late}, it needs {computer:.0f} ms, close other programs on it"
      rest = statistics.median(ms - server_ms for *_, ms, server_ms in self.lates)
      return f"{J.COME_LATE}{late}, the computer needs {computer:.0f} ms, the comma and the {'link' if self.network is None else 'network'} {rest:.0f} ms{todo}"
    if self.filling > FILL_FRAMES:
      return "the big model loses its history again and again"
    return J.RUNS if self.history >= HISTORY else J.GETS_READY

  def read(self, out, raw, f) -> str:
    """The model's answer into `out` and `whole`, or why it cannot be used. All of it or nothing."""
    if not self.as_expected:
      return NOT_AS_EXPECTED
    outputs = self.parser.parse_outputs({k: raw[np.newaxis, v] for k, v in self.spec.output_slices.items()})
    action = self.face.get_action_from_model(outputs, self.prev_action, f.actionT[0], f.actionT[1], f.vEgo)
    plan = outputs["plan"][0]
    if not np.isfinite([action.desiredCurvature, action.desiredAcceleration, plan.sum()]).all():
      return "not finite"
    if not possible(plan):
      return IMPLAUSIBLE
    self.prev_action = action   # smoothed over: one that is not finite would stay for good
    # as modeld fills it for a model on the comma. What belongs to the frame (its times and drops, valid) comes from modeld's own message
    msg = messaging.new_message("modelV2")
    fill_model_msg(msg, outputs, action, self.publish_state, f.frameId, f.frameId, f.frameId, 0., f.timestampEof, 0., True)
    self.whole = msg.to_bytes()
    rates = plan[:, Plan.ORIENTATION_RATE.start + 2].tolist()
    self.rates = rates[:PATH_POINTS]
    self.path_end = float(plan[-1, 0])
    out.bigCurvature, out.bigAcceleration = action.desiredCurvature, action.desiredAcceleration
    out.bigShouldStop = action.shouldStop
    if "action" in outputs:   # as get_action_from_model(). Else it stays NaN, and there is no start by the small model
      out.bigAccelerationRaw = float(outputs["action"][0, 1])
    out.bigConfidence = confidence(outputs["meta"][0])
    if self.path:
      out.bigX, out.bigY, out.bigV = plan[:, [0, 1, 3]].T.tolist()
      out.bigRate = rates
    return ""


def cores(wanted: set[int] | None = None) -> set[int]:
  """Those that any thread of this process may use, after they all got `wanted`."""
  found = set()
  for thread in map(int, os.listdir("/proc/self/task")):
    try:
      if wanted:
        os.sched_setaffinity(thread, wanted)
      found |= os.sched_getaffinity(thread)
    except ProcessLookupError:
      pass   # this thread has just ended
  return found


slow: str | None = None   # why it is not on CORE, for the settings row. None: not tried yet


def take_core() -> None:
  """All threads on CORE. It can be offline at the start, and when it goes offline the kernel gives them every core, so this is checked again and
  again. Logged at each change."""
  global slow
  if PC:
    return
  why = ""
  try:
    if cores() != {CORE} and cores({CORE}) != {CORE}:
      why = "it does not take effect"
  except OSError as e:
    why = str(e)
  if why:
    try:
      why += f", it is on {sorted(cores(SLOW_CORES))}"
    except OSError as e:
      why += f", and cores {sorted(SLOW_CORES)} neither: {e}"
  if why != slow:
    slow = why
    if why:
      cloudlog.error(f"jetlink: core {CORE} cannot be used by jetlink_shadowd: {why}. More answers will be late")
    else:
      cloudlog.warning(f"jetlink: jetlink_shadowd and its USB reader are on core {CORE}")


def keep_the_reader_down() -> None:
  """Jetlink's USB reader thread gives itself SCHED_FIFO 51 on every core, made for a model that drives. That is above dmonitoringmodeld
  (5) and equal to plannerd. Here it keeps this process's cores and no real-time priority: a late answer only makes the log worse."""
  from jetlink.transport import ffs, priority
  ffs.widen_affinity = priority.widen_affinity = lambda: None
  ffs.FfsTransport._raise_reader_priority = lambda self: None


def serve(shadow: Shadow, sock, pm) -> None:
  """Until the link is done, which is logged and raises."""
  from jetlink.transport.base import LinkError
  try:
    answer(shadow, sock, pm)
  except LinkError as e:
    lost = messaging.new_message("customReserved15", valid=True)
    lost.customReserved15 = {**shadow.seen, "dropReason": f"{J.LINK_LOST}: {e}"[:80], "missed": shadow.missed, "late": shadow.late,
                             "bad": shadow.bad, "maxRoundTripMs": shadow.longest}
    send(shadow, pm, lost)
    raise


def send(shadow: Shadow, pm, msg) -> None:
  """To modeld first."""
  both = messaging.new_message(ANSWERS, valid=True)
  both.logMonoTime = msg.logMonoTime   # when the answer was complete
  both.customReserved7.answer = msg.customReserved15
  both.customReserved7.path = [] if msg.customReserved15.dropReason else shadow.rates
  both.customReserved7.pathEnd = float("nan") if msg.customReserved15.dropReason else shadow.path_end
  both.customReserved7.modelV2 = b"" if msg.customReserved15.dropReason else shadow.whole
  pm.send(ANSWERS, both)
  pm.send("customReserved15", msg)


def answer(shadow: Shadow, sock, pm) -> None:
  answers, silent = 0, False
  while True:
    dat = sock.receive()
    if dat is None:
      # modeld copies nothing: stopped, always late, or it gave up. Find a dead link now, not at its next frame
      take_core()
      J.beat(NO_FRAMES)
      if not silent:
        cloudlog.warning("jetlink: no frames from modeld")
      silent = True
      shadow.client.ping(timeout=2.0)
      J.beat(NO_FRAMES)   # the ping can take most of BEAT_S
      continue
    shadow.path = answers % LOG_EVERY == 0
    with log.Event.from_bytes(dat) as event:
      msg = shadow.run(event.customReserved16)
    silent = False
    r = msg.customReserved15
    send(shadow, pm, msg)   # modeld needs every answer
    shadow.longest = 0.0
    if answers % CORE_EVERY == 0:
      take_core()
    answers += 1
    J.beat(f"{r.dropReason or shadow.state()}, {r.roundTripMs:.0f} ms; {shadow.missed} frames missed, {shadow.late} late, {shadow.bad} bad" +
           (f"; not on core {CORE}: {slow}" if slow else ""))


def pause(progress, why: str, seconds: float, nobody=J.no_computer) -> bool:
  """Before the next try. True: a computer was plugged in, so do not wait for the rest. With an empty port it is no failure ("failed" is orange):
  nobody is there, and the one that comes has not failed yet."""
  empty, plugged, slept = nobody(), False, 0.0
  progress.report("connect" if empty else "failed", 0.0, why)   # the settings row, each time: open_link() writes there too
  while slept < seconds:
    step = min(PORT_POLL_S, seconds - slept)
    time.sleep(step)
    slept += step
    was, empty = empty, nobody()
    if empty and not was:
      progress.report("connect", 0.0, why)
    plugged = not empty and (was or plugged)
    if plugged and slept >= RETRY_MIN_S:   # also with a bad contact not more often
      return True
  return False


def net_link(log_, waits):
  """Jetlink's Link over the computer's dial. With `dial` set, Jetlink never looks at the USB gadget or asks jetlinkd."""
  from jetlink.client import JetlinkClient
  from jetlink.openpilot.link import Link
  from jetlink.transport import tcp
  tcp._tune = lambda sock: None   # net._accept() has set the options, without the send buffer size

  class NetLink(Link):
    def open(self, deadline=None):
      if self.client is None:
        self.client = JetlinkClient.open_socket(net.take_dial(waits), name=self.name)
        self.client.hello()   # at once: the computer drops a connection that stays silent. open_link() sends its own later
        self.log.warning("jetlink: the computer has dialed in")
      return self.client
  return NetLink(log_, name="shadow", dial=(net.ADDRESS, tcp.DEFAULT_PORT))


def run() -> None:
  J.READY.unlink(missing_ok=True)   # a killed one leaves it
  take_core()
  keep_the_reader_down()
  from jetlink.comma import lending
  from jetlink.openpilot.link import Link, open_link
  from jetlink.openpilot.parts import for_this_process
  op = J.adapter()
  parts = for_this_process(op)
  parts.progress.clear()   # from one that was killed
  network = J.link_kind(Params()) == "net"
  link = net_link(op.log, lambda: parts.progress.report("connect", 0.0, net.WAITS)) if network else Link(op.log, name="shadow")
  face = op.model_face()
  sock = messaging.sub_sock("customReserved16", conflate=True, timeout=FRAME_TIMEOUT_MS)
  pm = messaging.PubMaster([ANSWERS, "customReserved15"])
  delay, said, told = RETRY_MIN_S, None, False
  try:
    while True:
      up = None
      take_core()
      try:
        if network:
          link.open()   # here and not in open_link(), which logs each try and gives up after 45 s
          parts.progress.report("load", 0.0, "the computer gets ready")
        client, spec = open_link(parts, link)
        client.deadline = ANSWER_S
        take_core()   # the USB reader is there now
        shadow = Shadow(client, spec, face)
        if network:
          shadow.network = net.too_slow(net.find() or "")
        messaging.drain_sock_raw(sock)   # a frame from before the link came up: modeld sends none until the beat below
        parts.progress.clear()   # the reason of the last failure
        if not told:
          told = True
          cloudlog.warning("jetlink: the shadow model runs")
        J.beat(f"{J.GETS_READY}, no frame yet")
        up = time.monotonic()
        serve(shadow, sock, pm)
      except Exception as e:
        J.READY.unlink(missing_ok=True)
        link.close()
        if link.loan is not None and lending.hung_up(link.loan.conn):   # jetlinkd is gone: borrow from the new one, not on a dead loan
          link.loan.close()
          link.loan = None
        if up is not None and time.monotonic() - up > RETRY_MAX_S:   # it worked: not the same trouble again
          delay, said, told = RETRY_MIN_S, None, False
        if said != str(e):   # each reason once: this can go on for the whole drive
          said = str(e)
          cloudlog.warning(f"jetlink: no shadow model ({type(e).__name__}: {e}), trying again every {RETRY_MIN_S:.0f} to {RETRY_MAX_S:.0f} s")
        plugged = pause(parts.progress, said[:120], max(delay, getattr(e, "retry_after", 0)),
                        net.nobody if network else J.no_computer)
        delay = RETRY_MIN_S if plugged else min(delay * 2, RETRY_MAX_S)
  except KeyboardInterrupt:   # manager's stop
    parts.progress.clear()   # else the JL mark goes on to say that the model loads
    raise
  except Exception as e:   # retry_slowly() waits a minute now
    parts.progress.report("failed", 0.0, f"jetlink_shadowd: {e}"[:120])
    raise
  finally:
    try:
      J.READY.unlink(missing_ok=True)   # first: the close can take seconds, and modeld would go on copying
      link.close()
    finally:
      if link.loan is not None:
        link.loan.close()   # link.close() keeps it, and this process may wait a minute before it ends


def main() -> None:
  J.retry_slowly(run, "jetlink_shadowd")
