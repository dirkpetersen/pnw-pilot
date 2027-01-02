"""jetlink2pnw: the shadow model never changes what modeld publishes or when, and the link's faults stay in jetlink_shadowd."""
import gc
import os
import re
import subprocess
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from opendbc.car.structs import car
from openpilot.cereal import messaging
from openpilot.cereal.services import SERVICE_LIST
from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.selfdrive.modeld import modeld as M
from openpilot.system.jetlink_pnw import adapter as J, net, tap
from openpilot.system.jetlink_pnw.tests.loopback import FRAME, SMALL, Drive, Server, ShadowProcess, plan, wait_for
from tinygrad.tensor import Tensor

STOCK_SERVICES = ["modelV2", "drivingModelData", "cameraOdometry"]
LIGHTNING = car.CarParams.new_message(brand="ford", carFingerprint="FORD_F_150_LIGHTNING_MK1")


@pytest.fixture
def on():
  Params().put_bool("DisableJetlink", False, block=True)


def published(d) -> list[tuple[str, bytes]]:
  """All that modeld sent, less the two clock readings."""
  out = []
  for _, service, msg in d.sent:
    b = msg.as_builder()
    b.logMonoTime = 0
    if service != "cameraOdometry":
      getattr(b, service).modelExecutionTime = 0
    out.append((service, b.to_bytes()))
  return out


def blink(d):
  d.desire = 3 if 40 <= d.frame < 70 else 0


# -- what modeld publishes ----------------------------------------------------------------

@pytest.mark.parametrize("fault", ["none", "silent", "late", "close", "nan", "not_finite", "shadowd not there"])
def test_modeld_publishes_the_same_bytes_with_any_link(monkeypatch, tmp_path, fault):
  Params().put_bool("DisableJetlink", True, block=True)
  off = Drive(monkeypatch, frames=120, on_frame=blink).run()
  Params().put_bool("DisableJetlink", False, block=True)
  server = Server(fault=lambda frame_id, s: fault if s.frames > 20 and fault != "none" else None)
  if fault == "shadowd not there":
    monkeypatch.setattr(J, "READY", tmp_path / "missing")
    with_link = Drive(monkeypatch, frames=120, on_frame=blink).run()
    assert server.frames == 0
    server.close()
  else:
    with ShadowProcess(monkeypatch, server, tmp_path) as shadow:
      with_link = Drive(monkeypatch, frames=120, on_frame=blink).run()
      wait_for(lambda: server.frames > 20)
      if fault not in ("none", "late"):
        wait_for(lambda: any(m.dropReason for m in shadow.messages))
  assert with_link.services == off.services == STOCK_SERVICES
  assert len(off.sent) == 360 and published(with_link) == published(off)
  assert {plan(m) for _, m, _ in with_link.of("modelV2")} == {SMALL}


def test_nothing_else_that_drives_reads_the_shadow_message():
  """customReserved7, 15 and 16 are named in the shadow's own files and the message definitions, and for the curve speed (bigcurve3pnw: customReserved7
  in plannerd, its ignore list in process_replay and VTSC's big_path()). Nowhere else in the tree."""
  found = subprocess.run(["git", "grep", "-lE", "customReserved(7|15|16)", "--", "*.py", "*.cc", "*.h", "*.capnp"], cwd=BASEDIR,
                         capture_output=True, text=True, check=True).stdout.split()
  allowed = {f"openpilot/{f}" for f in (
    "cereal/log.capnp", "cereal/custom.capnp", "cereal/services.py", "system/jetlink_pnw/shadowd.py", "system/jetlink_pnw/tap.py",
    "system/jetlink_pnw/measure_early.py", "system/jetlink_pnw/switch.py",
    "selfdrive/controls/plannerd.py", "selfdrive/controls/lib/vtsc_pnw/vtsc_pnw.py",
    "selfdrive/test/process_replay/process_replay.py")}   # jlswitch2pnw: see test_switch.py
  assert "openpilot/cereal/log.capnp" in found and {f for f in found if "/tests/" not in f} <= allowed
  # and what may come back to modeld is only tap.choose(), into the message (test_switch.py)
  assert re.findall(r"\btap\b.*", Path(M.__file__).read_text()) == [
    "tap import FrameTap", "tap = None if demo else jetlink_tap(CP)", "tap is not None:", "tap.arrived(meta_main.timestamp_eof)",
    "tap is not None and model.nonfinite.settled:",
    "tap.before(model, inputs, meta_main.frame_id, v_ego, sm)",
    "tap is not None:  # jlswitch2pnw: the big model's values may come in here. prev_action stays the small model's own",
    "tap.choose(modelv2_send.modelV2, meta_main.frame_id, v_ego, action, sm, model.nonfinite.good_run)",
    "tap is not None:  # last: this frame is out, and nothing comes back from here", "tap.send(model, inputs, meta_main.frame_id, v_ego, action)",
    "tap is not None:  # jlswitch2pnw: the big model ends here too", "tap.bad_frame(meta_main.frame_id, v_ego)"]


def test_the_frames_are_not_logged_and_the_answers_are():
  assert [SERVICE_LIST[f"customReserved{n}"].should_log for n in (7, 16, 15)] == [False, False, True]


@pytest.mark.parametrize("why", ["disabled", "another car", "a Tesla without a network adapter"])
def test_off_loads_no_tap(monkeypatch, tmp_path, why):
  import openpilot.system.jetlink_pnw as package
  for name in ("switch", "early", "tap"):
    monkeypatch.delitem(sys.modules, f"openpilot.system.jetlink_pnw.{name}", raising=False)
    monkeypatch.delattr(package, name, raising=False)
  Params().put_bool("DisableJetlink", why == "disabled", block=True)
  threads, d = threading.active_count(), Drive(monkeypatch, frames=10)
  if why != "disabled":
    monkeypatch.setattr(net, "INTERFACES", tmp_path)
    who = {"brand": "ford", "carFingerprint": "FORD_ESCAPE_MK4"} if why == "another car" else {"brand": "tesla", "carFingerprint": "TESLA_MODEL_S_HW3"}
    Params().put("CarParams", car.CarParams.new_message(**who).to_bytes(), block=True)
  d.run()
  assert not [n for n in ("switch", "early", "tap") if f"openpilot.system.jetlink_pnw.{n}" in sys.modules] and threading.active_count() == threads


@pytest.mark.parametrize("why", ["package missing", "toggle unreadable"])
def test_a_tap_that_cannot_start_does_not_stop_modeld(on, monkeypatch, why):
  taps, lines, start = [], [], M.jetlink_tap
  monkeypatch.setattr(M, "jetlink_tap", lambda CP: taps.append(start(CP)) or taps[-1])
  monkeypatch.setattr(M.cloudlog, "exception", lines.append)
  if why == "package missing":
    monkeypatch.setitem(sys.modules, "openpilot.system.jetlink_pnw.tap", None)
  else:
    real = M.Params

    class Broken:
      def __getattr__(self, name):
        return getattr(real(), name)

      def get_param_path(self, key):
        raise RuntimeError(key)
    monkeypatch.setattr(M, "Params", Broken)
  assert [s for _, s, _ in Drive(monkeypatch, frames=10).run().sent] == STOCK_SERVICES * 10
  assert taps == [None] and len(lines) == 1 and "the small model drives alone" in lines[0]


def test_the_demo_has_no_tap(on, monkeypatch):
  monkeypatch.setattr(M, "jetlink_tap", lambda CP: pytest.fail("a tap in the demo"))
  d = Drive(monkeypatch, frames=1)
  monkeypatch.setattr(M, "get_demo_car_params", lambda: LIGHTNING.as_reader(), raising=False)
  with pytest.raises(Exception) as e:
    M.main(demo=True)
  assert type(e.value).__name__ == "Done" and d.sent


# -- the time the copy takes from modeld --------------------------------------------------

class Clock:
  """time for tap.py: each reading of it takes `step` seconds."""
  def __init__(self, step=0.0):
    self.now, self.step = 100.0, step

  def monotonic(self):
    self.now += self.step
    return self.now

  CLOCK_BOOTTIME = 7

  def monotonic_ns(self):
    return int(self.now * 1e9)

  def clock_gettime_ns(self, clock):
    return self.monotonic_ns()


@pytest.fixture
def frame_tap(monkeypatch, tmp_path):
  monkeypatch.setattr(J, "READY", tmp_path / "ready")
  J.beat("test")
  clock, sent = Clock(), []
  monkeypatch.setattr(tap, "time", clock)
  t = tap.FrameTap()
  t.sock = SimpleNamespace(send=sent.append)
  model = SimpleNamespace(input_queues={"new_img": Tensor(np.random.default_rng(0).integers(0, 256, FRAME, np.uint8), device="CPU").realize()})
  inputs = {"desire_pulse": np.zeros(8, np.float32), "traffic_convention": np.array([1., 0.]), "action_t": np.array([.3, .4], np.float32)}

  def send(model_s=0.0, waited=0.0, frame_id=1):
    """A frame that waited for modeld and then took model_s in it. The camera's clock is another one than ours."""
    t.arrived(int((clock.now - 55.0 - waited) * 1e9))
    clock.now += model_s
    t.send(model, inputs, frame_id, 20.0, SimpleNamespace(desiredCurvature=.01, desiredAcceleration=.5))
  return t, sent, send, model, clock


def test_a_late_frame_is_not_copied_and_counts_from_its_arrival(frame_tap):
  t, sent, send, model, _ = frame_tap
  send(model_s=.030)
  got = messaging.log_from_bytes(sent[0]).customReserved16
  assert got.frame == model.input_queues["new_img"].numpy().tobytes() and got.skipped == 0
  send(model_s=tap.LATE_S + .001)
  assert len(sent) == 1 and t.skipped == 1
  send(model_s=.040, waited=.006)   # not late by the time in modeld alone
  assert len(sent) == 1 and t.skipped == 2
  # the next frame arrives at 50 ms: 6 ms stay for the message, which cannot be stopped halfway, and any end after 48 ms counts as slow
  assert tap.END_S <= .044 + 1e-9 and tap.LATE_S + tap.SEND_S <= .048 + 1e-9


def takes(t, sent, clock, copy_ms, tail_ms):
  """The copy and the message take this long."""
  size = int(np.prod(FRAME))

  class Timed(bytearray):
    def __setitem__(self, at, piece):
      super().__setitem__(at, piece)
      clock.now += copy_ms * 1e-3 / -(-size // tap.CHUNK)

  def tail(dat):
    sent.append(dat)
    clock.now += tail_ms * 1e-3
  t.frame, t.sock = Timed(size), SimpleNamespace(send=tail)


def test_the_frames_of_the_real_comma_are_sent_and_end_in_time(frame_tap):
  """Measured parked on 2026-12-25, in ms: ages to 40.6, the copy 1.66 / 1.79 / 2.54 (min / median / max), the message .40 / .64 / 3.08."""
  t, sent, send, _, clock = frame_tap
  frames = [(age, copy, tail) for age in (35., 36.4, 37.4, 38.6, 40.6, 41.) for copy in (1.7, 1.8, 2., 2.6) for tail in (.4, .64, 1.3, 3.1)]
  for age, copy, tail in frames:
    takes(t, sent, clock, copy, tail)
    send(model_s=age * 1e-3)
    assert t.age() < .048
  assert len(sent) == len(frames) and t.skipped == t.slow == 0


def test_a_copy_that_would_end_too_late_for_the_next_frame_is_given_up(frame_tap):
  """4.9 ms is under COPY_S, but not at this age."""
  t, sent, send, _, clock = frame_tap
  takes(t, sent, clock, 4.9, 3.)
  send(model_s=.036)
  assert len(sent) == 1
  send(model_s=.041)
  assert len(sent) == 1 and t.skipped == 1 and t.age() < tap.END_S + .0005


def test_a_message_that_ends_near_the_next_frame_five_times_ends_the_shadow(frame_tap, monkeypatch):
  t, sent, send, _, clock = frame_tap
  lines = []
  monkeypatch.setattr(tap, "cloudlog", SimpleNamespace(error=lines.append))
  takes(t, sent, clock, 1.8, 5.3)   # it ends at 48.1 ms
  for _ in range(20):
    send(model_s=.041)
  assert len(sent) == tap.SLOW_MAX and t.sock is None and len(lines) == 1


@pytest.mark.parametrize("where", ["late", "slow", "copy", "link"])
def test_a_broken_log_does_not_stop_modeld(frame_tap, monkeypatch, where):
  t, _, send, model, clock = frame_tap
  asked = []

  def broken(line):
    asked.append(line)
    raise OSError("no log")
  monkeypatch.setattr(tap, "cloudlog", SimpleNamespace(warning=broken, error=broken, exception=broken))
  if where == "slow":
    clock.step = .001
  elif where == "copy":
    model.input_queues = {}
  elif where == "link":
    monkeypatch.setattr(J, "link_is_up", lambda: 1 / 0)
  for _ in range(tap.LATE_WARN):
    send(model_s=.045 if where == "late" else 0.)
  assert asked and t.sock is None


def test_the_count_of_late_frames_starts_again_with_the_link(frame_tap, monkeypatch):
  _, _, send, _, _ = frame_tap
  lines = []
  monkeypatch.setattr(tap, "cloudlog", SimpleNamespace(warning=lines.append))
  for expected in (1, 2):   # a new link is a new episode
    for _ in range(150):
      send(model_s=.045)
    assert len(lines) == expected
    J.READY.unlink()
    send(model_s=.045)
    J.beat("test")


@pytest.mark.parametrize("given_up, ends", [(9, True), (2, False)])   # of 10 frames
def test_a_shadow_that_gives_up_most_copies_ends(frame_tap, monkeypatch, given_up, ends):
  """Frames too old to start cost nothing, and a drive has seconds of them."""
  t, sent, send, _, clock = frame_tap
  lines = []
  monkeypatch.setattr(tap, "cloudlog", SimpleNamespace(warning=lambda line: None, error=lines.append))

  def frames(n, copy_ms, model_s=.041):
    takes(t, sent, clock, copy_ms, 0.)
    for _ in range(n):
      send(model_s=model_s)
  frames(1000, 1.8, model_s=.045)
  assert t.sock is not None and t.given_up == 0
  for _ in range(1000):   # 8 minutes
    frames(given_up, 4.9)
    if t.sock is None:
      break
    frames(10 - given_up, 1.8)
    frames(1, 1.8, model_s=.045)   # it does not start the count again
  assert (t.sock is None) == ends and t.slow == 0 and len(lines) == ends
  if ends:
    assert len(sent) < 20 and "100 more copies given up than sent" in lines[0]


def test_frames_that_are_always_late_are_in_the_log_once(frame_tap, monkeypatch):
  _, sent, send, _, _ = frame_tap
  lines = []
  monkeypatch.setattr(tap, "cloudlog", SimpleNamespace(warning=lines.append))

  def late(n):
    for _ in range(n):
      send(model_s=.045)
  late(99)
  send()
  late(99)
  assert lines == [] and len(sent) == 1, "a frame that is sent starts the count again"
  late(200)
  assert len(lines) == 1 and "100 frames" in lines[0] and "45.0 ms" in lines[0]
  send()
  late(100)
  assert len(lines) == 2 and len(sent) == 2


@pytest.mark.parametrize("model_s, last", [(0., tap.SLOW_MAX), (.0405, tap.GIVEN_UP_MAX)])
def test_a_slow_copy_is_given_up_halfway_and_ends_the_shadow(frame_tap, monkeypatch, model_s, last):
  t, sent, send, _, clock = frame_tap
  lines = []
  monkeypatch.setattr(tap, "cloudlog", SimpleNamespace(warning=lambda line: None, error=lines.append))
  takes(t, sent, clock, 12., 0.)   # 1 ms a piece
  for _ in range(2 * last):
    before = clock.now
    send(model_s=model_s)
    assert clock.now - before - model_s < tap.COPY_S + .0011, "a copy holds modeld no longer than its limit and one piece"
  assert sent == [] and t.sock is None and t.skipped == last and len(lines) == 1 and "no shadow frames this drive" in lines[0]


@pytest.mark.parametrize("where", ["the buffer", "the socket"])
def test_all_of_the_send_counts_against_the_limit(frame_tap, monkeypatch, where):
  t, sent, send, model, clock = frame_tap
  lines = []
  monkeypatch.setattr(tap, "cloudlog", SimpleNamespace(error=lines.append))

  def slow(result):
    clock.now += tap.SEND_S + .001
    return result
  if where == "the socket":
    t.sock = SimpleNamespace(send=lambda dat: slow(sent.append(dat)))
  else:
    buffer = model.input_queues["new_img"]._buffer()
    model.input_queues = {"new_img": SimpleNamespace(_buffer=lambda: slow(buffer))}
  for _ in range(20):
    send()
  assert t.sock is None and len(lines) == 1 and len(sent) == (tap.SLOW_MAX if where == "the socket" else 0)
  assert where == "the socket" or not any(t.frame), "no piece is read when the time is over before the first"


def test_a_copy_that_ends_too_late_is_not_sent(frame_tap):
  """The last piece took it over the limit: the message is more work, for a frame that is already too slow."""
  t, sent, send, _, clock = frame_tap
  size = int(np.prod(FRAME))

  class Slow(bytearray):
    def __setitem__(self, at, piece):
      clock.now += tap.COPY_S / (-(-size // tap.CHUNK) - .5)   # only the last piece goes over it
      super().__setitem__(at, piece)
  t.frame = Slow(size)
  send()
  assert sent == [] and t.skipped == 1 and t.slow == 1


def test_the_frame_is_bytes_which_the_comma_needs(frame_tap, monkeypatch):
  """pycapnp 2.1.0 of AGNOS takes no memoryview for Data; the laptop's 2.2.2 does."""
  _, _, send, _, _ = frame_tap
  body = SimpleNamespace()
  monkeypatch.setattr(tap.log.Event, "new_message", lambda: SimpleNamespace(init=lambda service: body, to_bytes=lambda: b""))
  send()
  assert type(body.frame) is bytes and len(body.frame) == np.prod(FRAME)


def test_a_frame_too_large_for_the_queue_ends_the_tap_and_not_modeld(frame_tap, monkeypatch):
  """msgq asserts 3 messages to a queue: an abort that no except catches. The real socket is not asked."""
  t, sent, send, model, clock = frame_tap
  lines = []
  monkeypatch.setattr(tap, "cloudlog", SimpleNamespace(exception=lines.append))
  largest = SERVICE_LIST[tap.SERVICE].queue_size // 3 - 1024
  model.input_queues = {"new_img": Tensor(np.zeros(largest, np.uint8), device="CPU").realize()}
  send()
  assert len(sent) == 1
  model.input_queues = {"new_img": Tensor(np.zeros(largest + 1, np.uint8), device="CPU").realize()}
  clock.step = .01   # the comma would be too slow for it: the reason must still be the size
  send()
  assert len(sent) == 1 and t.sock is None and len(lines) == 1 and len(t.frame) == largest, "no memory taken, no copy"


def test_the_largest_frame_we_allow_is_one_msgq_takes(monkeypatch, tmp_path):
  monkeypatch.setattr(J, "READY", tmp_path / "ready")
  for limit in ("LATE_S", "END_S", "COPY_S", "SEND_S"):
    monkeypatch.setattr(tap, limit, 10.)
  J.beat("test")
  t = tap.FrameTap()
  sock = messaging.sub_sock(tap.SERVICE, conflate=True, timeout=1000)
  model = SimpleNamespace(input_queues={"new_img": Tensor(np.zeros(SERVICE_LIST[tap.SERVICE].queue_size // 3 - 1024, np.uint8), device="CPU").realize()})
  t.arrived(time.monotonic_ns())
  t.send(model, {"desire_pulse": np.zeros(8), "traffic_convention": np.zeros(2), "action_t": np.zeros(2)}, 7, 0.,
         SimpleNamespace(desiredCurvature=0., desiredAcceleration=0.))
  assert messaging.log_from_bytes(sock.receive()).customReserved16.frameId == 7


def test_a_copy_that_fails_ends_the_shadow_and_not_modeld(frame_tap, monkeypatch):
  t, sent, send, model, _ = frame_tap
  lines = []
  monkeypatch.setattr(tap, "cloudlog", SimpleNamespace(exception=lines.append))
  model.input_queues = {}
  for _ in range(3):
    send()
  assert sent == [] and t.sock is None and len(lines) == 1


def test_the_copy_leaves_no_garbage(frame_tap):
  """modeld runs with the garbage collector off: a reference cycle per frame is memory that never comes back."""
  _, sent, send, _, _ = frame_tap
  send()
  gc.collect()
  gc.disable()
  try:
    for _ in range(50):
      send()
    assert len(sent) == 51 and gc.collect() < 50, "not one object per frame"
  finally:
    gc.enable()


def test_no_copy_without_a_live_shadowd(frame_tap, monkeypatch):
  """Finding 7: a mark that a killed or hanging jetlink_shadowd left behind is no link."""
  t, sent, send, _, _ = frame_tap
  now = time.monotonic_ns()
  monkeypatch.setattr(J, "time", SimpleNamespace(monotonic_ns=lambda: now + int(J.BEAT_S * 1e9) + 1))
  send()
  assert J.READY.exists() and sent == []
  monkeypatch.setattr(J, "time", SimpleNamespace(monotonic_ns=lambda: now + int(J.BEAT_S * 0.9e9)))
  send()
  assert len(sent) == 1
  J.READY.unlink()
  send()
  assert len(sent) == 1


def test_no_tap_on_another_car(monkeypatch):
  monkeypatch.setattr(tap, "reserve_queue", lambda: pytest.fail("memory for a tap that never runs"))
  assert M.jetlink_tap(car.CarParams.new_message(brand="ford", carFingerprint="FORD_ESCAPE_MK4").as_reader()) is None


def test_the_queue_has_its_memory_before_the_first_frame():
  """Finding 4: a full /dev/shm must be an error here, not a SIGBUS in modeld later."""
  t = tap.FrameTap()
  st = os.stat(f"/dev/shm/msgq_{os.environ['OPENPILOT_PREFIX']}/{tap.SERVICE}")
  assert t.sock is not None and st.st_blocks * 512 >= st.st_size > SERVICE_LIST[tap.SERVICE].queue_size


def test_a_full_dev_shm_means_no_tap_and_a_running_modeld(on, monkeypatch):
  def full(*args):
    raise OSError(28, "No space left on device")
  monkeypatch.setattr(tap.os, "posix_fallocate", full)
  assert [s for _, s, _ in Drive(monkeypatch, frames=10).run().sent] == STOCK_SERVICES * 10


def test_a_reader_that_hangs_does_not_hold_the_copy(monkeypatch, tmp_path):
  """msgq has no back pressure: 100 frames to a reader that never reads. Generous for a busy laptop; the comma's time is measured parked."""
  monkeypatch.setattr(J, "READY", tmp_path / "ready")
  monkeypatch.setattr(J, "BEAT_S", 60.)
  J.beat("test")
  sock = messaging.sub_sock(tap.SERVICE, conflate=True, timeout=100)
  t = tap.FrameTap()
  for limit in ("LATE_S", "END_S", "COPY_S", "SEND_S"):
    monkeypatch.setattr(tap, limit, 10.)
  model = SimpleNamespace(input_queues={"new_img": Tensor(np.zeros(FRAME, np.uint8), device="CPU").realize()})
  inputs = {"desire_pulse": np.zeros(8), "traffic_convention": np.zeros(2), "action_t": np.zeros(2)}
  action = SimpleNamespace(desiredCurvature=0., desiredAcceleration=0.)
  took = []
  for i in range(100):
    start = time.perf_counter()
    t.arrived(0)
    t.send(model, inputs, i, 0., action)
    took.append(time.perf_counter() - start)
  assert t.sock is not None and np.median(took) < .01
  sock.receive()   # the reader fell out of the queue; it is back at the next frame, and nothing old comes
  t.send(model, inputs, 100, 0., action)
  assert messaging.log_from_bytes(sock.receive()).customReserved16.frameId == 100
