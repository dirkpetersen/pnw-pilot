"""jetlink2pnw test harness: the real modeld.main() loop and frame copy, the real jetlink_shadowd loop and Jetlink client, over a
loopback TCP link to a small server that answers Jetlink's protocol. Faked: camerad, the small model's network, the clock's pace."""
import contextlib
import socket
import threading
import time
from types import SimpleNamespace

import numpy as np

from jetlink import protocol as P
from jetlink.client import JetlinkClient
from jetlink.openpilot import link
from jetlink.openpilot.link import INFERENCE_TIMEOUT
from jetlink.spec import ModelSpec
from jetlink.transport.base import LinkError
from jetlink.transport.tcp import TcpTransport
from opendbc.car.structs import car
from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.selfdrive.modeld import modeld as M
from openpilot.selfdrive.modeld.helpers import NonFiniteGuard
from openpilot.selfdrive.modeld.parse_model_outputs import Parser
from openpilot.system.jetlink_pnw import adapter as J, shadowd, tap
from tinygrad.tensor import Tensor

SLICES = {k: slice(*v) for k, v in {
  'lane_lines': (0, 528), 'lane_lines_prob': (528, 536), 'road_edges': (536, 800), 'meta': (800, 855), 'desire_pred': (855, 887),
  'pose': (887, 899), 'wide_from_device_euler': (899, 905), 'road_transform': (905, 917), 'plan': (917, 1907), 'lead': (1907, 2051),
  'lead_prob': (2051, 2054), 'desire_state': (2054, 2062), 'action': (2062, 2066), 'hidden_state': (2066, 18450), 'pad': (18450, 18452)}.items()}
INPUTS = {'new_img': (2, 6, 128, 256), 'desire': (8,), 'traffic_convention': (1, 2), 'action_t': (1, 2),
          'state_img_q': (2, 5, 6, 128, 256), 'state_desire_q': (132, 1, 8), 'state_feat_q': (128, 1, 16384)}
SPEC = ModelSpec(sha256='a' * 64, nbytes=1, frame_skip=4, input_shapes=INPUTS, checkpoint=None, output_slices=SLICES,
                 output_shapes={'outputs': (1, 18452)} | {f'next_{n}': s for n, s in INPUTS.items() if n.startswith('state_')})
SLACK = 12   # every time limit of the link times this, so a busy test machine is not read as a slow server
SMALL, BIG = 1.0, 2.0   # the plan and the action each model gives, so a message says whose it is
FRAME = (2, 6, 128, 256)


def raw_output(plan: float) -> np.ndarray:
  out = np.zeros(18452, np.float32)
  out[SLICES['plan']][:495] = plan
  out[SLICES['action']][:2] = plan
  out[SLICES['meta']] = out[SLICES['lead_prob']] = plan   # so that each model has its own
  out[SLICES['lane_lines']][:264] = out[SLICES['lead']][:72] = plan
  return out


class Server:
  """One connection after another. `fault(frame_id, server)` may say what to do with a frame: None answers it, 'late' answers
  after `delay` (x SLACK), 'silent' never, 'close' drops the link, 'nan' and 'not_finite' answer badly."""
  running: list['Server'] = []   # not closed yet: conftest.py does it when a test failed
  def __init__(self, spec=SPEC, fault=lambda frame_id, server: None, delay=0.1):
    self.spec, self.fault, self.delay = spec, fault, delay
    self.clients = []
    self.listener = TcpTransport.listen('127.0.0.1', 0)
    self.port = self.listener.getsockname()[1]
    self.connections, self.frames, self.resets, self.desires, self.images = 0, 0, 0, [], []
    self.thread = threading.Thread(target=self._serve, daemon=True)
    self.thread.start()
    self.running.append(self)

  def close(self):
    if self not in self.running:
      return
    self.running.remove(self)
    self.listener.shutdown(socket.SHUT_RDWR)   # wakes the accept, which a close alone does not
    self.listener.close()
    # and both ends of every connection: the garbage collector reports an open one in the middle of a later test, which then fails
    end = time.monotonic() + 10
    while self.thread.is_alive() and time.monotonic() < end:
      self.close_clients()
      self.thread.join(0.05)
    self.close_clients()
    assert not self.thread.is_alive()

  def close_clients(self):
    for client in self.clients:
      client.close()

  def _serve(self):
    while True:
      try:
        sock = self.listener.accept()[0]
      except OSError:
        return   # the test closed it
      self.connections += 1
      link = TcpTransport(sock)
      try:
        while self._answer(link):
          pass
      except LinkError:
        continue   # the client left
      finally:
        link.close()

  def _answer(self, link) -> bool:
    msg = link.recv(timeout=30.0)
    if msg.msg_type == P.Msg.HELLO_REQ:
      link.send_json(P.Msg.HELLO_RESP, msg.seq, {'device': 'loopback'})
    elif msg.msg_type == P.Msg.PING:
      link.send(P.Msg.PONG, msg.seq)
    elif msg.msg_type == P.Msg.ENGINE_REQ:
      link.send_json(P.Msg.ENGINE_RESP, msg.seq, {'state': 'ready', 'sha256': self.spec.sha256, 'spec': self.spec.to_dict()})
    elif msg.msg_type == P.Msg.INFER_REQ:
      return self._infer(link, msg)
    return True

  def _infer(self, link, msg) -> bool:
    frame_id, flags = P.unpack_infer_req(msg.payload)
    self.frames += 1
    self.resets += bool(flags & P.Flag.RESET_QUEUES)
    self.images.append((frame_id, bytes(msg.payload)[-49]))   # the last byte of the frame, before the 12 packed floats
    self.desires.append(np.frombuffer(bytes(msg.payload)[-48:-16], np.float32).copy())
    what = self.fault(frame_id, self)
    if what == 'close':
      return False
    if what == 'silent':
      return True
    if what == 'late':
      time.sleep(self.delay * SLACK)
    out = raw_output(BIG)
    if what == 'nan':
      out[SLICES['plan'].start] = np.nan
    status = P.Status.NOT_FINITE if what == 'not_finite' else P.Status.OK
    # the reply is the outputs less hidden_state
    body = np.delete(out, np.r_[self.spec.output_slices['hidden_state']]).tobytes()
    link.send(P.Msg.INFER_RESP, msg.seq, (P.pack_infer_resp(frame_id, status, 0, 0, 15000), body))
    return True

  def open_client(self, deadline):
    client = JetlinkClient.open_tcp('127.0.0.1', self.port, deadline=deadline, name='test')
    self.clients.append(client)
    return client

  def connect(self, should_stop=None):
    client = self.open_client(INFERENCE_TIMEOUT * SLACK)
    client.hello(timeout=2.0)
    return client, client.ensure_engine(self.spec.sha256, self.spec.nbytes)


class Small:
  """The small model without its network: ModelState's attributes, its guard, its parser and its desire edge."""
  bad = staticmethod(lambda run: False)   # is the output of this run not finite?

  def __init__(self, cam_w, cam_h, chestnut=False):
    self.vision_input_names = ('img', 'big_img')
    self.chestnut = chestnut
    self.output_slices = SLICES
    self.nonfinite = NonFiniteGuard('modeld')
    self.prev_desire = np.zeros(8, np.float32)
    self.history = 0
    self.runs = 0
    self.input_queues = self.state_pairs = {}

  def reset_state(self):
    self.history = 0

  def run(self, bufs, transforms, inputs, after_enqueue=None):
    self.runs += 1
    self.history += 1
    inputs['desire_pulse'][0] = 0
    self.prev_desire[:] = inputs['desire_pulse']
    self.input_queues = {'new_img': Tensor(np.full(FRAME, self.runs % 251, np.uint8), device='CPU').realize()}
    out = raw_output(SMALL)
    if self.bad(self.runs):
      out[0] = np.nan
    if not self.nonfinite.ok(out):
      return None
    return Parser().parse_outputs({k: out[np.newaxis, v] for k, v in SLICES.items()})


class Done(Exception):
  pass


class Drive:
  """run(): modeld.main() for up to `frames` camera frames, or until until(drive) is true. sent = (time, service, message)."""
  def __init__(self, monkeypatch, frames=400, until=None, on_frame=lambda drive: None, pace=0.004, small=Small):
    self.sent, self.small, self.frame = [], None, 0
    self.frames, self.until, self.on_frame = frames, until, on_frame
    self.desire, self.blinker = 0, False
    drive = self

    class Vipc:
      width, height, buffer_len = 1928, 1208, 1
      available_streams = staticmethod(lambda name, block=False: {M.VisionStreamType.VISION_STREAM_WIDE_ROAD})
      frame_id = timestamp_sof = timestamp_eof = 0

      def __init__(self, *args):
        pass

      def connect(self, block):
        return True

      def recv(self):
        drive.on_frame(drive)
        if drive.frame >= drive.frames or (drive.until is not None and drive.until(drive)):
          raise Done
        drive.frame += 1
        time.sleep(pace)   # not 20 Hz: the frame count is what matters
        self.frame_id, self.timestamp_sof, self.timestamp_eof = drive.frame, drive.frame * 50_000_000, drive.frame * 50_000_000
        return SimpleNamespace(data=np.zeros(8, np.uint8))

    class Pub:
      def __init__(self, services):
        drive.services = list(services)

      def send(self, service, msg):
        assert service in drive.services
        drive.sent.append((time.monotonic(), service, msg.as_reader()))

    def make_small(cam_w, cam_h, chestnut):
      drive.small = small(cam_w, cam_h, chestnut)
      return drive.small

    class DH:
      lane_change_state = lane_change_direction = 0

      def __init__(self, CP):
        pass

      @property
      def desire(self):
        return drive.desire

      def update(self, *args):
        pass

    class Sub(M.SubMaster):
      def update(self, timeout=100):
        # a calibrated car: modelV2 is valid only after the first extrinsicsCalibration
        msgs = [messaging.new_message(s, valid=True) for s in ('deviceState', 'narrowRoadCameraState', 'extrinsicsCalibration', 'carState')]
        msgs[0].deviceState.deviceType, msgs[1].narrowRoadCameraState.sensor, msgs[2].extrinsicsCalibration.rpyCalib = 'tizi', 'ox03c10', [0., 0., 0.]
        msgs[3].carState.leftBlinker = drive.blinker
        self.update_msgs(time.monotonic(), [m.as_reader() for m in msgs])
    monkeypatch.setattr(M, 'SubMaster', Sub)
    monkeypatch.setattr(M, 'VisionIpcClient', Vipc)
    monkeypatch.setattr(M, 'PubMaster', Pub)
    monkeypatch.setattr(M, 'ModelState', make_small)
    monkeypatch.setattr(M, 'DesireHelper', DH)
    monkeypatch.setattr(M, 'config_realtime_process', lambda *a: None)
    monkeypatch.setattr(M, 'gc', SimpleNamespace(disable=lambda: None))
    Params().put("CarParams", car.CarParams.new_message(brand="ford", carFingerprint="FORD_F_150_LIGHTNING_MK1").to_bytes(), block=True)

  def run(self):
    try:
      M.main()
    except Done:
      pass
    return self

  def of(self, service):
    return [(t, getattr(m, service), m.valid) for t, s, m in self.sent if s == service]


class ShadowProcess:
  """jetlink_shadowd's run() on a thread, against `server`. messages: what it logged."""
  def __init__(self, monkeypatch, server, tmp_path):
    self.server, self.stopping, self.messages, self.waits = server, False, [], []
    self.copying_for_nothing = False   # modeld was told there is a link while there was none
    ready = tmp_path / 'ready'
    monkeypatch.setattr(J, 'READY', ready)
    monkeypatch.setattr(shadowd, 'LOG_EVERY', 1)
    monkeypatch.setattr(shadowd, 'FRAME_TIMEOUT_MS', 100)
    monkeypatch.setattr(shadowd, 'PORT_POLL_S', 1e9)   # one sleep for each pause
    monkeypatch.setattr(shadowd, 'RESET_GAP', 10**6)   # and a gap of 10 frames is normal at this pace. It has its own test
    for limit in ('LATE_S', 'END_S', 'COPY_S', 'SEND_S'):
      monkeypatch.setattr(tap, limit, 10.)   # a busy laptop is not a slow comma

    def open_link(parts, link_):
      if self.stopping:
        raise Done
      link_.client, spec = server.connect()
      link_.client.deadline = INFERENCE_TIMEOUT   # as the real one leaves it
      return link_.client, spec
    monkeypatch.setattr(link, 'open_link', open_link)
    monkeypatch.setattr(J, '_limit_network', lambda: None)

    def sleep(seconds):
      self.waits.append(seconds)
      self.copying_for_nothing |= ready.exists()
      if self.stopping:
        raise Done
      time.sleep(0.01)
    monkeypatch.setattr(shadowd, 'time', SimpleNamespace(sleep=sleep, perf_counter=time.perf_counter, monotonic=time.monotonic,
                                                         monotonic_ns=time.monotonic_ns))

    class Pub:
      def __init__(self, services):
        assert services == ['customReserved7', 'customReserved15']

      def send(_, service, msg):
        if not self.stopping and service == 'customReserved15':   # the end of the test is a lost link too
          self.messages.append(msg.as_reader().customReserved15)
    monkeypatch.setattr(shadowd, 'messaging', SimpleNamespace(new_message=messaging.new_message, sub_sock=messaging.sub_sock, PubMaster=Pub,
                                                              drain_sock_raw=messaging.drain_sock_raw))
    self.ready = ready
    self.thread = threading.Thread(target=self._run, daemon=True)

  def _run(self):
    with contextlib.suppress(Done):
      shadowd.run()

  def __enter__(self):
    self.thread.start()
    try:
      wait_for(self.ready.exists)
    except AssertionError:
      self.__exit__()   # `with` does not when this fails
      raise
    return self

  def __exit__(self, *exc):
    self.stopping = True
    self.server.close()
    while self.thread.is_alive():
      self.server.close_clients()
      self.thread.join(0.1)
    self.server.close_clients()   # one that connected last
    assert not self.ready.exists() and not self.copying_for_nothing

  def good(self):
    return [m for m in self.messages if not m.dropReason]


def wait_for(what, seconds=20):
  end = time.monotonic() + seconds
  while not what():
    assert time.monotonic() < end, 'timed out'
    time.sleep(0.005)


def plan(model_v2) -> float:
  return round(model_v2.position.x[0], 3)
