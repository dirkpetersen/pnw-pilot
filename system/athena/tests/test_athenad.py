import pytest
from contextlib import contextmanager
from functools import wraps
import json
import multiprocessing
import os
import requests
import shutil
import time
import threading
import queue
from dataclasses import asdict, replace
from datetime import datetime, timedelta

from websocket import ABNF
from websocket._exceptions import WebSocketConnectionClosedException

from cereal import messaging

from openpilot.common.params import Params
from openpilot.common.timeout import Timeout
from openpilot.system.athena import athenad
from openpilot.system.loggerd import uploader
from openpilot.system.athena.athenad import MAX_RETRY_COUNT, UPLOAD_SESS, dispatcher
from openpilot.system.athena.tests.helpers import HTTPRequestHandler, MockWebsocket, MockApi, EchoSocket
from openpilot.selfdrive.test.helpers import http_server_context
from openpilot.system.hardware.hw import Paths


def seed_athena_server(host, port):
  with Timeout(2, 'HTTP Server seeding failed'):
    while True:
      try:
        UPLOAD_SESS.put(f'http://{host}:{port}/qlog.zst', data='', timeout=10)
        break
      except requests.exceptions.ConnectionError:
        time.sleep(0.1)

def with_upload_handler(func):
  @wraps(func)
  def wrapper(*args, **kwargs):
    end_event = threading.Event()
    thread = threading.Thread(target=athenad.upload_handler, args=(end_event,))
    thread.start()
    try:
      return func(*args, **kwargs)
    finally:
      end_event.set()
      thread.join()
  return wrapper

def _wait_until(cond, timeout: float = 10.0) -> bool:
  end = time.monotonic() + timeout
  while time.monotonic() < end:
    if cond():
      return True
    time.sleep(0.01)
  return cond()


def _ack_forwarded_logs(end_event: threading.Event, forwarded: list[str], ack_delay: float = 0.) -> None:
  """Stand-in for the athena server: drains send_queue and acks forwardLogs the way it does.

  ack_delay paces the forward (log_handler sends the next file only once the previous one is
  acked), so a test can flip the metered param part-way through a backlog.
  """
  while not end_event.is_set():
    try:
      _, _, data = athenad.send_queue.get(timeout=0.05)
    except queue.Empty:
      continue
    msg = json.loads(data)
    if msg.get("method") != "forwardLogs":
      continue
    forwarded.append(msg["id"])
    if ack_delay:
      end_event.wait(ack_delay)
    athenad.log_recv_queue.put_nowait(json.dumps({"result": {"success": 1}, "id": msg["id"], "jsonrpc": "2.0"}))


@pytest.fixture
def mock_create_connection(mocker):
    return mocker.patch('openpilot.system.athena.athenad.create_connection')

@pytest.fixture
def host():
  with http_server_context(handler=HTTPRequestHandler, setup=seed_athena_server) as (host, port):
    yield f"http://{host}:{port}"

class TestAthenadMethods:
  @classmethod
  def setup_class(cls):
    athenad.Api = MockApi
    # NOTE: LOCAL_PORT_WHITELIST is no longer pinned here. It used to be {45454}, a hardcoded
    # host-global port that only test_start_local_proxy uses; that test now binds an ephemeral port
    # and whitelists the one it actually got. See the comment there.

  def setup_method(self):
    uploader.LINK_SETTLE_S = 0.0   # uploadpref2pnw: no wait after the first look at the link
    uploader._get_local_ip = lambda: "192.0.2.1"   # also when the test machine has no network
    uploader.force_wifi = False    # the uploader tests set it and leave it
    athenad.upload_link = uploader.UploadLink()
    athenad.hold_reason = None
    self.default_params = {
      "DongleId": "0000000000000000",
      "GithubSshKeys": "ssh-rsa AAAAB3NzaC1yc2EAAAADAQABAAABAQC307aE+nuHzTAgaJhzSf5v7ZZQW9gaperjhCmyPyl4PzY7T1mDGenTlVTN7yoVFZ9UfO9oMQqo0n1OwDIiqbIFxqnhrHU0cYfj88rI85m5BEKlNu5RdaVTj1tcbaPpQc5kZEolaI1nDDjzV0lwS7jo5VYDHseiJHlik3HH1SgtdtsuamGR2T80q1SyW+5rHoMOJG73IH2553NnWuikKiuikGHUYBd00K1ilVAK2xSiMWJp55tQfZ0ecr9QjEsJ+J/efL4HqGNXhffxvypCXvbUYAFSddOwXUPo5BTKevpxMtH+2YrkpSjocWA04VnTYFiPG6U4ItKmbLOTFZtPzoez private", # noqa: E501
      "GithubUsername": "commaci",
      "AthenadUploadQueue": [],
    }

    self.params = Params()
    for k, v in self.default_params.items():
      self.params.put(k, v)
    self.params.put_bool("GsmMetered", True)
    self.params.put_bool("OnPriorityNetwork", True)   # uploadpref2pnw: uploads go only on a preferred Wi-Fi

    athenad.upload_queue = queue.PriorityQueue()
    athenad.cur_upload_items.clear()
    athenad.cancelled_uploads.clear()

    for i in os.listdir(Paths.log_root()):
      p = os.path.join(Paths.log_root(), i)
      if os.path.isdir(p):
        shutil.rmtree(p)
      else:
        os.unlink(p)

  # *** test helpers ***

  @staticmethod
  def _wait_for_upload():
    now = time.monotonic()
    while time.monotonic() - now < 5:
      if athenad.upload_queue.qsize() == 0:
        break

  @staticmethod
  def _create_file(file: str, parent: str | None = None, data: bytes = b'') -> str:
    fn = os.path.join(Paths.log_root() if parent is None else parent, file)
    os.makedirs(os.path.dirname(fn), exist_ok=True)
    with open(fn, 'wb') as f:
      f.write(data)
    return fn


  # *** test cases ***

  def test_echo(self):
    assert dispatcher["echo"]("bob") == "bob"

  def test_get_message(self):
    with pytest.raises(TimeoutError) as _:
      dispatcher["getMessage"]("controlsState")

    end_event = multiprocessing.Event()

    pub_sock = messaging.pub_sock("deviceState")

    def send_deviceState():
      while not end_event.is_set():
        msg = messaging.new_message('deviceState')
        pub_sock.send(msg.to_bytes())
        time.sleep(0.01)

    p = multiprocessing.Process(target=send_deviceState)
    p.start()
    time.sleep(0.1)
    try:
      deviceState = dispatcher["getMessage"]("deviceState")
      assert deviceState['deviceState']
    finally:
      end_event.set()
      p.join()

  def test_list_data_directory(self):
    route = '2021-03-29--13-32-47'
    segments = [0, 1, 2, 3, 11]

    filenames = ['qlog.zst', 'qcamera.ts', 'rlog.zst', 'fcamera.hevc', 'ecamera.hevc', 'dcamera.hevc']
    files = [f'{route}--{s}/{f}' for s in segments for f in filenames]
    for file in files:
      self._create_file(file)

    resp = dispatcher["listDataDirectory"]()
    assert resp, 'list empty!'
    assert len(resp) == len(files)

    resp = dispatcher["listDataDirectory"](f'{route}--123')
    assert len(resp) == 0

    prefix = f'{route}'
    expected = list(filter(lambda f: f.startswith(prefix), files))
    resp = dispatcher["listDataDirectory"](prefix)
    assert resp, 'list empty!'
    assert len(resp) == len(expected)

    prefix = f'{route}--1'
    expected = list(filter(lambda f: f.startswith(prefix), files))
    resp = dispatcher["listDataDirectory"](prefix)
    assert resp, 'list empty!'
    assert len(resp) == len(expected)

    prefix = f'{route}--1/'
    expected = list(filter(lambda f: f.startswith(prefix), files))
    resp = dispatcher["listDataDirectory"](prefix)
    assert resp, 'list empty!'
    assert len(resp) == len(expected)

    prefix = f'{route}--1/q'
    expected = list(filter(lambda f: f.startswith(prefix), files))
    resp = dispatcher["listDataDirectory"](prefix)
    assert resp, 'list empty!'
    assert len(resp) == len(expected)

  def test_strip_extension(self):
    # any requested log file with an invalid extension won't return as existing
    fn = self._create_file('qlog.bz2')
    if fn.endswith('.bz2'):
      assert athenad.strip_zst_extension(fn) == fn

    fn = self._create_file('qlog.zst')
    if fn.endswith('.zst'):
      assert athenad.strip_zst_extension(fn) == fn[:-4]

  @pytest.mark.parametrize("compress", [True, False])
  def test_do_upload(self, host, compress):
    # random bytes to ensure rather large object post-compression
    fn = self._create_file('qlog', data=os.urandom(10000 * 1024))

    upload_fn = fn + ('.zst' if compress else '')
    item = athenad.UploadItem(path=upload_fn, url="http://localhost:1238", headers={}, created_at=int(time.time()*1000), id='')  # noqa: TID251
    with pytest.raises(requests.exceptions.ConnectionError):
      athenad._do_upload(item)

    item = athenad.UploadItem(path=upload_fn, url=f"{host}/qlog.zst", headers={}, created_at=int(time.time()*1000), id='')  # noqa: TID251
    resp = athenad._do_upload(item)
    assert resp.status_code == 201

  def test_upload_file_to_url(self, host):
    fn = self._create_file('qlog.zst')

    resp = dispatcher["uploadFileToUrl"]("qlog.zst", f"{host}/qlog.zst", {})
    assert resp['enqueued'] == 1
    assert 'failed' not in resp
    assert {"path": fn, "url": f"{host}/qlog.zst", "headers": {}}.items() <= resp['items'][0].items()
    assert resp['items'][0].get('id') is not None
    assert athenad.upload_queue.qsize() == 1

  def test_upload_file_to_url_duplicate(self, host):
    self._create_file('qlog.zst')

    url1 = f"{host}/qlog.zst?sig=sig1"
    dispatcher["uploadFileToUrl"]("qlog.zst", url1, {})

    # Upload same file again, but with different signature
    url2 = f"{host}/qlog.zst?sig=sig2"
    resp = dispatcher["uploadFileToUrl"]("qlog.zst", url2, {})
    assert resp == {'enqueued': 0, 'items': []}

  def test_upload_file_to_url_does_not_exist(self, host):
    not_exists_resp = dispatcher["uploadFileToUrl"]("does_not_exist.zst", "http://localhost:1238", {})
    assert not_exists_resp == {'enqueued': 0, 'items': [], 'failed': ['does_not_exist.zst']}

  @with_upload_handler
  def test_upload_handler(self, host):
    fn = self._create_file('qlog.zst')
    item = athenad.UploadItem(path=fn, url=f"{host}/qlog.zst", headers={}, created_at=int(time.time()*1000), id='', allow_cellular=True)  # noqa: TID251

    athenad.upload_queue.put_nowait(item)
    self._wait_for_upload()
    time.sleep(0.1)

    # TODO: verify that upload actually succeeded
    # TODO: also check that end_event and metered network raises AbortTransferException
    assert athenad.upload_queue.qsize() == 0

  @pytest.mark.parametrize("status,retry", [(500,True), (412,False)])
  @with_upload_handler
  def test_upload_handler_retry(self, mocker, host, status, retry):
    mock_put = mocker.patch('openpilot.system.athena.athenad.UPLOAD_SESS.put')
    mock_put.return_value.__enter__.return_value.status_code = status
    fn = self._create_file('qlog.zst')
    item = athenad.UploadItem(path=fn, url=f"{host}/qlog.zst", headers={}, created_at=int(time.time()*1000), id='', allow_cellular=True)  # noqa: TID251

    athenad.upload_queue.put_nowait(item)
    self._wait_for_upload()
    time.sleep(0.1)

    assert athenad.upload_queue.qsize() == (1 if retry else 0)

    if retry:
      assert athenad.upload_queue.get().retry_count == 1

  @with_upload_handler
  @with_upload_handler
  @with_upload_handler
  @with_upload_handler   # 4 threads, like athenad
  def test_a_held_file_waits_says_so_once_and_does_not_wear_the_flash(self, mocker, host):
    mocker.patch('openpilot.system.athena.athenad.RETRY_DELAY', 0)
    self.params.put_bool("OnPriorityNetwork", False)
    mock_put = mocker.patch('openpilot.system.athena.athenad.UPLOAD_SESS.put')
    mock_put.return_value.__enter__.return_value.status_code = 200
    event = mocker.spy(athenad.cloudlog, 'event')
    pops = mocker.spy(athenad, 'retry_upload')
    item = athenad.UploadItem(path=self._create_file('qlog.zst'), url=f"{host}/qlog.zst", headers={},
                              created_at=int(time.time()*1000), id='held', allow_cellular=False)  # noqa: TID251
    writes = []
    real_put = Params.put
    mocker.patch.object(athenad, 'Params', lambda: mocker.MagicMock(
      get=self.params.get, get_bool=self.params.get_bool, put=lambda k, v: (writes.append(k), real_put(self.params, k, v))))
    athenad.upload_queue.put_nowait(item)
    assert _wait_until(lambda: pops.call_count >= 20)
    assert not mock_put.called
    assert writes == [], "a held file does not change, so nothing is written"
    held = [c.kwargs for c in event.call_args_list if c.args[0] == "athena.upload_handler.hold"]
    assert {h["reason"] for h in held} == {"not_preferred_wifi"}
    assert len(held) <= 4, "one per change (two threads can say it at the same moment), not one per try"

    self.params.put_bool("OnPriorityNetwork", True)     # NetworkMetered plays no role: a guess must not hold it for ever
    self.params.put_bool("NetworkMetered", True)
    assert _wait_until(lambda: mock_put.called)
    assert "athena.upload_handler.hold_ended" in [c.args[0] for c in event.call_args_list]
    assert _wait_until(lambda: self.params.get("AthenadUploadQueue") == [])

  def test_the_written_queue_has_the_items_in_work(self):
    a, b = (athenad.UploadItem(path="_", url="_", headers={}, created_at=1, id=i) for i in "ab")
    athenad.cur_upload_items[1] = replace(a, current=True, progress=0.5)   # a thread holds or sends it
    athenad.cur_upload_items[2] = None
    athenad.upload_queue.put_nowait(b)
    athenad.UploadQueueCache.cache(athenad.upload_queue)
    assert sorted(self.params.get("AthenadUploadQueue"), key=lambda i: i["id"]) == [asdict(a), asdict(b)]

    athenad.upload_queue.put_nowait(a)                                     # put back, not cleared yet: only once
    athenad.UploadQueueCache.cache(athenad.upload_queue)
    assert len(self.params.get("AthenadUploadQueue")) == 2

  def test_an_item_is_never_missing_while_a_thread_takes_it(self, mocker):
    item = athenad.UploadItem(path="_", url="_", headers={}, created_at=1, id="a")
    athenad.upload_queue.put_nowait(item)
    writer = threading.Thread(target=athenad.UploadQueueCache.cache, args=(athenad.upload_queue,))

    def slow_replace(i, **kw):
      if kw.get("current"):       # out of the queue, not noted yet: another thread writes the queue now
        writer.start()
        writer.join(0.5)
      return replace(i, **kw)
    mocker.patch.object(athenad, 'replace', slow_replace)
    assert athenad.next_upload(1) == replace(item, current=True)
    writer.join(5)
    assert self.params.get("AthenadUploadQueue") == [asdict(item)]
    with pytest.raises(queue.Empty):
      athenad.next_upload(1)

  def test_an_older_snapshot_is_never_written_over_a_newer_one(self, mocker):
    item = athenad.UploadItem(path="_", url="_", headers={}, created_at=1, id="a")
    written = []

    def add_an_item():
      athenad.upload_queue.put_nowait(item)
      athenad.UploadQueueCache.cache(athenad.upload_queue)
    other = threading.Thread(target=add_an_item)

    def slow_put(key, items):
      if not items:              # the empty snapshot: another thread adds an item before it is written
        other.start()
        other.join(0.5)
      written.append(items)
    mocker.patch.object(athenad, 'Params').return_value.put = slow_put
    athenad.UploadQueueCache.cache(athenad.upload_queue)
    other.join(5)
    assert written == [[], [asdict(item)]]

  def test_a_cancelled_item_is_never_in_work(self, mocker):
    class Cancelled(set):        # a look without the mutex can come after next_upload() has dropped the id
      def __contains__(self, i):
        assert athenad.upload_queue.mutex.locked()
        return super().__contains__(i)
    mocker.patch.object(athenad, 'cancelled_uploads', Cancelled("a"))
    a, b = (athenad.UploadItem(path="_", url="_", headers={}, created_at=1, id=i) for i in "ab")
    athenad.upload_queue.put_nowait(a)
    athenad.upload_queue.put_nowait(b)
    athenad.UploadQueueCache.cache(athenad.upload_queue)
    assert self.params.get("AthenadUploadQueue") == [asdict(b)]
    with pytest.raises(queue.Empty):
      athenad.next_upload(1)
    assert athenad.cur_upload_items.get(1) is None
    assert len(athenad.cancelled_uploads) == 0
    assert athenad.next_upload(1).id == "b"

  def test_a_running_upload_stops_when_the_link_is_lost(self, mocker):
    mocker.patch.object(athenad.upload_link, 'lost', return_value="not_wifi")
    item = athenad.UploadItem(path="", url="", headers={}, created_at=0, id='', allow_cellular=False)
    with pytest.raises(athenad.AbortTransferException):
      athenad.cb(item, 0, threading.Event(), 1, 0)
    athenad.cb(replace(item, allow_cellular=True), 0, threading.Event(), 1, 0)

  @with_upload_handler
  def test_upload_handler_timeout(self):
    """When an upload times out or fails to connect it should be placed back in the queue"""
    fn = self._create_file('qlog.zst')
    item = athenad.UploadItem(path=fn, url="http://localhost:44444/qlog.zst", headers={}, created_at=int(time.time()*1000), id='', allow_cellular=True)  # noqa: TID251
    item_no_retry = replace(item, retry_count=MAX_RETRY_COUNT)

    athenad.upload_queue.put_nowait(item_no_retry)
    self._wait_for_upload()
    time.sleep(0.1)

    # Check that upload with retry count exceeded is not put back
    assert athenad.upload_queue.qsize() == 0

    athenad.upload_queue.put_nowait(item)
    self._wait_for_upload()
    time.sleep(0.1)

    # Check that upload item was put back in the queue with incremented retry count
    assert athenad.upload_queue.qsize() == 1
    assert athenad.upload_queue.get().retry_count == 1

  @with_upload_handler
  def test_cancel_upload(self):
    item = athenad.UploadItem(path="qlog.zst", url="http://localhost:44444/qlog.zst", headers={},
                              created_at=int(time.time()*1000), id='id', allow_cellular=True)  # noqa: TID251
    athenad.upload_queue.put_nowait(item)
    dispatcher["cancelUpload"](item.id)

    assert item.id in athenad.cancelled_uploads

    self._wait_for_upload()
    time.sleep(0.1)

    assert athenad.upload_queue.qsize() == 0
    assert len(athenad.cancelled_uploads) == 0

  @with_upload_handler
  def test_cancel_expiry(self):
    t_future = datetime.now() - timedelta(days=40)
    ts = int(t_future.strftime("%s")) * 1000

    # Item that would time out if actually uploaded
    fn = self._create_file('qlog.zst')
    item = athenad.UploadItem(path=fn, url="http://localhost:44444/qlog.zst", headers={}, created_at=ts, id='', allow_cellular=True)

    athenad.upload_queue.put_nowait(item)
    self._wait_for_upload()
    time.sleep(0.1)

    assert athenad.upload_queue.qsize() == 0

  def test_list_upload_queue_empty(self):
    items = dispatcher["listUploadQueue"]()
    assert len(items) == 0

  @with_upload_handler
  def test_list_upload_queue_current(self, host: str):
    fn = self._create_file('qlog.zst')
    item = athenad.UploadItem(path=fn, url=f"{host}/qlog.zst", headers={}, created_at=int(time.time()*1000), id='', allow_cellular=True)  # noqa: TID251

    athenad.upload_queue.put_nowait(item)
    self._wait_for_upload()

    items = dispatcher["listUploadQueue"]()
    assert len(items) == 1
    assert items[0]['current']

  def test_list_upload_queue_priority(self):
    priorities = (25, 50, 99, 75, 0)

    for i in priorities:
      fn = f'qlog_{i}.zst'
      fp = self._create_file(fn)
      item = athenad.UploadItem(
        path=fp,
        url=f"http://localhost:44444/{fn}",
        headers={},
        created_at=int(time.time()*1000),  # noqa: TID251
        id='',
        allow_cellular=True,
        priority=i
      )
      athenad.upload_queue.put_nowait(item)

    for i in sorted(priorities):
      assert athenad.upload_queue.get_nowait().priority == i

  def test_list_upload_queue(self):
    item = athenad.UploadItem(path="qlog.zst", url="http://localhost:44444/qlog.zst", headers={},
                              created_at=int(time.time()*1000), id='id', allow_cellular=True)  # noqa: TID251
    athenad.upload_queue.put_nowait(item)

    items = dispatcher["listUploadQueue"]()
    assert len(items) == 1
    assert items[0] == asdict(item)
    assert not items[0]['current']

    athenad.cancelled_uploads.add(item.id)
    items = dispatcher["listUploadQueue"]()
    assert len(items) == 0

  def test_upload_queue_persistence(self):
    item1 = athenad.UploadItem(path="_", url="_", headers={}, created_at=int(time.time()), id='id1')  # noqa: TID251
    item2 = athenad.UploadItem(path="_", url="_", headers={}, created_at=int(time.time()), id='id2')  # noqa: TID251

    athenad.upload_queue.put_nowait(item1)
    athenad.upload_queue.put_nowait(item2)

    # Ensure canceled items are not persisted
    athenad.cancelled_uploads.add(item2.id)

    # serialize item
    athenad.UploadQueueCache.cache(athenad.upload_queue)

    # deserialize item
    athenad.upload_queue.queue.clear()
    athenad.UploadQueueCache.initialize(athenad.upload_queue)

    assert athenad.upload_queue.qsize() == 1
    assert asdict(athenad.upload_queue.queue[-1]) == asdict(item1)

  def test_start_local_proxy(self, mock_create_connection):
    end_event = threading.Event()

    ws_recv = queue.Queue()
    ws_send = queue.Queue()
    mock_ws = MockWebsocket(ws_recv, ws_send)
    mock_create_connection.return_value = mock_ws

    # EPHEMERAL port, not a hardcoded 45454. A TCP port is a HOST-GLOBAL resource that no pytest
    # isolation covers, so whenever a second run of this suite was on the box (the pre-ship gate plus
    # a review agent's copy) the bind failed with "OSError: [Errno 98] Address already in use" and
    # this test went red for a reason that has nothing to do with what it tests. Measured 2026-09-20:
    # 2 of 10 concurrent pairs failed with the fixed port, 0 of 12 with an ephemeral one.
    echo_socket = EchoSocket()
    orig_whitelist = athenad.LOCAL_PORT_WHITELIST
    athenad.LOCAL_PORT_WHITELIST = {echo_socket.port}
    socket_thread = threading.Thread(target=echo_socket.run)
    socket_thread.start()

    athenad.startLocalProxy(end_event, 'ws://localhost:1234', echo_socket.port)

    ws_recv.put_nowait(b'ping')
    try:
      recv = ws_send.get(timeout=5)
      assert recv == (b'ping', ABNF.OPCODE_BINARY), recv
    finally:
      # signal websocket close to athenad.ws_proxy_recv
      ws_recv.put_nowait(WebSocketConnectionClosedException())
      socket_thread.join()
      # restore the module global: leaving a dead port whitelisted would silently widen what any
      # later test in this worker is allowed to proxy to.
      athenad.LOCAL_PORT_WHITELIST = orig_whitelist

  def test_get_ssh_authorized_keys(self):
    keys = dispatcher["getSshAuthorizedKeys"]()
    assert keys == self.default_params["GithubSshKeys"]

  def test_get_github_username(self):
    keys = dispatcher["getGithubUsername"]()
    assert keys == self.default_params["GithubUsername"]

  def test_get_version(self):
    resp = dispatcher["getVersion"]()
    keys = ["version", "remote", "branch", "commit"]
    assert list(resp.keys()) == keys
    for k in keys:
      assert isinstance(resp[k], str), f"{k} is not a string"
      assert len(resp[k]) > 0, f"{k} has no value"

  def test_jsonrpc_handler(self):
    end_event = threading.Event()
    thread = threading.Thread(target=athenad.jsonrpc_handler, args=(end_event,))
    thread.daemon = True
    thread.start()
    try:
      # with params
      athenad.recv_queue.put_nowait(json.dumps({"method": "echo", "params": ["hello"], "jsonrpc": "2.0", "id": 0}))
      _, _, resp = athenad.send_queue.get(timeout=3)
      assert json.loads(resp) == {'result': 'hello', 'id': 0, 'jsonrpc': '2.0'}
      # without params
      athenad.recv_queue.put_nowait(json.dumps({"method": "getNetworkType", "jsonrpc": "2.0", "id": 0}))
      _, _, resp = athenad.send_queue.get(timeout=3)
      assert json.loads(resp) == {'result': 1, 'id': 0, 'jsonrpc': '2.0'}
      # log forwarding
      athenad.recv_queue.put_nowait(json.dumps({'result': {'success': 1}, 'id': 0, 'jsonrpc': '2.0'}))
      resp = athenad.log_recv_queue.get(timeout=3)
      assert json.loads(resp) == {'result': {'success': 1}, 'id': 0, 'jsonrpc': '2.0'}
    finally:
      end_event.set()
      thread.join()

  def test_get_logs_to_send_sorted(self):
    fl = list()
    for i in range(10):
      file = f'swaglog.{i:010}'
      self._create_file(file, Paths.swaglog_root())
      fl.append(file)

    # ensure the list is all logs except most recent
    sl = athenad.get_logs_to_send_sorted()
    assert sl == fl[:-1]

  # *** athenalogmeter2pnw: the metered gate on swaglog forwarding ***

  def _seed_swaglogs(self, n: int) -> list[str]:
    files = [f'swaglog.{i:010}' for i in range(n)]
    for f in files:
      self._create_file(f, Paths.swaglog_root(), b'{"msg": "hello"}\n')
    return files

  @contextmanager
  def _log_forwarding(self, mocker, ack_delay: float = 0.):
    """Runs the real log_handler against a stand-in athena server that acks every forwardLogs."""
    mocker.patch('openpilot.system.athena.athenad.PC', False)
    mocker.patch('openpilot.system.athena.athenad.LOG_FORWARD_RECHECK_S', 0.05)
    athenad.send_queue = queue.PriorityQueue()
    athenad.log_recv_queue = queue.Queue()

    events: list[tuple[str, dict]] = []
    orig_event = athenad.cloudlog.event

    def _record(name, *args, **kwargs):
      events.append((name, kwargs))
      return orig_event(name, *args, **kwargs)
    mocker.patch.object(athenad.cloudlog, 'event', side_effect=_record)

    forwarded: list[str] = []
    end_event = threading.Event()
    threads = [
      threading.Thread(target=_ack_forwarded_logs, args=(end_event, forwarded, ack_delay)),
      threading.Thread(target=athenad.log_handler, args=(end_event,)),
    ]
    for t in threads:
      t.start()
    try:
      yield forwarded, events
    finally:
      end_event.set()
      for t in threads:
        t.join(10)
        assert not t.is_alive()

  def test_log_forward_only_on_wifi(self, mocker):
    # LTE that is "not metered" carries the traffic while the preferred WLAN is still associated
    self._seed_swaglogs(3)
    self.params.put_bool("NetworkMetered", False)
    mocker.patch('openpilot.system.loggerd.uploader.HARDWARE.get_network_type', return_value=athenad.NetworkType.cell4G)
    with self._log_forwarding(mocker) as (forwarded, events):
      time.sleep(0.4)
    assert forwarded == []
    assert [kw["reason"] for name, kw in events if name == "athena.log_handler.forward_paused"] == ["not_wifi"]

  def test_log_handler_pauses_off_the_preferred_wifi(self, mocker):
    files = self._seed_swaglogs(5)
    self.params.put_bool("OnPriorityNetwork", False)

    with self._log_forwarding(mocker) as (forwarded, events):
      time.sleep(0.6)  # ~12 gate ticks at the patched recheck interval
      assert forwarded == []
      # nothing was marked as sent either, so the backlog is intact
      assert athenad.get_logs_to_send_sorted() == files[:-1]

    paused = [kw for name, kw in events if name == "athena.log_handler.forward_paused"]
    assert len(paused) == 1, "the pause must be logged change-only, not every tick"
    assert paused[0]["reason"] == "not_preferred_wifi"
    assert paused[0]["pending"] == len(files) - 1
    assert not any(name == "athena.log_handler.forward_resumed" for name, _ in events)

  def test_log_handler_resumes_on_a_preferred_wifi(self, mocker):
    files = self._seed_swaglogs(5)
    self.params.put_bool("OnPriorityNetwork", False)

    with self._log_forwarding(mocker) as (forwarded, events):
      time.sleep(0.4)
      assert forwarded == []
      self.params.put_bool("OnPriorityNetwork", True)
      assert _wait_until(lambda: len(forwarded) >= len(files) - 1), forwarded
      time.sleep(0.4)  # ... and then stops, rather than resending

    assert forwarded == list(reversed(files[:-1]))  # newest first, each exactly once
    assert athenad.get_logs_to_send_sorted() == []  # all acked; the active file is never sent

    resumed = [kw for name, kw in events if name == "athena.log_handler.forward_resumed"]
    assert len(resumed) == 1, "the resume must be logged change-only, not every tick"
    assert resumed[0]["was"] == "not_preferred_wifi"

  def test_log_handler_pause_loses_nothing_and_resends_nothing(self, mocker):
    files = self._seed_swaglogs(10)
    self.params.put_bool("OnPriorityNetwork", True)

    # ~0.1 s per file, so the metered flip lands part-way through the backlog
    with self._log_forwarding(mocker, ack_delay=0.1) as (forwarded, events):
      assert _wait_until(lambda: len(forwarded) >= 2), forwarded
      self.params.put_bool("OnPriorityNetwork", False)
      time.sleep(0.5)  # lets the in-flight file finish, then the gate must hold
      sent_when_metered = len(forwarded)
      time.sleep(0.5)  # ~5 more files would have gone out without the gate
      assert len(forwarded) == sent_when_metered, "forwarding continued over a metered link"
      assert sent_when_metered < len(files) - 1, "the pause came too late to prove anything"

      self.params.put_bool("OnPriorityNetwork", True)
      assert _wait_until(lambda: len(forwarded) >= len(files) - 1), forwarded
      time.sleep(0.4)

    assert forwarded == list(reversed(files[:-1]))  # every rotated file, in order, exactly once
    assert len(set(forwarded)) == len(forwarded)
    assert athenad.get_logs_to_send_sorted() == []
