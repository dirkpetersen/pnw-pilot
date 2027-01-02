"""jetlink2pnw: what jetlink_shadowd logs for a good, slow, lost, bad and restarted link."""
import dataclasses
import os
import re
import signal
import socket
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import log, messaging
from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.setspeed_shadow_pnw import model_confidence
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.modeld.fill_model_msg import PublishState, fill_model_msg
from openpilot.selfdrive.modeld.parse_model_outputs import Parser
from openpilot.system.jetlink_pnw import adapter as J, shadowd
from openpilot.system.jetlink_pnw.tests.loopback import BIG, SLACK, SMALL, SPEC, Done, Drive, Server, ShadowProcess, raw_output, wait_for


@pytest.fixture
def pair():
  ours, theirs = socket.socketpair()
  yield ours, theirs
  ours.close()
  theirs.close()


def drive(monkeypatch, tmp_path, server, until, answer_s=20., **kw):
  """answer_s: for the one frame. Wide, so that a busy laptop loses no link; the tests of a silent computer take the real one."""
  Params().put_bool("DisableJetlink", False, block=True)
  monkeypatch.setattr(shadowd, "ANSWER_S", answer_s)
  with ShadowProcess(monkeypatch, server, tmp_path) as shadow:
    d = Drive(monkeypatch, frames=4000, until=lambda _: until(shadow), pace=kw.pop("pace", 0.01), **kw).run()
  return shadow, d


def test_the_log_compares_both_models_on_the_same_frame(monkeypatch, tmp_path):
  server = Server()
  shadow, d = drive(monkeypatch, tmp_path, server, lambda s: len(s.good()) > 80)
  small = {m.frameId: m for _, m, _ in d.of("modelV2")}
  for m in shadow.good():
    assert m.smallCurvature == small[m.frameId].action.desiredCurvature and m.smallAcceleration == small[m.frameId].action.desiredAcceleration
    assert m.bigCurvature == pytest.approx(BIG / SMALL * m.smallCurvature), "both from one speed"
    assert m.roundTripMs > 0 and m.serverMs == 15
  last = shadow.good()[-1]
  assert last.bigAcceleration == pytest.approx(BIG, abs=.01) and last.smallAcceleration == pytest.approx(SMALL, abs=.01)
  # each image went out under its own frame number, whole
  assert all(pixel == frame_id % 251 for frame_id, pixel in server.images) and server.resets == 1
  assert all(len(p) == ModelConstants.IDX_N and set(p) == {BIG} for m in shadow.good() for p in (m.bigX, m.bigY, m.bigV))


def test_a_slow_computer_loses_frames_and_the_loss_is_counted(monkeypatch, tmp_path):
  server = Server(fault=lambda frame_id, s: "late", delay=0.006)
  shadow, d = drive(monkeypatch, tmp_path, server, lambda s: len(s.good()) > 20)
  ids = [m.frameId for m in shadow.good()]
  missed = [m.missed for m in shadow.good()]
  assert np.diff(missed).tolist() == [b - a - 1 for a, b in zip(ids, ids[1:], strict=False)] and missed[-1] > 20
  assert shadow.good()[-1].late == len(ids), "each answer took more than a camera frame"


def test_a_computer_that_wakes_up_slowly_keeps_the_link(monkeypatch, tmp_path):
  slow = {1: 1.4, 30: .35}   # the first frame of the link, and one later
  assert max(slow.values()) < shadowd.ANSWER_S == 2., "here it is wider, for a busy laptop"

  def fault(frame_id, s):
    s.delay = slow.get(s.frames, 0) / SLACK
    return "late" if s.frames in slow else None
  server = Server(fault=fault)
  shadow, d = drive(monkeypatch, tmp_path, server, lambda s: len(s.good()) > 60)
  assert server.connections == 1 and not [m for m in shadow.messages if m.dropReason]
  slowest = sorted(m.roundTripMs for m in shadow.good())[-2:]
  assert slowest[0] > 350 and slowest[1] > 1400 and shadow.good()[-1].late >= 2 and shadow.good()[-1].missed > 20
  assert len(d.of("modelV2")) == d.frame, "modeld does not wait for it"


def test_a_computer_that_never_answers_is_given_up_after_two_seconds(monkeypatch, tmp_path):
  lines = []
  monkeypatch.setattr(shadowd, "cloudlog", SimpleNamespace(warning=lines.append))
  server = Server(fault=lambda frame_id, s: "silent" if s.connections == 1 and s.frames > 20 else None)
  shadow, _ = drive(monkeypatch, tmp_path, server, lambda s: server.connections == 2 and len(s.good()) > 40, answer_s=shadowd.ANSWER_S)
  lost = [m for m in shadow.messages if m.dropReason]
  assert len(lost) == 1 and "no answer for frame in 2.0s" in lost[0].dropReason and 1990 < lost[0].maxRoundTripMs < 4000
  assert len([line for line in lines if "no shadow model" in line and "no answer" in line]) == 1


@pytest.mark.parametrize("what", ["close", "silent"])
def test_a_lost_link_is_logged_and_comes_back(monkeypatch, tmp_path, what):
  server = Server(fault=lambda frame_id, s: what if s.connections == 1 and s.frames > 20 else None)
  shadow, _ = drive(monkeypatch, tmp_path, server, lambda s: server.connections == 2 and len(s.good()) > 60, answer_s=shadowd.ANSWER_S)
  lost = [m for m in shadow.messages if m.dropReason]
  assert len(lost) == 1 and lost[0].dropReason.startswith("link lost") and lost[0].bigAcceleration == 0 and lost[0].smallAcceleration > 0
  before = shadow.messages[shadow.messages.index(lost[0]) - 1]
  assert lost[0].missed >= before.missed and lost[0].maxRoundTripMs > 0
  assert server.resets == 2 and [m.history for m in shadow.good()].count(1) == 2, "its history starts over"


@pytest.mark.parametrize("what", ["nan", "not_finite"])
def test_a_bad_answer_is_dropped_and_its_history_too(monkeypatch, tmp_path, what):
  server = Server(fault=lambda frame_id, s: what if s.frames == 20 else None)
  shadow, _ = drive(monkeypatch, tmp_path, server, lambda s: len(s.good()) > 40)
  bad = [m for m in shadow.messages if m.dropReason]
  assert [m.dropReason for m in bad] == ["not finite"] and bad[0].bigAcceleration == 0
  assert server.connections == 1 and server.resets == 2 and shadow.good()[-1].bad == 1


def test_a_model_with_other_outputs_is_refused(monkeypatch, tmp_path):
  slices = {k: v for k, v in SPEC.output_slices.items() if k != "plan"}
  server = Server(dataclasses.replace(SPEC, output_slices=slices))
  shadow, d = drive(monkeypatch, tmp_path, server, lambda s: len(s.waits) > 3)
  assert not shadow.good() and len(d.of("modelV2")) == d.frame


class Client:
  last_timings = (0, 0, 0)

  def __init__(self):
    self.sent = []

  def infer(self, frame, packed, frame_id, reset):
    self.sent.append((packed.copy(), reset))
    return raw_output(BIG)


def frame(frame_id, desire=0, pixels=b""):
  msg = messaging.new_message("customReserved16")
  msg.customReserved16 = {"frameId": frame_id, "desire": [float(i == desire and i > 0) for i in range(8)], "trafficConvention": [0., 1.],
                          "actionT": [.3, .4], "vEgo": 20., "frame": pixels}
  return msg.customReserved16


@pytest.mark.parametrize("seed", [0, 1, 2])
def test_the_confidence_is_the_formula_of_the_ball_on_the_big_models_own_meta(seed):
  """jlball2pnw: against what the ball makes of modeld's modelV2 for the same meta. SLICES is byte for byte what Impala v1.3's ONNX file says."""
  raw = raw_output(BIG)
  raw[SPEC.output_slices["meta"]] = np.random.default_rng(seed).normal(-3, 2, 55)
  small = messaging.new_message("modelV2")
  fill_model_msg(small, Parser().parse_outputs({k: raw[np.newaxis, v] for k, v in SPEC.output_slices.items()}), log.ModelDataV2.Action(), PublishState(),
                 1, 1, 1, 0., 0, 0., True)
  client = Client()
  client.infer = lambda *a, **kw: raw
  got = shadowd.Shadow(client, SPEC, J.adapter().model_face()).run(frame(1)).customReserved15
  assert got.dropReason == "" and got.bigConfidence == pytest.approx(model_confidence(small.modelV2.meta.disengagePredictions), abs=1e-6)
  assert 0 < got.bigConfidence < 1


@pytest.mark.parametrize("meta", [np.full(55, np.nan), np.full(55, 1.5)])
def test_a_confidence_that_is_not_known_is_nan(meta):
  assert np.isnan(shadowd.confidence(meta))


def test_the_raw_wish_is_what_the_stop_is_made_from():
  """jlswitch2pnw: the start from a standstill tells braking from bias with it. Before the smoothing, also after a skipped frame."""
  client = Client()
  shadow, smoothed = shadowd.Shadow(client, SPEC, J.adapter().model_face()), 0.
  for i, wish in ((1, .4), (2, -.35), (4, -1.5), (5, .12)):
    raw = raw_output(BIG)
    raw[SPEC.output_slices["action"]][:2] = 0., wish
    client.infer = lambda *a, raw=raw, **kw: raw
    f = frame(i)
    f.vEgo = 0.
    got = shadow.run(f).customReserved15
    smoothed += (1 - np.exp(-.05 / .3)) * (wish - smoothed)
    assert got.bigAccelerationRaw == pytest.approx(wish) and got.bigAcceleration == pytest.approx(smoothed, abs=1e-6)
    assert got.bigShouldStop is (wish < .1)


def test_a_model_without_an_action_has_no_raw_wish():
  raw, client = raw_output(BIG), Client()
  client.infer = lambda *a, **kw: raw
  spec = dataclasses.replace(SPEC, output_slices={k: v for k, v in SPEC.output_slices.items() if k != "action"})
  got = shadowd.Shadow(client, spec, J.adapter().model_face()).run(frame(1)).customReserved15
  assert got.dropReason == "" and np.isnan(got.bigAccelerationRaw)


@pytest.mark.parametrize("width", [None, 2, 32, 43, 55])
def test_a_model_with_a_meta_of_another_form_cannot_drive(monkeypatch, width):
  """Carbon 2: 32 values fill the two slices of the ball and still are another model's. Its meta is in modelV2, so it is all or nothing (bigdrive3pnw).
  One log line per link, not per frame."""
  lines = []
  monkeypatch.setattr(shadowd.cloudlog, "error", lines.append)
  at = SPEC.output_slices["meta"].start
  slices = {k: v for k, v in SPEC.output_slices.items() if k != "meta"} | ({"meta": slice(at, at + width)} if width else {})
  face = J.adapter().model_face()
  if width is None:   # the parser of today refuses it itself, before the confidence
    face = dataclasses.replace(face, parser=lambda: Parser(ignore_missing=True))
  shadow = shadowd.Shadow(Client(), dataclasses.replace(SPEC, output_slices=slices), face)
  for i in range(1, 4):
    got = shadow.run(frame(i)).customReserved15
    fits = width == 55
    assert got.dropReason == ("" if fits else shadowd.NOT_AS_EXPECTED) and got.history == i * fits and np.isnan(got.bigConfidence) != fits
  assert len(lines) == (width != 55)


@pytest.mark.parametrize("start, stop", [(18430, 18485), (None, 55), (18397, None), (-55, 0)])
def test_a_model_with_a_meta_outside_the_output_cannot_drive(monkeypatch, start, stop):
  """55 values wide on paper, or without an end: numpy gives fewer or others, without an error."""
  lines = []
  monkeypatch.setattr(shadowd.cloudlog, "error", lines.append)
  assert SPEC.output_nelem == 18452
  spec = dataclasses.replace(SPEC, output_slices=SPEC.output_slices | {"meta": slice(start, stop)})
  shadow = shadowd.Shadow(Client(), spec, J.adapter().model_face())
  assert not shadow.as_expected and len(lines) == 1


def test_no_answer_has_no_confidence():
  client = Client()
  client.infer = lambda *a, **kw: raw_output(float("nan"))
  got = shadowd.Shadow(client, SPEC, J.adapter().model_face()).run(frame(1)).customReserved15
  assert got.dropReason and np.isnan(got.bigConfidence)


def message(frame_id):
  msg = messaging.new_message("customReserved16")
  msg.customReserved16 = {"frameId": frame_id, "desire": [0.] * 8, "trafficConvention": [0., 1.], "actionT": [.3, .4], "vEgo": 20.}
  return msg


def test_a_lane_change_that_starts_on_a_lost_frame_still_gets_there_once():
  client = Client()
  shadow = shadowd.Shadow(client, SPEC, J.adapter().model_face())
  for frame_id, desire in ((1, 0), (2, 0), (5, 3), (6, 3), (7, 3), (8, 0)):   # it starts on 3
    shadow.run(frame(frame_id, desire))
  at = SPEC.packed_layout["desire"][0]
  assert [packed[at][3] for packed, _ in client.sent] == [0, 0, 1, 0, 0, 0]
  assert client.sent[0][0][SPEC.packed_layout["action_t"][0]].tolist() == pytest.approx([.3, .4])
  assert client.sent[0][0][SPEC.packed_layout["traffic_convention"][0]].tolist() == [0, 1]


@pytest.mark.parametrize("gap, resets", [(shadowd.RESET_GAP - 1, 1), (shadowd.RESET_GAP, 2)])
def test_a_long_gap_starts_the_history_over(gap, resets):
  client = Client()
  shadow = shadowd.Shadow(client, SPEC, J.adapter().model_face())
  shadow.run(frame(1))
  shadow.run(frame(2 + gap))
  assert sum(reset for _, reset in client.sent) == resets


@pytest.mark.parametrize("frame_id", [1, 500])
def test_a_camerad_that_starts_again_starts_the_history_over(frame_id):
  client = Client()
  shadow = shadowd.Shadow(client, SPEC, J.adapter().model_face())
  for i in (499, 500, frame_id):
    shadow.run(frame(i))
  assert [reset for _, reset in client.sent] == [True, False, True] and shadow.missed == 0


def test_a_model_that_fails_each_time_stays_on_the_settings_row(monkeypatch, tmp_path):
  """The computer answers, the model does not fit: the reason must not go away at the second try."""
  slices = {k: v for k, v in SPEC.output_slices.items() if k != "plan"}
  server = Server(dataclasses.replace(SPEC, output_slices=slices))
  seen = []
  real = Params().get
  shadow, _ = drive(monkeypatch, tmp_path, server, lambda s: len(s.waits) > len(seen) and (seen.append(real("JetlinkProgress")) or len(seen) > 4))
  assert len(seen) > 4 and all("plan" in str(p) for p in seen[1:]), seen


def test_a_dead_loan_is_not_used_again(monkeypatch, tmp_path, pair):
  """jetlinkd was killed and started again: its socket is closed, so borrow from the new one. A live loan stays, a new one is an unplug."""
  from jetlink.comma.lending import Loan
  from jetlink.openpilot import link
  server = Server()
  shadow = ShadowProcess(monkeypatch, server, tmp_path)
  ours, theirs = pair
  loans = []

  def no_link(parts, link_):
    if not loans:
      link_.loan = Loan(ours, bytearray(), "mount", "udc")
    elif len(loans) == 2:
      theirs.close()
    loans.append(link_.loan)
    shadow.stopping = len(loans) >= 4
    raise TimeoutError("no answer")
  monkeypatch.setattr(link, "open_link", no_link)
  shadow.thread.start()
  shadow.thread.join(10)
  server.close()
  assert loans[0] is loans[1] is loans[2] and loans[0].closed and loans[3] is None


def test_plugged_in_last_the_old_failure_goes_and_the_start_is_logged(monkeypatch, tmp_path):
  from jetlink.openpilot import link
  server = Server()
  shadow = ShadowProcess(monkeypatch, server, tmp_path)
  lines, connect = [], link.open_link
  monkeypatch.setattr(shadowd, "cloudlog", type("Log", (), {"warning": staticmethod(lines.append)}))

  def late(parts, link_):
    if not shadow.waits:
      raise TimeoutError("no jetson attached")
    return connect(parts, link_)
  monkeypatch.setattr(link, "open_link", late)
  with shadow:
    assert Params().get("JetlinkProgress") is None
  assert sum("the shadow model runs" in line for line in lines) == 1 and "no jetson attached" in lines[0]


def test_an_error_that_ends_it_gives_the_loan_back(monkeypatch, tmp_path, pair):
  """retry_slowly() then waits a minute, and jetlinkd takes the gadget for lent as long."""
  from jetlink.comma.lending import Loan
  from jetlink.openpilot import link
  server = Server()
  ShadowProcess(monkeypatch, server, tmp_path)
  loan = Loan(pair[0], bytearray(), "mount", "udc")

  def no_link(parts, link_):
    link_.loan = loan
    raise TimeoutError("no answer")
  monkeypatch.setattr(link, "open_link", no_link)
  monkeypatch.setattr(shadowd, "cloudlog", None)   # an error in the handling of the error
  with pytest.raises(AttributeError):
    shadowd.run()
  assert loan.closed
  server.close()


def test_the_mark_goes_before_a_slow_close_and_the_loan_after_a_failed_one(monkeypatch, tmp_path):
  from jetlink.openpilot import link
  server = Server()
  shadow = ShadowProcess(monkeypatch, server, tmp_path)
  done = []

  def close(self):
    self.loan = type("Loan", (), {"close": lambda _: done.append("loan closed")})()
    done.append(shadow.ready.exists())
    raise KeyboardInterrupt   # a second SIGINT
  monkeypatch.setattr(link.Link, "close", close)

  def stopped(*args):
    assert shadow.ready.exists()
    raise KeyboardInterrupt
  monkeypatch.setattr(shadowd, "serve", stopped)
  with pytest.raises(KeyboardInterrupt):
    shadowd.run()
  assert done == [False, "loan closed"]
  server.close()


def test_an_old_frame_is_not_the_first_one_of_a_new_link(monkeypatch, tmp_path):
  server = Server()
  shadow = ShadowProcess(monkeypatch, server, tmp_path)
  pm = messaging.PubMaster(["customReserved16"])
  real = shadowd.messaging.sub_sock

  def sub_sock(*args, **kw):
    sock = real(*args, **kw)
    pm.send("customReserved16", message(5))   # modeld's last copy before the link was lost
    return sock
  shadowd.messaging.sub_sock = sub_sock
  with shadow:
    wait_for(lambda: "no frames" in shadow.ready.read_text())
  assert server.frames == 0 and shadow.messages == []


def test_no_computer_is_asked_ever_slower_and_said_once(monkeypatch, tmp_path):
  from jetlink.openpilot import link
  server = Server()
  shadow = ShadowProcess(monkeypatch, server, tmp_path)
  lines = []
  monkeypatch.setattr(shadowd, "cloudlog", type("Log", (), {"warning": staticmethod(lines.append)}))

  def no_computer(parts, _):
    shadow.stopping = len(shadow.waits) >= 6
    raise TimeoutError("no jetson attached")
  monkeypatch.setattr(link, "open_link", no_computer)
  shadow.thread.start()
  shadow.thread.join(10)
  server.close()
  assert not shadow.thread.is_alive() and shadow.waits == [5, 10, 20, 40, 60, 60, 60]
  assert len(lines) == 1 and "no jetson attached" in lines[0]


def test_a_truck_without_a_computer_writes_its_progress_once(monkeypatch):
  """Neon: a write with fsync to the flash every minute, also parked and charging."""
  from jetlink.comma import gadget
  from jetlink.openpilot.parts import for_this_process
  monkeypatch.setattr(gadget, "cc_orientation", lambda: 0)
  monkeypatch.setattr(shadowd, "time", SimpleNamespace(sleep=lambda s: None))
  progress, path = for_this_process(J.adapter()).progress, Params().get_param_path("JetlinkProgress")
  files = []
  for why in ["no jetson attached"] * 5 + ["jetlinkd lent no link"]:
    shadowd.pause(progress, why, 60.)
    files.append(os.stat(path).st_ino)   # a put makes a new file
    assert Params().get("JetlinkProgress")["msg"] == why
  assert len(set(files[:5])) == 1 and files[5] != files[0]


def test_the_log_size():
  """docs/pnw/JETLINK2PNW.md states it: per hour at 20 Hz, uncompressed."""
  shadow = shadowd.Shadow(Client(), SPEC, J.adapter().model_face())
  size = sum(len(shadow.run(frame(i)).to_bytes()) for i in range(1, 6)) * 3600 / 1e6
  assert 11 < size < 14, size


class Bus:
  """jetlink_shadowd's two sockets: these frames, then the end."""
  def __init__(self, frames):
    self.frames, self.sent = iter(frames), []

  def receive(self):
    f = next(self.frames)
    return None if f is None else f.to_bytes()

  def send(self, service, msg):
    if service == "customReserved15":
      self.sent.append(msg.as_reader().customReserved15)


def serve(monkeypatch, tmp_path, frames, client):
  monkeypatch.setattr(J, "READY", tmp_path / "ready")
  bus = Bus(frames)
  with pytest.raises(StopIteration):
    shadowd.serve(shadowd.Shadow(client, SPEC, J.adapter().model_face()), bus, bus)
  return bus.sent


def test_a_computer_that_answers_only_nonsense(monkeypatch, tmp_path):
  client, bad = Client(), raw_output(float("nan"))
  good = client.infer
  sent = serve(monkeypatch, tmp_path, [message(i) for i in range(1, 41)], client)
  assert [m.frameId for m in sent] == list(range(1, 41)), "modeld chooses at each frame"
  assert J.READY.read_text().startswith(J.GETS_READY)
  client.infer = lambda *a, **kw: good(*a, **kw) if len(client.sent) < 6 else bad
  client.sent.clear()
  sent = serve(monkeypatch, tmp_path, [message(i) for i in range(1, 41)], client)
  assert [m.dropReason for m in sent].count("not finite") > 30 and sent[-1].bad > 30
  assert "not finite" in J.READY.read_text()


@pytest.mark.parametrize("while_silent", [False, True])
def test_the_counts_survive_a_lost_link(monkeypatch, tmp_path, while_silent):
  """Also a loss that only the ping finds, while modeld sends no frames."""
  from jetlink.transport.base import LinkError
  client = Client()

  def dead(*args, **kw):
    raise LinkError("pulled")
  good = client.infer
  client.ping = dead
  client.infer = lambda *a, **kw: dead() if len(client.sent) == 2 else good(*a, **kw)
  monkeypatch.setattr(J, "READY", tmp_path / "ready")
  shadow, bus = shadowd.Shadow(client, SPEC, J.adapter().model_face()), Bus([message(1), message(9), None if while_silent else message(10)])
  shadow.late, shadow.bad, shadow.longest = 5, 2, 180.
  with pytest.raises(LinkError):
    shadowd.serve(shadow, bus, bus)
  last = bus.sent[-1]
  assert last.dropReason == "link lost: pulled" and last.frameId == (9 if while_silent else 10)
  assert (last.missed, last.bad) == (7, 2) and last.late >= 5 and bus.sent[0].maxRoundTripMs == 180.


def test_an_answer_that_is_not_finite_after_all_does_not_stay(monkeypatch):
  """The raw output is finite, what is made of it is not: smoothed over, it would spoil every answer after it."""
  import dataclasses as dc
  face = J.adapter().model_face()
  real, answers = face.get_action_from_model, []

  def action(outputs, prev, *args):
    answers.append(prev.desiredAcceleration)
    return messaging.log.ModelDataV2.Action(desiredAcceleration=float("nan")) if len(answers) == 2 else real(outputs, prev, *args)
  shadow = shadowd.Shadow(Client(), SPEC, dc.replace(face, get_action_from_model=action))
  got = [shadow.run(frame(i)).customReserved15 for i in range(1, 5)]
  assert [m.dropReason for m in got] == ["", "not finite", "", ""] and [m.history for m in got] == [1, 0, 1, 2] and got[-1].bad == 1
  assert answers[0] == answers[2] == 0 and answers[3] > 0, "it starts over with the history"
  assert np.isfinite([m.bigAcceleration for m in got]).all() and not len(got[1].bigX)


def test_no_frames_from_modeld_is_said_and_not_shown_as_running(monkeypatch, tmp_path):
  lines, client = [], Client()
  client.ping = lambda timeout: None
  monkeypatch.setattr(shadowd, "cloudlog", type("Log", (), {"warning": staticmethod(lines.append)}))
  serve(monkeypatch, tmp_path, [message(1), None, None, None], client)
  assert "no frames" in J.READY.read_text() and J.link_is_up() and len(lines) == 1


def test_the_mark_stays_fresh_through_a_ping_and_a_slow_frame(monkeypatch, tmp_path):
  """The longest time with no beat, and half a second for a busy comma."""
  assert shadowd.FRAME_TIMEOUT_MS / 1000 + shadowd.ANSWER_S + .5 <= J.BEAT_S
  done, client = [], Client()
  client.ping = lambda timeout: done.append("ping")
  beat = J.beat
  monkeypatch.setattr(J, "beat", lambda text: (done.append("beat"), beat(text)))
  serve(monkeypatch, tmp_path, [message(1), None, message(2)], client)
  assert done[done.index("ping") + 1] == "beat"
  assert done.count("beat") == 4, "a frame, before and after the ping, a frame"


def test_the_usb_reader_keeps_its_cores_and_gets_no_real_time_priority(monkeypatch, tmp_path):
  """Finding 1, with the real FfsTransport and its real reader thread; the endpoint files are pipes."""
  from jetlink.transport import ffs, priority
  monkeypatch.setattr(ffs, "widen_affinity", ffs.widen_affinity)   # both restored after the test
  monkeypatch.setattr(priority, "widen_affinity", priority.widen_affinity)
  monkeypatch.setattr(ffs.FfsTransport, "_raise_reader_priority", ffs.FfsTransport._raise_reader_priority)
  monkeypatch.setattr(ffs, "_open_aio", lambda fd, depth: type("Aio", (), {"close": lambda self: None})())
  monkeypatch.setattr(ffs.FfsTransport, "_configured", lambda self: True)
  real_time = []
  monkeypatch.setattr(os, "sched_setscheduler", lambda pid, policy, param: real_time.append(policy) if policy != os.SCHED_OTHER else None)
  for ep in ("ep1", "ep2"):
    os.mkfifo(tmp_path / ep)
  before = os.sched_getaffinity(0)
  cores = set(sorted(before)[:2])
  try:
    os.sched_setaffinity(0, cores)
    shadowd.keep_the_reader_down()
    t = ffs.FfsTransport.borrowed(str(tmp_path), "no-udc", bounce=lambda: True)
    t._ensure_epfiles()
    os.write(t.ep_out, b"x")
    wait_for(lambda: t._chunks)   # the reader is past its setup
    assert os.sched_getaffinity(t._reader.native_id) == cores and real_time == []
    ep_out = t.ep_out
    t._closing = True
    os.write(ep_out, b"x")
    t.close()
    assert os.sched_getaffinity(0) == cores, "closing the files does not spread this process over all cores either"
  finally:
    os.sched_setaffinity(0, before)


@pytest.mark.parametrize("fault", ["", "offline", "does nothing"])
def test_all_threads_go_to_the_fast_core_and_a_failure_is_logged(monkeypatch, fault):
  refuses_all = False
  lines, masks = [], {t: set(range(8)) for t in map(int, os.listdir("/proc/self/task"))}

  def put(thread, wanted):
    if refuses_all:
      raise OSError(1, "Operation not permitted")
    if wanted == {shadowd.CORE} and fault == "offline":
      raise OSError(22, "Invalid argument")
    if wanted != {shadowd.CORE} or not fault:
      masks[thread] = wanted
  monkeypatch.setattr(shadowd, "PC", False)
  monkeypatch.setattr(shadowd, "os", SimpleNamespace(listdir=lambda path: [str(t) for t in masks], sched_setaffinity=put, sched_getaffinity=masks.get))
  monkeypatch.setattr(shadowd, "cloudlog", SimpleNamespace(warning=lambda x: lines.append(("ok", x)), error=lambda x: lines.append(("bad", x))))
  shadowd.take_core()
  assert set(map(frozenset, masks.values())) == {frozenset(shadowd.SLOW_CORES if fault else {shadowd.CORE})}
  assert [kind for kind, _ in lines] == ["bad" if fault else "ok"]
  assert not fault or "it is on [0, 1, 2, 3]" in shadowd.slow
  shadowd.take_core()
  assert len(lines) == 1 and bool(shadowd.slow) is bool(fault), "once, but the settings row goes on to say it"
  masks[-1] = set(range(8))   # a new thread, or the core was offline
  shadowd.take_core()
  assert masks[-1] == (shadowd.SLOW_CORES if fault else {shadowd.CORE}), "each thread"
  masks[-1], refuses_all = set(range(8)), True
  shadowd.take_core()
  shadowd.take_core()
  assert [kind for kind, _ in lines[1:]] == ["bad"] and "not permitted" in lines[-1][1] and "neither: [Errno 1]" in shadowd.slow, "a new failure is said, once"
  del lines[1:]
  fault_was, fault, refuses_all = fault, "", False   # the core is there now
  shadowd.take_core()
  assert set(map(frozenset, masks.values())) == {frozenset({shadowd.CORE})}
  assert not shadowd.slow and [kind for kind, _ in lines] == ["bad" if fault_was else "ok", "ok"]


def test_nothing_real_time_is_on_our_core():
  """jetlink_shadowd and camerad have normal priority, so a real-time process on their core makes answers and camera frames late, with no error
  anywhere. Upstream's plannerd and radard are two: core 6 at SCHED_FIFO 51 (plancore3pnw)."""
  files = subprocess.run(["git", "ls-files", "openpilot/*.py", "openpilot/*.cc"], cwd=BASEDIR, capture_output=True, text=True, check=True).stdout.split()
  users: dict[str, set[int]] = {}
  for f in files:
    if "/tests/" in f or "/ui/mici_" in f or not (path := Path(BASEDIR) / f).exists():   # mici_: setup and updater screens, never in a drive
      continue
    # one core, or a list or set of cores; what comes after it in config_realtime_process() is the priority
    for found in re.findall(r"(?:config_realtime_process\(|set_core_affinity\(|\b(?:RENDER_CORES|cores) = )(\d+|[\[{][\d, ]+)", path.read_text()):
      users.setdefault(f, set()).update(map(int, re.findall(r"\d+", found)))
  assert {f"openpilot/selfdrive/{f}" for f in ("ui/ui.py", "modeld/modeld.py", "controls/plannerd.py", "controls/radard.py", "car/card.py")} <= set(users)
  assert shadowd.CORE == 6 and {f: c for f, c in users.items() if 6 in c} == {"openpilot/system/camerad/main.cc": {6}}
  assert {f for f, c in users.items() if 5 in c} == {f"openpilot/selfdrive/controls/{f}.py" for f in ("plannerd", "radard")}, "upstream has its UI there"
  priority = re.compile(r"set_realtime_priority|setscheduler|config_realtime_process")
  camerad = [f for f in files if f.startswith("openpilot/system/camerad/") and priority.search((Path(BASEDIR) / f).read_text())]
  assert camerad == [], "camerad at a real-time priority crashed the kernel (2026-12-31)"


@pytest.mark.parametrize("name", ["plannerd", "radard"])
def test_the_planner_is_on_core_5_and_goes_on_without_it(monkeypatch, name):
  """plancore3pnw, by the real main() up to its wait for CarParams. A core that is offline is logged and ends nothing."""
  import importlib
  from openpilot.common import realtime
  module, calls, lines = importlib.import_module(f"openpilot.selfdrive.controls.{name}"), [], []

  def refuse(pid, cores):
    calls.append(("cores", list(cores)))
    raise OSError(22, "Invalid argument")

  def wait(self, key, block=False):
    calls.append((key, block))
    raise Done
  monkeypatch.setattr(realtime, "PC", False)
  monkeypatch.setattr(realtime, "gc", SimpleNamespace(disable=lambda: None))
  monkeypatch.setattr(realtime, "os", SimpleNamespace(sched_setaffinity=refuse, sched_getaffinity=lambda pid: {0, 1}, SCHED_FIFO=os.SCHED_FIFO,
                      sched_param=int, sched_setscheduler=lambda pid, policy, param: calls.append((policy, param))))
  monkeypatch.setattr(realtime, "cloudlog", SimpleNamespace(exception=lines.append))
  monkeypatch.setattr(module, "Params", lambda: SimpleNamespace(get=lambda *a, **kw: wait(None, *a, **kw)))
  with pytest.raises(Done):
    module.main()
  assert calls == [(os.SCHED_FIFO, 51), ("cores", [5]), ("CarParams", True)]
  assert len(lines) == 1 and "set_core_affinity([5]) failed" in lines[0] and "stays on cores [0, 1]" in lines[0]


def test_the_core_is_looked_at_while_there_is_no_link(monkeypatch, tmp_path):
  """Carbon r10, 5."""
  from jetlink.openpilot import link
  taken, tries = [], []
  monkeypatch.setattr(shadowd, "take_core", lambda: taken.append(1))
  shadow = ShadowProcess(monkeypatch, Server(), tmp_path)

  def nobody(*args):
    tries.append(len(taken))
    if shadow.stopping:
      raise Done
    raise TimeoutError("nobody")
  monkeypatch.setattr(link, "open_link", nobody)
  shadow.thread.start()
  try:
    wait_for(lambda: len(tries) >= 4)
  finally:
    shadow.__exit__()
  assert [b - a for a, b in zip(tries, tries[1:], strict=False)][:3] == [1, 1, 1]


def test_the_core_is_taken_when_the_link_is_up(monkeypatch, tmp_path):
  taken = []
  monkeypatch.setattr(shadowd, "take_core", lambda: taken.append(1))
  monkeypatch.setattr(shadowd, "CORE_EVERY", 2)
  serve(monkeypatch, tmp_path, [message(n) for n in range(1, 6)], Client())
  monkeypatch.setattr(shadowd, "slow", "Invalid argument")
  assert len(taken) == 3 and "not on core" not in J.READY.read_text(), "answers 1, 3 and 5"
  taken.clear()
  client = Client()
  client.ping = lambda timeout: None
  serve(monkeypatch, tmp_path, [None, message(1)], client)
  assert len(taken) == 2, "and while no frames come"
  assert f"not on core {shadowd.CORE}: Invalid argument" in J.READY.read_text()


def test_sigint_ends_it_and_removes_the_mark(tmp_path):
  """manager's stop. It waits for a computer that is not there."""
  ready = tmp_path / "ready"
  ready.touch()
  code = f"""
import pathlib, sys
from jetlink.openpilot import link
from openpilot.system.jetlink_pnw import shadowd
shadowd.J.READY = pathlib.Path({str(ready)!r})
def nobody(parts, link):
  print("waiting", flush=True)
  raise TimeoutError("nobody")
link.open_link = nobody
try:
  shadowd.main()
except KeyboardInterrupt:
  sys.exit(7)
"""
  with subprocess.Popen([sys.executable, "-c", code], stdout=subprocess.PIPE, text=True,
                        env=dict(os.environ, PYTHONPATH=":".join(x for x in sys.path if x))) as p:
    try:
      assert p.stdout.readline() == "waiting\n" and not ready.exists(), "the mark a killed one left is gone"
      p.send_signal(signal.SIGINT)
      assert p.wait(30) == 7
    finally:
      p.kill()


def test_a_stop_while_it_runs_removes_the_mark_and_closes_the_link(monkeypatch, tmp_path):
  server = Server()
  shadow = ShadowProcess(monkeypatch, server, tmp_path)

  def stopped(*args):
    assert shadow.ready.exists()
    raise KeyboardInterrupt   # SIGINT
  monkeypatch.setattr(shadowd, "serve", stopped)
  with pytest.raises(KeyboardInterrupt):
    shadowd.run()
  assert not shadow.ready.exists() and server.clients[0].dead
  server.close()


def test_jetlinks_own_open_link_runs_over_our_adapter(monkeypatch, tmp_path):
  """Everything but the USB gadget: the pick from the model list, the hello, the engine, the frame deadline."""
  import json
  from jetlink.comma import gadget
  from jetlink.openpilot.link import INFERENCE_TIMEOUT, Link, open_link
  from jetlink.openpilot.parts import for_this_process
  from jetlink.registry.index import SCHEMA
  op = J.adapter()
  monkeypatch.setattr(type(op), "model_root", lambda self: tmp_path)
  monkeypatch.setattr(gadget, "SERVER", tmp_path / "server.json")
  monkeypatch.setattr(gadget, "wait_for_host", lambda *a, **kw: True)
  parts = for_this_process(op)
  index = parts.models.index_path()
  index.parent.mkdir(parents=True)
  index.write_text(json.dumps({"schema": SCHEMA, "models": [{"ref": "b" * 40, "name": "big", "oid": SPEC.sha256, "size": SPEC.nbytes}]}))
  server = Server()
  monkeypatch.setattr(Link, "open", lambda self, deadline=None: server.open_client(5.0))
  client, spec = open_link(parts, Link(op.log, name="shadow"))
  assert spec.sha256 == SPEC.sha256 and client.deadline == INFERENCE_TIMEOUT <= .2, "a silent computer holds a frame no longer than this"
  client.deadline = 20.   # a busy laptop is not a silent computer
  shadow = shadowd.Shadow(client, spec, op.model_face())
  assert shadow.run(frame(1, pixels=bytes(spec.warped_nbytes))).customReserved15.bigAcceleration > 0


# -- too many late answers ---------------------------------------------------------------

def feed(shadow, trips, first=1, server=lambda ms: ms - 4):
  """Round trips in ms as they are on the road: while the link is busy the frames are lost. `server`: the computer's part.
  Returns the frames at which "too slow" changed."""
  frame_id, changes = first, []
  for ms in trips:
    was = shadow.too_slow
    shadow.note(frame_id, ms, server(ms))
    if shadow.too_slow != was:
      changes.append(frame_id)
    frame_id += max(1, int(-(-ms // shadowd.FRAME_MS)))
  return frame_id, changes


@pytest.fixture
def shadow(monkeypatch):
  lines = []
  monkeypatch.setattr(shadowd.cloudlog, "warning", lines.append)
  s = shadowd.Shadow(Client(), SPEC, J.adapter().model_face())
  s.lines, s.history = lines, 1000
  return s


@pytest.mark.parametrize("ms", [36., 60., 170., 523., 1999.])
def test_one_or_two_late_answers_are_no_slow_computer(shadow, ms):
  assert feed(shadow, [24.] * 300 + [ms] + [24.] * 50 + [ms] + [24.] * 300)[1] == [] and shadow.state() == J.RUNS and shadow.lines == []


def test_a_normal_drive_is_not_slow(shadow):
  """2026-12-26: 99 % under 34 ms, and in the worst normal 10 s of the rlogs 6 frames late."""
  assert feed(shadow, ([24.] * 32 + [40.]) * 200 + [34.9] * 2000)[1] == []


def test_a_busy_laptop_is_slow_and_the_text_says_what_to_do(shadow):
  """2026-12-27: 25 % over 35 ms, and of these one in ten over 135."""
  shadow.usb = "usb3"
  trips = np.random.default_rng(0).choice([25., 40., 92., 135., 325.], 1500, p=[.75, .06, .1, .07, .02])
  at, changes = feed(shadow, trips)
  assert len(changes) == 1 and changes[0] < 200 and shadow.too_slow, "on within 10 s, and it does not jump"
  assert re.fullmatch(f"{J.SLOW}, connected over USB 3: {100 * shadow.lost // 200} % late answers in the last 10 s, it needs (88|131) ms, " +
                      "close other programs on it", shadow.state()), shadow.state()
  shadow.usb = "usb2"
  assert "connected over USB 2" in shadow.state() and "cable" not in shadow.state(), "a cable does not make the computer faster"
  shadow.usb = ""
  assert shadow.state().startswith(f"{J.SLOW}: ")
  off = feed(shadow, [24.] * 400, first=at)[1]
  assert len(off) == 1 and off[0] - at <= 200 and shadow.state() == J.RUNS, "10 s without late ones"
  assert len(shadow.lines) == 2 and J.SLOW in shadow.lines[0] and "in time again" in shadow.lines[1]


@pytest.mark.parametrize("usb, network, says", [
  ("usb3", None, "over USB 3: 25 % late answers in the last 10 s, the computer needs 20 ms, the comma and the link 24 ms"),
  ("usb2", None, "over USB 2: 25 % late answers in the last 10 s, the computer needs 20 ms, the comma and the link 24 ms, use a USB 3 cable and port"),
  ("", "", "over the network: 25 % late answers in the last 10 s, the computer needs 20 ms, the comma and the network 24 ms"),
  ("", "slow cable", "over the network: 25 % late answers in the last 10 s, the computer needs 20 ms, the comma and the network 24 ms, slow cable")])
def test_late_answers_of_a_fast_computer_are_not_its_fault(shadow, usb, network, says):
  """The Tesla, 2026-12-31: the computer took its normal 20 ms, and the Status line told the driver to close programs on it."""
  shadow.usb, shadow.network = usb, network
  feed(shadow, [26., 44., 26., 26.] * 100, server=lambda ms: 20.)
  assert shadow.state() == f"{J.COME_LATE}, connected {says}"
  assert len(shadow.lines) == 1 and shadow.lines[0].startswith(f"jetlink: {J.COME_LATE}, connected")


@pytest.mark.parametrize("own, blamed", [(23., False), (29.9, False), (30., True), (62., True)])
def test_the_computer_is_blamed_from_30_ms_of_its_own(shadow, own, blamed):
  feed(shadow, [max(own + 13., 36.)] * 50, server=lambda ms: own)
  assert shadow.state().startswith(J.SLOW if blamed else J.COME_LATE)


def test_one_stall_of_the_computer_does_not_hide_where_the_rest_comes_from(shadow):
  feed(shadow, [300.] * 2 + [44.] * 30, server=lambda ms: 250. if ms > 200 else 20.)
  assert shadow.state().startswith(J.COME_LATE) and "needs 20 ms" in shadow.state()


def test_the_limits_of_too_slow(shadow):
  assert feed(shadow, [40.] * (shadowd.SLOW_ON - 1) + [24.] * 100)[1] == []
  shadow.lates.clear()
  frame_id, on = feed(shadow, [40.] * shadowd.SLOW_ON, first=1000)
  assert on == [1000 + shadowd.SLOW_ON - 1]
  assert feed(shadow, [24.] * 300, first=frame_id)[1] == [1000 + shadowd.SLOW_FRAMES + shadowd.SLOW_ON - shadowd.SLOW_OFF - 1]


def test_a_computer_that_is_always_late_never_goes_over_100_percent(shadow):
  feed(shadow, [350.] * 100)   # 29 answers of 7 frames each touch the last 200
  assert shadow.lost > shadowd.SLOW_FRAMES and " 100 % late" in shadow.state()


def test_a_camerad_that_starts_again_forgets_the_late_ones(shadow):
  feed(shadow, [40.] * 50, first=5000)
  assert shadow.too_slow
  shadow.last_id = 5050
  shadow.run(frame(1))
  assert not shadow.too_slow and not shadow.lates


def test_the_heartbeat_says_ready_then_runs_then_slow(monkeypatch, tmp_path):
  """Through the real loop."""
  said, beat, client = [], J.beat, Client()
  monkeypatch.setattr(J, "beat", lambda text: (said.append(text), beat(text)))
  clock, good = [0.], client.infer

  def infer(*args, **kw):
    clock[0] += .040 if len(client.sent) >= 150 else .024
    return good(*args, **kw)
  client.infer = infer
  monkeypatch.setattr(shadowd, "time", SimpleNamespace(perf_counter=lambda: clock[0], monotonic_ns=shadowd.time.monotonic_ns))
  serve(monkeypatch, tmp_path, [message(i) for i in range(1, 201)], client)
  kinds = [next(k for k in (J.GETS_READY, J.RUNS, J.COME_LATE) if text.startswith(k)) for text in said]
  assert kinds == [J.GETS_READY] * (shadowd.HISTORY - 1) + [J.RUNS] * (150 - shadowd.HISTORY + shadowd.SLOW_ON) + [J.COME_LATE] * (51 - shadowd.SLOW_ON)


@pytest.mark.parametrize("first", [1, 1300])
def test_a_restart_or_a_pause_forgets_too_slow(shadow, first):
  """Neon 5 A: one wake-up of 600 ms kept it on for 10 s more."""
  feed(shadow, [40.] * 30, first=971)
  assert shadow.too_slow
  shadow.last_id = 1000
  if first == 1:
    shadow.run(frame(1))
  assert feed(shadow, [600.] + [24.] * 100, first=first + (first == 1))[1] == ([] if first == 1 else [first])
  assert not shadow.too_slow and shadow.lost == 12


def test_a_lost_link_is_no_slow_computer(shadow):
  """Neon 5 B."""
  from jetlink.transport.base import LinkError
  feed(shadow, [36.] * 2)

  def dead(*args, **kw):
    raise LinkError("pulled")
  shadow.client.infer = dead
  shadow.note = lambda *args: pytest.fail("no answer came")
  with pytest.raises(LinkError):
    shadow.run(frame(3))


@pytest.mark.parametrize("every, step", [(50, 11), (1, 12), (1, 18)])
def test_a_history_that_never_fills_is_an_error(shadow, every, step):
  """Frames are missing again and again: "gets ready, nothing to do" may not stay for ever."""
  shadow.history, frame_id, said = 0, 0, {}
  while frame_id < 2 * shadowd.FILL_FRAMES:
    frame_id += step if every == 1 or len(said) % every == every - 1 else 1
    shadow.run(frame(frame_id))
    said[frame_id] = shadow.state()
  bad = [i for i, text in said.items() if text != J.GETS_READY]
  assert shadowd.FILL_FRAMES < bad[0] <= shadowd.FILL_FRAMES + 2 * step, "15 s, also with few answers"
  assert bad == [i for i in said if i >= bad[0]] and {said[i] for i in bad} == {"the big model loses its history again and again"}
  for i in range(1, shadowd.HISTORY + 1):
    shadow.run(frame(frame_id + i))
  assert shadow.state() == J.RUNS


def test_the_end_of_the_process_takes_the_progress_away(monkeypatch, tmp_path):
  """Neon 3 B: SIGINT in the middle of open_link()."""
  from jetlink.openpilot import link
  server = Server()
  ShadowProcess(monkeypatch, server, tmp_path)

  def stopped(parts, _):
    parts.progress.report("load", .5)
    assert Params().get("JetlinkProgress")["stage"] == "load"
    raise KeyboardInterrupt
  monkeypatch.setattr(link, "open_link", stopped)
  with pytest.raises(KeyboardInterrupt):
    shadowd.run()
  assert Params().get("JetlinkProgress") is None
  server.close()


def test_a_long_pause_is_not_a_history_that_never_fills(shadow):
  shadow.run(frame(1))
  shadow.run(frame(5000))
  assert shadow.history == 1 and shadow.state() == J.GETS_READY


class Port:
  """The CC pin, by the second: 0 is empty. And what the pause makes of it."""
  def __init__(self, monkeypatch, pins):
    from jetlink.comma import gadget
    self.now, self.said = 0., []
    monkeypatch.setattr(gadget, "cc_orientation", lambda: pins(self.now))
    monkeypatch.setattr(shadowd, "time", SimpleNamespace(sleep=self.sleep))

  def sleep(self, seconds):
    self.now += seconds

  def report(self, stage, frac, msg):
    self.said.append((self.now, stage))


@pytest.mark.parametrize("pins, woken, end, said", [
  (lambda t: 0, False, 60, [(0, "connect")]),                      # nobody comes
  (lambda t: 1 if t >= 30 else 0, True, 30, [(0, "connect")]),     # plugged in: no "failed" in between
  (lambda t: 2 if t >= 2 else 0, True, 5, [(0, "connect")]),       # not sooner than the shortest pause
  (lambda t: 1, False, 60, [(0, "failed")]),                       # a real failure stays one, and keeps its pause
  (lambda t: None, False, 60, [(0, "failed")]),                    # the pin cannot be read
  (lambda t: 1 if t < 10 or t >= 40 else 0, True, 40, [(0, "failed"), (10, "connect")]),   # out and in again
  (lambda t: 1 if t == 3 else 0, False, 60, [(0, "connect"), (4, "connect")]),   # touched only
])
def test_the_pause_ends_when_a_computer_is_plugged_in(monkeypatch, pins, woken, end, said):
  port = Port(monkeypatch, pins)
  assert shadowd.pause(port, "no jetson attached", 60.) is woken and port.now == end and port.said == said


def test_after_the_plug_the_pauses_are_short_again(monkeypatch, tmp_path):
  from jetlink.openpilot import link
  server = Server()
  shadow = ShadowProcess(monkeypatch, server, tmp_path)
  asked, woken = [], iter([False, False, False, True, False, False])

  def no_computer(parts, _):
    raise TimeoutError("no jetson attached")

  def pause(progress, why, seconds, nobody):
    assert nobody is J.no_computer, "the truck looks at its USB-C port"
    asked.append(seconds)
    if (answer := next(woken, None)) is None:
      raise Done
    return answer
  monkeypatch.setattr(link, "open_link", no_computer)
  monkeypatch.setattr(shadowd, "pause", pause)
  shadow.thread.start()
  shadow.thread.join(10)
  server.close()
  assert not shadow.thread.is_alive() and asked == [5, 10, 20, 40, 5, 10, 20]


@pytest.mark.parametrize("error", [KeyboardInterrupt, OSError])
def test_the_link_is_closed_also_when_the_progress_cannot_be_written(monkeypatch, tmp_path, error):
  """Neon 2 A of the second review: an open transport can wedge the USB port."""
  from jetlink.openpilot import link, status
  server, closed = Server(), []
  shadow = ShadowProcess(monkeypatch, server, tmp_path)

  def stopped(*args):
    def broken(*args, **kw):
      raise error
    monkeypatch.setattr(status.Progress, "clear", broken)
    raise KeyboardInterrupt
  monkeypatch.setattr(shadowd, "serve", stopped)
  monkeypatch.setattr(link.Link, "close", lambda self: closed.append(shadow.ready.exists()))
  with pytest.raises(error):
    shadowd.run()
  assert closed == [False]
  server.close()


def test_a_crash_stays_on_the_mark_as_failed(monkeypatch, tmp_path):
  """Neon 2 B: retry_slowly() waits 60 s, and the mark said "plug it in"."""
  server = Server()
  ShadowProcess(monkeypatch, server, tmp_path)

  def broken(*args):
    raise RuntimeError("the handler fails")
  monkeypatch.setattr(shadowd, "serve", broken)
  monkeypatch.setattr(shadowd, "pause", broken)
  with pytest.raises(RuntimeError):
    shadowd.run()
  assert Params().get("JetlinkProgress")["stage"] == "failed"
  server.close()
