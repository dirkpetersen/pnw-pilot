"""port0113: logs of the fork's 0.11.1 builds under the schema of the new base (the fork's events: test_capnp_fork_ordinals_pnw.py).

The messages below are the bytes that the schema of 3devpnw f9568c81b (opendbc 87cd781b) writes, packed; the values are made up.
Checked by hand on a real drive too: every message of an rlog reads, and the moved fields are equal to the old schema's.
"""
import pytest

from openpilot.cereal import log, messaging
from openpilot.selfdrive.test.process_replay import migration as M

WRITER = "f9568c81b10ab8ccc3d3b5818ae53a28b430494b"

# t=1000 vEgo 12.5, teslaAutopilot selected, cruiseState: enabled, speed 20, speedCluster 21, kph, sign 35 valid
OLD_CAR_STATE = "101850020103e8030115500b060c4841000801020001110c030002c50102a041c0a8411c0c4201"
# t=900 brand tesla, TESLA_MODEL_S_HW3, safetyConfigs teslaLegacy and noOutput
OLD_CAR_PARAMS = ("102d500201038403014350120e0011113532113592000a1111271f7465736c61ff5445534c415f4d4f0144454c5f535f48570133110802012400"
                  + "0001130000")
# t=1100 safetyModel teslaLegacy and elm327
OLD_PANDA_STATES = "1021500201034c04014f1101e751080a0400021024000c10030009"
# t=1200 enabled, experimentalMode
OLD_SELFDRIVE_STATE = "100950020103b004018050020304090003"


def _unpack(packed):
  """Cap'n Proto packing, fastcapnp does not have it: a tag byte with one bit per byte that is not 0; 00 + n = n more zero words, ff + n = n plain words"""
  src, out = iter(bytes.fromhex(packed)), bytearray()
  for tag in src:
    out += bytes(next(src) if tag >> i & 1 else 0 for i in range(8))
    if tag == 0:
      out += bytes(8 * next(src))
    elif tag == 0xff:
      out += bytes(next(src) for _ in range(8 * next(src)))
  return bytes(out)


def _msg(packed):
  with log.Event.from_bytes(_unpack(packed)) as m:
    return m.as_builder().as_reader()


def _init(commit):
  m = messaging.new_message("initData", valid=True, logMonoTime=1)
  m.initData.gitCommit = commit
  return m.as_reader()


def _new(which, t, *args):
  return messaging.new_message(which, *args, valid=True, logMonoTime=t)


def _pnw(msgs):
  return [m for m in msgs if m.which() == "carStatePnw"]


def _values(m):
  p = m.carStatePnw
  return str(p.teslaAutopilot), str(p.speedClusterUnit), p.speedLimitSign, str(p.speedLimitSignStatus)


OLD_VALUES = ("selected", "kph", 35., "valid")


def test_old_car_state_reads_right_without_migration():
  cs = _msg(OLD_CAR_STATE).carState
  assert (cs.vEgo, cs.cruiseState.enabled, cs.cruiseState.speed, cs.cruiseState.speedCluster) == (12.5, True, 20., 21.)
  assert not cs.carNotReady  # upstream's @61, our old @61 has another place in the message


def test_moved_fields_go_into_a_new_car_state_pnw():
  (m,) = _pnw(M.migrate_all([_init(WRITER), _msg(OLD_CAR_STATE)]))
  assert _values(m) == OLD_VALUES
  assert m.valid and m.logMonoTime == 1000


def test_moved_fields_go_into_the_car_state_pnw_of_the_log():
  old = _new("carStatePnw", 1001)
  old.carStatePnw.pscmLatCtlLim = 2
  old.carStatePnw.pscmLatCtlLimSeen = True
  (m,) = _pnw(M.migrate_all([_init(WRITER), _msg(OLD_CAR_STATE), old.as_reader()]))
  assert _values(m) == OLD_VALUES
  assert (m.logMonoTime, m.carStatePnw.pscmLatCtlLim, m.carStatePnw.pscmLatCtlLimSeen) == (1001, 2, True)


def test_a_log_of_the_new_base_is_left_alone():
  new = _new("carState", 1000)
  new.carState.vEgo = 5.
  new.carState.carNotReady = True
  pnw = _new("carStatePnw", 1001)
  pnw.carStatePnw.teslaAutopilot = "taccOnly"
  out = M.migrate_all([_init(WRITER), new.as_reader(), pnw.as_reader()])
  (m,) = _pnw(out)
  assert str(m.carStatePnw.teslaAutopilot) == "taccOnly"
  assert _pnw(M.migrate_all([_init(WRITER), new.as_reader()])) == []


def test_an_unknown_writer_is_not_guessed(capsys):
  for init in ([_init("0123456789abcdef0123456789abcdef01234567")], [_init("56cead8589")], []):  # not in git, new layout, no initData
    assert _pnw(M.migrate_all([*init, _msg(OLD_CAR_STATE)])) == []
    assert "NOT migrated" in capsys.readouterr().err


@pytest.mark.parametrize("panda_states", [False, True])   # True: migrate_pandaStates replaces the same messages
def test_old_safety_models(panda_states):
  lr = [_msg(OLD_CAR_PARAMS), _msg(OLD_PANDA_STATES)]
  assert str(lr[0].carParams.safetyConfigs[0].safetyModel) == "volvo", "upstream has another model at our old ordinal now"
  out = {m.which(): m for m in M.migrate_all(lr, panda_states=panda_states)}
  assert [str(s.safetyModel) for s in out["carParams"].carParams.safetyConfigs] == ["teslaLegacy", "noOutput"]
  assert [str(p.safetyModel) for p in out["pandaStates"].pandaStates] == ["teslaLegacy", "elm327"]


def test_a_real_volvo_keeps_its_safety_model():
  cp = _new("carParams", 1)
  cp.carParams.brand = "volvo"
  cp.carParams.init("safetyConfigs", 1)[0].safetyModel = "volvo"
  ps = _new("pandaStates", 2, 1)
  ps.pandaStates[0].safetyModel = "volvo"
  out = {m.which(): m for m in M.migrate_all([cp.as_reader(), ps.as_reader()])}
  assert str(out["carParams"].carParams.safetyConfigs[0].safetyModel) == "volvo"
  assert str(out["pandaStates"].pandaStates[0].safetyModel) == "volvo"


def test_experimental_mode():
  (m,) = [m for m in M.migrate_all([_init(WRITER), _msg(OLD_SELFDRIVE_STATE)]) if m.which() == "selfdriveStatePnw"]
  assert m.selfdriveStatePnw.experimentalMode and m.valid and m.logMonoTime == 1200


def test_experimental_mode_of_another_build_stays_unknown():
  out = M.migrate_all([_init("56cead8589"), _new("selfdriveState", 1200).as_reader()])
  assert not any(m.which() == "selfdriveStatePnw" for m in out), "a missing mode is not Chill"
