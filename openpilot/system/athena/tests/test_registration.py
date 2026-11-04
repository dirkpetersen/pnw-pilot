import json
from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric import rsa
from pathlib import Path
from unittest.mock import patch

from openpilot.common.test import OpenpilotTestCase
from openpilot.common.api import Api
from openpilot.common.parameterized import parameterized
from openpilot.common.params import Params
from openpilot.system.athena.registration import register, UNREGISTERED_DONGLE_ID
from openpilot.system.athena.tests.helpers import MockResponse
from openpilot.common.hardware.hw import Paths


class TestRegistration(OpenpilotTestCase):

  def setup_method(self):
    # clear params and setup key paths
    self.params = Params()

    persist_dir = Path(Paths.persist_root()) / "comma"
    persist_dir.mkdir(parents=True, exist_ok=True)

    self.priv_key = persist_dir / "id_rsa"
    self.pub_key = persist_dir / "id_rsa.pub"
    self.dongle_id = persist_dir / "dongle_id"

  def _generate_keys(self):
    k = rsa.generate_private_key(public_exponent=65537, key_size=2048)
    with open(self.priv_key, "wb") as f:
      f.write(k.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.TraditionalOpenSSL, serialization.NoEncryption()))
    with open(self.pub_key, "wb") as f:
      f.write(k.public_key().public_bytes(serialization.Encoding.PEM, serialization.PublicFormat.SubjectPublicKeyInfo))

  def test_valid_cache(self, mocker):
    # if all params are written, return the cached dongle id.
    # should work with a dongle ID on either /persist/ or normal params
    self._generate_keys()

    dongle = "DONGLE_ID_123"
    m = mocker.patch("openpilot.system.athena.registration.api_get", autospec=True)
    for persist, params in [(True, True), (True, False), (False, True)]:
      self.params.put("DongleId", dongle if params else "", block=True)
      with open(self.dongle_id, "w") as f:
        f.write(dongle if persist else "")
      assert register() == dongle
      assert not m.called

  def test_no_keys(self, mocker):
    # missing pubkey
    m = mocker.patch("openpilot.system.athena.registration.api_get", autospec=True)
    dongle = register()
    assert m.call_count == 0
    assert dongle == UNREGISTERED_DONGLE_ID
    assert self.params.get("DongleId") == dongle

  def test_missing_cache(self, mocker):
    # keys exist but no dongle id
    self._generate_keys()
    m = mocker.patch("openpilot.system.athena.registration.api_get", autospec=True)
    dongle = "DONGLE_ID_123"
    m.return_value = MockResponse(json.dumps({'dongle_id': dongle}), 200)
    assert register() == dongle
    assert m.call_count == 1

    # call again, shouldn't hit the API this time
    assert register() == dongle
    assert m.call_count == 1
    assert self.params.get("DongleId") == dongle

  def test_unregistered(self, mocker):
    # keys exist, but unregistered
    self._generate_keys()
    m = mocker.patch("openpilot.system.athena.registration.api_get", autospec=True)
    m.return_value = MockResponse(None, 402)
    dongle = register()
    assert m.call_count == 1
    assert dongle == UNREGISTERED_DONGLE_ID
    assert self.params.get("DongleId") == dongle

  def test_waits_for_a_real_imei(self, mocker):
    # agnos20pnw: get_imei() raises until modem.py has published its state (an empty IMEI must not be registered)
    self._generate_keys()
    mocker.patch("openpilot.system.athena.registration.time.sleep")
    mocker.patch("openpilot.system.athena.registration.HARDWARE.get_imei", side_effect=[RuntimeError, RuntimeError, "123"])
    m = mocker.patch("openpilot.system.athena.registration.api_get", autospec=True)
    m.return_value = MockResponse(json.dumps({'dongle_id': "D"}), 200)
    assert register() == "D"
    assert m.call_args.kwargs["imei"] == "123"

  def test_offline_never_registers(self, mocker):
    # connectsel2pnw: offline ends as "unregistered", with no request and no endless wait
    self._generate_keys()
    self.params.put("ConnectBackend", 3, block=True)
    m = mocker.patch("openpilot.system.athena.registration.api_get", autospec=True)
    assert register() == UNREGISTERED_DONGLE_ID
    assert not m.called

  @parameterized.expand([
    (None, None, "https://api.commadotai.com"),   # PNW, the default
    (0, None, "https://api.commadotai.com"),
    (1, None, "https://backend.test"),
    (2, "https://own.test", "https://backend.test"),
    (2, "not a url", "https://api.commadotai.com"),   # counts as PNW, as in launch_env.sh
  ])
  def test_only_pilotauth_of_the_pnw_backend_goes_to_comma(self, backend, url, host):
    self._generate_keys()
    if backend is not None:
      self.params.put("ConnectBackend", backend, block=True)
    if url is not None:
      self.params.put("ConnectCustomUrl", url, block=True)
    resp = MockResponse(json.dumps({'dongle_id': "D"}), 200)
    with patch("openpilot.common.api.API_HOST", "https://backend.test"), patch("openpilot.common.api.requests.request", return_value=resp) as request:
      assert register() == "D"
      request.assert_called_once()
      assert request.call_args.args == ("POST", f"{host}/v2/pilotauth/")
      assert "host" not in request.call_args.kwargs["params"]

      # the uploader asks the selected backend, also after a registration at comma
      Api("D").get("v1.4/D/upload_url/", path="qlog.zst")
      assert request.call_args.args == ("GET", "https://backend.test/v1.4/D/upload_url/")
