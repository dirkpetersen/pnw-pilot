import jwt
import os
import requests
from datetime import datetime, timedelta, UTC
from openpilot.common.hardware.hw import Paths
from openpilot.common.version import get_version

# connect2pnw: default to the self-hosted upload gateway (AWS API Gateway -> Lambda presigned-PUT ->
# s3://comma-connect). This MUST NOT be left at comma's api.commadotai.com: comma replies HTTP 412
# ("file not requested") to every proactive upload, which openpilot treats as success and stamps the
# file user.upload=1 WITHOUT it ever reaching S3 -> the uploader silently goes idle and all drive data
# is lost. A reflash that dropped this default (env unset) caused exactly that. launch_env.sh also
# exports API_HOST as belt-and-suspenders. See CONNECT2XNOR.md / DEVICE-STATE.md.
API_HOST = os.getenv('API_HOST', 'https://jh69za4byd.execute-api.us-west-2.amazonaws.com')

# name: jwt signature algorithm
KEYS = {"id_rsa": "RS256",
        "id_ecdsa": "ES256"}


class Api:
  def __init__(self, dongle_id):
    self.dongle_id = dongle_id
    self.jwt_algorithm, self.private_key, _ = get_key_pair()

  def get(self, *args, **kwargs):
    return self.request('GET', *args, **kwargs)

  def post(self, *args, **kwargs):
    return self.request('POST', *args, **kwargs)

  def request(self, method, endpoint, timeout=None, access_token=None, **params):
    return api_get(endpoint, method=method, timeout=timeout, access_token=access_token, **params)

  def get_token(self, payload_extra=None, expiry_hours=1):
    if self.private_key is None:
      raise RuntimeError("private key is not configured")
    now = datetime.now(UTC).replace(tzinfo=None)
    payload = {
      'identity': self.dongle_id,
      'nbf': now,
      'iat': now,
      'exp': now + timedelta(hours=expiry_hours)
    }
    if payload_extra is not None:
      payload.update(payload_extra)
    token = jwt.encode(payload, self.private_key, algorithm=self.jwt_algorithm)
    if isinstance(token, bytes):
      token = token.decode('utf8')
    return token


def api_get(endpoint, method='GET', timeout=None, access_token=None, session=None, host=None, **params):
  # host: per-call API host override (default API_HOST). Used by registration to send v2/pilotauth to comma
  # while the PNW gateway, which does not implement it, stays the host for everything else.
  headers = {}
  if access_token is not None:
    headers['Authorization'] = "JWT " + access_token

  headers['User-Agent'] = "openpilot-" + get_version()

  # TODO: add session to Api
  req = requests if session is None else session
  return req.request(method, (host or API_HOST) + "/" + endpoint, timeout=timeout, headers=headers, params=params)


def get_key_pair() -> tuple[str, str, str] | tuple[None, None, None]:
  for key in KEYS:
    if os.path.isfile(Paths.persist_root() + f'/comma/{key}') and os.path.isfile(Paths.persist_root() + f'/comma/{key}.pub'):
      with open(Paths.persist_root() + f'/comma/{key}') as private, open(Paths.persist_root() + f'/comma/{key}.pub') as public:
        return KEYS[key], private.read(), public.read()
  return None, None, None
