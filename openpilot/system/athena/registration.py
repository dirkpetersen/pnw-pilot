#!/usr/bin/env python3
import time
import json
import jwt
from typing import cast
from pathlib import Path

from datetime import datetime, timedelta, UTC
from openpilot.common.api import api_get, get_key_pair
from openpilot.common.params import Params
from openpilot.common.spinner import Spinner
from openpilot.selfdrive.selfdrived.alertmanager import set_offroad_alert
from openpilot.common.hardware import HARDWARE, PC
from openpilot.common.hardware.hw import Paths
from openpilot.common.swaglog import cloudlog

# connectsel2pnw: PNW / Konik / Custom / Offline dongle ID switching (ported from BluePilot 7.0)
from openpilot.common.connect_backend import BACKEND_PNW, BACKEND_OFFLINE, reconcile_backend


UNREGISTERED_DONGLE_ID = "UnregisteredDevice"

# The PNW gateway (common/api.py API_HOST default) has no v2/pilotauth/ route: it answers 404 with a plain-text
# body, json.loads() raises, and register() retries forever, so a device without a DongleId (factory reset, or a
# C3/early C3X with no /persist/comma/dongle_id) sits on "registering device" indefinitely. Registration is
# identity only -- comma issues the same dongle ID for the same key pair -- so on the PNW backend it goes to comma.
PNW_PILOTAUTH_HOST = "https://api.commadotai.com"

def is_registered_device() -> bool:
  dongle = Params().get("DongleId")
  return dongle not in (None, UNREGISTERED_DONGLE_ID)


def register(show_spinner=False) -> str | None:
  """
  All devices built since March 2024 come with all
  info stored in /persist/. This is kept around
  only for devices built before then.

  With a backend update to take serial number instead
  of dongle ID to some endpoints, this can be removed
  entirely.
  """
  params = Params()

  # connectsel2pnw: swap/clear DongleId when ConnectBackend changed (per-backend dongle-ID cache).
  # Non-PNW backends skip the /persist comma dongle ID restore below — restoring the factory comma
  # ID would short-circuit registration against Konik/Custom. Offline never touches the network.
  backend = reconcile_backend(params)
  # End connectsel2pnw

  dongle_id: str | None = params.get("DongleId")
  if dongle_id is None and backend == BACKEND_PNW and Path(Paths.persist_root()+"/comma/dongle_id").is_file():  # connectsel2pnw: PNW only
    # not all devices will have this; added early in comma 3X production (2/28/24)
    with open(Paths.persist_root()+"/comma/dongle_id") as f:
      dongle_id = f.read().strip()
  elif dongle_id is None and backend == BACKEND_OFFLINE:  # connectsel2pnw: never register against the bogus offline hosts
    dongle_id = UNREGISTERED_DONGLE_ID

  # Create registration token, in the future, this key will make JWTs directly
  jwt_algo, private_key, public_key = get_key_pair()

  if not public_key:
    dongle_id = UNREGISTERED_DONGLE_ID
    cloudlog.warning("missing public key")
  elif dongle_id is None:
    if show_spinner:
      spinner = Spinner()
      spinner.update("registering device")

    # Block until we get the imei
    serial = HARDWARE.get_serial()
    start_time = time.monotonic()
    imei: str | None = None
    while imei is None:
      try:
        imei = HARDWARE.get_imei()
      except Exception:
        cloudlog.exception("Error getting imei, trying again...")
        time.sleep(1)

      if time.monotonic() - start_time > 60 and show_spinner:
        spinner.update(f"registering device - serial: {serial}, IMEI: {imei}")

    backoff = 0
    start_time = time.monotonic()
    while True:
      try:
        register_token = jwt.encode({'register': True, 'exp': datetime.now(UTC).replace(tzinfo=None) + timedelta(hours=1)},
                                    cast(str, private_key), algorithm=jwt_algo)
        cloudlog.info("getting pilotauth")
        resp = api_get("v2/pilotauth/", method='POST', timeout=15,
                       host=PNW_PILOTAUTH_HOST if backend == BACKEND_PNW else None,
                       imei=imei, imei2="", serial=serial, public_key=public_key, register_token=register_token)

        if resp.status_code in (402, 403):
          cloudlog.info(f"Unable to register device, got {resp.status_code}")
          dongle_id = UNREGISTERED_DONGLE_ID
        else:
          dongleauth = json.loads(resp.text)
          dongle_id = dongleauth["dongle_id"]
        break
      except NotImplementedError:
        # dependency issues with PyJWT will hang the registration test in backoff loop otherwise
        raise
      except Exception:
        cloudlog.exception("failed to authenticate")
        backoff = min(backoff + 1, 15)
        time.sleep(backoff)

      if time.monotonic() - start_time > 60 and show_spinner:
        spinner.update(f"registering device - serial: {serial}, IMEI: {imei}")

    if show_spinner:
      spinner.close()

  if dongle_id:
    params.put("DongleId", dongle_id, block=True)
    set_offroad_alert("Offroad_UnregisteredHardware", (dongle_id == UNREGISTERED_DONGLE_ID) and not PC)
  return dongle_id


if __name__ == "__main__":
  print(register())
