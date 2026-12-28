"""port0113: comma's big model on a Chestnut (USB GPU) is off by one switch, so no other thing on the USB-C port can start it. Upstream takes any
cable without a USB host for a Chestnut that is on its way: that is a Jetlink cable before the link is up, and the Tesla's black panda."""
import subprocess

import pytest

from opendbc.car.structs import car
from openpilot.cereal import messaging
from openpilot.common.basedir import BASEDIR
from openpilot.common.hardware import usb
from openpilot.common.params import Params
from openpilot.selfdrive.modeld import helpers as H, modeld as M
from openpilot.system.jetlink_pnw import adapter as J
from openpilot.system.jetlink_pnw.tests.loopback import Drive
from openpilot.system.jetlink_pnw.tests.test_modeld import STOCK_SERVICES
from openpilot.system.manager.process_config import managed_processes

PORT = {"a Jetlink cable, no link yet": [], "a panda": sorted(J.PANDA_USB_IDS), "a Chestnut": [usb.CHESTNUT_USB_IDS[0]]}


def test_the_switch_is_off_and_the_big_files_are_not_here():
  assert H.chestnut_compiled() is False
  tracked = subprocess.run(["git", "ls-files", "openpilot/selfdrive/modeld/models"], cwd=BASEDIR, capture_output=True, text=True, check=True).stdout
  assert "driving_supercombo.onnx" in tracked and "/big_" not in tracked and not [*H.MODELS_DIR.glob("big_*")]


def plug(monkeypatch, tmp_path, what):
  for i, (vid, pid) in enumerate(PORT[what]):
    (d := tmp_path / f"1-{i + 1}").mkdir()
    for name, value in (("idVendor", f"{vid:04x}"), ("idProduct", f"{pid:04x}"), ("product", usb.CHESTNUT_USB_PRODUCT)):
      (d / name).write_text(value + "\n")
  monkeypatch.setattr(H, "USB_DEVICES_PATH", tmp_path)
  monkeypatch.setattr(J, "USB_DEVICES", tmp_path)


@pytest.mark.parametrize("what", PORT)
def test_manager_starts_nothing_for_it(monkeypatch, tmp_path, what):
  """Only our two Jetlink processes look at the port, and a panda stops them."""
  params = Params()
  params.put_bool("DisableJetlink", False, block=True)
  params.put("CarParams", car.CarParams.new_message(brand="ford", carFingerprint="FORD_F_150_LIGHTNING_MK1").to_bytes(), block=True)
  monkeypatch.setattr(J, "_hooks", None)

  def running(port):
    monkeypatch.setattr(J, "USB_DEVICES", port)
    monkeypatch.setattr(H, "USB_DEVICES_PATH", port)
    return {p.name for p in managed_processes.values() if p.should_run(True, params, car.CarParams.new_message())}
  (empty := tmp_path / "empty").mkdir()
  (port := tmp_path / "port").mkdir()
  nothing = running(empty)
  plug(monkeypatch, port, what)
  assert not [p.name for p in managed_processes.values() if "chestnut" in f"{p.name} {getattr(p, 'module', '')}".lower()]
  jetlink = {"jetlinkd", "jetlink_shadowd"}
  assert jetlink <= nothing and running(port) == (nothing - jetlink if what == "a panda" else nothing)


@pytest.mark.parametrize("what", PORT)
def test_modeld_runs_the_small_model_with_anything_on_the_port(monkeypatch, tmp_path, what):
  plug(monkeypatch, tmp_path, what)
  monkeypatch.setattr(M, "cable_connected", lambda: True)
  monkeypatch.setattr(M, "usb_host_connected", lambda: False)
  assert H.chestnut_present() is (what == "a Chestnut")
  d = Drive(monkeypatch, frames=5).run()
  assert d.services == STOCK_SERVICES and not d.small.chestnut
  assert len(models := d.of("modelV2")) == 5 and not any(m.big for _, m, _ in models)
  assert Params().get("ChestnutActive") is None, "selfdrived reads False here as Big Model Failed"


def test_a_panda_is_no_chestnut_for_hardwared_and_the_ui():
  """hardwared's deviceState.chestnutPresent; with a match it would also flash the device."""
  state = messaging.new_message("deviceState").deviceState
  usb.set_usb_state(state, [{"busnum": 1, "devnum": i, "vendorId": v, "productId": p, "speedMbps": 12, "manufacturer": "comma.ai", "product": "panda",
                             "linkErrorCount": 0} for i, (v, p) in enumerate(sorted(J.PANDA_USB_IDS))])
  assert len(state.usbState.devices) == len(J.PANDA_USB_IDS) and state.chestnutPresent is False
  assert not [i for i in J.PANDA_USB_IDS if usb.is_chestnut_usb_id(*i, include_bootloader=True)]
