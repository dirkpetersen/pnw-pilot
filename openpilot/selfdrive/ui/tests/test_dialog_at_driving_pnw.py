"""jlswitch2pnw: a dialog that was opened in Park may not stay over the driving screen."""
from types import SimpleNamespace

import pytest

from opendbc.car.structs import car
from openpilot.selfdrive.ui.layouts import main as L
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets import DialogResult, Widget

GEAR = car.CarState.GearShifter


class Sm(dict):
  alive: dict[str, bool] = {}


@pytest.fixture
def screen(monkeypatch):
  """The real nav stack and tick, with a MainLayout that draws nothing."""
  sm = Sm(carState=SimpleNamespace(gearShifter=GEAR.park, standstill=True), selfdriveState=SimpleNamespace(enabled=False),
          madsState=SimpleNamespace(active=False))
  monkeypatch.setattr(sm, "alive", dict.fromkeys(sm, True), raising=False)
  monkeypatch.setattr(L, "ui_state", SimpleNamespace(sm=sm, started=True, prime_state=None, is_body=False))
  monkeypatch.setattr(gui_app, "_nav_stack", [])
  monkeypatch.setattr(gui_app, "_nav_stack_ticks", [])
  for name in ("Sidebar", "HomeLayout", "BodyLayout", "SettingsLayout", "AugmentedRoadView", "OnboardingWindow"):
    monkeypatch.setattr(L, name, lambda *a, **kw: SimpleNamespace(completed=True, set_visible=lambda on: None, show_event=lambda: None, hide_event=lambda: None,
                                                                            set_current_panel=lambda panel: None))
  monkeypatch.setattr(L.messaging, "PubMaster", lambda services: None)
  monkeypatch.setattr(L.MainLayout, "_setup_callbacks", lambda self: None)
  layout = L.MainLayout()

  def frame():
    for tick in gui_app._nav_stack_ticks:
      tick()
    return gui_app.get_active_widget()
  frame()
  return SimpleNamespace(sm=sm, state=L.ui_state, layout=layout, frame=frame)


class Page(Widget):
  def _render(self, rect):
    pass


class Dialog(L.ConfirmDialog):
  def __init__(self, answers):
    Widget.__init__(self)
    self._callback = answers.append


def drive(screen, how):
  if how == "engaged":
    screen.sm["selfdriveState"].enabled = True
  elif how == "MADS":
    screen.sm["madsState"].active = True
  elif how == "moves":
    screen.sm["carState"].standstill = False
  else:
    screen.sm["carState"].gearShifter = getattr(GEAR, how)


@pytest.mark.parametrize("how", ["drive", "reverse", "neutral", "engaged"])
def test_a_dialog_from_park_closes_as_cancel(screen, how):
  answers = []
  gui_app.push_widget(dialog := Dialog(answers))
  assert screen.frame() is dialog and answers == []
  drive(screen, how)
  assert screen.frame() is screen.layout and answers == [DialogResult.CANCEL]
  gui_app.push_widget(dialog := Dialog(answers))
  assert screen.frame() is dialog, "opened by the driver after that, for example the one that says why a button does nothing"


@pytest.mark.parametrize("how", ["engaged", "MADS", "moves"])
def test_a_dialog_from_a_red_light_closes(screen, how):
  answers = []
  drive(screen, "drive")
  screen.frame()
  gui_app.push_widget(Dialog(answers))
  screen.frame()
  screen.layout.open_settings(None)
  drive(screen, how)
  assert screen.frame() is screen.layout and answers == [DialogResult.CANCEL]
  assert screen.layout._current_mode == L.MainState.ONROAD, "the settings hid the driving view too"


def test_a_car_that_moves_closes_it_in_any_gear(screen):
  screen.sm["carState"].gearShifter = GEAR.unknown
  gui_app.push_widget(Dialog(answers := []))
  screen.frame()
  drive(screen, "moves")
  assert screen.frame() is screen.layout and answers == [DialogResult.CANCEL]


@pytest.mark.parametrize("how, service", [("engaged", "selfdriveState"), ("MADS", "madsState")])
def test_an_old_state_of_the_drive_before_counts_for_nothing(screen, how, service):
  screen.sm.alive[service] = False
  gui_app.push_widget(dialog := Dialog(answers := []))
  drive(screen, how)
  assert screen.frame() is dialog and answers == [], "no Cancel in Park at ignition"
  screen.sm.alive[service] = True
  assert screen.frame() is screen.layout and answers == [DialogResult.CANCEL], "and now it does drive"


@pytest.mark.parametrize("why", ["no carState", "unknown gear", "ignition off", "no dialog"])
def test_nothing_else_closes_a_screen(screen, why):
  answers = []
  gui_app.push_widget(top := Page() if why == "no dialog" else Dialog(answers))
  screen.sm["carState"].gearShifter = GEAR.unknown if why == "unknown gear" else GEAR.drive
  screen.sm.alive["carState"] = why != "no carState"
  screen.state.started = why != "ignition off"
  screen.sm["selfdriveState"].enabled = screen.sm["madsState"].active = why == "ignition off"   # old messages
  screen.sm["carState"].standstill = why == "unknown gear"
  assert screen.frame() is top and answers == []
