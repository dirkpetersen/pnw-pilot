"""port0113: the name check of controls/lib/tests/test_schema_names_pnw.py for the rest of the control path. It found a read of the
renamed lead.status in selfdrived, which a bare except hid: no auto-resume, no log."""
from pathlib import Path

import pytest

from openpilot.selfdrive.controls.lib.tests import test_schema_names_pnw as names

SELFDRIVE = Path(__file__).resolve().parents[2]
# radard, sleeplog_pnw: their "lead" and "dm" are not the messages that names.ARGS says
FILES = [p for d in ("selfdrived", "controls", "controls/lib", "car", "monitoring", "locationd", "locationd/models", "modeld", "pandad")
         for p in sorted((SELFDRIVE / d).glob("*.py"))
         if p not in names.FILES and not p.name.startswith("test_") and p.name not in ("__init__.py", "radard.py", "sleeplog_pnw.py")]


@pytest.mark.parametrize("path", FILES, ids=lambda p: str(p.relative_to(SELFDRIVE)))
def test_names_exist(monkeypatch, path):
  monkeypatch.setattr(names, "LIB", SELFDRIVE)
  assert names.run(path).bad == []


def test_the_check_sees_the_big_files():
  assert len(names.run(SELFDRIVE / "selfdrived/selfdrived.py").fields) > 50
  assert len(names.run(SELFDRIVE / "controls/controlsd.py").fields) > 50
