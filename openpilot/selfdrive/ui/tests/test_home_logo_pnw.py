"""homelogo3pnw: the home screen shows the logo, and a logo that cannot be loaded never stops the UI."""
import os
import subprocess
import sys

import pytest

# the real MainLayout, car off, with the renderer that needs no display
DRAW = '''
import os
import sys
import raylib_nb as rl
rl.set_config_flags(rl.ConfigFlags.FLAG_WINDOW_HIDDEN)
from openpilot.common.params import Params
from openpilot.common.version import terms_version, training_version
from openpilot.selfdrive.ui.layouts import home
from openpilot.selfdrive.ui.layouts.main import MainLayout
from openpilot.system.ui.lib.application import gui_app

Params().put("HasAcceptedTerms", terms_version, block=True)
Params().put("CompletedTrainingVersion", training_version, block=True)
home.LOGO = sys.argv[1] or home.LOGO
logged, loaded = [], []
home.cloudlog.exception = logged.append
load = gui_app._load_image_from_path
gui_app._load_image_from_path = lambda path, *a: (loaded.append(path), load(path, *a))[1]
gui_app.init_window("test", fps=60)
layout = MainLayout()
frames = gui_app.render()
for _ in range(5):
  next(frames)
r = layout._home_layout.content_rect
s = gui_app._scale
x0, x1, y0, y1 = (int(v * s) for v in (r.x, r.x + r.width, r.y, r.y + r.height))
area = rl.cpu.screen()[::-1][y0:y1, x0:x1, :3].max(axis=2) > 0  # the rows are bottom up
w = area.shape[1]
beside = area[:, :w // 5].any() or area[:, w * 4 // 5:].any()
print("drawn", len(logged), sum(home.LOGO in p for p in loaded), area[:, w * 3 // 10:w * 7 // 10].mean(), beside, flush=True)
os._exit(0)
'''


@pytest.mark.parametrize("logo", ["", "images/not_there.png", "assets.qrc"], ids=["logo", "missing", "not a picture"])
def test_home_shows_only_the_logo_or_nothing(logo):
  env = {**os.environ, "BIG": "1", "OFFSCREEN": "1", "SCALE": "0.25", "RAYLIB_BACKEND": "headless"}
  got = subprocess.run([sys.executable, "-c", DRAW, logo], env=env, capture_output=True, text=True, timeout=120)
  line = next((x for x in got.stdout.splitlines() if x.startswith("drawn")), "")
  assert line, got.stderr[-3000:]
  errors, loads, lit, beside = line.split()[1:]
  assert (int(errors), int(loads), beside) == (1 if logo else 0, 1, "False"), line
  assert float(lit) == 0 if logo else float(lit) > .8, line
