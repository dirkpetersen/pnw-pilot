"""mapd reads mapd_download_menu.json at the root of this tree instead of its own menu.

coverage.py asks for the smallest box around the car, and that can be the box of a neighbour state. The menu inside mapd
v2.5.0 downloads only the cells along the outline of a state (download_rows), so such a cell would be asked for again and
again and never arrive. This menu has the full boxes, the ones of regions.json.
"""
import json
import os

from openpilot.system.mapd import coverage, installer


def test_every_region_downloads_its_full_box():
  with open(os.path.join(installer.REPO_ROOT, "mapd_download_menu.json")) as f:
    menu = json.load(f)
  regions = coverage._regions()
  assert len(regions["states"]) > 50 and len(regions["nations"]) > 150
  for table, group in (("states", "us_state"), ("nations", "nation")):
    for code, region in regions[table].items():
      entry = menu[group][code]
      box, want = [entry["bounding_box"][k] for k in ("min_lon", "min_lat", "max_lon", "max_lat")], region["bbox"]
      if want[0] > want[2]:   # over the 180th meridian (AK, FJ, RU): upstream's box goes around the whole earth
        box, want = box[1::2], want[1::2]
      assert box == want, code
      assert "download_rows" not in entry, code
