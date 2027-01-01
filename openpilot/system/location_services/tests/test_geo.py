"""location2pnw: unit tests for the pure 'what's ahead' geometry (no openpilot deps needed)."""
import random

from openpilot.system.location_services import geo

# a straight EAST path from (47.5, -122.0), ~5 points over ~1.8 km
PATH = [{"latitude": 47.5, "longitude": -122.0 + i * 0.005} for i in range(5)]


def test_haversine_and_bearing():
  # 0.01 deg lon at this latitude ~ 750 m; bearing due east ~ 90 deg
  d = geo.haversine_m(47.5, -122.0, 47.5, -121.99)
  assert 740 < d < 760, d
  assert abs(geo.bearing_deg(47.5, -122.0, 47.5, -121.99) - 90.0) < 1.0


def test_normalize180():
  assert geo.normalize180(190.0) == -170.0
  assert geo.normalize180(-190.0) == 170.0


def test_ahead_on_path():
  a = geo.ahead(geo.path_to_local(PATH), 47.5, -122.0, 90.0, 47.5, -121.99)
  assert a is not None and a["source"] == "path"
  assert 700 < a["along_m"] < 800
  assert a["perp_m"] < 30


def test_behind_returns_none():
  assert geo.ahead(geo.path_to_local(PATH), 47.5, -122.0, 90.0, 47.5, -122.02) is None


def test_cone_fallback_past_path_end():
  # POI ~3.7 km east, well past the ~1.8 km path -> cone branch
  a = geo.ahead(geo.path_to_local(PATH), 47.5, -122.0, 90.0, 47.5, -121.95)
  assert a is not None and a["source"] == "cone"
  assert a["perp_m"] < 50


def test_no_bearing_no_path_is_none():
  assert geo.ahead(None, 47.5, -122.0, None, 47.5, -121.95) is None


def test_perp_offset_in_cone():
  # POI off to the left ~ a few hundred meters perpendicular
  a = geo.ahead(None, 47.5, -122.0, 90.0, 47.502, -121.97)
  assert a is not None
  assert a["perp_m"] > 100  # genuinely off the heading line


def test_nearest_ahead_and_perp_filter():
  pois = [{"lat": 47.5, "lon": -121.99, "id": "near"},
          {"lat": 47.5, "lon": -121.97, "id": "far"}]
  poi, a = geo.nearest_ahead(PATH, 47.5, -122.0, 90.0, pois)
  assert poi["id"] == "near"
  # tight perp filter excludes a sideways POI
  side = [{"lat": 47.55, "lon": -121.99, "id": "sideways"}]
  poi2, _ = geo.nearest_ahead(PATH, 47.5, -122.0, 90.0, side, max_perp_m=100.0)
  assert poi2 is None


def test_nearest_ahead_converts_the_path_once_and_skips_far_pois(mocker):
  path = [{"latitude": 10.0 + i * 1e-4, "longitude": 20.0} for i in range(150)]
  far = [{"lat": 12.0 + i * 0.01, "lon": 20.0} for i in range(100)]
  convert, project = mocker.spy(geo, "to_local"), mocker.spy(geo, "_project_point_to_polyline")
  assert geo.nearest_ahead(path, 10.0, 20.0, 0.0, far, max_perp_m=1000.0) == (None, None)
  assert convert.call_count == len(path) + len(far) and project.call_count == 0
  convert.reset_mock()
  near = [{"lat": 10.005, "lon": 20.0 + i * 1e-4} for i in range(20)]
  assert geo.nearest_ahead(path, 10.0, 20.0, 0.0, near, max_perp_m=1000.0)[1]["source"] == "path"
  assert convert.call_count <= len(path) + 2 * len(near)


def test_skipping_far_pois_changes_no_result():
  """Against ahead() for every POI, on paths that wander and turn back; limits small enough that many POIs are at the edge."""
  rnd, found = random.Random(1), {"path": 0, "cone": 0, None: 0}
  for _ in range(1500):
    lat, lon, path = 10.0, 20.0, []
    for _ in range(rnd.choice((0, 1, 2, 8, 30))):
      path.append({"latitude": lat, "longitude": lon})
      lat, lon = lat + rnd.uniform(-2e-3, 2e-3), lon + rnd.uniform(-2e-3, 2e-3)
    car = 10.0 + rnd.uniform(-0.01, 0.01), 20.0 + rnd.uniform(-0.01, 0.01), rnd.choice((None, *(rnd.uniform(0, 360) for _ in range(4))))
    pois = [{"lat": 10.0 + rnd.uniform(-0.03, 0.03), "lon": 20.0 + rnd.uniform(-0.03, 0.03)} for _ in range(rnd.choice((1, 3, 20)))]
    perp, far = rnd.choice((None, 50.0, 500.0)), rnd.choice((100.0, 2000.0))
    every = [(p, geo.ahead(geo.path_to_local(path), *car, p["lat"], p["lon"], max_fallback_m=far)) for p in pois]
    valid = [(p, a) for p, a in every if a is not None and (perp is None or a["perp_m"] <= perp)]
    want = min(valid, key=lambda v: v[1]["along_m"], default=(None, None))
    assert geo.nearest_ahead(path, *car, pois, max_perp_m=perp, max_fallback_m=far) == want
    found[want[1] and want[1]["source"]] += 1
  assert min(found.values()) > 30, found
