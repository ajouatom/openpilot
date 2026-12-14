import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.navd import navd
from openpilot.selfdrive.navigation.helpers import NavigationPosition
from openpilot.selfdrive.navigation.map_client import MapInput
from openpilot.selfdrive.navigation.mapsd import stock_navi_map_active
from openpilot.selfdrive.navigation.renderer import (
  EARTH_CIRCUMFERENCE, MapRenderer, Position, ROUTE_INTENSITY, SIZE, mercator,
)
from openpilot.selfdrive.navigation.source import RouteSource
from openpilot.selfdrive.navigation.tests.test_rendering import field, varint
from openpilot.selfdrive.navigation.vehicle_navi_route import VehicleNaviRouteSynthesizer


def zigzag(value: int) -> int:
  return (value << 1) ^ (value >> 31)


ORIGIN_LAT = 37.6611
ORIGIN_LON = 126.8412
ZOOM = 15
EXTENT = 4096


def _encode_mvt_line(points_xy):
  cmds = []
  x = y = 0
  for i, (px, py) in enumerate(points_xy):
    ix, iy = int(round(px)), int(round(py))
    if i == 0:
      cmds.extend([9, zigzag(ix - x), zigzag(iy - y)])
    else:
      if i == 1:
        cmds.append(((len(points_xy) - 1) << 3) | 2)
      cmds.extend([zigzag(ix - x), zigzag(iy - y)])
    x, y = ix, iy
  return b''.join(varint(v) for v in cmds)


def _enu_to_tile_xy(points_enu, tile_x, tile_y):
  origin_m = mercator(np.array([[ORIGIN_LON, ORIGIN_LAT]], dtype=np.float64))[0]
  scale = EARTH_CIRCUMFERENCE * math.cos(math.radians(ORIGIN_LAT))
  n = 1 << ZOOM
  pts = np.asarray(points_enu, dtype=np.float64)
  mx = origin_m[0] + pts[:, 0] / scale
  my = origin_m[1] - pts[:, 1] / scale
  tx = (mx * n - tile_x) * EXTENT
  ty = (my * n - tile_y) * EXTENT
  return np.column_stack((tx, ty))


def _enu_point_to_lonlat(east, north):
  origin_m = mercator(np.array([[ORIGIN_LON, ORIGIN_LAT]], dtype=np.float64))[0]
  scale = EARTH_CIRCUMFERENCE * math.cos(math.radians(ORIGIN_LAT))
  mx = origin_m[0] + east / scale
  my = origin_m[1] - north / scale
  lon = mx * 360.0 - 180.0
  lat = math.degrees(math.atan(math.sinh(math.pi * (1.0 - 2.0 * my))))
  return lon, lat


def _build_mapbox_tile(tile_x, tile_y, road_specs):
  """Encode a Mapbox Streets v8 'road' MVT tile from ENU road specs."""
  keys = ['class', 'structure', 'oneway']
  values = []

  def val_idx(v):
    if v not in values:
      values.append(v)
    return values.index(v)

  features = b''
  for pts_enu, road_class, structure, oneway in road_specs:
    txy = _enu_to_tile_xy(pts_enu, tile_x, tile_y)
    tags = [0, val_idx(road_class), 1, val_idx(structure), 2, val_idx('true' if oneway else 'false')]
    tag_bytes = b''.join(varint(v) for v in tags)
    geom = _encode_mvt_line(txy)
    features += field(2, field(2, tag_bytes) + field(3, 2) + field(4, geom))

  layer = field(15, 2) + field(1, b'road') + features
  for k in keys:
    layer += field(3, k.encode())
  for v in values:
    layer += field(4, field(1, v.encode()))
  layer += field(5, EXTENT)
  return field(3, layer)


class _FakeMapboxArchive:
  min_zoom, max_zoom = 0, 16

  def __init__(self, road_specs):
    self.road_specs = road_specs

  def get(self, zoom, x, y):
    assert zoom == ZOOM
    return _build_mapbox_tile(x, y, self.road_specs)


def _gps(east=0.0, north=0.0, bearing=0.0, speed=10.0, t=10.0):
  lon, lat = _enu_point_to_lonlat(east, north)
  return NavigationPosition(lat, lon, bearing, speed, t, t)


def _inst(mtype, modifier, distance):
  return NS(
    maneuverType=mtype,
    maneuverModifier=modifier,
    maneuverDistance=distance,
    allManeuvers=[NS(type=mtype, modifier=modifier, distance=distance)],
  )


def _cross_roads():
  """North-south primary avenue intersecting an east-west secondary street at (0, 80)."""
  return [
    ([(0, -150), (0, 80), (0, 320)], 'primary', 'none', False),
    ([(-220, 80), (0, 80), (220, 80)], 'secondary', 'none', False),
  ]


def test_ambiguous_parallel_roads_do_not_synthesize_a_route():
  roads = [([(x, -150), (x, 350)], 'primary', 'none', True) for x in (-4, 4)]
  synth = VehicleNaviRouteSynthesizer()
  assert synth.synthesize(_gps(), _inst('turn', 'right', 450),
                          MapRenderer(_FakeMapboxArchive(roads)), now=10.) is None
  assert synth.last_failure == 'match_ego'


def test_segmented_single_road_vertices_do_not_self_reject_match_ego():
  # Mapbox Streets v8 subdivides roads at vertices/intersections/tile edges; a vertex 2.8-4 m away on the
  # same road continuation must not trigger the parallel-road ambiguity check.
  roads = [([(-1.5, -150), (-1.5, -3.0), (-1.5, 2.8), (-1.2, 8.0), (-1.0, 350)], 'primary', 'none', False)]
  synth = VehicleNaviRouteSynthesizer()
  result = synth.synthesize(_gps(), _inst('continue', 'straight', 300),
                            MapRenderer(_FakeMapboxArchive(roads)), now=10.)
  assert result is not None
  assert synth.last_failure is None


@pytest.mark.parametrize('direction', [1, -1])
def test_nearby_fork_or_merge_is_not_a_single_road(direction):
  roads = [([(-1.5, -150), (-1.5, 2.8 * direction), (-1.5, 350)], 'primary', 'none', True)]
  branch = [(-1.5, 2.8 * direction), (5, 350 * direction)]
  roads.append((branch[::direction], 'primary', 'none', True))
  synth = VehicleNaviRouteSynthesizer()
  assert synth.synthesize(_gps(), _inst('continue', 'straight', 300),
                          MapRenderer(_FakeMapboxArchive(roads)), now=10.) is None
  assert synth.last_failure == 'match_ego'


def test_missing_tiles_distinguished_from_empty_map():
  synth = VehicleNaviRouteSynthesizer()
  for complete, expected in [(False, 'tiles'), (True, 'no_roads')]:
    renderer = NS(view_roads=lambda lon, lat, ready=complete: ([], ready))
    assert synth.synthesize(_gps(), _inst('continue', 'straight', 300), renderer, now=10.) is None
    assert synth.last_failure == expected
  synth.reset()
  assert synth.last_failure is None


def test_equally_plausible_nearby_turns_do_not_choose_arbitrarily():
  roads = [([(0, -150), (0, 350)], 'primary', 'none', True)]
  roads += [([(0, y), (220, y)], 'secondary', 'none', True) for y in (70, 90)]
  synth = VehicleNaviRouteSynthesizer()
  assert synth.synthesize(_gps(), _inst('turn', 'right', 80),
                          MapRenderer(_FakeMapboxArchive(roads)), now=10.) is None


def test_straight_distant_maneuver_renders_valid_nav_map():
  renderer = MapRenderer(_FakeMapboxArchive(_cross_roads()))
  synth = VehicleNaviRouteSynthesizer()
  res = synth.synthesize(_gps(0, 0, bearing=0.0), _inst('turn', 'right', 450.0), renderer, now=10.0)
  assert res is not None
  route, (lon, lat, brg) = res
  assert brg == pytest.approx(0.0, abs=2.0)
  # Route stays straight north (east stays near 0).
  assert np.max(np.abs(route[:, 0] - ORIGIN_LON)) < 0.0002
  rendered = renderer.render(Position(lat, lon, brg), route)
  assert rendered.valid
  assert np.any(rendered.image == ROUTE_INTENSITY)


def test_right_turn_selects_east_branch_and_locks_through_intersection():
  renderer = MapRenderer(_FakeMapboxArchive(_cross_roads()))
  synth = VehicleNaviRouteSynthesizer()

  # Approaching right turn at 80 m ahead.
  res = synth.synthesize(_gps(0, 0, bearing=0.0), _inst('turn', 'right', 80.0), renderer, now=10.0)
  assert res is not None
  route, (lon, lat, brg) = res
  # Route must turn east (longitude increases well beyond origin).
  assert route[-1, 0] > ORIGIN_LON + 0.0012
  rendered = renderer.render(Position(lat, lon, brg), route)
  assert rendered.valid

  # Mid-intersection turn-through hold (dist = -10 m, heading turning right): stays locked!
  res_hold = synth.synthesize(_gps(5, 80, bearing=45.0, t=14.0), _inst('turn', 'right', -10.0), renderer, now=14.0)
  assert res_hold is not None
  route_hold, pose_hold = res_hold
  assert np.array_equal(route_hold, route)
  assert renderer.render(Position(pose_hold[1], pose_hold[0], pose_hold[2]), route_hold).valid


def test_left_turn_selects_west_branch():
  renderer = MapRenderer(_FakeMapboxArchive(_cross_roads()))
  synth = VehicleNaviRouteSynthesizer()
  res = synth.synthesize(_gps(0, 0, bearing=0.0), _inst('turn', 'left', 80.0), renderer, now=10.0)
  assert res is not None
  route, _ = res
  assert route[-1, 0] < ORIGIN_LON - 0.0012


def test_highway_off_ramp_right_prefers_motorway_link():
  roads = [
    ([(0, -150), (0, 100), (0, 350)], 'motorway', 'none', True),
    ([(0, 100), (25, 160), (70, 220), (140, 260)], 'motorway_link', 'none', True),
  ]
  renderer = MapRenderer(_FakeMapboxArchive(roads))
  synth = VehicleNaviRouteSynthesizer()
  res = synth.synthesize(_gps(0, 0, bearing=0.0, speed=25.0), _inst('off ramp', 'right', 100.0), renderer, now=10.0)
  assert res is not None
  route, (lon, lat, brg) = res
  assert route[-1, 0] > ORIGIN_LON + 0.0008
  assert renderer.render(Position(lat, lon, brg), route).valid


def test_bridge_overpass_never_turns_onto_road_underneath():
  roads = [
    ([(0, -150), (0, 80), (0, 320)], 'motorway', 'bridge', True),
    ([(-200, 80), (0, 80), (200, 80)], 'secondary', 'none', False),
  ]
  renderer = MapRenderer(_FakeMapboxArchive(roads))
  synth = VehicleNaviRouteSynthesizer()
  # At 80 m before an alleged right turn, the crossing road is below the bridge (level 0 != level 1), so fail closed!
  assert synth.synthesize(_gps(0, 0, bearing=0.0), _inst('turn', 'right', 80.0), renderer, now=10.0) is None


def test_oneway_street_blocks_wrong_way_turn():
  roads = [
    ([(0, -150), (0, 80), (0, 320)], 'primary', 'none', False),
    # One-way going WEST only (east -> west): turning right (east) is illegal!
    ([(220, 80), (0, 80), (-220, 80)], 'secondary', 'none', True),
  ]
  renderer = MapRenderer(_FakeMapboxArchive(roads))
  synth = VehicleNaviRouteSynthesizer()
  assert synth.synthesize(_gps(0, 0, bearing=0.0), _inst('turn', 'right', 80.0), renderer, now=10.0) is None
  # Turning left (west, legal oneway direction) succeeds!
  res_left = synth.synthesize(_gps(0, 0, bearing=0.0), _inst('turn', 'left', 80.0), renderer, now=10.0)
  assert res_left is not None and res_left[0][-1, 0] < ORIGIN_LON - 0.0012


def test_fail_closed_when_off_road_or_missing_turn():
  roads = [([(0, -150), (0, 320)], 'primary', 'none', False)]
  renderer = MapRenderer(_FakeMapboxArchive(roads))
  synth = VehicleNaviRouteSynthesizer()
  # Off-road by 50 m -> None.
  assert synth.synthesize(_gps(50, 0, bearing=0.0), _inst('turn', 'right', 400.0), renderer, now=10.0) is None
  # Imminent right turn on a road with NO right branch -> fail closed (None).
  assert synth.synthesize(_gps(0, 0, bearing=0.0), _inst('turn', 'right', 90.0), renderer, now=10.0) is None


def test_route_source_stock_navi_priority_and_map_input_handshake(monkeypatch):
  from openpilot.selfdrive.navigation import map_client

  src = RouteSource()
  # Stock navi takes ownership when no external nav and no Mapbox destination.
  assert src.select(False, vehicle_navi_active=True) == []
  assert src.selected == ('vehicle_navi', ())
  # No redundant bump while staying in stock navi.
  assert src.select(False, vehicle_navi_active=True) is None
  # Mapbox destination overrides stock navi.
  src.mapbox = ((37.0, 127.0), (37.1, 127.1))
  selected = src.select(False, vehicle_navi_active=True)
  assert len(selected) == 2 and src.selected[0] == 'mapbox'
  # Clearing Mapbox destination cleanly returns to stock navi (bumps route id).
  src.mapbox = ()
  assert src.select(False, vehicle_navi_active=True) == []
  assert src.selected == ('vehicle_navi', ())
  # External nav overrides stock navi.
  assert src.select(True, vehicle_navi_active=True) == []
  assert src.selected == ('external', ())

  # Verify stock_navi_map_active gating.
  class SM(dict):
    pass

  sm = SM(
    carrotMan=NS(vehicleNaviAvailable=True, xTurnInfo=2, remote='', nGoPosDist=0, nGoPosTime=0, activeCarrot=5),
    carrotNavi=NS(connected=False),
    navInstructionCarrot=_inst('turn', 'right', 80.0),
    navRoute=NS(carrotRouteId=777),
  )
  sm.valid = {'carrotMan': True, 'carrotNavi': True, 'navInstructionCarrot': True, 'navRoute': True}
  sm.alive = {'carrotMan': True, 'carrotNavi': True}
  sm.recv_time = {'navInstructionCarrot': 9.9}

  assert stock_navi_map_active(sm, route_id=777, tracker=None, fresh_tbt=True, enabled=True)
  assert not stock_navi_map_active(sm, route_id=777, tracker=None, fresh_tbt=True, enabled=False)
  sm['carrotMan'].remote = '192.168.1.10'
  assert not stock_navi_map_active(sm, route_id=777, tracker=None, fresh_tbt=True, enabled=True)
  sm['carrotMan'].remote = ''
  sm['carrotNavi'].connected = True
  assert not stock_navi_map_active(sm, route_id=777, tracker=None, fresh_tbt=True, enabled=True)
  sm['carrotNavi'].connected = False

  # When externalRouteActive is present on carrotMan, stale HTTP remote IP, Waze (2), or rear-camera hold (3)
  # must not block stock-navi Mapbox tile rendering.
  sm['carrotMan'].externalRouteActive = False
  sm['carrotMan'].remote = '192.168.1.10'
  sm['carrotMan'].activeCarrot = 2
  assert stock_navi_map_active(sm, route_id=777, tracker=None, fresh_tbt=True, enabled=True)
  sm['carrotMan'].activeCarrot = 3
  assert stock_navi_map_active(sm, route_id=777, tracker=None, fresh_tbt=True, enabled=True)
  sm['carrotMan'].externalRouteActive = True
  assert not stock_navi_map_active(sm, route_id=777, tracker=None, fresh_tbt=True, enabled=True)
  sm['carrotMan'].externalRouteActive = False
  sm['carrotMan'].remote = ''
  sm['carrotMan'].activeCarrot = 5

  # Verify stock maps retain the base branch command policy; explicit test override still disables it.
  monkeypatch.setattr(map_client.time, 'monotonic', lambda: 10.0)
  client = MapInput(nav_command_enabled=False)
  client.client = NS(is_connected=lambda: True, recv=lambda _: None)
  client.image = np.full((SIZE, SIZE), 128, np.uint8)
  client.image_time = 9.9
  client.route_time = 777
  out_zero = client.update(NS(views={'nav_map': None}), sm, 10.0)
  assert 'nav_map' in out_zero and 'navigation' in out_zero
  assert not out_zero['navigation'].any()

  client_cmd = MapInput()
  client_cmd.client = NS(is_connected=lambda: True, recv=lambda _: None)
  client_cmd.image = np.full((SIZE, SIZE), 128, np.uint8)
  client_cmd.image_time = 9.9
  client_cmd.route_time = 777
  out = client_cmd.update(NS(views={'nav_map': None}), sm, 10.0)
  assert 'nav_map' in out and 'navigation' in out
  assert out['navigation'][10] == 1.0  # Valhalla 'right' turn


def test_navd_ignores_vehicle_navi_bump_and_curve_active_carrot():
  class SM(dict):
    pass

  sm = SM(
    carrotMan=NS(activeCarrot=5, remote='', vehicleNaviAvailable=True),
    carrotNavi=NS(connected=False),
  )
  sm.valid = {'carrotMan': True, 'carrotNavi': True}
  sm.alive = {'carrotMan': True, 'carrotNavi': True}
  engine = navd.RouteEngine.__new__(navd.RouteEngine)
  engine.sm = sm
  assert not engine._external_nav_active()

  sm['carrotMan'].activeCarrot = 6
  assert not engine._external_nav_active()

  sm['carrotMan'].activeCarrot = 2
  assert engine._external_nav_active()

  sm['carrotMan'].activeCarrot = 5
  sm['carrotMan'].remote = '192.168.1.50'
  assert engine._external_nav_active()

  sm['carrotMan'].remote = ''
  sm['carrotNavi'].connected = True
  assert engine._external_nav_active()


@pytest.mark.parametrize('turn_info', [9, 10])
def test_carplay_tmap_guidance_enables_mapsd_noo_without_atc(turn_info):
  class RealLikeSubMaster:
    """Mimics cereal.messaging.SubMaster: defines __getitem__ without __contains__."""
    def __init__(self, data):
      self.data = data
      self.valid = {k: True for k in data}
      self.alive = {k: True for k in data}

    def __getitem__(self, key):
      return self.data[key]

  sm = RealLikeSubMaster({
    'carrotMan': NS(vehicleNaviAvailable=True, xTurnInfo=-1, remote='', nGoPosDist=0, nGoPosTime=0, activeCarrot=0),
    'carrotNavi': NS(connected=False),
    'carState': NS(vehicleNaviTurnInfo=turn_info),
  })
  assert stock_navi_map_active(sm, route_id=777, tracker=None, fresh_tbt=True, enabled=True)
  sm['carState'].vehicleNaviTurnInfo = -1
  assert not stock_navi_map_active(sm, route_id=777, tracker=None, fresh_tbt=True, enabled=True)

  engine = navd.RouteEngine.__new__(navd.RouteEngine)
  engine.sm = sm
  assert not engine._external_nav_active()


def test_stock_navi_roundabout_renders_approach_without_inventing_exit():
  renderer = MapRenderer(_FakeMapboxArchive(_cross_roads()))
  synth = VehicleNaviRouteSynthesizer()
  assert synth.synthesize(_gps(), _inst('roundabout', 'left', 450.0), renderer, now=10.0) is not None
  route, _ = synth.synthesize(_gps(), _inst('roundabout', 'left', 80.0), renderer, now=10.1)
  assert route[:, 1].max() == pytest.approx(_enu_point_to_lonlat(0, 30)[1], abs=0.00002)
  assert synth.synthesize(_gps(), _inst('roundabout', 'left', 40.0), renderer, now=10.2) is None
  assert synth.synthesize(_gps(), _inst('continue', 'straight', 80.0), renderer, now=10.3) is not None


def _fork_roads(branch_deg):
  """North primary road with a secondary branch leaving at branch_deg (clockwise) from (0, 80)."""
  rad = math.radians(branch_deg)
  end = (240 * math.sin(rad), 80 + 240 * math.cos(rad))
  return [
    ([(0, -150), (0, 80), (0, 320)], 'primary', 'none', False),
    ([(0, 80), end], 'secondary', 'none', False),
  ]


@pytest.mark.parametrize("roads,inst,expected", [
  (_cross_roads(), ('turn', 'right', 80.0), 90.0),
  (_cross_roads(), ('turn', 'left', 80.0), 90.0),
  (_fork_roads(20.0), ('turn', 'right', 80.0), 20.0),   # stock navi says "turn right" at a near-straight fork
  (_fork_roads(45.0), ('turn', 'right', 95.0), 45.0),
])
def test_city_turn_status_reports_real_junction_angle(roads, inst, expected, tmp_path):
  from openpilot.selfdrive.navigation.vehicle_navi_route import read_turn_status, write_turn_status
  renderer = MapRenderer(_FakeMapboxArchive(roads))
  synth = VehicleNaviRouteSynthesizer()
  synth.synthesize(_gps(0, 0, bearing=0.0), _inst(*inst), renderer, now=10.0)
  status = synth.turn_status
  assert status is not None and status['modifier'] == inst[1] and status['mono'] == 10.0
  assert status['angle'] == pytest.approx(expected, abs=3.0)
  path = str(tmp_path / 'turn.json')
  write_turn_status(status, path)
  assert read_turn_status(path) == status
  write_turn_status(None, path)
  assert read_turn_status(path) is None


def test_city_turn_status_keeps_sharpest_and_clears_for_other_maneuvers():
  roads = _fork_roads(20.0) + [([(0, 110), (200, 110)], 'secondary', 'none', False)]
  renderer = MapRenderer(_FakeMapboxArchive(roads))
  synth = VehicleNaviRouteSynthesizer()
  synth.synthesize(_gps(0, 0, bearing=0.0), _inst('turn', 'right', 80.0), renderer, now=10.0)
  # A 90 deg side street 30 m past the fork is inside the window: keep the full slowdown.
  assert synth.turn_status['angle'] == pytest.approx(90.0, abs=3.0)
  synth.synthesize(_gps(0, 0, bearing=0.0), _inst('turn', 'right', 400.0), renderer, now=11.0)
  assert synth.turn_status is None   # new maneuver too far ahead to measure
  synth.synthesize(_gps(0, 0, bearing=0.0), _inst('fork', 'right', 80.0), renderer, now=12.0)
  assert synth.turn_status is None


def test_straight_cruise_caches_route_and_invalidates_for_turns_or_heading(monkeypatch):
  roads = [
    ([(0, -150), (0, 80), (0, 500)], 'primary', 'none', False),
    ([(-220, 80), (0, 80), (220, 80)], 'secondary', 'none', False),
  ]
  renderer = MapRenderer(_FakeMapboxArchive(roads))
  calls = []
  orig_view_roads = renderer.view_roads

  def counting_view_roads(lon, lat):
    calls.append((lon, lat))
    return orig_view_roads(lon, lat)

  monkeypatch.setattr(renderer, 'view_roads', counting_view_roads)
  synth = VehicleNaviRouteSynthesizer()

  # Initial straight synthesis builds the road graph once.
  res0 = synth.synthesize(_gps(0, 0, bearing=0.0, t=10.0), _inst('turn', 'right', 600.0), renderer, now=10.0)
  assert res0 is not None
  assert len(calls) == 1

  # Moving straight ahead while >= 195 m of cached route remains reuses the route without rebuilding the graph.
  res1 = synth.synthesize(_gps(0, 40, bearing=0.0, t=12.0), _inst('turn', 'right', 560.0), renderer, now=12.0)
  res2 = synth.synthesize(_gps(0, 80, bearing=0.0, t=14.0), _inst('continue', 'straight', 500.0), renderer, now=14.0)
  assert res1 is not None and res2 is not None
  assert np.array_equal(res1[0], res0[0]) and np.array_equal(res2[0], res0[0])
  assert len(calls) == 1

  # Heading deviation > 35 deg invalidates the cache and forces a graph rebuild.
  synth.synthesize(_gps(0, 80, bearing=50.0, t=15.0), _inst('continue', 'straight', 500.0), renderer, now=15.0)
  assert len(calls) == 2

  # Entering TURN_LOOKAHEAD_M invalidates straight cache so the turn branch is matched and angle is measured.
  res_turn = synth.synthesize(_gps(0, 0, bearing=0.0, t=16.0), _inst('turn', 'right', 80.0), renderer, now=16.0)
  assert res_turn is not None
  assert res_turn[0][-1, 0] > ORIGIN_LON + 0.0012
  assert synth.turn_status is not None and synth.turn_status['angle'] == pytest.approx(90.0, abs=3.0)
  assert len(calls) == 3


def test_carplay_roundabout_far_approach_caches_and_clips_when_close(monkeypatch):
  roads = [
    ([(0, -150), (0, 80), (0, 500)], 'primary', 'none', False),
    ([(-220, 80), (0, 80), (220, 80)], 'secondary', 'none', False),
  ]
  renderer = MapRenderer(_FakeMapboxArchive(roads))
  calls = []
  orig_view_roads = renderer.view_roads

  def counting_view_roads(lon, lat):
    calls.append((lon, lat))
    return orig_view_roads(lon, lat)

  monkeypatch.setattr(renderer, 'view_roads', counting_view_roads)
  synth = VehicleNaviRouteSynthesizer()

  # CarPlay TMap roundabout > 390 m ahead uses the straight cache instead of rebuilding every frame.
  r0 = synth.synthesize(_gps(0, 0, bearing=0.0, t=10.0), _inst('roundabout', 'left', 900.0), renderer, now=10.0)
  r1 = synth.synthesize(_gps(0, 40, bearing=0.0, t=12.0), _inst('roundabout', 'left', 860.0), renderer, now=12.0)
  assert r0 is not None and r1 is not None and np.array_equal(r1[0], r0[0])
  assert len(calls) == 1

  # Once inside the clipping window (<= 390 m), cache invalidates and clips at mdist - JUNCTION_EARLY_WINDOW_M.
  r2 = synth.synthesize(_gps(0, 0, bearing=0.0, t=13.0), _inst('roundabout', 'left', 80.0), renderer, now=13.0)
  assert r2 is not None
  assert len(calls) == 2
  assert r2[0][:, 1].max() == pytest.approx(_enu_point_to_lonlat(0, 30)[1], abs=0.00002)


def _loop_ramp_roads():
  """Motorway north with a right off-ramp at (0, 100) that bends 90 degrees on a 60 m radius."""
  arc = [(75 - 60 * math.cos(math.radians(t)), 140 + 60 * math.sin(math.radians(t))) for t in range(0, 91, 10)]
  return [
    ([(0, -150), (0, 100), (0, 350)], 'motorway', 'none', True),
    ([(0, 100), (15, 140)] + arc[1:] + [(200, 200)], 'motorway_link', 'none', True),
  ]


def test_route_curves_finds_apex_radius():
  from openpilot.selfdrive.navigation.vehicle_navi_route import route_curves
  t = np.radians(np.arange(0, 91, 5))
  pts = np.concatenate(([[0.0, -100.0]], np.column_stack((60 - 60 * np.cos(t), 60 * np.sin(t))), [[160.0, 60.0]]))
  curves = route_curves(pts)
  assert len(curves) == 1
  s_apex, radius, _ = curves[0]
  assert radius == pytest.approx(60.0, rel=0.15)
  assert 100.0 < s_apex < 100.0 + 0.5 * math.pi * 60.0
  assert route_curves(np.array([[0.0, 0.0], [0.0, 300.0]])) == []


def test_off_ramp_reports_link_curves_ahead_and_follows_progress():
  renderer = MapRenderer(_FakeMapboxArchive(_loop_ramp_roads()))
  synth = VehicleNaviRouteSynthesizer()
  res = synth.synthesize(_gps(0, 0, bearing=0.0, speed=25.0), _inst('off ramp', 'right', 100.0), renderer, now=10.0)
  assert res is not None
  status = synth.ramp_status
  assert status['mono'] == 10.0
  assert len(status['curves']) == 1
  dist, radius = status['curves'][0]
  assert radius == pytest.approx(60.0, rel=0.2)
  assert 140.0 < dist < 230.0      # 100 m to the junction, then ~40 m straight and into the arc
  # Locked through the junction: the same apex is reported closer as the car advances.
  synth.synthesize(_gps(0, 60, bearing=0.0, speed=25.0, t=12.0), _inst('off ramp', 'right', 40.0), renderer, now=12.0)
  assert synth.ramp_status['curves'][0][0] == pytest.approx(dist - 60.0, abs=8.0)


def test_main_road_curves_are_not_ramp_curves():
  t = np.radians(np.arange(0, 91, 10))
  bend = [(150 - 150 * math.cos(a), 120 + 150 * math.sin(a)) for a in t]
  roads = [([(0, -150), (0, 120)] + bend[1:] + [(400, 270)], 'motorway', 'none', True)]
  renderer = MapRenderer(_FakeMapboxArchive(roads))
  synth = VehicleNaviRouteSynthesizer()
  assert synth.synthesize(_gps(0, 0, bearing=0.0, speed=25.0), _inst('off ramp', 'right', 600.0), renderer, now=10.0) is not None
  assert synth.ramp_status['curves'] == []
