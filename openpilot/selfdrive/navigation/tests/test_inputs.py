import json
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.modeld.generic_model_runtime import host_input_layout, model_metadata
from openpilot.selfdrive.navigation.helpers import NavigationInputTracker, navigation_input
from openpilot.selfdrive.navigation.map_client import MapInput
from openpilot.selfdrive.navigation.source import RouteSource, coordinates


@pytest.mark.parametrize('filename,dtype,command_shape,count,states,suffix', [
  ('nav_metadata.json', np.uint8, (47,), 18452, {'state_map_q', 'state_nav_q'}, '56320'),
  ('nav_rl_metadata.json', np.float32, (1, 47), 18580,
   {'state_map_features_q', 'state_navigation_features_q'}, '80eedcdd-f97b-46d0-9b94-780685292acf/12864'),
])
def test_real_nav_artifact_mixed_width_inputs_and_feedback(filename, dtype, command_shape, count, states, suffix):
  from openpilot.selfdrive.modeld.parse_model_outputs import Parser
  artifact = json.loads((Path(__file__).parents[2] / 'modeld/tests/fixtures' / filename).read_text())
  checkpoint, slices, pairs, output_count = model_metadata(artifact)
  assert checkpoint.endswith(suffix)
  assert output_count == count
  assert states <= pairs.keys()
  raw = np.zeros((1, count), np.float32)
  parsed = Parser().parse_outputs({name: raw[:, section].copy() for name, section in slices.items()})
  assert parsed['plan'].shape == (1, 33, 15) and np.isfinite(parsed['action']).all()
  packed, views, offset = host_input_layout(artifact['input_specs'], 1234, pairs)
  assert views['nav_map'].shape == (1, 1, 256, 256)
  assert views['nav_map'].dtype == dtype
  assert views['navigation'].shape == command_shape
  assert views['navigation'].dtype == np.float32
  views['nav_map'][:] = 255
  views['navigation'].flat[-1] = 1.25
  assert np.all(views['nav_map'] == 255) and views['navigation'].flat[-1] == 1.25
  assert np.all(views['img'] == 0) and packed.size == offset + 2468
  for name, view in views.items():
    if name not in ('tfm', 'big_tfm', 'img', 'big_img'):
      assert (view.ctypes.data - packed.ctypes.data) % 128 == 0


@pytest.mark.parametrize('dtype,shape', [('float16', [1, 47]), ('float32', [47]), ('uint8', [1, 47])])
def test_unrecognized_nav_layout_is_rejected(dtype, shape):
  artifact = json.loads((Path(__file__).parents[2] / 'modeld/tests/fixtures/nav_rl_metadata.json').read_text())
  artifact['input_specs']['nav_map'][1] = dtype
  artifact['input_specs']['navigation'][0] = shape
  with pytest.raises(ValueError, match='navigation input contract'):
    model_metadata(artifact)


def test_unknown_tbt_does_not_become_straight_and_distance_is_finite():
  maneuvers = [NS(type='invalid', modifier='', distance=50), NS(type='turn', modifier='left', distance=120)]
  result = navigation_input(maneuvers, 20)
  assert result[15] == 1 and result[-1] == 1.
  for distance in (float('nan'), float('inf'), -1):
    assert not navigation_input([NS(type='turn', modifier='right', distance=distance)], 0).any()


def test_notification_and_distant_maneuvers_do_not_feed_ood_navigation():
  # Notification maneuvers must not map to Valhalla enum 28 (kFerryEnter) and should fall through.
  assert not navigation_input([NS(type='notification', modifier='straight', distance=500)], 0).any()
  fallthrough = navigation_input([
    NS(type='notification', modifier='straight', distance=500),
    NS(type='off ramp', modifier='right', distance=1200),
  ], 0)
  assert fallthrough[20] == 1 and fallthrough[-1] == 12.0

  # Distant maneuvers beyond MAX_NAVIGATION_DISTANCE_M (3000 m) must emit zeros instead of huge distance / 100.
  assert not navigation_input([NS(type='continue', modifier='straight', distance=15000)], 0).any()
  assert not navigation_input([NS(type='fork', modifier='right', distance=3001)], 0).any()
  boundary = navigation_input([NS(type='fork', modifier='right', distance=3000)], 0)
  assert boundary[23] == 1 and boundary[-1] == 30.0


def test_source_priority_no_route_mixing_and_disconnect_resumes_saved_mapbox():
  source = RouteSource()
  source.mapbox = ((37., 127.), (37.1, 127.1))
  source.legacy = ((38., 128.), (38.1, 128.1))
  assert source.select(False)[0]['latitude'] == 37.
  assert source.select(True)[0]['latitude'] == 38.
  assert source.select(True) is None
  v2 = NS(route=NS(present=False, polyline=()), off_route=False)
  assert source.select(True, v2) == []
  assert source.select(False)[0]['latitude'] == 37.
  assert source.legacy == ()
  assert source.select(True) == []  # reconnect cannot revive an old route


@pytest.mark.parametrize('lat,lon', [(float('nan'), 0), (0, float('inf')), (90, 0), (0, 181)])
def test_reject_bad_route_coordinates(lat, lon):
  assert not coordinates([{'latitude': lat, 'longitude': lon}])


def test_map_input_rejects_stale_image_wrong_route_and_invalid_tbt(monkeypatch):
  from openpilot.selfdrive.navigation import map_client
  monkeypatch.setattr(map_client.time, 'monotonic', lambda: 10.)
  client = MapInput()
  client.client = NS(is_connected=lambda: True, recv=lambda _: None)
  client.image, client.image_time, client.route_time = np.ones((256, 256), np.uint8), 9.8, 123
  class SM(dict):
    pass
  sm = SM(navInstructionCarrot=NS(allManeuvers=[NS(type='turn', modifier='right', distance=100)]))
  sm.valid = {'navInstructionCarrot': True, 'navRoute': True}
  sm.recv_time = {'navInstructionCarrot': 9.9}
  sm['navRoute'] = NS(carrotRouteId=123)
  model = NS(views={'nav_map': None})
  assert 'nav_map' in client.update(model, sm, 10)
  client.route_time = 122
  assert 'nav_map' not in client.update(model, sm, 10)
  client.route_time, client.image_time = 123, 9.5
  assert 'nav_map' not in client.update(model, sm, 10)
  sm.valid['navInstructionCarrot'] = False
  assert client.update(model, sm, 10) == {}
  assert client.update(NS(views={}), sm, 10) == {}


def test_navigation_input_tracker_preserves_fresh_zero_arrival_and_blocks_stuck_zero():
  tracker = NavigationInputTracker()
  right = lambda d: [NS(type='turn', modifier='right', distance=d)]

  # 1. Cold-start 0 m without a prior positive countdown fails closed.
  assert not tracker.update(right(0.0), 0.2, 1.0, 8.0, nav_map_valid=False).any()

  # 2. Positive countdown followed by fresh 0 m crossing (1.0 m - 1.3 m < 0) and 0 m arrival.
  out = tracker.update(right(6.0), 0.1, 2.0, 8.0, nav_map_valid=False)
  assert out[10] == 1 and out[-1] == pytest.approx(5.9 / 100.0)
  out = tracker.update(right(1.0), 1.3, 2.6, 8.0, nav_map_valid=False)
  assert out[10] == 1 and out[-1] == 0.0

  # Moving at 8 m/s while at 0 m: preserved within 20 m unmapped window, then cut off (no 66 m stuck hold).
  t = 2.6
  kept = 0
  for _ in range(80):  # 4 s -> 32 m
    t += 0.05
    res = tracker.update(right(0.0), 0.15, t, 8.0, nav_map_valid=False)
    if res[10] == 1:
      kept += 1
  assert 40 <= kept <= 52  # ~2.5 s / ~20 m kept, not all 80 frames
  # Even if a later stuck-0 m frame happens to have traveled == 0.0, it must stay suppressed.
  assert not tracker.update(right(0.0), 0.0, t + 0.05, 8.0, nav_map_valid=False).any()

  # Switching to U-turn immediately emits U-turn (enum 13) and never retains right turn.
  uturn = tracker.update([NS(type='turn', modifier='uturn', distance=170.0)], 0.1, t + 0.1, 7.0, nav_map_valid=False)
  assert uturn[13] == 1 and uturn[10] == 0 and uturn[-1] == pytest.approx(1.699)


def test_navigation_input_tracker_mapped_window_red_light_and_high_speed_guard():
  # 1. With valid nav_map backing, wide left turns extend up to 35 m while tight right turns stay capped at 20 m.
  tracker = NavigationInputTracker()
  left = lambda d: [NS(type='turn', modifier='left', distance=d)]
  right = lambda d: [NS(type='turn', modifier='right', distance=d)]
  tracker.update(left(5.0), 0.1, 1.0, 8.0, nav_map_valid=True)
  t = 1.0
  kept_left = 0
  for _ in range(120):  # 6 s -> 48 m
    t += 0.05
    if tracker.update(left(0.0), 0.1, t, 8.0, nav_map_valid=True)[15] == 1:
      kept_left += 1
  assert 80 <= kept_left <= 92  # ~35 m / 8 m/s ~= 4.375 s (~87 frames)

  tracker.reset()
  tracker.update(right(5.0), 0.1, 1.0, 8.0, nav_map_valid=True)
  t = 1.0
  kept_right = 0
  for _ in range(120):  # 6 s -> 48 m
    t += 0.05
    if tracker.update(right(0.0), 0.1, t, 8.0, nav_map_valid=True)[10] == 1:
      kept_right += 1
  assert 45 <= kept_right <= 55  # ~20 m / 8 m/s = 2.5 s (~50 frames), never spills into back-to-back left turn

  # 2. Stopping at a red light at 0 m keeps the turn alive without consuming moving distance.
  tracker.reset()
  tracker.update(right(5.0), 0.1, 10.0, 5.0, nav_map_valid=False)
  for i in range(1, 200):  # 10 s stopped at red light
    assert tracker.update(right(0.0), 0.0, 10.0 + i * 0.05, 0.0, nav_map_valid=False)[10] == 1
  # Light turns green: fresh move still gets the turn command.
  assert tracker.update(right(0.0), 0.1, 20.05, 5.0, nav_map_valid=False)[10] == 1

  # 3. High-speed straight pass-through (>60 km/h) does not hold a 0 m city turn.
  tracker.reset()
  tracker.update(right(10.0), 0.2, 30.0, 20.0, nav_map_valid=True)
  assert not tracker.update(right(0.0), 0.2, 30.5, 20.0, nav_map_valid=True).any()


@pytest.mark.parametrize(('modifier', 'command', 'next_modifier', 'next_command'), [
  ('right', 10, 'left', 15), ('left', 15, 'right', 10), ('sharp left', 14, 'right', 10),
])
@pytest.mark.parametrize('mapped', [False, True])
def test_current_turn_at_zero_precedes_next_until_expiry(modifier, command, next_modifier, next_command, mapped):
  tracker = NavigationInputTracker()
  current = NS(type='turn', modifier=modifier, distance=2)
  upcoming = NS(type='turn', modifier=next_modifier, distance=80)
  tracker.update([current, upcoming], .1, 1, 10, nav_map_valid=mapped)
  current.distance = 0
  limit_m = 35 if mapped and modifier in ('left', 'sharp left') else 20
  for frame in range(1, 81):
    result = tracker.update([current, upcoming], .2, 1 + frame / 20, 10, nav_map_valid=mapped)
    expected = command if .2 + (frame - 1) * .5 <= limit_m else next_command
    assert result[expected] == 1


@pytest.mark.parametrize('interrupt', [[], [NS(type='arrive', modifier='straight', distance=0)],
                                       [NS(type='turn', modifier='left', distance=0)]])
def test_zero_turn_cannot_resume_after_cancel_or_direction_change(interrupt):
  tracker = NavigationInputTracker()
  right = NS(type='turn', modifier='right', distance=2)
  tracker.update([right], .1, 1, 8)
  tracker.update(interrupt, .1, 1.05, 8)
  right.distance = 0
  assert not tracker.update([right], .1, 1.1, 8).any()


def test_unconfirmed_secondary_zero_does_not_request_right():
  tracker = NavigationInputTracker()
  arrive = NS(type='arrive', modifier='straight', distance=0)
  right = NS(type='turn', modifier='right', distance=0)
  assert not tracker.update([arrive, right], 0, 1, 0).any()


def test_route_replacement_cannot_inherit_previous_zero_turn(monkeypatch):
  from openpilot.selfdrive.navigation import map_client
  monkeypatch.setattr(map_client.time, 'monotonic', lambda: 10.)
  class SM(dict):
    pass
  turn = NS(type='turn', modifier='right', distance=3)
  sm = SM(navInstructionCarrot=NS(allManeuvers=[turn]), navRoute=NS(carrotRouteId=123))
  sm.valid = {'navInstructionCarrot': True, 'navRoute': True}
  sm.recv_time = {'navInstructionCarrot': 9.99}
  client = MapInput(nav_command_enabled=True)
  client.client = NS(is_connected=lambda: True, recv=lambda _: None)
  model = NS(views={'nav_map': None})
  assert client.update(model, sm, 8)['navigation'][10] == 1
  turn.distance = 0
  sm['navRoute'].carrotRouteId = 456
  assert not client.update(model, sm, 8)['navigation'].any()


def test_nav_model_command_zero_by_default_keeps_nav_map(monkeypatch):
  from openpilot.selfdrive.navigation import map_client
  monkeypatch.setattr(map_client.time, 'monotonic', lambda: 10.)
  class SM(dict):
    pass
  turn = NS(type='turn', modifier='right', distance=40)
  sm = SM(navInstructionCarrot=NS(allManeuvers=[turn]), navRoute=NS(carrotRouteId=123))
  sm.valid = {'navInstructionCarrot': True, 'navRoute': True}
  sm.recv_time = {'navInstructionCarrot': 9.99}
  client = MapInput(nav_command_enabled=False)
  client.client = NS(is_connected=lambda: True, recv=lambda _: None)
  client.image, client.image_time, client.route_time = np.ones((256, 256), np.uint8), 9.9, 123
  model = NS(views={'nav_map': None})
  out = client.update(model, sm, 8)
  assert 'nav_map' in out
  assert out['navigation'].shape == (47,)
  assert not out['navigation'].any()


def test_pr601_route_aligned_window_and_car_pose():
  import math
  from openpilot.selfdrive.navigation.route import METERS_PER_DEGREE, RouteTracker, car_pose

  def polar(p, origin):
    east = (p[0] - origin[0]) * METERS_PER_DEGREE * math.cos(math.radians(origin[1]))
    north = (p[1] - origin[1]) * METERS_PER_DEGREE
    return math.hypot(east, north), math.degrees(math.atan2(east, north)) % 360.0

  # 1. Window spans [-30m, +260m] around committed center
  north_route = np.array([[127.0, 37.0 + i * 0.0001] for i in range(201)], dtype=np.float64)
  tracker = RouteTracker(north_route)
  pose = tracker.update_pose(127.0, 37.009, 0.0, 50.0)
  assert pose is not None
  window = tracker.aligned_window(tracker.center, 0.0)
  origin = tracker.point_at(tracker.center)
  d0, b0 = polar(window[0], origin)
  d1, b1 = polar(window[-1], origin)
  assert abs(d0 - 30.0) < 1.0 and abs(b0 - 180.0) < 1.0
  assert abs(d1 - 260.0) < 2.0 and min(b1, 360.0 - b1) < 1.0

  # 2. First 10 m aligns to map heading while preserving corner geometry
  pts = []
  cos37 = math.cos(math.radians(37.0))
  for i in range(41):
    d = i * 5.0
    pts.append([127.0 + d * 0.5 / (METERS_PER_DEGREE * cos37), 37.0 + d * 0.866 / METERS_PER_DEGREE])
  corner = pts[-1]
  for i in range(1, 21):
    pts.append([corner[0] + i * 5.0 / (METERS_PER_DEGREE * cos37), corner[1]])
  t2 = RouteTracker(np.array(pts, dtype=np.float64))
  t2.update_pose(127.0, 37.0, 0.0, 50.0)
  w2 = t2.aligned_window(t2.center, 20.0)
  o2 = t2.point_at(t2.center)
  near_bearing = next(b for d, b in (polar(p, o2) for p in w2) if d > 20.0)
  assert abs(near_bearing - 20.0) < 0.5
  a, b = w2[-3], w2[-1]
  leg_bearing = math.degrees(math.atan2((b[0] - a[0]) * cos37, b[1] - a[1])) % 360.0
  assert abs(leg_bearing - 80.0) < 1.0

  # 3. car_pose keeps route heading when slow, uses car heading when moving >= 3 m/s
  assert car_pose((127.0, 37.0, 45.0), 127.0, 37.0, 90.0, 2.0, 0.0) == (127.0, 37.0, 45.0)
  assert car_pose((127.0, 37.0, 45.0), 127.0, 37.0, 90.0, 5.0, 0.0) == (127.0, 37.0, 90.0)
