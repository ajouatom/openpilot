import ast
from dataclasses import replace
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest


CLUSTER_DIR = Path(__file__).resolve().parents[1] / "cluster"
sys.path.insert(0, str(CLUSTER_DIR))

from cluster_config import (
  CLUSTER_CAMERA_VIEW_MODE_AUTO_CAMERA,
  CLUSTER_CAMERA_VIEW_MODE_ROAD_CAMERA,
  CLUSTER_CAMERA_VIEW_MODE_WIDE_CAMERA,
  CLUSTER_PANEL_LAYOUT_DRIVING_RIGHT,
  CLUSTER_RADAR_INFO_ALL_SPEED_DISTANCE,
  CLUSTER_RADAR_INFO_NONE,
  EGO_FORWARD_M,
  GREEN,
  LIGHT_CLUSTER_THEME,
  VEHICLE_LENGTH_M,
)
from cluster_models import ClusterAlert, ClusterUiState, DetectedVehicle, LaneMarking, ModelPathPoint, RadarPoint, RouteOverlay
import cluster_renderer
from cluster_renderer import ClusterUiRenderer
import cluster_scene
from cluster_scene import (
  MeshStrip,
  RadarPointMarker,
  SCENE_STATE_FIELDS,
  Vec3,
  VehicleBox,
  build_cluster_scene,
  cluster_scene_state_key,
  detected_vehicle_scene_forward_m,
  render_scene_forward_m,
)


def test_road_camera_radar_point_uses_simple_source_colored_square(monkeypatch):
  renderer = object.__new__(ClusterUiRenderer)
  squares = []
  color = (44, 211, 112)
  point = RadarPointMarker(
    center=Vec3(1.0, 25.0, 0.2),
    radius_m=0.2,
    color=color,
    label="R1",
    longitudinal_m=25.0,
    lateral_m=1.0,
  )

  monkeypatch.setattr(renderer, "_camera_overlay_screen_xy", lambda *_args: (100.0, 80.0))
  monkeypatch.setattr(cluster_renderer.rl, "draw_rectangle_rec", lambda rect, color: squares.append((rect, color)))
  monkeypatch.setattr(
    cluster_renderer.rl,
    "draw_rectangle_rounded_lines_ex",
    lambda *_args: pytest.fail("rounded raw radar marker drawn"),
  )

  renderer._draw_camera_overlay_radar_point(point, object(), 0.0, CLUSTER_RADAR_INFO_NONE)

  assert len(squares) == 1
  rect, square_color = squares[0]
  assert rect.width == rect.height
  assert (square_color.r, square_color.g, square_color.b) == color


def test_cluster_alert_is_centered_in_swapped_camera_panel(monkeypatch) -> None:
  renderer = object.__new__(ClusterUiRenderer)
  renderer.width = cluster_renderer.DESIGN_WIDTH
  renderer.height = cluster_renderer.DESIGN_HEIGHT
  renderer.panel_layout = CLUSTER_PANEL_LAYOUT_DRIVING_RIGHT
  renderer.screen_mode = cluster_renderer.CLUSTER_SCREEN_MODE_DEFAULT
  labels = []

  monkeypatch.setattr(cluster_renderer.rl, "rl_push_matrix", lambda: None)
  monkeypatch.setattr(cluster_renderer.rl, "rl_scalef", lambda *_args: None)
  monkeypatch.setattr(cluster_renderer.rl, "rl_pop_matrix", lambda: None)
  monkeypatch.setattr(renderer, "_rounded_rect", lambda *_args: pytest.fail("alert background drawn"))
  monkeypatch.setattr(cluster_renderer.rl, "draw_rectangle_rec", lambda *_args: pytest.fail("alert background drawn"))
  monkeypatch.setattr(renderer, "_fit_alert_text", lambda text, size, *_args: (text, size))
  monkeypatch.setattr(renderer, "_draw_text_with_stroke", lambda *args, **kwargs: labels.append((args, kwargs)))

  renderer._draw_alert_overlay(ClusterAlert("Steering Unavailable", "Take Control", size=2, status=1))

  camera_center_x = cluster_renderer.NAVI_LIVE_PANEL_W + cluster_renderer.CAMERA_BACKGROUND_W * 0.5
  assert {args[1] for args, _kwargs in labels} == {camera_center_x}
  assert [args[0] for args, _kwargs in labels] == ["Steering Unavailable", "Take Control"]
  assert all(args[5] == cluster_renderer.CLUSTER_ALERT_TEXT_STROKE for args, _kwargs in labels)


def test_synthetic_cluster_alert_uses_cluster_language() -> None:
  renderer = object.__new__(ClusterUiRenderer)
  renderer.language = "ko"

  title, detail = renderer._cluster_alert_text(ClusterAlert(
    "TAKE CONTROL IMMEDIATELY",
    "System Unresponsive",
    size=3,
    status=2,
    alert_type="clusterSelfdriveTimeout",
  ))

  assert title == "즉시 운전대를 잡으세요"
  assert detail == "시스템 응답 없음"


def test_road_camera_radar_point_keeps_optional_text(monkeypatch):
  renderer = object.__new__(ClusterUiRenderer)
  renderer.is_metric = True
  labels = []
  point = RadarPointMarker(
    center=Vec3(1.0, 25.0, 0.2),
    radius_m=0.2,
    color=(44, 211, 112),
    label="R1",
    longitudinal_m=25.0,
    lateral_m=1.0,
    absolute_speed_kph=50.0,
  )

  monkeypatch.setattr(renderer, "_camera_overlay_screen_xy", lambda *_args: (100.0, 80.0))
  monkeypatch.setattr(cluster_renderer.rl, "draw_rectangle_rec", lambda *_args: None)
  monkeypatch.setattr(renderer, "_draw_world_label_text", lambda *args, **_kwargs: labels.append(args[0]))

  renderer._draw_camera_overlay_radar_point(point, object(), 0.0, CLUSTER_RADAR_INFO_ALL_SPEED_DISTANCE)

  assert labels == ["25 m 50 km/h"]


def test_road_camera_detected_vehicle_uses_transparent_colored_rounded_frame(monkeypatch):
  renderer = object.__new__(ClusterUiRenderer)
  outlines = []
  projected = iter((
    (100.0, 100.0),
    (80.0, 100.0),
    (120.0, 100.0),
    (80.0, 50.0),
    (120.0, 50.0),
  ))
  vehicle = VehicleBox(
    center=Vec3(0.0, 25.0, 0.0),
    right_x=1.0,
    right_y=0.0,
    forward_x=0.0,
    forward_y=1.0,
    width_m=2.0,
    length_m=4.5,
    height_m=1.5,
    body_color=(255, 255, 255),
    side_color=(255, 255, 255),
    rear_color=(255, 255, 255),
    top_highlight=(255, 255, 255),
    outline_color=(255, 255, 255),
    source="cornerRadar",
    longitudinal_m=25.0,
  )

  monkeypatch.setattr(renderer, "_camera_overlay_screen_xy", lambda *_args: next(projected))
  monkeypatch.setattr(
    cluster_renderer.rl,
    "draw_rectangle_rounded_lines_ex",
    lambda rect, roundness, segments, width, outline: outlines.append((rect, roundness, segments, width, outline)),
  )
  monkeypatch.setattr(cluster_renderer.rl, "draw_rectangle_rec", lambda *_args: pytest.fail("filled marker drawn"))
  monkeypatch.setattr(cluster_renderer.rl, "draw_rectangle_rounded", lambda *_args: pytest.fail("filled marker drawn"))

  projection = SimpleNamespace(dest=cluster_renderer.rl.Rectangle(0.0, 0.0, 300.0, 200.0))
  renderer._draw_camera_overlay_vehicle_frame(vehicle, projection, 0.0, CLUSTER_RADAR_INFO_NONE)

  assert len(outlines) == 1
  marker = outlines[0][0]
  assert marker.height > marker.width
  assert outlines[0][1] > 0.0
  assert outlines[0][2] == cluster_renderer.CAMERA_OVERLAY_FRAME_ROUND_SEGMENTS
  _expected_fill, _expected_side, expected_ring = cluster_renderer.camera_overlay_vehicle_coin_colors(
    vehicle,
    False,
    False,
  )
  assert (outlines[0][4].r, outlines[0][4].g, outlines[0][4].b) == expected_ring


def test_road_camera_vehicle_frame_rejects_incomplete_or_edge_clipped_projection(monkeypatch):
  renderer = object.__new__(ClusterUiRenderer)
  outlines = []
  projection = SimpleNamespace(dest=cluster_renderer.rl.Rectangle(0.0, 0.0, 300.0, 200.0))
  vehicle = VehicleBox(
    center=Vec3(0.0, 25.0, 0.0),
    right_x=0.0,
    right_y=1.0,
    forward_x=-1.0,
    forward_y=0.0,
    width_m=2.0,
    length_m=4.5,
    height_m=1.5,
    body_color=(255, 255, 255),
    side_color=(255, 255, 255),
    rear_color=(255, 255, 255),
    top_highlight=(255, 255, 255),
    outline_color=(255, 255, 255),
    source="cornerRadar",
    longitudinal_m=25.0,
  )
  monkeypatch.setattr(
    cluster_renderer.rl,
    "draw_rectangle_rounded_lines_ex",
    lambda *args: outlines.append(args),
  )

  incomplete = iter((
    (150.0, 100.0),
    (130.0, 100.0),
    None,
    (130.0, 50.0),
    (170.0, 50.0),
  ))
  monkeypatch.setattr(renderer, "_camera_overlay_screen_xy", lambda *_args: next(incomplete))
  renderer._draw_camera_overlay_vehicle_frame(vehicle, projection, 0.0, CLUSTER_RADAR_INFO_NONE)

  edge_clipped = iter((
    (5.0, 100.0),
    (-15.0, 100.0),
    (25.0, 100.0),
    (-15.0, 50.0),
    (25.0, 50.0),
  ))
  monkeypatch.setattr(renderer, "_camera_overlay_screen_xy", lambda *_args: next(edge_clipped))
  renderer._draw_camera_overlay_vehicle_frame(vehicle, projection, 0.0, CLUSTER_RADAR_INFO_NONE)

  assert outlines == []


def test_road_camera_vehicle_frame_ignores_radar_yaw_for_screen_box_width(monkeypatch):
  renderer = object.__new__(ClusterUiRenderer)
  projected_road_points = []
  vehicle = VehicleBox(
    center=Vec3(2.0, 25.0, 0.0),
    right_x=0.0,
    right_y=1.0,
    forward_x=-1.0,
    forward_y=0.0,
    width_m=2.0,
    length_m=4.5,
    height_m=1.5,
    body_color=(255, 255, 255),
    side_color=(255, 255, 255),
    rear_color=(255, 255, 255),
    top_highlight=(255, 255, 255),
    outline_color=(255, 255, 255),
    source="cornerRadar",
    longitudinal_m=25.0,
  )

  def project(_self, point, _projection, _scene_shift_x_m=0.0):
    projected_road_points.append(point)
    return 150.0 + point.x * 10.0, 100.0 - point.z * 20.0

  monkeypatch.setattr(ClusterUiRenderer, "_camera_overlay_screen_xy", project)
  monkeypatch.setattr(cluster_renderer.rl, "draw_rectangle_rounded_lines_ex", lambda *_args: None)
  projection = SimpleNamespace(dest=cluster_renderer.rl.Rectangle(0.0, 0.0, 300.0, 200.0))
  renderer._draw_camera_overlay_vehicle_frame(vehicle, projection, 0.0, CLUSTER_RADAR_INFO_NONE)

  left_base, right_base = projected_road_points[1:3]
  assert left_base.y == pytest.approx(right_base.y)
  assert left_base.x < vehicle.center.x < right_base.x


def test_road_camera_strip_projects_each_endpoint_once_and_reuses_buffers(monkeypatch):
  renderer = object.__new__(ClusterUiRenderer)
  renderer._camera_overlay_strip_points = None
  renderer._camera_overlay_strip_point_capacity = 0
  renderer._camera_overlay_strip_pair_visibility = bytearray()
  projected = []
  batches = []
  strip = MeshStrip(
    left=(Vec3(-1.0, 10.0), Vec3(-2.0, 20.0), Vec3(-3.0, 30.0)),
    right=(Vec3(1.0, 10.0), Vec3(2.0, 20.0), Vec3(3.0, 30.0)),
    color=(10, 20, 30, 40),
    x_offset_m=0.25,
  )

  def project(point, _projection, scene_shift_x_m=0.0):
    projected.append((point, scene_shift_x_m))
    return point.x * 10.0, point.y

  def draw_strip(points, point_count, _color):
    batches.append(tuple((points[index].x, points[index].y) for index in range(point_count)))

  monkeypatch.setattr(renderer, "_camera_overlay_screen_xy", project)
  renderer._raw_draw_triangle_strip_2d = draw_strip

  renderer._draw_camera_overlay_strip(strip, object(), 0.5)
  point_buffer = renderer._camera_overlay_strip_points
  visibility_buffer = renderer._camera_overlay_strip_pair_visibility
  renderer._draw_camera_overlay_strip(strip, object(), 0.5)

  expected_batch = (
    (-10.0, 10.0), (10.0, 10.0),
    (-20.0, 20.0), (20.0, 20.0),
    (-30.0, 30.0), (30.0, 30.0),
  )
  assert batches == [expected_batch, expected_batch]
  assert len(projected) == 12
  assert all(offset == pytest.approx(0.75) for _point, offset in projected)
  assert renderer._camera_overlay_strip_points is point_buffer
  assert renderer._camera_overlay_strip_pair_visibility is visibility_buffer


def test_road_camera_strip_batches_only_contiguous_visible_pairs(monkeypatch):
  renderer = object.__new__(ClusterUiRenderer)
  renderer._camera_overlay_strip_points = None
  renderer._camera_overlay_strip_point_capacity = 0
  renderer._camera_overlay_strip_pair_visibility = bytearray()
  batches = []
  strip = MeshStrip(
    left=tuple(Vec3(-1.0, float(index)) for index in range(6)),
    right=tuple(Vec3(1.0, float(index)) for index in range(6)),
    color=(255, 255, 255, 255),
  )

  def project(point, _projection, _scene_shift_x_m=0.0):
    if point.y == 2.0:
      return None
    return point.x, point.y

  def draw_strip(points, point_count, _color):
    batches.append(tuple((points[index].x, points[index].y) for index in range(point_count)))

  monkeypatch.setattr(renderer, "_camera_overlay_screen_xy", project)
  renderer._raw_draw_triangle_strip_2d = draw_strip
  renderer._draw_camera_overlay_strip(strip, object(), 0.0)

  assert batches == [
    ((-1.0, 0.0), (1.0, 0.0), (-1.0, 1.0), (1.0, 1.0)),
    ((-1.0, 3.0), (1.0, 3.0), (-1.0, 4.0), (1.0, 4.0), (-1.0, 5.0), (1.0, 5.0)),
  ]


def test_road_camera_strip_fallback_preserves_original_triangle_order(monkeypatch):
  renderer = object.__new__(ClusterUiRenderer)
  renderer._camera_overlay_strip_points = None
  renderer._camera_overlay_strip_point_capacity = 0
  renderer._camera_overlay_strip_pair_visibility = bytearray()
  renderer._raw_draw_triangle_strip_2d = None
  triangles = []
  strip = MeshStrip(
    left=(Vec3(-1.0, 10.0), Vec3(-2.0, 20.0), Vec3(-3.0, 30.0)),
    right=(Vec3(1.0, 10.0), Vec3(2.0, 20.0), Vec3(3.0, 30.0)),
    color=(10, 20, 30, 40),
  )

  monkeypatch.setattr(
    renderer,
    "_camera_overlay_screen_xy",
    lambda point, _projection, _scene_shift_x_m=0.0: (point.x, point.y),
  )
  monkeypatch.setattr(
    cluster_renderer.rl,
    "draw_triangle",
    lambda p0, p1, p2, _color: triangles.append(((p0.x, p0.y), (p1.x, p1.y), (p2.x, p2.y))),
  )

  renderer._draw_camera_overlay_strip(strip, object(), 0.0)

  assert triangles == [
    ((-1.0, 10.0), (1.0, 10.0), (2.0, 20.0)),
    ((-1.0, 10.0), (2.0, 20.0), (-2.0, 20.0)),
    ((-2.0, 20.0), (2.0, 20.0), (3.0, 30.0)),
    ((-2.0, 20.0), (3.0, 30.0), (-3.0, 30.0)),
  ]


def test_road_camera_world_reuses_one_projection_for_background_and_overlay(monkeypatch):
  renderer = object.__new__(ClusterUiRenderer)
  renderer.profile_enabled = False
  state = SimpleNamespace(camera_view_mode=CLUSTER_CAMERA_VIEW_MODE_ROAD_CAMERA, onroad=True)
  theme = SimpleNamespace(bg=(1, 2, 3, 255))
  scene = object()
  projection = object()
  projection_calls = []
  background_calls = []
  overlay_calls = []

  monkeypatch.setattr(renderer, "_current_theme", lambda: theme)
  monkeypatch.setattr(renderer, "_highlight_lane_lit", lambda *_args: False)
  monkeypatch.setattr(renderer, "_scene_for_state", lambda *_args: scene)
  monkeypatch.setattr(renderer, "_select_camera_overlay_stream", lambda *_args: False)
  monkeypatch.setattr(
    renderer,
    "_camera_overlay_projection",
    lambda value: projection_calls.append(value) or projection,
  )
  monkeypatch.setattr(renderer, "_draw_camera_background", lambda *args: background_calls.append(args))
  monkeypatch.setattr(renderer, "_draw_camera_projected_overlay", lambda *args: overlay_calls.append(args))
  monkeypatch.setattr(cluster_renderer.rl, "clear_background", lambda _color: None)

  renderer._render_world(state, (False, False))

  assert projection_calls == [state]
  assert background_calls == [(state, projection)]
  assert overlay_calls == [(scene, state, projection)]


def _cluster_state(**changes) -> ClusterUiState:
  state = ClusterUiState(
    speed_kph=60.0,
    accel_mps2=0.0,
    steering=0.0,
    speed_limit_kph=None,
    speed_limit_source=None,
    cruise_kph=None,
    cruise_display_state="off",
    gear_text=None,
    cruise_gap=None,
    lfa_active=None,
    left_signal=False,
    right_signal=False,
    left_blindspot=False,
    right_blindspot=False,
    lane_change=None,
    lane_change_phase="off",
    lane_change_progress=0.0,
    highlight_lane=None,
    highlight_lane_offset=None,
    ego_lane_offset=0.0,
    road_view_lane_position=0.0,
    camera_lane_center_offset_m=None,
    lane_width_m=3.6,
    steering_angle_deg=0.0,
    surround_yaw_deg=0.0,
    surround_pitch_deg=0.0,
    surround_view_active=False,
    lanes=(LaneMarking(-1.8), LaneMarking(1.8)),
  )
  return replace(state, **changes)


def _max_scene_forward_m(strips) -> float:
  return max(
    point.y
    for strip in strips
    for side in (strip.left, strip.right)
    for point in side
  )


@pytest.fixture
def metric_renderer(monkeypatch):
  renderer = object.__new__(ClusterUiRenderer)
  renderer.width = cluster_renderer.DESIGN_WIDTH
  renderer.height = cluster_renderer.DESIGN_HEIGHT
  renderer.profile_enabled = False
  renderer.theme_mode = "light"
  renderer._theme = LIGHT_CLUSTER_THEME
  labels = []
  monkeypatch.setattr(renderer, "_draw_world_label_text", lambda text, x, y, size, *_args, **_kwargs: labels.append((text, size)))
  monkeypatch.setattr(renderer, "_font_for_text", lambda _text: None)
  monkeypatch.setattr(renderer, "_measure_text", lambda text, size, *_args: (len(text) * size * 0.5, size))
  monkeypatch.setattr(cluster_renderer, "world_to_screen_label_anchor", lambda point, *_args: SimpleNamespace(x=100.0 + point.y * 6.0, y=220.0))
  monkeypatch.setattr(renderer, "_camera_overlay_screen_xy", lambda point, *_args: (500.0 + point.x * 10.0, 220.0 - point.z * 20.0))
  monkeypatch.setattr(cluster_renderer.rl, "draw_rectangle_rounded_lines_ex", lambda *_args: None)
  return renderer, labels


def _metric_vehicle(label="L1", distance=180.0, speed=90.0, primary=True, cut_in=False):
  return cluster_scene.vehicle_box(
    0.0, EGO_FORWARD_M + distance, 0.0, 3.6, (255, 255, 255), False,
    label=label, source="radarState", longitudinal_m=distance, absolute_speed_kph=speed,
    primary=primary, cut_in=cut_in,
  )


@pytest.mark.parametrize("distance", [8.0, 18.0, 80.0, 150.0, 220.0])
@pytest.mark.parametrize("is_metric", [True, False])
def test_lead_one_metrics_keep_large_size_at_every_distance(metric_renderer, distance, is_metric):
  renderer, labels = metric_renderer
  renderer.is_metric = is_metric
  vehicle = _metric_vehicle(distance=distance)
  renderer._draw_vehicle_badges((vehicle,), object())
  assert dict(labels) == {
    cluster_renderer.vehicle_distance_label(vehicle, is_metric): 24,
    cluster_renderer.vehicle_speed_label(vehicle, is_metric): 22,
  }


def test_only_lead_one_has_large_metrics_among_primary_and_surrounding_vehicles(metric_renderer):
  renderer, labels = metric_renderer
  vehicles = (
    _metric_vehicle("L2", distance=150.0, speed=72.0),
    _metric_vehicle("CUT-IN", distance=160.0, speed=63.0, cut_in=True),
    _metric_vehicle("L1"),
    _metric_vehicle("RF", distance=130.0, speed=54.0, primary=False),
    _metric_vehicle("RR", distance=-10.0, speed=36.0, primary=False),
  )
  renderer._draw_vehicle_badges(vehicles, object())
  large = {text: size for text, size in labels if size > 17}
  assert large == {"180 m": 24, "90 km/h": 22}
  for vehicle in (vehicles[0], vehicles[1], vehicles[3], vehicles[4]):
    scale = cluster_renderer.world_label_scale(vehicle.longitudinal_m)
    assert dict(labels)[cluster_renderer.vehicle_distance_label(vehicle)] == pytest.approx(max(9.0, 17 * scale))
    assert dict(labels)[cluster_renderer.vehicle_speed_label(vehicle)] == pytest.approx(max(8.0, 15 * scale))


@pytest.mark.parametrize("label,primary,distance", [("L2", True, 80.0), ("L10", True, 80.0), ("L1", False, 80.0), ("L1", True, -10.0)])
def test_missing_lead_one_does_not_promote_another_metric_label(metric_renderer, label, primary, distance):
  renderer, labels = metric_renderer
  renderer._draw_vehicle_badges((_metric_vehicle(label, primary=primary, distance=distance),), object())
  assert labels
  assert all(size <= 17 for _, size in labels)


@pytest.mark.parametrize("mode", range(5))
@pytest.mark.parametrize("speed", [None, 0.0, 90.0])
def test_large_metrics_preserve_visibility_and_missing_speed_rules(metric_renderer, mode, speed):
  renderer, labels = metric_renderer
  vehicle = _metric_vehicle(speed=speed)
  renderer._draw_vehicle_badges((vehicle,), object(), radar_info_mode=mode)
  expected = {"180 m": 24}  # Existing important-lead distance remains visible in every mode.
  if mode != CLUSTER_RADAR_INFO_NONE and speed == 90.0:
    expected["90 km/h"] = 22
  assert dict(labels) == expected


@pytest.mark.parametrize("distance,expected", [(8.0, "8.0 m"), (8.25, "8.3 m"), (80.0, "80 m"), (220.0, "220 m")])
@pytest.mark.parametrize("label,primary,size", [("L1", True, 24), ("L2", True, 17), ("CUT-IN", True, 17), ("RF", False, 15)])
def test_camera_overlay_enlarges_only_lead_one_metrics(metric_renderer, distance, expected, label, primary, size):
  renderer, labels = metric_renderer
  vehicle = _metric_vehicle(label, distance=distance, primary=primary, cut_in=label == "CUT-IN")
  projection = SimpleNamespace(dest=cluster_renderer.rl.Rectangle(0.0, 0.0, 1124.0, 480.0))
  renderer._draw_camera_overlay_vehicle_frame(vehicle, projection, 0.0, CLUSTER_RADAR_INFO_ALL_SPEED_DISTANCE)
  assert len(labels) == 1
  assert labels[0][1] == size
  assert labels[0][0].endswith("90 km/h")
  assert expected in labels[0][0]


def test_large_lead_labels_stay_in_view_and_suppress_only_overlapping_vehicle_text(metric_renderer, monkeypatch):
  renderer, _ = metric_renderer
  draws = []
  monkeypatch.setattr(renderer, "_draw_world_label_text", lambda text, x, y, size, *_args, **_kwargs: draws.append((text, x, y, size)))
  line = cluster_renderer.VehicleMetricLine
  label = cluster_renderer.VehicleMetricLabel
  renderer._draw_vehicle_metric_labels([
    label(_metric_vehicle("L2"), (line("L2 speed", 500.0, 40.0, 15),), (255, 255, 255)),
    label(_metric_vehicle(), (line("180 m", 500.0, -10.0, 24), line("90 km/h", 500.0, 20.0, 22)), (255, 255, 255)),
    label(_metric_vehicle("RF", primary=False), (line("RF speed", 800.0, 100.0, 15),), (255, 255, 255)),
  ])
  assert {text for text, *_ in draws} == {"180 m", "90 km/h", "RF speed"}
  assert {text: size for text, _, _, size in draws} == {"180 m": 24, "90 km/h": 22, "RF speed": 15}
  assert all(y - size * 0.5 >= 4.0 for _, _, y, size in draws)
  assert all(y + size * 0.5 <= renderer.height - 4.0 for _, _, y, size in draws)


def test_camera_overlay_reserves_large_lead_metrics_after_drawing_vehicle_frames(metric_renderer, monkeypatch):
  renderer, labels = metric_renderer
  monkeypatch.setattr(cluster_renderer.rl, "begin_scissor_mode", lambda *_args: None)
  monkeypatch.setattr(cluster_renderer.rl, "end_scissor_mode", lambda: None)
  scene = SimpleNamespace(
    highlight_lanes=(), road_edges=(), lane_markings=(), planned_path=(), radar_points=(), scene_shift_x_m=0.0,
    vehicles=(_metric_vehicle(), _metric_vehicle("RF", primary=False, speed=60.0)),
  )
  projection = SimpleNamespace(dest=cluster_renderer.rl.Rectangle(0.0, 0.0, 1124.0, 480.0))
  renderer._draw_camera_projected_overlay(scene, _cluster_state(), projection)
  assert labels == [("180 m 90 km/h", 24)]


def test_scene_cache_key_covers_every_cluster_scene_state_access() -> None:
  tree = ast.parse(Path(cluster_scene.__file__).read_text(encoding="utf-8"))
  accessed_fields = {
    node.attr
    for node in ast.walk(tree)
    if isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name) and node.value.id == "state"
  }

  assert accessed_fields == set(SCENE_STATE_FIELDS)


def test_renderer_reuses_scene_when_only_hud_state_changes(monkeypatch) -> None:
  renderer = object.__new__(ClusterUiRenderer)
  renderer._scene_cache_key = None
  renderer._scene_cache = None
  renderer.profile_enabled = False
  scenes = []

  def build_scene(*_args, **_kwargs):
    scene = SimpleNamespace(sequence=len(scenes))
    scenes.append(scene)
    return scene

  monkeypatch.setattr(cluster_renderer, "build_cluster_scene", build_scene)
  state = _cluster_state()
  first = renderer._scene_for_state(state, True, LIGHT_CLUSTER_THEME)
  hud_only = renderer._scene_for_state(
    replace(state, center_clock_text="12:34", ev_mode_valid=True, ev_mode_active=True, driving_mode=2),
    True,
    LIGHT_CLUSTER_THEME,
  )
  changed_world = renderer._scene_for_state(replace(state, steering=0.1), True, LIGHT_CLUSTER_THEME)

  assert cluster_scene_state_key(state) == cluster_scene_state_key(
    replace(state, center_clock_text="12:34", ev_mode_valid=True, ev_mode_active=True, driving_mode=2)
  )
  assert first is hud_only
  assert changed_world is not first
  assert len(scenes) == 2


@pytest.mark.parametrize(
  ("valid", "active", "expected_draws"),
  ((False, False, 0), (False, True, 0), (True, False, 0), (True, True, 1)),
)
def test_ev_mode_indicator_draws_green_only_when_valid_and_active(valid, active, expected_draws) -> None:
  renderer = object.__new__(ClusterUiRenderer)
  draws = []
  renderer._draw_text_with_stroke = lambda *args, **kwargs: draws.append((args, kwargs))

  renderer._draw_ev_mode_indicator(_cluster_state(ev_mode_valid=valid, ev_mode_active=active))

  assert len(draws) == expected_draws
  if draws:
    args, kwargs = draws[0]
    assert args[0] == "EV"
    assert args[1:4] == (
      cluster_renderer.SPEED_EV_CENTER_X,
      cluster_renderer.SPEED_EV_CENTER_Y,
      cluster_renderer.SPEED_EV_FONT_SIZE,
    )
    assert args[4] == GREEN
    assert kwargs == {"anchor": "center", "cache": True}


def test_ev_mode_indicator_fits_between_three_digit_speeds(monkeypatch) -> None:
  # Layout test: select the model indicator without consulting device Params.
  monkeypatch.setattr("openpilot.selfdrive.carrot.signal_display.display_requested", lambda: False)
  renderer = object.__new__(ClusterUiRenderer)
  renderer._current_theme = lambda: LIGHT_CLUSTER_THEME
  renderer._speed_bg_texture = None
  draws = []
  renderer._draw_text_with_stroke = lambda *args, **kwargs: draws.append((args, kwargs))

  state = _cluster_state(
    speed_kph=260.0,
    display_speed_kph=260.0,
    cruise_kph=260,
    cruise_display_state="engaged",
    ev_mode_valid=True,
    ev_mode_active=True,
  )
  renderer._draw_speed_block(state)

  speed = next(args for args, _ in draws if args[0] == "260" and args[1] == cluster_renderer.SPEED_VALUE_CENTER_X)
  cruise = next(args for args, _ in draws if args[0] == "260" and args[1] == cluster_renderer.CRUISE_SET_SPEED_CENTER_X)
  ev = next(args for args, _ in draws if args[0] == "EV")

  # Width ratios measured from the bundled cluster font. Include each 2D stroke
  # and preserve visible separation at the real three-digit domain maximum.
  speed_width = speed[3] * (138.89345 / 77.056)
  cruise_width = cruise[3] * (83.78001 / 46.4)
  ev_width = ev[3] * (30.4 / 24.0)
  speed_right = speed[1] + speed_width * 0.5 + speed[6]
  ev_left = ev[1] - ev_width * 0.5 - ev[6]
  ev_right = ev[1] + ev_width * 0.5 + ev[6]
  cruise_left = cruise[1] - cruise_width * 0.5 - cruise[6]

  assert ev[1:4] == (181.0, cluster_renderer.SPEED_VALUE_CENTER_Y, 28.0)
  assert ev_left - speed_right >= 3.0
  assert cruise_left - ev_right >= 3.0


@pytest.mark.parametrize(('active', 'external', 'expected'), (
  (False, '', None), (True, '', 'eGPU'), (False, 'jetSON', 'jetSON'),
  (False, 'MAC', 'MAC'), (False, 'Jetlink', 'Jetlink'), (True, 'jetSON', 'eGPU'),
))
def test_egpu_indicator_draws_only_while_active(monkeypatch, active, external, expected) -> None:
  renderer = object.__new__(ClusterUiRenderer)
  texts = []
  renderer._draw_text = lambda *args, **kwargs: texts.append((args, kwargs))
  monkeypatch.setattr(cluster_renderer.rl, "draw_rectangle_rounded", lambda *_args: None)
  monkeypatch.setattr(cluster_renderer.rl, "draw_rectangle_rounded_lines_ex", lambda *_args: None)

  renderer._draw_egpu_status(_cluster_state(egpu_active=active, external_compute_label=external))

  assert len(texts) == int(expected is not None)
  if texts:
    assert texts[0][0][0] == expected
    assert texts[0][0][4] == GREEN
    assert texts[0][1] == {"anchor": "center"}


@pytest.mark.parametrize(
  ("mode", "label", "color"),
  (
    (1, "연비", (0, 255, 0, 200)),
    (2, "안전", (255, 165, 0, 200)),
    (3, "일반", (255, 255, 255, 200)),
    (4, "고속", (255, 0, 0, 200)),
  ),
)
def test_driving_mode_indicator_matches_c3x_style(mode, label, color) -> None:
  renderer = object.__new__(ClusterUiRenderer)
  boxes = []
  texts = []
  renderer._rounded_rect = lambda *args, **kwargs: boxes.append((args, kwargs))
  renderer._draw_text_with_stroke = lambda *args, **kwargs: texts.append((args, kwargs))

  renderer._draw_driving_mode_indicator(_cluster_state(driving_mode=mode))

  assert boxes == []
  assert texts == [((
    label,
    cluster_renderer.SPEED_DRIVING_MODE_CENTER_X,
    cluster_renderer.SPEED_DRIVING_MODE_CENTER_Y,
    cluster_renderer.SPEED_DRIVING_MODE_FONT_SIZE,
    color,
    (5, 9, 12),
    2,
  ), {"anchor": "center", "cache": True})]


@pytest.mark.parametrize("color", [(180, 180, 180, 230), (0, 255, 0, 230)])
def test_usb_carrot_replaces_only_the_driving_mode_text(color):
  renderer = object.__new__(ClusterUiRenderer)
  draws = []
  renderer._draw_text_with_stroke = lambda *args, **kwargs: draws.append(args)
  renderer._draw_driving_mode_indicator(_cluster_state(driving_mode=2, carrot_cruise_color=color))
  assert len(draws) == 1
  assert draws[0][:5] == ("Carrot", cluster_renderer.SPEED_DRIVING_MODE_CENTER_X,
                          cluster_renderer.SPEED_DRIVING_MODE_CENTER_Y, 22.0, color)


@pytest.mark.parametrize("mode", (None, 0, 5))
def test_driving_mode_indicator_hides_unknown_values(mode) -> None:
  renderer = object.__new__(ClusterUiRenderer)
  draws = []
  renderer._rounded_rect = lambda *args, **kwargs: draws.append((args, kwargs))
  renderer._draw_text_with_stroke = lambda *args, **kwargs: draws.append((args, kwargs))

  renderer._draw_driving_mode_indicator(_cluster_state(driving_mode=mode))

  assert draws == []


@pytest.mark.parametrize("traffic_state", (1, 2))
def test_traffic_states_share_the_slot_beside_driving_mode(monkeypatch, traffic_state) -> None:
  monkeypatch.setattr("openpilot.selfdrive.carrot.signal_display.display_requested", lambda: False)
  renderer = object.__new__(ClusterUiRenderer)
  renderer._traffic_red_texture = SimpleNamespace(width=56, height=56)
  renderer._traffic_green_texture = SimpleNamespace(width=56, height=56)
  draws = []
  monkeypatch.setattr(cluster_renderer.rl, "draw_texture_pro", lambda *args: draws.append(args))

  renderer._draw_model_traffic_state(traffic_state)

  assert len(draws) == 1
  destination = draws[0][2]
  assert destination.x == pytest.approx(
    cluster_renderer.SPEED_MODEL_TRAFFIC_CENTER_X - cluster_renderer.SPEED_MODEL_TRAFFIC_ICON_SIZE * 0.5
  )
  assert destination.y == pytest.approx(
    cluster_renderer.SPEED_MODEL_TRAFFIC_CENTER_Y - cluster_renderer.SPEED_MODEL_TRAFFIC_ICON_SIZE * 0.5
  )
  assert destination.width == pytest.approx(cluster_renderer.SPEED_MODEL_TRAFFIC_ICON_SIZE)
  assert destination.height == pytest.approx(cluster_renderer.SPEED_MODEL_TRAFFIC_ICON_SIZE)
  traffic_right = destination.x + destination.width
  assert cluster_renderer.SPEED_DRIVING_MODE_CENTER_X - traffic_right == pytest.approx(
    cluster_renderer.SPEED_DRIVING_MODE_BASE_CENTER_OFFSET_X
  )


def test_top_status_icons_keep_outer_and_inter_icon_margins() -> None:
  lfa_lane_left = (
    cluster_renderer.LFA_STATUS_CENTER_X
    - cluster_renderer.LFA_STATUS_ICON_SIZE * cluster_renderer.LFA_LANE_ICON_WIDTH_SCALE * 0.5
  )
  lfa_lane_right = (
    cluster_renderer.LFA_STATUS_CENTER_X
    + cluster_renderer.LFA_STATUS_ICON_SIZE * cluster_renderer.LFA_LANE_ICON_WIDTH_SCALE * 0.5
  )
  wifi_left = cluster_renderer.WIFI_STATUS_CENTER_X - cluster_renderer.WIFI_STATUS_ICON_SIZE * 0.5
  wifi_right = cluster_renderer.WIFI_STATUS_CENTER_X + cluster_renderer.WIFI_STATUS_ICON_SIZE * 0.5

  assert lfa_lane_left >= 12.0
  assert wifi_left - lfa_lane_right >= 6.0
  assert cluster_renderer.TOP_CLOCK_CENTER_X - wifi_right >= 100.0


def test_speed_gear_badge_has_transparent_interior() -> None:
  renderer = object.__new__(ClusterUiRenderer)
  boxes = []
  renderer._current_theme = lambda: LIGHT_CLUSTER_THEME
  renderer._rounded_rect = lambda *args, **kwargs: boxes.append((args, kwargs))
  renderer._draw_text_with_stroke = lambda *_args, **_kwargs: None

  renderer._draw_speed_gear_badge(_cluster_state(gear_text="D", camera_view_mode=2))

  assert len(boxes) == 1
  assert boxes[0][0][5] == (0, 0, 0, 0)


def test_speed_block_draws_driving_mode_before_traffic_state() -> None:
  renderer = object.__new__(ClusterUiRenderer)
  renderer._current_theme = lambda: LIGHT_CLUSTER_THEME
  renderer._speed_bg_texture = None
  renderer._draw_text_with_stroke = lambda *_args, **_kwargs: None
  renderer._draw_cruise_gap_badge = lambda *_args, **_kwargs: None
  renderer._draw_speed_gear_badge = lambda *_args, **_kwargs: None
  renderer._draw_ev_mode_indicator = lambda *_args, **_kwargs: None
  renderer._draw_tpms_status = lambda *_args, **_kwargs: None
  order = []
  renderer._draw_driving_mode_indicator = lambda *_args, **_kwargs: order.append("driving_mode")
  renderer._draw_model_traffic_state = lambda *_args, **_kwargs: order.append("traffic")

  renderer._draw_speed_block(_cluster_state(driving_mode=2, traffic_state=2))

  assert order == ["driving_mode", "traffic"]


def test_full_navi_does_not_draw_speed_mode_indicators() -> None:
  renderer = object.__new__(ClusterUiRenderer)
  renderer._current_theme = lambda: SimpleNamespace(text=(1, 2, 3), muted=(4, 5, 6))
  renderer._draw_navi_media = lambda *_args, **_kwargs: False
  renderer._draw_text = lambda *_args, **_kwargs: None
  draws = []
  renderer._draw_ev_mode_indicator = lambda *args, **kwargs: draws.append((args, kwargs))
  renderer._draw_driving_mode_indicator = lambda *args, **kwargs: draws.append((args, kwargs))

  state = _cluster_state(ev_mode_valid=True, ev_mode_active=True, driving_mode=2)
  renderer._draw_navi_left_band(state, None, {})

  assert draws == []


def test_longitudinal_render_distance_is_halved_without_changing_lateral_data() -> None:
  vehicle = DetectedVehicle(
    "L1",
    longitudinal_m=40.0,
    lateral_m=2.25,
    source="radarState",
    primary=True,
  )

  state = _cluster_state(detected_vehicles=(vehicle,))
  assert vehicle.lateral_m == 2.25
  assert render_scene_forward_m(vehicle.longitudinal_m, state) == pytest.approx(EGO_FORWARD_M + 20.0)
  assert render_scene_forward_m(-20.0, state) == pytest.approx(EGO_FORWARD_M - 10.0)
  assert detected_vehicle_scene_forward_m(vehicle, state) == pytest.approx(
    EGO_FORWARD_M + 20.0 + VEHICLE_LENGTH_M * 0.5
  )
  scene = build_cluster_scene(state)
  detected_box = next(box for box in scene.vehicles if box.label == "L1")
  assert detected_box.center.x == pytest.approx(2.25)
  assert detected_box.center.y == pytest.approx(EGO_FORWARD_M + 20.0 + VEHICLE_LENGTH_M * 0.5)
  assert detected_box.longitudinal_m == 40.0


@pytest.mark.parametrize("camera_view_mode", (
  CLUSTER_CAMERA_VIEW_MODE_ROAD_CAMERA,
  CLUSTER_CAMERA_VIEW_MODE_WIDE_CAMERA,
  CLUSTER_CAMERA_VIEW_MODE_AUTO_CAMERA,
))
def test_camera_background_modes_keep_longitudinal_render_distance_one_to_one(camera_view_mode) -> None:
  vehicle = DetectedVehicle(
    "L1",
    longitudinal_m=40.0,
    lateral_m=2.25,
    source="radarState",
    primary=True,
  )
  state = _cluster_state(
    camera_view_mode=camera_view_mode,
    detected_vehicles=(vehicle,),
  )

  assert render_scene_forward_m(vehicle.longitudinal_m, state) == pytest.approx(EGO_FORWARD_M + 40.0)
  assert render_scene_forward_m(-20.0, state) == pytest.approx(EGO_FORWARD_M - 20.0)
  scene = build_cluster_scene(state)
  detected_box = next(box for box in scene.vehicles if box.label == "L1")
  assert detected_box.center.x == pytest.approx(2.25)
  assert detected_box.center.y == pytest.approx(EGO_FORWARD_M + 40.0 + VEHICLE_LENGTH_M * 0.5)
  assert detected_box.longitudinal_m == 40.0


def test_wide_camera_projection_uses_ecam_calibration_and_speed_zoom() -> None:
  renderer = object.__new__(ClusterUiRenderer)
  renderer.width = cluster_renderer.DESIGN_WIDTH
  renderer.height = cluster_renderer.DESIGN_HEIGHT
  renderer.panel_layout = CLUSTER_PANEL_LAYOUT_DRIVING_RIGHT
  renderer.camera_overlay_pitch_offset_deg = 0.0
  state = _cluster_state(
    speed_kph=0.0,
    camera_view_mode=CLUSTER_CAMERA_VIEW_MODE_WIDE_CAMERA,
    camera_device_type="tici",
    camera_sensor="ar0231",
    camera_calibration_euler=(0.0, 0.0, 0.0),
    wide_camera_from_device_euler=(0.0, 0.02, 0.0),
  )

  renderer._camera_overlay_wide = False
  narrow = renderer._camera_overlay_projection(state)
  renderer._camera_overlay_wide = True
  wide_low_speed = renderer._camera_overlay_projection(state)
  wide_high_speed = renderer._camera_overlay_projection(replace(state, speed_kph=54.0))

  assert narrow is not None and wide_low_speed is not None and wide_high_speed is not None
  assert not narrow.wide_camera
  assert wide_low_speed.wide_camera
  assert narrow.focal_length == pytest.approx(2648.0)
  assert wide_low_speed.focal_length == pytest.approx(567.0)
  assert wide_low_speed.view_from_road != narrow.view_from_road
  assert wide_high_speed.zoom == pytest.approx(wide_low_speed.zoom * 1.55)


def test_route_overlay_declares_the_camera_projection_stream() -> None:
  renderer = object.__new__(ClusterUiRenderer)
  state = _cluster_state(
    camera_view_mode=CLUSTER_CAMERA_VIEW_MODE_WIDE_CAMERA,
    route_overlay=RouteOverlay(video_rgba=b"frame", camera_stream="wide"),
  )

  assert renderer._select_camera_overlay_stream(state)


def test_model_road_geometry_matches_vehicle_longitudinal_scale() -> None:
  raw_forward_points = (0.0, 20.0, 40.0)
  left_lane = tuple(ModelPathPoint(forward_m, -1.8) for forward_m in raw_forward_points)
  right_lane = tuple(ModelPathPoint(forward_m, 1.8) for forward_m in raw_forward_points)
  path = tuple(ModelPathPoint(forward_m, 0.0) for forward_m in raw_forward_points)
  left_edge = tuple(ModelPathPoint(forward_m, -3.6) for forward_m in raw_forward_points)
  vehicle = DetectedVehicle("V", 40.0, 0.0, source="modelV2", probability=0.9)
  for camera_view_mode, expected_relative_forward_m in (
    (0, 20.0),
    (CLUSTER_CAMERA_VIEW_MODE_ROAD_CAMERA, 40.0),
  ):
    state = _cluster_state(
      camera_view_mode=camera_view_mode,
      lanes=(
        LaneMarking(-0.5, model_points=left_lane),
        LaneMarking(0.5, model_points=right_lane),
      ),
      highlight_lane="left",
      highlight_lane_offset=0.0,
      model_path=path,
      left_road_edge_points=left_edge,
      left_road_edge_confidence=1.0,
      detected_vehicles=(vehicle,),
    )

    scene = build_cluster_scene(state)
    expected_forward_m = EGO_FORWARD_M + expected_relative_forward_m
    vehicle_box = next(box for box in scene.vehicles if box.label == "V")

    assert vehicle_box.center.y == pytest.approx(expected_forward_m)
    assert _max_scene_forward_m(scene.lane_markings) == pytest.approx(expected_forward_m)
    assert _max_scene_forward_m(scene.highlight_lanes) == pytest.approx(expected_forward_m)
    assert _max_scene_forward_m(scene.road_edges) == pytest.approx(expected_forward_m)
    unblocked_scene = build_cluster_scene(replace(state, detected_vehicles=()))
    assert _max_scene_forward_m(unblocked_scene.planned_path) == pytest.approx(expected_forward_m)


def test_corner_radar_does_not_duplicate_points_covered_by_vehicle_boxes() -> None:
  points = (
    RadarPoint("C1", 12.0, -2.0, "cornerRadar", relative_speed_mps=-1.0),
    RadarPoint("C2", 18.0, 0.5, "cornerRadar", relative_speed_mps=-1.0),
    RadarPoint("C3", 26.0, 2.0, "cornerRadar", relative_speed_mps=-1.0),
  )
  state = _cluster_state(
    detected_vehicles=(
      DetectedVehicle("V", 18.0, 0.5, source="modelV2", probability=0.9),
    ),
    radar_points=points,
  )

  scene = build_cluster_scene(state)

  assert {vehicle.label for vehicle in scene.vehicles if vehicle.source == "cornerRadar"} == {"C1", "C2", "C3"}
  assert scene.radar_points == ()


@pytest.mark.parametrize("lead_label", ("L1", "L2"))
def test_road_camera_hides_own_lane_corner_radar_when_front_lead_is_detected(lead_label) -> None:
  points = (
    RadarPoint("CENTER_EXPLICIT", 12.0, 0.2, "cornerRadar", in_my_lane=1),
    RadarPoint("CENTER_PATH", 30.0, 1.2, "cornerRadar"),
    RadarPoint("ADJACENT", 20.0, 2.4, "cornerRadar", in_my_lane=0),
  )
  state = _cluster_state(
    camera_view_mode=CLUSTER_CAMERA_VIEW_MODE_ROAD_CAMERA,
    model_path=(ModelPathPoint(0.0, 0.0), ModelPathPoint(40.0, 1.2)),
    detected_vehicles=(DetectedVehicle(lead_label, 45.0, 0.0, source="radarState", primary=True),),
    radar_points=points,
  )

  scene = build_cluster_scene(state)
  labels = {vehicle.label for vehicle in scene.vehicles}

  assert lead_label in labels
  assert "ADJACENT" in labels
  assert "CENTER_EXPLICIT" not in labels
  assert "CENTER_PATH" not in labels
  assert {marker.label for marker in scene.radar_points}.isdisjoint({"CENTER_EXPLICIT", "CENTER_PATH"})


def test_non_camera_view_keeps_own_lane_corner_radar_with_front_lead() -> None:
  point = RadarPoint("CENTER", 12.0, 0.2, "cornerRadar", in_my_lane=1)
  state = _cluster_state(
    detected_vehicles=(DetectedVehicle("L1", 45.0, 0.0, source="radarState", primary=True),),
    radar_points=(point,),
  )

  scene = build_cluster_scene(state)

  assert any(vehicle.label == "CENTER" for vehicle in scene.vehicles)


def test_road_camera_keeps_own_lane_corner_radar_without_front_lead() -> None:
  point = RadarPoint("CENTER", 12.0, 0.2, "cornerRadar", in_my_lane=1)
  state = _cluster_state(
    camera_view_mode=CLUSTER_CAMERA_VIEW_MODE_ROAD_CAMERA,
    detected_vehicles=(DetectedVehicle("M1", 45.0, 0.0, source="modelV2.leadsV3", primary=True),),
    radar_points=(point,),
  )

  scene = build_cluster_scene(state)

  assert any(vehicle.label == "CENTER" for vehicle in scene.vehicles)


def test_many_corner_radar_points_are_bounded_and_not_drawn_twice() -> None:
  points = tuple(
    RadarPoint(
      f"C{index}",
      5.0 + (index % 50) * 2.4,
      ((index % 13) - 6) * 0.55,
      "cornerRadar",
      relative_speed_mps=-1.5 + (index % 5) * 0.2,
      lateral_speed_mps=((index % 7) - 3) * 0.35,
      valid=1,
      valid_count=40,
      in_my_lane=1 if index % 4 == 0 else 0,
      motion_consistent=True,
    )
    for index in range(128)
  )

  scene = build_cluster_scene(_cluster_state(radar_points=points))
  radar_vehicles = tuple(vehicle for vehicle in scene.vehicles if vehicle.source == "cornerRadar")
  vehicle_labels = {vehicle.label for vehicle in radar_vehicles}
  marker_labels = {marker.label for marker in scene.radar_points}

  assert len(radar_vehicles) <= cluster_scene.RADAR_VEHICLE_DISPLAY_LIMIT
  assert len(scene.radar_points) <= cluster_scene.RADAR_MARKER_DISPLAY_LIMIT
  assert vehicle_labels.isdisjoint(marker_labels)


def test_corner_radar_detail_mode_still_obeys_display_budget() -> None:
  points = tuple(
    RadarPoint(f"D{index}", 4.0 + index, (index % 9 - 4) * 0.7, "cornerRadar")
    for index in range(80)
  )

  displayed = cluster_scene.corner_radar_points_for_cluster_display(
    points,
    _cluster_state(radar_points=points, radar_display_mode=1),
    3.6,
  )

  assert len(displayed) == cluster_scene.CORNER_RADAR_DISPLAY_POINT_LIMIT
  assert len({point.label for point in displayed}) == len(displayed)


def test_corner_warning_is_per_side_and_does_not_replace_bsd():
  state = _cluster_state(left_blindspot=True, corner_blocked=(True, True))
  bsd = cluster_scene.bsd_lane_marking_offsets(state)
  corner = cluster_scene._blocked_offsets(state, *state.corner_blocked)
  assert cluster_scene.lane_marking_color_for_state(LaneMarking(-0.5), bsd, corner) == cluster_scene.RED
  assert cluster_scene.lane_marking_color_for_state(LaneMarking(0.5), bsd, corner) == (255, 134, 28)
  far = LaneMarking(1.5)
  assert cluster_scene.lane_marking_color_for_state(far, bsd, corner) == far.color
  assert "corner_blocked" in SCENE_STATE_FIELDS


def test_usb_drive_layout_needs_fonts_and_a_forward_gear():
  from modern_usb import renderer_for

  renderer = renderer_for(ClusterUiRenderer)()
  drive = _cluster_state(gear_text="D", onroad=True)
  assert not renderer._modern(drive)
  renderer._faces = {800: object(), 900: object()}
  assert renderer._modern(drive)
  for gear in ("P", "R", "N", None):
    assert not renderer._modern(replace(drive, gear_text=gear))
  assert not renderer._modern(replace(drive, onroad=False))


@pytest.mark.parametrize(("distance", "relative", "color"), [
  (24, 0, (247, 245, 242)), (11, 0, (247, 245, 242)), (10, 0, (245, 200, 76)),
  (6.5, 0, (245, 200, 76)), (6, 0, (242, 103, 119)), (30, -5, (247, 245, 242)),
  (30, -10, (245, 200, 76)), (30, -11, (242, 103, 119)), (30, None, (245, 200, 76)),
])
def test_usb_lead_colors_follow_c4_distance_and_closing_time(distance, relative, color):
  from modern_usb import lead_text_color

  vehicle = SimpleNamespace(longitudinal_m=distance, relative_speed_mps=relative, absolute_speed_kph=72.)
  assert lead_text_color(vehicle, 108.) == color


def test_usb_drive_path_has_only_the_c4_band_and_two_edges():
  state = _cluster_state(model_path=tuple(ModelPathPoint(i, 0.) for i in range(60)), lfa_active=True)
  body, left, right = build_cluster_scene(state, usb_drive=True).planned_path
  assert body.right[0].x - body.left[0].x == pytest.approx(2 * (.5 + 1.22 / 3.) * .98)
  assert all(a.x < 0 and b.x > 0 for a, b in zip(left.right, right.left, strict=True))
  assert cluster_scene_state_key(state) != cluster_scene_state_key(replace(state, lfa_active=False))


def test_usb_signal_disc_and_ring_share_center(monkeypatch):
  from modern_usb import renderer_for
  from openpilot.selfdrive.carrot import signal_display

  monkeypatch.setattr(signal_display, "display_requested", lambda: True)
  monkeypatch.setattr(signal_display, "signal_display_status", lambda: (1, False, True))
  centers = []
  for name in ("draw_ring", "draw_circle_v"):
    monkeypatch.setattr(cluster_renderer.rl, name, lambda c, *_: centers.append((c.x, c.y)))
  renderer_for(ClusterUiRenderer)()._draw_signal_lamp(2)
  assert len(centers) == 3 and len(set(centers)) == 1

def test_usb_lane_fill_follows_both_real_lines_and_yields_to_lane_changes():
  def line(x):
    return tuple(ModelPathPoint(i, x + i * .01) for i in range(60))

  left = LaneMarking(-.5, model_points=line(-1.8))
  right = LaneMarking(.5, model_points=line(1.8))
  state = _cluster_state(model_path=line(0.), lanes=(left, right), path_engaged=True, active_lane_line=True)
  scene = build_cluster_scene(state, usb_drive=True)
  band, = scene.planned_path
  assert band.right[0].x - band.left[0].x == pytest.approx(3.28)
  assert len(scene.highlight_lanes) == 2
  assert all(strip.color[:3] == (245, 138, 69) for strip in scene.highlight_lanes)
  stopped = build_cluster_scene(replace(state, brake_lights=True), usb_drive=True)
  assert all(strip.color[:3] == (240, 56, 78) for strip in stopped.highlight_lanes)
  assert stopped.lane_markings == scene.lane_markings
  for change in (dict(lanes=(left,)), dict(lanes=(left, replace(right, visible=False))),
                 dict(path_engaged=False), dict(active_lane_line=False), dict(left_signal=True),
                 dict(right_signal=True), dict(lane_change_phase="changing")):
    other = replace(state, **change)
    assert cluster_scene_state_key(other) != cluster_scene_state_key(state)
    plain = build_cluster_scene(other, usb_drive=True)
    assert len(plain.planned_path) == 3
    assert not plain.highlight_lanes
  assert build_cluster_scene(state).planned_path == build_cluster_scene(replace(state, active_lane_line=False)).planned_path


def test_usb_path_driving_override_and_slowdown_use_elapsed_time():
  import usb_path as path

  state = _cluster_state(path_engaged=True, path_slowdown_kph=0.)
  tint = path.PathTint()
  tint.update(state, 0.)
  assert tint.paint(.55, True) == (path.ON, .18)
  slower = replace(state, path_slowdown_kph=18.)
  tint.update(slower, .10)
  assert tint.red == 0.
  tint.update(slower, .15)
  assert tint.red > 0. and tint.paint(1., True)[0] != path.ON
  assert tint.paint(0., True)[0] == path.ON
  tint.update(state, .40)
  assert tint.lit
  tint.update(state, .46)
  assert not tint.lit
  held = replace(state, driver_override=True)
  tint.update(held, .56)
  assert tint.own == 1.
  tint.update(held, .66)
  assert tint.own < 1.
  tint.update(held, .96)
  assert tint.own == 0. and tint.paint(0., True)[0] == path.HELD
  tint.update(state, 1.21)
  assert tint.own == pytest.approx(1/3) and tint.sweep is not None
  tint.update(replace(slower, path_engaged=False), 3.)
  assert tint.own == 1. and tint.red == 0. and tint.paint(.55, False)[0] == path.OFF
  assert tint.sweep is None
  tint.update(replace(held, pedal_override=True), 3.05)
  assert tint.own < 1.


def test_usb_direction_uses_panel_edges_and_keeps_blindspot_priority(monkeypatch):
  import modern_usb as usb
  import usb_path

  renderer = usb.renderer_for(ClusterUiRenderer)()
  seen = []
  monkeypatch.setattr(usb_path, "side_light", lambda x, h, color, phase=None: seen.append((x, color, phase)))
  monkeypatch.setattr(usb, "time", SimpleNamespace(monotonic=lambda: 1.55))
  hazards = _cluster_state(left_signal=True, right_signal=True)
  renderer._draw_side_warnings(hazards)
  assert [x for x, _, _ in seen] == [0, usb.cr.NAVI_LIVE_PANEL_X]
  assert seen[0][1:] == seen[1][1:] == (usb_path.BLINK, pytest.approx(.5))
  seen.clear()
  renderer._draw_side_warnings(replace(hazards, right_blindspot=True, blindspot_confirmed=(False, True)))
  assert [color for _, color, _ in seen] == [usb_path.BLINK, usb.DANGER]
  seen.clear()
  monkeypatch.setattr(usb, "time", SimpleNamespace(monotonic=lambda: 1.9))
  renderer._draw_side_warnings(replace(hazards, left_blindspot=True))
  assert seen == [(0, usb.GOLD, None)]


@pytest.mark.parametrize("external, vehicle, active, nav, nav_color, kind, strength", [
  (True, True, 2, "NAVI", (244, 172, 54), "Wi-Fi", 4),
  (False, True, 1, "vNAVI", (255, 137, 213), "Wi-Fi", 0),
  (True, False, 2, "NAVI", (244, 172, 54), "5G", 3),
  (True, False, 2, "NAVI", (244, 172, 54), "LAN", 0),
  (False, False, 0, "NAVI", (126, 123, 118), "OFF", 0),
  (False, False, 0, "NAVI", (126, 123, 118), "?", 0),
])
def test_usb_link_colors(monkeypatch, external, vehicle, active, nav, nav_color, kind, strength):
  import modern_usb as usb

  renderer = usb.renderer_for(ClusterUiRenderer)()
  labels, dots = {}, []
  renderer._type = lambda text, x, y, size, color, **kwargs: labels.update({text: color})
  monkeypatch.setattr(usb, "rl_color", lambda color: color)
  monkeypatch.setattr(usb.rl, "draw_circle", lambda x, y, r, color: dots.append(color))
  renderer._draw_links(_cluster_state(gps_fix=bool(active), external_nav_active=external, vehicle_navi_available=vehicle,
                                      active_carrot=active, external_route_active=bool(active),
                                      network_type=kind, network_strength=strength))
  sky = (131, 214, 255) if active else usb.LINK_OFF
  mint = (101, 225, 204) if active else usb.LINK_OFF
  assert labels == {"GPS": sky, nav: nav_color, "ROUTE": mint,
                    "APM" if active == 1 else "APN": mint, kind: sky}
  assert dots == ([sky] * strength + [usb.LINK_OFF] * (5 - strength) if kind in ("Wi-Fi", "5G") else [])


@pytest.mark.parametrize("temp, color", [
  (74.9, (82, 242, 154)), (75, (199, 125, 255)), (89.9, (199, 125, 255)),
  (90, (222, 72, 64)), (float("nan"), (126, 123, 118)), (None, None),
])
def test_usb_cpu_temperature_colors(temp, color):
  import modern_usb as usb

  renderer = usb.renderer_for(ClusterUiRenderer)()
  renderer._usb_drive = True
  renderer._draw_lfa_status_icon = lambda *args: None
  renderer._draw_links = lambda state: None
  renderer._eye_sample = lambda: None
  renderer._draw_eyes = lambda sample: None
  labels = {}
  renderer._type = lambda text, x, y, size, color=usb.WHITE, **kwargs: labels.update({text.split()[0]: color})
  renderer._draw_drive_status(_cluster_state(cpu_temp_c=temp))
  assert labels.get("CPU") == color
  renderer._draw_drive_status(_cluster_state(cpu_temp_c=61, cpu_temp_current=False))
  assert labels["CPU"] == usb.LINK_OFF


@pytest.mark.parametrize("turn", range(1, 9))
def test_usb_turn_guide_fits_between_signal_and_tpms(monkeypatch, turn):
  import modern_usb as usb

  renderer = usb.renderer_for(ClusterUiRenderer)()
  points, labels = [], []
  renderer._type = lambda text, x, y, *args, **kwargs: labels.append((text, x, y))
  renderer._draw_navi_round_line = lambda a, b, *args: points.extend((a, b))
  monkeypatch.setattr(usb.rl, "draw_triangle", lambda a, b, c, color: points.extend((a, b, c)))
  monkeypatch.setattr(usb.rl, "draw_ring", lambda center, *args: points.append(center))
  renderer.is_metric = True
  renderer._draw_turn_guide(turn, 1400)
  assert labels[-1] == ("1.4 km", 1008, 288)
  assert all(950 < p.x < 1070 and 145 < p.y < 260 for p in points)
  if turn in (1, 2, 3, 4):
    assert (points[-3].x < 1008) == (turn in (1, 3))
  renderer.is_metric = False
  renderer._draw_turn_guide(turn, 30)
  assert labels[-1][0] == "98 ft"


@pytest.mark.parametrize("metric, target, label", [
  (True, 42.2, "42 m"), (True, 7.45, "7.5 m"), (False, 10, "33 ft"),
  (True, 0, None), (True, None, None), (True, -1, None), (True, float("nan"), None),
  (True, float("inf"), None), (True, 251, None),
])
def test_usb_gap_uses_planner_target_above_four_bars(metric, target, label):
  import modern_usb as usb

  renderer = usb.renderer_for(ClusterUiRenderer)()
  renderer.is_metric = metric
  labels, bars = [], []
  renderer._type = lambda text, x, y, size, color, **kwargs: labels.append((text, x, y, color))
  renderer._rounded_rect = lambda *args: bars.append(args)
  state = _cluster_state(cruise_display_state="engaged", cruise_gap=3, longitudinal_desired_distance_m=target)
  renderer._draw_cruise_gap(state)
  assert labels == ([(label, 322, 414, (255, 229, 92))] if label else [])
  assert len(bars) == 4 and all(bar[1] == 436 for bar in bars)
  assert [bar[-1] == usb.ENGAGED for bar in bars] == [True, True, True, False]
  labels.clear()
  bars.clear()
  renderer._draw_cruise_gap(replace(state, cruise_gap=None))
  assert not labels and not bars
  renderer._draw_cruise_gap(replace(state, cruise_display_state="off"))
  assert not labels and len(bars) == 4
