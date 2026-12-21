import ast
import importlib.util
import sys
import time as stdlib_time
import types
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace

import pytest


HUD_RENDERER_PATH = Path(__file__).parents[1] / "onroad" / "hud_renderer.py"


@pytest.fixture
def hud_module(monkeypatch):
  @dataclass(frozen=True)
  class Color:
    r: int
    g: int
    b: int
    a: int

  @dataclass
  class Rectangle:
    x: float
    y: float
    width: float
    height: float

  @dataclass
  class Vector2:
    x: float
    y: float

  raylib = types.ModuleType("pyray")
  raylib.Color = Color
  raylib.Rectangle = Rectangle
  raylib.Vector2 = Vector2
  raylib.WHITE = Color(255, 255, 255, 255)
  raylib.BLACK = Color(0, 0, 0, 255)
  raylib.BLANK = Color(0, 0, 0, 0)
  raylib.GREEN = Color(0, 255, 0, 255)
  raylib.YELLOW = Color(255, 255, 0, 255)
  for name in (
    "draw_line_ex",
    "draw_rectangle_gradient_v",
    "draw_rectangle_rounded",
    "draw_rectangle_rounded_lines_ex",
    "draw_text_ex",
    "draw_texture_pro",
  ):
    setattr(raylib, name, lambda *args, **kwargs: None)

  class FakeExpButton:
    def __init__(self, *args):
      self.is_pressed = False

    def render(self, rect):
      pass

  class Widget:
    def __init__(self):
      pass

  fake_ui_state = SimpleNamespace(
    params=None,
    sm=None,
    started_frame=0,
    status=0,
    is_metric=True,
    usbgpu_present=False,
    usbgpu_compiled=False,
    usbgpu_compile_pending=False,
    usbgpu_loading=False,
    usbgpu_active=False,
    usbgpu_startup_failed=False,
  )
  gui_app = SimpleNamespace(
    font=lambda weight: ("font", weight),
    texture=lambda path: ("texture", path),
  )

  stubs = {
    "pyray": raylib,
    "openpilot.common.constants": SimpleNamespace(
      CV=SimpleNamespace(MS_TO_KPH=3.6, MS_TO_MPH=2.2369362920544),
    ),
    "openpilot.selfdrive.ui.onroad.exp_button": SimpleNamespace(ExpButton=FakeExpButton),
    "openpilot.system.hardware.usbgpu": SimpleNamespace(
      usbgpu_badge_state=lambda compiled, loading, active, failed, compile_pending=False: (
        "error" if failed else "loading" if loading else "compile_pending" if compile_pending
        else "active" if active else "ready" if compiled else "not_compiled"
      ),
    ),
    "openpilot.selfdrive.ui.ui_state": SimpleNamespace(
      ui_state=fake_ui_state,
      UIStatus=SimpleNamespace(ENGAGED=1, DISENGAGED=2, OVERRIDE=3),
    ),
    "openpilot.system.ui.lib.application": SimpleNamespace(
      gui_app=gui_app,
      FontWeight=SimpleNamespace(SEMI_BOLD=1, BOLD=2, MEDIUM=3, DISPLAY=4),
    ),
    "openpilot.system.ui.lib.multilang": SimpleNamespace(tr=lambda text: text),
    "openpilot.system.ui.lib.text_measure": SimpleNamespace(
      measure_text_cached=lambda font, text, size: Vector2(len(text) * size, size),
    ),
    "openpilot.system.ui.lib.text_draw": SimpleNamespace(draw_text_ui_style=lambda *args, **kwargs: None),
    "openpilot.system.ui.widgets": SimpleNamespace(Widget=Widget),
  }
  for name, stub in stubs.items():
    monkeypatch.setitem(sys.modules, name, stub)

  module_name = f"_test_carrot_hud_renderer_{id(fake_ui_state)}"
  spec = importlib.util.spec_from_file_location(module_name, HUD_RENDERER_PATH)
  assert spec is not None and spec.loader is not None
  module = importlib.util.module_from_spec(spec)
  monkeypatch.setitem(sys.modules, module_name, module)
  spec.loader.exec_module(module)
  return module, fake_ui_state


class FakeParams:
  def __init__(self, values, failures=None):
    self.values = values
    self.failures = dict(failures or {})
    self.calls = []

  def get_int(self, key):
    self.calls.append(key)
    if self.failures.get(key, 0) > 0:
      self.failures[key] -= 1
      raise RuntimeError(f"failed to read {key}")
    return self.values[key]


def make_param_renderer(module, *, next_refresh=0.0):
  renderer = object.__new__(module.HudRenderer)
  renderer._hud_params_next_refresh_time = next_refresh
  renderer._show_device_state = 91
  renderer._show_date_time = 92
  renderer._show_tpms = 93
  renderer._show_plot_mode = 94
  renderer._longitudinal_personality = 95
  return renderer


def test_direct_hud_param_reads_are_isolated_to_refresh():
  tree = ast.parse(HUD_RENDERER_PATH.read_text(encoding="utf-8"))
  reads = []

  for function in (node for node in ast.walk(tree) if isinstance(node, ast.FunctionDef)):
    for call in (node for node in ast.walk(function) if isinstance(node, ast.Call)):
      func = call.func
      if (
        isinstance(func, ast.Attribute)
        and func.attr == "get_int"
        and isinstance(func.value, ast.Attribute)
        and func.value.attr == "params"
        and isinstance(func.value.value, ast.Name)
        and func.value.value.id == "ui_state"
      ):
        assert len(call.args) == 1 and isinstance(call.args[0], ast.Constant)
        reads.append((function.name, call.args[0].value))

  assert reads == [
    ("_refresh_hud_params", "ShowDeviceState"),
    ("_refresh_hud_params", "ShowDateTime"),
    ("_refresh_hud_params", "ShowTpms"),
    ("_refresh_hud_params", "ShowPlotMode"),
    ("_refresh_hud_params", "LongitudinalPersonality"),
  ]


def test_hud_renderer_has_no_subsection_profiling():
  tree = ast.parse(HUD_RENDERER_PATH.read_text(encoding="utf-8"))

  assert not any(
    isinstance(node, ast.ClassDef) and node.name == "HudRenderTimings"
    for node in ast.walk(tree)
  )
  assert not any(
    isinstance(node, ast.Call)
    and isinstance(node.func, ast.Attribute)
    and node.func.attr == "monotonic_ns"
    for node in ast.walk(tree)
  )


def test_big_ui_carrot_text_color_and_fallback(hud_module, monkeypatch):
  from openpilot.selfdrive.car.parallax_auto import OFF, READY, REQUESTS

  module, ui = hud_module
  renderer = object.__new__(module.HudRenderer)
  renderer._debug_speed_panel = False
  renderer._font_display = None
  renderer._draw_round_box = lambda *args, **kwargs: None
  renderer._gps_has_fix = lambda: False
  renderer._get_cruise_gap = renderer._get_active_carrot = renderer._get_nav_path_vertex_count = lambda: 0
  renderer._get_gear_text = lambda: "D"
  texts = []
  monkeypatch.setattr(module, "draw_text_ui_style", lambda text, x, y, size, color, **kw: texts.append((text, color)))

  class SM(dict):
    pass

  cs = SimpleNamespace(parallaxAutoState=READY, carrotCruise=0, softHoldActive=False, brakeHoldActive=False)
  actuators = SimpleNamespace(parallaxActive=True)
  sm = ui.sm = SM(carState=cs, carControl=SimpleNamespace(actuators=actuators), longitudinalPlan=SimpleNamespace(myDrivingMode=1))
  sm.valid = dict.fromkeys(sm, True)
  sm.alive = sm.valid.copy()

  def label():
    texts.clear()
    renderer._draw_carrot_lower_status(100, 100)
    return texts[0]

  gray = ("Carrot", module.rl.Color(180, 180, 180, 230))
  green = ("Carrot", module.rl.Color(0, 255, 0, 230))
  assert label() == gray
  for section in REQUESTS:
    cs.parallaxAutoState = section
    actuators.parallaxActive = False
    assert label() == gray
    actuators.parallaxActive = True
    assert label() == green
    for flags in (sm.alive, sm.valid):
      flags["carControl"] = False
      assert label() == gray
      flags["carControl"] = True
      flags["carState"] = False
      assert label()[0] == "eco"
      flags["carState"] = True
  cs.carrotCruise = 1
  cs.parallaxAutoState = OFF
  assert label()[0] == "eco"
  cs.parallaxAutoState = 0
  assert label() == green
  for hold in ("softHoldActive", "brakeHoldActive"):
    setattr(cs, hold, True)
    assert label()[0] == "eco"
    setattr(cs, hold, False)
  cs.carrotCruise = 0
  assert label() == ("eco", module.rl.WHITE)


def test_initial_cruise_gap_preserves_legacy_fallback(hud_module):
  module, _ = hud_module

  renderer = module.HudRenderer()

  assert renderer._longitudinal_personality == 7
  assert renderer._get_cruise_gap() == 8


def test_hud_params_are_refreshed_once_per_interval(hud_module):
  module, fake_ui_state = hud_module
  params = FakeParams({
    "ShowDeviceState": 1,
    "ShowDateTime": 2,
    "ShowTpms": 3,
    "ShowPlotMode": 4,
    "LongitudinalPersonality": 4,
  })
  fake_ui_state.params = params
  renderer = make_param_renderer(module)

  renderer._refresh_hud_params(0.0)
  assert (
    renderer._show_device_state,
    renderer._show_date_time,
    renderer._show_tpms,
    renderer._show_plot_mode,
    renderer._longitudinal_personality,
  ) == (1, 2, 3, 4, 4)
  assert renderer._hud_params_next_refresh_time == 1.0
  assert params.calls == [
    "ShowDeviceState",
    "ShowDateTime",
    "ShowTpms",
    "ShowPlotMode",
    "LongitudinalPersonality",
  ]

  renderer._refresh_hud_params(0.999)
  assert len(params.calls) == 5

  renderer._refresh_hud_params(1.0)
  assert len(params.calls) == 10
  assert renderer._hud_params_next_refresh_time == 2.0


def test_show_param_failure_keeps_complete_snapshot_and_retries(hud_module):
  module, fake_ui_state = hud_module
  params = FakeParams({
    "ShowDeviceState": 1,
    "ShowDateTime": 2,
    "ShowTpms": 3,
    "ShowPlotMode": 4,
    "LongitudinalPersonality": 4,
  }, failures={"ShowDateTime": 1})
  fake_ui_state.params = params
  renderer = make_param_renderer(module)

  renderer._refresh_hud_params(0.0)

  assert (
    renderer._show_device_state,
    renderer._show_date_time,
    renderer._show_tpms,
    renderer._show_plot_mode,
    renderer._longitudinal_personality,
  ) == (91, 92, 93, 94, 95)
  assert renderer._hud_params_next_refresh_time == 0.0
  assert params.calls == ["ShowDeviceState", "ShowDateTime"]

  renderer._refresh_hud_params(0.1)
  assert (
    renderer._show_device_state,
    renderer._show_date_time,
    renderer._show_tpms,
    renderer._show_plot_mode,
    renderer._longitudinal_personality,
  ) == (1, 2, 3, 4, 4)
  assert renderer._hud_params_next_refresh_time == pytest.approx(1.1)


def test_personality_failure_uses_gap_eight_and_retries_next_frame(hud_module):
  module, fake_ui_state = hud_module
  params = FakeParams({
    "ShowDeviceState": 1,
    "ShowDateTime": 2,
    "ShowTpms": 3,
    "ShowPlotMode": 4,
    "LongitudinalPersonality": 4,
  }, failures={"LongitudinalPersonality": 1})
  fake_ui_state.params = params
  renderer = make_param_renderer(module)

  renderer._refresh_hud_params(0.0)

  assert (renderer._show_device_state, renderer._show_date_time, renderer._show_tpms, renderer._show_plot_mode) == (1, 2, 3, 4)
  assert renderer._get_cruise_gap() == 8
  assert renderer._hud_params_next_refresh_time == 0.0

  renderer._refresh_hud_params(0.1)
  assert renderer._get_cruise_gap() == 5
  assert renderer._hud_params_next_refresh_time == pytest.approx(1.1)
  assert params.calls.count("LongitudinalPersonality") == 2


def test_speed_limit_snapshot_reads_submaster_once(hud_module):
  module, fake_ui_state = hud_module
  carrot_man = SimpleNamespace(xSpdLimit="80", xSignType=2.0, nRoadLimitSpeed=90)

  class CountingSubMaster:
    def __init__(self):
      self.calls = 0

    def __getitem__(self, key):
      assert key == "carrotMan"
      self.calls += 1
      if self.calls > 1:
        raise AssertionError("carrotMan was read more than once")
      return carrot_man

  fake_ui_state.sm = CountingSubMaster()
  renderer = object.__new__(module.HudRenderer)

  assert renderer._get_speed_limit_info() == (80, 2, 90)
  assert fake_ui_state.sm.calls == 1


def test_speed_panel_reuses_one_snapshot(hud_module, monkeypatch):
  module, _ = hud_module
  renderer = object.__new__(module.HudRenderer)
  renderer._blink_timer = 15
  renderer._disp_timer = 63
  speed_limit_info = (80, 2, 90)
  snapshots = []
  calls = []

  monkeypatch.setattr(renderer, "_get_speed_limit_info", lambda: calls.append("snapshot") or speed_limit_info)
  monkeypatch.setattr(renderer, "_draw_carrot_main_background", lambda bx, by, info: (calls.append("background"), snapshots.append(info)))
  monkeypatch.setattr(renderer, "_draw_carrot_traffic_light", lambda bx, by: calls.append("traffic"))
  monkeypatch.setattr(renderer, "_draw_carrot_speed_panel", lambda bx, by: calls.append("speed"))
  monkeypatch.setattr(renderer, "_draw_carrot_lower_status", lambda bx, by: calls.append("status"))
  monkeypatch.setattr(renderer, "_draw_carrot_speed_limit_box", lambda bx, by, info: (calls.append("limit"), snapshots.append(info)))
  monkeypatch.setattr(renderer, "_draw_carrot_device_state", lambda bx, by: calls.append("device"))
  monkeypatch.setattr(renderer, "_draw_turn_info_hud", lambda rect: calls.append("navigation"))

  renderer._draw_set_speed_carrot(module.rl.Rectangle(10, 20, 1000, 600))

  assert calls == ["snapshot", "background", "traffic", "speed", "status", "limit", "device", "navigation"]
  assert snapshots[0] is speed_limit_info
  assert snapshots[1] is speed_limit_info
  # Painting must not advance animation time; a reused layer skips this method.
  assert renderer._blink_timer == 15
  assert renderer._disp_timer == 63


def test_device_info_updates_only_on_first_frame_or_new_service_frame(hud_module, monkeypatch):
  module, fake_ui_state = hud_module
  renderer = object.__new__(module.HudRenderer)
  renderer._display_clock = SimpleNamespace(tick=lambda: 1.0)
  renderer._blink_phase = 0.0
  renderer._device_info_loaded = False
  renderer._device_info_recv_frames = (-1, -1)
  renderer.is_cruise_set = True
  renderer.set_speed = 10
  renderer.speed = 20
  fake_ui_state.started_frame = 2
  fake_ui_state.sm = SimpleNamespace(
    recv_frame={"carState": 1, "deviceState": 10, "peripheralState": 20},
  )
  refreshes = []

  def update_device_info():
    refreshes.append(True)
    renderer._device_info_loaded = True

  monkeypatch.setattr(renderer, "_update_device_info", update_device_info)

  renderer._update_state()
  assert len(refreshes) == 1

  renderer._update_state()
  assert len(refreshes) == 1

  fake_ui_state.sm.recv_frame["deviceState"] = 11
  renderer._update_state()
  assert len(refreshes) == 2

  fake_ui_state.sm.recv_frame["peripheralState"] = 21
  renderer._update_state()
  assert len(refreshes) == 3


def test_device_display_cache_follows_service_receive_frames(hud_module):
  module, fake_ui_state = hud_module
  renderer = object.__new__(module.HudRenderer)
  renderer._display_clock = SimpleNamespace(tick=lambda: 1.0)
  renderer._blink_phase = 0.0
  renderer._device_info_loaded = False
  renderer._device_info_recv_frames = (-1, -1)
  renderer.is_cruise_set = True
  renderer.set_speed = 10
  renderer.speed = 20
  device_state = SimpleNamespace(
    freeSpacePercent=55.0,
    memoryUsagePercent=20,
    cpuTempC=[40.0, 42.0],
    cpuUsagePercent=[10.0, 20.0],
  )
  peripheral_state = SimpleNamespace(voltage=12_500)

  class FakeSubMaster(dict):
    pass

  sm = FakeSubMaster(deviceState=device_state, peripheralState=peripheral_state)
  sm.recv_frame = {"carState": 1, "deviceState": 10, "peripheralState": 20}
  fake_ui_state.started_frame = 2
  fake_ui_state.sm = sm

  renderer._update_state()
  assert renderer._device_info_recv_frames == (10, 20)
  assert (
    renderer._cpu_temp_text,
    renderer._memory_usage_text,
    renderer._disk_usage_text,
    renderer._voltage_text,
  ) == ("41°C", "20%", "45%", "12.5V")

  device_state.cpuTempC = [50.0]
  device_state.memoryUsagePercent = 30
  device_state.freeSpacePercent = 40.0
  peripheral_state.voltage = 13_250
  renderer._update_state()
  assert (
    renderer._cpu_temp_text,
    renderer._memory_usage_text,
    renderer._disk_usage_text,
    renderer._voltage_text,
  ) == ("41°C", "20%", "45%", "12.5V")

  sm.recv_frame["deviceState"] = 11
  renderer._update_state()
  assert renderer._device_info_recv_frames == (11, 20)
  assert (
    renderer._cpu_temp_text,
    renderer._memory_usage_text,
    renderer._disk_usage_text,
    renderer._voltage_text,
  ) == ("50°C", "30%", "60%", "13.2V")


def test_incomplete_device_info_is_retried(hud_module):
  module, fake_ui_state = hud_module
  renderer = object.__new__(module.HudRenderer)
  device_state = SimpleNamespace(
    freeSpacePercent=55.0,
    memoryUsagePercent=20,
    cpuUsagePercent=[10.0, 20.0],
  )
  peripheral_state = SimpleNamespace(voltage=12_500)
  fake_ui_state.sm = {
    "deviceState": device_state,
    "peripheralState": peripheral_state,
  }

  renderer._update_device_info()
  assert renderer._device_info_loaded is False

  device_state.cpuTempC = [40.0, 42.0]
  renderer._update_device_info()
  assert renderer._device_info_loaded is True
  assert renderer._cpu_temp == pytest.approx(41.0)
  assert renderer._cpu_usage == pytest.approx(15.0)
  assert renderer._voltage == pytest.approx(12.5)
  assert renderer._cpu_temp_text == "41°C"
  assert renderer._memory_usage_text == "20%"
  assert renderer._disk_usage_text == "45%"
  assert renderer._voltage_text == "12.5V"


def test_round_box_reuses_scratch_rectangle_without_changing_draw_geometry(hud_module, monkeypatch):
  module, _ = hud_module
  renderer = object.__new__(module.HudRenderer)
  renderer._round_box_rect = module.rl.Rectangle(0, 0, 0, 0)
  fill_color = module.rl.Color(1, 2, 3, 4)
  line_color = module.rl.Color(5, 6, 7, 8)
  calls = []

  def snapshot(kind, rect, *args):
    calls.append((kind, id(rect), (rect.x, rect.y, rect.width, rect.height), args))

  monkeypatch.setattr(module.rl, "draw_rectangle_rounded", lambda rect, *args: snapshot("fill", rect, *args))
  monkeypatch.setattr(module.rl, "draw_rectangle_rounded_lines_ex", lambda rect, *args: snapshot("line", rect, *args))

  renderer._draw_round_box(1, 2, 3, 4, fill_color, line_color, 0.25, 8, 2)
  renderer._draw_round_box(5, 6, 7, 8, fill_color, line_color, 0.5, 4, 3)

  assert [call[0] for call in calls] == ["fill", "line", "fill", "line"]
  assert len({call[1] for call in calls}) == 1
  assert [call[2] for call in calls] == [
    (1.0, 2.0, 3.0, 4.0),
    (1.0, 2.0, 3.0, 4.0),
    (5.0, 6.0, 7.0, 8.0),
    (5.0, 6.0, 7.0, 8.0),
  ]
  assert calls[0][3] == (0.25, 8, fill_color)
  assert calls[1][3] == (0.25, 8, 2.0, line_color)
  assert calls[2][3] == (0.5, 4, fill_color)
  assert calls[3][3] == (0.5, 4, 3.0, line_color)


@pytest.mark.parametrize(("value", "expected_text", "expected_color_name"), (
  (4.9, "  -", "WHITE_220"),
  (5.0, "5", "TPMS_LOW"),
  (5.1, "5", "TPMS_LOW"),
  (30.9, "31", "TPMS_LOW"),
  (31.0, "31", "WHITE_220"),
  (31.1, "31", "WHITE_220"),
  (59.9, "60", "WHITE_220"),
  (60.0, "60", "WHITE_220"),
  (60.1, "  -", "WHITE_220"),
))
def test_tpms_legacy_display_boundaries(hud_module, value, expected_text, expected_color_name):
  module, _ = hud_module
  renderer = object.__new__(module.HudRenderer)

  assert renderer._get_tpms_text(value) == expected_text
  assert renderer._get_tpms_color(value) == getattr(module.COLORS, expected_color_name)


@pytest.mark.parametrize(("show_tpms", "expected_y"), (
  (0, []),
  (1, [180]),
  (2, [675]),
  (3, [180, 675]),
))
def test_tpms_position_follows_show_tpms(hud_module, monkeypatch, show_tpms, expected_y):
  module, fake_ui_state = hud_module
  renderer = object.__new__(module.HudRenderer)
  renderer._show_tpms = show_tpms
  fake_ui_state.sm = {
    "carState": SimpleNamespace(tpms=SimpleNamespace(fl=31, fr=32, rl=33, rr=34)),
  }
  calls = []
  monkeypatch.setattr(renderer, "_draw_tpms_values", lambda bx, by, dw, *values: calls.append((bx, by, dw, values)))

  renderer._draw_tpms(module.rl.Rectangle(10, 50, 1000, 750))

  assert [call[1] for call in calls] == expected_y
  assert all(call[0] == 885 and call[2] == 80 for call in calls)
  assert all(call[3] == (31.0, 32.0, 33.0, 34.0) for call in calls)


def test_date_text_formats_only_when_minute_key_changes(hud_module, monkeypatch):
  module, _ = hud_module
  renderer = object.__new__(module.HudRenderer)
  renderer._show_date_time = 1
  renderer._date_time_minute_key = None
  renderer._date_time_text = ""
  renderer._date_text = ""
  renderer._font_display = object()
  moments = iter((
    stdlib_time.struct_time((2026, 7, 16, 12, 1, 1, 3, 197, 0)),
    stdlib_time.struct_time((2026, 7, 16, 12, 1, 59, 3, 197, 0)),
    stdlib_time.struct_time((2026, 7, 16, 12, 2, 0, 3, 197, 0)),
    stdlib_time.struct_time((2026, 7, 16, 13, 2, 0, 3, 197, 0)),
  ))
  localtime_calls = []
  strftime_calls = []
  draw_calls = []

  def fake_localtime():
    localtime_calls.append(True)
    return next(moments)

  def fake_strftime(fmt, now):
    strftime_calls.append((fmt, now.tm_hour, now.tm_min))
    return f"{fmt}:{now.tm_hour:02d}:{now.tm_min:02d}"

  monkeypatch.setattr(module.time, "localtime", fake_localtime)
  monkeypatch.setattr(module.time, "strftime", fake_strftime)
  monkeypatch.setattr(module, "draw_text_ui_style", lambda *args, **kwargs: draw_calls.append((args, kwargs)))
  rect = module.rl.Rectangle(0, 0, 1000, 600)

  for _ in range(4):
    renderer._draw_date_time(rect)

  assert len(localtime_calls) == 4
  assert len(strftime_calls) == 6
  assert strftime_calls == [
    ("%H:%M", 12, 1), ("%m-%d", 12, 1),
    ("%H:%M", 12, 2), ("%m-%d", 12, 2),
    ("%H:%M", 13, 2), ("%m-%d", 13, 2),
  ]
  assert len(draw_calls) == 8
  assert renderer._date_time_minute_key == (2026, 197, 13, 2, 0)
  assert renderer._date_text.endswith(f"({module.WEEKDAYS_KO[4]})")

  renderer._show_date_time = 0
  monkeypatch.setattr(module.time, "localtime", lambda: pytest.fail("hidden date HUD read the clock"))
  renderer._draw_date_time(rect)
  assert len(draw_calls) == 8


@pytest.mark.parametrize("reuse", (False, True))
def test_render_keeps_sampling_and_interactions_live(hud_module, monkeypatch, reuse):
  module, _ = hud_module
  renderer = object.__new__(module.HudRenderer)
  renderer.is_cruise_available = False
  renderer._show_plot_mode = 6
  renderer._font_display = object()
  renderer._overlay_state = None
  renderer._blink_timer = renderer._disp_timer = 0
  renderer._overlay = SimpleNamespace(draw=lambda rect, callback, key, **kwargs: None if reuse else callback(rect))
  calls = []

  renderer._exp_button = SimpleNamespace(render=lambda rect: calls.append("button"))
  renderer._plot_renderer = SimpleNamespace(
    update=lambda mode: calls.append(("sample", mode)),
    paint=lambda rect, font: calls.append("plot"),
  )
  monkeypatch.setattr(renderer, "_refresh_hud_params", lambda now: calls.append(("params", now)))
  monkeypatch.setattr(renderer, "_draw_date_time", lambda rect: calls.append("date"))
  monkeypatch.setattr(renderer, "_draw_tpms", lambda rect: calls.append("tpms"))
  monkeypatch.setattr(renderer, "_draw_egpu_badge", lambda rect: calls.append("egpu"))
  monkeypatch.setattr(renderer, "_draw_cruise_speed_animation", lambda rect: calls.append("animation"))
  monkeypatch.setattr(module.rl, "draw_rectangle_gradient_v", lambda *args: calls.append("header"))
  monkeypatch.setattr(module.time, "monotonic", lambda: 12.5)

  renderer._render(module.rl.Rectangle(0, 0, 1000, 600))

  assert calls == [("params", 12.5), ("sample", 6)] + ([] if reuse else [
    "header",
    "plot",
    "date",
    "tpms",
    "egpu",
  ]) + ["button", "animation"]


def test_vehicle_navigation_profile_does_not_force_speed_with_cruise_off(hud_module):
  module, _ = hud_module
  sm = {
    "longitudinalPlan": SimpleNamespace(cruiseTarget=0.0),
    "carrotMan": SimpleNamespace(
      vehicleNaviActive=True,
      vehicleNaviSpeed=105,
      desiredSpeed=105,
      desiredSource="hda_section",
    ),
  }

  override = module.SetSpeedOverride().compute(sm, set_speed_kph=105)

  assert not override.active
  assert override.speed_kph == 105
  assert override.label == "MAX"
  assert override.speed_color_mode == 0
  assert not override.force_persist


@pytest.mark.parametrize("desired_source", ["hda", "hda_curve", "hda_ramp", "vturn"])
@pytest.mark.parametrize(
  ("curve_speed_kph", "is_ramp", "is_metric", "jtype", "jside", "jdist", "expected_label", "expected_text", "expected_badge"),
  (
    (85.0, True, True, 1, 2, 220, "ramp", "85", "FORK -> 220m"),
    (100.0, False, False, 0, 0, 0, "curve", "62", None),
    (250.0, False, True, 0, 0, 0, None, None, None),
    (0.0, False, True, 0, 0, 0, None, None, None),
  ),
)
def test_conditional_curve_ramp_and_junction_hud_draws(
  hud_module, monkeypatch, curve_speed_kph, is_ramp, is_metric, jtype, jside, jdist,
  expected_label, expected_text, expected_badge, desired_source,
):
  module, fake_ui_state = hud_module
  renderer = object.__new__(module.HudRenderer)
  renderer._set_speed_override = module.SetSpeedOverride()
  renderer._txt_speed_bg = object()
  renderer._font_display = object()
  renderer._debug_speed_panel = False
  renderer._engaged = True
  renderer.is_cruise_set = True
  renderer.speed = 80.0
  renderer.set_speed = 100.0
  renderer._cruise_speed_text_last = None
  renderer._cruise_speed_animation_text = ""
  renderer._cruise_speed_animation_time = 0
  renderer._draw_texture_rect = lambda *args, **kwargs: None
  fake_ui_state.is_metric = is_metric
  fake_ui_state.sm = {
    "carState": SimpleNamespace(),
    "carrotMan": SimpleNamespace(
      desiredSpeed=70.0,
      desiredSource=desired_source,
      vehicleNaviCurveCurrentSpeed=curve_speed_kph,
      vehicleNaviCurveIsRamp=is_ramp,
      vehicleNaviJunctionType=jtype,
      vehicleNaviJunctionSide=jside,
      vehicleNaviJunctionDistance=jdist,
    ),
    "longitudinalPlan": SimpleNamespace(cruiseTarget=100.0),
  }
  draws = []
  monkeypatch.setattr(module, "draw_text_ui_style", lambda *args, **kwargs: draws.append(args))

  renderer._draw_carrot_speed_panel(140, 600)

  preview_draws = [args for args in draws if args[1] == 485]
  override_draws = [args for args in draws if args[1] == 390 and args[2] in (555, 500)]
  curve_source = desired_source in ("hda_curve", "hda_ramp", "vturn")
  if curve_source:
    # Curve-family overrides always render in the right-hand curve slot (one number, fixed position), never at x=390.
    assert not any(args[0] in ("curve", "ramp", "vturn") for args in override_draws)
    assert len([args for args in preview_draws if args[2] == 555]) == 1
    assert any(args[0] in ("curve", "ramp", "vturn") and args[2] == 504 for args in preview_draws)
  elif expected_text is None:
    assert preview_draws == []
  else:
    speed_draw = next(args for args in preview_draws if args[0] == expected_text)
    label_draw = next(args for args in preview_draws if args[0] == expected_label)
    assert speed_draw[2:5] == (555, 44, module.COLORS.VEHICLE_NAVI_LAVENDER)
    assert label_draw[2:5] == (504, 26, module.COLORS.VEHICLE_NAVI_LAVENDER)

  if expected_badge is None:
    assert not any("FORK" in args[0] or "MERGE" in args[0] for args in draws)
  else:
    badge_draw = next(args for args in draws if args[0] == expected_badge)
    assert badge_draw[1:5] == (390, 465, 24, module.COLORS.VEHICLE_NAVI_LAVENDER)


def test_turn_info_hud_uses_cjk_display_font_for_road_and_sdi_texts(hud_module, monkeypatch):
  module, _ = hud_module
  renderer = object.__new__(module.HudRenderer)
  font_bold = object()
  font_display = object()
  renderer._font_bold = font_bold
  renderer._font_display = font_display
  renderer._draw_round_box = lambda *args, **kwargs: None
  renderer._draw_turn_icon = lambda *args, **kwargs: None
  renderer._format_turn_distance_text = lambda d: f"{d}m"
  renderer._format_eta_text = lambda t: "12:30"
  renderer._format_go_pos_distance_text = lambda d: "1.2km"

  text_fonts = []
  measured_fonts = []
  monkeypatch.setattr(renderer, "_draw_text_left_bottom", lambda text, x, y, size, color, font=None, **kwargs: text_fonts.append((text, font)))
  monkeypatch.setattr(module, "draw_text_ui_style", lambda *args, **kwargs: None)
  monkeypatch.setattr(module, "measure_text_cached", lambda font, text, size: measured_fonts.append((text, font)) or SimpleNamespace(x=100, y=30))

  info = {
    "n_go_pos_dist": 1200,
    "n_go_pos_time": 120,
    "tbt_main_text": "下一段路名称",
    "x_turn_info": 1,
    "x_dist_to_turn": 200,
    "atc_type": "",
    "sdi_descr": "",
    "road_name": "当前道路名称",
  }
  monkeypatch.setattr(renderer, "_get_turn_info_hud_data", lambda: info)
  rect = module.rl.Rectangle(0, 0, 1920, 1080)
  renderer._draw_turn_info_hud(rect)

  info["sdi_descr"] = "区间测速"
  renderer._draw_turn_info_hud(rect)

  fonts_by_text = dict(text_fonts)
  assert fonts_by_text["下一段路名称"] is font_display
  assert fonts_by_text["当前道路名称"] is font_display
  assert fonts_by_text["区间测速"] is font_display
  assert dict(measured_fonts)["区间测速"] is font_display


def test_lane_info_hud_draws_colors_arrows_and_avoids_tbt_overlap(hud_module, monkeypatch):
  module, fake_ui_state = hud_module
  renderer = object.__new__(module.HudRenderer)
  renderer._font_display = object()

  boxes = []
  arrows = []
  texts = []
  monkeypatch.setattr(renderer, "_draw_round_box", lambda x, y, w, h, color, **kwargs: boxes.append((x, y, w, h, color, kwargs)))
  monkeypatch.setattr(renderer, "_draw_lane_arrow", lambda code, cx, cy, size, color: arrows.append((code, cx, cy, size, color)))
  monkeypatch.setattr(module, "draw_text_ui_style", lambda text, x, y, size, color, **kwargs: texts.append((text, x, y)))
  monkeypatch.setattr(module.time, "monotonic", lambda: 100.0)

  class FakeSm(dict):
    def __init__(self, data, recv_time):
      super().__init__(data)
      self.recv_time = recv_time

  fake_ui_state.sm = FakeSm(
    {
      "carrotNavi": SimpleNamespace(
        connected=True,
        laneCurrent=SimpleNamespace(
          meta=SimpleNamespace(present=True),
          visible=True,
          count=4,
          currentLane=2,
          turnInfo=[2, 8, 8, 32],
          available=[0, 8, 8, 32],
          etcInfo=[0, 128, 0, 0],
        ),
      ),
    },
    recv_time={"carrotNavi": 99.0},
  )
  # Case 1: TBT card visible -> lane panel must sit cleanly above tbt_top (rect.height - 310)
  monkeypatch.setattr(renderer, "_get_turn_info_hud_data", lambda: {"n_go_pos_dist": 1200, "n_go_pos_time": 120})
  rect = module.rl.Rectangle(0, 0, 2160, 1080)
  renderer._draw_lane_info_hud(rect)

  outer_panel = boxes[0]
  tbt_top = int(rect.y + rect.height - 250) - 60
  assert outer_panel[1] + outer_panel[3] < tbt_top
  assert len(boxes) == 5  # 1 outer + 4 lane cells
  assert [a[0] for a in arrows] == [2, 8, 8, 32]
  assert boxes[1][4] == module.rl.Color(105, 112, 125, 165)  # 0 -> grey
  assert boxes[2][4] == module.rl.Color(125, 225, 145, 195)  # etcInfo 0x80 -> recommended
  assert boxes[3][4] == module.rl.Color(95, 185, 255, 185)   # nonzero direction mask -> available
  assert boxes[2][5]["line_thickness"] == 2  # currentLane index base is not guessed
  assert boxes[1][5]["line_thickness"] == 2
  assert texts == [("-/4", outer_panel[0] + outer_panel[2] - 74, outer_panel[1] + outer_panel[3] * 0.5 + 22)]

  # Case 2: unknown currentLane (-1) & TBT hidden -> "-/4" at bottom-right without overflow
  boxes.clear()
  texts.clear()
  fake_ui_state.sm["carrotNavi"] = SimpleNamespace(
    connected=True,
    laneCurrent=SimpleNamespace(
      meta=SimpleNamespace(present=True),
      visible=True,
      count=4,
      currentLane=-1,
      turnInfo=[],
      available=[1, 1, 1, 0],
      etcInfo=[],
    ),
  )
  monkeypatch.setattr(renderer, "_get_turn_info_hud_data", lambda: {"n_go_pos_dist": 0, "n_go_pos_time": 0})
  renderer._draw_lane_info_hud(rect)
  assert texts[0][0] == "-/4"
  assert boxes[0][1] + boxes[0][3] <= rect.height

  # Case 3: stale data (>5s) does not draw
  boxes.clear()
  fake_ui_state.sm.recv_time["carrotNavi"] = 90.0
  renderer._draw_lane_info_hud(rect)
  assert boxes == []


@pytest.fixture
def lane_hud(hud_module, monkeypatch):
  module, state = hud_module
  renderer = object.__new__(module.HudRenderer)
  renderer._font_display = object()
  lane = SimpleNamespace(meta=SimpleNamespace(present=True, receivedMonoTimeNanos=1), visible=True,
                         count=4, currentLane=2, turnInfo=[2, 8, 8, 32], available=[0, 8, 8, 32], etcInfo=[0, 128, 0, 0])
  class Sm(dict):
    recv_time = {"carrotNavi": 99.0}
  state.sm = Sm(carrotNavi=SimpleNamespace(connected=True, laneCurrent=lane))
  monkeypatch.setattr(module.time, "monotonic", lambda: 100.0)
  return module, renderer, state.sm, lane


@pytest.mark.parametrize("received", [None, 0, -1, 101, float("nan"), float("inf"), 94.99])
def test_lane_hud_rejects_missing_invalid_or_stale_receipt(lane_hud, received):
  _, renderer, sm, _ = lane_hud
  sm.recv_time = {} if received is None else {"carrotNavi": received}
  assert renderer._get_lane_info_hud_data() is None


@pytest.mark.parametrize("count", [-1, 0, 17, 32767])
def test_lane_hud_does_not_invent_or_truncate_lane_count(lane_hud, count):
  _, renderer, _, lane = lane_hud
  lane.count = count
  assert renderer._get_lane_info_hud_data() is None


def test_lane_hud_preserves_on_change_records_and_honors_clear(lane_hud):
  _, renderer, sm, lane = lane_hud
  # The item can be unchanged for a long time while fresh publisher heartbeats
  # retain it; only an explicit clear/disconnect removes an on-change item.
  assert renderer._get_lane_info_hud_data() is not None
  lane.meta.present = False
  assert renderer._get_lane_info_hud_data() is None
  lane.meta.present = True
  lane.visible = False
  assert renderer._get_lane_info_hud_data() is None
  lane.visible = True
  sm['carrotNavi'].connected = False
  assert renderer._get_lane_info_hud_data() is None


@pytest.mark.parametrize("code", [None, 0, -1, 64, 32767])
def test_unknown_lane_direction_is_not_drawn_as_straight(lane_hud, monkeypatch, code):
  module, renderer, _, _ = lane_hud
  triangles = []
  monkeypatch.setattr(module.rl, 'draw_triangle', lambda *args: triangles.append(args), raising=False)
  renderer._draw_lane_arrow(code, 100, 100, 40, module.rl.WHITE)
  assert triangles == []


def test_lane_arrowheads_have_raylib_front_face_winding(lane_hud, monkeypatch):
  module, renderer, _, _ = lane_hud
  triangles = []
  monkeypatch.setattr(module.rl, 'draw_triangle', lambda a, b, c, color: triangles.append((a, b, c)), raising=False)
  for code in (1, 2, 4, 8, 16, 32):
    renderer._draw_lane_arrow(code, 100, 100, 40, module.rl.WHITE)
  assert len(triangles) == 6
  for a, b, c in triangles:
    assert (b.x-a.x)*(c.y-a.y)-(b.y-a.y)*(c.x-a.x) < 0


@pytest.mark.parametrize("width,height,tbt", [(2160, 1080, False), (1200, 1080, True), (2160, 480, True)])
def test_lane_card_avoids_bottom_tpms_left_hud_and_header(lane_hud, monkeypatch, width, height, tbt):
  module, renderer, _, _ = lane_hud
  boxes = []
  monkeypatch.setattr(renderer, '_draw_round_box', lambda x, y, w, h, *a, **kw: boxes.append((x,y,w,h)))
  monkeypatch.setattr(renderer, '_draw_lane_arrow', lambda *a: None)
  monkeypatch.setattr(module, 'draw_text_ui_style', lambda *a, **kw: None)
  monkeypatch.setattr(renderer, '_get_turn_info_hud_data', lambda: {'n_go_pos_dist': int(tbt), 'n_go_pos_time': int(tbt)})
  renderer._draw_lane_info_hud(module.rl.Rectangle(30, 40, width, height))
  if height < 700:
    assert boxes == []
  else:
    x, y, w, h = boxes[0]
    assert x >= 30 + 505
    assert y >= 40 + 300
    assert y+h < 40+height-230
    assert x+w <= 30+width-10


@pytest.mark.parametrize("mask,tips", [
  (1, [(-.45, .55)]), (2, [(-1, -.15)]), (4, [(-1, -1)]),
  (8, [(0, -1)]), (16, [(1, -1)]), (32, [(1, -.15)]),
  (12, [(-1, -1), (0, -1)]), (10, [(-1, -.15), (0, -1)]),
  (40, [(0, -1), (1, -.15)]),
])
def test_tmap_lane_flags_and_combined_directions(lane_hud, monkeypatch, mask, tips):
  module, renderer, _, _ = lane_hud
  actual = []
  monkeypatch.setattr(module.rl, 'draw_triangle', lambda tip, *args: actual.append((tip.x, tip.y)), raising=False)
  renderer._draw_lane_arrow(mask, 100, 200, 40, module.rl.WHITE)
  assert len(actual) == len(tips)
  for actual_tip, (x, y) in zip(actual, tips):
    assert actual_tip == pytest.approx((100 + x * 13.6, 200 + y * 13.6))


@pytest.mark.parametrize("available,etc,expected", [(2, 0, 'available'), (2, 128, 'recommended'),
  (0, 128, 'unknown'), (-1, 128, 'unknown'), (255, 128, 'unknown'), (8, 0, 'unknown'), (2, -1, 'available')])
def test_lane_guidance_colors_use_direction_and_recommendation_flags(lane_hud, monkeypatch, available, etc, expected):
  module, renderer, _, lane = lane_hud
  lane.count, lane.turnInfo, lane.available, lane.etcInfo = 1, [2], [available], [etc]
  fills = []
  monkeypatch.setattr(renderer, '_draw_round_box', lambda x, y, w, h, color, **kw: fills.append(color))
  monkeypatch.setattr(renderer, '_draw_lane_arrow', lambda *args: None)
  monkeypatch.setattr(module, 'draw_text_ui_style', lambda *a, **kw: None)
  monkeypatch.setattr(renderer, '_get_turn_info_hud_data', lambda: {'n_go_pos_dist': 1, 'n_go_pos_time': 1})
  renderer._draw_lane_info_hud(module.rl.Rectangle(0, 0, 2160, 1080))
  colors = {'available': (95, 185, 255, 185), 'recommended': (125, 225, 145, 195), 'unknown': (105, 112, 125, 165)}
  assert fills[1] == module.rl.Color(*colors[expected])


def test_lane_hud_validity_and_inconsistent_array_lengths(lane_hud):
  _, renderer, sm, lane = lane_hud
  sm.valid = {'carrotNavi': False}
  assert renderer._get_lane_info_hud_data() is None
  sm.valid['carrotNavi'] = True
  lane.etcInfo = [0] * 5
  assert renderer._get_lane_info_hud_data() is None
  lane.etcInfo = []
  assert renderer._get_lane_info_hud_data() is not None


def test_lane_hud_reads_real_cereal_bridge_and_clears(lane_hud):
  from openpilot.cereal import log
  from openpilot.selfdrive.carrot.carrot_navi_cereal import build_carrot_navi_payload

  _, renderer, sm, _ = lane_hud
  snapshot = {'connected': True, 'items': {'lane_current': {'present': True, 'sequence': 7,
    'received_mono_ns': 1, 'value': {'count': 3, 'visible': True, 'current_lane': 0,
      'turn_info': [10, 8, 32], 'available': [8, 8, 0], 'etc_info': [0, 128, 0]}}}}
  message = log.Event.new_message()
  message.init('carrotNavi')
  message.carrotNavi = build_carrot_navi_payload(snapshot, publish_mono_ns=99_000_000_000)
  sm['carrotNavi'] = message.carrotNavi
  info = renderer._get_lane_info_hud_data()
  assert info == {'count': 3, 'turn_info': [10, 8, 32], 'available': [8, 8, 0], 'etc_info': [0, 128, 0]}
  snapshot['items']['lane_current']['present'] = False
  message.carrotNavi = build_carrot_navi_payload(snapshot, publish_mono_ns=100_000_000_000)
  sm['carrotNavi'] = message.carrotNavi
  assert renderer._get_lane_info_hud_data() is None
def test_turn_info_hud_renders_compact_stock_navi_atc_without_goal_eta(hud_module, monkeypatch):
  module, fake_ui_state = hud_module
  renderer = object.__new__(module.HudRenderer)
  renderer._font_display = object()
  renderer._font_bold = object()
  renderer._ic_turn_l = object()
  renderer._draw_texture_rect = lambda *args, **kwargs: None
  boxes = []
  renderer._draw_round_box = lambda *args, **kwargs: boxes.append((args[:5], kwargs.get("line_color")))
  texts = []
  monkeypatch.setattr(module, "draw_text_ui_style", lambda *args, **kwargs: texts.append((args[0], args[4])))

  fake_ui_state.is_metric = True
  fake_ui_state.sm = {
    "carrotMan": SimpleNamespace(
      activeCarrot=0,
      xTurnInfo=1,
      xDistToTurn=1232,
      nGoPosDist=0,
      nGoPosTime=0,
      atcType="turn left prepare",
      szSdiDescr="",
      szPosRoadName="",
      szTBTMainText="좌회전",
    ),
  }

  renderer._draw_turn_info_hud(module.rl.Rectangle(0, 0, 2160, 1080))
  assert boxes[0][0][2] == 360  # compact card width
  assert boxes[0][1] == module.rl.WHITE  # original white card border
  assert boxes[1][0][4] == module.rl.Color(0, 255, 0, 100)  # original green prepare fill
  assert ("좌회전", module.rl.WHITE) in texts
  assert ("1.2 km", module.rl.WHITE) in texts
  assert ("ATC 준비", module.rl.Color(180, 255, 180, 255)) in texts

  # Inactive TBT without goal distance stays hidden
  boxes.clear()
  texts.clear()
  fake_ui_state.sm["carrotMan"].xTurnInfo = -1
  fake_ui_state.sm["carrotMan"].atcType = "none"
  renderer._draw_turn_info_hud(module.rl.Rectangle(0, 0, 2160, 1080))
  assert boxes == []
  assert texts == []


def test_gas_override_uses_vnavi_purple_only_while_vnavi_is_active(hud_module):
  module, _ = hud_module
  sm_vnavi = {
    "longitudinalPlan": SimpleNamespace(cruiseTarget=0.0),
    "carrotMan": SimpleNamespace(
      desiredSpeed=45,
      desiredSource="gas",
      vehicleNaviAvailable=True,
      remote="",
    ),
  }
  ov_vnavi = module.SetSpeedOverride().compute(sm_vnavi, set_speed_kph=60)
  assert (ov_vnavi.active, ov_vnavi.label, ov_vnavi.speed_color_mode) == (True, "gas", 3)

  sm_ext = {
    "longitudinalPlan": SimpleNamespace(cruiseTarget=0.0),
    "carrotMan": SimpleNamespace(
      desiredSpeed=45,
      desiredSource="gas",
      vehicleNaviAvailable=True,
      remote="192.168.1.10",
    ),
  }
  ov_ext = module.SetSpeedOverride().compute(sm_ext, set_speed_kph=60)
  assert (ov_ext.active, ov_ext.label, ov_ext.speed_color_mode) == (True, "gas", 2)
