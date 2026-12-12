# mici CPU-core + GPU usage bars next to the CPU/SR debug lines (owner 12-12): layout, colours, badge clearance.
# hud_renderer needs pyray/msgq, so the pure helpers are compiled out of its AST (same trick as test_obd_tire_panel).
import ast
from pathlib import Path
from types import SimpleNamespace

HUD = Path(__file__).resolve().parents[1] / "mici" / "onroad" / "hud_renderer.py"


def _tree():
  return ast.parse(HUD.read_text(encoding="utf-8"))


def _method(name):
  cls = next(n for n in _tree().body if isinstance(n, ast.ClassDef) and n.name == "HudRenderer")
  return ast.unparse(next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == name))


def _helpers():
  keep = [n for n in _tree().body if (isinstance(n, ast.FunctionDef) and n.name.startswith("usage_")) or
          (isinstance(n, ast.Assign) and any(isinstance(t, ast.Tuple) and any(getattr(e, "id", "").startswith("USAGE_") for e in t.elts)
                                             for t in n.targets))]
  ns = {}
  exec(compile(ast.Module(body=keep, type_ignores=[]), str(HUD), "exec"), ns)
  return SimpleNamespace(**ns)


def test_eight_cores_then_a_separated_gpu_bar():
  h = _helpers()
  xs, sep_x, width = h.usage_bar_xs(100, 8)
  assert xs[:2] == [104, 110] and xs[7] == 146  # 5 px bars, 1 px apart
  assert xs[8] == 146 + 5 + 5  # GPU after a 5 px gap holding the separator line
  assert xs[7] + 5 < sep_x < xs[8]
  assert width == xs[8] + 5 + 4 - 100 == 65
  # right of "SR: 15.8" (C4: info_x 95, 83 px at font 18, +6) it ends before the "jetSON 사용 중" badge (x 259 - 6)
  assert 95 + 83 + 6 + width <= 259 - 6


def test_colour_levels():
  h = _helpers()
  assert [h.usage_level(p) for p in (0, 84, 85, 94, 95, 100)] == [0, 0, 1, 1, 2, 2]


def test_bars_sit_right_of_the_two_lines_and_stop_before_the_badges():
  draw = _method("_draw_wheel_side_info")
  assert "self._draw_usage_bars(info_x + max(cpu_size.x, sr_size.x) + 6, cpu_y, sr_y + sr_size.y - cpu_y, right_limit)" in draw
  assert "self._badges_left_prev - 6" in draw
  assert draw.index("_draw_traffic_light_info") < draw.index("_draw_usage_bars")  # hidden with the debug lines
  bars = _method("_draw_usage_bars")
  assert "if x + width > right_limit or height < 12:" in bars and "ds.gpuUsagePercent" in bars
  paint = _method("_paint")
  assert "self._badges_left_prev, self._badges_left = (self._badges_left, float('inf'))" in paint
  for name in ("_draw_egpu_badge", "_draw_can_badge", "_draw_speed_calib_badge"):
    assert "self._badges_left = min(self._badges_left, badge.x)" in _method(name), name
