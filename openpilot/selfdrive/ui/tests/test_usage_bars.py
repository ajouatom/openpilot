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


def test_bars_fill_the_space_between_the_text_and_the_jetson_badge():
  h = _helpers()
  # C4: "SR: 15.8" ends at x 178 (+3), "jetSON 사용 중" starts at x 259 (-3)
  xs, bar_w, sep_x, width = h.usage_bar_layout(181, 256, 8)
  assert abs(181 + width - 256) < 1e-6  # box reaches the badge gap exactly
  assert 6 < bar_w < 7 and len(xs) == 9
  assert abs(xs[1] - xs[0] - (bar_w + 1)) < 1e-6 and abs(xs[8] - (xs[7] + bar_w) - 4) < 1e-6  # 1 px apart, 4 px to GPU
  assert xs[7] + bar_w < sep_x < xs[8]


def test_bars_are_capped_without_a_badge_and_skipped_when_tight():
  h = _helpers()
  xs, bar_w, _, width = h.usage_bar_layout(181, 313, 8)  # no badge: up to info_right (316) - 3
  assert bar_w == 10 and 181 + width < 313  # capped bars, the box just ends earlier
  assert h.usage_bar_layout(181, 205, 8) is None  # under 3 px bars: not drawn


def test_colour_levels():
  h = _helpers()
  assert [h.usage_level(p) for p in (0, 84, 85, 94, 95, 100)] == [0, 0, 1, 1, 2, 2]


def test_bars_sit_right_of_the_two_lines_and_stop_before_the_badges():
  draw = _method("_draw_wheel_side_info")
  assert "self._draw_usage_bars(info_x + max(cpu_size.x, sr_size.x) + 3, cpu_y, sr_y + sr_size.y - cpu_y, right_limit)" in draw
  assert "self._badges_left_prev) - 3" in draw
  assert draw.index("_draw_traffic_light_info") < draw.index("_draw_usage_bars")  # hidden with the debug lines
  bars = _method("_draw_usage_bars")
  assert "usage_bar_layout(x, right_limit, len(cpus))" in bars and "ds.gpuUsagePercent" in bars
  paint = _method("_paint")
  assert "self._badges_left_prev, self._badges_left = (self._badges_left, float('inf'))" in paint
  for name in ("_draw_egpu_badge", "_draw_can_badge", "_draw_speed_calib_badge"):
    assert "self._badges_left = min(self._badges_left, badge.x)" in _method(name), name
