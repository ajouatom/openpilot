# mici "(true speed)" under the current speed (GpsSpeedCalib -> GpsSpeedRatio): wiring + text format.
# hud_renderer needs pyray/msgq, so the helper is compiled out of its AST (same trick as test_obd_tire_panel).
import ast
from pathlib import Path

from openpilot.common.constants import CV

UI_DIR = Path(__file__).resolve().parents[1]
HUD = UI_DIR / "mici" / "onroad" / "hud_renderer.py"
UI_STATE = UI_DIR / "ui_state.py"


def _tree(path):
  return ast.parse(path.read_text(encoding="utf-8"))


def _method(tree, cls_name, name):
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == cls_name)
  return next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == name)


def _helper():
  fn = next(n for n in _tree(HUD).body if isinstance(n, ast.FunctionDef) and n.name == "true_speed_text")
  ns = {"CV": CV}
  exec(compile(ast.Module(body=[fn], type_ignores=[]), str(HUD), "exec"), ns)
  return ns["true_speed_text"]


def test_text_format():
  f = _helper()
  assert f(25.0, 0.0, True) == ""  # off or not learned
  assert f(25.0, 0.978, True) == "(88)"
  assert f(25.0, 0.978, False) == "(55)"
  assert f(-1.0, 0.978, True) == "(0)"


def test_hud_draws_it_in_the_speed_panel_from_ui_state():
  tree = _tree(HUD)
  draw = ast.unparse(_method(tree, "HudRenderer", "_draw_set_speed"))
  assert "true_speed_text(self.v_ego, ui_state.gps_speed_ratio, ui_state.is_metric)" in draw
  assert draw.index("draw_text_ui_style(cur_text") < draw.index("true_speed_text(")
  assert "self.v_ego = car_state.vEgo" in ast.unparse(_method(tree, "HudRenderer", "_update_state"))


def test_ui_state_refreshes_the_ratio_only_while_the_toggle_is_on():
  src = ast.unparse(_method(_tree(UI_STATE), "UIState", "update_params"))
  assert ('self.gps_speed_ratio = self.params.get_float(\'GpsSpeedRatio\') if self.params.get_bool(\'GpsSpeedCalib\') else 0.0'
          in src)
