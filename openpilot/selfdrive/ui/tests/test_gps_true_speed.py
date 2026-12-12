# mici true speed ("95") under the current speed (GpsSpeedCalib -> GpsSpeedRatio): wiring + text format.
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
  assert f(25.0, 0.0, True, 94.0) == ""  # off or not learned
  # owner's car: cluster 94.0 km/h for vEgo 25 m/s (90 km/h), true 88.0 -> 88/94 - 1 = -6.4 %
  assert f(25.0, 0.978, True, 94.0) == "88"  # owner 12-09: just the true speed under the big number; 12-11: no parentheses
  assert f(25.0, 0.978, False, 94.0 * CV.KPH_TO_MPH) == "55"  # mph
  assert f(25.0, 1.02, True, 90.0) == "92"
  assert f(-1.0, 0.978, True, 0.0) == "0"  # standstill


def test_big_number_is_the_cluster_speed():
  upd = ast.unparse(_method(_tree(HUD), "HudRenderer", "_update_state"))
  assert "v_ego = v_ego_cluster if self.v_ego_cluster_seen else car_state.vEgo" in upd
  assert "self.speed = max(0.0, v_ego * speed_conversion)" in upd
  assert "cur_speed_int = int(round(self.speed))" in ast.unparse(_method(_tree(HUD), "HudRenderer", "_draw_set_speed"))


def test_hud_draws_it_in_the_speed_panel_from_ui_state():
  tree = _tree(HUD)
  draw = ast.unparse(_method(tree, "HudRenderer", "_draw_set_speed"))
  assert "true_speed_text(self.v_ego, ui_state.gps_speed_ratio, ui_state.is_metric, self.speed)" in draw
  assert draw.index("draw_text_ui_style(cur_text") < draw.index("draw_text_ui_style(true_text")  # "95" under the number
  assert "self.v_ego = car_state.vEgo" in ast.unparse(_method(tree, "HudRenderer", "_update_state"))


def test_ui_state_refreshes_the_ratio_only_while_the_toggle_is_on():
  src = ast.unparse(_method(_tree(UI_STATE), "UIState", "update_params"))
  assert "self.gps_speed_calib = self.params.get_bool('GpsSpeedCalib')" in src
  assert "self.gps_speed_ratio = self.params.get_float('GpsSpeedRatio') if self.gps_speed_calib else 0.0" in src
  assert "self.gps_speed_samples = self.params.get_float('GpsSpeedRatioWeight') if self.gps_speed_calib else 0.0" in src


def test_calibrating_text_until_learned():
  fn = next(n for n in _tree(HUD).body if isinstance(n, ast.FunctionDef) and n.name == "calibrating_text")
  ns = {}
  exec(compile(ast.Module(body=[fn], type_ignores=[]), "hud", "exec"), ns)
  f = ns["calibrating_text"]
  assert f(False, 0.0, 120.0) == ""  # toggle off
  assert f(True, 0.978, 500.0) == ""  # learned: "95" under the speed instead
  assert f(True, 0.0, 120.0) == "속도 보정 중 40%"  # badge like "Jetson 사용 중"
  assert f(True, 0.0, 0.0) == "속도 보정 중 0%"
  assert f(True, 0.0, 400.0) == "속도 보정 중 99%"  # never 100 % before the ratio is published


def test_calibrating_badge_is_drawn_after_the_egpu_badge():
  src = ast.unparse(_method(_tree(HUD), "HudRenderer", "_paint"))
  assert src.index("self._draw_egpu_badge(rect)") < src.index("self._draw_speed_calib_badge(rect)")


def test_true_speed_font():
  draw = ast.unparse(_method(_tree(HUD), "HudRenderer", "_draw_set_speed"))
  assert "true_font = 36" in draw and "int(true_y + cur_size.y - 14)" in draw  # owner 12-12: 18 -> 36, ends inside 240
  # owner 12-12: big number and drive mode move up 10 px while the true speed shows; the true speed stays put
  assert "lift = 10 if true_text else 0" in draw and "cur_y -= lift" in draw and "true_y = cur_y" in draw
  assert "mode_size.y * 0.5 - 15) - lift" in draw
