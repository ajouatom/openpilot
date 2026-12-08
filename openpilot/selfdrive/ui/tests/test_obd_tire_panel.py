# mici OBD tire panel (param ObdBleDongle -> obdData.tires): wiring, top-right box, "--" on stale, red threshold.
# hud_renderer needs pyray/msgq, so the pure helpers are compiled out of its AST (same trick as test_egl_shutdown).
import ast
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.ui.tests import test_mici_road_view_mode as road_view_test

UI_DIR = Path(__file__).resolve().parents[1]
HUD = UI_DIR / "mici" / "onroad" / "hud_renderer.py"
ROAD_VIEW = UI_DIR / "mici" / "onroad" / "augmented_road_view.py"
UI_STATE = UI_DIR / "ui_state.py"
CONTENT = (0, 0, 476, 240)  # comma four onroad content rect; the 60 px side panel starts at x 476
# Boxes measured with the HUD fonts (KaiGenGothicKR-Bold / Inter-SemiBold) at the HUD's sizes, (x0, y0, x1, y1)
NAVI_LABELS = (274, 77, 398, 124)  # junction badge "FORK 500m" (22 px, y 77) + override label (30 px), centred on x 336
SIGNAL_PAUSE = (237, 19, 285, 67)  # pause icon at time_block_right + 12 with date+time on (time block ends x 225)
INFO_RIGHT = 476 - 24 - 128 - 8  # _draw_steering_wheel: time/traffic/debug text stays left of this
NOW = 1_000 * 10**9

screen = road_view_test.screen  # the real AugmentedRoadView._render with mocked renderers


def _tree(path):
  return ast.parse(path.read_text(encoding="utf-8"))


def _method(tree, cls_name, name):
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == cls_name)
  return next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == name)


def _calls(node, attr):
  return [n for n in ast.walk(node) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr == attr]


@pytest.fixture(scope="module")
def helpers():
  tree = _tree(HUD)
  keep = [n for n in tree.body
          if (isinstance(n, ast.FunctionDef) and n.name.startswith("obd_tire_")) or
          (isinstance(n, ast.Assign) and any(isinstance(t, ast.Name) and t.id.startswith("OBD_TIRE_") for t in n.targets))]
  ns = {"math": math}
  exec(compile(ast.Module(body=keep, type_ignores=[]), str(HUD), "exec"), ns)
  return SimpleNamespace(**{k: v for k, v in ns.items() if k.startswith(("obd_tire_", "OBD_TIRE_"))})


def _tires(*pairs):
  return [SimpleNamespace(pressurePsi=p, temperatureC=t) for p, t in pairs]


def test_hud_draws_the_panel_after_the_badges_from_obd_data():
  tree = _tree(HUD)
  paint = ast.unparse(_method(tree, "HudRenderer", "_paint"))
  assert paint.index("_badges_bottom = rect.y") < paint.index("_draw_egpu_badge(rect)") < paint.index("_draw_obd_tires(rect)")
  for name in ("_draw_egpu_badge", "_draw_can_badge"):
    assert "self._badges_bottom = badge.y + badge.height" in ast.unparse(_method(tree, "HudRenderer", name)), name
  draw = ast.unparse(_method(tree, "HudRenderer", "_draw_obd_tires"))
  for needle in ("ui_state.started", "ui_state.obd_ble_dongle", "obdData", "obd_tire_panel_rect", "obd_tire_cells", "tiresMonoTime"):
    assert needle in draw, needle
  assert "dm_enabled" not in draw  # the panel no longer uses the DM preview slot


def test_road_view_no_longer_gates_the_dm_preview():
  render = _method(_tree(ROAD_VIEW), "AugmentedRoadView", "_render")
  guards = [n for n in ast.walk(render) if isinstance(n, ast.If) and _calls(ast.Module(body=n.body, type_ignores=[]), "draw_onroad")]
  assert not guards and "obd_ble_dongle" not in ast.unparse(render)


@pytest.mark.parametrize("obd", (False, True))
def test_dm_preview_drawn_with_or_without_the_panel(screen, obd):
  view, state, _ = screen
  state.obd_ble_dongle = obd
  view._render(None)
  view._driver_state_renderer.draw_onroad.assert_called_once()
  view._hud_renderer.render.assert_called_once()


def test_ui_state_subscribes_and_refreshes_the_two_params():
  tree = _tree(UI_STATE)
  init = ast.unparse(_method(tree, "UIState", "_initialize"))
  assert "'obdData'" in init
  update = ast.unparse(_method(tree, "UIState", "update_params"))
  assert "self.obd_ble_dongle = self.params.get_bool('ObdBleDongle')" in update
  assert "dm_enabled" not in update


def _overlap(box, x, y, w, h):
  return x < box[2] and box[0] < x + w and y < box[3] and box[1] < y + h


def test_top_right_and_clear_of_the_measured_boxes(helpers):
  x, y, w, h = helpers.obd_tire_panel_rect(*CONTENT[:3], 0)
  assert (x, y, w, h) == (318, 4, 150, 72)
  assert x >= INFO_RIGHT and x + w <= CONTENT[2] - 8  # right status column, inside the content's rounded corner
  assert not _overlap(NAVI_LABELS, x, y, w, h) and not _overlap(SIGNAL_PAUSE, x, y, w, h)
  assert w * h > 1.8 * 84 * 70  # 1.8x the old 84x70 DM-slot panel (psi font 16 -> 23 px)


@pytest.mark.parametrize("badges_bottom", (38, 44, 76))  # CAN only, eGPU only, eGPU + CAN
def test_badges_push_it_down_inside_the_content(helpers, badges_bottom):
  x, y, w, h = helpers.obd_tire_panel_rect(*CONTENT[:3], badges_bottom)
  assert (x, w, h) == (318, 150, 72) and y == badges_bottom + 4 and y + h <= CONTENT[3]


def test_real_22c00b_read_formats_psi_and_degc(helpers):
  tires = _tires((40.4, 15.0), (40.2, 15.0), (40.2, 16.0), (40.0, 16.0))
  assert helpers.obd_tire_cells(tires, NOW - 10**9, NOW) == [
    ("40.4", "15°", False), ("40.2", "15°", False), ("40.2", "16°", False), ("40.0", "16°", False)]


@pytest.mark.parametrize("tires,mono", (
  ([], 0),  # no read yet
  (_tires(*[(40.0, 15.0)] * 4), 0),
  (_tires(*[(40.0, 15.0)] * 4), NOW - 30 * 10**9 - 1),  # older than 30 s
  (_tires(*[(40.0, 15.0)] * 4), NOW + 10**9),  # not from this clock
  (_tires(*[(25.0, 15.0)] * 3), NOW),  # incomplete list
))
def test_missing_or_stale_reads_show_dashes_never_red(helpers, tires, mono):
  assert helpers.obd_tire_cells(tires, mono, NOW) == [("--", "--", False)] * 4


def test_thirty_seconds_old_is_still_shown(helpers):
  assert helpers.obd_tire_cells(_tires(*[(40.0, 15.0)] * 4), NOW - helpers.OBD_TIRE_STALE_NS, NOW)[0] == ("40.0", "15°", False)


def test_red_below_31_psi_and_nan_cells_dash(helpers):
  tires = _tires((30.94, -0.4), (31.0, 20.6), (math.nan, 18.0), (12.0, math.nan))
  assert helpers.obd_tire_cells(tires, NOW, NOW) == [
    ("30.9", "0°", True), ("31.0", "21°", False), ("--", "18°", False), ("12.0", "--", True)]


def test_no_pyray_union_annotation_in_the_mici_hud():
  # test_can_badge stops at the first HUD that fails; keep this file's own guard for the mici HUD it changes.
  for fn in (n for n in ast.walk(_tree(HUD)) if isinstance(n, ast.FunctionDef)):
    for arg in fn.args.args + fn.args.kwonlyargs:
      ann = arg.annotation
      assert not (isinstance(ann, ast.BinOp) and isinstance(ann.op, ast.BitOr)), f"{fn.name}({arg.arg})"
