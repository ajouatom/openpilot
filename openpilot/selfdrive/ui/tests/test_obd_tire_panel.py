# mici OBD side column (dongle picked on the Bluetooth page, ObdBleAddress -> obdData): wiring, rows, averages, low tire red.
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
          if (isinstance(n, ast.FunctionDef) and n.name.startswith("obd_side_")) or
          (isinstance(n, ast.Assign) and any(name.startswith("OBD_") for t in n.targets
                                             for name in ([t.id] if isinstance(t, ast.Name) else
                                                          [e.id for e in getattr(t, "elts", []) if isinstance(e, ast.Name)])))]
  ns = {"math": math}
  exec(compile(ast.Module(body=keep, type_ignores=[]), str(HUD), "exec"), ns)
  return SimpleNamespace(**{k: v for k, v in ns.items() if k.startswith(("obd_side_", "OBD_"))})


def _tires(*pairs):
  return [SimpleNamespace(pressurePsi=p, temperatureC=t) for p, t in pairs]


def test_hud_draws_the_summary_in_the_side_column_from_obd_data():
  tree = _tree(HUD)
  assert "_draw_obd_tires" not in ast.unparse(_method(tree, "HudRenderer", "_paint"))  # no top-right 2x2 grid any more
  draw = ast.unparse(_method(tree, "HudRenderer", "draw_obd_tires_side"))
  for needle in ("ui_state.started", "ui_state.obd_ble_dongle", "obdData", "obd_side_rows", "tiresMonoTime",
                 "obd.profile == 'ev' and sm.alive['obdData']", "self._side_labels_until"):
    assert needle in draw, needle
  assert "dm_enabled" not in draw
  assert "if not rows:" in draw  # nothing to show -> draw nothing (no labels box either)
  # owner 12-12: one line per item, tiny unit right after the value on its baseline, right-aligned
  assert "value_right = right - unit_size.x - 1" in draw
  assert "draw_text_ui_style(value, value_right, top, size" in draw and "draw_text_ui_style(unit, right, baseline" in draw


def test_road_view_draws_it_outside_the_scissor_under_the_ball():
  render = ast.unparse(_method(_tree(ROAD_VIEW), "AugmentedRoadView", "_render"))
  assert (render.index("rl.end_scissor_mode()") < render.index("self._hud_renderer.draw_obd_tires_side(self.rect)") <
          render.index("self._traffic_light.render(self.rect)") < render.index("self._confidence_ball.render(self.rect)"))


def test_labels_on_entering_the_driving_screen(screen):
  view, state, _ = screen
  view._side_shown = False
  view._render(None)  # settled on the driving screen while onroad
  view._render(None)
  view._hud_renderer.show_side_labels.assert_called_once()  # once per entry, not every frame
  view.rect.x = -400  # scrolled away to home (more than half out)
  view._render(None)
  view.rect.x = -3  # back, resting a few px off 0 (seen on the device 12-12): still counts
  view._render(None)
  assert view._hud_renderer.show_side_labels.call_count == 2
  view.rect.x = -200  # less than half out and back: same visit, no second call
  view._render(None)
  view.rect.x = 0
  view._render(None)
  assert view._hud_renderer.show_side_labels.call_count == 2
  state.started = False
  view._side_shown = False
  view._render(None)
  assert view._hud_renderer.show_side_labels.call_count == 2  # offroad: nothing to name


def test_tap_names_the_numbers_instead_of_going_home_only_while_obd_is_connected():
  release = ast.unparse(_method(_tree(ROAD_VIEW), "AugmentedRoadView", "_handle_mouse_release"))
  tap = release.index("self._hud_renderer.show_side_labels()")
  # anywhere on the screen (owner 12-12), but only with the dongle connected; otherwise the tap goes home as before
  assert "mouse_pos.x" not in release
  for needle in ("ui_state.obd_ble_dongle", "sm.alive['obdData']", "sm['obdData'].connected"):
    assert needle in release, needle
  assert release.index("self._bookmark_icon.interacting()") < tap < release.index("super()._handle_mouse_release(mouse_pos)")
  # the label call is the last term of the guard: it only runs (and only blocks going home) with OBD connected
  assert "sm['obdData'].connected and self._hud_renderer.show_side_labels()" in release


def test_first_tap_shows_labels_second_tap_goes_home():
  fn = _method(_tree(HUD), "HudRenderer", "show_side_labels")
  clock = SimpleNamespace(t=100.0)
  ns = {"time": SimpleNamespace(monotonic=lambda: clock.t), "OBD_SIDE_LABEL_SEC": 5.0}
  cls = ast.ClassDef(name="H", bases=[], keywords=[], body=[fn], decorator_list=[], type_params=[])
  exec(compile(ast.fix_missing_locations(ast.Module(body=[cls], type_ignores=[])), str(HUD), "exec"), ns)
  hud = ns["H"]()
  hud._side_labels_until = 0.0
  assert hud.show_side_labels() is True  # first tap: labels, stay on the driving screen
  clock.t = 104.9
  assert hud.show_side_labels() is False  # tap while they show: normal tap (home)
  clock.t = 105.0
  assert hud.show_side_labels() is True  # after 5 s the next tap shows them again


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
  view._hud_renderer.draw_obd_tires_side.assert_called_once()


def test_ui_state_subscribes_and_refreshes_the_two_params():
  tree = _tree(UI_STATE)
  init = ast.unparse(_method(tree, "UIState", "_initialize"))
  assert "'obdData'" in init
  update = ast.unparse(_method(tree, "UIState", "update_params"))
  assert "self.obd_ble_dongle = bool(self.params.get('ObdBleAddress'))" in update
  assert "dm_enabled" not in update


def _rows(helpers, tires, mono=NOW, batt=math.nan):
  return [r[:4] for r in helpers.obd_side_rows(tires, mono, NOW, batt)]  # colours are checked separately


def test_real_22c00b_read_shows_the_averages(helpers):
  tires = _tires((40.4, 15.0), (40.2, 15.0), (40.2, 16.0), (40.0, 16.0))
  assert _rows(helpers, tires, NOW - 10**9) == [("40.2", "psi", "tire pressure", "psi"),
                                                ("16", "°C", "tire temperature", "tire_temp")]


def test_battery_row_only_with_a_value(helpers):
  tires = _tires(*[(40.0, 15.0)] * 4)
  assert _rows(helpers, tires, batt=23.6)[0] == ("24", "°C", "battery temperature", "batt_temp")
  assert len(_rows(helpers, tires)) == 2  # non-EV / not read: NaN -> no row
  assert _rows(helpers, [], 0, batt=-5.0) == [("-5", "°C", "battery temperature", "batt_temp")]  # not tied to tire reads


@pytest.mark.parametrize("tires,mono", (
  ([], 0),  # no read yet
  (_tires(*[(40.0, 15.0)] * 4), 0),
  (_tires(*[(40.0, 15.0)] * 4), NOW - 30 * 10**9 - 1),  # older than 30 s
  (_tires(*[(40.0, 15.0)] * 4), NOW + 10**9),  # not from this clock
  (_tires(*[(25.0, 15.0)] * 3), NOW),  # incomplete list
  (_tires(*[(math.nan, math.nan)] * 4), NOW),
))
def test_missing_or_stale_reads_draw_no_tire_rows(helpers, tires, mono):
  assert _rows(helpers, tires, mono) == []  # owner 12-12: nothing instead of "--"


def test_thirty_seconds_old_is_still_shown(helpers):
  assert _rows(helpers, _tires(*[(40.0, 15.0)] * 4), NOW - helpers.OBD_TIRE_STALE_NS)[0][0] == "40.0"


def test_one_low_tire_is_not_hidden_by_the_average(helpers):
  # average 37.5 would look fine: show the low tire with its position, red
  assert _rows(helpers, _tires((40.0, 15.0), (40.0, 15.0), (40.0, 15.0), (30.0, 16.0)))[0] == ("30.0", "RR", "tire pressure", "low")
  assert _rows(helpers, _tires((30.5, 15.0), (40.0, 15.0), (40.0, 15.0), (29.84, 16.0)))[0][:2] == ("29.8", "RR")
  assert _rows(helpers, _tires((30.9, 15.0), (31.0, 15.0), (40.0, 15.0), (40.0, 16.0)))[0][:2] == ("30.9", "FL")
  assert _rows(helpers, _tires(*[(31.0, 15.0)] * 4))[0][3] == "psi"  # 31 itself is fine
  assert _rows(helpers, _tires((40.0, 15.0), (40.0, 15.0), (40.0, 15.0), (30.0, 17.0)))[1][0] == "16"  # temp stays the average


def test_pack_voltage_and_power_on_top(helpers):
  rows = helpers.obd_side_rows(_tires(*[(40.0, 15.0)] * 4), NOW, NOW, 10.0, 742.4, 12.6)
  assert [r[3] for r in rows] == ["volt", "power", "batt_temp", "psi", "tire_temp"]  # owner 12-12 order
  assert rows[0][:2] == ("742", "V") and rows[1][:2] == ("13", "kW")
  regen = [r[:4] for r in helpers.obd_side_rows([], 0, NOW, math.nan, 740.0, -5.4)]
  assert regen == [("740", "V", "pack voltage", "volt"), ("-5", "kW", "power", "power")]  # regen = minus sign
  assert helpers.obd_side_rows([], 0, NOW, math.nan, math.nan, math.nan) == []  # non-EV / not read: nothing
  assert helpers.obd_side_rows([], 0, NOW, math.nan, 0.0, math.nan) == []  # 0 V is no reading


def test_six_rows_fit_under_the_ball():
  draw = ast.unparse(_method(_tree(HUD), "HudRenderer", "draw_obd_tires_side"))
  assert "first, pitch = (rect.y + 72, 30)" in draw  # six rows from y ~61 to ~235
  assert "size = 16 if side else 23" in draw and "rl.Color(*rgb, 140 if side else 255)" in draw  # limit: side value
  onroad = HUD.parent
  assert "status_dot_radius = 24" in (onroad / "confidence_ball.py").read_text(encoding="utf-8")  # owner: ball as before
  assert "self._radius = 24" in (onroad / "traffic_light.py").read_text(encoding="utf-8")
  for needle in ("obd.availDischargePower if ev else math.nan", "obd.availChargePower if ev else math.nan",
                 "obd.packVoltage if ev else math.nan", "obd.packPower if ev else math.nan"):
    assert needle in draw, needle


def test_limit_row_follows_discharge_or_charge_with_fixed_colours(helpers):
  rows = helpers.obd_side_rows(_tires(*[(40.0, 15.0)] * 4), NOW, NOW, 24.0, 742.4, 95.0, 277.0, 147.0)
  assert [r[3] for r in rows] == ["volt", "power", "limit", "batt_temp", "psi", "tire_temp"]
  assert rows[2][:3] == ("277", "max", "max discharge")  # discharging: how much more it can give
  assert {rows[i][4] for i in (0, 1, 2, 3)} == {helpers.OBD_BATT_RGB}  # discharging: battery rows all light green
  assert rows[4][4] is None and rows[5][4] is None  # tires keep fixed colours
  regen = helpers.obd_side_rows([], 0, NOW, 24.0, 740.0, -42.0, 277.0, 147.0)
  assert regen[2][:3] == ("-147", "max", "max charge")  # regen: how much it can take, minus like the kW row
  assert [r[4] for r in regen] == [helpers.OBD_BATT_RGB, helpers.OBD_CHARGE_RGB, helpers.OBD_CHARGE_RGB,
                                   helpers.OBD_BATT_RGB]  # charging power + limit orange, the rest stays green
  assert helpers.obd_side_rows([], 0, NOW, math.nan, 740.0, 120.0)[1][4] == helpers.OBD_BATT_RGB  # no value scale
  assert helpers.obd_side_rows([], 0, NOW, math.nan, 740.0, -0.4, 277.0, 147.0)[2][0] == "277"  # shows "0": discharge
  assert len(helpers.obd_side_rows([], 0, NOW, math.nan, 740.0, -42.0, 277.0, math.nan)) == 2  # limit not read: no row


def test_nan_tires_are_left_out_of_the_averages(helpers):
  tires = _tires((math.nan, 18.0), (40.0, math.nan), (41.0, 20.0), (42.0, 22.0))
  assert [r[0] for r in _rows(helpers, tires)] == ["41.0", "20"]


def test_no_pyray_union_annotation_in_the_mici_hud():
  # test_can_badge stops at the first HUD that fails; keep this file's own guard for the mici HUD it changes.
  for fn in (n for n in ast.walk(_tree(HUD)) if isinstance(n, ast.FunctionDef)):
    for arg in fn.args.args + fn.args.kwonlyargs:
      ann = arg.annotation
      assert not (isinstance(ann, ast.BinOp) and isinstance(ann.op, ast.BitOr)), f"{fn.name}({arg.arg})"
