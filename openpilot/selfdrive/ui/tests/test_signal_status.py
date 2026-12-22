"""Exercise both real HUD entry points and the C4 lamp without a display server."""
import ast
import importlib.util
import sys
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest


ROOT = Path(__file__).parents[1]


@pytest.fixture
def display(monkeypatch):
  rl = Mock()
  rl.Color.side_effect = lambda *values: tuple(values)
  rl.Vector2.side_effect = lambda x, y: NS(x=x, y=y)
  rl.Rectangle.side_effect = lambda x, y, width, height: NS(x=x, y=y, width=width, height=height)
  monkeypatch.setitem(sys.modules, 'pyray', rl)
  spec = importlib.util.spec_from_file_location('openpilot.selfdrive.ui.signal_status', ROOT/'signal_status.py')
  module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
  monkeypatch.setitem(sys.modules, spec.name, module)

  class SM(dict):
    valid = {'longitudinalPlan': True}
    alive = {'longitudinalPlan': True}

  sm = SM(longitudinalPlan=NS(signalDetectionSuspended=True, trafficState=1))
  module.signal_display_status = Mock(return_value=(0, False, False))
  module.display_requested = lambda: True
  return module, rl, NS(sm=sm)


def methods(path, names, namespace):
  tree = ast.parse(path.read_text(encoding='utf8'))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef)
             and any(isinstance(m, ast.FunctionDef) and m.name in names for m in n.body))
  nodes = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in names]
  exec(compile(ast.Module(nodes, type_ignores=[]), str(path), 'exec'), namespace)
  return namespace


def test_c4_cancel_arrows_follow_latch_and_hide_on_lost_data(display):
  _, rl, ui = display
  ui.sm['carState'] = NS(autoBlinkerPaused=False, cruiseCancelState=True)
  ui.sm.valid = {'carState': True}
  ui.sm.alive = {'carState': True}
  draw = methods(ROOT/'mici/onroad/hud_renderer.py', {'_draw_cancel_arrows'}, dict(ui_state=ui, rl=rl))['_draw_cancel_arrows']
  hud = NS(_can_draw_top_icons=True, _txt_wheel=NS(width=80))
  rect = NS(x=10, y=20)
  for cancelled in (True, False):
    ui.sm['carState'].autoBlinkerPaused = cancelled
    draw(hud, rect)
    lines = [c.args for c in rl.draw_line_ex.call_args_list if c.args[2] == 2]
    assert {a.x for a, b, _, _ in lines if a.y == b.y} == {46, 90}
    assert all((ink[0] > ink[1]) == cancelled for _, _, _, ink in lines)
    rl.reset_mock()
  ui.sm.alive['carState'] = False
  draw(hud, rect)
  rl.draw_line_ex.assert_not_called()


def test_carrot_label_tracks_applied_control_and_hold_priority(display):
  from openpilot.selfdrive.car.parallax_auto import OFF, READY, REQUESTS
  from openpilot.selfdrive.carrot.cruise_display import carrot_cruise_color

  _, rl, ui = display
  sm = ui.sm
  sm['carState'] = cs = NS(brakeHoldActive=False, softHoldActive=False, carrotCruise=0, parallaxAutoState=OFF)
  sm['carControl'] = NS(actuators=NS(parallaxActive=False))
  sm.valid = {'carState': True, 'carControl': True}
  sm.alive = sm.valid.copy()
  ns = methods(ROOT/'mici/onroad/hud_renderer.py', {'_get_driving_mode_text_and_color'},
               dict(ui_state=ui, rl=rl, tr=str, OFF=OFF, carrot_cruise_color=carrot_cruise_color))

  def label():
    return ns['_get_driving_mode_text_and_color'](None)

  gray = ('Carrot', (180, 180, 180, 230))
  green = ('Carrot', (0, 255, 0, 230))
  assert label()[0] == ''
  cs.parallaxAutoState = READY
  assert label() == gray
  for section in REQUESTS:
    cs.parallaxAutoState = section
    sm['carControl'].actuators.parallaxActive = False
    assert label() == gray
    sm['carControl'].actuators.parallaxActive = True
    assert label() == green
    for status in (sm.valid, sm.alive):
      status['carControl'] = False
      assert label() == gray
      status['carControl'] = True
      status['carState'] = False
      assert label()[0] == ''
      status['carState'] = True
  cs.parallaxAutoState = READY
  assert label() == gray
  cs.parallaxAutoState = OFF
  cs.carrotCruise = 1
  assert label()[0] == ''
  cs.softHoldActive = True
  assert label()[0] == 'soft hold'
  cs.brakeHoldActive = True
  assert label()[0] == 'brake hold'
  cs.softHoldActive = cs.brakeHoldActive = False
  cs.parallaxAutoState = 0
  assert label() == green
  cs.carrotCruise = 0
  sm['longitudinalPlan'].myDrivingMode = 1
  assert label()[0] == 'eco'


def test_pause_is_gray_with_two_bars_and_requires_live_plan(display):
  module, rl, ui = display
  assert module.signal_detection_paused(ui.sm)
  module.draw_signal_pause(100, 200, 24)
  assert rl.draw_circle.call_args.args[-1] == (75, 80, 85, 245)
  assert rl.draw_line_ex.call_count == 2
  ui.sm.alive = {'longitudinalPlan': False}
  assert not module.signal_detection_paused(ui.sm)


def test_c3_pause_replaces_red_and_green_icons(display):
  _, rl, ui = display
  ns = methods(ROOT/'onroad/hud_renderer.py', {'_draw_carrot_traffic_light'}, dict(ui_state=ui))
  renderer = NS(_get_traffic_state=Mock(), _get_traffic_state_carrot=Mock(), _draw_texture_rect=Mock())
  ns['_draw_carrot_traffic_light'](renderer, 100, 200)
  assert rl.draw_circle.call_args.args[:3] == (100, 470, 32)
  renderer._get_traffic_state.assert_not_called()
  renderer._draw_texture_rect.assert_not_called()


def test_c4_pause_is_not_drawn_over_the_cpu_line(display):
  # owner 12-12: the motorway pause hid CPU temp/SR next to the clock; the right slot (traffic_light.py) still shows it
  _, rl, ui = display
  ns = methods(ROOT/'mici/onroad/hud_renderer.py', {'_get_traffic_light_info', '_draw_traffic_light_info'}, dict(ui_state=ui))
  renderer = NS(_debug_traffic_light=False)
  renderer._traffic_light_info = ns['_get_traffic_light_info'](renderer)
  assert renderer._traffic_light_info is None
  assert not ns['_draw_traffic_light_info'](renderer, 100, 200)
  rl.draw_circle.assert_not_called()


def test_c4_model_lamp_switches_immediately_and_does_not_fade_green(display):
  module, rl, ui = display
  ns = methods(ROOT/'mici/onroad/traffic_light.py', {'_update_state', '_render'},
               dict(ui_state=ui, rl=rl, SIDE_PANEL_WIDTH=80,
                    signal_detection_paused=module.signal_detection_paused,
                    draw_signal_pause=module.draw_signal_pause, signal_assist_status=module.signal_assist_status,
                    draw_signal_assist=module.draw_signal_assist, draw_circle_gradient=Mock()))
  filt = NS(x=.6, update=Mock())
  renderer = NS(_current_state=1, _green_start_time=None, _alpha_filter=filt,
                _radius=24, rect=NS(x=0, y=0, width=540, height=960))
  ns['_update_state'](renderer)
  assert renderer._current_state == 3 and filt.x == 1.
  ns['_render'](renderer, None)
  assert rl.draw_circle.call_count == 1
  ns['draw_circle_gradient'].assert_not_called()
  ui.sm['longitudinalPlan'].signalDetectionSuspended = False
  ui.sm['longitudinalPlan'].trafficState = 0
  ns['_update_state'](renderer)
  assert renderer._current_state == 0 and filt.x == 0.

@pytest.mark.parametrize('color,action,expected', [(1, 0, (255,75,75,255)), (2,0,(60,255,120,255)),
  (3,0,(255,185,40,255)), (0,1,(160,165,170,255)), (1,2,(255,75,75,255)), (2,3,(60,255,120,255))])
def test_ring_reports_evidence_dot_reports_action(display, color, action, expected):
  module, rl, ui = display
  plan = ui.sm['longitudinalPlan']
  plan.signalDetectionSuspended = False
  plan.signalObservationColor, plan.signalAssistAction = color, action
  module.signal_display_status.return_value = (color, False, True)
  assert module.draw_signal_assist(ui.sm, 100, 200, 32)
  assert rl.draw_circle_lines.call_count == 3
  assert all(c.args[-1] == expected for c in rl.draw_circle_lines.call_args_list)
  assert rl.draw_circle.call_count == (2 if action else 0)
  ui.sm.alive = {'longitudinalPlan': False}
  assert module.signal_assist_status(ui.sm) == (color,0)
  module.signal_display_status.return_value = (0, False, False)
  assert not module.draw_signal_assist(ui.sm, 100, 200, 32)


def test_usb_ring_is_visible_even_without_native_lamp(display):
  _, rl, ui = display
  ui.sm['longitudinalPlan'] = NS(signalDetectionSuspended=False, signalObservationColor=2, signalAssistAction=3)
  ns = methods(ROOT/'onroad/hud_renderer.py', {'_draw_carrot_traffic_light'}, dict(ui_state=ui))
  renderer = NS(_get_traffic_state=lambda:0, _get_traffic_state_carrot=lambda:0, _draw_texture_rect=Mock())
  ns['_draw_carrot_traffic_light'](renderer, 100, 200)
  renderer._draw_texture_rect.assert_not_called()
  assert rl.draw_circle_lines.call_count == 3 and rl.draw_circle.call_count == 2


def test_c4_helper_survives_native_green_fade_but_not_stale_plan(display):
  module, rl, ui = display
  ui.sm['longitudinalPlan'] = NS(signalDetectionSuspended=False, signalObservationColor=0, signalAssistAction=1)
  ns = methods(ROOT/'mici/onroad/traffic_light.py', {'is_visible', '_render'},
               dict(ui_state=ui, rl=rl, SIDE_PANEL_WIDTH=80, signal_assist_status=module.signal_assist_status,
                    signal_display_visible=module.signal_display_visible,
                    draw_signal_assist=module.draw_signal_assist, draw_signal_pause=module.draw_signal_pause,
                    draw_circle_gradient=Mock()))
  renderer = NS(_current_state=0, _alpha_filter=NS(x=0.), _radius=24, rect=NS(x=0,y=0,width=540,height=960))
  assert ns['is_visible'](renderer)
  ns['_render'](renderer, None)
  assert rl.draw_circle_lines.call_count == 3
  ui.sm.valid = {'longitudinalPlan': False}
  assert not ns['is_visible'](renderer)


def test_display_survives_inactive_control_and_unknown_stays_visible(display):
  module, rl, ui = display
  ui.sm['longitudinalPlan'] = NS(signalDetectionSuspended=False, signalObservationColor=0, signalAssistAction=0)
  module.signal_display_status.return_value = (2, True, True)
  assert module.signal_assist_status(ui.sm) == (2, 0)
  assert module.draw_signal_assist(ui.sm, 100, 200, 32)
  assert rl.draw_circle_lines.call_args.args[-1] == (33, 140, 66, 255)
  module.signal_display_status.return_value = (0, False, False)
  assert module.draw_signal_assist(ui.sm, 100, 200, 32)
  assert rl.draw_circle_lines.call_args.args[-1] == (160, 165, 170, 255)


def test_mode_zero_hides_auxiliary_even_with_old_packet(display):
  module, rl, ui = display
  module.display_requested = lambda: False
  module.signal_display_status.return_value = (2, False, True)
  assert not module.signal_display_visible(ui.sm)
  assert not module.draw_signal_assist(ui.sm, 100, 200, 32)
  rl.draw_circle_lines.assert_not_called()
