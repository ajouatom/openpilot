"""Exercise the C4 renderer with real cereal messages and no graphics or IPC."""
import importlib.util
import sys
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from openpilot import cereal
from openpilot.cereal import car, log
from openpilot.selfdrive.car.parallax_auto import CURVE, SECTION
from openpilot.selfdrive.controls.lib.desire_lib.constants import LANE_CHANGE_SPEED_MIN


class Messages(dict):
  def __init__(self):
    super().__init__(carState=car.CarState.new_message(), controlsState=log.ControlsState.new_message(),
                     selfdriveState=log.SelfdriveState.new_message(), modelV2=log.ModelDataV2.new_message())
    self.updated = dict.fromkeys(self, True)
    self.valid = dict.fromkeys(self, True)
    self.alive = dict.fromkeys(self, True)
    self.seen = dict.fromkeys(self, True)
    self.logMonoTime = dict.fromkeys(self, 10_000_000_000)
    self['selfdriveState'].enabled = self['selfdriveState'].active = True
    self['controlsState'].parallaxSteeringActive = True
    self['modelV2'].parallaxHead = 'V4.2.12'
    self['modelV2'].action.parallaxMode = 2
    self['carState'].vEgo = 20.
    self['carState'].leftBlinker = True


def load_renderer(monkeypatch, sm):
  monkeypatch.setattr(cereal, 'messaging', NS(SubMaster=Messages), raising=False)
  stubs = {
    'pyray': Mock(Rectangle=lambda *a: a),
    'openpilot.selfdrive.ui.ui_state': NS(ui_state=NS(sm=sm)),
    'openpilot.system.hardware': NS(TICI=True),
    'openpilot.system.ui.lib.application': Mock(),
    'openpilot.system.ui.widgets': NS(Widget=object),
    'openpilot.system.ui.widgets.label': Mock(),
  }
  for name, stub in stubs.items():
    monkeypatch.setitem(sys.modules, name, stub)
  path = Path(__file__).resolve().parents[1] / 'mici/onroad/alert_renderer.py'
  spec = importlib.util.spec_from_file_location('_mici_blinker_test', path)
  module = importlib.util.module_from_spec(spec)
  monkeypatch.setitem(sys.modules, spec.name, module)
  spec.loader.exec_module(module)
  module.time = NS(monotonic=lambda: 10.05)
  renderer = object.__new__(module.AlertRenderer)
  renderer._prev_alert = None
  renderer._rect = NS(x=0, y=0, width=600, height=240)
  renderer._alert_y_filter = NS(x=0)
  for side in ('left', 'right'):
    setattr(renderer, '_txt_turn_signal_' + side, NS(width=104))
    setattr(renderer, '_txt_blind_spot_' + side, NS(width=134))
  return renderer


@pytest.fixture
def display(monkeypatch):
  sm = Messages()
  return sm, load_renderer(monkeypatch, sm)


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('mode', [2, 3])
def test_blinker_and_blindspot(display, side, mode):
  sm, renderer = display
  cs, action = sm['carState'], sm['modelV2'].action
  action.parallaxMode, action.parallaxSection = mode, SECTION
  cs.leftBlinker, cs.rightBlinker = side == 'left', side == 'right'
  cs.leftBlindspot, cs.rightBlindspot = cs.rightBlinker, cs.leftBlinker
  for pressed in (True, False):
    cs.steeringPressed = pressed
    alert = renderer.get_alert(sm)
    assert alert.text1 == 'Blinker seen' and not alert.text2
    assert alert.size == log.SelfdriveState.AlertSize.small and alert.status == log.SelfdriveState.AlertStatus.normal
    icon = renderer._icon_helper(alert).icon
    assert icon.side == side and icon.texture is getattr(renderer, '_txt_turn_signal_' + side)
  cs.leftBlindspot = cs.rightBlindspot = True
  for speed in (0., LANE_CHANGE_SPEED_MIN - .01):
    cs.vEgo = speed
    assert renderer.get_alert(sm).text1 == 'Blinker seen'
  cs.vEgo = LANE_CHANGE_SPEED_MIN + .01
  alert = renderer.get_alert(sm)
  assert alert.alert_type == 'laneChangeBlocked/warning'
  assert renderer._icon_helper(alert).icon.texture is getattr(renderer, '_txt_blind_spot_' + side)
  cs.leftBlinker = cs.rightBlinker = True
  assert renderer.will_render()[0] is None
  cs.leftBlinker = cs.rightBlinker = False
  assert renderer.will_render()[0] is None


@pytest.mark.parametrize('service', ['selfdriveState', 'modelV2', 'carState', 'controlsState'])
def test_fresh_data_only(display, service):
  sm, renderer = display
  for flags in (sm.alive, sm.seen, sm.valid):
    flags[service] = False
    assert renderer.get_alert(sm) is None
    flags[service] = True
  for stamp in (9_800_000_000, 10_060_000_000):
    sm.logMonoTime[service] = stamp
    assert renderer.get_alert(sm) is None


def test_requires_actual_steering(display):
  sm, renderer = display
  for key, attr, value in [('selfdriveState', 'active', False), ('selfdriveState', 'enabled', False),
                           ('controlsState', 'parallaxSteeringActive', False), ('modelV2', 'parallaxHead', '')]:
    old = getattr(sm[key], attr)
    setattr(sm[key], attr, value)
    assert renderer.get_alert(sm) is None
    setattr(sm[key], attr, old)
  for mode in (0, 1, 3):
    sm['modelV2'].action.parallaxMode = mode
    sm['modelV2'].action.parallaxSection = CURVE
    assert renderer.get_alert(sm) is None


def test_never_preempts_carrot_or_driver_alerts(display):
  sm, renderer = display
  ss = sm['selfdriveState']
  for state in ('preLaneChange', 'laneChangeStarting', 'laneChangeFinishing'):
    sm['modelV2'].meta.laneChangeState = state
    assert renderer.get_alert(sm) is None
  sm['modelV2'].meta.laneChangeState = 'off'
  ss.alertSound = 'prompt'
  assert renderer.get_alert(sm) is None
  ss.alertSound = 'none'
  ss.alertHudVisual = 'steerRequired'
  assert renderer.get_alert(sm) is None
  ss.alertHudVisual = 'none'
  ss.alertType = 'preLaneChangeLeft/warning'
  assert renderer.get_alert(sm) is None
  for event in ('preLaneChangeLeft/warning', 'laneChangeBlocked/warning', 'steerSaturated/warning'):
    ss.alertSize, ss.alertType, ss.alertText1 = 'mid', event, 'Existing message'
    alert = renderer.get_alert(sm)
    assert alert.text1 == ss.alertText1 and alert.alert_type == event
