"""Protect a model stop from a color-only departure during immediate left guidance."""
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.carrot.signal_start_guard import SignalStartGuard
from tools.signal_analysis.replay_signal_assist import REPO, planner_class
from tools.signal_analysis.test_signal_assist_planner import inputs


def stopped_planner():
  cls, ns = planner_class((REPO / 'openpilot/selfdrive/carrot/carrot_functions.py').read_text(encoding='utf-8'))
  ns['get_carrot_man'] = lambda sm: sm.get('carrotMan')
  sm = inputs(distance=3.)
  sm['modelV2'].velocity.x = [0.] * 33
  sm['carState'].standstill = True
  return cls(start_guard=SignalStartGuard()), sm


def guidance(kind='turn left', distance=37.):
  return SimpleNamespace(atcType=kind, xDistToTurn=distance, desiredSpeed=34., activeCarrot=2, trafficState=0)


def step(p, sm, i, color, mode='acc', enabled=True):
  t = i * .05
  obs = dict(timestamp=t, frame_id=i, session='test', tracks=[dict(box=[640, 250, 680, 270], raw=color)])
  p.update(sm, 80., mode, start_observation=obs if color else None,
           start_context=dict(now=t, enabled=enabled, valid=True, drive=True))


@pytest.mark.parametrize('mode', ['acc', 'blended'])
@pytest.mark.parametrize('nav_window', [(0, 100), (0, 18), (24, 32), (42, 50)])
def test_left_guidance_survives_navigation_loss_and_missing_frames(mode, nav_window):
  p, sm = stopped_planner()
  for i in range(100):
    sm['carrotMan'] = guidance() if nav_window[0] <= i < nav_window[1] else None
    # In the late-guidance case another departure gate is still active on the green edge.
    sm['carState'].brakePressed = nav_window[0] == 42 and i < 48
    step(p, sm, i, 'red' if i < 20 else None if 54 <= i < 57 else 'green', mode)
    if i >= 10:
      assert not p.signal_green_active and p.xState.name == 'e2eStopped' and p.v_cruise == 0
  assert p.start_decision.green_confirmed  # the detector itself still reports its evidence


@pytest.mark.parametrize('kind,distance', [('none', 0), ('turn left prepare', 400), ('atc left', 80),
                                           ('turn left', 0), ('turn left', 120), ('turn right', 30), ('fork left', 33)])
def test_other_guidance_keeps_normal_green(kind, distance):
  p, sm = stopped_planner()
  sm['carrotMan'] = guidance(kind, distance)
  for i in range(100):
    step(p, sm, i, 'red' if i < 20 else 'green')
  assert p.signal_green_active and p.xState.name == 'e2eCruise' and p.v_cruise > 0


@pytest.mark.parametrize('reset', ['depart', 'gas', 'disable'])
def test_left_guidance_does_not_leak_into_next_stop(reset):
  p, sm = stopped_planner()
  sm['carrotMan'] = guidance()
  for i in range(45):
    step(p, sm, i, 'red' if i < 20 else 'green')
  assert p._signal_left_wait
  sm['carrotMan'] = None
  sm['carState'].gasPressed = reset == 'gas'
  sm['carState'].vEgo = 5. if reset == 'depart' else 0.
  step(p, sm, 45, None, enabled=reset != 'disable')
  assert not p._signal_left_wait
  sm['carState'].gasPressed = False
  sm['carState'].vEgo = 0.
  for i in range(260, 360):
    step(p, sm, i, 'red' if i < 280 else 'green')
  assert p.signal_green_active and p.xState.name == 'e2eCruise'


def test_lead_loss_does_not_promote_unclassified_green():
  p, sm = stopped_planner()
  lead = sm['radarState'].leadOne
  lead.dRel = 4.
  for i in range(100):
    sm['carrotMan'] = guidance() if i < 20 else None
    lead.status = i < 50
    step(p, sm, i, 'red' if i < 20 else 'green')
    if i == 48:
      assert p.xState.name == 'lead' and p.signal_follow_green
    assert not p.signal_green_active
  assert p.xState.name == 'e2eStopped' and p.v_cruise == 0


def test_independent_model_go_is_not_replaced_by_a_navigation_stop():
  p, sm = stopped_planner()
  sm['carrotMan'] = guidance()
  for i in range(100):
    if i == 20:
      sm['modelV2'].position.x = [100.*j/32 for j in range(33)]
      sm['modelV2'].velocity.x = [0.] + [15.]*32
    step(p, sm, i, 'red' if i < 20 else 'green')
    assert not p.signal_green_active
    if 10 <= i < 20:
      assert p.start_decision.hold and p.xState.name == 'e2eStopped'
  assert p.start_decision.green_confirmed
  assert p.xState.name == 'e2eCruise' and p.v_cruise > 0
