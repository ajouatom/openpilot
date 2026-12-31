from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.controls.lib.desire_lib.turn_sequence import TurnSequence
from openpilot.selfdrive.navigation import source


def step(m, side='left'):
  return NS(type='turn', modifier=side, distance=m)


@pytest.mark.parametrize('reason', ['pass', 'same', 'map', 'session', 'override', 'yaw', 'unwinding', 'jump', 'opposite', 'stale', 'no_progress'])
def test_successor(reason):
  seq = TurnSequence()
  assert seq.update(1., (1, [step(1), step(44)]), 5., 170., .2, True, True) is None
  for i in range(1, 63):
    distance = 45 - .25 * i
    if reason == 'same':
      distance = 1
    if reason == 'no_progress':
      distance = 44
    if reason == 'jump':
      distance += 35
    nav = (2 if reason == 'session' else 1, [step(distance, 'right' if reason == 'opposite' else 'left')])
    if reason == 'map' and i == 31:
      nav = None
    now = 1 + i * .05 + (1 if reason == 'stale' and i >= 20 else 0)
    state = seq.update(now, nav, 5., 55 if reason == 'unwinding' else 0., .2 if reason == 'yaw' else 0., reason == 'override', True)
    if i < 44 or reason != 'pass':
      assert state is None
  if reason == 'pass':
    assert state == 'left'
    assert seq.update(4.15, nav, 5., 0., 0., True, True) is None
    assert seq.update(4.20, nav, 5., 0., 0., False, True) is None


@pytest.mark.parametrize('loss', ['brief', 'elapsed', 'reroute', 'disconnected', 'offroute', 'explicit', 'different', 'no_status'])
def test_partial_route(monkeypatch, loss):
  src = source.RouteSource()
  v = NS(session_id='one', current=NS(turn_type=12, distance_m=25, present=True), guidance_active=True,
         route=NS(present=True, polyline=((1., 1.), (1., 2.))), off_route=False, route_advertised=True)
  now = 0.
  monkeypatch.setattr(source, 'time', NS(monotonic=lambda: now))
  assert len(src.select(True, v)) == 2
  v.route = NS(present=loss == 'explicit', polyline=())
  now = .4 if loss == 'elapsed' else .1
  if loss == 'reroute':
    v.session_id = 'other'
  if loss == 'different':
    v.current.turn_type = 13
  v.off_route = loss == 'offroute'
  v.route_advertised = loss != 'no_status'
  result = src.select(False, None if loss == 'disconnected' else v)
  if loss == 'brief':
    assert result is None
    now = .36
    assert src.select(True, v) == []
  else:
    assert result == []


def test_map_loss_while_tracking_pair():
  seq = TurnSequence()
  seq.update(1., (1, [step(1), step(44)]), 5., 170., .2, True, True)
  for i in range(1, 65):
    nav = (1, [step(45 - .25*i)])
    result = seq.update(1. + i*.05, nav, 5., 0., 0., False, i >= 54)
    if i < 60:
      assert result is None
  assert result == 'left'
  assert seq.update(4.25, nav, 5., 0., 0., False, False) is None
  assert seq.update(4.30, nav, 5., 0., 0., False, True) is None
