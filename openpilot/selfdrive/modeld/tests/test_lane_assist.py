from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.modeld.lane_assist import DT_MDL
from openpilot.selfdrive.modeld import lane_assist as la

X = np.array([0., 6.75, 18.75, 36.75, 60.75])
V = 30.


def lines(offset=0., width=3.5, heading=0., curvature=0.):
  # offset: car position right of the lane center (m). heading: car heading right of the road (rad). curvature: road, + = right
  center = -offset - heading * X + curvature * X ** 2 / 2.
  return X, center - width / 2., center + width / 2.


def run(n, offset=0., v=V, probs=(0.95, 0.95), blinker=False, lane_change=False, active=True, assist=None, **kw):
  assist = assist or la.LaneAssist()
  out = 0.
  for _ in range(n):
    out = assist.update(v, *lines(offset, **kw), *probs, blinker, lane_change, active)
  return out, assist


def test_sign():
  # car left of the center: steer right (+). car right of the center: steer left (-)
  assert run(100, offset=-0.5)[0] > 0.
  assert run(100, offset=0.5)[0] < 0.
  # car points left of the road: steer right
  assert run(100, heading=-0.01)[0] > 0.


def test_zero_when_centered():
  assert abs(run(100)[0]) < 1e-9
  # a centered car on a curved road gets no correction: the road curve is not part of the error
  assert abs(run(100, curvature=1e-3)[0]) < 1e-6


def test_bound():
  for offset in (-1.4, 1.4):
    out, _ = run(200, offset=offset)
    assert abs(out) * V ** 2 <= la.MAX_LAT_ACCEL + 1e-6
    assert abs(out) * V ** 2 > 0.9 * la.MAX_LAT_ACCEL


def test_gates():
  assert run(100, offset=0.5, v=15.)[0] == 0.
  assert run(100, offset=0.5, probs=(0.3, 0.4))[0] == 0.
  assert run(100, offset=0.5, width=2.5)[0] == 0.
  assert run(100, offset=0.5, width=5.)[0] == 0.
  assert run(100, offset=0.5, blinker=True)[0] == 0.
  assert run(100, offset=0.5, lane_change=True)[0] == 0.
  assert run(100, offset=0.5, active=False)[0] == 0.
  assert run(100, offset=2.0)[0] == 0.
  # one line weak near the car (the car is close to it) keeps the assist on
  assert run(100, offset=0.7, probs=(0.95, 0.2))[0] < 0.


def test_blinker_hold():
  _, a = run(10, offset=0.5, blinker=True)
  out, a = run(round(la.BLINKER_HOLD_T / DT_MDL) - 5, offset=0.5, assist=a)
  assert out == 0.
  out, _ = run(round(la.FADE_IN_T / DT_MDL) + 20, offset=0.5, assist=a)
  assert out < 0.


def test_fade_no_step():
  a = la.LaneAssist()
  seq = [a.update(V, *lines(0.5), 0.95, 0.95, False, False, True) for _ in range(100)]
  seq += [a.update(V, *lines(0.5), 0.95, 0.95, True, False, True) for _ in range(40)]
  steps = np.abs(np.diff(np.r_[0., seq])) * V ** 2
  # the largest change in one frame is a small part of the bound, on the way in and on the way out
  assert steps.max() < 0.1 * la.MAX_LAT_ACCEL
  assert seq[-1] == 0.
  # it takes about FADE_IN_T to reach the full correction
  full = np.flatnonzero(np.abs(seq[:100]) >= 0.95 * np.abs(seq[99]))[0]
  assert la.FADE_IN_T - 0.5 < full * DT_MDL < la.FADE_IN_T + 1.0


def test_disabled():
  enabled = la.ENABLED
  try:
    la.ENABLED = False
    assert run(100, offset=0.5)[0] == 0.
  finally:
    la.ENABLED = enabled


@pytest.mark.parametrize('mode,section,allowed', [(0, 0, False), (1, 0, False), (2, 0, True),
                                                 (3, 1, True), (3, 3, True), (3, 4, False), (3, 5, False)])
def test_only_admitted_parallax_steering(mode, section, allowed):
  class State(dict):
    valid = alive = {'carControl': True}
    logMonoTime = {'carControl': 10_000_000_000}

  cs = NS(leftBlinker=False, rightBlinker=False, canValid=True, steeringPressed=False, vEgo=30.)
  sm = State(carState=cs, carControl=NS(latActive=True))
  assist = la.LaneAssist()
  action = NS(parallaxMode=mode, parallaxSection=section, parallaxCurvature=0., desiredCurvature=.003)
  lanes = np.zeros((1, 4, 33, 2))
  lanes[0, 1, :, 0], lanes[0, 2, :, 0] = -1.25, 2.25
  data = dict(lane_lines=lanes, lane_lines_prob=np.zeros((1, 8)))
  data['lane_lines_prob'][0, [3, 5]] = .95
  for i in range(80):
    action.parallaxCurvature = 0.
    assist.apply(action, data, sm, i, False, 10.01)
  assert (action.parallaxCurvature > 0.) == allowed
  assert action.desiredCurvature == .003 and action.parallaxCurvature * cs.vEgo**2 <= .3
  for i, reason in enumerate(('inactive', 'stale', 'driver', 'changing', 'invalid', 'gap')):
    cs.steeringPressed = reason == 'driver'
    sm['carControl'].latActive = reason != 'inactive'
    assist.weight, assist.correction = 1., .3
    action.parallaxCurvature = .001
    assist.apply(action, {} if reason == 'invalid' else data, sm, 80 + i + int(reason == 'gap'),
                 reason == 'changing', 11. if reason == 'stale' else 10.01)
    assert action.parallaxCurvature == .001 and assist.weight == 0.
