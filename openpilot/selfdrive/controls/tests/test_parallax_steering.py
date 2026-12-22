from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.parallax_steering import ParallaxSteering
from openpilot.selfdrive.modeld.jetlink.noo_readout import apply_readout


@pytest.fixture
def frame():
  model = log.ModelDataV2.new_message()
  model.action.parallaxMode = 2
  cs = NS(vEgo=29., leftBlinker=False, rightBlinker=False, steeringPressed=False)
  return ParallaxSteering(), cs, model.meta, model.action


@pytest.mark.parametrize('mode', [2, 3])
@pytest.mark.parametrize('phase', ['laneChangeStarting', 'laneChangeFinishing'])
def test_normal_steering_through_change_and_release(frame, phase, mode):
  gate, cs, meta, action = frame
  action.parallaxMode, action.parallaxSection = mode, 1
  meta.laneChangeState = 'preLaneChange'
  assert gate.select(0., cs, meta, action, True)
  meta.laneChangeState = phase
  assert not gate.select(.1, cs, meta, action, True)
  meta.laneChangeState = 'off'
  assert not gate.select(.2, cs, meta, action, True)
  assert gate.select(1., cs, meta, action, True)


@pytest.mark.parametrize('turn,sign', [('turnLeft', -1), ('turnRight', 1)])
def test_exit_reversal_and_reset(frame, turn, sign):
  gate, cs, meta, action = frame
  cs.vEgo = 5.
  meta.desire = turn
  assert not gate.select(1., cs, meta, None, True)
  meta.desire = 'none'
  action.desiredCurvature, action.parallaxCurvature = sign * .012, sign * .028
  assert gate.select(4., cs, meta, action, True)
  action.desiredCurvature = -sign * .006
  assert not gate.select(4.1, cs, meta, action, True)
  action.parallaxCurvature = 0.
  assert not gate.select(4.4, cs, meta, action, True)
  assert gate.select(7.1, cs, meta, action, True)
  meta.desire = turn
  assert gate.select(8., cs, meta, action, True)
  assert not gate.select(8.1, cs, meta, action, False)
  meta.desire, action.parallaxCurvature = 'none', sign * .03
  assert gate.select(8.2, cs, meta, action, True)


def test_intervention_without_candidate_and_no_longitudinal_promotion(frame):
  gate, cs, meta, action = frame
  cs.steeringPressed = True
  assert not gate.select(0., cs, meta, action, True)
  assert not gate.select(1., cs, meta, None, True)
  cs.steeringPressed = False
  assert not gate.select(1.5, cs, meta, action, True)
  assert gate.select(1.8, cs, meta, action, True)
  action.parallaxMode = 1
  assert not gate.select(2., cs, meta, action, True)
  action.parallaxMode, action.parallaxSection = 3, 4
  assert not gate.select(3., cs, meta, action, True)


def test_filter_only_on_highway_straights(frame):
  gate, cs, meta, _ = frame
  raw = .0002
  assert 0 < gate.target(cs, meta, raw, 0., .01) < raw * .11
  assert gate.target(cs, meta, -.003, 0., .01) == -.003
  assert gate.target(cs, meta, raw, -.003, .01) == raw
  cs.vEgo = 20.
  assert gate.target(cs, meta, raw, 0., .01) == raw
  cs.vEgo, cs.leftBlinker = 29., True
  assert gate.target(cs, meta, raw, 0., .01) == raw
  cs.leftBlinker, meta.desire = False, 'turnRight'
  assert gate.target(cs, meta, raw, 0., .01) == raw


@pytest.mark.parametrize('base,px,actual,mode', [(None, None, 2, 2), (.02, .03, 2, 2), (0., .01, 2, 3), (.02, .03, 1, 1), (.02, .03, 2, 0)])
def test_noo_readout_roundtrip(base, px, actual, mode):
  model = log.ModelDataV2.new_message()
  assert not model.nooReadout.present
  action = model.action
  action.desiredCurvature, action.parallaxCurvature, action.parallaxMode = .005, .01, mode
  apply_readout(action, (base, px, actual), model.nooReadout)
  with log.ModelDataV2.from_bytes(model.to_bytes()) as msg:
    trace = msg.nooReadout
    assert trace.present and trace.baseActive == (base is not None)
    assert trace.parallaxActive == (px is not None and actual == 2 and mode in (2, 3))
    assert trace.baseBefore == pytest.approx(.005)
    assert trace.parallaxBefore == pytest.approx(.01)
    assert trace.baseAfter == msg.action.desiredCurvature == pytest.approx(base if base is not None else .005)
    assert trace.parallaxAfter == msg.action.parallaxCurvature == pytest.approx(px if trace.parallaxActive else .01)


@pytest.mark.parametrize('wire_mode', [0, 1, 2])
@pytest.mark.parametrize('mode', [0, 1, 2, 3])
def test_noo_active_history_after_wire_mode_change(wire_mode, mode):
  # NOO can retain a steering correction after the wire mode drops on a turn.
  # Jetlink unpacks the mode directly from a float32 array.
  model = log.ModelDataV2.new_message()
  model.action.parallaxMode = mode
  actual = np.array([wire_mode], dtype=np.float32)[0]
  apply_readout(model.action, (.012, .018, actual), model.nooReadout)
  with log.ModelDataV2.from_bytes(model.to_bytes()) as msg:
    expected = wire_mode == 2 and mode in (2, 3)
    assert msg.nooReadout.parallaxActive is expected
    assert msg.action.parallaxCurvature == pytest.approx(.018 if expected else 0.)
    assert msg.action.desiredCurvature == pytest.approx(.012)
