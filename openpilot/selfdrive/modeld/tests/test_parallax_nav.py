"""Upstream V4 map head fixtures. Jetlink runs without a Parallax map."""
import json
import unittest

import numpy as np

from openpilot.selfdrive.modeld.parallax import navinput
from openpilot.selfdrive.modeld.parallax.heads import v4
from openpilot.selfdrive.modeld.parallax.heads.v4 import V4Head
from openpilot.selfdrive.modeld.tests.test_parallax_v4 import inputs

SHAPES = {'c1.weight': (16, 3, 4, 4), 'c1.bias': (16,), 'c2.weight': (32, 16, 3, 3), 'c2.bias': (32,), 'c3.weight': (48, 32, 3, 3), 'c3.bias': (48,),
          'c4.weight': (32, 48, 3, 3), 'c4.bias': (32,), 'seen.weight': (128, 2048), 'seen.bias': (128,), 'told.weight': (64, navinput.NUMBERS),
          'told.bias': (64,), 'told2.weight': (64, 64), 'told2.bias': (64,), 'mix.weight': (128, navinput.FEATURE + 32), 'mix.bias': (128,)}


def nav_case(side=1):
  """a made-up crossing: the route turns off 80 m ahead to the side (1 right, -1 left)"""
  line = np.array([[0., -60.], [0., 80.], [side * 900., 80.]])
  roads = np.array([[0., -500.], [0., 500.], [-500., 80.], [500., 80.]]), [0, 2, 4], [175, 135]
  made = navinput.nav_input(line, 60., [(140., 'turn', side)], roads, 56., 72., 80.)
  assert made is not None
  return made


def map_weights(seed=0):
  """the packaged weights with random map weights"""
  weights, random = v4.weights(), np.random.RandomState(seed)
  shapes = SHAPES | {'out.weight': (weights['memoryout.weight'].shape[1], 128)}
  return dict(weights) | {f'nav.{k}': random.normal(0., .05, (1, *shape)).astype(np.float32) for k, shape in shapes.items()}


def without_map():
  return {k: v for k, v in v4.weights().items() if not k.startswith('nav.')}


def head(weights):
  return V4Head(parameters=weights)


class TestHead(unittest.TestCase):
  def test_no_map_is_the_head_without_map_weights(self):
    plain, mapped = head(without_map()), head(map_weights())
    self.assertEqual((plain.has_nav, mapped.has_nav), (False, True))
    for case in range(3):
      args = inputs(case)
      np.testing.assert_array_equal(plain.predict(*args), mapped.predict(*args, nav=None))
      np.testing.assert_array_equal(plain.path(10.), mapped.path(10.))
      np.testing.assert_array_equal(plain.blinker, mapped.blinker)

  def test_the_map_changes_the_forecast(self):
    weights = map_weights()
    model = head(weights)
    right, left = (navinput.encode(weights, *nav_case(side)) for side in (1, -1))
    args = inputs(0)
    out = [model.predict(*args, nav=nav) for nav in (None, right, left)]
    self.assertFalse(np.array_equal(out[0], out[1]) or np.array_equal(out[1], out[2]))

  def test_bad_input(self):
    with self.assertRaises(ValueError):
      head(map_weights()).predict(*inputs(0), nav=np.full(navinput.FEATURE, np.nan, np.float32))
    with self.assertRaises(ValueError):
      head(without_map()).predict(*inputs(0), nav=np.zeros(navinput.FEATURE, np.float32))

  def test_training_reference(self):
    reference = json.loads(v4.MANIFEST.read_text()).get('nav_reference')
    if 'nav.out.weight' not in v4.weights():
      self.skipTest('weights without a map input')
    assert reference is not None
    model = V4Head()
    for side, cases in zip((1, -1), reference, strict=True):
      feature = navinput.encode(v4.weights(), *nav_case(side))
      for case, expected in enumerate(cases):
        np.testing.assert_allclose(model.predict(*inputs(case), nav=feature), expected, atol=.0002, rtol=.0001)
