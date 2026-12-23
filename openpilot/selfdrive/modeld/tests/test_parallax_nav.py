"""Upstream V4 map head fixtures. Jetlink runs without a Parallax map."""
import json
import unittest

import numpy as np

from openpilot.selfdrive.modeld.parallax import mapinput, navinput
from openpilot.selfdrive.modeld.parallax.heads import v4
from openpilot.selfdrive.modeld.parallax.heads.v4 import V4Head
from openpilot.selfdrive.modeld.tests.test_parallax_v4 import inputs

SHAPES = {'c1.weight': (16, 3, 4, 4), 'c1.bias': (16,), 'c2.weight': (32, 16, 3, 3), 'c2.bias': (32,), 'c3.weight': (48, 32, 3, 3), 'c3.bias': (48,),
          'c4.weight': (32, 48, 3, 3), 'c4.bias': (32,), 'seen.weight': (128, 2048), 'seen.bias': (128,), 'told.weight': (64, navinput.NUMBERS),
          'told.bias': (64,), 'told2.weight': (64, 64), 'told2.bias': (64,), 'mix.weight': (128, navinput.FEATURE + 32), 'mix.bias': (128,)}


def nav_case(side=1, own_place=False, joined=True):
  """a made-up crossing: the route turns off 80 m ahead to the side (1 right, -1 left). own_place: for a head with nav.roads_only 2, the car is 3 m
  beside the route's line, or 40 m from its start when it did not join it yet"""
  line = np.array([[0., -60.], [0., 80.], [side * 900., 80.]])
  roads = np.array([[0., -500.], [0., 500.], [-500., 80.], [500., 80.]]), [0, 2, 4], [175, 135]
  changes, limits = [(140., 'turn', side)], (56., 72., 80.)
  if own_place:
    made = mapinput.nav_input(*(((3., -1.), 4., 1.) if joined else ((40., -70.), 300., 0.)), roads, (line, 60. if joined else None, changes, *limits))
  else:
    made = navinput.nav_input(line, 60., changes, roads, *limits)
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
    weights = v4.weights()
    self.assertEqual(weights['nav.roads_only'].item(), 2)
    self.assertEqual(weights['nav.told.weight'].shape[-1], mapinput.NUMBERS)
    self.assertEqual(len(reference), 3)
    model = V4Head()
    for (side, joined), cases in zip([(1, True), (-1, True), (1, False)], reference, strict=True):
      feature = mapinput.encode(weights, *nav_case(side, own_place=True, joined=joined))
      self.assertEqual(feature.shape, (mapinput.FEATURE,))
      self.assertTrue(np.isfinite(feature).all())
      self.assertEqual(len(cases), 3)
      for i, expected in enumerate(cases):
        np.testing.assert_allclose(model.predict(*inputs(i), nav=feature), expected, atol=.0002, rtol=.0001)


class TestPicture(unittest.TestCase):
  def test_the_picture_is_read(self):
    """The packaged weights must not ignore the picture: the V4.2.13 ones give the same feature for every picture."""
    weights = v4.weights()
    north = np.array([[0., -100.], [0., 500.]]), np.array([0, 2]), np.array([255], np.uint8)
    features = [mapinput.encode(weights, *mapinput.nav_input((0., 0.), course, 0., north)) for course in (0., 20., 90., 180.)]
    for i in range(len(features)):
      for j in range(i):
        self.assertGreater(np.abs(features[i] - features[j]).max(), 1e-3)


class TestRoadsOnly(unittest.TestCase):
  """The map without a route: the car is at its GPS place, up is its course."""
  ROADS = np.array([[0., -100.], [0., 500.], [-300., 200.], [300., 200.]]), np.array([0, 2, 4]), np.array([135, 255], np.uint8)  # north; crossing it

  def test_picture(self):
    picture, numbers = navinput.roads_only((30., 0.), 0., 20., self.ROADS)
    self.assertFalse(picture[1:].any() or numbers.any())
    street = np.flatnonzero(picture[0, 180] > 60).mean()  # 30 m to the left
    self.assertAlmostEqual(street, navinput.PX / 2 - 30 / navinput.M_PER_PX, delta=1)
    crossing = np.flatnonzero(picture[0, :, 200] > 200).mean()  # 200 m - 20 m ahead
    self.assertAlmostEqual(crossing, navinput.PX * navinput.CAR_AT - 180 / navinput.M_PER_PX, delta=1)
    # the same place reached in reverse, facing east
    picture, _ = navinput.roads_only((40., 20.), 90., -10., self.ROADS)
    self.assertAlmostEqual(np.flatnonzero(picture[0, :, 100] > 60).mean(), navinput.PX * navinput.CAR_AT + 30 / navinput.M_PER_PX, delta=1)

  def test_no_map(self):
    self.assertIsNone(navinput.roads_only((0., 0.), None, 0., self.ROADS))
    self.assertIsNone(navinput.roads_only((0., np.nan), 0., 0., self.ROADS))
    self.assertIsNone(navinput.roads_only((5e3, 0.), 0., 0., self.ROADS))
    self.assertIsNone(navinput.roads_only((0., 0.), 0., 0., (np.empty((0, 2)), np.array([0]), np.empty(0, np.uint8))))

  def test_course(self):
    self.assertIsNone(navinput.hold_course(None, 200., 0.))
    self.assertEqual(navinput.hold_course(None, 200., 2.), 200.)
    self.assertEqual(navinput.hold_course(40., 200., 1.5), 40.)
    self.assertEqual(navinput.hold_course(40., 200., 2., reverse=True), 20.)
