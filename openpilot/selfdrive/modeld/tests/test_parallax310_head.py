"""Portable deterministic fixtures. Expected values come from the packaged Personal v3.10.2 seed-43 head, checked against its PyTorch network."""
import unittest
from unittest.mock import patch
import numpy as np

from openpilot.selfdrive.modeld.parallax.heads.head import Head, SHAPES, weights
from openpilot.selfdrive.modeld.parallax.heads.geometry import from_grid, make_cells


def fixture(case):
  rng = np.random.RandomState(9700+case)
  def values(shape):
    return rng.randint(-512, 513, size=shape).astype(np.float32) / np.float32(512.)
  x, _, sig, summary, grid, older, _, _, _ = [values(shape) for shape in SHAPES]
  raw = values((8, 32, 512))
  early = values((8, 128, 24)).astype(np.float16)
  delta = values((8, 4))
  delta[0] = 0
  delta[:, 0] *= 20.
  delta[:, 3] = [0., .5, 1., 1.5, 3., 4.25, 6.25, 10.]
  valid = np.array([True, case != 0, case == 2, case == 2])
  available = np.array([[False]*6, [True, True, False, True, False, False], [True]*6])[case]
  history = np.array([[True]+[False]*7, [True]*4+[False, True, False, False], [True]*8])[case]
  return (x, valid, sig, summary, grid, older, available, history), raw, early, delta


REFERENCE = [
  [-0.46809983253479004, -3.0745508670806885, -0.43239906430244446, -0.7771746516227722, 0.11219210922718048, -1.3941062688827515],
  [-1.1734341382980347, -2.4433164596557617, -0.9337908029556274, -0.39851582050323486, -3.0511419773101807, -6.092758655548096],
  [-0.5950452089309692, 2.142611026763916, 1.370091199874878, 0.05973989889025688, -0.26878559589385986, 2.8119516372680664],
]


HORIZONS = [0.25, 0.5, 1., 1.5, 2., 3., 4., 6.]
SPEED = 8.5
# x, y, speed, accel, heading at HORIZONS for the three test_head fixtures at 8.5 m/s, from the packaged head
PLAN_REFERENCE = [
  [
    [2.1091, -0.0101, 8.3712, -0.5433, -0.6768],
    [4.1896, -0.0508, 8.2199, -0.2892, -1.4401],
    [8.3256, -0.2376, 8.1507, 0.1447, -3.5386],
    [12.4878, -0.5135, 8.3290, 0.4737, -4.1404],
    [16.7435, -0.9306, 8.7134, 0.4972, -4.4219],
    [25.6854, -1.7247, 8.9837, 0.3904, -3.6203],
    [34.7963, -2.0963, 9.2010, 0.1686, -0.9940],
    [54.1188, -2.0783, 9.2863, -0.3763, 4.7933],
  ],
  [
    [2.0832, 0.0022, 8.1866, -1.2984, -0.3270],
    [4.0855, -0.0076, 7.8220, -1.2359, -0.7864],
    [7.8636, -0.0575, 7.1698, -1.3213, -3.1240],
    [11.3048, -0.1802, 6.4837, -1.3073, -4.8053],
    [14.3038, -0.3670, 5.8187, -1.2920, -5.7773],
    [19.7788, -0.6107, 4.6779, -0.9421, -7.0569],
    [24.1580, -0.9137, 4.2171, -0.4176, -2.9444],
    [31.9189, -0.1493, 4.1787, 0.6258, -4.7114],
  ],
  [
    [2.0929, -0.0025, 8.2175, -1.1424, 0.6949],
    [4.1184, 0.0028, 7.9678, -0.7062, 1.4181],
    [8.0628, 0.0387, 7.8149, 0.2582, 2.7991],
    [12.0483, 0.1175, 8.2247, 1.1737, 3.4224],
    [16.3929, 0.2692, 9.0068, 1.4874, 3.6820],
    [25.9290, 0.8227, 10.6423, 1.4534, 2.0408],
    [37.3401, 1.0329, 11.7990, 1.2805, -1.5282],
    [62.7244, 2.4473, 14.4942, 1.0053, -17.8127],
  ],
]


def fixture_args(case):
  base, raw, early, delta = fixture(case)
  occ = np.stack([from_grid(grid) for grid in raw])
  cells = make_cells(early, occ, delta)
  return (*base[:-1], cells[0], base[-1])


def test_head_plan():
  model = Head()
  assert model.path(SPEED) is None
  for case, expected in enumerate(PLAN_REFERENCE):
    model.predict(*fixture_args(case))
    plan = model.path(SPEED)
    assert plan.shape == (len(HORIZONS), 6) and plan.dtype == np.float32
    np.testing.assert_array_equal(plan[:, 0], np.float32(HORIZONS))
    np.testing.assert_allclose(plan[:, 1:], expected, atol=.002)


def test_plan_leaves_driving_outputs():
  model = Head()
  without = {k: v for k, v in weights().items() if not k.startswith("plan_")}
  with patch("openpilot.selfdrive.modeld.parallax.heads.head.weights", return_value=without):
    plain = Head()
  assert model.has_plan and not plain.has_plan
  for case in range(3):
    args = fixture_args(case)
    np.testing.assert_array_equal(model.predict(*args), plain.predict(*args))
    assert plain.path(SPEED) is None


class TestParallaxHead(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.model = Head()

  def test_forecast(self):
    for case, expected in enumerate(REFERENCE):
      base, raw, early, delta = fixture(case)
      occ = np.stack([from_grid(grid) for grid in raw])
      cells = make_cells(early, occ, delta)
      args = (*base[:-1], cells[0], base[-1])
      actual = self.model.predict(*args)
      self.assertEqual(actual.shape, (6,))
      self.assertEqual(actual.dtype, np.float32)
      np.testing.assert_allclose(actual, expected, atol=.0002, rtol=.0001)
      np.testing.assert_array_equal(self.model.predict(*(v[None] for v in args)), actual)
      # Masked slots must have exactly zero influence with a current motion token available.
      base[0][~base[1]] += 5.
      base[2][~base[1]] -= 5.
      base[5][~base[6]] -= 5.
      cells[0, ~base[-1]] += 5.
      np.testing.assert_array_equal(self.model.predict(*args), actual)

  def test_invalid(self):
    base, raw, early, delta = fixture(1)
    occ = np.stack([from_grid(grid) for grid in raw])
    cells = make_cells(early, occ, delta)
    with self.assertRaises(ValueError):
      self.model.predict(*base[:-1], cells, np.zeros(8, bool))
    with self.assertRaises(ValueError):
      self.model.predict(*base[:-1], cells, base[-1].astype(np.float32))
    with self.assertRaises(ValueError):
      self.model.predict(*base[:-1], cells[:, 1:], base[-1])
    base[0][0, 1] = np.nan
    with self.assertRaises(ValueError):
      self.model.predict(*base[:-1], cells, base[-1])
    delta[2, 3] = -.1
    with self.assertRaises(ValueError):
      make_cells(early, occ, delta)
    with self.assertRaises(ValueError):
      from_grid(raw[1:3])

  def test_archive_damage(self):
    weights.cache_clear()
    with patch("pathlib.Path.read_bytes", return_value=b"damaged"):
      with self.assertRaisesRegex(ValueError, "SHA-256"):
        Head()
    weights.cache_clear()


if __name__ == "__main__":
  unittest.main()
