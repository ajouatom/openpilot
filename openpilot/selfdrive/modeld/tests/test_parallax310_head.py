"""Portable deterministic fixtures. Expected values come from the packaged Personal v3.10.4 seed-43 head, checked against its PyTorch network."""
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
  [-0.3202972412109375, -2.7235138416290283, -0.9001145958900452, -0.9888741374015808, 0.07537678629159927, -2.1523916721343994],
  [-0.9380807280540466, -2.178673028945923, -1.3484508991241455, -0.5229765772819519, -2.424142360687256, -5.809969425201416],
  [-0.4200722873210907, 2.907371759414673, 1.8876597881317139, 0.06850553303956985, 0.1670810729265213, 3.243422031402588],
]


HORIZONS = [0.25, 0.5, 1., 1.5, 2., 3., 4., 6.]
SPEED = 8.5
# x, y, speed, accel, heading at HORIZONS for the three test_head fixtures at 8.5 m/s, from the packaged head
PLAN_REFERENCE = [
  [
    [2.0991, -0.0078, 8.2951, -0.7543, -0.9739],
    [4.1470, -0.0378, 8.1407, -0.5584, -2.1685],
    [8.1657, -0.1852, 7.9346, 0.0121, -4.6326],
    [12.1649, -0.4569, 8.0407, 0.4367, -5.5349],
    [16.2693, -0.7641, 8.4008, 0.4988, -5.4469],
    [24.8941, -1.2705, 8.8715, 0.4152, -2.5202],
    [34.2352, -1.5162, 9.2174, 0.2144, 1.6758],
    [53.7424, -0.9953, 8.9118, -0.3992, -2.3943],
  ],
  [
    [2.0855, -0.0016, 8.2317, -1.0675, -0.6619],
    [4.1088, -0.0079, 7.9403, -0.9556, -1.5093],
    [7.9727, -0.0833, 7.4021, -0.9357, -3.8779],
    [11.6013, -0.1393, 6.9619, -0.8163, -5.8799],
    [14.9515, -0.3323, 6.5839, -0.8655, -7.7541],
    [21.3196, -0.9227, 5.9017, -0.6273, -9.7779],
    [26.8110, -1.4342, 5.2294, -0.3574, -8.6167],
    [38.1746, -2.1051, 4.8739, -0.0313, -9.0050],
  ],
  [
    [2.0899, -0.0108, 8.2655, -0.7219, -0.0154],
    [4.1369, -0.0310, 8.1067, -0.4944, 0.3088],
    [8.1497, -0.0677, 8.0455, 0.3258, 1.3870],
    [12.2673, -0.0862, 8.3424, 0.9093, 2.4810],
    [16.6160, -0.1168, 9.1042, 1.1537, 3.0152],
    [26.3826, -0.0756, 10.2100, 0.9846, 3.6152],
    [37.0655, -0.3204, 11.1392, 0.5925, 3.2203],
    [60.6023, -0.5407, 11.7452, 0.2842, -5.1188],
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
