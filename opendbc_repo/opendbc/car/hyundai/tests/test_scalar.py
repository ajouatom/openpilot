import itertools
import struct

import numpy as np

from opendbc.car.hyundai.scalar import clip_float, interp_float


def test_float_clip_matches_numpy_boundaries_and_random_values():
  edges = [-np.inf, -3., -0., 0., 2., np.inf, np.nan]
  rng = np.random.default_rng(42)
  values = itertools.chain(itertools.product(edges, repeat=3), rng.normal(size=(10000, 3)))
  for value, lower, upper in values:
    expected = float(np.clip(value, lower, upper))
    actual = clip_float(value, lower, upper)
    assert struct.pack('d', actual) == struct.pack('d', expected)


def test_scalar_interpolation_matches_controller_tables():
  from opendbc.car.hyundai.carcontroller import CANFD_JERK_LOWER_ACCEL_BP, CANFD_JERK_LOWER_LIMIT_V, \
    LOW_SPEED_ANGLE_RATE_RAMP_SPEED, MID_SPEED_ANGLE_RATE_LIMIT_SPEED, PRE_OVERRIDE_START_RATIO, PRE_OVERRIDE_FULL_RATIO

  rng = np.random.default_rng(581)
  for xp, fp in (
    (CANFD_JERK_LOWER_ACCEL_BP, CANFD_JERK_LOWER_LIMIT_V),
    ((0., LOW_SPEED_ANGLE_RATE_RAMP_SPEED, MID_SPEED_ANGLE_RATE_LIMIT_SPEED), (0.8, 1.1, 0.8)),
    ((0.1, 0.2, 0.4), (2., 1.5, 0.8)),
    ((0.1, 0.2, 0.3, 0.4), (0.5, 0.8, 1.5, 3.)),
    ((0, 1, 2, 3), (0.1, 1., 2., 3.)),
    ((PRE_OVERRIDE_START_RATIO, PRE_OVERRIDE_FULL_RATIO), (0., 1.)),
    ((0.6, 0.8), (1., 0.)),
  ):
    xs = np.concatenate((xp, np.nextafter(xp, -np.inf), np.nextafter(xp, np.inf),
                         [-np.inf, -0., np.inf, np.nan], rng.uniform(xp[0] - .1, xp[-1] + .1, 2000)))
    actual = np.array([interp_float(x, xp, fp) for x in xs])
    assert actual.tobytes() == np.interp(xs, xp, fp).tobytes()
