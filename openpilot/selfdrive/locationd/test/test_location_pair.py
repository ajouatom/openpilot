"""The camera pair must have the same posterior, residuals and replay history as two calls."""
import unittest
from unittest.mock import Mock

import numpy as np

from openpilot.selfdrive.locationd.locationd import MAX_FILTER_REWIND_TIME
from openpilot.selfdrive.locationd.models.constants import GENERATED_DIR, ObservationKind
from openpilot.selfdrive.locationd.models.pose_kf import PoseKalman


ROT = ObservationKind.CAMERA_ODO_ROTATION
TRANS = ObservationKind.CAMERA_ODO_TRANSLATION
CAMERA = (np.array([.04, -.01, .002]), np.diag([.02, .01, .04]),
          np.array([17.2, .2, -.1]), np.diag([.11, .06, .07]))


class TestLocationPair(unittest.TestCase):
  def setUp(self):
    self.reference = PoseKalman(GENERATED_DIR, MAX_FILTER_REWIND_TIME)
    self.paired = PoseKalman(GENERATED_DIR, MAX_FILTER_REWIND_TIME)
    self.assertTrue(hasattr(self.paired.filter, "predict_and_update_pair"), "rebuild rednose before running this test")

  def assert_state(self):
    self.assertEqual(self.reference.t, self.paired.t)
    self.assertEqual(self.reference.x.tobytes(), self.paired.x.tobytes())
    self.assertEqual(self.reference.P.tobytes(), self.paired.P.tobytes())

  def sensor(self, t):
    for kf in (self.reference, self.paired):
      kf.predict_and_observe(t, ObservationKind.PHONE_GYRO, np.array([.02, -.03, .04]))

  def compare(self, t, *, accepted=True):
    r, R, v, V = CAMERA
    first = self.reference.predict_and_observe(t, ROT, r, R[None])
    second = self.reference.predict_and_observe(t, TRANS, v, V[None])
    actual = self.paired.observe_camera(t, *CAMERA)
    if accepted:
      self.assertIsNotNone(actual)
      expected = second[1], second[3], first[6][0], second[6][0]
      for a, b in zip(actual, expected, strict=True):
        self.assertEqual(a.shape, b.shape)
        self.assertEqual(a.tobytes(), b.tobytes())
    else:
      self.assertIsNone(first)
      self.assertIsNone(second)
      self.assertIsNone(actual)
    self.assert_state()

  def test_initial_same_time_and_forward(self):
    for t in (1., 1., 1.1):
      self.compare(t)

  def test_rewind_and_replay_through_both_checkpoints(self):
    for i in range(121):
      self.sensor(1. + .005 * i)
    for t in (1.45, 1.45, 1.25, 1.52, 1.61):
      self.compare(t)
    self.sensor(1.62)
    self.assert_state()

  def test_history_and_time_limits(self):
    for i in range(601):
      self.sensor(i * .001)
    self.compare(.04, accepted=False)  # older than the 512 stored checkpoints
    self.compare(.09)
    self.sensor(1.5)
    self.compare(.6, accepted=False)  # outside the 0.8 s rewind window
    self.compare(.7)

  def test_reset_drops_history(self):
    self.compare(1.)
    for kf in (self.reference, self.paired):
      kf.init_state(PoseKalman.initial_x, covs=PoseKalman.initial_P, filter_time=2.)
    self.compare(1.95, accepted=False)
    self.compare(2.)

  def test_old_extension(self):
    original = self.paired.filter
    # Expose only the interface available before the paired extension was built.
    self.paired.filter = Mock(spec=['state', 'covs', 'get_filter_time', 'predict_and_update_batch'], wraps=original)
    self.sensor(1.)
    self.sensor(1.2)
    self.compare(1.1)

  def test_bad_shape_does_not_update_filter(self):
    self.compare(1.)
    with self.assertRaises(ValueError):
      self.paired.observe_camera(.95, *CAMERA[:3], np.eye(2))
    self.assert_state()
