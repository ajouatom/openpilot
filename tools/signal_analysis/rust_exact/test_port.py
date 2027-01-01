"""Run against a compiled offline library. No camera, network or Params access."""
import os
import unittest
import cv2
import numpy as np
from tools.signal_analysis.signal_tracker import SignalTracker
from tools.signal_analysis.rust_exact.adapter import RustTracker
from tools.signal_analysis.rust_exact.runtime import OPTIONS


def scene(green=False, dark=False, dx=0, glare=False):
  rgb = np.full((760, 1344, 3), 10 if dark else 120, np.uint8)
  if not dark:
    rgb[249:263, 620+dx:672+dx] = 20
    rgb[249:420, 666+dx:1000+dx] = 20
  pos = ((654 if green else 633)+dx, 256)
  cv2.circle(rgb, pos, 9 if dark else 3, (20, 210, 30) if green else (255, 20, 20), -1)
  if dark:
    if glare:
      rgb[:256] = 10
    cv2.circle(rgb, pos, 3, (255, 255, 255), -1)
  return rgb


@unittest.skipUnless(os.getenv('SIGNAL_RUST_LIB'), 'Set SIGNAL_RUST_LIB to the built library')
class TestPort(unittest.TestCase):
  def compare(self, sequence, options=OPTIONS):
    baseline = SignalTracker(**options)
    states = []
    with RustTracker(os.environ['SIGNAL_RUST_LIB'], **options) as port:
      for t, image, allow in sequence:
        reference = baseline.process(image, t, allow_green=allow)
        self.assertEqual(reference, port.process(image, t, allow_green=allow))
        states.append(reference['state'])
    return states

  def test_color_and_veto(self):
    sequence = [(1+i*.05, scene(i >= 3), i != 7) for i in range(12)]
    states = self.compare(sequence)
    self.assertEqual(states[2:8], ['red', 'unknown', 'unknown', 'unknown', 'green', 'unknown'])

  def test_night_and_gaps(self):
    times = [1., 1.1, 1.4, 1.5, 1.6, 1.9, 2.1, 2.2, 2.4, 3., 2., 2., 2.1]
    seq = [(t, scene(i >= 6, dark=True, dx=i % 2, glare=i == 5), True) for i, t in enumerate(times)]
    self.assertIn('red', self.compare(seq))
    self.compare(seq, {})
    self.compare(seq, dict(OPTIONS, conservative_green=True))

  def test_border_and_noise(self):
    rng = np.random.default_rng(712)
    seq = []
    for i, v in enumerate([0, 45, 46, 70, 100, 130, 180, 255]):
      rgb = np.full((520, 1664, 3), v, np.uint8)
      rgb[64:128, 480:780] = rng.integers(0, 256, (64, 300, 3), np.uint8)
      seq.append((i / 10, rgb[:, ::2], True))
    self.compare(seq)

  def test_bad_inputs(self):
    with RustTracker(os.environ['SIGNAL_RUST_LIB'], **OPTIONS) as port:
      for frame in (np.zeros((760, 1344), np.uint8), np.zeros((760, 1344, 3)), np.zeros((1, 1, 3), np.uint8)):
        with self.assertRaises(ValueError):
          port.process(frame, 1.)
      with self.assertRaises(ValueError):
        port.process(scene(), float('nan'))
    with self.assertRaises(ValueError):
      port.process(scene(), 1.)
