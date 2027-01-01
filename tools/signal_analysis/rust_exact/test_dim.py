"""Safety regressions for the stopped-vehicle observer."""
import os
from types import SimpleNamespace
import unittest

import cv2
import numpy as np

from tools.signal_analysis.rust_exact.adapter import RustTracker
from tools.signal_analysis.rust_exact.runtime import OPTIONS, WaitCadence, stopped_in_drive


class TestWait(unittest.TestCase):
  def test_gate(self):
    valid = dict(canValid=True, canTimeout=False, gearShifter='drive', standstill=True, vEgo=0., gasPressed=False)
    car = SimpleNamespace(**valid)
    self.assertTrue(stopped_in_drive(car, True, 20_000_000))
    for age in (-1, 131_000_000):
      self.assertFalse(stopped_in_drive(car, True, age))
    self.assertFalse(stopped_in_drive(car, False, 0))
    for change in [dict(gearShifter='park'), dict(gearShifter='reverse'), dict(standstill=False),
                   dict(gasPressed=True), dict(vEgo=.2), dict(canTimeout=True), dict(canValid=False)]:
      self.assertFalse(stopped_in_drive(SimpleNamespace(**(valid | change)), True, 0))

  def test_fresh_red_and_reset(self):
    cadence = WaitCadence()
    red = dict(state='red', tracks=[dict(age=0., seen_red=True, state='red', support_state='red')])
    unknown = dict(state='unknown', tracks=[])
    self.assertFalse(cadence.update(0, True, unknown))
    self.assertFalse(cadence.update(10, False, red))
    self.assertTrue(cadence.update(20, True, red))
    for i in (1, 2, 3):
      self.assertTrue(cadence.update(20+200_000_000*i, True, unknown))
    self.assertFalse(cadence.update(620_000_000, True, unknown))
    self.assertTrue(cadence.update(720_000_000, True, red))
    self.assertFalse(cadence.update(750_000_000, True, dict(state='green')))
    self.assertTrue(cadence.update(800_000_000, True, red))
    self.assertFalse(cadence.update(810_000_000, False, unknown))
    self.assertTrue(cadence.update(830_000_000, True, red))
    self.assertFalse(cadence.update(830_000_000, True, unknown))
    self.assertTrue(cadence.update(880_000_000, True, red))
    self.assertFalse(cadence.update(1_200_000_000, True, unknown))
    red['tracks'][0]['age'] = .1
    self.assertFalse(cadence.update(1_300_000_000, True, red))

  def test_cpu_budget(self):
    for cost in (5_000_000, 30_000_000, 56_000_000, 100_000_001):
      self.assertEqual(WaitCadence.period_ns(cost, False), max(50_000_000, cost*2))
      period = WaitCadence.period_ns(cost, True)
      self.assertGreaterEqual(period, 50_000_000)
      self.assertLessEqual(cost/period, .70)


def image(red=False, color=None, dx=0):
  rgb = np.full((360, 640, 3), 150, np.uint8)
  rgb[90:110, 275:339] = 18
  if red:
    cv2.circle(rgb, (283, 100), 5, (180, 20, 20), -1)
  if color:
    cv2.circle(rgb, (328+dx, 100), 4, color, -1)
  return rgb


DIM = (5, 82, 64)


@unittest.skipUnless(os.getenv('SIGNAL_RUST_LIB'), 'Set SIGNAL_RUST_LIB to the built library')
class TestDim(unittest.TestCase):
  def run_scene(self, tail, *, prior=None, stopped=True, enabled=True, veto=-1, gap=0.):
    with RustTracker(os.environ['SIGNAL_RUST_LIB'], **OPTIONS, recover_red=True, faster_green=True, dim_green=enabled) as tr:
      for i in range(5):
        tr.process(image(red=True) if prior is None else prior, 1+i*.05, stopped=stopped)
      return [tr.process(rgb, 1.25+i*.05+gap, stopped=stopped, allow_green=i != veto) for i, rgb in enumerate(tail)]

  def test_dim_confirmed_only_after_steady_change(self):
    frames = [image(color=DIM)]*5
    for opts in [dict(enabled=False), dict(stopped=False), dict(prior=image()), dict(gap=.30), dict(veto=1)]:
      self.assertFalse(any(r['state'] == 'green' for r in self.run_scene(frames, **opts)))
    results = self.run_scene(frames)
    self.assertEqual([r['state'] for r in results], ['red', 'red', 'green', 'green', 'green'])
    self.assertEqual(results[2]['tracks'][0]['confirmation'], 'dim_green')

  def test_no_sky_arrow_rim_or_simultaneous_red(self):
    for candidate in (image(color=(91, 131, 138)), image(color=(105, 137, 153)), image(color=DIM, dx=-15),
                      image(color=DIM, dx=7), image(red=True, color=DIM), image(color=(0, 36, 12))):
      self.assertFalse(any(t.get('confirmation') == 'dim_green' for r in self.run_scene([candidate]*5) for t in r['tracks']))

  def test_lost_or_flickering_light(self):
    on, off = image(color=DIM), image()
    self.assertFalse(any(r['state'] == 'green' for r in self.run_scene([on, on, off, on, on, off])))
    self.assertNotEqual(self.run_scene([on]*4 + [off])[-1]['state'], 'green')
