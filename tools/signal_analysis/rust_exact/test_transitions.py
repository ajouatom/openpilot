"""Offline regression cases for the opt-in temporal extensions."""
import os
import unittest

import cv2
import numpy as np

from tools.signal_analysis.rust_exact.adapter import RustTracker
from tools.signal_analysis.rust_exact.runtime import OPTIONS


def lamp(red, green=False, extra=False):
  # Yellow-clipped center and thin red halo. The old red proposal misses it.
  rgb = np.full((360, 640, 3), 160, np.uint8)
  rgb[110:126, 292:337] = 24
  rgb[110:185, 334:400] = 24
  if red:
    cv2.circle(rgb, (300, 118), 4, (255, 10, 10), -1)
    cv2.circle(rgb, (300, 118), 3, (255, 225, 110), -1)
  if green:
    cv2.circle(rgb, (330, 118), 3, (10, 240, 110), -1)
  if extra:
    cv2.circle(rgb, (314, 118), 4, (255, 10, 10), -1)
    cv2.circle(rgb, (314, 118), 3, (255, 225, 110), -1)
  return rgb


@unittest.skipUnless(os.getenv('SIGNAL_RUST_LIB'), 'Set SIGNAL_RUST_LIB to the built library')
class TestTransitions(unittest.TestCase):
  def observe(self, frames, *, step=.05, faster=True, recover=True, veto=-1, gap=0.):
    with RustTracker(os.environ['SIGNAL_RUST_LIB'], **OPTIONS, faster_green=faster, recover_red=recover) as tr:
      return [tr.process(rgb, 1.+i*step+(gap if i >= 4 else 0.), allow_green=i != veto) for i, rgb in enumerate(frames)]

  def test_independent_flags(self):
    seq = [lamp(True)]*4 + [lamp(False, True)]*5
    for faster in (False, True):
      for recover in (False, True):
        results = self.observe(seq, faster=faster, recover=recover)
        start = next((i for i, r in enumerate(results) if r['state'] == 'green'), None)
        self.assertEqual(start, (6 if faster else 7) if recover else None)
        if recover:
          track = results[start]['tracks'][0]
          self.assertEqual(track['confirmation'], 'rechecked_red')
          self.assertFalse(track['seen_red'])
          self.assertGreaterEqual(track['support_count'], 3)

  def test_ambiguous_missing_or_still_lit(self):
    green = lamp(False, True)
    for prior, current in [(lamp(False), green), (lamp(True, extra=True), green), (lamp(True), lamp(True, True)),
                           (lamp(True, True), green), (lamp(True), np.roll(green, 35, axis=1))]:
      self.assertFalse(any(r['state'] == 'green' for r in self.observe([prior]*4 + [current]*6)))

  def test_offset_housing_keeps_original_timing(self):
    # The conventional tracker keeps its ID despite a five-pixel shift.
    # A competing strong red proposal must not shorten its confirmation.
    prior = lamp(True)
    cv2.circle(prior, (314, 118), 3, (255, 10, 10), -1)
    sequence = [prior]*4 + [lamp(False, True)]*6
    baseline = self.observe(sequence, faster=False, recover=False)
    self.assertEqual(baseline[6]['state'], 'unknown')
    self.assertEqual(baseline[7]['state'], 'green')
    self.assertEqual(baseline, self.observe(sequence))

  def test_flash_history_reset_and_motion_veto(self):
    red, green = lamp(True), lamp(False, True)
    for step in (.05, .1, .15):
      self.assertFalse(any(r['state'] == 'green' for r in self.observe([red]*4 + [green]*2 + [red]*3, step=step)))
    for opts in [dict(gap=.3), dict(gap=-.2), dict(veto=5)]:
      self.assertFalse(any(r['state'] == 'green' for r in self.observe([red]*4 + [green]*6, **opts)))
    self.assertFalse(any(r['state'] == 'green' for r in self.observe([red]*2 + [green]*6)))

  def test_no_stale_supplement(self):
    red, green = lamp(True), lamp(False, True)
    frames = [red]*4 + [green]*4 + [lamp(False), green, green, red]
    result = self.observe(frames)
    self.assertEqual(result[7]['state'], 'green')
    self.assertTrue(all(r['state'] != 'green' for r in result[8:]))

  def test_two_reliable_lamps_do_not_bypass_count(self):
    def pair(is_green):
      rgb = lamp(False)
      for dx in (0, 85):
        rgb[110:126, 292+dx:337+dx] = 24
        rgb[110:185, 334+dx:360+dx] = 24
        cv2.circle(rgb, ((330 if is_green else 309)+dx, 118), 3, (10, 240, 10) if is_green else (255, 0, 0), -1)
      return rgb

    seq = [pair(False)]*4 + [pair(True)]*2 + [pair(False)]*3
    results = self.observe(seq, step=.1)
    self.assertEqual(sum(t['state'] == 'red' for t in results[3]['tracks']), 2)
    self.assertEqual(sum(t['support_state'] == 'green' for t in results[5]['tracks']), 2)
    self.assertFalse(any(r['state'] == 'green' for r in results))
