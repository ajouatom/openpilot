import unittest
import cv2
import numpy as np
from signal_tracker import SignalTracker, night_proposals, day_proposals, small_percentile, housing_proposals


class TestHousingMasks(unittest.TestCase):
  def test_threshold_boundaries_strided_pixels_and_borders(self):
    from unittest.mock import patch  # noqa: TID251 - also run via unittest discovery without pytest
    rng = np.random.default_rng(186)
    gray = rng.choice(np.array([0, 44, 45, 69, 70, 99, 100, 129, 130, 255], np.uint8), (91, 139))[:, :125]
    rgb = cv2.cvtColor(gray, cv2.COLOR_GRAY2RGB)
    kernel = np.ones((2, 3), np.uint8)
    for forward, region in [(False, gray[:54]), (True, gray[7:47, 31:100])]:
      with patch.object(cv2, 'findContours', return_value=([], None)) as contours:
        housing_proposals(rgb, forward_only=forward, gray=gray)
      self.assertEqual(contours.call_count, 4)
      for call, threshold in zip(contours.call_args_list, (45, 70, 100, 130), strict=True):
        previous = cv2.morphologyEx(cv2.compare(region, threshold, cv2.CMP_LT), cv2.MORPH_OPEN, kernel)
        np.testing.assert_array_equal(call.args[0], previous)


def detection(state, box=None):
  return dict(raw=state, box=box or [100,100,140,110], quality=.8, source='test')


class TestCausalState(unittest.TestCase):
  def setUp(self):
    self.observer=SignalTracker()
    self.time=1.

  def step(self, state, box=None):
    result=self.observer.update(self.time, [] if state is None else [detection(state,box)])
    self.time+=.05
    return result

  def red_then_green(self):
    for _ in range(5):self.step('red')
    for _ in range(5):result=self.step('green')
    self.assertEqual(result['state'],'green')

  def test_startup_green_is_unarmed(self):
    for _ in range(20):result=self.step('green')
    self.assertEqual(result['state'],'unknown')

  def test_confirmation_not_single_frame(self):
    for _ in range(5):self.step('red')
    self.assertEqual(self.step('green')['state'],'unknown')
    for _ in range(3):result=self.step('green')
    self.assertEqual(result['state'],'green')

  def test_contradictory_red_removes_green_immediately(self):
    self.red_then_green()
    self.assertNotEqual(self.step('red')['state'],'green')

  def test_unknown_does_not_extend_support(self):
    self.red_then_green()
    self.assertEqual(self.step('unknown')['state'],'green')
    for _ in range(4):result=self.step('unknown')
    self.assertEqual(result['state'],'unknown')

  def test_lost_track_expires(self):
    self.red_then_green()
    for _ in range(4):result=self.step(None)
    self.assertEqual(result['state'],'unknown')

  def test_input_gap_resets_arming(self):
    self.red_then_green();self.time+=.3
    for _ in range(6):result=self.step('green')
    self.assertEqual(result['state'],'unknown')

  def test_new_location_does_not_inherit_green(self):
    self.red_then_green()
    for _ in range(8):result=self.step('green',[300,100,340,110])
    self.assertEqual(result['state'],'unknown')

  def test_disagreeing_confirmed_tracks_abstain(self):
    for _ in range(5):
      self.observer.update(self.time,[detection('red'),detection('red',[300,100,340,110])]);self.time+=.05
    for _ in range(5):
      result=self.observer.update(self.time,[detection('green'),detection('red',[300,100,340,110])]);self.time+=.05
    self.assertEqual(result['state'],'unknown')

  def test_two_frame_cadence_confirms_but_long_gap_restarts(self):
    for t in [1., 1.1004, 1.2008]:
      result = self.observer.update(t, [detection('red')])
    self.assertEqual(result['state'], 'red')
    for t in [1.3009, 1.4011, 1.5012]:
      result = self.observer.update(t, [detection('green')])
    self.assertEqual(result['state'], 'green')
    result = self.observer.update(1.64, [])
    self.assertEqual(result['state'], 'unknown')
    result = self.observer.update(1.65, [detection('red')])
    self.assertEqual(result['state'], 'unknown')

  def test_recorded_internal_worker_cadence_confirms_each_color(self):
    # The 150-200 ms measured duty-limited cadence used to reset every sample.
    for t in [1., 1.2, 1.35]:
      result = self.observer.update(t, [detection('red')])
    self.assertEqual(result['state'], 'red')
    for t in [1.55, 1.75]:
      result = self.observer.update(t, [detection('green')])
      self.assertEqual(result['state'], 'unknown')
    result = self.observer.update(1.95, [detection('green')])
    self.assertEqual(result['state'], 'green')
    # Continuity tolerance does not extend output freshness.
    self.assertEqual(self.observer.update(2.09, [])['state'], 'unknown')

  def test_unknown_breaks_color_count_despite_long_track_history(self):
    for t in [1., 1.2, 1.4, 1.6]:
      self.observer.update(t, [detection('red')])
    self.observer.update(1.8, [detection('green')])
    self.observer.update(2., [detection('unknown')])
    self.observer.update(2.2, [detection('green')])
    self.assertEqual(self.observer.update(2.4, [detection('green')])['state'], 'unknown')
    self.assertEqual(self.observer.update(2.6, [detection('green')])['state'], 'green')

  def test_late_result_is_invalid_without_erasing_red_identity(self):
    from openpilot.selfdrive.modeld.signal_tracking_shadow import result_fields
    for t in [1., 1.2, 1.4]:
      result = self.observer.update(t, [detection('red')])
    fields = result_fields(result, 208.)
    self.assertFalse(fields['fresh'])
    self.assertEqual(fields['prediction'], 'unknown')
    for t in [1.6, 1.8, 2.]:
      result = self.observer.update(t, [detection('green')])
    self.assertEqual(result['state'], 'green')
    # A true camera gap still expires identity, even without a worker reset.
    self.assertEqual(self.observer.update(2.3, [detection('green')])['state'], 'unknown')


class TestNightProposals(unittest.TestCase):
  @staticmethod
  def frame(color=(255, 0, 0), reflected=False, background=0):
    rgb = np.full((760, 1344, 3), background, dtype=np.uint8)
    cv2.circle(rgb, (650, 260), 9, color, -1)
    if reflected:
      rgb[:260] = background
    cv2.circle(rgb, (650, 260), 3, (255, 255, 255), -1)
    return rgb

  def test_white_center_retains_red_halo_evidence(self):
    proposals = night_proposals(self.frame())
    self.assertEqual(len(proposals), 1)
    self.assertEqual(proposals[0]['raw'], 'red')

  def test_one_sided_red_reflection_does_not_seed(self):
    self.assertEqual(night_proposals(self.frame(reflected=True)), [])

  def test_white_core_without_color_is_not_signal(self):
    self.assertEqual(night_proposals(self.frame(color=(0, 0, 0))), [])

  def test_night_extension_is_inactive_in_bright_scene(self):
    self.assertEqual(night_proposals(self.frame(background=100)), [])

  def test_night_green_does_not_grant_startup_green(self):
    proposals = night_proposals(self.frame(color=(0, 255, 0)))
    self.assertTrue(proposals)
    tracker = SignalTracker()
    for t in np.arange(1., 2., .05):
      result = tracker.update(float(t), proposals)
    self.assertEqual(result['state'], 'unknown')


class TestDayProposals(unittest.TestCase):
  @staticmethod
  def frame(state='red', housing=True):
    rgb = np.full((760, 1344, 3), 120, np.uint8)
    if housing:
      # The dark bar joins a large background, so its outer contour is unusable.
      rgb[249:263, 620:672] = 20
      rgb[249:420, 666:1000] = 20
    center = (633, 256) if state == 'red' else (654, 256)
    cv2.circle(rgb, center, 3, (255, 20, 20) if state == 'red' else (20, 210, 30), -1)
    return rgb

  def test_locally_supported_lamp_survives_merged_background(self):
    self.assertTrue(any(d['raw'] == 'red' for d in day_proposals(self.frame())))

  def test_day_proposals_accepts_both_find_nonzero_shapes(self):
    from unittest.mock import patch  # noqa: TID251 - also run via unittest discovery without pytest
    frame = self.frame()
    find_nonzero = cv2.findNonZero

    def proposals(shape):
      def find_points(mask):
        points = find_nonzero(mask)
        return None if points is None else points.reshape(shape)

      with patch.object(cv2, 'findNonZero', side_effect=find_points):
        return day_proposals(frame)

    expected = proposals((-1, 1, 2))
    self.assertTrue(any(d['raw'] == 'red' for d in expected))
    self.assertEqual(proposals((-1, 2)), expected)

  def test_colored_dot_without_dark_bar_is_not_enough(self):
    self.assertEqual(day_proposals(self.frame(housing=False)), [])

  def test_large_colored_patch_is_not_a_lamp(self):
    rgb = np.full((760, 1344, 3), 120, np.uint8)
    rgb[200:250, 600:680] = (20, 210, 30)
    self.assertEqual(day_proposals(rgb), [])

  def test_same_housing_day_red_then_green_and_startup_green(self):
    tracker = SignalTracker(daytime_cores=True)
    for t in [1., 1.2, 1.4]:
      result = tracker.process(self.frame(), t)
    self.assertEqual(result['state'], 'red')
    for t in [1.6, 1.8, 2.]:
      result = tracker.process(self.frame('green'), t)
    self.assertEqual(result['state'], 'green')
    unarmed = SignalTracker(daytime_cores=True)
    for t in [1., 1.2, 1.4, 1.6]:
      result = unarmed.process(self.frame('green'), t)
    self.assertEqual(result['state'], 'unknown')

  def test_daytime_experiment_is_not_selected_by_default_worker(self):
    self.assertFalse(SignalTracker().daytime_cores)

  def test_fast_percentile_matches_numpy_for_image_samples(self):
    rng = np.random.default_rng(731)
    for size in [1, 2, 3, 7, 16, 49, 128, 257]:
      raw = rng.integers(0, 256, size, dtype=np.uint8)
      for a in [raw, raw / 255.]:
        for percentile in [0, 50, 70, 80, 85, 100]:
          self.assertAlmostEqual(small_percentile(a, percentile), float(np.percentile(a, percentile)), places=12)


class TestSignalProcessing(unittest.TestCase):
  def test_sparse_and_dense_component_labels(self):
    from signal_tracker import _lamp_components
    rng = np.random.default_rng(1234)
    for shape in [(335, 739), (380, 1098), (1, 7), (521, 833)]:
      for density in (.0, .003, .15, .6, 1.):
        mask = (rng.random(shape) < density).astype(np.uint8)
        actual = _lamp_components(mask)
        expected = cv2.connectedComponentsWithStats(mask, connectivity=8, ltype=cv2.CV_32S)
        self.assertEqual(actual[0], expected[0])
        np.testing.assert_array_equal(actual[1], expected[1])
        for a, b in zip(actual[2:], expected[2:], strict=True):
          np.testing.assert_array_equal(a[1:], b[1:])

  def test_geometry_cache_never_reuses_pixels(self):
    from signal_tracker import lamp_evidence
    patch = np.zeros((20, 80, 3), np.uint8)
    box = [0, 0, 80, 20]
    for color, x, expected in [((255, 0, 0), 10, 'red'), ((0, 255, 0), 70, 'green'), ((0, 0, 0), 10, 'unknown')]:
      patch.fill(0)
      patch[6:14, x-4:x+4] = color
      state, strength, evidence = lamp_evidence(patch, box)
      self.assertEqual(state, expected)
      self.assertIn('left_brightness', evidence)
      proposal = lamp_evidence(patch, box, require_color=True)
      self.assertEqual(proposal[:2], (state, strength))
      self.assertEqual(proposal[2], evidence if state != 'unknown' else {})


if __name__=='__main__':unittest.main()
