import unittest
from compare_t6w5_lanes import Frame, compare


class LaneComparison(unittest.TestCase):
  def setUp(self):
    self.frame = Frame(200, "a", True, True, (2, -2, 0, 0, 2, -2, -2))
    self.packet = {"frameId": 1, "cameraMonoTimeNanos": 150, "publishMonoTimeNanos": 300, "mode": "stripnet",
                   "timing": {"frameMatch": "exact", "frameOffsetMs": 0},
                   "left": {"type": "unknown", "raw": {"type": "solid", "color": "yellow", "typeConfidence": 0.9,
                                                        "colorConfidence": 0.9, "reason": "strip_model"}}}

  def run_case(self, frames=None):
    return compare(frames or {1: self.frame}, [(300, self.packet)] * 2, [(100, True)])

  def test_raw_labels_ignore_display_suppression_and_duplicates(self):
    result = self.run_case()
    self.assertEqual(result["counts"]["logged"], 1)
    self.assertEqual(result["agreement_only"]["left_type"]["agreement"], 1)
    self.assertEqual(result["agreement_only"]["left_color"]["compared"], 1)

  def test_reject_mismatch_session_change_and_missing_head(self):
    for frames in ({2: self.frame}, {1: None}, {1: self.frame, 2: Frame(250, "b", True, True, ())},
                   {1: Frame(200, "a", True, True, ())}, {1: Frame(200, "a", True, True, (float("nan"),) * 7)}):
      self.assertEqual(self.run_case(frames)["agreement_only"], {})
    self.packet["timing"]["frameMatch"] = "nearest"
    self.assertEqual(self.run_case()["counts"]["logged"], 0)

  def test_unknown_is_not_a_match_and_two_yellows_are_not_counted(self):
    frames = {1: Frame(200, "a", True, True, (0,) * 7)}
    self.assertIsNone(self.run_case(frames)["agreement_only"]["left_type"]["agreement"])
    self.packet["right"] = self.packet["left"]
    self.assertEqual(self.run_case()["counts"]["both_yellow"], 1)
