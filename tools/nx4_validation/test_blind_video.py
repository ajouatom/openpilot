import io
import tarfile
import unittest  # noqa: TID251 - This offline suite runs with the standard library.
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch  # noqa: TID251

from blind_video import (CameraTimeline, Frame, aligned_labels, compare_candidates, compare_observation, frame_ref,
                         verify_camera)


def timeline(offset=0):
    return CameraTimeline(
        [Frame(index, 100 + index, time + offset - 10, time + offset, time + offset + 9)
         for index, time in enumerate((100, 50_000_100, 100_000_100, 250_000_100))],
        "test rlog",
    )


def observation(event_id="seg67_03", start=0, end=3):
    return {"event_id": event_id, "start_frame": str(start), "end_frame": str(end),
            "scene_feature": "right_rest_area_exit", "scene_feature_direction": "right",
            "ego_observed_maneuver": "mainline_straight", "ego_direction": "straight",
            "key_frame_idx": "1", "evidence_frames": "f0001(0.05s)",
            "fcam_key_yuv420p_sha256": "a" * 64, "ecam_key_yuv420p_sha256": "b" * 64}


class BlindVideoTests(unittest.TestCase):
    def test_uses_presentation_index_and_completed_capture_without_extrapolation(self):
        camera = timeline()
        self.assertEqual(camera.at(50_000_104).frame_id, 101)
        self.assertEqual(camera.at(50_000_108).logged, 50_000_109)
        self.assertIsNone(camera.at(99))
        self.assertIsNone(camera.at(230_000_100))
        self.assertIsNone(camera.at(250_000_101))

    def test_rejects_missing_or_duplicate_rlog_presentation_index(self):
        frames = timeline().frames
        for broken in (frames[:1] + frames[2:], frames + frames[1:2]):
            with self.subTest(broken=broken), self.assertRaisesRegex(ValueError, "presentation index"):
                CameraTimeline(broken, "test rlog")

    def test_interval_keeps_both_camera_clocks_and_requires_manifest_key_hash(self):
        path = "route--67"
        labels = [observation()]
        cameras = {"fcamera": timeline(), "ecamera": timeline(offset=2)}
        hashes = {f"{path}/fcamera.hevc": "c" * 64, f"{path}/ecamera.hevc": "d" * 64,
                  frame_ref(f"{path}/fcamera.hevc", 1): "a" * 64,
                  frame_ref(f"{path}/ecamera.hevc", 1): "b" * 64}
        row, = aligned_labels(labels, 67, cameras, path, hashes, str)
        self.assertEqual(row["fcamera_key_eof_mono_ns"], 50_000_100)
        self.assertEqual(row["ecamera_key_eof_mono_ns"], 50_000_102)
        self.assertEqual(row["fcamera_end_eof_mono_ns"], 250_000_100)
        hashes[frame_ref(f"{path}/ecamera.hevc", 1)] = "e" * 64
        with self.assertRaisesRegex(ValueError, "inconsistent frame evidence"):
            list(aligned_labels(labels, 67, cameras, path, hashes, str))

    def test_shared_endpoint_and_camera_disagreement_are_ambiguous(self):
        labels = [observation("before", 0, 1), observation("after", 1, 3)]
        cameras = {"fcamera": timeline(), "ecamera": timeline(offset=2)}
        row = compare_observation(50_000_101, 67, cameras, labels, {}, True, str)
        self.assertEqual(row["fcamera_label_ids"], "before after")
        self.assertEqual(row["ecamera_label_ids"], "before")
        self.assertEqual(row["video_status"], "ambiguous_blind_interval")
        self.assertNotIn("ego_direction", row)

    def test_mismatched_stream_or_decoded_evidence_hash_is_rejected(self):
        payload = b"fixture HEVC payload"
        member = tarfile.TarInfo("route--67/fcamera.hevc")
        member.size = len(payload)
        indexed = timeline()
        decoded = ["a" * 64] * len(indexed.frames)
        hashes = {member.name: sha256(payload).hexdigest(), frame_ref(member.name, 1): decoded[1]}
        tar_bytes = io.BytesIO()
        with tarfile.open(fileobj=tar_bytes, mode="w:") as archive:
            archive.addfile(member, io.BytesIO(payload))
        tar_bytes.seek(0)
        with (TemporaryDirectory() as temp, tarfile.open(fileobj=tar_bytes, mode="r:") as source,
              patch("blind_video.decode_frame_hashes", return_value=decoded)):
            member = source.getmember(member.name)
            scratch = Path(temp)
            self.assertEqual(verify_camera(source, member, indexed, hashes, "ffmpeg", scratch), decoded)
            wrong_frame = dict(hashes)
            wrong_frame[frame_ref(member.name, 1)] = "b" * 64
            with self.assertRaisesRegex(ValueError, "decoded YUV420P SHA-256 mismatch"):
                verify_camera(source, member, indexed, wrong_frame, "ffmpeg", scratch)
            wrong_stream = {member.name: "b" * 64}
            with self.assertRaisesRegex(ValueError, "HEVC SHA-256 mismatch"):
                verify_camera(source, member, indexed, wrong_stream, "ffmpeg", scratch)

    def test_preserves_stale_external_and_missing_video_verdicts(self):
        cameras = {"fcamera": timeline(), "ecamera": timeline()}
        common = {"session": "10", "candidate_mono_ns": "105", "first_observed_mono_ns": "50000104",
                  "last_observed_mono_ns": "100000110", "offline_label_verdict": "unverified",
                  "independent_replay_verdict": "unverified", "first_evaluation_mono_ns": ""}
        right = dict(common, direction="right", verdict_reason="external_guidance_state_unverified")
        left = dict(common, direction="left", verdict_reason="no_independent_video_label")
        observed = {("10", "105", direction, time): segment
                    for direction, segment in (("right", 67), ("left", 4))
                    for time in ("50000104", "100000110")}
        decoded = {67: {"fcamera": ["a"] * 4, "ecamera": ["b"] * 4}}
        rows = list(compare_candidates([right, left], observed, {67: cameras, 4: cameras},
                                       {67: [observation()]}, decoded, {67: True, 4: False}, str))
        self.assertEqual([right, left], [{key: row[key] for key in right} for row in rows])
        self.assertEqual(rows[0]["blind_first_observed_video_status"], "verified_blind_observation")
        self.assertEqual(rows[0]["blind_first_observed_scene_feature_direction"], "right")
        self.assertEqual(rows[0]["blind_first_observed_ego_direction"], "straight")
        self.assertEqual(rows[0]["blind_first_observed_fcamera_yuv420p_sha256"], "a")
        self.assertEqual(rows[1]["blind_first_observed_video_status"], "video_unavailable_in_source_tar")
        self.assertNotIn("blind_first_observed_ego_direction", rows[1])


if __name__ == "__main__":
    unittest.main()
