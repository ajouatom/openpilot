"""Align blind camera observations with rlog frames and the existing 26-7 verdicts."""

import argparse
import csv
import io
import json
import re
import shutil
import subprocess
import tarfile
from bisect import bisect_right
from collections import defaultdict
from dataclasses import dataclass
from decimal import Decimal
from functools import partial
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory

from evidence import artifact
from replay_data import archive_time, read, write_csv

CAMERAS = {"fcamera": "roadEncodeIdx", "ecamera": "wideRoadEncodeIdx"}
FRAME_BYTES = 1344 * 760 * 3 // 2
MAX_CAPTURE_AGE_NS = 75_000_000
ANCHORS = ("candidate", "first_observed", "last_observed")


@dataclass(frozen=True)
class Frame:
    index: int
    frame_id: int
    sof: int
    eof: int
    logged: int


class CameraTimeline:
    def __init__(self, frames, source):
        self.frames = sorted(frames, key=lambda frame: frame.index)
        self.times = [frame.eof for frame in self.frames]
        if not self.frames or any(
            frame.index != index or not 0 < frame.sof <= frame.eof <= frame.logged
            or (index and self.times[index - 1] >= frame.eof)
            for index, frame in enumerate(self.frames)
        ):
            raise ValueError(f"{source}: invalid or incomplete presentation index")

    def at(self, now):
        if self.times[0] <= now <= self.times[-1]:
            frame = self.frames[bisect_right(self.times, now) - 1]
            if now - frame.eof <= MAX_CAPTURE_AGE_NS:
                return frame
        return None


def read_camera_index(archive, member, segment):
    import capnp
    import zstandard

    repo = Path(__file__).resolve().parents[2]
    cereal = repo / "openpilot/cereal"
    schema = capnp.load(str(cereal / "log.capnp"),
                        imports=[str(cereal), str(repo / "opendbc_repo/opendbc/car"), str(repo)])
    with archive.extractfile(member) as source:
        compressed = source.read()
    with zstandard.ZstdDecompressor().stream_reader(io.BytesIO(compressed)) as source:
        raw = source.read()
    indexes = {topic: [] for topic in CAMERAS.values()}
    for event in schema.Event.read_multiple_bytes(raw):
        topic = event.which()
        if topic not in indexes:
            continue
        index = getattr(event, topic)
        if not event.valid or index.segmentNum != segment or str(index.type) != "fullHEVC":
            raise ValueError(f"{member.name}: unexpected {topic} message")
        indexes[topic].append(Frame(index.segmentId, index.frameId, index.timestampSof,
                                    index.timestampEof, event.logMonoTime))
    return sha256(compressed).hexdigest(), {
        camera: CameraTimeline(indexes[topic], f"{member.name}:{topic}") for camera, topic in CAMERAS.items()
    }


def hash_manifest(path):
    hashes = {}
    for line in path.read_text(encoding="utf-8-sig").splitlines():
        if not line.strip() or line.lstrip().startswith("#"):
            continue
        digest, name, *_ = line.split()
        if not re.fullmatch(r"[0-9a-f]{64}", digest) or name in hashes:
            raise ValueError(f"{path}: invalid or repeated hash entry for {name}")
        hashes[name] = digest
    return hashes


def check_labels(rows):
    labels = defaultdict(list)
    ids = set()
    for row in rows:
        start, end, key = (int(row[name]) for name in ("start_frame", "end_frame", "key_frame_idx"))
        if not 0 <= start <= key <= end or row["event_id"] in ids or row["cameras_used"] != "fcamera+ecamera":
            raise ValueError(f"Invalid blind label {row['event_id']}")
        for index, field in ((start, "start_rel_sec"), (end, "end_rel_sec"), (key, "key_rel_sec")):
            if Decimal(row[field]) * 20 != index:
                raise ValueError(f"{row['event_id']}: {field} disagrees with the nominal frame number")
        labels[int(row["segment"])].append(row)
        ids.add(row["event_id"])
    if not labels:
        raise ValueError("No blind labels")
    return labels


def frame_ref(member, index):
    return f"{member}#frame={index:04d}"


def decode_frame_hashes(ffmpeg, path):
    result = subprocess.run(
        [ffmpeg, "-v", "error", "-xerror", "-i", str(path), "-map", "0:v:0", "-fps_mode", "passthrough",
         "-pix_fmt", "yuv420p", "-f", "framehash", "-hash", "sha256", "-"],
        check=True, stdout=subprocess.PIPE, text=True,
    )
    lines = result.stdout.splitlines()
    if "#dimensions 0: 1344x760" not in lines:
        raise ValueError(f"{path.name}: unexpected camera dimensions")
    digests = []
    for line in lines:
        if line.startswith("#"):
            continue
        _, _, _, _, size, digest = (field.strip() for field in line.split(","))
        if int(size) != FRAME_BYTES or not re.fullmatch(r"[0-9a-f]{64}", digest):
            raise ValueError(f"{path.name}: invalid YUV420P frame hash")
        digests.append(digest)
    return digests


def verify_camera(archive, member, timeline, hashes, ffmpeg, scratch):
    path = scratch / Path(member.name).name
    digest = sha256()
    with archive.extractfile(member) as source, path.open("wb") as output:
        for chunk in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(chunk)
            output.write(chunk)
    if digest.hexdigest() != hashes[member.name]:
        raise ValueError(f"{member.name}: HEVC SHA-256 mismatch")
    decoded = decode_frame_hashes(ffmpeg, path)
    if len(decoded) != len(timeline.frames):
        raise ValueError(f"{member.name}: decoded frame count differs from the rlog presentation index")
    prefix = f"{member.name}#frame="
    for name, expected in hashes.items():
        if name.startswith(prefix):
            index = int(name.removeprefix(prefix))
            if not 0 <= index < len(decoded) or decoded[index] != expected:
                raise ValueError(f"{name}: decoded YUV420P SHA-256 mismatch")
    return decoded


def frame_fields(frame, kst):
    return {"frame_idx": frame.index, "frame_id": frame.frame_id, "sof_mono_ns": frame.sof,
            "eof_mono_ns": frame.eof, "encode_event_mono_ns": frame.logged, "eof_kst": kst(frame.eof)}


def aligned_labels(labels, segment, timelines, path, hashes, kst):
    for label in labels:
        row = dict(label)
        key = int(label["key_frame_idx"])
        evidence = {int(index) for index in re.findall(r"f(\d+)\(", label["evidence_frames"])} | {key}
        for camera, timeline in timelines.items():
            member = f"{path}/{camera}.hevc"
            if (int(label["end_frame"]) >= len(timeline.frames)
                    or any(frame_ref(member, index) not in hashes for index in evidence)
                    or hashes[frame_ref(member, key)] != label[f"{camera[:4]}_key_yuv420p_sha256"]):
                raise ValueError(f"{label['event_id']}: missing or inconsistent frame evidence for {camera}")
            row[f"{camera}_member"] = member
            row[f"{camera}_hevc_sha256"] = hashes[member]
            for anchor, index in (("start", int(label["start_frame"])), ("end", int(label["end_frame"])), ("key", key)):
                for field, value in frame_fields(timeline.frames[index], kst).items():
                    row[f"{camera}_{anchor}_{field}"] = value
        row["segment"] = segment
        yield row


def observed_segments(rows, trace):
    keys = {(row["session"], row["candidate_mono_ns"], row["direction"], row[f"{anchor}_mono_ns"])
            for row in rows for anchor in ANCHORS[1:]}
    segments = defaultdict(set)
    for row in trace:
        key = (row["session"], row["candidate_mono_ns"], row["direction"], row["mono_ns"])
        if key in keys and row["precheck"] == "visible_preconditions_met":
            segments[key].add(int(row["file_seg"]))
    if any(len(segments[key]) != 1 for key in keys):
        raise ValueError("26-7 observation is missing or ambiguous in the decision trace")
    return {key: values.pop() for key, values in segments.items()}


def compare_observation(now, segment, timelines, labels, decoded, video_present, kst):
    row = {"segment": segment, "kst": kst(now)}
    frames = {camera: timeline.at(now) for camera, timeline in timelines.items()}
    matches = {}
    for camera, frame in frames.items():
        if frame is None:
            continue
        row.update({f"{camera}_{key}": value for key, value in frame_fields(frame, kst).items()})
        row[f"{camera}_capture_age_ns"] = now - frame.eof
        if camera in decoded:
            row[f"{camera}_yuv420p_sha256"] = decoded[camera][frame.index]
        matches[camera] = [label for label in labels
                           if int(label["start_frame"]) <= frame.index <= int(label["end_frame"])]
        row[f"{camera}_label_ids"] = " ".join(label["event_id"] for label in matches[camera])
    if not video_present:
        row["video_status"] = "video_unavailable_in_source_tar"
    elif not labels:
        row["video_status"] = "no_blind_label"
    elif len(matches) != len(CAMERAS):
        row["video_status"] = "no_recent_indexed_capture"
    elif any(len(found) > 1 for found in matches.values()) or matches["fcamera"] != matches["ecamera"]:
        row["video_status"] = "ambiguous_blind_interval"
    elif not matches["fcamera"]:
        row["video_status"] = "outside_blind_intervals"
    else:
        row["video_status"] = "verified_blind_observation"
        label = matches["fcamera"][0]
        for key in ("event_id", "scene_feature", "scene_feature_direction", "ego_observed_maneuver",
                    "ego_direction", "key_frame_idx", "evidence_frames"):
            row[key] = label[key]
    return row


def compare_candidates(candidates, observed, timelines, labels, decoded, present, kst):
    for candidate in candidates:
        row = dict(candidate)
        for anchor in ANCHORS:
            source_anchor = "first_observed" if anchor == "candidate" else anchor
            segment = observed[(candidate["session"], candidate["candidate_mono_ns"], candidate["direction"],
                                candidate[f"{source_anchor}_mono_ns"])]
            sample = compare_observation(int(candidate[f"{anchor}_mono_ns"]), segment, timelines[segment],
                                         labels.get(segment, ()), decoded.get(segment, {}), present[segment], kst)
            for key, value in sample.items():
                row[f"blind_{anchor}_{key}"] = value
        yield row


def run(root, source_tar, labels_sha256, ffmpeg):
    prior = root / "offline26-revised"
    blind = root / "blind26"
    labels_data = (blind / "labels.csv").read_bytes()
    if sha256(labels_data).hexdigest() != labels_sha256.lower():
        raise ValueError("blind26/labels.csv SHA-256 mismatch")
    labels = check_labels(csv.DictReader(io.StringIO(labels_data.decode("utf-8-sig"), newline="")))
    hashes = hash_manifest(blind / "hashes.sha256")
    candidates = list(read(prior, "26-7-video.csv"))
    if not candidates:
        raise ValueError("No existing 26-7 candidates")
    observed = observed_segments(candidates, read(prior, "24-decision-trace.csv"))
    manifest = json.loads((root / "manifest.json").read_text(encoding="utf-8-sig"))
    paths = {int(entry["segment"].rsplit("--", 1)[1]): entry["segment"] for entry in manifest["segments"]}
    clock = json.loads((root / "can/summary.json").read_text(encoding="utf-8-sig"))["coverage"]["wall_minus_mono_ns"]
    kst = partial(archive_time, clock)
    timelines, decoded, present = {}, defaultdict(dict), {}
    intervals, evidence, inputs = [], [], []
    with tarfile.open(source_tar, "r:") as archive, TemporaryDirectory(prefix="nx4-blind26-") as scratch:
        members = archive.getmembers()
        by_name = {member.name: member for member in members if member.isfile()}
        if len(by_name) != sum(member.isfile() for member in members):
            raise ValueError("Repeated file name in source tar")
        for segment in sorted(set(labels) | set(observed.values())):
            path = paths[segment]
            rlog_name = f"{path}/rlog.zst"
            log_hash, timelines[segment] = read_camera_index(archive, by_name[rlog_name], segment)
            if not artifact({"rlog_path": rlog_name, "rlog_sha256": log_hash}, root, "rlog"):
                raise ValueError(f"{rlog_name}: extracted rlog is missing or differs from the source tar")
            inputs.append({"member": rlog_name, "sha256": log_hash})
            present[segment] = all(f"{path}/{camera}.hevc" in by_name for camera in CAMERAS)
            if segment not in labels:
                continue
            intervals.extend(aligned_labels(labels[segment], segment, timelines[segment], path, hashes, kst))
            for camera in CAMERAS:
                name = f"{path}/{camera}.hevc"
                timeline = timelines[segment][camera]
                decoded[segment][camera] = verify_camera(archive, by_name[name], timeline, hashes, ffmpeg, Path(scratch))
                inputs.append({"member": name, "sha256": hashes[name], "decoded_frames": len(timeline.frames)})
                for frame in timeline.frames:
                    ref = frame_ref(name, frame.index)
                    if ref in hashes:
                        evidence.append({"segment": segment, "camera": camera, "reference": ref,
                                         **frame_fields(frame, kst), "yuv420p_sha256": hashes[ref]})
    comparison = list(compare_candidates(candidates, observed, timelines, labels, decoded, present, kst))
    output = root / "offline26-blind"
    output.mkdir(exist_ok=True)
    write_csv(output / "blind-intervals.csv", intervals)
    write_csv(output / "blind-evidence-frames.csv", evidence)
    write_csv(output / "26-7-video.csv", comparison)
    summary = {"source_tar": str(source_tar), "labels_sha256": labels_sha256.lower(), "inputs": inputs,
               "prior_26_7_sha256": sha256((prior / "26-7-video.csv").read_bytes()).hexdigest(),
               "blind_hash_manifest_sha256": sha256((blind / "hashes.sha256").read_bytes()).hexdigest(),
               "wall_minus_mono_ns": clock, "intervals": len(intervals), "verified_evidence_frames": len(evidence),
               "existing_candidates": len(comparison), "anchor_clock": "timestampEof",
               "anchor_rule": "latest completed capture within the indexed segment",
               "max_capture_age_ns": MAX_CAPTURE_AGE_NS,
               "blind_label_scope": "observed roadway and ego movement only",
               "baseline_verdict_policy": "preserved verbatim"}
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path, help="Extracted log and analysis directory")
    parser.add_argument("--source-tar", type=Path, required=True, help="Original uncompressed archive with rlogs and cameras")
    parser.add_argument("--labels-sha256", required=True, help="Expected blind26/labels.csv SHA-256")
    parser.add_argument("--ffmpeg", default=shutil.which("ffmpeg") or "ffmpeg", help="FFmpeg executable")
    args = parser.parse_args()
    try:
        print(run(args.archive.resolve(), args.source_tar.resolve(), args.labels_sha256, args.ffmpeg))
    except (KeyError, OSError, ValueError, tarfile.TarError, subprocess.CalledProcessError) as error:
        parser.exit(2, f"NX4 blind video: {error}\n")


if __name__ == "__main__":
    main()
