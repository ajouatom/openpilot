"""Validate the provenance of externally supplied labels and references."""

import json
from functools import lru_cache
from hashlib import sha256
from pathlib import Path

from replay_data import flag

VIDEO_FORMATS = {".hevc", ".h265", ".mp4", ".mkv", ".mov", ".ts", ".webm"}
OEM_SOURCES = {"oem_branch_survey", "oem_branch_map_replay"}
LABEL_FIELDS = ("site_id", "approach_id", "branch_id", "direction", "outcome",
                "actual_branch_id", "actual_outcome", "lane_reachable")


@lru_cache
def file_digest(path, size, modified_ns, changed_ns):
    if not size:
        return None
    with path.open("rb") as stream:
        digest = sha256()
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    after = path.stat()
    if (after.st_size, after.st_mtime_ns, after.st_ctime_ns) == (size, modified_ns, changed_ns):
        return digest.hexdigest()


def artifact(row, base, prefix):
    value = (row.get(f"{prefix}_path") or "").strip()
    digest = (row.get(f"{prefix}_sha256") or "").strip().lower()
    if not value or len(digest) != 64:
        return None
    try:
        path = (base / value).resolve(strict=True)
        stat = path.stat()
        if path.is_file() and file_digest(path, stat.st_size, stat.st_mtime_ns, stat.st_ctime_ns) == digest:
            return path
    except (OSError, RuntimeError, ValueError):
        pass
    return None


def label_provenance(row, base):
    source = row.get("evidence_source")
    path = artifact(row, base, "evidence")
    if row["method"] == "manual_video":
        return "verified" if source == "road_camera" and path and path.suffix.lower() in VIDEO_FORMATS else "unverified"
    video = artifact(row, base, "video")
    if (source != "raw_road_camera_replay" or not path or not video
            or video.suffix.lower() not in VIDEO_FORMATS or path.suffix.lower() != ".json"):
        return "unverified"
    try:
        replay = json.loads(path.read_text(encoding="utf-8-sig"))
    except (OSError, ValueError):
        return "unverified"
    if not isinstance(replay, dict) or replay.get("input_source") != "raw_road_camera":
        return "unverified"
    if replay.get("logged_model_used") is not False or flag(row, "nav_invariant") is not True:
        return "unverified"
    scope = {"video_sha256": row["video_sha256"].strip().lower(), "start_mono_ns": row["start_mono_ns"],
             "end_mono_ns": row["end_mono_ns"]}
    baseline, changed = replay.get("nav_off"), replay.get("nav_changed")
    if not isinstance(baseline, dict) or not isinstance(changed, dict):
        return "unverified"
    state = baseline.get("initial_state_sha256", "")
    decision = {key: row.get(key, "") for key in ("branch_id", "direction", "outcome")}
    decision["lane_reachable"] = flag(row, "lane_reachable")
    if (not isinstance(state, str) or len(state) != 64 or any(c not in "0123456789abcdef" for c in state)
            or changed.get("initial_state_sha256") != state
            or baseline.get("decision") != decision or changed.get("decision") != decision
            or baseline.get("nav_inputs") is not False or changed.get("nav_inputs") is not True
            or any(sample.get(key) != value for sample in (baseline, changed) for key, value in scope.items())):
        return "unverified"
    return "verified"


def reference_provenance(row, base):
    return ("verified" if row.get("evidence_source") in OEM_SOURCES and artifact(row, base, "evidence")
            else "unverified")


def label_claim(row):
    return tuple(flag(row, key) if key == "lane_reachable" else row.get(key) for key in LABEL_FIELDS)


def independent_label(row):
    return (row.get("provenance") == "verified" and flag(row, "nav_inputs") is False
            and flag(row, "clear") is True and flag(row, "continuous") is True)


def uncontested_labels(labels):
    return [row for row in labels if independent_label(row) and not any(
        other["start_mono_ns"] <= row["end_mono_ns"] and other["end_mono_ns"] >= row["start_mono_ns"]
        and label_claim(other) != label_claim(row) for other in labels
    )]
