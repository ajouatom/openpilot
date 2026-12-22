use super::{paths, Failure};
use crate::Value;
use std::{
    fs,
    os::unix::fs::MetadataExt,
    path::{Path, PathBuf},
    time::{Duration, SystemTime},
};

pub(super) const RLOG_NAMES: [&str; 3] = ["rlog.zst", "rlog.bz2", "rlog"];
pub(super) const QLOG_NAMES: [&str; 3] = ["qlog.zst", "qlog.bz2", "qlog"];
const VIDEO_NAMES: [&str; 2] = ["qcamera.mp4", "qcamera.ts"];
pub(super) const RECORDED_VIDEO_NAMES: [&str; 2] = ["qcamera.ts", "qcamera.mp4"];
pub(super) const ROAD_CAMERA_NAMES: [&str; 3] = ["fcamera.hevc", "fcamera.ts", "fcamera.mp4"];
pub(super) const WIDE_CAMERA_NAMES: [&str; 3] = ["ecamera.hevc", "ecamera.ts", "ecamera.mp4"];
fn positive_file(path: &Path) -> bool {
    fs::metadata(path).is_ok_and(|metadata| metadata.is_file() && metadata.len() > 0)
}
/// loggerd holds rlog.lock for the whole segment. The other two mark one recording, by its full name or its stem.
fn artifact_locks(name: &str) -> [String; 3] {
    let stem = name.split('.').next().unwrap_or(name);
    [
        "rlog.lock".into(),
        format!("{name}.lock"),
        format!("{stem}.lock"),
    ]
}
/// Whether the file was written within two minutes of now. A segment lasts one.
fn is_recent(metadata: &fs::Metadata) -> bool {
    metadata.modified().is_ok_and(|time| {
        let age = SystemTime::now().duration_since(time);
        age.unwrap_or_else(|ahead| ahead.duration()) <= Duration::from_secs(120)
    })
}
/// Whether loggerd is still writing this recording. A power cut or a crash leaves the locks behind for good, and that
/// segment is the one worth having, so an old lock counts only while the recording itself is still being written (the
/// clock can jump during a drive). The original refuses every lock.
pub(super) fn is_locked(directory: &Path, name: &str) -> bool {
    let metadata = |name: &str| fs::symlink_metadata(directory.join(name)).ok();
    let mut locks = artifact_locks(name)
        .into_iter()
        .filter_map(|lock| metadata(&lock))
        .peekable();
    locks.peek().is_some()
        && locks
            .chain(metadata(name))
            .any(|metadata| is_recent(&metadata))
}
/// When the recording ended, and whether that is final: the qcamera time (the logger's own .ts before a later-made
/// .mp4), or a log's or another camera's when a segment has no qcamera.
pub(super) fn segment_source_time(directory: &Path) -> (i64, bool) {
    let names = [
        RECORDED_VIDEO_NAMES.as_slice(),
        RLOG_NAMES.as_slice(),
        ROAD_CAMERA_NAMES.as_slice(),
        WIDE_CAMERA_NAMES.as_slice(),
    ];
    names
        .into_iter()
        .flatten()
        .find_map(|name| {
            let metadata = fs::symlink_metadata(directory.join(name)).ok()?;
            (metadata.is_file() && metadata.len() > 0 && metadata.mtime() > 0)
                .then(|| (metadata.mtime(), !is_locked(directory, name)))
        })
        .unwrap_or((0, false))
}
fn source(directory: &Path, names: &[&str], message: &str) -> Result<(PathBuf, String), Failure> {
    for name in names {
        let path = directory.join(name);
        if positive_file(&path) {
            return Ok((path, (*name).into()));
        }
    }
    Err(Failure::http(404, message))
}
pub fn source_video(directory: &Path) -> Result<(PathBuf, String), Failure> {
    source(directory, &VIDEO_NAMES, "qcamera video not found")
}
pub fn source_rlog(directory: &Path) -> Result<(PathBuf, String), Failure> {
    source(directory, &RLOG_NAMES, "rlog not found")
}
pub fn source_qlog(directory: &Path) -> Result<(PathBuf, String), Failure> {
    source(directory, &QLOG_NAMES, "qlog not found")
}
pub fn segment_file_summary(directory: &Path) -> Result<Vec<Value>, Failure> {
    let mut output = Vec::new();
    let mut has_rlog = false;
    for (kind, names) in [
        ("qcamera", RECORDED_VIDEO_NAMES.as_slice()),
        ("rlog", RLOG_NAMES.as_slice()),
    ] {
        for name in names {
            let Ok(metadata) = fs::metadata(directory.join(name)) else {
                continue;
            };
            if !metadata.is_file() || metadata.len() == 0 {
                continue;
            }
            output.push(Value::object([
                ("kind", Value::text(kind)),
                ("name", Value::text(name)),
                ("size", Value::integer(metadata.len())),
                (
                    "sizeLabel",
                    Value::text(&paths::file_size_label(&Value::integer(metadata.len()))?),
                ),
            ]));
            if kind == "rlog" {
                has_rlog = true;
            }
            break;
        }
    }
    if !has_rlog {
        return Err(Failure::http(404, "rlog not found"));
    }
    Ok(output)
}
pub(super) fn segment_is_complete(root: &Path, segment: &Value) -> Result<bool, Failure> {
    let raw = Value::Text(paths::points(segment)?);
    let path = root.join(paths::value_path(&raw)?);
    let Ok(entries) = fs::read_dir(path) else {
        return Ok(false);
    };
    let mut has_rlog = false;
    for entry in entries.flatten() {
        let name = entry.file_name();
        if name.as_encoded_bytes().ends_with(b".lock") {
            return Ok(false);
        }
        if !RLOG_NAMES.iter().any(|candidate| name == *candidate) {
            continue;
        }
        let Ok(kind) = entry.file_type() else {
            continue;
        };
        if !kind.is_file() {
            has_rlog = false;
            continue;
        }
        let Ok(metadata) = fs::symlink_metadata(entry.path()) else {
            continue;
        };
        has_rlog = metadata.len() > 0;
    }
    Ok(has_rlog)
}
