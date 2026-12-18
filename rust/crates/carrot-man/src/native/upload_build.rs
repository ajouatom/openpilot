//! The last device build and update cleanup, appended to the startup report.
//! Both run before openpilot starts, outside tmux, so the report showed
//! neither whether an update rebuilt everything nor what the cleanup freed.
use std::{
    fs,
    io::{Read, Seek, SeekFrom},
    path::Path,
    time::SystemTime,
};

/// Lines the summary keeps from each build log.
const LINES: usize = 20;
/// Lines kept from the Jetlink/Jetson diagnostic log.
const JETLINK_LINES: usize = 60;
/// Bytes read from the end of a log (cargo output can make build.log large).
const TAIL_BYTES: u64 = 256 << 10;
/// Cap for /dev/shm status JSON snapshots included in the report.
const STATUS_BYTES: usize = 4 << 10;

fn tail(path: &Path) -> Option<String> {
    let mut file = fs::File::open(path).ok()?;
    let length = file.metadata().ok()?.len();
    file.seek(SeekFrom::Start(length.saturating_sub(TAIL_BYTES)))
        .ok()?;
    let mut bytes = Vec::new();
    file.read_to_end(&mut bytes).ok()?;
    Some(String::from_utf8_lossy(&bytes).into_owned())
}

fn age(path: &Path, now: SystemTime) -> String {
    fs::metadata(path)
        .and_then(|m| m.modified())
        .ok()
        .and_then(|modified| now.duration_since(modified).ok())
        .map_or_else(
            || "age unknown".to_owned(),
            |age| format!("{} min before this report", age.as_secs() / 60),
        )
}

/// build.log's own status lines (`[12s] ...`), not cargo's output.
fn status_line(line: &str) -> bool {
    line.strip_prefix('[')
        .and_then(|rest| rest.split_once("s] "))
        .is_some_and(|(seconds, _)| {
            !seconds.is_empty() && seconds.bytes().all(|b| b.is_ascii_digit())
        })
}

fn last_n(lines: Vec<&str>, max: usize) -> String {
    let start = lines.len().saturating_sub(max);
    lines[start..].join("\n")
}

fn last(lines: Vec<&str>) -> String {
    last_n(lines, LINES)
}

fn compact_file(path: &Path, limit: usize) -> Option<String> {
    let mut file = fs::File::open(path).ok()?;
    let mut bytes = Vec::new();
    file.by_ref()
        .take(limit as u64)
        .read_to_end(&mut bytes)
        .ok()?;
    let text = String::from_utf8_lossy(&bytes);
    let compact: String = text.replace(['\r', '\n'], " ").trim().to_owned();
    (!compact.is_empty()).then_some(compact)
}

pub fn summary(store: &Path, now: SystemTime) -> String {
    let mut out = String::new();
    let build = store.join("build.log");
    if let Some(text) = tail(&build) {
        out.push_str(&format!(
            "\n==== last device build ({}, {}) ====\n{}\n",
            build.display(),
            age(&build, now),
            last(text.lines().filter(|l| status_line(l)).collect())
        ));
    }
    let cleanup = store.join("cleanup.log");
    if let Some(text) = tail(&cleanup) {
        out.push_str(&format!(
            "==== update cleanup ({}, {}) ====\n{}\n",
            cleanup.display(),
            age(&cleanup, now),
            last(text.lines().collect())
        ));
    }
    out
}

/// Recent Jetlink/Jetson status and persistent log (`jetlink.log`) so Jetson
/// failures remain visible in diagnostic uploads even after tmux scrolls.
pub fn jetlink_summary(jetlink_dir: &Path, shm_dir: &Path, now: SystemTime) -> String {
    let mut body = String::new();
    if let Some(pick) = compact_file(&jetlink_dir.join("orin-model"), 128) {
        body.push_str(&format!("orin-model: {pick}\n"));
    }
    for name in ["carrot-jetlink.json", "carrot-jetlink-model.json"] {
        if let Some(text) = compact_file(&shm_dir.join(name), STATUS_BYTES) {
            body.push_str(&format!("{name}: {text}\n"));
        }
    }
    let log_path = jetlink_dir.join("jetlink.log");
    if let Some(text) = tail(&log_path) {
        let lines = last_n(text.lines().collect(), JETLINK_LINES);
        if !lines.is_empty() {
            body.push_str(&format!(
                "-- {} ({}) --\n{}\n",
                log_path.display(),
                age(&log_path, now),
                lines
            ));
        }
    }
    if body.is_empty() {
        String::new()
    } else {
        format!("\n==== jetlink / jetson diagnostics ====\n{body}")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keeps_status_lines_and_the_cleanup_record() {
        let dir = std::env::temp_dir().join(format!("carrot-build-summary-{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        fs::write(
            dir.join("build.log"),
            "[0s] Compiling with 6 jobs\n   Compiling foo v1.0\nwarning: x\n[612s] Build complete in 612s: 3 crates compiled for 24d52e677\n",
        )
        .unwrap();
        fs::write(
            dir.join("cleanup.log"),
            "[t] update cleanup: free 5000 MB -> 7400 MB\n",
        )
        .unwrap();
        let text = summary(&dir, SystemTime::now());
        assert!(text.contains("[0s] Compiling with 6 jobs"));
        assert!(text.contains("3 crates compiled for 24d52e677"));
        assert!(!text.contains("Compiling foo"));
        assert!(!text.contains("warning"));
        assert!(text.contains("free 5000 MB -> 7400 MB"));
        assert!(text.contains("0 min before this report"));
        let _ = fs::remove_dir_all(&dir);
        assert_eq!(summary(&dir, SystemTime::now()), "");
    }

    #[test]
    fn status_lines_only() {
        assert!(status_line("[0s] Installing"));
        assert!(status_line("[1234s] Build complete"));
        assert!(!status_line("[s] x"));
        assert!(!status_line("[ab] x"));
        assert!(!status_line("   Compiling foo"));
    }

    #[test]
    fn jetlink_summary_includes_orin_pick_status_and_recent_log() {
        let root =
            std::env::temp_dir().join(format!("carrot-jetlink-summary-{}", std::process::id()));
        let jl = root.join("jetlink");
        let shm = root.join("shm");
        fs::create_dir_all(&jl).unwrap();
        fs::create_dir_all(&shm).unwrap();
        assert_eq!(jetlink_summary(&jl, &shm, SystemTime::now()), "");

        fs::write(jl.join("orin-model"), "n16-kr-v9").unwrap();
        fs::write(
            shm.join("carrot-jetlink.json"),
            r#"{"state":"retrying","error":"TensorRT build failed"}"#,
        )
        .unwrap();
        fs::write(
            jl.join("jetlink.log"),
            "2026-12-16 17:00:00 [jetlink] hello: proto=v2 host=jetson\n2026-12-16 17:00:05 [jetlink] engine failed: TensorRT OOM\n",
        )
        .unwrap();
        let text = jetlink_summary(&jl, &shm, SystemTime::now());
        assert!(text.contains("==== jetlink / jetson diagnostics ===="));
        assert!(text.contains("orin-model: n16-kr-v9"));
        assert!(text.contains("TensorRT build failed"));
        assert!(text.contains("engine failed: TensorRT OOM"));
        let _ = fs::remove_dir_all(&root);
    }
}
