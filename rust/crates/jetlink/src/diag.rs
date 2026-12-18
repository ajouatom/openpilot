//! Lightweight diagnostic log for Jetlink/Jetson sessions.
//! Writes timestamped lines to stderr (visible in tmux) and to a bounded
//! rotating `<cache>/jetlink.log` so failures survive tmux scrollback and
//! reboots and can be attached to diagnostic uploads.
use std::{
    fs::{self, OpenOptions},
    io::Write,
    path::Path,
    sync::Mutex,
    time::{SystemTime, UNIX_EPOCH},
};

pub const LOG_FILE: &str = "jetlink.log";
pub const PREV_LOG_FILE: &str = "jetlink.log.1";
const MAX_LOG_BYTES: u64 = 128 << 10;
const DEDUP_WINDOW_NS: u64 = 30_000_000_000;

struct DedupState {
    last_message: String,
    last_ns: u64,
    suppressed: u32,
}

static DEDUP: Mutex<Option<DedupState>> = Mutex::new(None);

fn timestamp() -> String {
    let secs = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs() as libc::time_t)
        .unwrap_or(0);
    let mut tm: libc::tm = unsafe { std::mem::zeroed() };
    // SAFETY: `localtime_r` writes into our stack-allocated `tm` using `secs`.
    let ok = unsafe { !libc::localtime_r(&secs, &mut tm).is_null() };
    if ok {
        format!(
            "{:04}-{:02}-{:02} {:02}:{:02}:{:02}",
            tm.tm_year + 1900,
            tm.tm_mon + 1,
            tm.tm_mday,
            tm.tm_hour,
            tm.tm_min,
            tm.tm_sec
        )
    } else {
        format!("t+{secs}")
    }
}

fn append_file(cache: &Path, line: &str) {
    let _ = fs::create_dir_all(cache);
    let path = cache.join(LOG_FILE);
    if fs::metadata(&path).is_ok_and(|meta| meta.len() >= MAX_LOG_BYTES) {
        let _ = fs::rename(&path, cache.join(PREV_LOG_FILE));
    }
    if let Ok(mut file) = OpenOptions::new().create(true).append(true).open(&path) {
        let _ = writeln!(file, "{line}");
    }
}

/// Logs one event immediately to stderr and `<cache>/jetlink.log` (when `cache` is given).
pub fn log(cache: Option<&Path>, message: impl AsRef<str>) {
    let text = sanitize(message.as_ref());
    let line = format!("{} [jetlink] {text}", timestamp());
    eprintln!("{line}");
    if let Some(dir) = cache {
        append_file(dir, &line);
    }
}

/// Logs a potentially repeating error/status line, suppressing identical repeats
/// within 30 seconds so reconnect loops never flood tmux or disk.
pub fn log_dedup(cache: Option<&Path>, message: impl AsRef<str>) {
    let text = sanitize(message.as_ref());
    let now = crate::now_ns();
    let emit = {
        let mut guard = match DEDUP.lock() {
            Ok(guard) => guard,
            Err(poisoned) => poisoned.into_inner(),
        };
        match guard.as_mut() {
            Some(state)
                if state.last_message == text
                    && now.saturating_sub(state.last_ns) < DEDUP_WINDOW_NS =>
            {
                state.suppressed = state.suppressed.saturating_add(1);
                None
            }
            Some(state) => {
                let prev_suppressed = state.suppressed;
                let same = state.last_message == text;
                state.last_message = text.clone();
                state.last_ns = now;
                state.suppressed = 0;
                if same && prev_suppressed > 0 {
                    Some(format!("{text} (repeated {prev_suppressed}x)"))
                } else {
                    Some(text)
                }
            }
            None => {
                *guard = Some(DedupState {
                    last_message: text.clone(),
                    last_ns: now,
                    suppressed: 0,
                });
                Some(text)
            }
        }
    };
    if let Some(msg) = emit {
        log(cache, msg);
    }
}

/// Keeps log lines single-line and bounded so untrusted peer payloads cannot
/// inject newlines or bloat the log.
pub fn sanitize(text: &str) -> String {
    text.replace(['\r', '\n'], " ")
        .trim()
        .chars()
        .take(400)
        .collect()
}

/// Short host label from a URL for logs (e.g. `lunabox.myqnapcloud.com`),
/// omitting query parameters.
pub fn url_host(url: &str) -> &str {
    url.strip_prefix("https://")
        .or_else(|| url.strip_prefix("http://"))
        .and_then(|rest| rest.split('/').next())
        .filter(|host| !host.is_empty())
        .unwrap_or("unknown-host")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn writes_and_rotates_bounded_jetlink_log() {
        let dir = tempfile::tempdir().unwrap();
        log(Some(dir.path()), "hello\nworld");
        let content = fs::read_to_string(dir.path().join(LOG_FILE)).unwrap();
        assert!(content.contains("[jetlink] hello world"));
        assert!(!content.contains("hello\nworld"));

        // Seed over MAX_LOG_BYTES to verify rotation.
        fs::write(
            dir.path().join(LOG_FILE),
            vec![b'x'; MAX_LOG_BYTES as usize],
        )
        .unwrap();
        log(Some(dir.path()), "after-rotate");
        assert!(dir.path().join(PREV_LOG_FILE).is_file());
        let fresh = fs::read_to_string(dir.path().join(LOG_FILE)).unwrap();
        assert!(fresh.contains("after-rotate"));
        assert!(fresh.len() < 256);
    }

    #[test]
    fn extracts_url_host_without_query() {
        assert_eq!(
            url_host("https://lunabox.myqnapcloud.com/share.cgi?ssid=abc"),
            "lunabox.myqnapcloud.com"
        );
        assert_eq!(
            url_host("https://upload.shind0.synology.me/models/x.onnx"),
            "upload.shind0.synology.me"
        );
    }
}
