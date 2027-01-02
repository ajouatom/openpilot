//! Automatic resumable downloader and atomic installer for the Korean World-View
//! map bundle (`wv_map_kr` + `wv_map_kr_v2`).
//!
//! Uses Rust-native `ureq` + `sha2` + `zstd` + `tar`, so it has zero external
//! CLI/Python dependencies on AGNOS 19.8 or 20.8.
use crate::map::Index;
use rustix::fs::{flock, statvfs, FlockOperation};
use sha2::{Digest, Sha256};
use std::{
    fs::{self, File, OpenOptions},
    io::{self, BufReader, Read, Write},
    path::{Component, Path, PathBuf},
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    time::Duration,
};

/// Default QNAP direct-download URL (`wv_map_kr_v2.tar.zst`, supports HTTP Range 206).
pub const DEFAULT_URL: &str = "https://lunabox.myqnapcloud.com/share.cgi?ssid=665ef217f2c94acd84afbe84bf2cde3f&fid=665ef217f2c94acd84afbe84bf2cde3f&open=normal&ep=";
/// Exact archive size in bytes of `wv_map_kr_v2.tar.zst`.
pub const DEFAULT_BYTES: u64 = 294_162_412;
/// Exact SHA-256 of `wv_map_kr_v2.tar.zst`.
pub const DEFAULT_SHA256: &str =
    "9417303bed2cb2f84830b3a5916200fd6787d9a62e91a27bb5178484b4630bf3";
/// Default storage parent on the comma device.
pub const DEFAULT_ROOT: &str = "/data/media/0";

const SYNC_DIR_NAME: &str = ".wv_map_sync";
const PART_NAME: &str = "wv_map_kr_v2.tar.zst.part";
const LOCK_NAME: &str = "sync.lock";
const STAGE_NAME: &str = "stage";
const STAMP_NAME: &str = ".bundle_sha256";
/// Free space headroom required before downloading/unpacking (281 MB archive + 849 MB unpacked + margin).
const MIN_FREE_BYTES: u64 = 1_500_000_000;
/// Hard cap on unpacked bytes (actual bundle is ~891 MB).
const MAX_UNPACKED_BYTES: u64 = 1_200_000_000;
/// Hard cap on archive download if expected_bytes == 0.
const MAX_ARCHIVE_BYTES: u64 = 512 << 20;

#[derive(Clone, Debug)]
pub struct Config {
    pub root: PathBuf,
    pub url: String,
    pub expected_bytes: u64,
    pub expected_sha256: String,
    pub min_free_bytes: u64,
    pub require_v2_index: bool,
}

impl Config {
    pub fn from_env() -> Self {
        let root = std::env::var("WORLDVIEW_MAP_DIR")
            .ok()
            .filter(|v| !v.is_empty())
            .map(PathBuf::from)
            .unwrap_or_else(|| PathBuf::from(DEFAULT_ROOT));
        let url = std::env::var("WORLDVIEW_MAP_URL")
            .ok()
            .filter(|v| !v.is_empty())
            .unwrap_or_else(|| DEFAULT_URL.to_owned());
        let expected_sha256 = std::env::var("WORLDVIEW_MAP_SHA256")
            .ok()
            .filter(|v| !v.is_empty())
            .unwrap_or_else(|| DEFAULT_SHA256.to_owned())
            .to_ascii_lowercase();
        let expected_bytes = std::env::var("WORLDVIEW_MAP_BYTES")
            .ok()
            .and_then(|v| v.parse::<u64>().ok())
            .unwrap_or_else(|| {
                if url == DEFAULT_URL && expected_sha256 == DEFAULT_SHA256 {
                    DEFAULT_BYTES
                } else {
                    0
                }
            });
        Self {
            root,
            url,
            expected_bytes,
            expected_sha256,
            min_free_bytes: MIN_FREE_BYTES,
            require_v2_index: true,
        }
    }

    pub fn base_dir(&self) -> PathBuf {
        self.root.join("wv_map_kr")
    }

    pub fn ext_dir(&self) -> PathBuf {
        self.root.join("wv_map_kr_v2")
    }
}

#[derive(Debug, PartialEq, Eq)]
pub enum Outcome {
    AlreadyInstalled,
    Installed,
    Interrupted,
    Busy,
}

/// Returns `true` when both `wv_map_kr` and `wv_map_kr_v2` are already valid on disk
/// (and if a bundle stamp exists, it matches `cfg.expected_sha256`).
pub fn is_installed(cfg: &Config) -> bool {
    let base = cfg.base_dir();
    let ext = cfg.ext_dir();
    let valid_index = if cfg.require_v2_index {
        Index::open(&base, &ext).is_some_and(|idx| (idx.hash >> 32) != 0)
    } else {
        base.join("manifest.json").is_file() && ext.join("manifest.json").is_file()
    };
    if !valid_index {
        return false;
    }
    if cfg.expected_sha256.is_empty() {
        return true;
    }
    match fs::read_to_string(base.join(STAMP_NAME)) {
        // Respect manually-copied valid v1+v2 maps that have no stamp file.
        Err(e) if e.kind() == io::ErrorKind::NotFound => true,
        Ok(stamp) => stamp.trim().eq_ignore_ascii_case(&cfg.expected_sha256),
        Err(_) => false,
    }
}

/// Background retry loop used by both `worldview_map_sync` (offroad) and `worldviewd` (onroad fallback).
pub fn sync_loop(stop: &AtomicBool, on_ready: Option<Arc<AtomicBool>>) {
    sync_loop_when(stop, on_ready, || true);
}

/// Gated retry loop: if the map bundle is already installed on disk, marks ready immediately;
/// otherwise waits without touching the network or disk until `enabled()` returns `true`.
pub fn sync_loop_when<F>(stop: &AtomicBool, on_ready: Option<Arc<AtomicBool>>, enabled: F)
where
    F: Fn() -> bool,
{
    let cfg = Config::from_env();
    sync_loop_with_cfg_when(&cfg, stop, on_ready, Duration::from_secs(5), enabled);
}

fn sync_loop_with_cfg_when<F>(
    cfg: &Config,
    stop: &AtomicBool,
    on_ready: Option<Arc<AtomicBool>>,
    idle_poll: Duration,
    enabled: F,
) where
    F: Fn() -> bool,
{
    if cfg.url.eq_ignore_ascii_case("off") || cfg.url.eq_ignore_ascii_case("none") {
        wait_until_stopped(stop);
        return;
    }
    let mut backoff_s = 15u64;
    while !stop.load(Ordering::Relaxed) {
        if is_installed(cfg) {
            if let Some(flag) = &on_ready {
                flag.store(true, Ordering::Release);
            }
            wait_until_stopped(stop);
            return;
        }
        if !enabled() {
            sleep_interruptible(stop, idle_poll);
            continue;
        }
        match sync_once(cfg, stop) {
            Ok(Outcome::AlreadyInstalled | Outcome::Installed) => {
                eprintln!(
                    "worldview map sync: ready at {}",
                    cfg.base_dir().display()
                );
                if let Some(flag) = &on_ready {
                    flag.store(true, Ordering::Release);
                }
                wait_until_stopped(stop);
                return;
            }
            Ok(Outcome::Interrupted) => return,
            Ok(Outcome::Busy) => {
                sleep_interruptible(stop, Duration::from_secs(5));
            }
            Err(err) => {
                eprintln!("worldview map sync: {err} (retry in {backoff_s}s)");
                sleep_interruptible(stop, Duration::from_secs(backoff_s));
                backoff_s = (backoff_s * 2).min(60);
            }
        }
    }
}

fn wait_until_stopped(stop: &AtomicBool) {
    while !stop.load(Ordering::Relaxed) {
        std::thread::sleep(Duration::from_millis(500));
    }
}

fn sleep_interruptible(stop: &AtomicBool, total: Duration) {
    let step = Duration::from_millis(250);
    let mut left = total;
    while !left.is_zero() && !stop.load(Ordering::Relaxed) {
        let s = left.min(step);
        std::thread::sleep(s);
        left = left.saturating_sub(s);
    }
}

pub fn sync_once(cfg: &Config, stop: &AtomicBool) -> Result<Outcome, String> {
    if is_installed(cfg) {
        return Ok(Outcome::AlreadyInstalled);
    }
    if !cfg.root.is_dir() {
        return Err(format!("map root missing: {}", cfg.root.display()));
    }
    let work = cfg.root.join(SYNC_DIR_NAME);
    fs::create_dir_all(&work).map_err(|e| format!("create sync dir: {e}"))?;
    let lock_file = OpenOptions::new()
        .create(true)
        .read(true)
        .write(true)
        .truncate(false)
        .open(work.join(LOCK_NAME))
        .map_err(|e| format!("open lock: {e}"))?;
    if flock(&lock_file, FlockOperation::NonBlockingLockExclusive).is_err() {
        return Ok(Outcome::Busy);
    }
    if is_installed(cfg) {
        return Ok(Outcome::AlreadyInstalled);
    }

    let part = work.join(PART_NAME);
    let existing = fs::metadata(&part).map(|m| m.len()).unwrap_or(0);
    check_free_space(&cfg.root, cfg.min_free_bytes.saturating_sub(existing))?;

    match download_resumable(cfg, &part, stop)? {
        DownloadState::Interrupted => return Ok(Outcome::Interrupted),
        DownloadState::Complete => {}
    }

    if !cfg.expected_sha256.is_empty() {
        let got = sha256_file(&part, stop)?;
        let Some(got) = got else {
            return Ok(Outcome::Interrupted);
        };
        if !got.eq_ignore_ascii_case(&cfg.expected_sha256) {
            let _ = fs::remove_file(&part);
            return Err(format!(
                "sha256 mismatch: got {got}, expected {}",
                cfg.expected_sha256
            ));
        }
    }

    let stage = work.join(STAGE_NAME);
    let _ = fs::remove_dir_all(&stage);
    fs::create_dir_all(&stage).map_err(|e| format!("create stage dir: {e}"))?;
    if !unpack_tar_zst(&part, &stage, stop)? {
        let _ = fs::remove_dir_all(&stage);
        return Ok(Outcome::Interrupted);
    }

    let staged_base = stage.join("wv_map_kr");
    let staged_ext = stage.join("wv_map_kr_v2");
    if cfg.require_v2_index {
        let valid = Index::open(&staged_base, &staged_ext)
            .is_some_and(|idx| (idx.hash >> 32) != 0);
        if !valid {
            let _ = fs::remove_dir_all(&stage);
            let _ = fs::remove_file(&part);
            return Err("unpacked map failed Index::open v1+v2 validation".into());
        }
    } else if !staged_base.join("manifest.json").is_file()
        || !staged_ext.join("manifest.json").is_file()
    {
        let _ = fs::remove_dir_all(&stage);
        return Err("unpacked bundle missing manifest.json".into());
    }

    if !cfg.expected_sha256.is_empty() {
        fs::write(
            staged_base.join(STAMP_NAME),
            format!("{}\n", cfg.expected_sha256),
        )
        .map_err(|e| format!("write stamp: {e}"))?;
    }

    atomic_replace_dir(&staged_base, &cfg.base_dir())?;
    atomic_replace_dir(&staged_ext, &cfg.ext_dir())?;

    let _ = fs::remove_file(&part);
    let _ = fs::remove_dir_all(&stage);
    Ok(Outcome::Installed)
}

fn check_free_space(path: &Path, need: u64) -> Result<(), String> {
    if need == 0 {
        return Ok(());
    }
    let st = statvfs(path).map_err(|e| format!("statvfs {}: {e}", path.display()))?;
    let avail = st.f_bavail.saturating_mul(st.f_frsize);
    if avail < need {
        return Err(format!(
            "insufficient free space on {}: {} MiB available, need {} MiB",
            path.display(),
            avail >> 20,
            need >> 20
        ));
    }
    Ok(())
}

enum DownloadState {
    Complete,
    Interrupted,
}

fn download_resumable(
    cfg: &Config,
    part: &Path,
    stop: &AtomicBool,
) -> Result<DownloadState, String> {
    let mut offset = fs::metadata(part).map(|m| m.len()).unwrap_or(0);
    if cfg.expected_bytes > 0 {
        if offset == cfg.expected_bytes {
            return Ok(DownloadState::Complete);
        }
        if offset > cfg.expected_bytes {
            let _ = fs::remove_file(part);
            offset = 0;
        }
    }

    let agent: ureq::Agent = ureq::Agent::config_builder()
        .timeout_connect(Some(Duration::from_secs(15)))
        .timeout_recv_response(Some(Duration::from_secs(30)))
        .timeout_recv_body(Some(Duration::from_secs(60)))
        .http_status_as_error(false)
        .build()
        .into();

    let mut req = agent.get(&cfg.url);
    if offset > 0 {
        req = req.header("Range", format!("bytes={offset}-"));
    }
    let response = req.call().map_err(|e| format!("http request failed: {e}"))?;
    let status = response.status().as_u16();
    let content_type = response
        .headers()
        .get("content-type")
        .and_then(|v| v.to_str().ok())
        .unwrap_or("")
        .to_ascii_lowercase();
    if content_type.starts_with("text/html") || content_type.starts_with("application/json") {
        return Err(format!("unexpected content-type: {content_type}"));
    }

    let content_range = response
        .headers()
        .get("content-range")
        .and_then(|v| v.to_str().ok())
        .map(str::to_owned);

    let (mut file, mut written) = match status {
        206 if offset > 0 => {
            let Some((start, total)) = content_range.as_deref().and_then(parse_content_range)
            else {
                return Err("206 response missing valid Content-Range".into());
            };
            if start != offset {
                return Err(format!(
                    "206 Content-Range start {start} != requested offset {offset}"
                ));
            }
            if cfg.expected_bytes > 0 && total != Some(cfg.expected_bytes) {
                return Err(format!(
                    "remote total {:?} != expected {}",
                    total, cfg.expected_bytes
                ));
            }
            let f = OpenOptions::new()
                .create(true)
                .append(true)
                .open(part)
                .map_err(|e| format!("open part for append: {e}"))?;
            (f, offset)
        }
        200 => {
            let f = OpenOptions::new()
                .create(true)
                .write(true)
                .truncate(true)
                .open(part)
                .map_err(|e| format!("create part: {e}"))?;
            (f, 0u64)
        }
        416 if cfg.expected_bytes > 0 && offset == cfg.expected_bytes => {
            return Ok(DownloadState::Complete);
        }
        416 => {
            let _ = fs::remove_file(part);
            return Err("416 Range Not Satisfiable; reset partial download".into());
        }
        code => return Err(format!("http status {code}")),
    };

    let limit = if cfg.expected_bytes > 0 {
        cfg.expected_bytes
    } else {
        MAX_ARCHIVE_BYTES
    };
    let mut reader = response.into_body().into_reader();
    let mut buf = vec![0u8; 64 * 1024];
    loop {
        if stop.load(Ordering::Relaxed) {
            let _ = file.flush();
            return Ok(DownloadState::Interrupted);
        }
        let n = reader
            .read(&mut buf)
            .map_err(|e| format!("http read at {written}: {e}"))?;
        if n == 0 {
            break;
        }
        written = written
            .checked_add(n as u64)
            .ok_or_else(|| "download size overflow".to_owned())?;
        if written > limit {
            drop(file);
            let _ = fs::remove_file(part);
            return Err(format!("download exceeded limit {limit} bytes"));
        }
        file.write_all(&buf[..n])
            .map_err(|e| format!("write part: {e}"))?;
    }
    file.sync_data().map_err(|e| format!("sync part: {e}"))?;

    if cfg.expected_bytes > 0 && written != cfg.expected_bytes {
        return Err(format!(
            "short download: {written}/{} bytes",
            cfg.expected_bytes
        ));
    }
    Ok(DownloadState::Complete)
}

/// Parses HTTP `Content-Range: bytes <start>-<end>/<total|*>`.
pub fn parse_content_range(header: &str) -> Option<(u64, Option<u64>)> {
    let rest = header.trim().strip_prefix("bytes ")?;
    let (range, total_s) = rest.split_once('/')?;
    let (start_s, _end_s) = range.split_once('-')?;
    let start = start_s.trim().parse::<u64>().ok()?;
    let total = if total_s.trim() == "*" {
        None
    } else {
        Some(total_s.trim().parse::<u64>().ok()?)
    };
    Some((start, total))
}

fn sha256_file(path: &Path, stop: &AtomicBool) -> Result<Option<String>, String> {
    let mut file = File::open(path).map_err(|e| format!("open for sha256: {e}"))?;
    let mut hasher = Sha256::new();
    let mut buf = vec![0u8; 64 * 1024];
    loop {
        if stop.load(Ordering::Relaxed) {
            return Ok(None);
        }
        let n = file.read(&mut buf).map_err(|e| format!("read sha256: {e}"))?;
        if n == 0 {
            break;
        }
        hasher.update(&buf[..n]);
    }
    let digest = hasher.finalize();
    let mut hex = String::with_capacity(64);
    for b in digest {
        use std::fmt::Write as _;
        let _ = write!(&mut hex, "{b:02x}");
    }
    Ok(Some(hex))
}

fn safe_member_path(path: &Path) -> Result<PathBuf, String> {
    let mut parts = Vec::new();
    for comp in path.components() {
        match comp {
            Component::CurDir => {}
            Component::Normal(name) => parts.push(name.to_os_string()),
            Component::ParentDir | Component::RootDir | Component::Prefix(_) => {
                return Err(format!("unsafe archive path: {}", path.display()));
            }
        }
    }
    let first = parts
        .first()
        .and_then(|s| s.to_str())
        .ok_or_else(|| "empty archive path".to_owned())?;
    if !matches!(first, "wv_map_kr" | "wv_map_kr_v2") || parts.len() > 2 {
        return Err(format!("unexpected archive member: {}", path.display()));
    }
    let mut out = PathBuf::new();
    for p in parts {
        out.push(p);
    }
    Ok(out)
}

fn unpack_tar_zst(archive_path: &Path, stage: &Path, stop: &AtomicBool) -> Result<bool, String> {
    let file = File::open(archive_path).map_err(|e| format!("open archive: {e}"))?;
    let decoder = zstd::stream::read::Decoder::new(BufReader::new(file))
        .map_err(|e| format!("zstd decoder init: {e}"))?;
    let mut archive = tar::Archive::new(decoder);
    let mut total = 0u64;
    let mut buf = vec![0u8; 64 * 1024];

    for entry in archive.entries().map_err(|e| format!("tar entries: {e}"))? {
        if stop.load(Ordering::Relaxed) {
            return Ok(false);
        }
        let mut entry = entry.map_err(|e| format!("tar entry: {e}"))?;
        let kind = entry.header().entry_type();
        if !kind.is_file() && !kind.is_dir() {
            return Err("archive contains unsupported entry type".into());
        }
        let member = entry
            .path()
            .map_err(|e| format!("tar path: {e}"))?
            .into_owned();
        let rel = safe_member_path(&member)?;
        let target = stage.join(&rel);
        if kind.is_dir() {
            fs::create_dir_all(&target).map_err(|e| format!("mkdir {}: {e}", target.display()))?;
            continue;
        }
        if let Some(parent) = target.parent() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("mkdir parent {}: {e}", parent.display()))?;
        }
        let mut out =
            File::create(&target).map_err(|e| format!("create {}: {e}", target.display()))?;
        loop {
            if stop.load(Ordering::Relaxed) {
                return Ok(false);
            }
            let n = entry
                .read(&mut buf)
                .map_err(|e| format!("decompress {}: {e}", rel.display()))?;
            if n == 0 {
                break;
            }
            total = total
                .checked_add(n as u64)
                .ok_or_else(|| "unpacked size overflow".to_owned())?;
            if total > MAX_UNPACKED_BYTES {
                return Err(format!("unpacked size exceeded {MAX_UNPACKED_BYTES} bytes"));
            }
            out.write_all(&buf[..n])
                .map_err(|e| format!("write {}: {e}", target.display()))?;
        }
        out.sync_data()
            .map_err(|e| format!("sync {}: {e}", target.display()))?;
    }
    Ok(true)
}

fn atomic_replace_dir(src: &Path, dst: &Path) -> Result<(), String> {
    let backup = dst.with_extension("old");
    if backup.exists() {
        let _ = fs::remove_dir_all(&backup);
    }
    let had_dst = dst.exists();
    if had_dst {
        fs::rename(dst, &backup).map_err(|e| format!("backup {}: {e}", dst.display()))?;
    }
    if let Err(e) = fs::rename(src, dst) {
        if had_dst {
            let _ = fs::rename(&backup, dst);
        }
        return Err(format!("install {}: {e}", dst.display()));
    }
    if had_dst {
        let _ = fs::remove_dir_all(&backup);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{
        io::{BufRead, BufReader as StdBufReader},
        net::TcpListener,
        thread,
    };

    fn make_bundle(files: &[(&str, &[u8])]) -> (Vec<u8>, String) {
        let mut tar_bytes = Vec::new();
        {
            let mut builder = tar::Builder::new(&mut tar_bytes);
            for (name, data) in files {
                let mut hdr = tar::Header::new_gnu();
                hdr.set_size(data.len() as u64);
                hdr.set_mode(0o644);
                hdr.set_cksum();
                builder.append_data(&mut hdr, *name, *data).unwrap();
            }
            builder.finish().unwrap();
        }
        let zst_bytes = zstd::stream::encode_all(&tar_bytes[..], 3).unwrap();
        let digest = Sha256::digest(&zst_bytes);
        let mut hex = String::with_capacity(64);
        for b in digest {
            use std::fmt::Write as _;
            let _ = write!(&mut hex, "{b:02x}");
        }
        (zst_bytes, hex)
    }

    fn spawn_range_server(body: Vec<u8>, content_type: &'static str, max_hits: usize) -> String {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        thread::spawn(move || {
            for _ in 0..max_hits {
                let Ok((mut stream, _)) = listener.accept() else {
                    break;
                };
                let mut reader = StdBufReader::new(stream.try_clone().unwrap());
                let mut range_start = None;
                let mut line = String::new();
                loop {
                    line.clear();
                    if reader.read_line(&mut line).unwrap_or(0) == 0 || line == "\r\n" {
                        break;
                    }
                    if let Some(v) = line
                        .to_ascii_lowercase()
                        .strip_prefix("range: bytes=")
                    {
                        if let Some(start_s) = v.trim().split('-').next() {
                            range_start = start_s.parse::<usize>().ok();
                        }
                    }
                }
                if let Some(start) = range_start {
                    let slice = &body[start.min(body.len())..];
                    let end = body.len().saturating_sub(1);
                    let hdr = format!(
                        "HTTP/1.1 206 Partial Content\r\nContent-Type: {content_type}\r\nContent-Range: bytes {start}-{end}/{}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                        body.len(),
                        slice.len()
                    );
                    let _ = stream.write_all(hdr.as_bytes());
                    let _ = stream.write_all(slice);
                } else {
                    let hdr = format!(
                        "HTTP/1.1 200 OK\r\nContent-Type: {content_type}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                        body.len()
                    );
                    let _ = stream.write_all(hdr.as_bytes());
                    let _ = stream.write_all(&body);
                }
            }
        });
        format!("http://{addr}/wv_map_kr_v2.tar.zst")
    }

    fn temp_root(tag: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!(
            "wv-map-sync-test-{tag}-{}-{}",
            std::process::id(),
            crate::map::Index::open(Path::new("/nope"), Path::new("/nope"))
                .map_or(0, |i| i.hash)
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn content_range_parses_valid_and_rejects_bad() {
        assert_eq!(
            parse_content_range("bytes 0-31/294162412"),
            Some((0, Some(294_162_412)))
        );
        assert_eq!(parse_content_range("bytes 1024-2047/*"), Some((1024, None)));
        assert_eq!(parse_content_range("items 0-1/2"), None);
    }

    #[test]
    fn safe_member_path_rejects_traversal_and_unknown_roots() {
        assert!(safe_member_path(Path::new("wv_map_kr/manifest.json")).is_ok());
        assert!(safe_member_path(Path::new("wv_map_kr_v2/arms.i32")).is_ok());
        assert!(safe_member_path(Path::new("../etc/passwd")).is_err());
        assert!(safe_member_path(Path::new("other/foo")).is_err());
        assert!(safe_member_path(Path::new("wv_map_kr/nested/x")).is_err());
    }

    #[test]
    fn resumable_download_verifies_unpacks_and_skips_when_installed() {
        let (bundle, sha) = make_bundle(&[
            ("wv_map_kr/manifest.json", br#"{"version":1}"#),
            ("wv_map_kr/grid.bin", b"griddata1234567890"),
            ("wv_map_kr_v2/manifest.json", br#"{"arms":1}"#),
            ("wv_map_kr_v2/arms.i32", b"armsdata"),
        ]);
        let url = spawn_range_server(bundle.clone(), "application/octet-stream", 2);
        let root = temp_root("resume");
        let work = root.join(SYNC_DIR_NAME);
        fs::create_dir_all(&work).unwrap();
        // Pre-seed half the archive to exercise HTTP 206 resume.
        let half = bundle.len() / 2;
        fs::write(work.join(PART_NAME), &bundle[..half]).unwrap();

        let cfg = Config {
            root: root.clone(),
            url,
            expected_bytes: bundle.len() as u64,
            expected_sha256: sha.clone(),
            min_free_bytes: 0,
            require_v2_index: false,
        };
        let stop = AtomicBool::new(false);
        assert_eq!(sync_once(&cfg, &stop).unwrap(), Outcome::Installed);
        assert_eq!(
            fs::read(root.join("wv_map_kr/grid.bin")).unwrap(),
            b"griddata1234567890"
        );
        assert_eq!(
            fs::read(root.join("wv_map_kr_v2/arms.i32")).unwrap(),
            b"armsdata"
        );
        assert!(!work.join(PART_NAME).exists());
        // Second call sees valid installed bundle + stamp and skips immediately.
        assert_eq!(sync_once(&cfg, &stop).unwrap(), Outcome::AlreadyInstalled);
        let _ = fs::remove_dir_all(&root);
    }

    #[test]
    fn rejects_html_share_page_and_bad_sha256() {
        let html_url = spawn_range_server(b"<!DOCTYPE html>".to_vec(), "text/html", 1);
        let root = temp_root("reject");
        let stop = AtomicBool::new(false);
        let cfg_html = Config {
            root: root.clone(),
            url: html_url,
            expected_bytes: 15,
            expected_sha256: String::new(),
            min_free_bytes: 0,
            require_v2_index: false,
        };
        assert!(sync_once(&cfg_html, &stop)
            .unwrap_err()
            .contains("content-type"));

        let (bundle, _) = make_bundle(&[("wv_map_kr/manifest.json", b"{}")]);
        let bad_sha_url = spawn_range_server(bundle.clone(), "application/octet-stream", 1);
        let cfg_bad = Config {
            root: root.clone(),
            url: bad_sha_url,
            expected_bytes: bundle.len() as u64,
            expected_sha256: "0".repeat(64),
            min_free_bytes: 0,
            require_v2_index: false,
        };
        assert!(sync_once(&cfg_bad, &stop)
            .unwrap_err()
            .contains("sha256 mismatch"));
        assert!(!root.join(SYNC_DIR_NAME).join(PART_NAME).exists());
        let _ = fs::remove_dir_all(&root);
    }

    #[test]
    fn gated_sync_waits_until_enabled_then_installs() {
        let (bundle, sha) = make_bundle(&[
            ("wv_map_kr/manifest.json", br#"{"version":1}"#),
            ("wv_map_kr_v2/manifest.json", br#"{"arms":1}"#),
        ]);
        let url = spawn_range_server(bundle.clone(), "application/octet-stream", 1);
        let root = temp_root("gated");
        let cfg = Config {
            root: root.clone(),
            url,
            expected_bytes: bundle.len() as u64,
            expected_sha256: sha,
            min_free_bytes: 0,
            require_v2_index: false,
        };
        let stop = Arc::new(AtomicBool::new(false));
        let ready = Arc::new(AtomicBool::new(false));
        let enabled = Arc::new(AtomicBool::new(false));

        let stop_t = stop.clone();
        let ready_t = ready.clone();
        let enabled_t = enabled.clone();
        let cfg_t = cfg.clone();
        let handle = thread::spawn(move || {
            sync_loop_with_cfg_when(
                &cfg_t,
                &stop_t,
                Some(ready_t),
                Duration::from_millis(20),
                move || enabled_t.load(Ordering::Relaxed),
            );
        });

        thread::sleep(Duration::from_millis(80));
        assert!(!ready.load(Ordering::Acquire));
        assert!(!root.join(SYNC_DIR_NAME).exists());

        enabled.store(true, Ordering::Relaxed);
        let deadline = std::time::Instant::now() + Duration::from_secs(5);
        while !ready.load(Ordering::Acquire) && std::time::Instant::now() < deadline {
            thread::sleep(Duration::from_millis(20));
        }
        assert!(ready.load(Ordering::Acquire));
        assert!(is_installed(&cfg));
        stop.store(true, Ordering::Relaxed);
        handle.join().unwrap();
        let _ = fs::remove_dir_all(&root);
    }
}
