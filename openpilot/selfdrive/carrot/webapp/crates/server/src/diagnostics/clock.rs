//! Browser time is UTC. Change the local timezone independently of clock drift.
use crate::cli::read_cli;
use carrot_protocol::{
    ErrorCode,
    diagnostics::{ClockRequest, ClockStatus},
};
use rustix::fs::{Mode, OFlags, open};
use std::{
    fs::{self, File},
    io::{self, Read, Write},
    path::{Path, PathBuf},
    process::Command,
    sync::Mutex,
    time::{Instant, SystemTime, UNIX_EPOCH},
};

const THRESHOLD_SEC: u32 = 10;
const ZONE_LIMIT: u64 = 1024 * 1024;
const LOCALTIME: &str = "/data/etc/localtime";

pub(crate) struct Clock(Mutex<Backend>);

enum Backend {
    Device,
    Trial(PathBuf),
}

impl Clock {
    pub(crate) fn device() -> Self {
        Self(Mutex::new(Backend::Device))
    }

    /// The fixture contains epoch_ms, zoneinfo/<name> and optional localtime.
    pub(crate) fn trial(root: PathBuf) -> Self {
        Self(Mutex::new(Backend::Trial(root)))
    }

    pub(crate) fn read(&self) -> Result<ClockStatus, ErrorCode> {
        self.0.lock().map_err(|_| ErrorCode::Unavailable)?.read()
    }

    pub(crate) fn sync(&self, input: ClockRequest) -> Result<ClockStatus, ErrorCode> {
        let target = input.epoch_ms / 1000;
        // Linux CLOCK_REALTIME represents nanoseconds in a signed 64-bit value.
        if target == 0 || target > i64::MAX as u64 / 1_000_000_000 {
            return Err(ErrorCode::InvalidRequest);
        }
        let name = match input.timezone.trim() {
            "" => "UTC",
            value => value,
        };
        if name.len() > 255
            || name.split('/').any(|part| {
                part.is_empty()
                    || !part
                        .bytes()
                        .all(|b| b.is_ascii_alphanumeric() || b"_+-".contains(&b))
            })
        {
            return Err(ErrorCode::InvalidRequest);
        }

        let backend = self.0.lock().map_err(|_| ErrorCode::Unavailable)?;
        let mut status = backend.read()?;
        match backend.install_zone(name) {
            Ok(changed) => status.timezone_changed = changed,
            Err(ErrorCode::InvalidRequest) => return Err(ErrorCode::InvalidRequest),
            Err(_) => {
                status.failed_step = Some("timezone".into());
                return Ok(status);
            }
        }
        if target.abs_diff(status.epoch_ms / 1000) > u64::from(THRESHOLD_SEC) {
            let started = Instant::now();
            let written = match &*backend {
                Backend::Device => sudo(&["/usr/bin/date", "-u", "-s", &format!("@{target}")]),
                Backend::Trial(root) => {
                    publish(root, "epoch_ms", (target * 1000).to_string().as_bytes())
                }
            };
            if let Ok(after) = backend.epoch_ms() {
                status.epoch_ms = after;
                status.time_changed = written.is_ok()
                    && (target..=target + started.elapsed().as_secs() + 1)
                        .contains(&(after / 1000));
            }
            if !status.time_changed {
                status.failed_step = Some("clock".into());
            }
        }
        Ok(status)
    }
}

impl Backend {
    fn read(&self) -> Result<ClockStatus, ErrorCode> {
        Ok(ClockStatus {
            epoch_ms: self.epoch_ms().map_err(|_| ErrorCode::Unavailable)?,
            threshold_sec: THRESHOLD_SEC,
            timezone_changed: false,
            time_changed: false,
            failed_step: None,
        })
    }

    fn epoch_ms(&self) -> io::Result<u64> {
        match self {
            Self::Device => SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .map(|d| d.as_millis() as u64)
                .map_err(io::Error::other),
            Self::Trial(root) => {
                let bytes = regular(&root.join("epoch_ms"), 32)?;
                std::str::from_utf8(&bytes)
                    .map_err(io::Error::other)?
                    .trim()
                    .parse()
                    .map_err(io::Error::other)
            }
        }
    }

    fn install_zone(&self, name: &str) -> Result<bool, ErrorCode> {
        use ErrorCode::{InvalidRequest, Unavailable};
        let (zones, dest) = match self {
            Self::Device => (
                PathBuf::from("/usr/share/zoneinfo"),
                PathBuf::from(LOCALTIME),
            ),
            Self::Trial(root) => (
                root.canonicalize()
                    .map_err(|_| Unavailable)?
                    .join("zoneinfo"),
                root.join("localtime"),
            ),
        };
        // Accept IANA aliases, but never follow a link outside zoneinfo.
        let zone = zones
            .join(name)
            .canonicalize()
            .map_err(|e| match e.kind() {
                io::ErrorKind::NotFound | io::ErrorKind::NotADirectory => InvalidRequest,
                _ => Unavailable,
            })?;
        if !zone.starts_with(&zones) || !zone.is_file() {
            return Err(InvalidRequest);
        }
        let bytes = regular(&zone, ZONE_LIMIT).map_err(|_| Unavailable)?;
        if !bytes.starts_with(b"TZif") {
            return Err(InvalidRequest);
        }
        let matches = || regular(&dest, ZONE_LIMIT).is_ok_and(|current| current == bytes);
        if matches() {
            return Ok(false);
        }
        match self {
            Self::Trial(root) => publish(root, "localtime", &bytes),
            Self::Device => install(zone.to_str().ok_or(InvalidRequest)?),
        }
        .map_err(|_| Unavailable)?;
        matches().then_some(true).ok_or(Unavailable)
    }
}

// AGNOS touches localtime at boot. Even a matching symlink must be replaced.
fn regular(path: &Path, limit: u64) -> io::Result<Vec<u8>> {
    let flags = OFlags::RDONLY | OFlags::NOFOLLOW | OFlags::NONBLOCK | OFlags::CLOEXEC;
    let file = File::from(open(path, flags, Mode::empty())?);
    if !file.metadata()?.is_file() {
        return Err(io::ErrorKind::InvalidData.into());
    }
    let mut bytes = Vec::new();
    file.take(limit + 1).read_to_end(&mut bytes)?;
    if bytes.len() as u64 > limit {
        return Err(io::ErrorKind::InvalidData.into());
    }
    Ok(bytes)
}

fn publish(root: &Path, name: &str, bytes: &[u8]) -> io::Result<()> {
    let temp = root.join(format!("{name}.tmp"));
    let mut file = File::create_new(&temp)?;
    let result = file
        .write_all(bytes)
        .and_then(|()| fs::rename(&temp, root.join(name)));
    if result.is_err() {
        let _ = fs::remove_file(temp);
    }
    result
}

fn sudo(args: &[&str]) -> io::Result<()> {
    read_cli(
        Command::new("/usr/bin/sudo").args(["-n", "--"]).args(args),
        256,
    )
    .map(|_| ())
    .ok_or_else(|| io::Error::other("clock command failed"))
}

fn install(zone: &str) -> io::Result<()> {
    // Stage next to the destination in root-owned /data/etc so rename is atomic.
    let nonce = getrandom::u64().map_err(|_| io::Error::other("no entropy"))?;
    let temp = format!("{LOCALTIME}.{nonce:016x}");
    let result = sudo(&["/usr/bin/install", "-m", "0644", "--", zone, &temp])
        .and_then(|()| sudo(&["/usr/bin/mv", "-T", "--", &temp, LOCALTIME]));
    if result.is_err() {
        let _ = sudo(&["/usr/bin/rm", "-f", "--", &temp]);
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::os::unix::fs::symlink;

    const NOW: u64 = 1_750_000_000_000;

    fn fixture(test: impl FnOnce(&Clock, &Path)) {
        let root =
            std::env::temp_dir().join(format!("cw-clock-{:016x}", getrandom::u64().unwrap()));
        fs::create_dir(&root).unwrap();
        fs::create_dir_all(root.join("zoneinfo/Asia")).unwrap();
        fs::write(root.join("zoneinfo/Asia/Seoul"), b"TZifSeoul").unwrap();
        fs::write(root.join("zoneinfo/UTC"), b"TZifUTC").unwrap();
        fs::write(root.join("epoch_ms"), NOW.to_string()).unwrap();
        test(&Clock::trial(root.clone()), &root);
        fs::remove_dir_all(root).unwrap();
    }

    fn request(epoch_ms: u64, name: &str) -> ClockRequest {
        ClockRequest {
            epoch_ms,
            timezone: name.into(),
        }
    }

    #[test]
    fn replace_even_matching_link_before_threshold_check() {
        fixture(|clock, root| {
            let dest = root.join("localtime");
            symlink("zoneinfo/Asia/Seoul", &dest).unwrap();
            let status = clock.sync(request(NOW + 10_999, "Asia/Seoul")).unwrap();
            assert!(status.timezone_changed && !status.time_changed);
            assert!(status.failed_step.is_none());
            assert!(dest.symlink_metadata().unwrap().is_file());
            assert_eq!(fs::read(&dest).unwrap(), b"TZifSeoul");
            assert_eq!(clock.read().unwrap().epoch_ms, NOW);

            let status = clock.sync(request(NOW - 10_001, "Asia/Seoul")).unwrap();
            assert!(!status.timezone_changed && status.time_changed);
            assert_eq!(status.epoch_ms, NOW - 11_000);
            assert_eq!(clock.read().unwrap().epoch_ms, status.epoch_ms);
        });
    }

    #[test]
    fn reject_invalid_inputs_before_any_write() {
        fixture(|clock, root| {
            fs::write(root.join("zoneinfo/bad"), b"not a zone").unwrap();
            fs::write(root.join("other"), b"TZifoutside").unwrap();
            symlink("../other", root.join("zoneinfo/escape")).unwrap();
            for name in ["/UTC", "../other", "escape", "bad", "missing", "UTC;date"] {
                assert!(matches!(
                    clock.sync(request(NOW + 20_000, name)),
                    Err(ErrorCode::InvalidRequest)
                ));
            }
            assert!(matches!(
                clock.sync(request(u64::MAX, "UTC")),
                Err(ErrorCode::InvalidRequest)
            ));
            assert!(!root.join("localtime").exists());
            assert_eq!(clock.read().unwrap().epoch_ms, NOW);
        });
    }

    #[test]
    fn failures_report_only_verified_changes() {
        fixture(|clock, root| {
            let sync = || clock.sync(request(NOW + 11_000, "")).unwrap();
            fs::create_dir(root.join("localtime")).unwrap();
            let status = sync();
            assert_eq!(status.failed_step.as_deref(), Some("timezone"));
            assert!(!status.timezone_changed && !status.time_changed);
            assert_eq!(clock.read().unwrap().epoch_ms, NOW);

            fs::remove_dir(root.join("localtime")).unwrap();
            fs::create_dir(root.join("epoch_ms.tmp")).unwrap();
            let status = sync();
            assert_eq!(status.failed_step.as_deref(), Some("clock"));
            assert!(status.timezone_changed && !status.time_changed);
            assert_eq!(fs::read(root.join("localtime")).unwrap(), b"TZifUTC");
            assert_eq!(status.epoch_ms, NOW);
        });
    }
}
