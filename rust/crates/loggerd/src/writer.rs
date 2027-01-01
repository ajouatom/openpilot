use crate::diagnostics;
use crate::Error;
use openpilot_cereal::log_capnp::{event, sentinel::SentinelType};
use openpilot_logging::{log_site, record::Level};
use openpilot_params::Params;
use std::{
    fs::{self, File},
    io::Write,
    os::unix::fs::DirBuilderExt,
    path::{Path, PathBuf},
};

/// zstd level 3: on a real 54 MB/min rlog it compresses 6.8x faster than the
/// original level 10 for a 7% larger file; compression was most of loggerd's CPU.
const LEVEL: i32 = 3;

struct Segment {
    path: PathBuf,
    rlog: zstd::stream::write::Encoder<'static, File>,
    qlog: zstd::stream::write::Encoder<'static, File>,
}

impl Segment {
    fn open(path: PathBuf) -> Result<Self, Error> {
        fs::DirBuilder::new()
            .recursive(true)
            .mode(0o775)
            .create(&path)?;
        File::create(path.join("rlog.lock"))?;
        Ok(Self {
            rlog: zstd::stream::write::Encoder::new(File::create(path.join("rlog.zst"))?, LEVEL)?,
            qlog: zstd::stream::write::Encoder::new(File::create(path.join("qlog.zst"))?, LEVEL)?,
            path,
        })
    }

    fn write(&mut self, bytes: &[u8], qlog: bool) -> Result<(), Error> {
        self.rlog.write_all(bytes)?;
        if qlog {
            self.qlog.write_all(bytes)?;
        }
        Ok(())
    }

    fn finish(self) -> Result<(), Error> {
        crate::files::close(self.rlog.finish()?)?;
        crate::files::close(self.qlog.finish()?)?;
        fs::remove_file(self.path.join("rlog.lock"))?;
        Ok(())
    }
}

pub struct Logger {
    root: PathBuf,
    pub route: String,
    pub part: i32,
    init: Vec<u8>,
    segment: Option<Segment>,
    preserved: Option<i32>,
}

impl Logger {
    pub fn new(root: &Path, route: String, init: Vec<u8>) -> Self {
        Self {
            root: root.to_owned(),
            route,
            init,
            part: -1,
            segment: None,
            preserved: None,
        }
    }

    pub fn path(&self) -> Result<&Path, Error> {
        self.segment
            .as_ref()
            .map(|segment| segment.path.as_path())
            .ok_or(Error::Invalid("segment is closed"))
    }

    pub fn next(&mut self, now: u64) -> Result<(), Error> {
        if self.segment.is_some() {
            self.sentinel(SentinelType::EndOfSegment, 0, now)?;
            if let Some(segment) = self.segment.take() {
                segment.finish()?;
            }
        }
        self.part = self
            .part
            .checked_add(1)
            .ok_or(Error::Invalid("segment overflow"))?;
        let mut segment = Segment::open(self.root.join(format!("{}--{}", self.route, self.part)))?;
        segment.write(&self.init, true)?;
        self.segment = Some(segment);
        self.sentinel(
            if self.part == 0 {
                SentinelType::StartOfRoute
            } else {
                SentinelType::StartOfSegment
            },
            0,
            now,
        )
    }

    pub fn write(&mut self, bytes: &[u8], qlog: bool) -> Result<(), Error> {
        self.segment
            .as_mut()
            .ok_or(Error::Invalid("segment is closed"))?
            .write(bytes, qlog)
    }

    fn sentinel(&mut self, kind: SentinelType, signal: i32, now: u64) -> Result<(), Error> {
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_valid(true);
        event.set_log_mono_time(now);
        let mut sentinel = event.init_sentinel();
        sentinel.set_type(kind);
        sentinel.set_signal(signal);
        self.write(&capnp::serialize::write_message_to_words(&message), true)
    }

    pub fn close(&mut self, signal: i32, now: u64) -> Result<(), Error> {
        if self.segment.is_some() {
            self.sentinel(SentinelType::EndOfRoute, signal, now)?;
            if let Some(segment) = self.segment.take() {
                segment.finish()?;
            }
        }
        Ok(())
    }

    pub fn preserve(&mut self, params: &Params) -> Result<(), Error> {
        if self.preserved == Some(self.part) {
            return Ok(());
        }
        diagnostics::emit(
            log_site!(),
            Level::Warning,
            format!("preserving {}", self.path()?.display()),
        );
        if let Err(error) = rustix::fs::setxattr(
            self.path()?,
            "user.preserve",
            b"1",
            rustix::fs::XattrFlags::empty(),
        ) {
            diagnostics::emit(
                log_site!(),
                Level::Error,
                format!(
                    "setxattr user.preserve failed for {}: {}",
                    self.path()?.display(),
                    crate::diagnostics::errno_text(error.raw_os_error())
                ),
            );
        }
        let key = "AthenadRecentlyViewedRoutes";
        optional(
            key,
            params.get(key).and_then(|routes| {
                let mut routes = routes.unwrap_or_default();
                routes.push(b',');
                routes.extend_from_slice(self.route.as_bytes());
                params.put(key, &routes)
            }),
        );
        self.preserved = Some(self.part);
        Ok(())
    }

    pub fn announce(&self, params: &Params) {
        let key = "CurrentRoute";
        optional(key, params.put(key, self.route.as_bytes()));
    }
}

/// These values only tell others about the recording, which goes on without them.
fn optional(key: &str, result: Result<(), openpilot_params::Error>) {
    if let Err(error) = result {
        diagnostics::emit(
            log_site!(),
            Level::Warning,
            format!("{key} not saved: {error}"),
        );
    }
}

/// A settings restore or a lost Params store can put the saved counter behind the
/// recordings. Numbers are names: a reused one sorts, and is deleted, as old.
fn next_route_count(root: &Path, mut count: u32) -> u32 {
    let entries = match fs::read_dir(root) {
        Ok(entries) => entries,
        Err(error) => {
            if error.kind() != std::io::ErrorKind::NotFound {
                diagnostics::emit(
                    log_site!(),
                    Level::Warning,
                    format!("Could not scan route numbers: {error}"),
                );
            }
            return count;
        }
    };
    for entry in entries.flatten() {
        // file_type does not follow a link.
        if !entry.file_type().is_ok_and(|kind| kind.is_dir()) {
            continue;
        }
        if let Some(route) = entry.file_name().to_str().and_then(route_number) {
            if route >= count {
                count = route.saturating_add(1);
            }
        }
    }
    count
}

/// The number of `xxxxxxxx--xxxxxxxxxx--segment`.
fn route_number(name: &str) -> Option<u32> {
    let mut parts = name.split("--");
    let (route, suffix, segment) = (parts.next()?, parts.next()?, parts.next()?);
    let hex =
        |text: &str, length| text.len() == length && text.bytes().all(|b| b.is_ascii_hexdigit());
    let valid = parts.next().is_none()
        && hex(route, 8)
        && hex(suffix, 10)
        && segment.bytes().all(|b| b.is_ascii_digit())
        && segment.parse::<u32>().is_ok();
    valid.then(|| u32::from_str_radix(route, 16).ok()).flatten()
}

pub fn route_name(params: &Params, root: &Path) -> Result<String, Error> {
    numbered(params, "RouteCount", |saved| next_route_count(root, saved))
}

pub fn identifier(params: &Params, key: &str) -> Result<String, Error> {
    numbered(params, key, |saved| saved)
}

fn numbered(params: &Params, key: &str, next: impl FnOnce(u32) -> u32) -> Result<String, Error> {
    let value = match params.get(key) {
        Ok(value) => value.unwrap_or_default(),
        Err(openpilot_params::Error::Io(_)) => Vec::new(),
        Err(error) => return Err(error.into()),
    };
    let saved = std::str::from_utf8(&value)
        .ok()
        .filter(|text| text.bytes().all(|b| b.is_ascii_digit()))
        .and_then(|text| text.parse::<u32>().ok())
        .unwrap_or(0);
    let counter = next(saved);
    if counter != saved {
        diagnostics::emit(
            log_site!(),
            Level::Warning,
            format!("Recovering {key} from {saved} to {counter}"),
        );
    }
    // A counter that cannot be saved does not stop the recording; the next start scans again.
    optional(
        key,
        params.put(key, counter.saturating_add(1).to_string().as_bytes()),
    );
    let mut random = [0_u8; 5];
    getrandom::fill(&mut random)?;
    let suffix: String = random.iter().map(|byte| format!("{byte:02x}")).collect();
    Ok(format!("{counter:08x}--{suffix}"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_new_route_comes_after_every_recorded_one() {
        let root = tempfile::tempdir().unwrap();
        let log = root.path().join("realdata");
        let params = Params::open(&root.path().join("params"), "d").unwrap();
        let number = |saved: &str| {
            params.put("RouteCount", saved.as_bytes()).unwrap();
            let name = route_name(&params, &log).unwrap();
            let next = params.get("RouteCount").unwrap().unwrap();
            (name[..8].to_owned(), String::from_utf8(next).unwrap())
        };
        // No recordings yet, and a value that is not a number.
        assert_eq!(number("7"), ("00000007".into(), "8".into()));
        assert_eq!(number("7x"), ("00000000".into(), "1".into()));
        for name in [
            // A route without its first segment counts too.
            "000001a3--c20ba54385--4",
            "00000002--c20ba54385--0",
            // None of these are recordings.
            "00000900--c20ba54385",
            "00000900--c20ba5438--0",
            "00000900--c20ba54385--x",
            "boot",
        ] {
            fs::create_dir_all(log.join(name)).unwrap();
        }
        fs::write(log.join("00000900--c20ba54385--0"), b"a file").unwrap();
        std::os::unix::fs::symlink(&log, log.join("00000901--c20ba54385--0")).unwrap();
        assert_eq!(number("3"), ("000001a4".into(), "421".into()));
        assert_eq!(number("500"), ("000001f4".into(), "501".into()));
    }

    #[test]
    fn the_recording_goes_on_without_the_route_name_or_the_bookmark_list() {
        for blocked in ["CurrentRoute", "AthenadRecentlyViewedRoutes"] {
            let root = tempfile::tempdir().unwrap();
            let params = Params::open(&root.path().join("params"), "d").unwrap();
            // A directory can be neither read nor replaced, also by root.
            fs::create_dir(params.directory().join(blocked)).unwrap();
            let mut logger = Logger::new(root.path(), "drive".into(), Vec::new());
            logger.next(1).unwrap();
            logger.announce(&params);
            logger.preserve(&params).unwrap();
            logger.write(b"after the bookmark", true).unwrap();
            logger.close(0, 2).unwrap();
            let log = File::open(root.path().join("drive--0/rlog.zst")).unwrap();
            let log = zstd::stream::decode_all(log).unwrap();
            assert!(log.windows(18).any(|part| part == b"after the bookmark"));
            let saved = ["CurrentRoute", "AthenadRecentlyViewedRoutes"]
                .map(|key| params.get(key).ok().flatten());
            let expected = [Some(b"drive".to_vec()), Some(b",drive".to_vec())];
            for (key, (saved, expected)) in ["CurrentRoute", "AthenadRecentlyViewedRoutes"]
                .iter()
                .zip(saved.into_iter().zip(expected))
            {
                assert_eq!(saved, (*key != blocked).then_some(expected).flatten());
            }
        }
    }
}
