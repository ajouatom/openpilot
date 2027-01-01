use crate::{
    aggregation::{Flush, Metrics, Tags},
    Error, FILE_LIMIT, FLUSH_SECONDS, STATS_SOCKET,
};
use openpilot_logging::{
    log_site,
    producer::Logger,
    record::{Level, Record},
    Value,
};
use openpilot_messaging::{runtime::SubMaster, state::Options};
use std::{
    fs,
    io::Write,
    os::unix::fs::MetadataExt,
    path::{Path, PathBuf},
    sync::atomic::{AtomicBool, Ordering},
    time::Duration,
};

pub use crate::clock::{Clock, SystemClock};
pub struct Configuration {
    pub endpoint: String,
    pub directory: PathBuf,
    pub source_root: PathBuf,
    pub device_type: Option<String>,
}
impl Configuration {
    pub fn for_runtime() -> Result<Self, Error> {
        let tici = Path::new("/TICI").is_file();
        let directory = if tici {
            PathBuf::from("/data/stats/")
        } else {
            let mut home = std::env::var_os("HOME")
                .or_else(|| home::home_dir().map(PathBuf::into_os_string))
                .ok_or(Error::Configuration("home directory unavailable"))?;
            home.push("/.comma");
            home.push(std::env::var_os("OPENPILOT_PREFIX").unwrap_or_default());
            home.push("/stats");
            PathBuf::from(home)
        };
        Ok(Self {
            endpoint: STATS_SOCKET.into(),
            directory,
            source_root: std::env::current_dir()?,
            device_type: None,
        })
    }
}
pub fn run(
    configuration: &Configuration,
    clock: &mut impl Clock,
    stop: &AtomicBool,
) -> Result<(), Error> {
    run_with_events(configuration, clock, stop, emit_event)
}
/// Run the same daemon with an injectable metric logging boundary. The fourth
/// input is independent of clocks/paths and preserves the source nested log-error handler.
pub fn run_with_events(
    configuration: &Configuration,
    clock: &mut impl Clock,
    stop: &AtomicBool,
    mut emit: impl FnMut(&mut Logger, &str, (&str, &str)) -> Result<(), Error>,
) -> Result<(), Error> {
    let factory = openpilot_logging::producer::Factory::for_runtime()?;
    let mut logger = factory.logger();
    let dongle_id = openpilot_params_typed::get_string(
        &openpilot_params::Params::for_runtime()?,
        "DongleId",
        &mut logger,
    )?;
    let context = zmq::Context::new();
    let socket = context.socket(zmq::PULL)?;
    socket.bind(&configuration.endpoint)?;
    fs::create_dir_all(&configuration.directory)?;
    let metadata = openpilot_runtime_version::get_build_metadata(&configuration.source_root)?;
    let tags = Tags::new(&metadata, || {
        Ok(match &configuration.device_type {
            Some(value) => value.clone(),
            None if Path::new("/TICI").is_file() => {
                fs::read_to_string("/sys/firmware/devicetree/base/model")?
                    .trim_matches('\0')
                    .rsplit("comma ")
                    .next()
                    .unwrap_or("")
                    .to_owned()
            }
            None => "pc".into(),
        })
    })?;
    let mut subscriber = SubMaster::for_runtime(&["deviceState"], Options::default())?;
    let mut storage = Storage::new(configuration.directory.clone());
    let mut last_flush = clock.monotonic()?;
    let mut metrics = Metrics::default();
    while !stop.load(Ordering::Relaxed) {
        let previous = started(&subscriber)?;
        subscriber.update(Duration::from_millis(100))?;
        loop {
            if stop.load(Ordering::Relaxed) {
                return Ok(());
            }
            let packet = match socket.recv_bytes(zmq::DONTWAIT) {
                Ok(packet) => packet,
                Err(zmq::Error::EINTR) => continue,
                Err(zmq::Error::EAGAIN) => break,
                Err(error) => return Err(error.into()),
            };
            let metric = String::from_utf8(packet)?;
            crate::events::report(metrics.ingest(&metric), &metric, |name, field| {
                emit(&mut logger, name, field)
            })?;
        }
        let current = started(&subscriber)?;
        if clock.monotonic()? > last_flush + FLUSH_SECONDS || current != previous {
            let output = metrics.render(
                &tags,
                &Flush {
                    started: current,
                    timestamp_ns: clock.timestamp_ns()?,
                    dongle_id: dongle_id.clone(),
                },
            )?;
            last_flush = clock.monotonic()?;
            if storage.publish(&output)? == Publication::Full {
                logger.emit(
                    log_site!(),
                    Record::text(Level::Error, "stats dir full".into()),
                )?;
            }
        }
    }
    Ok(())
}
fn started(subscriber: &SubMaster) -> Result<bool, Error> {
    use openpilot_messaging::state::Error as StateError;
    match subscriber
        .state
        .topic("deviceState")?
        .event()?
        .which()
        .map_err(capnp::Error::from)?
    {
        openpilot_cereal::log_capnp::event::DeviceState(state) => Ok(state?.get_started()),
        _ => Err(StateError::Configuration("deviceState union expected").into()),
    }
}
pub fn emit_event(logger: &mut Logger, name: &str, field: (&str, &str)) -> Result<(), Error> {
    logger.emit(
        log_site!(),
        Record::event(
            name,
            vec![],
            [(field.0.into(), Value::Text(field.1.into()))]
                .into_iter()
                .collect(),
        )?,
    )?;
    Ok(())
}
#[derive(Debug, PartialEq, Eq)]
pub enum Publication {
    Empty,
    Full,
    Written(PathBuf),
}
pub struct Storage {
    directory: PathBuf,
    boot_uid: String,
    index: u64,
    /// With comma Connect on, Athena owns the upload queue and nothing is deleted.
    pub comma_connect: bool,
}
impl Storage {
    pub fn new(directory: PathBuf) -> Self {
        Self {
            directory,
            boot_uid: uuid::Uuid::new_v4().to_string()[..8].into(),
            index: 0,
            // common/api.py comma_connect_enabled, as openpilot-registration reads it.
            comma_connect: std::env::var("COMMA_CONNECT_ENABLED").is_ok_and(|value| value == "1"),
        }
    }
    pub fn publish(&mut self, output: &[u32]) -> Result<Publication, Error> {
        if output.is_empty() {
            return Ok(Publication::Empty);
        }
        if !self.make_space()? {
            return Ok(Publication::Full);
        }
        let destination = self
            .directory
            .join(format!("{}_{}", self.boot_uid, self.index));
        if destination.exists() {
            return Err(std::io::Error::new(
                std::io::ErrorKind::AlreadyExists,
                "stats file exists",
            )
            .into());
        }
        // NamedTemporaryFile(delete=False): even encoding/write/rename failures leave the
        // temporary file. No fsync is introduced into the source publication contract.
        let temporary = tempfile::Builder::new()
            .prefix("tmp")
            .tempfile_in(&self.directory)?;
        let (mut file, path) = temporary.keep().map_err(|error| error.error)?;
        let text: String = output
            .iter()
            .copied()
            .map(char::from_u32)
            .collect::<Option<_>>()
            .ok_or(Error::Unicode)?;
        file.write_all(text.as_bytes())?;
        drop(file);
        fs::rename(path, &destination)?;
        self.index += 1;
        Ok(Publication::Written(destination))
    }

    fn entries(&self) -> std::io::Result<Vec<fs::DirEntry>> {
        fs::read_dir(&self.directory)?.collect()
    }

    /// carrot-wip statsd.py `_make_stats_space`: nobody uploads the files with comma Connect off,
    /// so the oldest 1 % go, which also spares a scan of all of them on every flush.
    fn make_space(&self) -> std::io::Result<bool> {
        let entries = self.entries()?;
        if entries.len() < FILE_LIMIT {
            return Ok(true);
        }
        if self.comma_connect || self.directory.is_symlink() {
            return Ok(false);
        }
        // Only completed <boot_uid>_<index> files; temporary and unrelated entries stay.
        let mut candidates: Vec<_> = entries
            .iter()
            .filter(|entry| entry.file_name().to_str().is_some_and(completed))
            .filter_map(|entry| {
                // Neither call follows a link.
                let metadata = entry.metadata().ok()?;
                (metadata.is_file() && metadata.nlink() == 1)
                    .then(|| ((metadata.mtime(), metadata.mtime_nsec()), entry.path()))
            })
            .collect();
        candidates.sort();
        let mut removed = 0;
        for (_, path) in candidates {
            if removed >= FILE_LIMIT / 100 {
                break;
            }
            if fs::remove_file(path).is_ok() {
                removed += 1;
            }
        }
        Ok(self.entries()?.len() < FILE_LIMIT)
    }
}

fn completed(name: &str) -> bool {
    name.split_once('_').is_some_and(|(boot, index)| {
        boot.len() == 8
            && boot.bytes().all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f'))
            && !index.is_empty()
            && index.bytes().all(|b| b.is_ascii_digit())
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_full_directory_loses_only_its_oldest_completed_files() {
        let root = tempfile::tempdir().unwrap();
        let file = |name: &str, age: u64| {
            fs::File::create(root.path().join(name))
                .unwrap()
                .set_modified(std::time::SystemTime::now() - Duration::from_secs(age))
                .unwrap();
        };
        // Older than everything, but not completed statistics.
        file("tmpabc", 100_000);
        std::os::unix::fs::symlink("tmpabc", root.path().join("0000000a_1")).unwrap();
        for index in 0..FILE_LIMIT - 2 {
            file(&format!("0123abcd_{index}"), 20_000 - index as u64);
        }
        let mut storage = Storage::new(root.path().into());
        storage.comma_connect = true;
        assert_eq!(storage.publish(&[97]).unwrap(), Publication::Full);
        storage.comma_connect = false;
        assert_eq!(storage.publish(&[]).unwrap(), Publication::Empty);
        assert!(matches!(
            storage.publish(&[97]).unwrap(),
            Publication::Written(_)
        ));
        let left = |name: &str| root.path().join(name).symlink_metadata().is_ok();
        assert!(!left("0123abcd_0") && !left("0123abcd_99") && left("0123abcd_100"));
        assert!(left("tmpabc") && left("0000000a_1"));
        assert_eq!(storage.entries().unwrap().len(), FILE_LIMIT - 99);
    }
}
