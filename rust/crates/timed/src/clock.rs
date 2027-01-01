use crate::Error;
use chrono::{DateTime, Datelike, Local, NaiveDateTime};
use std::{
    path::{Path, PathBuf},
    sync::atomic::{AtomicBool, Ordering},
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};

pub trait Clock {
    fn wall_nanos(&self) -> Result<u64, Error>;
    fn monotonic(&self) -> Result<u64, Error>;
    fn local(&self, epoch: f64) -> Result<NaiveDateTime, Error>;
    fn sleep(&self, duration: Duration, stop: &AtomicBool);
    fn wall_seconds(&self) -> Result<f64, Error> {
        Ok(Duration::from_nanos(self.wall_nanos()?).as_secs_f64())
    }
}
pub struct SystemClock;
impl Clock for SystemClock {
    fn wall_nanos(&self) -> Result<u64, Error> {
        u64::try_from(
            SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .map_err(|_| Error::Contract("wall clock before epoch"))?
                .as_nanos(),
        )
        .map_err(|_| Error::Contract("wall clock overflow"))
    }
    fn monotonic(&self) -> Result<u64, Error> {
        let time = rustix::time::clock_gettime(rustix::time::ClockId::Monotonic);
        let seconds =
            u64::try_from(time.tv_sec).map_err(|_| Error::Contract("negative monotonic clock"))?;
        let nanos =
            u64::try_from(time.tv_nsec).map_err(|_| Error::Contract("negative nanoseconds"))?;
        seconds
            .checked_mul(1_000_000_000)
            .and_then(|v| v.checked_add(nanos))
            .ok_or(Error::Contract("monotonic overflow"))
    }
    fn local(&self, epoch: f64) -> Result<NaiveDateTime, Error> {
        let instant = datetime(epoch)?;
        let local = local_datetime(instant)?;
        // Python's naive fromtimestamp also constructs a local datetime 24 hours
        // earlier while detecting folds. That construction can raise at year 1.
        local_datetime(
            instant
                .checked_sub_signed(chrono::Duration::days(1))
                .ok_or(Error::Contract("datetime fold probe out of range"))?,
        )?;
        Ok(local)
    }
    fn sleep(&self, duration: Duration, stop: &AtomicBool) {
        let deadline = Instant::now() + duration;
        while !stop.load(Ordering::Relaxed) {
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                break;
            }
            std::thread::sleep(remaining.min(Duration::from_millis(20)));
        }
    }
}
fn local_datetime(instant: DateTime<chrono::Utc>) -> Result<NaiveDateTime, Error> {
    let offset = instant.with_timezone(&Local).offset().local_minus_utc();
    let local = instant
        .naive_utc()
        .checked_add_signed(chrono::Duration::seconds(i64::from(offset)))
        .ok_or(Error::Contract("local datetime out of range"))?;
    if (1..=9999).contains(&local.year()) {
        Ok(local)
    } else {
        Err(Error::Contract("local datetime year outside 1..9999"))
    }
}
/// Python datetime.fromtimestamp rounds to the nearest microsecond, ties to even.
pub fn datetime(epoch: f64) -> Result<DateTime<chrono::Utc>, Error> {
    if !epoch.is_finite() {
        return Err(Error::Contract("nonfinite timestamp"));
    }
    let seconds = epoch.floor();
    let seconds: i64 = format!("{seconds:.0}")
        .parse()
        .map_err(|_| Error::Contract("timestamp out of range"))?;
    let micros: i64 = format!("{:.0}", ((epoch - epoch.floor()) * 1e6).round_ties_even())
        .parse()
        .map_err(|_| Error::Contract("microsecond out of range"))?;
    DateTime::from_timestamp(seconds, 0)
        .and_then(|v| v.checked_add_signed(chrono::Duration::microseconds(micros)))
        .ok_or(Error::Contract("timestamp out of range"))
}
pub fn bounds(clock: &dyn Clock, systemd: &Path) -> Result<(NaiveDateTime, NaiveDateTime), Error> {
    let minimum = datetime(1740096000.0)?.naive_utc(); // 2025-02-21, interpreted as a naive local date.
    let maximum = datetime(2051222400.0)?.naive_utc(); // 2035-01-01.
    let minimum = if systemd.exists() {
        let modified = systemd.metadata()?.modified()?;
        let epoch = match modified.duration_since(UNIX_EPOCH) {
            Ok(value) => value.as_secs_f64(),
            Err(error) => -error.duration().as_secs_f64(),
        };
        let local = clock
            .local(epoch)?
            .checked_add_signed(chrono::Duration::days(1))
            .ok_or(Error::Contract("systemd date overflow"))?;
        minimum.max(local)
    } else {
        minimum
    };
    Ok((minimum, maximum))
}
pub fn valid(clock: &dyn Clock, systemd: &Path) -> Result<bool, Error> {
    let (minimum, maximum) = bounds(clock, systemd)?;
    let now = clock.local(clock.wall_seconds()?)?;
    Ok(minimum < now && now < maximum)
}

/// carrot-wip timed.py ClockSync: a plausible calendar date alone does not confirm an offline
/// boot clock. The network or a matching GPS fix must, and a later step takes that back.
pub struct ClockSync {
    /// systemd-timesyncd's marker, gone with every boot.
    pub network: PathBuf,
    /// The floor of the next offline boot, outside Git and the restorable settings.
    pub saved: PathBuf,
    offset: Option<f64>,
    marker: u128,
    next_save: f64,
}
impl Default for ClockSync {
    fn default() -> Self {
        Self::new(
            "/run/systemd/timesync/synchronized".into(),
            "/data/carrot/state/last_synced_epoch".into(),
        )
    }
}
impl ClockSync {
    pub fn new(network: PathBuf, saved: PathBuf) -> Self {
        Self {
            network,
            saved,
            offset: None,
            marker: 0,
            next_save: 0.0,
        }
    }
    /// Whether `wall` is to be trusted `boot` seconds after start.
    pub fn update(&mut self, wall: f64, boot: f64, gps_epoch: Option<f64>) -> bool {
        let marker = self
            .network
            .metadata()
            .and_then(|metadata| metadata.modified())
            .ok()
            .and_then(|time| time.duration_since(UNIX_EPOCH).ok())
            .map_or(0, |time| time.as_nanos());
        // The same marker does not vouch for a new date after an unexplained step.
        let network = marker > 0
            && marker != self.marker
            && (-2.0..=boot + 2.0)
                .contains(&(wall - Duration::from_nanos(marker as u64).as_secs_f64()));
        if marker > 0 {
            self.marker = marker;
        }
        if network || gps_epoch.is_some_and(|gps| (wall - gps).abs() < 10.0) {
            let offset = wall - boot;
            // A corrected clock replaces a wrong saved time at once, not up to 5 minutes later.
            if !self.offset.is_some_and(|old| (offset - old).abs() < 10.0) {
                self.next_save = 0.0;
            }
            self.offset = Some(offset);
        }
        if !self
            .offset
            .is_some_and(|offset| (wall - boot - offset).abs() < 10.0)
        {
            self.offset = None;
            return false;
        }
        if boot >= self.next_save {
            self.next_save = boot + 300.0;
            if let Err(error) = self.remember(wall) {
                eprintln!("timed.failed_saving_epoch: {error}");
            }
        }
        true
    }
    fn remember(&self, wall: f64) -> std::io::Result<()> {
        if let Some(parent) = self.saved.parent() {
            std::fs::create_dir_all(parent)?;
        }
        let temporary = self.saved.with_extension("tmp");
        std::fs::write(&temporary, format!("{}", wall.trunc()))?;
        std::fs::rename(temporary, &self.saved)
    }
}

#[cfg(test)]
mod sync_tests {
    use super::*;

    fn sync(root: &Path) -> ClockSync {
        ClockSync::new(root.join("marker"), root.join("state/time"))
    }
    fn touch(path: &Path, epoch: u64) {
        std::fs::File::create(path)
            .unwrap()
            .set_modified(UNIX_EPOCH + Duration::from_secs(epoch))
            .unwrap();
    }
    const WALL: f64 = 1_760_000_000.0;

    // The two cases of carrot-wip system/tests/test_clock_sync.py.
    #[test]
    fn offline_floor_is_not_a_clock_fix_and_a_step_needs_a_fresh_anchor() {
        let root = tempfile::tempdir().unwrap();
        let mut sync = sync(root.path());
        assert!(!sync.update(WALL + 30.0, 30.0, None));
        touch(&sync.network, 1_760_007_200);
        assert!(sync.update(WALL + 7201.0, 44.0, None));
        assert_eq!(std::fs::read(&sync.saved).unwrap(), b"1760007201");
        assert!(sync.update(WALL + 7211.0, 54.0, None));
        assert!(!sync.update(WALL + 7200.0, 65.0, None));
        std::fs::remove_file(&sync.network).unwrap();
        assert!(!sync.update(WALL + 7201.0, 66.0, None));
        touch(&sync.network, 1_760_007_200);
        assert!(!sync.update(WALL + 7202.0, 67.0, None));
    }

    #[test]
    fn a_wrong_future_time_is_replaced_as_soon_as_the_clock_is_corrected() {
        let root = tempfile::tempdir().unwrap();
        let mut sync = sync(root.path());
        let bad = WALL + 1e8;
        assert!(sync.update(bad, 30.0, Some(bad)));
        assert_eq!(std::fs::read(&sync.saved).unwrap(), b"1860000000");
        // The next fix is right, and the car is switched off right after.
        assert!(sync.update(WALL + 10.0, 40.0, Some(WALL + 10.0)));
        assert_eq!(std::fs::read(&sync.saved).unwrap(), b"1760000010");
        // Bad again; the phone corrects the clock, which the network confirms later.
        assert!(sync.update(bad, 50.0, Some(bad)));
        assert!(!sync.update(WALL + 30.0, 60.0, None));
        touch(&sync.network, 1_760_000_040);
        assert!(sync.update(WALL + 40.0, 70.0, None));
        assert_eq!(std::fs::read(&sync.saved).unwrap(), b"1760000040");
    }

    #[test]
    fn only_a_matching_fix_can_confirm_the_system_clock() {
        let root = tempfile::tempdir().unwrap();
        let mut sync = sync(root.path());
        assert!(!sync.update(WALL, 30.0, Some(WALL + 120.0)));
        assert!(!sync.saved.exists());
        assert!(sync.update(WALL + 120.0, 31.0, Some(WALL + 120.5)));
        assert!(sync.update(WALL + 121.0, 32.0, None));
        assert_eq!(std::fs::read(&sync.saved).unwrap(), b"1760000120");
        assert!(sync.update(WALL + 420.0, 331.0, None));
        assert_eq!(std::fs::read(&sync.saved).unwrap(), b"1760000420");
    }
}
