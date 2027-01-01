//! Offline floor before model delivery: the HEAD commit time or the last time timed could
//! trust, whichever is later; never move a current clock back.
use super::Paths;
use crate::Error;
use std::{
    ffi::OsString,
    io::Read,
    path::Path,
    time::{Duration, SystemTime, UNIX_EPOCH},
};

pub trait Platform {
    fn run(&mut self, argv: Vec<OsString>) -> Result<Vec<u8>, Error>;
    fn now(&mut self) -> Result<f64, Error>;
    fn message(&mut self, text: &str);
    /// The last trusted time timed saved, or 0.
    fn saved_epoch(&mut self) -> i64;
    /// Whether the network set the clock in this boot.
    fn network_synced(&mut self) -> bool;
}
/// Exactly ten digits of a date that can be; anything else is no floor.
fn read_epoch(path: &Path) -> i64 {
    std::fs::File::open(path)
        .ok()
        .and_then(|file| {
            let mut raw = String::new();
            file.take(11).read_to_string(&mut raw).ok()?;
            (raw.len() == 10 && raw.bytes().all(|b| b.is_ascii_digit()))
                .then(|| raw.parse::<i64>().ok())
                .flatten()
        })
        .filter(|epoch| (1_704_067_200..2_051_222_400).contains(epoch))
        .unwrap_or(0)
}
fn utc(epoch: f64) -> Result<String, Error> {
    if !epoch.is_finite() || !(-62135596800.0..253402300800.0).contains(&epoch) {
        return Err(Error::Configuration(
            "clock timestamp is outside supported UTC range".into(),
        ));
    }
    let seconds = epoch.trunc() as i64;
    let fractional = (epoch.fract() * 1_000_000.0).round_ties_even() as i64;
    let micros = seconds * 1_000_000 + fractional;
    let time = chrono::DateTime::from_timestamp_micros(micros)
        .ok_or_else(|| Error::Configuration("invalid UTC timestamp".into()))?;
    Ok(if micros % 1_000_000 == 0 {
        time.format("%Y-%m-%dT%H:%M:%S+00:00").to_string()
    } else {
        time.format("%Y-%m-%dT%H:%M:%S%.6f+00:00").to_string()
    })
}
pub fn ensure(repo: &Path, platform: &mut impl Platform) -> Result<(), Error> {
    let output = platform.run(vec![
        "git".into(),
        "-C".into(),
        repo.into(),
        "show".into(),
        "-s".into(),
        "--format=%ct".into(),
        "HEAD".into(),
    ])?;
    let stamp = std::str::from_utf8(&output)
        .ok()
        .and_then(|v| v.trim().parse::<i64>().ok())
        .filter(|v| *v > 0)
        .ok_or_else(|| Error::Configuration("Invalid HEAD commit timestamp".into()))?;
    let commit = stamp as f64;
    let commit_utc = utc(commit)?;
    let now = platform.now()?;
    platform.message(&format!(
        "[build-time] device={} HEAD={commit_utc}",
        utc(now)?
    ));
    // An offline estimate never overrides this boot's network synchronization.
    let floor_stamp = if platform.network_synced() {
        stamp
    } else {
        stamp.max(platform.saved_epoch())
    };
    let floor = floor_stamp as f64;
    if now >= floor {
        platform.message("[build-time] Clock already meets startup floor; unchanged.");
        return Ok(());
    }
    if platform.now()? >= floor || (floor > commit && platform.network_synced()) {
        platform.message("[build-time] Clock caught up; unchanged.");
        return Ok(());
    }
    let target = floor_stamp
        .checked_add(1)
        .ok_or_else(|| Error::Configuration("commit timestamp overflow".into()))?;
    platform.message(&format!(
        "[build-time] Advancing clock to {} (offline startup floor).",
        utc(target as f64)?
    ));
    platform.run(vec![
        "sudo".into(),
        "-n".into(),
        "date".into(),
        "-u".into(),
        "-s".into(),
        format!("@{target}").into(),
    ])?;
    let after = platform.now()?;
    platform.message(&format!("[build-time] After correction: {}", utc(after)?));
    if after < floor && !platform.network_synced() {
        return Err(Error::Configuration(
            "System clock is still older than the startup floor after correction".into(),
        ));
    }
    Ok(())
}
struct Native<'a>(&'a Paths);
impl Platform for Native<'_> {
    fn run(&mut self, argv: Vec<OsString>) -> Result<Vec<u8>, Error> {
        let output = openpilot_process_supervision::CapturedCommand {
            launcher: self.0.binary("openpilot-process-child"),
            cwd: self.0.repository.clone(),
            argv,
        }
        .capture(Duration::from_secs(10), None)
        .map_err(|e| Error::Configuration(format!("[build-time] {e}")))?;
        if !output.status.success() {
            return Err(Error::Configuration(format!(
                "[build-time] command failed: {}",
                String::from_utf8_lossy(&output.stderr).trim()
            )));
        }
        Ok(output.stdout)
    }
    fn now(&mut self) -> Result<f64, Error> {
        Ok(match SystemTime::now().duration_since(UNIX_EPOCH) {
            Ok(value) => value.as_secs_f64(),
            Err(error) => -error.duration().as_secs_f64(),
        })
    }
    fn message(&mut self, text: &str) {
        println!("{text}");
    }
    fn saved_epoch(&mut self) -> i64 {
        read_epoch(Path::new("/data/carrot/state/last_synced_epoch"))
    }
    fn network_synced(&mut self) -> bool {
        Path::new("/run/systemd/timesync/synchronized").exists()
    }
}
pub(super) fn prepare(paths: &Paths) -> Result<(), Error> {
    if paths.system.join("AGNOS").is_file() {
        ensure(&paths.repository, &mut Native(paths))?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::VecDeque;
    struct Mock {
        stamp: String,
        times: VecDeque<f64>,
        calls: Vec<Vec<OsString>>,
        messages: Vec<String>,
        fail_at: Option<usize>,
        saved: i64,
        network: bool,
    }
    impl Platform for Mock {
        fn run(&mut self, argv: Vec<OsString>) -> Result<Vec<u8>, Error> {
            self.calls.push(argv);
            if self.fail_at == Some(self.calls.len()) {
                return Err(Error::Configuration("owned command failed".into()));
            }
            Ok(self.stamp.as_bytes().to_vec())
        }
        fn now(&mut self) -> Result<f64, Error> {
            Ok(self.times.pop_front().expect("unexpected clock read"))
        }
        fn message(&mut self, text: &str) {
            self.messages.push(text.into());
        }
        fn saved_epoch(&mut self) -> i64 {
            self.saved
        }
        fn network_synced(&mut self) -> bool {
            self.network
        }
    }
    fn mock(stamp: &str, times: &[f64]) -> Mock {
        Mock {
            stamp: stamp.into(),
            times: times.iter().copied().collect(),
            calls: Vec::new(),
            messages: Vec::new(),
            fail_at: None,
            saved: 0,
            network: false,
        }
    }
    #[test]
    fn a_saved_time_raises_the_floor_until_the_network_has_spoken() {
        const COMMIT: f64 = 1791158400.0;
        let mut p = mock("1791158400", &[COMMIT, COMMIT, COMMIT + 101.0]);
        p.saved = 1791158500;
        ensure(Path::new("checkout"), &mut p).unwrap();
        assert_eq!(p.calls[1].last().unwrap(), "@1791158501");
        let mut p = mock("1791158400", &[COMMIT]);
        p.saved = 1791158500;
        p.network = true;
        ensure(Path::new("checkout"), &mut p).unwrap();
        assert_eq!(p.calls.len(), 1);
        let root = tempfile::tempdir().unwrap();
        let path = root.path().join("time");
        assert_eq!(read_epoch(&path), 0);
        for (text, epoch) in [
            ("1791158500", 1791158500),
            ("bad", 0),
            ("0", 0),
            ("9999999999", 0),
            ("1791158400000", 0),
        ] {
            std::fs::write(&path, text).unwrap();
            assert_eq!(read_epoch(&path), epoch, "{text}");
        }
    }

    #[test]
    fn original_floor_catchup_and_failure_scenarios() {
        const COMMIT: f64 = 1791158400.0;
        for now in [COMMIT, COMMIT + 1.0, COMMIT + 86400.0] {
            let mut p = mock("1791158400\n", &[now]);
            ensure(Path::new("checkout"), &mut p).unwrap();
            assert_eq!(p.calls.len(), 1);
            assert_eq!(
                p.calls[0],
                vec![
                    "git",
                    "-C",
                    "checkout",
                    "show",
                    "-s",
                    "--format=%ct",
                    "HEAD"
                ]
                .into_iter()
                .map(OsString::from)
                .collect::<Vec<_>>()
            );
        }
        let mut p = mock(
            "1791158400",
            &[COMMIT - 86400.0, COMMIT - 86400.0, COMMIT + 1.0],
        );
        ensure(Path::new("checkout"), &mut p).unwrap();
        assert_eq!(
            p.calls[1],
            vec!["sudo", "-n", "date", "-u", "-s", "@1791158401"]
                .into_iter()
                .map(OsString::from)
                .collect::<Vec<_>>()
        );
        assert!(p.messages.last().unwrap().contains("After correction:"));
        let mut p = mock("1791158400", &[COMMIT - 100.0, COMMIT + 100.0]);
        ensure(Path::new("checkout"), &mut p).unwrap();
        assert_eq!(p.calls.len(), 1);
        let mut p = mock("1791158400", &[COMMIT - 100.0; 3]);
        assert!(ensure(Path::new("checkout"), &mut p).is_err());
        assert_eq!(p.calls.len(), 2);
        for stamp in ["", "invalid", "-1", "0", "99999999999999999999999"] {
            let mut p = mock(stamp, &[]);
            assert!(ensure(Path::new("checkout"), &mut p).is_err());
            assert_eq!(p.calls.len(), 1);
        }
        for failure in [1, 2] {
            let mut p = mock("1791158400", &[COMMIT - 100.0; 2]);
            p.fail_at = Some(failure);
            assert!(ensure(Path::new("checkout"), &mut p).is_err());
            assert_eq!(p.calls.len(), failure);
        }
    }
}
