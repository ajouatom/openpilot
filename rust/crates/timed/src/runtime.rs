use crate::{
    clock::{self, Clock, ClockSync},
    timezone::{self, Internet, Services},
    wire, Error,
};
use openpilot_messaging::{
    runtime::{PubMaster, SubMaster},
    state::Options,
};
use std::{
    sync::atomic::{AtomicBool, Ordering},
    time::Duration,
};

#[derive(Default)]
pub struct State {
    pub last_timezone_attempt: u64,
}
impl State {
    /// One message, in carrot-wip's order: the clock from the fresh fix, then `publish` with the
    /// accepted GPS second, then the slow time zone lookup.
    pub fn step(
        &mut self,
        gps: wire::Gps,
        host: &mut Host<'_>,
        stop: &AtomicBool,
        publish: impl FnOnce(Option<f64>) -> Result<(), Error>,
    ) -> Result<bool, Error> {
        let usable = gps.usable(host.clock.monotonic()?);
        let mut epoch = None;
        if usable {
            let local = host.clock.local(gps.epoch())?;
            let (minimum, maximum) = clock::bounds(host.clock, &host.services.paths.systemd)?;
            if local >= minimum && local <= maximum {
                // Before anything slow: a second that old would stay, since a clock less than
                // 10 s off is not set again.
                crate::set_time(gps.epoch(), host.clock, &mut host.services)?;
                epoch = Some(gps.epoch());
            }
        }
        publish(epoch)?;
        let priority = timezone::priority(&timezone::current(&mut host.services)?);
        if priority < timezone::priority("wifi") {
            let interval = if priority == 0 {
                30_000_000_000
            } else {
                300_000_000_000
            };
            let now = host.clock.monotonic()?;
            if now.saturating_sub(self.last_timezone_attempt) > interval {
                self.last_timezone_attempt = host.clock.monotonic()?;
                let zone = host
                    .internet
                    .lookup_until_stopped(host.services.paths, stop);
                if stop.load(Ordering::Relaxed) {
                    return Ok(false);
                }
                if let Some(zone) = zone {
                    timezone::apply(&zone, "wifi", &mut host.services)?;
                } else if usable {
                    timezone::apply(
                        &timezone::from_gps(gps.longitude)?,
                        "gps",
                        &mut host.services,
                    )?;
                }
            }
        }
        if epoch.is_none() {
            return Ok(false);
        }
        host.clock.sleep(Duration::from_secs(10), stop);
        Ok(true)
    }
}
pub struct Host<'a> {
    pub clock: &'a dyn Clock,
    pub services: Services<'a>,
    pub internet: &'a Internet,
}
pub fn run(host: &mut Host<'_>, cycles: Option<u64>, stop: &AtomicBool) -> Result<(), Error> {
    timezone::migrate_link(&mut host.services)?;
    let service = if host.services.params.get_bool("UbloxAvailable")? {
        "gpsLocationExternal"
    } else {
        "gpsLocation"
    };
    let mut publisher = PubMaster::for_runtime(&["clocks"])?;
    let mut subscriber = SubMaster::for_runtime(&[service], Options::default())?;
    let mut state = State::default();
    let mut sync = ClockSync::default();
    let mut remaining = cycles;
    while !stop.load(Ordering::Relaxed) {
        subscriber.update(Duration::from_secs(1))?;
        if stop.load(Ordering::Relaxed) {
            break;
        }
        let gps = wire::gps(&subscriber.state, service)?;
        let (clock, systemd) = (host.clock, host.services.paths.systemd.clone());
        state.step(gps, host, stop, |epoch| {
            let monotonic = clock.monotonic()?;
            let plausible = clock::valid(clock, &systemd)?;
            let wall = clock.wall_nanos()?;
            let valid = plausible
                && sync.update(
                    Duration::from_nanos(wall).as_secs_f64(),
                    monotonic as f64 / 1e9,
                    epoch,
                );
            publisher.send("clocks", &wire::clocks(wall, monotonic, valid))?;
            Ok(())
        })?;
        if let Some(count) = &mut remaining {
            *count -= 1;
            if *count == 0 {
                break;
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{cell::Cell, ffi::OsString, os::unix::process::ExitStatusExt, process::ExitStatus};

    /// Each look at the clock is `step` later than the one before.
    struct Ticking {
        now: Cell<u64>,
        step: u64,
    }
    impl Clock for Ticking {
        fn wall_nanos(&self) -> Result<u64, Error> {
            Ok(1_799_999_000_000_000_000)
        }
        fn monotonic(&self) -> Result<u64, Error> {
            Ok(self.now.replace(self.now.get() + self.step))
        }
        fn local(&self, epoch: f64) -> Result<chrono::NaiveDateTime, Error> {
            Ok(clock::datetime(epoch)?.naive_utc())
        }
        fn sleep(&self, _: Duration, _: &AtomicBool) {}
    }
    struct Dates(Vec<OsString>);
    impl crate::Commands for Dates {
        fn run(&mut self, args: &[OsString]) -> Result<ExitStatus, std::io::Error> {
            self.0.extend_from_slice(args);
            Ok(ExitStatus::from_raw(0))
        }
    }

    #[test]
    fn the_clock_is_set_from_a_fresh_fix_before_anything_slow() {
        // Each look at the clock is 1.5 s later: a fix is good for one more look only.
        for (valid, set) in [(true, true), (false, false)] {
            let root = tempfile::tempdir().unwrap();
            let params = openpilot_params::Params::open(root.path(), "d").unwrap();
            // Of the priority below the internet, so that it is asked again.
            params.put("TimezoneSource", b"gps").unwrap();
            let clock = Ticking {
                now: Cell::new(400_000_000_000),
                step: 1_500_000_000,
            };
            let mut commands = Dates(Vec::new());
            let mut logger = openpilot_logging::producer::Factory::new("inproc://timed-old".into())
                .unwrap()
                .logger();
            let paths = timezone::Paths {
                systemd: root.path().join("systemd"),
                localtime: root.path().join("localtime"),
                zoneinfo: root.path().join("zoneinfo"),
            };
            let internet = Internet {
                endpoint: String::new(),
                timeout: Duration::from_millis(1),
            };
            let mut host = Host {
                clock: &clock,
                services: Services {
                    params: &params,
                    logger: &mut logger,
                    commands: &mut commands,
                    paths: &paths,
                },
                internet: &internet,
            };
            let gps = wire::Gps {
                updated: true,
                valid,
                has_fix: true,
                log_mono_time: 400_000_000_000,
                unix_timestamp_millis: 1_800_000_000_600,
                ..Default::default()
            };
            let mut published = None;
            let result = State::default().step(gps, &mut host, &AtomicBool::new(false), |epoch| {
                published = Some((epoch, clock.now.get()));
                Ok(())
            });
            assert_eq!(result.unwrap(), set);
            // Published after one look, before the lookup.
            let epoch = set.then_some(1_800_000_000.6);
            assert_eq!(published, Some((epoch, 401_500_000_000)));
            assert_eq!(
                commands.0.contains(&OsString::from("@1800000000")),
                set,
                "{:?}",
                commands.0
            );
        }
    }
}
