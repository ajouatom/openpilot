use crate::{
    common,
    process::args,
    report,
    signals::{UserRequest, Wake},
    updater::Updater,
    Error,
};
use openpilot_logging::{
    log_site,
    record::{Level, Record},
};
use std::{
    fs::{File, OpenOptions},
    time::Duration,
};

#[derive(Debug, Clone, Copy, serde::Serialize)]
pub struct Cycle {
    pub wait_seconds: u64,
    pub warmup: bool,
    pub failed_count: u64,
}
pub struct LoopState {
    pub first_run: bool,
    pub failed_count: u64,
}
impl Default for LoopState {
    fn default() -> Self {
        Self {
            first_run: true,
            failed_count: 0,
        }
    }
}
impl LoopState {
    pub fn cycle(&mut self, updater: &mut Updater<'_>, wake: &Wake) -> Result<Cycle, Error> {
        wake.clear_ready()?;
        let attempt = (|| -> Result<bool, Error> {
            updater.init_overlay()?;
            updater.set_params(false, self.failed_count, None)?;
            if !openpilot_timed::clock::valid(
                updater.context.clock,
                &updater.context.paths.system("/lib/systemd/systemd"),
            )? || self.first_run
            {
                self.first_run = false;
                return Ok(true);
            }
            self.failed_count = self
                .failed_count
                .checked_add(1)
                .ok_or(Error::Contract("update failure counter overflow"))?;
            updater.params.put("UpdaterState", b"checking...")?;
            updater.check_for_update()?;
            let timed_out = match updater.params.date("UpdaterLastFetchTime")? {
                None => true,
                Some(crate::ParamTime::Naive(last)) => {
                    updater.context.now()?.naive_utc() - last > chrono::Duration::days(3)
                }
                Some(crate::ParamTime::Aware(_)) => {
                    return Err(Error::Contract(
                        "can't subtract offset-naive and offset-aware datetimes",
                    ))
                }
            };
            let user_fetch = wake.request()? == UserRequest::Fetch;
            if updater
                .context
                .paths
                .finalized()
                .join(".runtime-update-ready.json")
                .try_exists()?
                && !user_fetch
            {
                report::info(
                    updater.context.logger,
                    "preserving prepared update until an explicit download request",
                )?;
            } else if updater.params.boolean("IsOnroad")? && !user_fetch {
                // The original runs updated only offroad. Here it stays up
                // onroad for requests, but the automatic fetch copies the whole
                // checkout into finalized (GBs) and on a small disk that makes
                // the deleter remove the drive's logs.
                report::info(
                    updater.context.logger,
                    "skipping fetch while onroad; a download request still runs",
                )?;
            } else if !user_fetch
                && updater
                    .context
                    .paths
                    .base
                    .join("rust/.device-built")
                    .is_file()
            {
                // The prepared version, be it the one that runs, is swapped in at
                // the next start without its compiled files: without Wi-Fi that
                // start compiles for a long time. Only when somebody asked.
                report::info(
                    updater.context.logger,
                    "skipping fetch; this comma prepares an update on request",
                )?;
            } else if updater.params.boolean("NetworkMetered")? && !timed_out && !user_fetch {
                report::info(updater.context.logger, "skipping fetch, connection metered")?;
            } else if wake.request()? == UserRequest::Check {
                report::info(updater.context.logger, "skipping fetch, only checking")?;
            } else {
                updater.fetch_update()?;
                updater
                    .params
                    .put_date("UpdaterLastFetchTime", updater.context.now()?)?;
            }
            self.failed_count = 0;
            Ok(false)
        })();
        let wait_seconds = wait_seconds(self.failed_count, &attempt);
        let failure = match attempt {
            Ok(true) => {
                return Ok(Cycle {
                    wait_seconds: 60,
                    warmup: true,
                    failed_count: self.failed_count,
                })
            }
            Ok(false) => None,
            Err(Error::Interrupted) => return Err(Error::Interrupted),
            Err(error) => {
                let text = match &error {
                    Error::Command {
                        command,
                        code,
                        output,
                    } => {
                        report::event(
                            updater.context.logger,
                            "update process failed",
                            serde_json::json!({"cmd":command,"output":output,"returncode":code}),
                        )?;
                        format!("command failed: {}\n{output}", python_arguments(command))
                    }
                    Error::Storage { .. } => {
                        report::info(updater.context.logger, &error.to_string())?;
                        error.to_string()
                    }
                    _ => {
                        report::exception(
                            updater.context.logger,
                            "uncaught updated exception, shouldn't happen",
                            &error,
                        )?;
                        error.to_string()
                    }
                };
                common::unlink_missing_ok(&updater.context.paths.overlay_init())?;
                Some(text)
            }
        };
        let params_result = (|| {
            updater.params.put("UpdaterState", b"idle")?;
            updater.set_params(
                self.failed_count == 0,
                self.failed_count,
                failure.as_deref(),
            )
        })();
        if let Err(error) = params_result {
            if matches!(error, Error::Interrupted) {
                return Err(error);
            }
            report::exception(
                updater.context.logger,
                "uncaught updated exception while setting params, shouldn't happen",
                &error,
            )?;
        }
        wake.clear_request()?;
        Ok(Cycle {
            wait_seconds,
            warmup: false,
            failed_count: self.failed_count,
        })
    }
}
/// Seconds to the next cycle: 5 min after a failure, but retrying that soon
/// would fetch again just to meet the same full disk or fetch time limit.
fn wait_seconds(failed_count: u64, attempt: &Result<bool, Error>) -> u64 {
    let wait_long = matches!(
        attempt,
        Err(Error::Storage { .. }
            | Error::Command {
                code: crate::updater::FETCH_TIMED_OUT,
                ..
            })
    );
    if failed_count > 0 && !wait_long {
        300
    } else {
        5400
    }
}
fn python_arguments(args: &[String]) -> String {
    format!(
        "[{}]",
        args.iter()
            .map(|arg| {
                let quote = if arg.contains('\'') && !arg.contains('"') {
                    '"'
                } else {
                    '\''
                };
                format!(
                    "{quote}{}{quote}",
                    arg.replace('\\', "\\\\")
                        .replace(quote, &format!("\\{quote}"))
                        .replace('\n', "\\n")
                        .replace('\r', "\\r")
                        .replace('\t', "\\t")
                )
            })
            .collect::<Vec<_>>()
            .join(", ")
    )
}
pub fn acquire_lock(updater: &mut Updater<'_>) -> Result<Option<File>, Error> {
    if updater.params.boolean("DisableUpdates")? {
        updater.context.logger.emit(
            log_site!(),
            Record::text(
                Level::Warning,
                "updates are disabled by the DisableUpdates param".into(),
            ),
        )?;
        return Ok(None);
    }
    let lock = OpenOptions::new()
        .create(true)
        .truncate(true)
        .write(true)
        .open(&updater.context.paths.lock)?;
    lock.try_lock()
        .map_err(|_| Error::Contract("couldn't get overlay lock; is another instance running?"))?;
    Ok(Some(lock))
}
pub fn run(updater: &mut Updater<'_>, wake: &Wake, cycles: Option<u64>) -> Result<(), Error> {
    let Some(_lock) = acquire_lock(updater)? else {
        return Ok(());
    };
    updater.context.commands.run(
        &args(&[
            "ionice",
            "-c",
            "2",
            "-n",
            "7",
            "-p",
            &std::process::id().to_string(),
        ]),
        None,
    )?;
    if updater.context.paths.staging.join("old_openpilot").is_dir() {
        report::event(
            updater.context.logger,
            "update installed",
            serde_json::json!({}),
        )?;
    }
    if updater.params.date("InstallDate")?.is_none() {
        updater
            .params
            .put_date("InstallDate", updater.context.now()?)?;
    }
    common::set_consistent_flag(
        updater.context.paths,
        &updater.context.paths.finalized(),
        false,
    )?;
    updater.params.put("UpdaterState", b"idle")?;
    let mut state = LoopState::default();
    let mut count = 0;
    while !wake.stopped() {
        let cycle = match state.cycle(updater, wake) {
            Ok(cycle) => cycle,
            Err(Error::Interrupted) => break,
            Err(error) => return Err(error),
        };
        count += 1;
        if cycles.is_some_and(|limit| count >= limit) {
            break;
        }
        wake.sleep(Duration::from_secs(cycle.wait_seconds))?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::updater::FETCH_TIMED_OUT;

    #[test]
    fn a_fetch_stopped_at_its_limit_waits_the_full_interval() {
        let failed = |code| {
            Err(Error::Command {
                command: Vec::new(),
                code,
                output: String::new(),
            })
        };
        assert_eq!(wait_seconds(1, &failed(FETCH_TIMED_OUT)), 5400);
        assert_eq!(wait_seconds(1, &failed(128)), 300);
        let full = Err(Error::Storage {
            needed_mb: 1,
            available_mb: 0,
            floor_mb: 0,
        });
        assert_eq!(wait_seconds(1, &full), 5400);
        assert_eq!(wait_seconds(0, &Ok(false)), 5400);
    }

    struct Git(Vec<String>);
    impl crate::process::Commands for Git {
        fn run(&mut self, argv: &[String], _: Option<&std::path::Path>) -> Result<String, Error> {
            let line = argv.join(" ");
            let answer = match line.as_str() {
                "git rev-parse --abbrev-ref HEAD" => "main".to_owned(),
                "git rev-parse HEAD" => "a".repeat(40),
                "git show -s --format=%ct HEAD" => "0".to_owned(),
                "git ls-remote --heads" => format!("{}\trefs/heads/main", "b".repeat(40)),
                _ => String::new(),
            };
            self.0.push(line);
            Ok(answer)
        }
    }
    struct NoAgnos;
    impl crate::agnos::Agnos for NoAgnos {
        fn get_target_slot_number(&mut self) -> Result<u32, Error> {
            Err(Error::Contract("no AGNOS here"))
        }
        fn flash_agnos_update(&mut self, _: &std::path::Path, _: u32) -> Result<(), Error> {
            Err(Error::Contract("no AGNOS here"))
        }
    }

    #[test]
    fn a_comma_that_compiles_prepares_an_update_only_on_request() {
        for (device, request, fetched) in [
            (true, UserRequest::None, false),
            (true, UserRequest::Fetch, true),
            (false, UserRequest::None, true),
        ] {
            let root = tempfile::tempdir().unwrap();
            let paths = crate::paths::Paths {
                base: root.path().join("data/openpilot"),
                staging: root.path().join("data/safe_staging"),
                lock: root.path().join("lock"),
                system_root: root.path().into(),
            };
            std::fs::create_dir_all(paths.base.join("rust")).unwrap();
            std::fs::create_dir_all(paths.base.join("openpilot/common")).unwrap();
            let version = paths.base.join("openpilot/common/version.h");
            std::fs::write(version, "#define COMMA_VERSION \"1\"\n").unwrap();
            std::fs::write(paths.base.join("RELEASES.md"), "Version 1\n\n").unwrap();
            for args in [
                &["init", "-q", "-b", "main"][..],
                &["remote", "add", "origin", "https://example.invalid/o"],
                &["add", "."],
                &[
                    "-c",
                    "user.name=t",
                    "-c",
                    "user.email=t@t",
                    "commit",
                    "-qm",
                    "t",
                ],
            ] {
                let mut git = std::process::Command::new("git");
                assert!(git
                    .arg("-C")
                    .arg(&paths.base)
                    .args(args)
                    .status()
                    .unwrap()
                    .success());
            }
            if device {
                std::fs::write(paths.base.join("rust/.device-built"), "a").unwrap();
            }
            let mut commands = Git(Vec::new());
            let mut logger =
                openpilot_logging::producer::Factory::new("inproc://updated-cycle".into())
                    .unwrap()
                    .logger();
            let mut agnos = NoAgnos;
            let mut updater = Updater::new(
                crate::Params::open(root.path()).unwrap(),
                crate::updater::Context {
                    paths: &paths,
                    commands: &mut commands,
                    hardware: &openpilot_hardware_info::Pc,
                    agnos: &mut agnos,
                    clock: &openpilot_timed::clock::SystemClock,
                    logger: &mut logger,
                    is_agnos: false,
                },
            );
            let wake = Wake::default();
            wake.send(request).unwrap();
            let mut state = LoopState {
                first_run: false,
                failed_count: 0,
            };
            let _ = state.cycle(&mut updater, &wake).unwrap();
            let available = updater.params.boolean("UpdaterFetchAvailable").unwrap();
            assert!(available, "the screen offers the download");
            let git = commands.0;
            let did = git.iter().any(|line| line.contains(" git fetch"));
            assert_eq!(did, fetched, "{device} {request:?}: {git:?}");
        }
    }
}
