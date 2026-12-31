//! What a boot does for the external model before the manager starts: this
//! device's files only, and never longer than `LIMIT`. Whatever needs the
//! network, a lock or the eGPU itself runs behind the driving services: the
//! download in `services::model_update`, the load and its test frames in modeld.
use super::Paths;
use crate::{watchdog::Server, Error};
use std::{
    process::Command,
    sync::atomic::{AtomicBool, Ordering},
    time::{Duration, Instant},
};

/// Hashing an installed 0.8 GB model takes a few seconds.
const LIMIT: Duration = Duration::from_secs(20);

/// The internal model must be able to drive whatever happens here, so no
/// failure or delay is an error of the boot.
pub(super) fn prepare(paths: &Paths, stopped: &AtomicBool) {
    prepare_within(paths, stopped, LIMIT);
}

fn prepare_within(paths: &Paths, stopped: &AtomicBool, limit: Duration) {
    let started = Instant::now();
    // carrot launch: accept the pending external model once per real boot,
    // before delivery, modeld or jetlinkd read the selection.
    for mode in ["--freeze-boot", "--boot"] {
        let over = || started.elapsed() >= limit;
        let run = || -> Result<bool, Error> {
            let mut command = Command::new(paths.binary("openpilot-usbgpu-model"));
            command
                .args([mode, "--root"])
                .arg(&paths.repository)
                .current_dir(&paths.repository);
            let status = Server(command.spawn()?)
                .finish_when(|| stopped.load(Ordering::Relaxed) || over())?;
            Ok(status.success())
        };
        let failure = match run() {
            _ if stopped.load(Ordering::Relaxed) => return,
            Ok(true) => continue,
            Ok(false) if over() => format!("took over {} s", limit.as_secs_f64()),
            Ok(false) => "failed".into(),
            Err(error) => error.to_string(),
        };
        eprintln!("External model {mode}: {failure}. Starting on the internal model.");
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{fs, os::unix::fs::PermissionsExt};

    /// How long the manager waits for a model tool with this body.
    fn boot(tool: &str, limit: f64) -> (f64, String) {
        let root = tempfile::tempdir().unwrap();
        let paths = Paths {
            repository: root.path().into(),
            data: root.path().into(),
            temporary: root.path().into(),
            system: root.path().into(),
        };
        let binary = paths.binary("openpilot-usbgpu-model");
        fs::create_dir_all(binary.parent().unwrap()).unwrap();
        fs::write(
            &binary,
            format!("#!/bin/sh\necho \"$1\" >> calls\n{tool}\n"),
        )
        .unwrap();
        fs::set_permissions(&binary, fs::Permissions::from_mode(0o755)).unwrap();
        // Another updater may hold this for as long as its download takes.
        let lock = fs::File::create(root.path().join("big_model_update.lock")).unwrap();
        lock.lock().unwrap();
        let started = Instant::now();
        prepare_within(
            &paths,
            &AtomicBool::new(false),
            Duration::from_secs_f64(limit),
        );
        let took = started.elapsed().as_secs_f64();
        (took, fs::read_to_string(root.path().join("calls")).unwrap())
    }

    #[test]
    fn no_state_of_the_external_model_holds_the_manager_back() {
        // Neither the network nor another updater's lock is waited for.
        let (took, calls) = boot("exit 0", 20.);
        assert_eq!(calls, "--freeze-boot\n--boot\n");
        assert!(took < 5., "{took}");
        // A tool that fails or hangs, on its lock or on the storage, costs the
        // limit once, not once per step, and is not left behind.
        assert!(boot("exit 1", 20.).0 < 5.);
        let (took, _) = boot("exec sleep 60", 0.5);
        assert!((0.5..3.).contains(&took), "{took}");
        let (took, _) = boot("trap '' TERM; while :; do sleep 0.1; done", 0.5);
        assert!((0.5..8.).contains(&took), "{took}");
    }
}
