//! Native capture and metadata providers for the device crash collector.
use super::{
    collector::{Collector, Provider},
    store,
};
use openpilot_logging::{Fields, Value};
use std::{env, io, path::PathBuf, sync::Arc, time::Duration};

pub struct Native {
    pub launcher: PathBuf,
    pub tmux: PathBuf,
}
impl Native {
    pub fn start() -> io::Result<Collector> {
        let data = env::var_os("CARROT_DATA_DIR")
            .map(PathBuf::from)
            .unwrap_or_else(|| "/data/carrot".into());
        Collector::start(
            data.join("process_crashes"),
            openpilot_process_supervision::crash::SOCKET_PATH.into(),
            Arc::new(Self {
                launcher: env::current_exe()?.with_file_name("openpilot-process-child"),
                tmux: "tmux".into(),
            }),
        )
    }
}
impl Provider for Native {
    fn capture(&self, event: &Fields) -> io::Result<String> {
        let mut argv = vec![
            self.tmux.clone().into_os_string(),
            "capture-pane".into(),
            "-p".into(),
            "-J".into(),
            "-S".into(),
            "-1000".into(),
        ];
        if let Some(pane) = store::text(event, "pane").filter(|pane| !pane.is_empty()) {
            argv.extend(["-t".into(), pane.into()]);
        }
        let result = env::current_dir()
            .map_err(openpilot_process_supervision::CaptureError::Io)
            .and_then(|cwd| {
                openpilot_process_supervision::CapturedCommand {
                    launcher: self.launcher.clone(),
                    cwd,
                    argv,
                }
                .capture(Duration::from_secs(3), None)
            });
        let failure = match result {
            Ok(output) if output.status.success() => return Ok(store::tail(&output.stdout)),
            Ok(_) => "CalledProcessError",
            Err(openpilot_process_supervision::CaptureError::Timeout { .. }) => "TimeoutExpired",
            Err(openpilot_process_supervision::CaptureError::Io(error))
            | Err(openpilot_process_supervision::CaptureError::Launch(
                openpilot_process_supervision::Error::Io(error),
            )) => match error.kind() {
                io::ErrorKind::NotFound => "FileNotFoundError",
                io::ErrorKind::PermissionDenied => "PermissionError",
                _ => "OSError",
            },
            Err(_) => "OSError",
        };
        Ok(format!(
            "Tmux capture unavailable: {failure}. Exit metadata retained.\n"
        ))
    }
    fn payload(&self, event: &Fields) -> io::Result<Fields> {
        let params = openpilot_params::Params::for_runtime().map_err(io::Error::other)?;
        let mut payload: Fields = [("tmux_why".into(), Value::Text("process_crash".into()))]
            .into_iter()
            .collect();
        for (field, key) in [
            ("car_name", "CarName"),
            ("git_branch", "GitBranch"),
            ("git_commit", "GitCommit"),
            ("git_commit_date", "GitCommitDate"),
            ("github_id", "GithubUsername"),
            ("git_remote", "GitRemote"),
            ("dongle_id", "DongleId"),
            ("device_serial", "HardwareSerial"),
        ] {
            let value = store::text(event, field)
                .filter(|v| !v.is_empty())
                .map(str::to_owned);
            let value = match value {
                Some(v) => v,
                None => params
                    .get(key)
                    .map_err(io::Error::other)?
                    .map(|v| String::from_utf8_lossy(&v).into_owned())
                    .unwrap_or_default(),
            };
            payload.insert(field.into(), Value::Text(value));
        }
        Ok(payload)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{fs, os::unix::fs::PermissionsExt};
    #[test]
    fn owned_capture_argv_missing_provider_and_timeout_keep_metadata() {
        let root = tempfile::tempdir().unwrap();
        let path = root.path().join("tmux-provider");
        let native = Native {
            launcher: env::var_os("OPENPILOT_CRASH_CAPTURE_LAUNCHER")
                .map(PathBuf::from)
                .unwrap_or_else(|| {
                    env::current_exe()
                        .unwrap()
                        .parent()
                        .unwrap()
                        .parent()
                        .unwrap()
                        .join("openpilot-process-child")
                }),
            tmux: path.clone(),
        };
        let event = store::fields(br#"{"pane":"owned:0.0"}"#).unwrap();
        assert_eq!(
            native.capture(&event).unwrap(),
            "Tmux capture unavailable: FileNotFoundError. Exit metadata retained.\n"
        );
        fs::write(&path, "#!/bin/sh\nprintf '%s\\n' \"$@\"\n").unwrap();
        fs::set_permissions(&path, fs::Permissions::from_mode(0o755)).unwrap();
        assert_eq!(
            native.capture(&event).unwrap(),
            "capture-pane\n-p\n-J\n-S\n-1000\n-t\nowned:0.0\n"
        );
        fs::write(&path, "#!/bin/sh\nexit 7\n").unwrap();
        assert_eq!(
            native.capture(&event).unwrap(),
            "Tmux capture unavailable: CalledProcessError. Exit metadata retained.\n"
        );
        fs::write(&path, "#!/bin/sh\nexec sleep 30\n").unwrap();
        let started = std::time::Instant::now();
        assert_eq!(
            native.capture(&event).unwrap(),
            "Tmux capture unavailable: TimeoutExpired. Exit metadata retained.\n"
        );
        assert!(started.elapsed() < Duration::from_secs(5));
    }
}
