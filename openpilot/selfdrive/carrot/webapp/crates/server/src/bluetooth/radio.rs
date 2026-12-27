//! Matches the installed radio unit and its persistent opt-in marker.
//! The directory also holds private bonds and is not readable by the web user.
use super::Failure;
use std::{
    process::{ExitStatus, Stdio},
    time::{Duration, Instant},
};
use tokio::{process::Command, sync::Mutex, time::timeout};

#[derive(Default)]
pub(super) struct Radio {
    // A prompt poll should not spawn sudo for every frame.
    last: Mutex<Option<(Instant, bool)>>,
    #[cfg(test)]
    isolated: bool,
}

async fn run(args: &[&str], seconds: u64) -> Result<ExitStatus, Failure> {
    let mut child = Command::new("sudo")
        .arg("-n")
        .args(args)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .kill_on_drop(true)
        .spawn()
        .map_err(|_| Failure::Unavailable)?;
    timeout(Duration::from_secs(seconds), child.wait())
        .await
        .map_err(|_| Failure::Unavailable)?
        .map_err(|_| Failure::Unavailable)
}

impl Radio {
    #[cfg(test)]
    pub(super) fn isolated() -> Self {
        Self {
            isolated: true,
            ..Self::default()
        }
    }

    pub(super) async fn enabled(&self) -> Result<bool, Failure> {
        #[cfg(test)]
        if self.isolated {
            return Ok(true);
        }
        let mut last = self.last.lock().await;
        if let Some((stamp, value)) = *last
            && stamp.elapsed() < Duration::from_secs(5)
        {
            return Ok(value);
        }
        let enabled = match run(&["test", "-f", "/data/bluetooth/ENABLED"], 3)
            .await?
            .code()
        {
            Some(0) => true,
            Some(1) => false,
            _ => return Err(Failure::Unavailable),
        };
        *last = Some((Instant::now(), enabled));
        Ok(enabled)
    }

    pub(super) async fn set(&self, enabled: bool) -> Result<(), Failure> {
        #[cfg(test)]
        if self.isolated {
            return Err(Failure::Unavailable);
        }
        let mut last = self.last.lock().await;
        *last = None;
        let commands: &[&[&str]] = if enabled {
            &[
                &["mkdir", "-p", "/data/bluetooth"],
                &["touch", "/data/bluetooth/ENABLED"],
                &["systemctl", "start", "carrot-bluetooth-radio"],
            ]
        } else {
            &[
                &["rm", "-f", "/data/bluetooth/ENABLED"],
                &["systemctl", "stop", "carrot-bluetooth-radio"],
                &["systemctl", "stop", "bluetooth"],
            ]
        };
        for command in commands {
            if !run(command, 20).await?.success() {
                return Err(Failure::Unavailable);
            }
        }
        Ok(())
    }
}
