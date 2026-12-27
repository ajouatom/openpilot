//! Voluntary steering study. The model side records it; this only reads the pooled result.
use carrot_platform::{Params, RESEARCH_MODE, ReadError};
use carrot_protocol::{
    ErrorCode::{self, Conflict, Forbidden, Unavailable},
    research::SteeringSummary,
};
use std::{path::PathBuf, process::Stdio, time::Duration};
use tokio::{process::Command, time::timeout};

const RUNNER: &str = include_str!("research.py");
const DEADLINE: Duration = Duration::from_secs(20);

pub struct Research {
    python: PathBuf,
    checkout: PathBuf,
}

impl Research {
    pub fn new(python: PathBuf, checkout: PathBuf) -> Self {
        Self { python, checkout }
    }

    /// `None` when nothing has been recorded yet. A refused file gives no result at all.
    pub(crate) async fn export(&self) -> Result<Option<SteeringSummary>, ()> {
        let mut command = Command::new(&self.python);
        command
            .args(["-c", RUNNER])
            // Python puts the working directory first in its import path.
            .current_dir(&self.checkout)
            .stdin(Stdio::null())
            .kill_on_drop(true);
        let output = timeout(DEADLINE, command.output())
            .await
            .map_err(|_| ())?
            .map_err(|_| ())?;
        if !output.status.success() {
            return Err(());
        }
        serde_json::from_slice(&output.stdout).map_err(|_| ())
    }
}

/// Consent as steering_research.py reads it, then a car that is off.
pub(crate) fn permitted(params: &Params) -> Result<(), ErrorCode> {
    let on = |name| match params.setting_with_version(name) {
        Ok((value, _)) => Ok(value == "1"),
        Err(ReadError::MissingKey) => Ok(false),
        Err(_) => Err(Unavailable),
    };
    if !on(RESEARCH_MODE)? || on("DisableLogging")? {
        return Err(Forbidden);
    }
    if !on("IsOffroad")? || on("IsOnroad")? || on("IsEngaged")? {
        return Err(Conflict);
    }
    Ok(())
}
