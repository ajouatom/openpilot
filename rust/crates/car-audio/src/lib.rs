//! The engine sound of the virtual gears on the car's speakers: an A2DP source on BlueZ.
//!
//! Sound only. Nothing here sends CAN, and nothing waits for this process: the manager kills it when it is not wanted
//! and selfdrived does not count it among the processes a drive needs.
pub mod a2dp;
pub mod daemon;
#[cfg(test)]
mod fake_bluez;
pub mod sbc;

/// A first word Carrot Web translates, then the detail.
#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error("radio {0}")]
    Radio(String),
    /// Switched off by the user.
    #[error("off")]
    Off,
    #[error("unpaired")]
    Unpaired,
    #[error("silent {0}")]
    Silent(String),
    #[error("refused {0}")]
    Refused(String),
    #[error("format {0}")]
    Format(String),
    #[error("lost")]
    Lost,
    /// The car suspended the stream, for instance for another audio source.
    #[error("paused")]
    Paused,
    /// bluetoothd ended or was started again.
    #[error("gone")]
    Gone,
    #[error("socket {0}")]
    Socket(#[from] std::io::Error),
}

impl From<openpilot_bluetooth::bluez::Error> for Error {
    fn from(error: openpilot_bluetooth::bluez::Error) -> Self {
        use openpilot_bluetooth::bluez::Error as Bluez;
        match error {
            // "('br-connection-page-timeout',)"
            Bluez::Remote { name, body } => {
                let detail = body
                    .split('\'')
                    .nth(1)
                    .filter(|detail| !detail.is_empty())
                    .unwrap_or(&name)
                    .to_owned();
                if detail.contains("timeout") || detail.contains("host-down") {
                    Self::Silent(detail)
                } else {
                    Self::Refused(detail)
                }
            }
            Bluez::Timeout => Self::Silent("D-Bus timeout".into()),
            error => Self::Radio(error.to_string()),
        }
    }
}
