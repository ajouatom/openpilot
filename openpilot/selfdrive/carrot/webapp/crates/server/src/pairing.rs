//! Pairing with comma Connect, as on the device's own screen.
use carrot_platform::Params;
use carrot_protocol::{
    ErrorCode::{self, Unavailable},
    pairing::DevicePairing,
};
use std::{path::PathBuf, process::Stdio, time::Duration};
use tokio::{process::Command, time::timeout};

const RUNNER: &str = include_str!("pairing.py");
const DEADLINE: Duration = Duration::from_secs(20);
const PREFIX: &str = "https://connect.comma.ai/?pair=";

pub struct Pairing {
    python: PathBuf,
    checkout: PathBuf,
    /// comma Connect is off in this fork unless the owner opts in.
    enabled: bool,
}

impl Pairing {
    pub fn new(python: PathBuf, checkout: PathBuf, enabled: bool) -> Self {
        Self {
            python,
            checkout,
            enabled,
        }
    }

    /// The device's registration, or the answer when there is nothing to pair.
    pub(crate) fn device(&self, params: &Params) -> Result<String, DevicePairing> {
        if !self.enabled {
            return Err(DevicePairing::Disabled);
        }
        if params.setting_int("PrimeType").is_ok_and(|kind| kind >= 0) {
            return Err(DevicePairing::Paired);
        }
        params.registered().ok_or(DevicePairing::Unregistered)
    }

    pub(crate) async fn link(&self, dongle: &str) -> Result<DevicePairing, ErrorCode> {
        let mut command = Command::new(&self.python);
        command
            .args(["-c", RUNNER, dongle])
            // Python puts the working directory first in its import path.
            .current_dir(&self.checkout)
            .stdin(Stdio::null())
            .kill_on_drop(true);
        let output = timeout(DEADLINE, command.output())
            .await
            .map_err(|_| Unavailable)?
            .map_err(|_| Unavailable)?;
        let token = |url: &str| {
            let token = url.strip_prefix(PREFIX)?;
            let plain = |byte: u8| byte.is_ascii_alphanumeric() || b"-_.".contains(&byte);
            (token.split('.').count() == 3 && token.bytes().all(plain)).then_some(())
        };
        String::from_utf8(output.stdout)
            .ok()
            .filter(|url| output.status.success() && token(url).is_some())
            .map(|url| DevicePairing::Ready { url })
            .ok_or(Unavailable)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;

    #[tokio::test]
    async fn the_link_comes_from_the_devices_own_code() {
        let id = getrandom::u64().unwrap();
        let root = std::env::temp_dir().join(format!("carrot-pairing-{id:016x}"));
        let api = root.join("openpilot/common");
        fs::create_dir_all(&api).unwrap();
        let write = |token: &str| {
            let code = format!(
                "print('noise')\nclass Api:\n  def __init__(self, dongle): self.dongle = dongle\n  \
                 def get_token(self, extra): assert extra == {{'pair': True}}; return {token}\n"
            );
            fs::write(api.join("api.py"), code).unwrap();
        };
        write("'head.' + self.dongle + '.sign'");
        let pairing = Pairing::new("python3".into(), root.clone(), true);
        assert_eq!(
            pairing.link("0123abcd").await.unwrap(),
            DevicePairing::Ready {
                url: format!("{PREFIX}head.0123abcd.sign")
            }
        );
        // A device without its key fails in its own code, and a page never gets
        // anything but a token.
        write("None.missing");
        assert!(pairing.link("0123abcd").await.is_err());
        write("'<b>'");
        assert!(pairing.link("0123abcd").await.is_err());
        fs::remove_dir_all(root).unwrap();
    }
}
