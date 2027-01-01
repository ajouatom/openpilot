use crate::Error;
use std::{ffi::OsStr, fs, path::Path};
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Auto,
    Usb,
    Android,
    Ios,
}
impl Mode {
    pub fn parse(value: &str) -> Result<Self, Error> {
        match value {
            "auto" => Ok(Self::Auto),
            "usb" => Ok(Self::Usb),
            "android" => Ok(Self::Android),
            "ios" => Ok(Self::Ios),
            _ => Err(Error::Contract(
                "JETLINK_TRANSPORT must be auto, usb, android or ios",
            )),
        }
    }
    pub fn composite(self) -> bool {
        matches!(self, Self::Auto | Self::Ios)
    }
    pub fn read(override_value: Option<&OsStr>, path: &Path) -> Result<Self, Error> {
        if let Some(value) = override_value {
            return Self::parse(
                value
                    .to_str()
                    .ok_or(Error::Contract("transport mode encoding"))?,
            );
        }
        match fs::read_to_string(path) {
            Ok(value) => {
                Self::parse(value.trim_matches(|c: char| {
                    c.is_whitespace() || ('\u{1c}'..='\u{1f}').contains(&c)
                }))
            }
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => Ok(Self::Auto),
            Err(error) => Err(error.into()),
        }
    }
    /// `JETLINK_TRANSPORT`, then the mode file, then the JetlinkTransport
    /// setting (`mobile.transport_mode`). None is its 3: no external compute.
    pub fn configured(
        override_value: Option<&OsStr>,
        path: &Path,
        setting: Option<&[u8]>,
    ) -> Result<Option<Self>, Error> {
        if override_value.is_none() && !path.try_exists()? {
            return Ok(match setting.and_then(|v| std::str::from_utf8(v).ok()) {
                // 1, direct USB, is the plain USB gadget without NCM.
                Some("1") => Some(Self::Usb),
                Some("2") => Some(Self::Ios),
                Some("3") => None,
                _ => Some(Self::Auto),
            });
        }
        Self::read(override_value, path).map(Some)
    }
    pub fn device(setting: Option<&[u8]>) -> Result<Option<Self>, Error> {
        Self::configured(
            std::env::var_os("JETLINK_TRANSPORT").as_deref(),
            Path::new("/data/jetlink-transport"),
            setting,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_setting_counts_only_without_an_override_or_mode_file() {
        let directory = tempfile::tempdir().unwrap();
        let path = directory.path().join("jetlink-transport");
        let read = |value: Option<&str>, setting: Option<&str>| {
            Mode::configured(value.map(OsStr::new), &path, setting.map(str::as_bytes)).unwrap()
        };
        for (setting, mode) in [
            (None, Some(Mode::Auto)),
            (Some("0"), Some(Mode::Auto)),
            (Some("1"), Some(Mode::Usb)),
            (Some("2"), Some(Mode::Ios)),
            (Some("3"), None),
            (Some("9"), Some(Mode::Auto)),
        ] {
            assert_eq!(read(None, setting), mode, "{setting:?}");
        }
        assert_eq!(read(Some("android"), Some("3")), Some(Mode::Android));
        std::fs::write(&path, "usb\n").unwrap();
        assert_eq!(read(None, Some("3")), Some(Mode::Usb));
    }
}
