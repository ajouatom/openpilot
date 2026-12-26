use super::{Params, SettingsWriter, WriteError, storage::version};
use crate::ReadError;
use std::path::Path;

pub const BRIGHTNESS_KEY: &str = "ShowCustomBrightness";

#[derive(Debug, PartialEq, Eq)]
pub struct Brightness {
    pub value: u8,
    pub version: String,
}

impl Params {
    pub fn show_custom_brightness(&self) -> Result<u8, ReadError> {
        Ok(self.brightness()?.value)
    }

    pub fn brightness(&self) -> Result<Brightness, ReadError> {
        let (bytes, meta) = self.value_with_metadata(BRIGHTNESS_KEY, 32)?;
        let value = std::str::from_utf8(&bytes)
            .ok()
            .and_then(|text| text.parse::<u8>().ok())
            .filter(|value| *value <= 100)
            .ok_or(ReadError::Malformed)?;
        let version = version(&meta, &bytes);
        Ok(Brightness { value, version })
    }

    /// Serialize the comparison, replacement and readback with native Params writers.
    pub fn update_brightness(
        root: &Path,
        prefix: &str,
        expected_version: &str,
        value: u8,
    ) -> Result<Brightness, WriteError> {
        if value > 100 {
            return Err(WriteError::Forbidden);
        }
        let writer = SettingsWriter::open(root, prefix)?;
        let params = writer.params();
        if params.brightness()?.version != expected_version {
            return Err(WriteError::Conflict);
        }
        writer.put_setting(BRIGHTNESS_KEY, &value.to_string())?;
        Ok(params.brightness()?)
    }
}
