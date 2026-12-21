use super::{
    LANGUAGE_KEY, MAX_SETTING_INT, MAX_SETTING_TEXT, Params, WriteError,
    brightness::{lock, replace},
    valid_key, valid_setting_text,
};
use crate::Directory;
use std::fs::File;
use std::path::Path;

/// One isolated PC profile application. Hold the native lock across the caller's
/// revision check, each independent replacement and the final snapshot.
pub struct ProfileWriter {
    root: Directory,
    params: Params,
    _lock: File,
}

impl ProfileWriter {
    pub fn open(root: &Path, prefix: &str) -> Result<Self, WriteError> {
        let directory = Directory::open(root)?;
        let lock = lock(&directory)?;
        let params = Params::namespace(&directory, root, prefix)?;
        Ok(Self {
            root: directory,
            params,
            _lock: lock,
        })
    }

    pub fn params(&self) -> &Params {
        &self.params
    }

    /// The caller selects changed, vehicle-visible values from the validated
    /// catalog. An I/O failure can follow a rename, so re-read before retrying.
    pub fn put(
        &self,
        key: &str,
        value: &str,
        can_write: impl Fn() -> bool,
    ) -> Result<(), WriteError> {
        if !valid_key(key)
            || matches!(
                key,
                "NNFF" | "DriverMonitoringEnabled" | "ModelVSignalDecel"
            )
            || !can_write()
        {
            return Err(WriteError::Forbidden);
        }
        let size = value.len() as u64;
        if key == LANGUAGE_KEY {
            if size > MAX_SETTING_TEXT || !valid_setting_text(value) {
                return Err(WriteError::Forbidden);
            }
            self.params.setting_text(key)?;
        } else {
            if size > MAX_SETTING_INT || value.parse::<i64>().is_err() {
                return Err(WriteError::Forbidden);
            }
            self.params.setting_int(key)?;
        }
        if !replace(&self.root, &self.params.0, key, value, can_write)? {
            return Err(WriteError::Forbidden);
        }
        if self.params.value(key, size)? != value.as_bytes() {
            return Err(WriteError::Unavailable);
        }
        Ok(())
    }
}
