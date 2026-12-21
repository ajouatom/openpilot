use crate::{Directory, ReadError};
use rustix::fs::readlinkat;
use rustix::io::Errno;
use std::ffi::OsStr;
use std::os::unix::ffi::OsStrExt;
use std::path::Path;

/// A single Params namespace. Reopen if the prefix is switched to a new directory.
pub struct Params(Directory);

impl Params {
    /// Supply the Params root and OPENPILOT_PREFIX (normally "d").
    /// params.cc creates an absolute link to a sibling .tmp_XXXXXX directory.
    /// Resolve only that one hop ourselves, then open the child without following links.
    pub fn open(root: &Path, prefix: &str) -> Result<Self, ReadError> {
        if prefix.contains('\0') || Path::new(prefix).file_name() != Some(OsStr::new(prefix)) {
            return Err(ReadError::InvalidPath);
        }
        let directory = Directory::open(root)?;
        let namespace = match readlinkat(&directory.0, prefix, Vec::new()) {
            Ok(link) => {
                let target = Path::new(OsStr::from_bytes(link.as_bytes()));
                directory.child(target.strip_prefix(root).unwrap_or(target))?
            }
            Err(Errno::INVAL) => directory.child(Path::new(prefix))?,
            Err(error) => return Err(error.into()),
        };
        Ok(Self(namespace))
    }

    fn value(&self, key: &'static str) -> Result<Vec<u8>, ReadError> {
        self.0.read(key, 32).map_err(|error| match error {
            ReadError::MissingFile => ReadError::MissingKey,
            other => other,
        })
    }

    pub fn is_metric(&self) -> Result<bool, ReadError> {
        match self.value("IsMetric")?.as_slice() {
            b"0" => Ok(false),
            b"1" => Ok(true),
            _ => Err(ReadError::Malformed),
        }
    }

    pub fn show_custom_brightness(&self) -> Result<u8, ReadError> {
        let bytes = self.value("ShowCustomBrightness")?;
        std::str::from_utf8(&bytes)
            .ok()
            .and_then(|text| text.parse::<u8>().ok())
            .filter(|value| *value <= 100)
            .ok_or(ReadError::Malformed)
    }
}
