use super::Params;
use crate::{Directory, READ, ReadError};
use rustix::fs::{AtFlags, FlockOperation, Mode, OFlags, flock, openat, renameat, unlinkat};
use std::fs::{File, Metadata};
use std::hash::{DefaultHasher, Hash, Hasher};
use std::io::Write;
use std::os::unix::fs::MetadataExt;
use std::path::Path;

pub const BRIGHTNESS_KEY: &str = "ShowCustomBrightness";

#[derive(Debug, PartialEq, Eq)]
pub struct Brightness {
    pub value: u8,
    pub version: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WriteError {
    Conflict,
    Forbidden,
    Unavailable,
}

impl From<ReadError> for WriteError {
    fn from(_: ReadError) -> Self {
        Self::Unavailable
    }
}

// Native puts replace the inode even for identical bytes. Version only the
// file we actually read. This tag conveys no write authority.
pub(super) fn version(meta: &Metadata, bytes: &[u8]) -> String {
    let mut hash = DefaultHasher::new();
    (
        meta.dev(),
        meta.ino(),
        meta.ctime(),
        meta.ctime_nsec(),
        bytes,
    )
        .hash(&mut hash);
    format!("{:016x}", hash.finish())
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
        can_write: impl Fn() -> bool,
    ) -> Result<Brightness, WriteError> {
        if value > 100 || !can_write() {
            return Err(WriteError::Forbidden);
        }
        let directory = Directory::open(root)?;
        let _lock = lock(&directory)?;
        let params = Self::namespace(&directory, root, prefix)?;
        if params.brightness()?.version != expected_version {
            return Err(WriteError::Conflict);
        }
        if !replace(
            &directory,
            &params.0,
            BRIGHTNESS_KEY,
            &value.to_string(),
            can_write,
        )? {
            return Err(WriteError::Forbidden);
        }
        let saved = params.brightness()?;
        if saved.value != value {
            return Err(WriteError::Unavailable);
        }
        Ok(saved)
    }
}

pub(super) fn lock(root: &Directory) -> Result<File, ReadError> {
    let file = File::from(openat(
        &root.0,
        ".lock",
        READ | OFlags::CREATE,
        Mode::RUSR | Mode::WUSR,
    )?);
    if !file.metadata()?.is_file() {
        return Err(ReadError::InvalidPath);
    }
    flock(&file, FlockOperation::NonBlockingLockExclusive)?;
    Ok(file)
}

pub(super) fn replace(
    root: &Directory,
    namespace: &Directory,
    key: &str,
    value: &str,
    can_write: impl Fn() -> bool,
) -> Result<bool, ReadError> {
    // Keep staging files out of the Params namespace, like params.cc.
    let nonce = getrandom::u64().map_err(|_| ReadError::Io)?;
    let temp = format!(".tmp_value_{nonce:016x}");
    let flags = OFlags::WRONLY | OFlags::CLOEXEC | OFlags::CREATE | OFlags::EXCL | OFlags::NOFOLLOW;
    let mut file = File::from(openat(&root.0, &temp, flags, Mode::RUSR | Mode::WUSR)?);
    let result = (|| -> Result<bool, ReadError> {
        file.write_all(value.as_bytes())?;
        file.sync_all()?;
        if !can_write() {
            return Ok(false);
        }
        renameat(&root.0, &temp, &namespace.0, key)?;
        Ok(true)
    })();
    if result == Ok(true) {
        namespace.0.sync_all()?;
    } else {
        unlinkat(&root.0, &temp, AtFlags::empty())?;
    }
    result
}
