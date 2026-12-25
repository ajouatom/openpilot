use crate::{Directory, READ, ReadError, lock_exclusive};
use rustix::fs::{AtFlags, Mode, OFlags, openat, renameat, unlinkat};
use std::fs::{File, Metadata};
use std::hash::{DefaultHasher, Hash, Hasher};
use std::io::Write;
use std::os::unix::fs::MetadataExt;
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
    // Native puts and short-lived inherited descriptors can briefly hold .lock.
    // Only wait for acquisition; callers still revalidate after acquiring it.
    lock_exclusive(&file, std::time::Duration::from_millis(500))?;
    Ok(file)
}

pub(super) fn replace(
    root: &Directory,
    namespace: &Directory,
    key: &str,
    value: &str,
) -> Result<(), ReadError> {
    publish(root, namespace, key, value, true)?;
    namespace.0.sync_all()?;
    Ok(())
}

/// Visible to everybody at once. Without `lasting` it does not wait for the disk,
/// which can take seconds while the device records.
pub(super) fn publish(
    root: &Directory,
    namespace: &Directory,
    key: &str,
    value: &str,
    lasting: bool,
) -> Result<(), ReadError> {
    // Keep staging files out of the Params namespace, like params.cc.
    let nonce = getrandom::u64().map_err(|_| ReadError::Io)?;
    let temp = format!(".tmp_value_{nonce:016x}");
    let flags = OFlags::WRONLY | OFlags::CLOEXEC | OFlags::CREATE | OFlags::EXCL | OFlags::NOFOLLOW;
    let mut file = File::from(openat(&root.0, &temp, flags, Mode::RUSR | Mode::WUSR)?);
    let result = (|| -> Result<(), ReadError> {
        file.write_all(value.as_bytes())?;
        if lasting {
            file.sync_all()?;
        }
        renameat(&root.0, &temp, &namespace.0, key)?;
        Ok(())
    })();
    if result.is_err() {
        unlinkat(&root.0, &temp, AtFlags::empty())?;
    }
    result
}
