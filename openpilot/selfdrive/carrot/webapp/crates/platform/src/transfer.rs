//! Bounded transfers of one file or one framed input stream. Byte progress is
//! not an acknowledgement from the recipient or a durable job result.
use crate::{Directory, ReadError};
use rustix::fs::{AtFlags, Mode, OFlags, linkat, openat, renameat, unlinkat};
use std::fs::{File, Metadata};
use std::io::{self, ErrorKind, Read, Write};
use std::os::unix::fs::MetadataExt;
use std::path::Path;

pub const MAX_TMUX_BYTES: usize = 256 * 1024;
const TMUX_LOG: &str = "tmux.log";

/// Publish the already masked preview in the device media directory.
pub fn save_tmux(root: &Path, content: &[u8]) -> Result<(), TransferError> {
    save_verified(root, TMUX_LOG, content, MAX_TMUX_BYTES as u64)
}

/// Only return a complete, stable local file. A hard link could name unrelated data.
pub fn read_tmux(root: &Path) -> Result<String, TransferError> {
    let log = Transfer::open(root, TMUX_LOG, MAX_TMUX_BYTES as u64)?;
    if log.input.metadata()?.nlink() != 1 {
        return Err(TransferError::Source(ReadError::InvalidPath));
    }
    let mut content = Vec::with_capacity(log.total as usize);
    log.copy_to(&mut content, |_| true)?;
    String::from_utf8(content).map_err(|_| TransferError::Source(ReadError::Malformed))
}

/// Save a settings export within the backup decoder's input limit.
#[cfg(target_os = "linux")]
pub fn save_backup(root: &Path, content: &[u8], limit: u64) -> Result<(), TransferError> {
    save_verified(root, "params_backup.json", content, limit)
}

/// Only replace a regular file. Re-open the final name before acknowledging it.
fn save_verified(root: &Path, name: &str, content: &[u8], limit: u64) -> Result<(), TransferError> {
    let input = Transfer::incoming(content, content.len() as u64, limit)?;
    let directory = Directory::open(root).map_err(TransferError::Source)?;
    let replace = match directory.open_regular(name) {
        Ok(_) => true,
        Err(ReadError::MissingFile) => false,
        Err(error) => return Err(TransferError::Source(error)),
    };
    let mut staged = Staged::new(&directory, name)?;
    input.copy_to(&mut staged.file, |_| true)?;
    staged.file.sync_all()?;
    if !staged.publish(replace)? {
        return Err(TransferError::Changed);
    }
    let mut saved = Vec::with_capacity(content.len());
    Transfer::open(root, name, limit)?.copy_to(&mut saved, |_| true)?;
    if saved != content {
        return Err(TransferError::Changed);
    }
    Ok(())
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TransferError {
    Source(ReadError),
    TooLarge,
    LengthMismatch,
    Changed,
    Cancelled,
    Io(ErrorKind),
}

impl From<io::Error> for TransferError {
    fn from(error: io::Error) -> Self {
        Self::Io(error.kind())
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Progress {
    pub copied: u64,
    pub total: u64,
}

/// Keep preview and final verification on the same set of stat fields.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) struct FileIdentity(pub [u64; 7]);

impl From<&Metadata> for FileIdentity {
    fn from(metadata: &Metadata) -> Self {
        Self([
            metadata.dev(),
            metadata.ino(),
            metadata.len(),
            metadata.mtime() as u64,
            metadata.mtime_nsec() as u64,
            metadata.ctime() as u64,
            metadata.ctime_nsec() as u64,
        ])
    }
}

type DirectoryCheck = Box<dyn Fn(&Directory) -> bool + Send + Sync>;

struct Origin {
    directory: Directory,
    name: String,
    initial: FileIdentity,
    check: Option<DirectoryCheck>,
}

impl Origin {
    fn verify(&self) -> Result<(), TransferError> {
        let (_, now) = self
            .directory
            .open_regular(&self.name)
            .map_err(|_| TransferError::Changed)?;
        if self.initial != FileIdentity::from(&now)
            || self
                .check
                .as_ref()
                .is_some_and(|check| !check(&self.directory))
        {
            return Err(TransferError::Changed);
        }
        Ok(())
    }
}

pub struct Transfer<R> {
    input: R,
    total: u64,
    origin: Option<Origin>,
}

impl Transfer<File> {
    /// Open a single filename under a trusted root. Keep both descriptors
    /// pinned until the final check, including when the path is replaced.
    pub fn open(root: &Path, name: &str, limit: u64) -> Result<Self, TransferError> {
        Self::open_at(
            Directory::open(root).map_err(TransferError::Source)?,
            name,
            limit,
        )
    }

    pub(crate) fn open_at(
        directory: Directory,
        name: &str,
        limit: u64,
    ) -> Result<Self, TransferError> {
        let (file, initial) = directory
            .open_regular(name)
            .map_err(TransferError::Source)?;
        let mut transfer = Self::incoming(file, initial.len(), limit)?;
        transfer.origin = Some(Origin {
            directory,
            name: name.into(),
            initial: FileIdentity::from(&initial),
            check: None,
        });
        Ok(transfer)
    }

    /// Require a previously previewed file and recheck its directory after copying.
    pub(crate) fn open_snapshot(
        directory: Directory,
        name: &str,
        size: u64,
        expected: FileIdentity,
        check: impl Fn(&Directory) -> bool + Send + Sync + 'static,
    ) -> Result<Self, TransferError> {
        let mut transfer = Self::open_at(directory, name, size)?;
        let origin = transfer.origin.as_mut().expect("local file has an origin");
        if expected != origin.initial || !check(&origin.directory) {
            return Err(TransferError::Changed);
        }
        origin.check = Some(Box::new(check));
        Ok(transfer)
    }

    /// A Content-Length consumer may never ask for EOF. Verify before handing
    /// it the last byte. For an empty file, poll once with a nonempty buffer.
    pub fn into_verified_reader(self) -> impl Read + Send + 'static {
        VerifiedReader {
            state: ReadState::Remaining(self.total),
            transfer: self,
        }
    }
}

enum ReadState {
    Remaining(u64),
    Failed,
    Complete,
}

struct VerifiedReader {
    transfer: Transfer<File>,
    state: ReadState,
}

impl Read for VerifiedReader {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        if buf.is_empty() {
            return Ok(0);
        }
        let remaining = match self.state {
            ReadState::Remaining(n) => n,
            ReadState::Failed => return Err(ErrorKind::InvalidData.into()),
            ReadState::Complete => return Ok(0),
        };
        if remaining > 1 {
            let limit = (remaining - 1).min(buf.len() as u64) as usize;
            let n = self.transfer.input.read(&mut buf[..limit])?;
            if n == 0 {
                self.state = ReadState::Failed;
                return Err(ErrorKind::UnexpectedEof.into());
            }
            self.state = ReadState::Remaining(remaining - n as u64);
            return Ok(n);
        }

        // Keep the final byte out of the caller's buffer until both checks pass.
        self.state = ReadState::Failed;
        let mut last = [0; 1];
        if remaining == 1 {
            self.transfer.input.read_exact(&mut last)?;
        }
        loop {
            match self.transfer.input.read(&mut [0; 1]) {
                Err(error) if error.kind() == ErrorKind::Interrupted => continue,
                Err(error) => return Err(error),
                Ok(0) => break,
                Ok(_) => return Err(ErrorKind::InvalidData.into()),
            }
        }
        self.transfer
            .verify(|_| true)
            .map_err(|_| ErrorKind::InvalidData)?;
        self.state = ReadState::Complete;
        if remaining == 1 {
            buf[0] = last[0];
        }
        Ok(remaining as usize)
    }
}

impl<R: Read> Transfer<R> {
    /// The caller supplies one delimited body with its own EOF, not a raw socket.
    pub fn incoming(input: R, total: u64, limit: u64) -> Result<Self, TransferError> {
        if total > limit {
            return Err(TransferError::TooLarge);
        }
        Ok(Self {
            input,
            total,
            origin: None,
        })
    }

    /// The callback can see the same count again while checking for cancellation.
    /// Return false to stop. A sink may have received a
    /// prefix on error, so callers must abandon any incomplete response.
    pub fn copy_to(
        mut self,
        output: &mut impl Write,
        mut proceed: impl FnMut(Progress) -> bool,
    ) -> Result<(), TransferError> {
        self.copy(output, &mut proceed)?;
        output.flush()?;
        self.verify(proceed)
    }

    /// Only create new files. If publication succeeded but directory sync
    /// failed, recheck the destination before retrying or recording success.
    pub fn save_new(
        mut self,
        root: &Path,
        name: &str,
        mut proceed: impl FnMut(Progress) -> bool,
    ) -> Result<(), TransferError> {
        let directory = Directory::open(root).map_err(TransferError::Source)?;
        let mut staged = Staged::new(&directory, name)?;
        self.copy(&mut staged.file, &mut proceed)?;
        staged.file.sync_all()?;
        self.verify(proceed)?;
        if !staged.publish(false)? {
            return Err(TransferError::Io(ErrorKind::AlreadyExists));
        }
        Ok(())
    }

    fn copy(
        &mut self,
        output: &mut impl Write,
        proceed: &mut impl FnMut(Progress) -> bool,
    ) -> Result<(), TransferError> {
        let mut buffer = vec![0; self.total.clamp(1, 64 * 1024) as usize];
        let mut progress = Progress {
            copied: 0,
            total: self.total,
        };
        loop {
            if !proceed(progress) {
                return Err(TransferError::Cancelled);
            }
            // Probe one extra byte at the end without forwarding it.
            let remaining = self.total - progress.copied;
            let size = remaining.clamp(1, buffer.len() as u64) as usize;
            let count = match self.input.read(&mut buffer[..size]) {
                Err(error) if error.kind() == ErrorKind::Interrupted => continue,
                result => result?,
            };
            if count == 0 && remaining == 0 {
                return Ok(());
            }
            if count == 0 || remaining == 0 {
                return Err(TransferError::LengthMismatch);
            }
            output.write_all(&buffer[..count])?;
            progress.copied += count as u64;
        }
    }

    fn verify(&self, mut proceed: impl FnMut(Progress) -> bool) -> Result<(), TransferError> {
        if !proceed(Progress {
            copied: self.total,
            total: self.total,
        }) {
            return Err(TransferError::Cancelled);
        }
        if let Some(origin) = &self.origin {
            origin.verify()?;
        }
        Ok(())
    }
}

/// Only the exclusively created temporary name belongs to this write.
pub(crate) struct Staged<'a> {
    directory: &'a Directory,
    pub(crate) name: &'a str,
    temp: Option<String>,
    sync_cleanup: bool,
    pub(crate) file: File,
}

impl<'a> Staged<'a> {
    pub(crate) fn new(directory: &'a Directory, name: &'a str) -> io::Result<Self> {
        if Path::new(name).file_name() != Some(name.as_ref()) {
            return Err(ErrorKind::InvalidInput.into());
        }
        let nonce = getrandom::u64().map_err(|_| ErrorKind::Other)?;
        let temp = format!(".{name}.{nonce:016x}.tmp");
        let flags =
            OFlags::WRONLY | OFlags::CLOEXEC | OFlags::CREATE | OFlags::EXCL | OFlags::NOFOLLOW;
        let file = openat(&directory.0, &temp, flags, Mode::RUSR | Mode::WUSR)?;
        Ok(Self {
            directory,
            name,
            temp: Some(temp),
            sync_cleanup: true,
            file: file.into(),
        })
    }

    /// Disposable Params staging is outside the namespace. On a stale batch
    /// there is no visible state to commit and no reason to sync each unlink.
    pub(crate) fn for_batch(directory: &'a Directory, name: &'a str) -> io::Result<Self> {
        let mut staged = Self::new(directory, name)?;
        staged.sync_cleanup = false;
        Ok(staged)
    }

    /// Move a synced file to a pinned Params namespace. The batch syncs the
    /// destination once after all independent replacements.
    pub(crate) fn move_to(mut self, destination: &Directory) -> io::Result<()> {
        let temp = self.temp.as_deref().expect("staged file is unpublished");
        renameat(&self.directory.0, temp, &destination.0, self.name)?;
        self.temp = None;
        Ok(())
    }

    /// Call after syncing and validating the staged contents.
    pub(crate) fn publish(mut self, replace: bool) -> io::Result<bool> {
        let dir = &self.directory.0;
        let temp = self.temp.as_deref().expect("staged file is unpublished");
        let created = if replace {
            renameat(dir, temp, dir, self.name)?;
            true
        } else {
            let linked = match linkat(dir, temp, dir, self.name, AtFlags::empty()) {
                Ok(()) => true,
                Err(rustix::io::Errno::EXIST) => false,
                Err(error) => return Err(error.into()),
            };
            unlinkat(dir, temp, AtFlags::empty())?;
            linked
        };
        self.temp = None;
        dir.sync_all()?;
        Ok(created)
    }
}

impl Drop for Staged<'_> {
    fn drop(&mut self) {
        if let Some(temp) = &self.temp
            && unlinkat(&self.directory.0, temp, AtFlags::empty()).is_ok()
            && self.sync_cleanup
        {
            let _ = self.directory.0.sync_all();
        }
    }
}

#[cfg(all(test, target_os = "linux"))]
#[test]
fn backup_replaces_only_regular_files_within_limit() {
    use std::{fs, os::unix::fs::symlink};

    let name = format!("carrot-backup-{:016x}", getrandom::u64().unwrap());
    let root = std::env::temp_dir().join(name);
    fs::create_dir(&root).unwrap();
    let target = root.join("params_backup.json");
    let old = root.join("old");
    save_backup(&root, b"{}", 2).unwrap();
    fs::hard_link(&target, &old).unwrap();
    let data = br#"{"value":"1"}"#;
    let limit = data.len() as u64;
    save_backup(&root, data, limit).unwrap();
    assert_eq!(fs::read(&old).unwrap(), b"{}");
    assert_eq!(fs::read(&target).unwrap(), data);
    assert_eq!(save_backup(&root, b"{}", 1), Err(TransferError::TooLarge));
    assert_eq!(fs::read(&target).unwrap(), data);
    fs::remove_file(&target).unwrap();
    symlink(&old, &target).unwrap();
    assert!(save_backup(&root, data, limit).is_err());
    assert!(target.is_symlink());
    assert_eq!(fs::read(&old).unwrap(), b"{}");
    fs::remove_dir_all(root).unwrap();
}
