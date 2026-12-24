//! Unix storage adapters for explicitly supplied roots.
//! No ambient device paths or initialization on a missing read.
#![cfg(unix)]

#[allow(dead_code, clippy::all)]
mod car_capnp {
    include!(concat!(env!("OUT_DIR"), "/car_capnp.rs"));
}

pub mod dashcam;
pub mod models;
pub mod navigation;
mod params;
pub use params::power;
pub mod sound;
pub use params::{
    BACKUP_EXCLUDED, BACKUP_FIELDS, BackupField, BackupKind, RESEARCH_MODE, VehicleSelection,
};
mod state;
mod system;
pub mod transfer;
pub use system::SystemFiles;
mod web_settings;

pub use params::{
    BRIGHTNESS_KEY, Brightness, MapboxKey, MapboxStatus, Params, SettingsBatch, SettingsWriter,
    VehicleContext, WriteError,
};
pub use params::{Destination, DestinationSnapshot, SshKeys, StockControl, TrainingGuide};
pub use state::{StateFile, StateFiles, lock_exclusive};
pub use web_settings::{UploadKey, UploadUrl, WebSettings};

use rustix::fs::{Mode, OFlags, open, openat};
use rustix::io::Errno;
use std::fs::{File, Metadata};
use std::io::{self, Read};
use std::path::Path;

/// Safe to log. Neither paths nor the contents of failing fields are retained.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReadError {
    MissingFile,
    MissingKey,
    PermissionDenied,
    Malformed,
    InvalidPatch,
    TooLarge,
    InvalidPath,
    Io,
}

impl From<Errno> for ReadError {
    fn from(error: Errno) -> Self {
        match error {
            Errno::LOOP | Errno::NOTDIR => Self::InvalidPath,
            _ => io::Error::from(error).into(),
        }
    }
}

impl From<io::Error> for ReadError {
    fn from(error: io::Error) -> Self {
        match error.kind() {
            io::ErrorKind::NotFound => Self::MissingFile,
            io::ErrorKind::PermissionDenied => Self::PermissionDenied,
            _ => Self::Io,
        }
    }
}

const READ: OFlags = OFlags::RDONLY
    .union(OFlags::CLOEXEC)
    .union(OFlags::NOFOLLOW)
    .union(OFlags::NONBLOCK)
    .union(OFlags::NOCTTY);

// Pin each directory before opening a single child. Only the root is trusted.
struct Directory(File);

impl Directory {
    fn open(root: &Path) -> Result<Self, ReadError> {
        Ok(Self(
            open(root, READ | OFlags::DIRECTORY, Mode::empty())?.into(),
        ))
    }

    fn child(&self, name: &Path) -> Result<Self, ReadError> {
        if name.file_name() != Some(name.as_os_str()) {
            return Err(ReadError::InvalidPath);
        }
        let fd = openat(&self.0, name, READ | OFlags::DIRECTORY, Mode::empty())?;
        Ok(Self(fd.into()))
    }

    fn read(&self, name: &str, limit: u64) -> Result<Vec<u8>, ReadError> {
        self.read_with_metadata(name, limit).map(|(bytes, _)| bytes)
    }

    fn read_with_metadata(&self, name: &str, limit: u64) -> Result<(Vec<u8>, Metadata), ReadError> {
        let (file, metadata) = self.open_regular(name)?;
        let mut bytes = Vec::new();
        file.take(limit + 1).read_to_end(&mut bytes)?;
        if bytes.len() as u64 > limit {
            return Err(ReadError::TooLarge);
        }
        Ok((bytes, metadata))
    }

    fn open_regular(&self, name: &str) -> Result<(File, Metadata), ReadError> {
        if Path::new(name).file_name() != Some(name.as_ref()) {
            return Err(ReadError::InvalidPath);
        }
        let file = File::from(openat(&self.0, name, READ, Mode::empty())?);
        let metadata = file.metadata()?;
        if !metadata.is_file() {
            return Err(ReadError::InvalidPath);
        }
        Ok((file, metadata))
    }
}
