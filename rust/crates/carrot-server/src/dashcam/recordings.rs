use rustix::fs::{self, AtFlags, FileType, Mode, OFlags};
use std::{
    fs::File,
    io,
    os::fd::OwnedFd,
    path::{Component, Path},
};

pub(super) const ROAD_NAMES: &[&str] = &["fcamera.hevc", "fcamera.ts", "fcamera.mp4"];
pub(super) const WIDE_NAMES: &[&str] = &["ecamera.hevc", "ecamera.ts", "ecamera.mp4"];
pub(super) const RLOG_NAMES: &[&str] = &["rlog.zst", "rlog.bz2", "rlog"];
pub(super) const QLOG_NAMES: &[&str] = &["qlog.zst", "qlog.bz2", "qlog"];
pub(super) const QCAMERA_NAMES: &[&str] = &["qcamera.ts", "qcamera.mp4"];

/// Full-resolution driver camera, recorded only with RecordFront. Single download only.
pub(super) const DRIVER_NAMES: &[&str] = &["dcamera.hevc"];

pub(super) fn names(kind: &str) -> &'static [&'static str] {
    match kind {
        "road" => ROAD_NAMES,
        "wide" => WIDE_NAMES,
        "driver" => DRIVER_NAMES,
        "rlog" => RLOG_NAMES,
        "qlog" => QLOG_NAMES,
        "qcamera" => QCAMERA_NAMES,
        _ => &[],
    }
}

pub(super) fn valid_segment(name: &str) -> bool {
    name.rsplit_once("--").is_some_and(|(route, index)| {
        !route.is_empty()
            && route
                .bytes()
                .all(|byte| byte.is_ascii_alphanumeric() || b"_.-".contains(&byte))
            && !index.is_empty()
            && index.bytes().all(|byte| byte.is_ascii_digit())
    })
}

pub(super) struct Folder(OwnedFd);

impl Folder {
    pub(super) fn open(root: &Path, segment: &Path) -> io::Result<Self> {
        if !matches!(segment.components().next(), Some(Component::Normal(name)) if name == segment.as_os_str())
        {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "bad segment name",
            ));
        }
        let flags = OFlags::RDONLY | OFlags::CLOEXEC | OFlags::DIRECTORY;
        let root = fs::open(root, flags, Mode::empty())?;
        let folder = fs::openat(&root, segment, flags | OFlags::NOFOLLOW, Mode::empty())?;
        Ok(Self(folder))
    }

    fn lock_exists(&self, name: &str) -> io::Result<bool> {
        match fs::statat(&self.0, name, AtFlags::SYMLINK_NOFOLLOW) {
            Ok(_) => Ok(true),
            Err(rustix::io::Errno::NOENT) => Ok(false),
            Err(error) => Err(error.into()),
        }
    }

    pub(super) fn segment_locked(&self) -> io::Result<bool> {
        self.lock_exists("rlog.lock")
    }

    fn artifact_locked(&self, name: &str) -> io::Result<bool> {
        let stem = name.split_once('.').map_or(name, |(stem, _)| stem);
        Ok(self.lock_exists(&format!("{name}.lock"))?
            || (name != stem && self.lock_exists(&format!("{stem}.lock"))?))
    }

    pub(super) fn completed(root: &Path, segment: &str) -> io::Result<Self> {
        let folder = Self::open(root, Path::new(segment))?;
        if folder.segment_locked()? {
            return Err(io::Error::new(
                io::ErrorKind::NotFound,
                "recording is locked",
            ));
        }
        Ok(folder)
    }

    fn artifact(&self, name: &str) -> Option<fs::Stat> {
        let stat = fs::statat(&self.0, name, AtFlags::SYMLINK_NOFOLLOW).ok()?;
        (FileType::from_raw_mode(stat.st_mode) == FileType::RegularFile && stat.st_size > 0)
            .then_some(stat)
    }

    pub(super) fn select(&self, kind: &str) -> Option<(&'static str, u64)> {
        names(kind).iter().find_map(|&name| {
            let size = u64::try_from(self.artifact(name)?.st_size).ok()?;
            self.artifact_locked(name)
                .is_ok_and(|locked| !locked)
                .then_some((name, size))
        })
    }

    pub(super) fn source_time(&self) -> Option<(i64, bool)> {
        for &name in [QCAMERA_NAMES, RLOG_NAMES, ROAD_NAMES, WIDE_NAMES]
            .into_iter()
            .flatten()
        {
            if let Some(source) = self.artifact(name).filter(|stat| stat.st_mtime > 0) {
                let complete = self.segment_locked().is_ok_and(|locked| !locked)
                    && self.artifact_locked(name).is_ok_and(|locked| !locked);
                return Some((source.st_mtime, complete));
            }
        }
        None
    }

    pub(super) fn open_file(&self, name: &'static str) -> io::Result<(File, std::fs::Metadata)> {
        let flags = OFlags::RDONLY | OFlags::CLOEXEC | OFlags::NOFOLLOW | OFlags::NONBLOCK;
        let file = File::from(fs::openat(&self.0, name, flags, Mode::empty())?);
        let metadata = file.metadata()?;
        if !metadata.is_file()
            || metadata.len() == 0
            || self.segment_locked()?
            || self.artifact_locked(name)?
        {
            return Err(io::Error::new(
                io::ErrorKind::NotFound,
                "artifact not found",
            ));
        }
        Ok((file, metadata))
    }
}
