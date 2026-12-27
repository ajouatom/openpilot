//! Screen recordings are flat files. Names come only from pinned directories,
//! and an ID names one version of a file, never a reusable pathname.
use super::{Directory, Page, mp4};
use crate::ReadError;
use rustix::fs::{AtFlags, Dir, FileType, Stat, fstat, statat};
use rustix::io::Errno;
use sha2::{Digest, Sha256};
use std::collections::{HashMap, HashSet};
use std::fs::File;
use std::os::unix::fs::MetadataExt;
use std::path::{Component, Path, PathBuf};
use std::time::SystemTime;

#[cfg(test)]
mod tests;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    Invalid,
    Missing,
    Conflict,
    Unavailable,
}

#[derive(Debug, Clone)]
pub struct Entry {
    pub id: String,
    pub name: String,
    pub modified: u64,
    pub size: u64,
    pub active: bool,
    pub elapsed_ms: Option<u64>,
    pub duration_ms: Option<u64>,
    pub ext: String,
}

/// The UI pipes its frames to this program, which writes the file.
pub(super) const RECORDER: &str = "ffmpeg";

pub(super) type Key = (u64, u64);

pub(super) struct Folder {
    pub(super) dir: Directory,
    pub(super) key: Key,
}

impl Folder {
    pub(super) fn open(path: &Path) -> Result<Self, Error> {
        let start = if path.is_absolute() { "/" } else { "." };
        let mut dir = Directory::open(Path::new(start)).map_err(|_| Error::Unavailable)?;
        for part in path.components() {
            dir = match part {
                Component::Normal(name) => dir.child(Path::new(name)).map_err(|e| match e {
                    ReadError::MissingFile | ReadError::InvalidPath => Error::Missing,
                    _ => Error::Unavailable,
                })?,
                Component::CurDir | Component::RootDir => continue,
                _ => return Err(Error::Invalid),
            };
        }
        Self::pinned(dir)
    }

    pub(super) fn pinned(dir: Directory) -> Result<Self, Error> {
        let meta = dir.0.metadata().map_err(|_| Error::Unavailable)?;
        Ok(Self {
            dir,
            key: (meta.dev(), meta.ino()),
        })
    }

    pub(super) fn id(&self, name: &str, st: &Stat) -> String {
        let digest = Sha256::new()
            .chain_update(self.key.0.to_le_bytes())
            .chain_update(self.key.1.to_le_bytes())
            .chain_update(st.st_dev.to_le_bytes())
            .chain_update(st.st_ino.to_le_bytes())
            .chain_update(st.st_size.to_le_bytes())
            .chain_update(st.st_mtime.to_le_bytes())
            .chain_update(st.st_mtime_nsec.to_le_bytes())
            .chain_update(st.st_ctime.to_le_bytes())
            .chain_update(st.st_ctime_nsec.to_le_bytes())
            .chain_update(name)
            .finalize();
        format!("{digest:x}")[..32].to_owned()
    }

    pub(super) fn stat(&self, name: &str) -> Result<Stat, Error> {
        let st = self.regular(name)?;
        (st.st_size > 0).then_some(st).ok_or(Error::Missing)
    }

    /// An empty file included. Power loss can leave one behind.
    pub(super) fn regular(&self, name: &str) -> Result<Stat, Error> {
        let st = statat(&self.dir.0, name, AtFlags::SYMLINK_NOFOLLOW).map_err(|e| match e {
            Errno::NOENT => Error::Missing,
            _ => Error::Unavailable,
        })?;
        if FileType::from_raw_mode(st.st_mode) != FileType::RegularFile || st.st_nlink != 1 {
            return Err(Error::Missing);
        }
        Ok(st)
    }

    fn checked(&self, entry: &Entry) -> Result<File, Error> {
        // Check the type before open, then validate the actual handle too.
        let st = self.stat(&entry.name)?;
        if self.id(&entry.name, &st) != entry.id {
            return Err(Error::Missing);
        }
        let (file, _) = self
            .dir
            .open_regular(&entry.name)
            .map_err(|_| Error::Missing)?;
        let actual = fstat(&file).map_err(|_| Error::Unavailable)?;
        if actual.st_nlink != 1 || self.id(&entry.name, &actual) != entry.id {
            return Err(Error::Missing);
        }
        Ok(file)
    }
}

pub(super) fn extension(name: &str) -> Option<String> {
    let (stem, suffix) = name.rsplit_once('.')?;
    let ext = suffix.to_ascii_lowercase();
    (!stem.is_empty()
        && !name.contains('\\')
        && !name.chars().any(char::is_control)
        && matches!(ext.as_str(), "mp4" | "mkv" | "avi" | "mov" | "ts" | "hevc"))
    .then_some(ext)
}

struct Location {
    root: usize,
    key: Key,
    entry: Entry,
}

impl Location {
    // FFmpeg may have appended frames since the scan. Match the writer's
    // inode, not its changing size, and never infer a start from mtime.
    fn elapsed_ms(&self, root: &Path) -> Option<u64> {
        let folder = Folder::open(root).ok()?;
        let (_, meta) = folder.dir.open_regular(&self.entry.name).ok()?;
        if meta.nlink() != 1 || (meta.dev(), meta.ino()) != self.key {
            return None;
        }
        let now = SystemTime::now();
        let modified = meta.modified().ok()?;
        let created = meta.created().ok()?;
        if created > modified || now.duration_since(modified).ok()?.as_secs() >= 10 {
            return None;
        }
        let elapsed = now.duration_since(created).ok()?;
        elapsed.as_millis().try_into().ok()
    }
}

pub struct Recordings {
    roots: Vec<PathBuf>,
    index: HashMap<String, Location>,
}

impl Recordings {
    pub fn new(roots: Vec<PathBuf>) -> Self {
        Self {
            roots,
            index: HashMap::new(),
        }
    }

    pub fn device(system: &Path) -> Self {
        Self::new(
            [
                "data/media/0/videos",
                "data/media/0/screenrecord",
                "data/media/0/screen_recordings",
                "data/media/0/screenrecords",
                "data/media/0/ScreenRecords",
                "data/media/0/Movies",
                "sdcard/Movies",
            ]
            .into_iter()
            .map(|dir| system.join(dir))
            .collect(),
        )
    }

    fn refresh(&mut self) -> Result<(), Error> {
        let mut index = HashMap::new();
        let mut seen = HashSet::new();
        for (root, path) in self.roots.iter().enumerate() {
            let folder = match Folder::open(path) {
                Err(Error::Missing) => continue,
                result => result?,
            };
            if !seen.insert(folder.key) {
                continue;
            }
            for item in Dir::read_from(&folder.dir.0).map_err(|_| Error::Unavailable)? {
                let item = item.map_err(|_| Error::Unavailable)?;
                let Ok(name) = item.file_name().to_str() else {
                    continue;
                };
                let Some(ext) = extension(name) else {
                    continue;
                };
                let st = match folder.stat(name) {
                    Err(Error::Missing) => continue,
                    result => result?,
                };
                let entry = Entry {
                    id: folder.id(name, &st),
                    name: name.into(),
                    modified: st.st_mtime.try_into().unwrap_or(0),
                    size: st.st_size as u64,
                    active: false,
                    elapsed_ms: None,
                    duration_ms: None,
                    ext,
                };
                index.insert(
                    entry.id.clone(),
                    Location {
                        root,
                        key: (st.st_dev, st.st_ino),
                        entry,
                    },
                );
            }
        }
        if !index.is_empty() {
            let writers = writers(None)?;
            for location in index.values_mut() {
                location.entry.active = writers.contains(&location.key);
            }
        }
        self.index = index;
        Ok(())
    }

    pub fn list(
        &mut self,
        offset: usize,
        limit: usize,
        descending: bool,
    ) -> Result<Page<Entry>, Error> {
        self.refresh()?;
        let mut rows: Vec<_> = self.index.values().collect();
        rows.sort_unstable_by_key(|row| {
            let e = &row.entry;
            std::cmp::Reverse((e.modified, &e.name, &e.id))
        });
        let mut revision = Sha256::new();
        for row in &rows {
            // A live writer changes size and timestamps between pages. Bind
            // pagination to its position and inode, still bind each action to
            // the exact file version. Replacement or finalization invalidates it.
            if row.entry.active {
                revision.update(b"writing");
                revision.update(row.key.0.to_le_bytes());
                revision.update(row.key.1.to_le_bytes());
                revision.update(row.entry.name.as_bytes());
                revision.update([0]);
            } else {
                revision.update(&row.entry.id);
            }
        }
        let total = rows.len();
        // The revision names the set of files, independently of the requested order.
        if !descending {
            rows.reverse();
        }
        let items = rows
            .into_iter()
            .skip(offset)
            .take(limit)
            .map(|row| {
                let mut entry = row.entry.clone();
                // Only a visible writer is evidence of an ongoing recording. An
                // MP4 without its index is a recording cut short, not a live one.
                if entry.active && entry.ext == "mp4" {
                    entry.elapsed_ms = row.elapsed_ms(&self.roots[row.root]);
                }
                // Treat a change during listing conservatively and keep page offsets stable.
                if !entry.active && matches!(entry.ext.as_str(), "mp4" | "mov") {
                    match Folder::open(&self.roots[row.root])
                        .and_then(|folder| folder.checked(&entry))
                    {
                        Ok(file) => {
                            entry.duration_ms =
                                mp4::inspect(&file).and_then(|info| info.duration_ms);
                        }
                        Err(_) => entry.active = true,
                    }
                }
                entry
            })
            .collect();
        Ok(Page {
            items,
            total,
            revision: format!("{:x}", revision.finalize()),
        })
    }

    fn resolve(&mut self, id: &str) -> Result<(Folder, Entry, File), Error> {
        if id.len() != 32 || !id.bytes().all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f')) {
            return Err(Error::Invalid);
        }
        // Range and thumbnail requests reuse only the lookup, never the handle.
        if !self.index.contains_key(id) {
            self.refresh()?;
        }
        let row = self.index.get(id).ok_or(Error::Missing)?;
        let folder = Folder::open(&self.roots[row.root])?;
        let file = folder.checked(&row.entry)?;
        Ok((folder, row.entry.clone(), file))
    }

    pub fn open(&mut self, id: &str) -> Result<(Entry, File), Error> {
        let (_, entry, file) = self.resolve(id)?;
        Ok((entry, file))
    }

    pub fn remove(&mut self, id: &str) -> Result<(), Error> {
        let (folder, entry, file) = self.resolve(id)?;
        let meta = file.metadata().map_err(|_| Error::Unavailable)?;
        if writers(Some(RECORDER))?.contains(&(meta.dev(), meta.ino())) {
            return Err(Error::Conflict);
        }
        let st = folder.stat(&entry.name)?;
        if folder.id(&entry.name, &st) != id {
            return Err(Error::Conflict);
        }
        discard(&folder, &entry.name, &st)?;
        self.index.remove(id);
        Ok(())
    }
}

// Linux exposes the descriptor's access mode on its /proc symlink. Check
// visible writers once per listing and again on delete, never per range read.
// `owner` is a process whose files must be visible for the answer to count.
#[cfg(target_os = "linux")]
pub(super) fn writers(owner: Option<&str>) -> Result<HashSet<Key>, Error> {
    use std::fs;
    let mut keys = HashSet::new();
    for pid in fs::read_dir("/proc")
        .map_err(|_| Error::Unavailable)?
        .flatten()
    {
        if !pid
            .file_name()
            .as_encoded_bytes()
            .iter()
            .all(u8::is_ascii_digit)
        {
            continue;
        }
        let Ok(fds) = fs::read_dir(pid.path().join("fd")) else {
            if let Some(owner) = owner
                && let Ok(name) = fs::read(pid.path().join("comm"))
                && name.trim_ascii() == owner.as_bytes()
                // An ended process that nobody has collected holds no files.
                && fs::read(pid.path().join("cmdline")).is_ok_and(|args| !args.is_empty())
            {
                return Err(Error::Unavailable);
            }
            continue;
        };
        for fd in fds.flatten() {
            if fd.metadata().is_ok_and(|link| link.mode() & 0o200 != 0)
                && let Ok(file) = fs::metadata(fd.path())
                && file.is_file()
            {
                keys.insert((file.dev(), file.ino()));
            }
        }
    }
    Ok(keys)
}

#[cfg(not(target_os = "linux"))]
pub(super) fn writers(_: Option<&str>) -> Result<HashSet<Key>, Error> {
    Ok(HashSet::new())
}

#[cfg(target_os = "linux")]
pub(super) fn claim(
    folder: &Folder,
    name: &str,
    remove: impl FnOnce(&str) -> Result<(), Error>,
) -> Result<(), Error> {
    use rustix::fs::{RenameFlags, renameat_with};
    let dir = &folder.dir.0;
    let nonce = getrandom::u64().map_err(|_| Error::Unavailable)?;
    let tmp = format!(".carrot-delete-{nonce:016x}");
    // Never unlink the public name after a check. Claim it without overwriting
    // anything, then verify what was actually moved (rename changes ctime).
    renameat_with(dir, name, dir, &tmp, RenameFlags::NOREPLACE).map_err(|_| Error::Conflict)?;
    let result = remove(&tmp);
    if result.is_err() {
        renameat_with(dir, &tmp, dir, name, RenameFlags::NOREPLACE)
            .map_err(|_| Error::Unavailable)?;
    }
    result
}

#[cfg(not(target_os = "linux"))]
pub(super) fn claim(
    _: &Folder,
    _: &str,
    _: impl FnOnce(&str) -> Result<(), Error>,
) -> Result<(), Error> {
    Err(Error::Unavailable)
}

pub(super) fn discard(folder: &Folder, name: &str, expected: &Stat) -> Result<(), Error> {
    claim(folder, name, |tmp| {
        let st = folder.regular(tmp)?;
        if st.st_dev != expected.st_dev
            || st.st_ino != expected.st_ino
            || st.st_size != expected.st_size
            || st.st_mtime != expected.st_mtime
            || st.st_mtime_nsec != expected.st_mtime_nsec
        {
            return Err(Error::Conflict);
        }
        rustix::fs::unlinkat(&folder.dir.0, tmp, AtFlags::empty()).map_err(|_| Error::Unavailable)
    })
}
