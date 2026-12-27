//! Exact, single-root deletion plans. Never walk an arbitrary directory tree.
use super::recordings::{self, Error::Conflict, Folder, Key};
use super::{Error, LOGGER, SourceKind, valid_segment};
use rustix::fs::{AtFlags, Dir, Stat, fstat, unlinkat};
use sha2::{Digest, Sha256};
use std::collections::{BTreeMap, HashSet};
use std::path::{Path, PathBuf};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Videos,
    Logs,
}

impl Kind {
    fn writers(self) -> Result<HashSet<Key>, recordings::Error> {
        recordings::writers(Some(match self {
            Self::Videos => recordings::RECORDER,
            Self::Logs => LOGGER,
        }))
    }
}

type Files = BTreeMap<String, String>;

struct Target {
    id: String,
    files: Files,
}

pub struct Plan {
    path: PathBuf,
    root: Folder,
    kind: Kind,
    targets: BTreeMap<String, Target>,
    skipped: u32,
}

fn idle(folder: &Folder, name: &str, writers: &HashSet<Key>) -> Option<Stat> {
    let st = folder.regular(name).ok()?;
    (!writers.contains(&(st.st_dev as _, st.st_ino as _))).then_some(st)
}

fn video(root: &Folder, name: &str, writers: &HashSet<Key>) -> Option<Target> {
    let st = idle(root, name, writers).filter(|st| st.st_size > 0)?;
    let id = root.id(name, &st);
    Some(Target {
        id,
        files: Files::new(),
    })
}

fn segment(root: &Folder, name: &str) -> Option<Folder> {
    Folder::pinned(root.dir.child(Path::new(name)).ok()?).ok()
}

fn recorded(name: &str) -> bool {
    SourceKind::ALL
        .iter()
        .any(|kind| kind.names().contains(&name))
}

// An open file, extra file, symlink, hardlink, subdirectory or unreadable entry
// disqualifies the entire segment, even if the rlog itself looks complete.
// loggerd's own empty locks stay behind when power is cut and go with the rest.
fn members(dir: &Folder, writers: &HashSet<Key>) -> Option<Files> {
    let mut files = Files::new();
    for entry in Dir::read_from(&dir.dir.0).ok()? {
        let entry = entry.ok()?;
        let name = entry.file_name().to_str().ok()?;
        if matches!(name, "." | "..") {
            continue;
        }
        let lock = name.strip_suffix(".lock");
        if !recorded(name) && !lock.is_some_and(|stem| stem == "rlog" || recorded(stem)) {
            return None;
        }
        let st = idle(dir, name, writers)?;
        if lock.is_some() && st.st_size > 0 {
            return None;
        }
        files.insert(name.to_owned(), dir.id(name, &st));
    }
    SourceKind::Rlog
        .names()
        .iter()
        .any(|&name| files.contains_key(name))
        .then_some(files)
}

fn log(root: &Folder, name: &str, writers: &HashSet<Key>) -> Option<Target> {
    let dir = segment(root, name)?;
    let id = root.id(name, &fstat(&dir.dir.0).ok()?);
    let files = members(&dir, writers)?;
    Some(Target { id, files })
}

pub fn preview(root: &Path, kind: Kind) -> Result<Plan, Error> {
    let path = root.to_owned();
    let root = Folder::open(root).map_err(|e| match e {
        recordings::Error::Invalid => Error::Invalid,
        recordings::Error::Missing => Error::Missing,
        _ => Error::Unavailable,
    })?;
    let writers = kind.writers().map_err(|_| Error::Unavailable)?;
    let mut targets = BTreeMap::new();
    let mut skipped = 0;
    for entry in Dir::read_from(&root.dir.0).map_err(|_| Error::Unavailable)? {
        let entry = entry.map_err(|_| Error::Unavailable)?;
        let Ok(name) = entry.file_name().to_str() else {
            continue;
        };
        let target = match kind {
            Kind::Videos => {
                if recordings::extension(name).is_none() {
                    continue;
                }
                video(&root, name, &writers)
            }
            Kind::Logs if valid_segment(name) => log(&root, name, &writers),
            Kind::Logs => continue,
        };
        if let Some(target) = target {
            targets.insert(name.to_owned(), target);
        } else {
            skipped += 1;
        }
    }
    Ok(Plan {
        path,
        root,
        kind,
        targets,
        skipped,
    })
}

impl Plan {
    pub fn revision(&self) -> String {
        let mut hash = Sha256::new();
        hash.update([self.kind as u8]);
        hash.update(self.root.key.0.to_le_bytes());
        hash.update(self.root.key.1.to_le_bytes());
        for (name, target) in &self.targets {
            hash.update([0]);
            hash.update(name);
            hash.update(&target.id);
            for (file, id) in &target.files {
                hash.update([1]);
                hash.update(file);
                hash.update(id);
            }
        }
        format!("{:x}", hash.finalize())
    }

    pub fn count(&self) -> u32 {
        self.targets.len() as u32
    }

    pub fn skipped(&self) -> u32 {
        self.skipped
    }

    /// Count only fully removed targets. A failed segment may be partially
    /// removed after an I/O error. Never expand the plan during execution.
    pub fn apply(self) -> u32 {
        let Ok(writers) = self.kind.writers() else {
            return 0;
        };
        if !Folder::open(&self.path).is_ok_and(|current| current.key == self.root.key) {
            return 0;
        }
        let mut completed = 0;
        for (name, target) in self.targets {
            let result = match self.kind {
                Kind::Videos => remove_file(&self.root, &name, &target.id, &writers),
                Kind::Logs => remove_log(&self.root, &name, &target, &writers),
            };
            if result.is_ok() {
                completed += 1;
            }
        }
        completed
    }
}

fn remove_file(
    dir: &Folder,
    name: &str,
    id: &str,
    writers: &HashSet<Key>,
) -> Result<(), recordings::Error> {
    let st = idle(dir, name, writers).ok_or(Conflict)?;
    if dir.id(name, &st) != id {
        return Err(Conflict);
    }
    recordings::discard(dir, name, &st)
}

fn remove_log(
    root: &Folder,
    name: &str,
    target: &Target,
    writers: &HashSet<Key>,
) -> Result<(), recordings::Error> {
    let dir = segment(root, name).ok_or(Conflict)?;
    let st = fstat(&dir.dir.0).map_err(|_| Conflict)?;
    if root.id(name, &st) != target.id || members(&dir, writers).as_ref() != Some(&target.files) {
        return Err(Conflict);
    }
    // Quarantine the directory before touching any member. Renaming changes
    // directory ctime, so compare its pinned identity and all file versions.
    recordings::claim(root, name, |tmp| {
        if segment(root, tmp).is_none_or(|moved| moved.key != dir.key)
            || members(&dir, writers).as_ref() != Some(&target.files)
        {
            return Err(Conflict);
        }
        for (file, id) in &target.files {
            remove_file(&dir, file, id, writers)?;
        }
        unlinkat(&root.dir.0, tmp, AtFlags::REMOVEDIR).map_err(|_| Conflict)
    })
}

#[cfg(all(test, target_os = "linux"))]
mod tests {
    use super::*;
    use std::fs::{self, File};
    use std::os::unix::fs::symlink;

    fn temp() -> PathBuf {
        let root =
            std::env::temp_dir().join(format!("carrot-cleanup-{:016x}", getrandom::u64().unwrap()));
        fs::create_dir(&root).unwrap();
        root
    }

    #[test]
    fn recordings_keep_writers_unfinished_files_and_replacements() {
        let root = temp();
        let scan = || preview(&root, Kind::Videos).unwrap();
        fs::write(root.join("ok.MP4"), b"\0\0\0\x10moov\0\0\0\x08free").unwrap();
        fs::write(root.join("live.mp4"), b"\0\0\0\0mdatpayload").unwrap();
        let recorder = File::options()
            .append(true)
            .open(root.join("live.mp4"))
            .unwrap();
        fs::write(root.join("old.ts"), b"old").unwrap();
        fs::write(root.join("new"), b"new").unwrap();
        fs::write(root.join("writer.mkv"), b"frames").unwrap();
        symlink("old.ts", root.join("link.ts")).unwrap();
        let plan = scan();
        assert_eq!((plan.count(), plan.skipped()), (3, 2));
        assert_eq!(plan.revision(), scan().revision());
        fs::rename(root.join("new"), root.join("old.ts")).unwrap();
        assert_ne!(plan.revision(), scan().revision());
        let writer = File::options()
            .append(true)
            .open(root.join("writer.mkv"))
            .unwrap();
        assert_eq!(scan().skipped(), 3);
        assert_eq!(plan.apply(), 1);
        drop(writer);
        assert_eq!(fs::read(root.join("old.ts")).unwrap(), b"new");
        // A recording cut short by power loss has no index and no writer.
        drop(recorder);
        // A program that another test starts holds the closed files until its own exec.
        let mut plan = scan();
        for _ in 0..100 {
            if plan.skipped() == 1 {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(50));
            plan = scan();
        }
        assert_eq!((plan.count(), plan.skipped()), (3, 1));
        assert_eq!(plan.apply(), 3);
        fs::remove_file(root.join("link.ts")).unwrap();
        fs::remove_dir(root).unwrap();
    }

    #[test]
    fn segment_requires_complete_unchanged_membership() {
        let root = temp();
        let scan = || preview(&root, Kind::Logs).unwrap();
        let dir = root.join("0000000f--fffffffffe--1");
        fs::create_dir(&dir).unwrap();
        for name in [
            "rlog.zst",
            "qlog.zst",
            "qcamera.ts",
            "fcamera.hevc",
            "ecamera.hevc",
            "dcamera.hevc",
        ] {
            fs::write(dir.join(name), name).unwrap();
        }
        let plan = scan();
        assert_eq!(plan.count(), 1);
        assert_eq!(plan.revision(), scan().revision());
        fs::write(dir.join("qlog.zst"), b"changed").unwrap();
        assert_ne!(plan.revision(), scan().revision());
        assert_eq!(plan.apply(), 0);
        let plan = scan();
        let writer = File::options()
            .append(true)
            .open(dir.join("rlog.zst"))
            .unwrap();
        assert_eq!(plan.apply(), 0);
        drop(writer);
        for name in ["rlog.lock", "private.txt"] {
            let plan = scan();
            fs::write(dir.join(name), b"extra").unwrap();
            assert_eq!((scan().count(), scan().skipped()), (0, 1));
            assert_eq!(plan.apply(), 0);
            fs::remove_file(dir.join(name)).unwrap();
        }
        assert_eq!(fs::read_dir(&dir).unwrap().count(), 6);
        assert_eq!(scan().apply(), 1);
        fs::remove_dir(root).unwrap();
    }

    #[test]
    fn locks_left_by_a_power_cut_do_not_keep_a_segment() {
        let root = temp();
        let scan = || preview(&root, Kind::Logs).unwrap();
        let dir = root.join("0000000f--fffffffffe--1");
        fs::create_dir(&dir).unwrap();
        for name in ["rlog.zst", "qcamera.ts"] {
            fs::write(dir.join(name), name).unwrap();
        }
        // Data that never reached the disk leaves an empty file behind.
        for name in ["rlog.lock", "qcamera.ts.lock", "qlog.zst"] {
            fs::write(dir.join(name), []).unwrap();
        }
        let plan = scan();
        assert_eq!((plan.count(), plan.skipped()), (1, 0));
        let open = |name: &str| File::options().append(true).open(dir.join(name)).unwrap();
        let writer = open("rlog.zst");
        assert_eq!((scan().count(), scan().skipped()), (0, 1));
        assert_eq!(plan.apply(), 0);
        drop(writer);
        assert_eq!(fs::read_dir(&dir).unwrap().count(), 5);
        assert_eq!(scan().apply(), 1);
        fs::remove_dir(root).unwrap();
    }

    #[test]
    fn replaced_root_or_symlinked_parent_cannot_redirect_cleanup() {
        let base = temp();
        let root = base.join("videos");
        fs::create_dir(&root).unwrap();
        fs::write(root.join("clip.ts"), b"old").unwrap();
        let plan = preview(&root, Kind::Videos).unwrap();
        fs::rename(&root, base.join("saved")).unwrap();
        fs::create_dir(&root).unwrap();
        fs::write(root.join("clip.ts"), b"new").unwrap();
        symlink(".", base.join("alias")).unwrap();
        assert!(preview(&base.join("alias/videos"), Kind::Videos).is_err());
        assert_eq!(plan.apply(), 0);
        for dir in ["saved", "videos"] {
            fs::remove_file(base.join(dir).join("clip.ts")).unwrap();
            fs::remove_dir(base.join(dir)).unwrap();
        }
        fs::remove_file(base.join("alias")).unwrap();
        fs::remove_dir(base).unwrap();
    }
}
