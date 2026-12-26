//! Offroad housekeeping only. Jetlink owns the remote inventory and consumes
//! model IDs under the library lock, including its own retained-alias checks.
use super::{DEFAULT_EXTERNAL, EXTERNAL_FILE, ModelFiles, json, lock_file, valid_id, valid_sha};
use crate::{Directory, Params, ReadError, lock_exclusive, transfer::Staged};
use rustix::fs::{AtFlags, Dir, FileType, Stat, fstat, statat, unlinkat};
use rustix::io::Errno;
use serde::{Deserialize, de::DeserializeOwned};
use std::{collections::BTreeSet, fs::File, io::Write, path::Path, time::Duration};

const QUEUE: &str = "jetson-delete.json";
const LIMIT: u64 = 64 * 1024;
const MAX_ENTRIES: usize = 4096;
const MAX_DEPTH: usize = 16;

fn offroad(params: &Params) -> bool {
    params
        .setting_with_version("IsOffroad")
        .is_ok_and(|(v, _)| v == "1")
        && params
            .setting_with_version("IsOnroad")
            .is_ok_and(|(v, _)| v == "0")
}

fn try_lock(directory: &Directory, name: &str) -> Result<Option<File>, ReadError> {
    let file = lock_file(directory, name)?;
    match lock_exclusive(&file, Duration::ZERO) {
        Ok(()) => Ok(Some(file)),
        Err(Errno::AGAIN) => Ok(None),
        Err(error) => Err(error.into()),
    }
}

fn optional<T: DeserializeOwned>(cache: &Directory, name: &str) -> Result<Option<T>, ReadError> {
    match json(cache, name, LIMIT) {
        Ok(value) => Ok(Some(value)),
        Err(ReadError::MissingFile) => Ok(None),
        Err(error) => Err(error),
    }
}

#[derive(Deserialize)]
struct Selection {
    selected: String,
}

#[derive(Deserialize)]
struct Boot {
    selected: String,
    boot: String,
}

#[derive(Deserialize)]
struct Digest {
    sha256: String,
}

#[derive(Deserialize)]
struct State {
    active: Option<Digest>,
    previous: Option<Digest>,
}

#[derive(Default, Deserialize)]
#[serde(deny_unknown_fields)]
struct Queue {
    models: BTreeSet<String>,
}

impl ModelFiles {
    /// Return the number of retired IDs whose local cache or pending queue
    /// changed. Never block launch, selection or a Jetlink exchange on a tick.
    pub fn reconcile_retired(&self, params: &Params) -> Result<usize, ReadError> {
        if !offroad(params) {
            return Ok(0);
        }
        let cache = match Directory::open(&self.models) {
            Ok(dir) => dir,
            Err(ReadError::MissingFile) => return Ok(0),
            Err(error) => return Err(error),
        };
        let catalog = self.catalog()?;
        if !catalog.values().any(|entry| entry.retired) {
            return Ok(0);
        }
        let Some(_library) = try_lock(&cache, ".library.lock")? else {
            return Ok(0);
        };
        let tmp = Directory::open(&self.root)?.child(Path::new("tmp"))?;
        let Some(_delivery) = try_lock(&tmp, "big_model_update.lock")? else {
            return Ok(0);
        };
        if !offroad(params) {
            return Ok(0);
        }

        // Keep the raw preference even if the UI already falls back to the
        // default. Match cache aliases by the prefix used in payload names.
        let mut protected = BTreeSet::from([DEFAULT_EXTERNAL.to_owned()]);
        if let Some(selection) = optional::<Selection>(&cache, EXTERNAL_FILE)? {
            protected.insert(selection.selected);
        }
        if let Some(boot) = optional::<Boot>(&cache, "boot-selection.json")?
            && boot.boot == self.boot_id()?
        {
            protected.insert(boot.selected);
        }
        let mut prefixes = BTreeSet::new();
        if let Some(state) = optional::<State>(&cache, "state.json")? {
            for digest in [state.active, state.previous].into_iter().flatten() {
                if !valid_sha(&digest.sha256) {
                    return Err(ReadError::Malformed);
                }
                prefixes.insert(digest.sha256[..16].to_owned());
            }
        }
        for (key, entry) in &catalog {
            if !entry.retired || protected.contains(key) {
                prefixes.insert(entry.egpu.sha256[..16].to_owned());
            }
        }
        let mut queue = optional::<Queue>(&cache, QUEUE)?.unwrap_or_default();
        if !queue.models.iter().all(|key| valid_id(key)) {
            return Err(ReadError::Malformed);
        }
        let mut changed = 0;
        let mut budget = MAX_ENTRIES;
        for (key, entry) in catalog {
            let sha = &entry.egpu.sha256;
            if !entry.retired || prefixes.contains(&sha[..16]) {
                continue;
            }
            if !offroad(params) {
                break;
            }
            let name = entry.egpu.cache_filename();
            let plan = Plan::inspect(&cache, &name, sha, &mut budget)?;
            let mut staged = None;
            if queue.models.insert(key) {
                let bytes = serde_json::to_vec(&serde_json::json!({"models":queue.models}))
                    .map_err(|_| ReadError::Malformed)?;
                if bytes.len() > LIMIT as usize {
                    return Err(ReadError::TooLarge);
                }
                let mut file = Staged::new(&cache, QUEUE)?;
                file.file.write_all(&bytes)?;
                file.file.sync_all()?;
                staged = Some(file);
            } else if plan.payloads.is_empty() && plan.compiled.is_none() {
                continue;
            }
            // Directory traversal and sync can span an ignition transition.
            if !offroad(params) {
                break;
            }
            if let Some((parent, tree)) = plan.compiled {
                tree.remove(&parent)?;
            }
            for payload in plan.payloads {
                payload.remove(&cache)?;
            }
            if let Some(file) = staged {
                file.publish(true)?;
            }
            changed += 1;
        }
        Ok(changed)
    }
}

struct Plan {
    payloads: Vec<Target>,
    compiled: Option<(Directory, Target)>,
}

impl Plan {
    fn inspect(
        cache: &Directory,
        name: &str,
        sha: &str,
        budget: &mut usize,
    ) -> Result<Self, ReadError> {
        let mut payloads = Vec::new();
        for file in [name.to_owned(), format!("{name}.part")] {
            if let Some(target) = Target::inspect(cache, &file, 0, budget)? {
                payloads.push(target);
            }
        }
        let compiled = match cache.child(Path::new("precompiled")) {
            Ok(dir) => {
                if fstat(&dir.0)?.st_dev != fstat(&cache.0)?.st_dev {
                    return Err(ReadError::InvalidPath);
                }
                let tree = Target::inspect(&dir, sha, 1, budget)?;
                tree.map(|target| (dir, target))
            }
            Err(ReadError::MissingFile) => None,
            Err(error) => return Err(error),
        };
        Ok(Self { payloads, compiled })
    }
}

// The precompiled archive contains a nested Python runtime. Plan the whole
// tree before unlinking anything, then reopen children relative to pinned
// parents and check identities. No recursive path-based remove_dir_all.
struct Target {
    name: String,
    stat: Stat,
    children: Vec<Target>,
}

impl Target {
    fn inspect(
        dir: &Directory,
        name: &str,
        depth: usize,
        budget: &mut usize,
    ) -> Result<Option<Self>, ReadError> {
        let stat = match statat(&dir.0, name, AtFlags::SYMLINK_NOFOLLOW) {
            Ok(stat) => stat,
            Err(Errno::NOENT) if depth <= 1 => return Ok(None),
            Err(error) => return Err(error.into()),
        };
        *budget = budget.checked_sub(1).ok_or(ReadError::TooLarge)?;
        if depth > MAX_DEPTH {
            return Err(ReadError::TooLarge);
        }
        let mut target = Self {
            name: name.into(),
            stat,
            children: Vec::new(),
        };
        match FileType::from_raw_mode(target.stat.st_mode) {
            FileType::RegularFile if depth != 1 => {}
            FileType::Directory if depth > 0 => {
                let child = target.open(dir)?;
                for entry in Dir::read_from(&child.0)? {
                    let entry = entry?;
                    let name = entry
                        .file_name()
                        .to_str()
                        .map_err(|_| ReadError::InvalidPath)?;
                    if !matches!(name, "." | "..") {
                        let member = Self::inspect(&child, name, depth + 1, budget)?
                            .ok_or(ReadError::MissingFile)?;
                        target.children.push(member);
                    }
                }
            }
            _ => return Err(ReadError::InvalidPath),
        }
        Ok(Some(target))
    }

    fn check(&self, stat: &Stat) -> Result<(), ReadError> {
        if (stat.st_dev, stat.st_ino, stat.st_mode)
            != (self.stat.st_dev, self.stat.st_ino, self.stat.st_mode)
        {
            return Err(ReadError::InvalidPath);
        }
        Ok(())
    }

    fn open(&self, parent: &Directory) -> Result<Directory, ReadError> {
        let child = parent.child(Path::new(&self.name))?;
        self.check(&fstat(&child.0)?)?;
        if self.stat.st_dev != fstat(&parent.0)?.st_dev {
            return Err(ReadError::InvalidPath);
        }
        Ok(child)
    }

    fn remove(&self, parent: &Directory) -> Result<(), ReadError> {
        let mut flags = AtFlags::empty();
        if FileType::from_raw_mode(self.stat.st_mode) == FileType::Directory {
            let dir = self.open(parent)?;
            for member in &self.children {
                member.remove(&dir)?;
            }
            flags = AtFlags::REMOVEDIR;
        }
        self.check(&statat(&parent.0, &self.name, AtFlags::SYMLINK_NOFOLLOW)?)?;
        unlinkat(&parent.0, &self.name, flags)?;
        Ok(())
    }
}

#[cfg(test)]
mod tests;
