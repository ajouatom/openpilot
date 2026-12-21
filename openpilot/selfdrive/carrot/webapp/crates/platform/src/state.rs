use crate::{Directory, ReadError};
use rustix::fs::{
    AtFlags, FlockOperation, Mode, OFlags, flock, linkat, mkdirat, openat, renameat, unlinkat,
};
use rustix::io::Errno;
use serde::de::{self, Deserializer, MapAccess, Visitor};
use serde_json::value::{RawValue, to_raw_value};
use serde_json::{Map, Value};
use std::cell::OnceCell;
use std::collections::{BTreeMap, HashSet};
use std::fmt;
use std::fs::File;
use std::io::Write;
use std::path::Path;
use std::time::{Duration, Instant};

const MAX_FAVORITES: usize = 200;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StateFile {
    Favorites,
    Baseline,
    History,
    Profiles,
    Git,
}

impl StateFile {
    fn spec(self) -> (&'static str, u64) {
        match self {
            Self::Favorites => ("setting_favorites.json", 64 * 1024),
            Self::Baseline => ("fingerprint_baseline.json", 256 * 1024),
            Self::History => ("param_changes.jsonl", 2 * 1024 * 1024),
            Self::Profiles => ("setting_profiles.json", 2 * 1024 * 1024),
            Self::Git => ("git.json", 512 * 1024),
        }
    }
}

/// Pin the state directory on first use and create it only for a write.
pub struct StateFiles {
    root: Directory,
    state: OnceCell<Directory>,
    writer_locked: bool,
}

/// Allow brief contention, including descriptors held between fork and exec.
/// Closing the last descriptor releases the lock, even if the owner exits.
pub fn lock_exclusive(file: &File, timeout: Duration) -> Result<(), Errno> {
    let start = Instant::now();
    loop {
        match flock(file, FlockOperation::NonBlockingLockExclusive) {
            Err(Errno::AGAIN) if start.elapsed() < timeout => {
                std::thread::sleep(Duration::from_millis(5));
            }
            result => return result,
        }
    }
}

impl StateFiles {
    /// One exclusive read/modify/write session. Drop before waiting on other work.
    pub fn open(root: &Path) -> Result<Self, ReadError> {
        let mut files = Self::read_only(root)?;
        // The first writer may have to sync the new state directory, file and rename.
        lock_exclusive(&files.root.0, Duration::from_secs(2))?;
        files.writer_locked = true;
        Ok(files)
    }

    /// Read individual files without taking a lock or authorizing writes.
    /// Multiple reads can observe different generations of the state.
    pub fn read_only(root: &Path) -> Result<Self, ReadError> {
        Ok(Self {
            root: Directory::open(root)?,
            state: OnceCell::new(),
            writer_locked: false,
        })
    }

    fn directory(&self, for_write: bool) -> Result<&Directory, ReadError> {
        if for_write && !self.writer_locked {
            return Err(ReadError::PermissionDenied);
        }
        if let Some(dir) = self.state.get() {
            return Ok(dir);
        }
        if for_write {
            match mkdirat(&self.root.0, "state", Mode::RWXU) {
                Ok(()) => self.root.0.sync_all()?,
                Err(Errno::EXIST) => {}
                Err(error) => return Err(error.into()),
            }
        }
        let dir = self.root.child(Path::new("state"))?;
        Ok(self.state.get_or_init(|| dir))
    }

    pub fn read(&self, file: StateFile) -> Result<Option<Vec<u8>>, ReadError> {
        let (name, limit) = file.spec();
        self.read_named(name, limit)
    }

    pub(super) fn read_named(&self, name: &str, limit: u64) -> Result<Option<Vec<u8>>, ReadError> {
        match self.directory(false).and_then(|dir| dir.read(name, limit)) {
            Ok(bytes) => Ok(Some(bytes)),
            Err(ReadError::MissingFile) => Ok(None),
            Err(error) => Err(error),
        }
    }

    pub fn write(&self, file: StateFile, bytes: &[u8]) -> Result<(), ReadError> {
        let (name, limit) = file.spec();
        if bytes.len() as u64 > limit {
            return Err(ReadError::TooLarge);
        }
        let replace = match self.directory(true)?.open_regular(name) {
            Ok((_, metadata)) if metadata.len() > limit => return Err(ReadError::TooLarge),
            Ok(_) => true,
            Err(ReadError::MissingFile) => false,
            Err(error) => return Err(error),
        };
        if !self.publish(name, bytes, replace)? {
            return Err(ReadError::Io);
        }
        Ok(())
    }

    /// Preserve legacy auto-update events and unrecognized fields verbatim.
    pub fn record_git_install(&self, timestamp: u64) -> Result<(), ReadError> {
        let mut fields = match self.read(StateFile::Git)? {
            Some(bytes) => decode_object(&bytes)?.1,
            None => Fields::new(),
        };
        fields.insert(
            "git_pull_time".into(),
            to_raw_value(&timestamp).map_err(|_| ReadError::Io)?,
        );
        fields.insert(
            "git_pull_ok".into(),
            to_raw_value(&true).map_err(|_| ReadError::Io)?,
        );
        self.write(
            StateFile::Git,
            &serde_json::to_vec(&fields).map_err(|_| ReadError::Io)?,
        )
    }

    pub fn favorites(&self) -> Result<Vec<String>, ReadError> {
        Ok(self.favorite_fields()?.0)
    }

    fn favorite_fields(&self) -> Result<(Vec<String>, Fields), ReadError> {
        let Some(bytes) = self.read(StateFile::Favorites)? else {
            return Ok((Vec::new(), Fields::new()));
        };
        let (values, fields) = decode_object(&bytes)?;
        let entries = values
            .get("favorites")
            .and_then(Value::as_array)
            .ok_or(ReadError::Malformed)?;
        let mut names = Vec::new();
        let mut seen = HashSet::new();
        for entry in entries {
            let name = entry.as_str().ok_or(ReadError::Malformed)?.trim();
            if !name.is_empty() && seen.insert(name) {
                if names.len() == MAX_FAVORITES {
                    return Err(ReadError::TooLarge);
                }
                names.push(name.to_owned());
            }
        }
        Ok((names, fields))
    }

    /// The caller validates visibility. Keep names from other vehicle catalogs.
    pub fn set_favorite(&self, name: &str, favorite: bool) -> Result<Vec<String>, ReadError> {
        if name.is_empty() || name.trim() != name {
            return Err(ReadError::InvalidPatch);
        }
        let (mut names, mut fields) = self.favorite_fields()?;
        if favorite {
            if !names.iter().any(|n| n == name) {
                if names.len() == MAX_FAVORITES {
                    return Err(ReadError::InvalidPatch);
                }
                names.push(name.to_owned());
            }
        } else {
            names.retain(|n| n != name);
        }
        fields.insert(
            "favorites".into(),
            to_raw_value(&names).map_err(|_| ReadError::Io)?,
        );
        let bytes = serde_json::to_vec(&fields).map_err(|_| ReadError::Io)?;
        self.write(StateFile::Favorites, &bytes)?;
        Ok(names)
    }

    pub(super) fn publish(
        &self,
        name: &str,
        bytes: &[u8],
        replace: bool,
    ) -> Result<bool, ReadError> {
        let dir = self.directory(true)?;
        // A leftover file from a power loss must not block a future process
        // that happens to receive the same PID.
        let nonce = getrandom::u64().map_err(|_| ReadError::Io)?;
        let temp = format!(".{name}.{nonce:016x}.tmp");
        let flags =
            OFlags::WRONLY | OFlags::CLOEXEC | OFlags::CREATE | OFlags::EXCL | OFlags::NOFOLLOW;
        let mut file = File::from(openat(&dir.0, &temp, flags, Mode::RUSR | Mode::WUSR)?);
        let result = (|| -> Result<bool, ReadError> {
            file.write_all(bytes)?;
            file.sync_all()?;
            if replace {
                renameat(&dir.0, &temp, &dir.0, name)?;
                return Ok(true);
            }
            // Hard-link creation is atomic and cannot replace a concurrently
            // created destination, even if the other process ignores our lock.
            match linkat(&dir.0, &temp, &dir.0, name, AtFlags::empty()) {
                Ok(()) => Ok(true),
                Err(Errno::EXIST) => Ok(false),
                Err(error) => Err(error.into()),
            }
        })();
        if !replace || result.is_err() {
            unlinkat(&dir.0, &temp, AtFlags::empty())?;
        }
        dir.0.sync_all()?;
        result
    }
}

// Keep each original JSON value for the next write. Serializing a Value
// instead could round unknown large integers or high-precision decimals.
pub(super) type Fields = BTreeMap<String, Box<RawValue>>;

pub(super) fn decode_object(bytes: &[u8]) -> Result<(Map<String, Value>, Fields), ReadError> {
    let raw = StateFiles::decode_fields(bytes)?;
    let mut values = Map::new();
    for (key, field) in &raw {
        let value = serde_json::from_str(field.get()).map_err(|_| ReadError::Malformed)?;
        values.insert(key.clone(), value);
    }
    Ok((values, raw))
}

impl StateFiles {
    /// Keep unknown fields verbatim and reject ambiguous objects before editing.
    pub fn decode_fields(bytes: &[u8]) -> Result<Fields, ReadError> {
        struct SettingsVisitor;
        impl<'de> Visitor<'de> for SettingsVisitor {
            type Value = Fields;

            fn expecting(&self, formatter: &mut fmt::Formatter) -> fmt::Result {
                formatter.write_str("a JSON object")
            }

            fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<Self::Value, A::Error> {
                let mut raw = Fields::new();
                while let Some((key, field)) = map.next_entry::<String, Box<RawValue>>()? {
                    if raw.insert(key, field).is_some() {
                        return Err(de::Error::custom("duplicate setting"));
                    }
                }
                Ok(raw)
            }
        }

        let mut json = serde_json::Deserializer::from_slice(bytes);
        let settings = (&mut json)
            .deserialize_map(SettingsVisitor)
            .map_err(|_| ReadError::Malformed)?;
        json.end().map_err(|_| ReadError::Malformed)?;
        Ok(settings)
    }
}

#[cfg(test)]
#[test]
fn read_only_skips_writer_lock_and_cannot_create_or_replace_state() {
    use std::fs;

    let root =
        std::env::temp_dir().join(format!("carrot-reader-{:016x}", getrandom::u64().unwrap()));
    fs::create_dir(&root).unwrap();
    let writer = StateFiles::open(&root).unwrap();
    let reader = StateFiles::read_only(&root).unwrap();
    assert_eq!(reader.read(StateFile::History), Ok(None));
    assert_eq!(
        reader.record_git_install(1),
        Err(ReadError::PermissionDenied)
    );
    assert_eq!(fs::read_dir(&root).unwrap().count(), 0);

    writer.set_favorite("A", true).unwrap();
    assert_eq!(reader.favorites().unwrap(), ["A"]);
    assert_eq!(
        reader.set_favorite("B", true),
        Err(ReadError::PermissionDenied)
    );
    assert_eq!(
        reader.publish("new.json", b"{}", false),
        Err(ReadError::PermissionDenied)
    );
    assert_eq!(writer.favorites().unwrap(), ["A"]);
    assert_eq!(fs::read_dir(root.join("state")).unwrap().count(), 1);
    fs::remove_dir_all(root).unwrap();
}
