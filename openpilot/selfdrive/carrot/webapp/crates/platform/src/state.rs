use crate::transfer::Staged;
use crate::{Directory, ReadError};
use rustix::fs::{AtFlags, FlockOperation, Mode, flock, linkat, mkdirat};
use rustix::io::Errno;
use serde::de::{self, Deserializer, MapAccess, Visitor};
use serde_json::value::{RawValue, to_raw_value};
use serde_json::{Map, Value};
use std::cell::OnceCell;
use std::collections::{BTreeMap, HashSet};
use std::fmt;
use std::fs::File;
use std::io::Write;
use std::os::unix::fs::MetadataExt;
use std::path::Path;
use std::time::{Duration, Instant};

mod units;

const MAX_FAVORITES: usize = 200;
// A log above its own limit is damaged too, but its entries can still be read.
const DAMAGED_LIMIT: u64 = 8 * 1024 * 1024;
const MAX_DAMAGED: usize = 50;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StateFile {
    Favorites,
    UnitIndices,
    Baseline,
    History,
    Profiles,
    BeforeRestore,
    Intro,
    Git,
    DashcamRead,
    PopularBoot,
    AssistantSettingsGrants,
    AssistantDriveGrants,
    AssistantToolsGrants,
}

impl StateFile {
    fn spec(self) -> (&'static str, u64) {
        match self {
            Self::Favorites => ("setting_favorites.json", 64 * 1024),
            Self::UnitIndices => ("setting_unit_index.json", 64 * 1024),
            Self::Baseline => ("fingerprint_baseline.json", 256 * 1024),
            Self::History => ("param_changes.jsonl", 2 * 1024 * 1024),
            Self::Profiles => ("setting_profiles.json", 2 * 1024 * 1024),
            Self::BeforeRestore => ("params_before_restore.json", 256 * 1024),
            Self::Intro => ("intro.json", 64 * 1024),
            Self::Git => ("git.json", 512 * 1024),
            Self::DashcamRead => ("dashcam_read_state.json", 4096),
            Self::PopularBoot => ("popular-boot", 32),
            Self::AssistantSettingsGrants => ("assistant_grants.json", 64 * 1024),
            Self::AssistantDriveGrants => ("assistant_drive_grants.json", 64 * 1024),
            Self::AssistantToolsGrants => ("assistant_tools_grants.json", 64 * 1024),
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

fn damaged_name(number: usize) -> String {
    format!("param_changes.damaged-{number}.jsonl")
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

    fn present(&self, name: &str) -> Result<bool, ReadError> {
        match self.directory(false).and_then(|dir| dir.open_regular(name)) {
            Ok(_) => Ok(true),
            Err(ReadError::MissingFile) => Ok(false),
            Err(error) => Err(error),
        }
    }

    pub fn exists(&self, file: StateFile) -> Result<bool, ReadError> {
        self.present(file.spec().0)
    }

    /// Inspect legacy web usage without reading private fields or running migration.
    pub fn has_web_settings(&self) -> Result<bool, ReadError> {
        self.present("web_settings.json")
    }

    /// The old web renamed without a flush. A power cut could leave an empty file,
    /// which holds nothing to keep.
    pub(super) fn read_named(&self, name: &str, limit: u64) -> Result<Option<Vec<u8>>, ReadError> {
        match self.directory(false).and_then(|dir| dir.read(name, limit)) {
            Ok(bytes) if bytes.is_empty() => Ok(None),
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

    /// Give a damaged change log its own name. The file is linked, not copied or
    /// moved, so neither its bytes nor the live name is ever missing. The caller
    /// then replaces only the live name. A repeated call after an interrupted
    /// recovery returns the link that was already made.
    pub fn keep_damaged_history(&self) -> Result<String, ReadError> {
        let live = StateFile::History.spec().0;
        let dir = self.directory(true)?;
        let (_, source) = dir.open_regular(live)?;
        for number in 1..=MAX_DAMAGED {
            let name = damaged_name(number);
            match dir.open_regular(&name) {
                Ok((_, kept)) if (kept.dev(), kept.ino()) == (source.dev(), source.ino()) => {
                    return Ok(name);
                }
                Ok(_) | Err(ReadError::InvalidPath) => continue,
                Err(ReadError::MissingFile) => {}
                Err(error) => return Err(error),
            }
            match linkat(&dir.0, live, &dir.0, &name, AtFlags::empty()) {
                Ok(()) => {
                    dir.0.sync_all()?;
                    return Ok(name);
                }
                Err(Errno::EXIST) => continue,
                Err(error) => return Err(error.into()),
            }
        }
        // Never delete an earlier copy to make room.
        Err(ReadError::TooLarge)
    }

    /// Start a new log under the live name. Whatever was there keeps its own name,
    /// even if it had grown too large for an ordinary replacement.
    pub fn restart_history(&self, bytes: &[u8]) -> Result<(), ReadError> {
        let (live, limit) = StateFile::History.spec();
        if bytes.len() as u64 > limit {
            return Err(ReadError::TooLarge);
        }
        self.keep_damaged_history()?;
        if !self.publish(live, bytes, true)? {
            return Err(ReadError::Io);
        }
        Ok(())
    }

    /// Read a log set aside by `keep_damaged_history`, or the damaged live log.
    pub fn read_damaged_history(&self, name: Option<&str>) -> Result<Option<Vec<u8>>, ReadError> {
        let name = match name {
            None => StateFile::History.spec().0,
            Some(name) if (1..=MAX_DAMAGED).any(|number| damaged_name(number) == name) => name,
            Some(_) => return Err(ReadError::InvalidPath),
        };
        self.read_named(name, DAMAGED_LIMIT)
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
        let mut staged = Staged::new(self.directory(true)?, name)?;
        staged.file.write_all(bytes)?;
        staged.file.sync_all()?;
        Ok(staged.publish(replace)?)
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
