//! The launcher owns boot-selection.json. Serialize next-boot preferences and
//! offroad cache maintenance with the same flock as big_model_catalog.py.
mod catalog;
pub mod egpu;
pub mod jetlink;
mod retire;

use self::catalog::{Entry, MAX_MODEL_SIZE, Manifest, valid_id, valid_sha};
use crate::{Directory, READ, ReadError, lock_exclusive, transfer::Staged};
use rustix::fs::{Mode, OFlags, openat};
use rustix::time::{ClockId, clock_gettime};
use serde::{Deserialize, de::DeserializeOwned};
use serde_json::Value;
use std::{
    collections::BTreeMap,
    fs::File,
    io::Write,
    path::{Path, PathBuf},
    time::Duration,
};

include!(concat!(env!("OUT_DIR"), "/model_choices.rs"));

const EXTERNAL_FILE: &str = "selection.json";
const INTERNAL_FILE: &str = "internal-selection.json";

/// An unknown selection runs the default, as in big_model_catalog.py.
pub(crate) fn internal_name(id: &str) -> &'static str {
    let find = |id| INTERNAL.iter().find(|(key, _)| *key == id);
    find(id)
        .or_else(|| find(DEFAULT_INTERNAL))
        .map_or(DEFAULT_INTERNAL, |(_, name)| name)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ModelError {
    Conflict,
    Invalid,
    Read(ReadError),
}

impl From<ReadError> for ModelError {
    fn from(error: ReadError) -> Self {
        Self::Read(error)
    }
}

#[derive(Debug, Clone)]
pub struct ModelFiles {
    root: PathBuf,
    models: PathBuf,
    catalog: PathBuf,
}

#[derive(Debug, Clone)]
pub struct Library {
    pub external: Group,
    pub internal: Group,
    pub jetson_fresh: bool,
    pub internal_failed: bool,
}

#[derive(Debug, Clone)]
pub struct Group {
    pub current: Option<String>,
    pub pending: String,
    pub options: Vec<Choice>,
}

#[derive(Debug, Clone)]
pub struct Choice {
    pub id: String,
    pub name: String,
    pub noo: bool,
    pub jetson_only: bool,
    pub size: Option<u64>,
    /// Only the expected regular file and length. Delivery verifies its hash.
    pub downloaded: bool,
    pub partial_bytes: u64,
    pub jetson_bytes: Option<u64>,
}

fn monotonic() -> f64 {
    let now = clock_gettime(ClockId::Monotonic);
    now.tv_sec as f64 + now.tv_nsec as f64 / 1e9
}

fn json<T: DeserializeOwned>(dir: &Directory, name: &str, limit: u64) -> Result<T, ReadError> {
    serde_json::from_slice(&dir.read(name, limit)?).map_err(|_| ReadError::Malformed)
}

#[derive(Deserialize)]
struct Inventory {
    boot: String,
    updated: f64,
    models: BTreeMap<String, u64>,
}

fn pending(
    storage: Option<&Directory>,
    name: &str,
    default: &str,
    available: impl Fn(&str) -> bool,
) -> Result<String, ReadError> {
    let value = match storage.map(|dir| json::<Value>(dir, name, 64 * 1024)) {
        Some(Ok(value)) => value,
        None | Some(Err(ReadError::MissingFile | ReadError::Malformed)) => Value::Null,
        Some(Err(error)) => return Err(error),
    };
    Ok(value["selected"]
        .as_str()
        .filter(|id| available(id))
        .unwrap_or(default)
        .to_owned())
}

fn lock_file(dir: &Directory, name: &str) -> Result<File, ReadError> {
    let file = File::from(openat(
        &dir.0,
        name,
        READ | OFlags::CREATE,
        Mode::RUSR | Mode::WUSR,
    )?);
    if !file.metadata()?.is_file() {
        return Err(ReadError::InvalidPath);
    }
    Ok(file)
}

fn lock_at(dir: &Directory) -> Result<File, ReadError> {
    let file = lock_file(dir, ".library.lock")?;
    lock_exclusive(&file, Duration::from_millis(500))?;
    Ok(file)
}

impl ModelFiles {
    pub fn new(root: &Path, models: &Path, catalog: &Path) -> Self {
        Self {
            root: root.into(),
            models: models.into(),
            catalog: catalog.into(),
        }
    }

    fn catalog(&self) -> Result<BTreeMap<String, Entry>, ReadError> {
        catalog::load(&Directory::open(&self.catalog)?)
    }

    pub(super) fn boot_id(&self) -> Result<String, ReadError> {
        let mut dir = Directory::open(&self.root)?;
        for component in ["proc", "sys", "kernel", "random"] {
            dir = dir.child(Path::new(component))?;
        }
        let bytes = dir.read("boot_id", 128)?;
        let id = std::str::from_utf8(&bytes)
            .map_err(|_| ReadError::Malformed)?
            .trim();
        if !valid_id(id) {
            return Err(ReadError::Malformed);
        }
        Ok(id.to_owned())
    }

    pub fn library(&self) -> Result<Library, ReadError> {
        let storage = match Directory::open(&self.models) {
            Ok(dir) => Some(dir),
            Err(ReadError::MissingFile) => None,
            Err(error) => return Err(error),
        };
        self.snapshot(storage.as_ref())
    }

    fn snapshot(&self, storage: Option<&Directory>) -> Result<Library, ReadError> {
        let dir = Directory::open(&self.catalog)?;
        let entries = catalog::load(&dir)?;
        let boot_id = self.boot_id().ok();
        let boot = self.boot(storage, boot_id.as_deref());
        let inventory = storage
            .and_then(|s| json::<Inventory>(s, "jetson-library.json", 64 * 1024).ok())
            .filter(|host| {
                Some(&host.boot) == boot_id.as_ref()
                    && host.updated >= 0.0
                    && (0.0..30.0).contains(&(monotonic() - host.updated))
            });
        // A model retired since boot can still be frozen for this boot.
        let current = boot["selected"]
            .as_str()
            .filter(|id| entries.contains_key(*id))
            .map(str::to_owned);
        let mut options = Vec::new();
        for (id, entry) in entries {
            if !entry.retired {
                options.push(entry.choice(id, &dir, storage, inventory.as_ref())?);
            }
        }
        options.sort_by_key(|choice| choice.id != DEFAULT_EXTERNAL);
        let external = Group {
            current,
            pending: pending(storage, EXTERNAL_FILE, DEFAULT_EXTERNAL, |id| {
                options.iter().any(|choice| choice.id == id)
            })?,
            options,
        };
        let internal = self.internal_group(storage, &boot)?;
        Ok(Library {
            external,
            internal,
            jetson_fresh: inventory.is_some(),
            internal_failed: boot["internal_failed"] == true,
        })
    }

    fn boot(&self, storage: Option<&Directory>, boot_id: Option<&str>) -> Value {
        storage
            .and_then(|s| json::<Value>(s, "boot-selection.json", 64 * 1024).ok())
            .filter(|b| boot_id.is_some() && b["boot"].as_str() == boot_id)
            .unwrap_or(Value::Null)
    }

    fn internal_group(
        &self,
        storage: Option<&Directory>,
        boot: &Value,
    ) -> Result<Group, ReadError> {
        let options: Vec<_> = INTERNAL
            .iter()
            .map(|&(id, name)| Choice {
                id: id.into(),
                name: name.into(),
                noo: INTERNAL_NOO.contains(&id),
                jetson_only: false,
                size: None,
                downloaded: false,
                partial_bytes: 0,
                jetson_bytes: None,
            })
            .collect();
        let internal = Group {
            current: boot["internal"]
                .as_str()
                .filter(|&id| options.iter().any(|choice| choice.id == id))
                .map(str::to_owned),
            pending: pending(storage, INTERNAL_FILE, DEFAULT_INTERNAL, |id| {
                options.iter().any(|choice| choice.id == id)
            })?,
            options,
        };
        Ok(internal)
    }

    /// Recovery must work even when the Jetson catalog or an external cache is unreadable.
    pub fn recovery_internal(
        &self,
        change: Option<(&str, &str)>,
    ) -> Result<(Group, bool), ModelError> {
        let storage = match Directory::open(&self.models) {
            Ok(dir) => Some(dir),
            Err(ReadError::MissingFile) if change.is_none() => None,
            Err(error) => return Err(error.into()),
        };
        let dir = storage.as_ref();
        let _guard = match (dir, change) {
            (Some(store), Some(_)) => Some(lock_at(store)?),
            _ => None,
        };
        let boot = self.boot(dir, self.boot_id().as_deref().ok());
        let mut group = self.internal_group(dir, &boot)?;
        if let (Some(store), Some((id, expected))) = (dir, change) {
            Self::save_choice(store, INTERNAL_FILE, &group, id, expected)?;
            group.pending = id.to_owned();
        }
        Ok((group, boot["internal_failed"] == true))
    }

    fn save_choice(
        storage: &Directory,
        name: &str,
        group: &Group,
        id: &str,
        expected: &str,
    ) -> Result<(), ModelError> {
        if !group.options.iter().any(|choice| choice.id == id) {
            return Err(ModelError::Invalid);
        }
        if group.pending != expected {
            return Err(ModelError::Conflict);
        }
        write_selection(storage, name, id)?;
        // Don't let a missing or malformed readback count as a saved default.
        if json::<Value>(storage, name, 64 * 1024)?["selected"] != id {
            return Err(ModelError::Conflict);
        }
        Ok(())
    }

    pub fn select(&self, internal: bool, id: &str, expected: &str) -> Result<Library, ModelError> {
        let storage = Directory::open(&self.models)?;
        let _lock = lock_at(&storage)?;
        let before = self.snapshot(Some(&storage))?;
        let (name, group) = if internal {
            (INTERNAL_FILE, before.internal)
        } else {
            (EXTERNAL_FILE, before.external)
        };
        Self::save_choice(&storage, name, &group, id, expected)?;
        let after = self.snapshot(Some(&storage))?;
        let saved = if internal {
            &after.internal
        } else {
            &after.external
        };
        if saved.pending != id {
            return Err(ModelError::Conflict);
        }
        Ok(after)
    }
}

fn write_selection(storage: &Directory, name: &str, id: &str) -> Result<(), ReadError> {
    let mut staged = Staged::new(storage, name)?;
    writeln!(staged.file, "{}", serde_json::json!({ "selected": id }))?;
    staged.file.sync_all()?;
    staged.publish(true)?;
    Ok(())
}
