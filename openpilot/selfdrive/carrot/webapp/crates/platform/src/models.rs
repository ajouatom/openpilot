//! The launcher owns boot-selection.json. Serialize next-boot preferences and
//! offroad cache maintenance with the same flock as big_model_catalog.py.
mod catalog;
pub mod egpu;
pub mod jetlink;
mod retire;

use self::catalog::{Entry, MAX_MODEL_SIZE, Manifest, valid_id, valid_sha};
use crate::{
    Directory, READ, ReadError, lock_exclusive,
    params::{Params, SettingsWriter},
    transfer::Staged,
};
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
// drivingd reads the choice at each start and reports what it loaded.
const INTERNAL_KEY: &str = "InternalDrivingModel";
const INTERNAL_STATUS: &str = "InternalDrivingModelStatus";
// The internal models that follow a route, as in mapsd.
const INTERNAL_NOO: &[&str] = &["k-model"];
// The Jetson's own model, apart from the external one. Same file as jetson_pick.rs.
const JETSON_FILE: &str = "orin-model";
const JETSON_DEFAULT: &str = "default";

/// drivingd falls back to the first model, and says so in its status.
pub(crate) fn internal_name(id: &str) -> &'static str {
    INTERNAL
        .iter()
        .find(|(key, ..)| *key == id)
        .map_or(INTERNAL[0].1, |(_, name, _)| name)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    External,
    Internal,
    Jetson,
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
    data: PathBuf,
}

#[derive(Debug, Clone)]
pub struct Library {
    pub external: Group,
    pub internal: Group,
    pub jetson: Group,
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

impl Choice {
    fn named(id: &str, name: &str, noo: bool, installed: bool) -> Self {
        Self {
            id: id.into(),
            name: name.into(),
            noo,
            jetson_only: false,
            size: None,
            downloaded: installed,
            partial_bytes: 0,
            jetson_bytes: None,
        }
    }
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
            data: root.join("data"),
        }
    }

    /// Where the settings and the Jetson's own choice are. Usually below the root.
    pub fn with_data(self, data: &Path) -> Self {
        Self {
            data: data.into(),
            ..self
        }
    }

    /// What drivingd loaded at its last start: (model, whether it had to fall back).
    pub(crate) fn internal_status(&self) -> (Option<String>, bool) {
        let status = Params::open(&self.data.join("params"), "d")
            .and_then(|params| params.value(INTERNAL_STATUS, 16 * 1024))
            .ok()
            .and_then(|bytes| serde_json::from_slice::<Value>(&bytes).ok())
            .unwrap_or(Value::Null);
        let running = status["running"].as_str();
        (
            running
                .filter(|id| INTERNAL.iter().any(|(key, ..)| key == id))
                .map(str::to_owned),
            status["error"].is_string(),
        )
    }

    fn internal(&self) -> (Group, bool) {
        let (current, failed) = self.internal_status();
        let index = Params::open(&self.data.join("params"), "d")
            .and_then(|params| params.setting_int(INTERNAL_KEY))
            .ok()
            .and_then(|value| usize::try_from(value).ok())
            .filter(|index| *index < INTERNAL.len())
            .unwrap_or_default();
        let installed = |directory: &str| {
            // .../openpilot/selfdrive/modeld/model_catalog
            self.catalog.ancestors().nth(4).is_some_and(|repo| {
                repo.join("rust/bin")
                    .join(directory)
                    .join("current.json")
                    .is_file()
            })
        };
        let options = INTERNAL
            .iter()
            .map(|&(id, name, directory)| {
                Choice::named(id, name, INTERNAL_NOO.contains(&id), installed(directory))
            })
            .collect();
        let pending = INTERNAL[index].0.to_owned();
        (
            Group {
                current,
                pending,
                options,
            },
            failed,
        )
    }

    fn jetson(&self) -> Result<Group, ReadError> {
        let chosen = match Directory::open(&self.data.join("jetlink"))
            .and_then(|dir| dir.read(JETSON_FILE, 256))
        {
            Ok(bytes) => String::from_utf8(bytes).map_err(|_| ReadError::Malformed)?,
            Err(ReadError::MissingFile) => String::new(),
            Err(error) => return Err(error),
        };
        let chosen = chosen.trim();
        Ok(Group {
            // The Jetson reports a hash of its model through its own status.
            current: None,
            pending: if JETSON.iter().any(|(id, _)| *id == chosen) {
                chosen
            } else {
                JETSON_DEFAULT
            }
            .into(),
            options: std::iter::once((JETSON_DEFAULT, JETSON_DEFAULT))
                .chain(JETSON.iter().copied())
                .map(|(id, name)| Choice::named(id, name, id != JETSON_DEFAULT, true))
                .collect(),
        })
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
        let boot = storage
            .and_then(|s| json::<Value>(s, "boot-selection.json", 64 * 1024).ok())
            .filter(|b| boot_id.is_some() && b["boot"].as_str() == boot_id.as_deref())
            .unwrap_or(Value::Null);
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
        let (internal, internal_failed) = self.internal();
        Ok(Library {
            external,
            internal,
            jetson: self.jetson()?,
            jetson_fresh: inventory.is_some(),
            internal_failed,
        })
    }

    pub fn select(&self, kind: Kind, id: &str, expected: &str) -> Result<Library, ModelError> {
        let storage = Directory::open(&self.models)?;
        let _lock = lock_at(&storage)?;
        let of = |library: Library| match kind {
            Kind::External => library.external,
            Kind::Internal => library.internal,
            Kind::Jetson => library.jetson,
        };
        let before = of(self.snapshot(Some(&storage))?);
        let Some(index) = before.options.iter().position(|choice| choice.id == id) else {
            return Err(ModelError::Invalid);
        };
        if before.pending != expected {
            return Err(ModelError::Conflict);
        }
        match kind {
            Kind::External => {
                write_selection(&storage, EXTERNAL_FILE, id)?;
                // Don't let a missing or malformed readback count as a saved default.
                if json::<Value>(&storage, EXTERNAL_FILE, 64 * 1024)?["selected"] != id {
                    return Err(ModelError::Conflict);
                }
            }
            Kind::Internal => {
                if !before.options[index].downloaded {
                    return Err(ModelError::Invalid);
                }
                SettingsWriter::open(&self.data.join("params"), "d")
                    .and_then(|params| params.put_setting(INTERNAL_KEY, &index.to_string()))
                    .map_err(|_| ModelError::Read(ReadError::Io))?;
            }
            Kind::Jetson => {
                let path = self.data.join("jetlink");
                std::fs::create_dir_all(&path).map_err(ReadError::from)?;
                let directory = Directory::open(&path)?;
                let mut staged = Staged::new(&directory, JETSON_FILE).map_err(ReadError::from)?;
                write!(staged.file, "{id}").map_err(ReadError::from)?;
                staged.file.sync_all().map_err(ReadError::from)?;
                staged.publish(true).map_err(ReadError::from)?;
            }
        }
        let after = self.snapshot(Some(&storage))?;
        if of(after.clone()).pending != id {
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
