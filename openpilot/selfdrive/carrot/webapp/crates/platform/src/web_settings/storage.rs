use super::WebSettings;
use crate::{Directory, ReadError};
use rustix::fs::{
    AtFlags, FlockOperation, Mode, OFlags, flock, linkat, mkdirat, openat, renameat, unlinkat,
};
use rustix::io::Errno;
use serde::de::{self, Deserializer, MapAccess, Visitor};
use serde_json::value::{RawValue, to_raw_value};
use serde_json::{Map, Value};
use std::collections::BTreeMap;
use std::fmt;
use std::fs::File;
use std::io::Write;
use std::path::Path;

const NAME: &str = "web_settings.json";
const LIMIT: u64 = 64 * 1024;

impl WebSettings {
    /// Supply CARROT_DATA_DIR. Neither read method runs a startup migration.
    pub fn read(data_root: &Path) -> Result<Self, ReadError> {
        let root = Directory::open(data_root)?;
        let state = root.child(Path::new("state"))?;
        Ok(decode(&state.read(NAME, LIMIT)?)?.0)
    }

    /// A missing settings file uses fresh-install preferences. A missing root
    /// means storage is unavailable and must be reported to the caller.
    pub fn read_preferences(data_root: &Path) -> Result<Map<String, Value>, ReadError> {
        let root = Directory::open(data_root)?;
        match root
            .child(Path::new("state"))
            .and_then(|dir| dir.read(NAME, LIMIT))
        {
            Ok(bytes) => decode(&bytes)?.0.preferences(),
            Err(ReadError::MissingFile) => Self(Map::new()).preferences(),
            Err(error) => Err(error),
        }
    }

    /// Serialize the complete read/modify/replace cycle across cooperating writers.
    pub fn update(data_root: &Path, patch: &Map<String, Value>) -> Result<Self, ReadError> {
        Self::validate_patch(patch)?;
        let root = locked_root(data_root)?;
        let state = state_dir(&root)?;
        let (mut fields, replace) = match state.read(NAME, LIMIT) {
            Ok(bytes) => {
                let (current, fields) = decode(&bytes)?;
                current.preferences()?;
                (fields, true)
            }
            Err(ReadError::MissingFile) => {
                // Existing files without these keys still imply split. Python
                // needs explicit modes to recognize a new installation.
                let mut fields = BTreeMap::new();
                for key in ["carrot_navi_horizontal_mode", "carrot_navi_vertical_mode"] {
                    fields.insert(
                        key.into(),
                        to_raw_value("area_1").map_err(|_| ReadError::Io)?,
                    );
                }
                (fields, false)
            }
            Err(error) => return Err(error),
        };
        for (key, value) in patch {
            fields.insert(
                key.clone(),
                to_raw_value(value).map_err(|_| ReadError::InvalidPatch)?,
            );
        }
        let bytes = serde_json::to_vec(&fields).map_err(|_| ReadError::Io)?;
        if bytes.len() as u64 > LIMIT {
            return Err(ReadError::TooLarge);
        }
        let (updated, _) = decode(&bytes)?;
        if !publish(&state, &bytes, replace)? {
            return Err(ReadError::Io);
        }
        Ok(updated)
    }

    /// Copy one legacy settings file, byte for byte. The caller explicitly
    /// supplies the old *state* directory. Never delete or change the source.
    pub fn import_legacy(data_root: &Path, legacy_state_dir: &Path) -> Result<bool, ReadError> {
        let root = locked_root(data_root)?;
        match root
            .child(Path::new("state"))
            .and_then(|dir| dir.read(NAME, LIMIT))
        {
            Ok(bytes) => {
                decode(&bytes)?.0.preferences()?;
                return Ok(false);
            }
            Err(ReadError::MissingFile) => {}
            Err(error) => return Err(error),
        }
        let bytes = match Directory::open(legacy_state_dir).and_then(|dir| dir.read(NAME, LIMIT)) {
            Ok(bytes) => bytes,
            Err(ReadError::MissingFile) => return Ok(false),
            Err(error) => return Err(error),
        };
        decode(&bytes)?.0.preferences()?;
        publish(&state_dir(&root)?, &bytes, false)
    }
}

fn locked_root(path: &Path) -> Result<Directory, ReadError> {
    let root = Directory::open(path)?;
    flock(&root.0, FlockOperation::LockExclusive)?;
    Ok(root)
}

fn state_dir(root: &Directory) -> Result<Directory, ReadError> {
    match mkdirat(&root.0, "state", Mode::RWXU) {
        Ok(()) => root.0.sync_all()?,
        Err(Errno::EXIST) => {}
        Err(error) => return Err(error.into()),
    }
    root.child(Path::new("state"))
}

fn publish(dir: &Directory, bytes: &[u8], replace: bool) -> Result<bool, ReadError> {
    // A leftover file from a power loss must not block a future process
    // that happens to receive the same PID.
    let nonce = getrandom::u64().map_err(|_| ReadError::Io)?;
    let temp = format!(".web_settings.{nonce:016x}.tmp");
    let flags = OFlags::WRONLY | OFlags::CLOEXEC | OFlags::CREATE | OFlags::EXCL | OFlags::NOFOLLOW;
    let mut file = File::from(openat(&dir.0, &temp, flags, Mode::RUSR | Mode::WUSR)?);
    let result = (|| -> Result<bool, ReadError> {
        file.write_all(bytes)?;
        file.sync_all()?;
        if replace {
            renameat(&dir.0, &temp, &dir.0, NAME)?;
            return Ok(true);
        }
        // Hard-link creation is atomic and cannot replace a concurrently
        // created destination, even if the other process ignores our lock.
        match linkat(&dir.0, &temp, &dir.0, NAME, AtFlags::empty()) {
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

// Keep each original JSON value for the next write. Serializing a Value
// instead could round unknown large integers or high-precision decimals.
type Fields = BTreeMap<String, Box<RawValue>>;

fn decode(bytes: &[u8]) -> Result<(WebSettings, Fields), ReadError> {
    struct SettingsVisitor;
    impl<'de> Visitor<'de> for SettingsVisitor {
        type Value = (WebSettings, Fields);

        fn expecting(&self, formatter: &mut fmt::Formatter) -> fmt::Result {
            formatter.write_str("a web settings object")
        }

        fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<Self::Value, A::Error> {
            let mut raw = Fields::new();
            let mut values = Map::new();
            while let Some((key, field)) = map.next_entry::<String, Box<RawValue>>()? {
                let value = serde_json::from_str(field.get()).map_err(de::Error::custom)?;
                values.insert(key.clone(), value);
                if raw.insert(key, field).is_some() {
                    return Err(de::Error::custom("duplicate setting"));
                }
            }
            Ok((WebSettings(values), raw))
        }
    }

    let mut json = serde_json::Deserializer::from_slice(bytes);
    let settings = (&mut json)
        .deserialize_map(SettingsVisitor)
        .map_err(|_| ReadError::Malformed)?;
    json.end().map_err(|_| ReadError::Malformed)?;
    Ok(settings)
}
