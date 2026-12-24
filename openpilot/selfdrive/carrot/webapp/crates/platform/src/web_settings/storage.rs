mod upload;

use super::{WebSettings, drive};
use crate::state::{Fields, decode_object};
use crate::{Directory, ReadError, StateFiles, WriteError};
use serde_json::value::to_raw_value;
use serde_json::{Map, Value};
use std::path::Path;

const NAME: &str = "web_settings.json";
const LIMIT: u64 = 64 * 1024;

impl WebSettings {
    /// Supply CARROT_DATA_DIR. Reads never run a startup migration.
    pub fn read(data_root: &Path) -> Result<Self, ReadError> {
        let root = Directory::open(data_root)?;
        let state = root.child(Path::new("state"))?;
        Ok(decode(&state.read(NAME, LIMIT)?)?.0)
    }

    /// A missing settings file uses fresh-install preferences. A missing root
    /// means storage is unavailable and must be reported to the caller.
    fn read_or_default(data_root: &Path) -> Result<Self, ReadError> {
        let root = Directory::open(data_root)?;
        match root
            .child(Path::new("state"))
            .and_then(|dir| dir.read(NAME, LIMIT))
        {
            Ok(bytes) if bytes.is_empty() => Ok(Self::fresh()),
            Ok(bytes) => Ok(decode(&bytes)?.0),
            Err(ReadError::MissingFile) => Ok(Self::fresh()),
            Err(error) => Err(error),
        }
    }

    pub fn read_preferences(data_root: &Path) -> Result<Map<String, Value>, ReadError> {
        Self::read_or_default(data_root)?.preferences()
    }

    pub fn read_update_policy(data_root: &Path) -> Result<Map<String, Value>, ReadError> {
        Self::read_or_default(data_root)?.update_policy()
    }

    pub fn update(data_root: &Path, patch: &Map<String, Value>) -> Result<Self, ReadError> {
        Self::validate_patch(patch)?;
        Self::write_fields(data_root, patch, |current| {
            // One pane may be omitted. Check its effective value under the
            // same lock as the write, allowing both panes to swap atomically.
            let mut merged = current.preferences()?;
            merged.extend(patch.clone());
            drive::validate_pairs(&merged)
        })
    }

    pub fn patch_update_policy(
        data_root: &Path,
        key: &str,
        expected: Value,
        value: Value,
    ) -> Result<Self, WriteError> {
        if !Self::valid_policy_value(key, &expected) || !Self::valid_policy_value(key, &value) {
            return Err(WriteError::Forbidden);
        }
        let patch = Map::from_iter([(key.into(), value)]);
        Self::write_fields(data_root, &patch, |current| {
            if current.update_policy()?.get(key) != Some(&expected) {
                return Err(WriteError::Conflict);
            }
            Ok(())
        })
    }

    /// Serialize the entire read/modify/replace cycle across both APIs.
    fn write_fields<E: From<ReadError>>(
        data_root: &Path,
        patch: &Map<String, Value>,
        check: impl FnOnce(&Self) -> Result<(), E>,
    ) -> Result<Self, E> {
        let state = StateFiles::open(data_root)?;
        let (mut fields, replace) = match state.read_named(NAME, LIMIT)? {
            Some(bytes) => {
                let (current, fields) = decode(&bytes)?;
                check(&current)?;
                (fields, true)
            }
            None => {
                let fresh = Self::fresh();
                check(&fresh)?;
                // Python needs explicit modes to recognize a new installation.
                let mut fields = Fields::new();
                for (key, value) in fresh.0 {
                    fields.insert(key, to_raw_value(&value).map_err(|_| ReadError::Io)?);
                }
                (fields, state.has_web_settings()?)
            }
        };
        for (key, value) in patch {
            fields.insert(
                key.clone(),
                to_raw_value(value).map_err(|_| ReadError::InvalidPatch)?,
            );
        }
        let bytes = serde_json::to_vec(&fields).map_err(|_| ReadError::Io)?;
        if bytes.len() as u64 > LIMIT {
            return Err(ReadError::TooLarge.into());
        }
        let (updated, _) = decode(&bytes)?;
        if !state.publish(NAME, &bytes, replace)? {
            return Err(ReadError::Io.into());
        }
        Ok(updated)
    }

    /// Copy one legacy settings file, byte for byte. The caller explicitly
    /// supplies the old *state* directory. Never delete or change the source.
    pub fn import_legacy(data_root: &Path, legacy_state_dir: &Path) -> Result<bool, ReadError> {
        let state = StateFiles::open(data_root)?;
        if let Some(bytes) = state.read_named(NAME, LIMIT)? {
            decode(&bytes)?.0.preferences()?;
            return Ok(false);
        }
        let bytes = match Directory::open(legacy_state_dir).and_then(|dir| dir.read(NAME, LIMIT)) {
            Ok(bytes) => bytes,
            Err(ReadError::MissingFile) => return Ok(false),
            Err(error) => return Err(error),
        };
        decode(&bytes)?.0.preferences()?;
        state.publish(NAME, &bytes, state.has_web_settings()?)
    }
}

fn decode(bytes: &[u8]) -> Result<(WebSettings, Fields), ReadError> {
    let (values, fields) = decode_object(bytes)?;
    Ok((WebSettings(values), fields))
}
