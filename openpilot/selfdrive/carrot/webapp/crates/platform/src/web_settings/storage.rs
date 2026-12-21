use super::WebSettings;
use crate::state::{Fields, decode_object};
use crate::{Directory, ReadError, StateFiles};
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
            Ok(bytes) => Ok(decode(&bytes)?.0),
            Err(ReadError::MissingFile) => Ok(Self(Map::new())),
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
        Self::write_fields(data_root, patch, Self::preferences)
    }

    pub fn patch_update_policy(
        data_root: &Path,
        patch: &Map<String, Value>,
    ) -> Result<Self, ReadError> {
        Self::validate_update_policy(patch)?;
        Self::write_fields(data_root, patch, Self::update_policy)
    }

    /// Serialize the entire read/modify/replace cycle across both APIs.
    fn write_fields(
        data_root: &Path,
        patch: &Map<String, Value>,
        view: fn(&Self) -> Result<Map<String, Value>, ReadError>,
    ) -> Result<Self, ReadError> {
        let state = StateFiles::open(data_root)?;
        let (mut fields, replace) = match state.read_named(NAME, LIMIT)? {
            Some(bytes) => {
                let (current, fields) = decode(&bytes)?;
                view(&current)?;
                (fields, true)
            }
            None => {
                // Existing files without these keys still imply split. Python
                // needs explicit modes to recognize a new installation.
                let mut fields = Fields::new();
                for key in ["carrot_navi_horizontal_mode", "carrot_navi_vertical_mode"] {
                    fields.insert(
                        key.into(),
                        to_raw_value("area_1").map_err(|_| ReadError::Io)?,
                    );
                }
                (fields, false)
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
            return Err(ReadError::TooLarge);
        }
        let (updated, _) = decode(&bytes)?;
        if !state.publish(NAME, &bytes, replace)? {
            return Err(ReadError::Io);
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
        state.publish(NAME, &bytes, false)
    }
}

fn decode(bytes: &[u8]) -> Result<(WebSettings, Fields), ReadError> {
    let (values, fields) = decode_object(bytes)?;
    Ok((WebSettings(values), fields))
}
