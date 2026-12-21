use super::{LIMIT, NAME, WebSettings};
use crate::{ReadError, StateFiles};
use std::path::Path;

const UPLOAD_KEYS: [&str; 2] = ["web_upload_url", "toss_upload_url"];

impl WebSettings {
    /// Include shadowed and malformed overrides so they can still be cleared.
    pub fn read_upload_preference(data_root: &Path) -> Result<bool, ReadError> {
        let state = StateFiles::read_only(data_root)?;
        let Some(bytes) = state.read_named(NAME, LIMIT)? else {
            return Ok(false);
        };
        let fields = StateFiles::decode_fields(&bytes)?;
        Ok(UPLOAD_KEYS.iter().any(|key| {
            fields.get(*key).is_some_and(|raw| {
                !serde_json::from_str::<String>(raw.get())
                    .is_ok_and(|value| value.trim().is_empty())
            })
        }))
    }

    pub fn reset_upload_preference(data_root: &Path) -> Result<(), ReadError> {
        let state = StateFiles::open(data_root)?;
        let Some(bytes) = state.read_named(NAME, LIMIT)? else {
            return Ok(());
        };
        let mut fields = StateFiles::decode_fields(&bytes)?;
        let before = fields.len();
        for key in UPLOAD_KEYS {
            fields.remove(key);
        }
        if fields.len() == before {
            return Ok(());
        }
        let bytes = serde_json::to_vec(&fields).map_err(|_| ReadError::Io)?;
        if bytes.len() as u64 > LIMIT {
            return Err(ReadError::TooLarge);
        }
        if !state.publish(NAME, &bytes, true)? {
            return Err(ReadError::Io);
        }
        Ok(())
    }
}
