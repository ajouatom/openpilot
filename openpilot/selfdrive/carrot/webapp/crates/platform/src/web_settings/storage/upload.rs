use super::{LIMIT, NAME, WebSettings};
use crate::state::Fields;
use crate::{ReadError, StateFiles, WriteError};
use serde_json::value::to_raw_value;
use sha2::{Digest, Sha256};
use std::path::Path;

const UPLOAD_KEYS: [&str; 2] = ["web_upload_url", "toss_upload_url"];

/// Private configuration. Never derive Debug or Serialize for a stored URL.
pub struct UploadDestination {
    /// None selects the default. A malformed override is present but unusable.
    pub address: Option<String>,
    pub revision: String,
}

fn destination(fields: &Fields) -> UploadDestination {
    let mut address = None;
    let mut hash = Sha256::new();
    for key in UPLOAD_KEYS {
        if let Some(raw) = fields.get(key) {
            hash.update(raw.get());
            if address.is_none() {
                address = match serde_json::from_str::<String>(raw.get()) {
                    Ok(value) if value.trim().is_empty() => None,
                    Ok(value) => Some(value.trim().to_owned()),
                    Err(_) => Some(String::new()),
                };
            }
        }
        // Raw JSON cannot contain a literal NUL. Include even shadowed keys
        // because a save replaces both, but ignore unrelated preferences.
        hash.update([0]);
    }
    UploadDestination {
        address,
        revision: format!("{:x}", hash.finalize()),
    }
}

impl WebSettings {
    pub fn read_upload_target(data_root: &Path) -> Result<UploadDestination, ReadError> {
        let state = StateFiles::read_only(data_root)?;
        let fields = match state.read_named(NAME, LIMIT)? {
            Some(bytes) => StateFiles::decode_fields(&bytes)?,
            None => Fields::new(),
        };
        Ok(destination(&fields))
    }

    /// Include shadowed and malformed overrides so they can still be cleared.
    pub fn read_upload_preference(data_root: &Path) -> Result<bool, ReadError> {
        Ok(Self::read_upload_target(data_root)?.address.is_some())
    }

    pub fn reset_upload_preference(data_root: &Path) -> Result<(), ReadError> {
        Self::write_upload_target(data_root, None, |_| Ok(())).map(|_| ())
    }

    /// The server validates and normalizes the URL before acquiring the lock.
    pub fn save_upload_target(
        data_root: &Path,
        expected: &str,
        address: Option<&str>,
    ) -> Result<UploadDestination, WriteError> {
        Self::write_upload_target(data_root, address, |fields| {
            if destination(fields).revision != expected {
                return Err(WriteError::Conflict);
            }
            Ok(())
        })
    }

    fn write_upload_target<E: From<ReadError>>(
        data_root: &Path,
        address: Option<&str>,
        check: impl FnOnce(&Fields) -> Result<(), E>,
    ) -> Result<UploadDestination, E> {
        let state = StateFiles::open(data_root)?;
        let existing = state.read_named(NAME, LIMIT)?;
        let mut fields = match &existing {
            Some(bytes) => StateFiles::decode_fields(bytes)?,
            None => Fields::new(),
        };
        check(&fields)?;
        let before = fields.len();
        for key in UPLOAD_KEYS {
            fields.remove(key);
        }
        if let Some(address) = address {
            if existing.is_none() {
                // Keep the fresh-install layout when this is the first write.
                for (key, value) in Self::fresh().0 {
                    fields.insert(key, to_raw_value(&value).map_err(|_| ReadError::Io)?);
                }
            }
            fields.insert(
                UPLOAD_KEYS[0].into(),
                to_raw_value(address).map_err(|_| ReadError::Io)?,
            );
        } else if fields.len() == before {
            return Ok(destination(&fields));
        }
        let bytes = serde_json::to_vec(&fields).map_err(|_| ReadError::Io)?;
        if bytes.len() as u64 > LIMIT {
            return Err(ReadError::TooLarge.into());
        }
        if !state.publish(NAME, &bytes, state.has_web_settings()?)? {
            return Err(ReadError::Io.into());
        }
        Ok(destination(&fields))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;

    #[test]
    fn upload_revision_covers_both_keys_and_preserves_other_writes() {
        let dir = std::env::temp_dir().join(format!("upload-cas-{}", getrandom::u64().unwrap()));
        fs::create_dir(&dir).unwrap();
        let file = dir.join("state").join(NAME);
        let read = || WebSettings::read_upload_target(&dir).unwrap();
        let empty = read();
        WebSettings::save_upload_target(&dir, &empty.revision, None).unwrap();
        assert!(!file.exists());
        let first =
            WebSettings::save_upload_target(&dir, &empty.revision, Some("https://one.invalid"))
                .unwrap();
        let fresh = fs::read_to_string(&file).unwrap();
        assert!(fresh.contains(r#""carrot_navi_horizontal_mode":"area_1""#));
        assert!(fresh.contains(r#""carrot_navi_vertical_mode":"area_1""#));

        let both = r#"{"web_upload_url":"https://one.invalid","toss_upload_url":"old"}"#;
        fs::write(&file, both).unwrap();
        let current = read();
        assert_eq!(current.address, first.address);
        assert!(matches!(
            WebSettings::save_upload_target(&dir, &first.revision, None),
            Err(WriteError::Conflict)
        ));
        assert_eq!(fs::read_to_string(&file).unwrap(), both);
        let keep = r#""future":{"x": 1.234567890123456789},"web_language":"en""#;
        fs::write(&file, format!("{{{keep},{}", &both[1..])).unwrap();
        let saved =
            WebSettings::save_upload_target(&dir, &current.revision, Some("https://two.invalid"))
                .unwrap();
        assert_eq!(saved.revision, read().revision);
        let updated = fs::read_to_string(&file).unwrap();
        assert!(updated.contains(keep));
        assert!(!updated.contains("toss_upload_url"));
        WebSettings::save_upload_target(&dir, &saved.revision, None).unwrap();
        assert_eq!(fs::read_to_string(&file).unwrap(), format!("{{{keep}}}"));
        fs::remove_dir_all(dir).unwrap();
    }
}
