//! Shared with server/services/setting_profiles.py. One StateFiles lock covers
//! the caller's read, revision check, edit and atomic replacement.
use carrot_platform::{StateFile, StateFiles};
use carrot_protocol::ErrorCode::{self, InvalidRequest, NotFound, Unavailable};
use carrot_protocol::profiles::ProfileGit;
use serde::{Serialize, de::DeserializeOwned};
use serde_json::{
    Value,
    value::{RawValue, to_raw_value},
};
use std::collections::{BTreeMap, HashSet};
use std::time::{SystemTime, UNIX_EPOCH};

pub(super) const LIMIT: usize = 40;
pub(super) const NAME_LIMIT: usize = 40;
pub(super) const DEFAULT_ID: &str = "__default";

type Values = BTreeMap<String, Value>;
type Fields = BTreeMap<String, Box<RawValue>>;

#[derive(Serialize)]
pub(super) struct Store {
    pub profiles: Vec<Profile>,
    /// Applied or saved last. Missing means the built-in defaults.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub active: Option<String>,
    #[serde(flatten)]
    other: Fields,
}

#[derive(Serialize)]
pub(super) struct Profile {
    pub id: String,
    pub name: String,
    created_at: String,
    pub updated_at: String,
    // Only replace the keys supplied by the caller. Serializing decoded JSON
    // would round large numbers belonging to other vehicles or future versions.
    #[serde(skip)]
    pub values: Values,
    #[serde(rename = "values")]
    raw_values: Fields,
    #[serde(flatten)]
    other: Fields,
}

fn parse<T: DeserializeOwned>(raw: &RawValue) -> Result<T, ErrorCode> {
    serde_json::from_str(raw.get()).map_err(|_| Unavailable)
}

fn fields(raw: &RawValue) -> Result<Fields, ErrorCode> {
    StateFiles::decode_fields(raw.get().as_bytes()).map_err(|_| Unavailable)
}

fn encode(values: &Values) -> Result<Fields, ErrorCode> {
    values
        .iter()
        .map(|(key, value)| Ok((key.clone(), to_raw_value(value).map_err(|_| Unavailable)?)))
        .collect()
}

fn clean(name: &str) -> Result<String, ErrorCode> {
    if name.chars().any(char::is_control) {
        return Err(InvalidRequest);
    }
    let name = name.split_whitespace().collect::<Vec<_>>().join(" ");
    if name.is_empty() || name.chars().count() > NAME_LIMIT {
        return Err(InvalidRequest);
    }
    Ok(name)
}

fn valid_id(id: &str) -> bool {
    !id.is_empty() && id != DEFAULT_ID && id.trim() == id && !id.chars().any(char::is_control)
}

fn timestamp(now: SystemTime) -> Result<String, ErrorCode> {
    // httpdate formats UTC as "Sun, 06 Nov 1994 08:49:37 GMT" for 1970–9999.
    if now
        .duration_since(UNIX_EPOCH)
        .map_err(|_| Unavailable)?
        .as_secs()
        >= 253_402_300_800
    {
        return Err(Unavailable);
    }
    let date = httpdate::fmt_http_date(now);
    let months = [
        "Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec",
    ];
    let month = months
        .iter()
        .position(|&m| m == &date[8..11])
        .ok_or(Unavailable)?
        + 1;
    Ok(format!(
        "{}-{month:02}-{}T{}+00:00",
        &date[12..16],
        &date[5..7],
        &date[17..25]
    ))
}

impl Profile {
    pub(super) fn git(&self) -> Option<ProfileGit> {
        super::git::read(self.other.get("meta")?)
    }

    fn decode(raw: &RawValue) -> Result<Self, ErrorCode> {
        let mut other = fields(raw)?;
        let id: String = parse(other.remove("id").as_deref().ok_or(Unavailable)?)?;
        let name: String = parse(other.remove("name").as_deref().ok_or(Unavailable)?)?;
        let name = clean(&name).map_err(|_| Unavailable)?;
        let raw_values = fields(other.remove("values").as_deref().ok_or(Unavailable)?)?;
        if !valid_id(&id) || raw_values.is_empty() {
            return Err(Unavailable);
        }
        let values = raw_values
            .iter()
            .map(|(key, raw)| Ok((key.clone(), parse(raw)?)))
            .collect::<Result<Values, ErrorCode>>()?;
        let created_at: String = other
            .remove("created_at")
            .as_deref()
            .map(parse)
            .transpose()?
            .unwrap_or_default();
        let updated_at: String = other
            .remove("updated_at")
            .as_deref()
            .map(parse)
            .transpose()?
            .unwrap_or_default();
        let updated_at = if updated_at.is_empty() {
            created_at.clone()
        } else {
            updated_at
        };
        Ok(Self {
            id,
            name,
            created_at,
            updated_at,
            values,
            raw_values,
            other,
        })
    }
}

impl Store {
    pub(super) fn read(files: &StateFiles) -> Result<Self, ErrorCode> {
        let Some(bytes) = files.read(StateFile::Profiles).map_err(|_| Unavailable)? else {
            return Ok(Self {
                profiles: Vec::new(),
                active: None,
                other: Fields::new(),
            });
        };
        let mut other = StateFiles::decode_fields(&bytes).map_err(|_| Unavailable)?;
        let entries = other.remove("profiles").ok_or(Unavailable)?;
        let entries: Vec<&RawValue> =
            serde_json::from_str(entries.get()).map_err(|_| Unavailable)?;
        if entries.len() > LIMIT {
            return Err(Unavailable);
        }
        let mut ids = HashSet::new();
        let mut profiles = Vec::new();
        for entry in entries {
            let profile = Profile::decode(entry)?;
            if !ids.insert(profile.id.clone()) {
                return Err(Unavailable);
            }
            profiles.push(profile);
        }
        // A marker for a profile that no longer exists is not worth refusing the file.
        let active = other
            .remove("active")
            .and_then(|raw| parse::<String>(&raw).ok())
            .filter(|id| ids.contains(id));
        Ok(Self {
            profiles,
            active,
            other,
        })
    }

    pub(super) fn active(&self) -> Option<&Profile> {
        let id = self.active.as_deref()?;
        self.profiles.iter().find(|p| p.id == id)
    }

    pub(super) fn write(&self, files: &StateFiles) -> Result<(), ErrorCode> {
        let bytes = serde_json::to_vec(self).map_err(|_| Unavailable)?;
        files
            .write(StateFile::Profiles, &bytes)
            .map_err(|_| Unavailable)
    }

    fn unique_name(&self, name: &str, current: Option<usize>) -> Result<String, ErrorCode> {
        let name = clean(name)?;
        // Python allowed duplicate names. Existing profiles can still be edited,
        // renamed or deleted by ID while the user resolves those collisions.
        if current.is_none_or(|i| self.profiles[i].name != name) {
            let lower = name.to_lowercase();
            if self
                .profiles
                .iter()
                .enumerate()
                .any(|(i, p)| Some(i) != current && p.name.to_lowercase() == lower)
            {
                return Err(InvalidRequest);
            }
        }
        Ok(name)
    }

    fn index(&self, id: &str) -> Result<usize, ErrorCode> {
        if !valid_id(id) {
            return Err(InvalidRequest);
        }
        self.profiles
            .iter()
            .position(|p| p.id == id)
            .ok_or(NotFound)
    }

    pub(super) fn create(
        &mut self,
        name: &str,
        values: Values,
        meta: Value,
    ) -> Result<(), ErrorCode> {
        if self.profiles.len() >= LIMIT || values.is_empty() {
            return Err(InvalidRequest);
        }
        let name = self.unique_name(name, None)?;
        // Match uuid.uuid4().hex, including version and variant bits.
        let mut bytes = [0; 16];
        getrandom::fill(&mut bytes).map_err(|_| Unavailable)?;
        bytes[6] = (bytes[6] & 0x0f) | 0x40;
        bytes[8] = (bytes[8] & 0x3f) | 0x80;
        let id = format!("{:032x}", u128::from_be_bytes(bytes));
        if self.profiles.iter().any(|p| p.id == id) {
            return Err(Unavailable);
        }
        let now = timestamp(SystemTime::now())?;
        self.active = Some(id.clone());
        self.profiles.push(Profile {
            id,
            name,
            created_at: now.clone(),
            updated_at: now,
            raw_values: encode(&values)?,
            values,
            other: Fields::from([("meta".into(), to_raw_value(&meta).map_err(|_| Unavailable)?)]),
        });
        Ok(())
    }

    pub(super) fn update(
        &mut self,
        id: &str,
        name: Option<&str>,
        values: Option<Values>,
    ) -> Result<(), ErrorCode> {
        let index = self.index(id)?;
        if (name.is_none() && values.is_none()) || values.as_ref().is_some_and(Values::is_empty) {
            return Err(InvalidRequest);
        }
        let name = name.map(|n| self.unique_name(n, Some(index))).transpose()?;
        let now = timestamp(SystemTime::now())?;
        let profile = &mut self.profiles[index];
        if let Some(values) = values {
            profile.raw_values.extend(encode(&values)?);
            profile.values.extend(values);
        }
        if let Some(name) = name {
            profile.name = name;
        }
        profile.updated_at = now;
        Ok(())
    }

    pub(super) fn delete(&mut self, id: &str) -> Result<(), ErrorCode> {
        let index = self.index(id)?;
        self.profiles.remove(index);
        self.active.take_if(|active| active == id);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn with_files(test: impl FnOnce(&StateFiles)) {
        let root = std::env::temp_dir().join(format!("cw-profiles-{}", getrandom::u64().unwrap()));
        std::fs::create_dir(&root).unwrap();
        let files = StateFiles::open(&root).unwrap();
        test(&files);
        drop(files);
        std::fs::remove_dir_all(root).unwrap();
    }

    fn values() -> Values {
        Values::from([("A".into(), json!(2))])
    }

    #[test]
    fn legacy_name_collisions_and_unknown_fields_survive_edits() {
        with_files(|files| {
            let legacy = r#"{"future":12345678901234567890123,"profiles":[
                {"id":"one","name":"시내","created_at":"2025-01-01T00:00:00+00:00",
                 "meta":{"branch":"old","future":[1,true]},"note":"보존",
                 "values":{"A":1,"Hidden":0.12345678901234567890123}},
                {"id":"two","name":"시내","values":{"A":3}}
            ]}"#;
            files.write(StateFile::Profiles, legacy.as_bytes()).unwrap();
            let mut store = Store::read(files).unwrap();
            assert_eq!(store.profiles[0].updated_at, "2025-01-01T00:00:00+00:00");
            store.update("one", Some("시내"), Some(values())).unwrap();
            store.update("two", Some("외곽"), None).unwrap();
            store.write(files).unwrap();
            let bytes = files.read(StateFile::Profiles).unwrap().unwrap();
            let text = std::str::from_utf8(&bytes).unwrap();
            assert!(text.contains(r#""future":12345678901234567890123"#));
            assert!(text.contains(r#""Hidden":0.12345678901234567890123"#));
            let file: Value = serde_json::from_slice(&bytes).unwrap();
            let first = &file["profiles"][0];
            assert_eq!(first["meta"], json!({"branch":"old","future":[1,true]}));
            assert_eq!(first["note"], "보존");
            assert_eq!(first["created_at"], "2025-01-01T00:00:00+00:00");
            let reopened = Store::read(files).unwrap();
            assert_eq!(reopened.profiles[0].values["A"], 2);
            assert_eq!(reopened.profiles[1].name, "외곽");
            assert_eq!(reopened.profiles[1].values["A"], 3);
        });
    }

    #[test]
    fn corrupt_or_ambiguous_files_are_not_treated_as_empty() {
        with_files(|files| {
            for bytes in [
                "{",
                "{}",
                r#"{"profiles":null}"#,
                r#"{"profiles":[],"profiles":[]}"#,
                r#"{"profiles":[{"id":"one","name":"a","values":{}}]}"#,
                r#"{"profiles":[{"id":"one","name":"a","values":{"A":1,"A":2}}]}"#,
                r#"{"profiles":[{"id":"__default","name":"a","values":{"A":1}}]}"#,
                r#"{"profiles":[{"id":"x","name":"a","values":{"A":1}},{"id":"x","name":"b","values":{"A":2}}]}"#,
            ] {
                files.write(StateFile::Profiles, bytes.as_bytes()).unwrap();
                assert!(matches!(Store::read(files), Err(Unavailable)));
                assert_eq!(
                    files.read(StateFile::Profiles).unwrap().unwrap(),
                    bytes.as_bytes()
                );
            }
        });
    }

    #[test]
    fn mutations_validate_before_editing_and_enforce_limits() {
        assert_eq!(timestamp(UNIX_EPOCH).unwrap(), "1970-01-01T00:00:00+00:00");
        with_files(|files| {
            let mut store = Store::read(files).unwrap();
            assert_eq!(
                store.create("a", Values::new(), json!({})),
                Err(InvalidRequest)
            );
            for name in [" ", "a\nb", &"가".repeat(NAME_LIMIT + 1)] {
                assert_eq!(store.create(name, values(), json!({})), Err(InvalidRequest));
            }
            store.create("  City   A  ", values(), json!({})).unwrap();
            let id = store.profiles[0].id.clone();
            assert_eq!(id.len(), 32);
            assert!(id.bytes().all(|c| c.is_ascii_hexdigit()));
            assert_eq!(&id[12..13], "4");
            assert_eq!(
                store.create("city a", values(), json!({})),
                Err(InvalidRequest)
            );
            assert_eq!(store.delete(DEFAULT_ID), Err(InvalidRequest));
            assert_eq!(store.delete("missing"), Err(NotFound));
            assert_eq!(store.update(&id, None, None), Err(InvalidRequest));
            assert_eq!(
                store.update(&id, Some("changed"), Some(Values::new())),
                Err(InvalidRequest)
            );
            assert_eq!(store.profiles[0].name, "City A");
            for i in 1..LIMIT {
                store.create(&i.to_string(), values(), json!({})).unwrap();
            }
            assert_eq!(store.update(&id, Some("1"), None), Err(InvalidRequest));
            assert_eq!(
                store.create("more", values(), json!({})),
                Err(InvalidRequest)
            );
            assert_ne!(store.active.as_deref(), Some(&*id));
            store.active = Some(id.clone());
            store.delete(&id).unwrap();
            assert_eq!(store.active, None);
            store
                .create(&"가".repeat(NAME_LIMIT), values(), json!({}))
                .unwrap();
            store.write(files).unwrap();
            let saved = Store::read(files).unwrap();
            assert_eq!(saved.profiles.len(), LIMIT);
            assert_eq!(saved.active.as_ref(), Some(&saved.profiles[39].id));
            for marker in ["7", r#""gone""#] {
                let text = format!(r#"{{"active":{marker},"profiles":[]}}"#);
                files.write(StateFile::Profiles, text.as_bytes()).unwrap();
                assert_eq!(Store::read(files).unwrap().active, None);
            }
        });
    }
}
