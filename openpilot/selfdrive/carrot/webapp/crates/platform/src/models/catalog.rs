use super::{Choice, DEFAULT_EXTERNAL, Directory, Inventory, JETSON_ONLY, ReadError, json};
use serde::Deserialize;
use serde_json::Value;
use std::collections::BTreeMap;

// Same filename alphabet, lowercase hashes and size bound as big_model.py.
pub(super) const MAX_MODEL_SIZE: u64 = 4 * 1024 * 1024 * 1024;

pub(super) fn valid_id(id: &str) -> bool {
    (1..=128).contains(&id.len())
        && !matches!(id, "." | "..")
        && id
            .bytes()
            .all(|c| c.is_ascii_alphanumeric() || b"._-".contains(&c))
}

pub(super) fn valid_sha(hash: &str) -> bool {
    hash.len() == 64
        && hash
            .bytes()
            .all(|c| c.is_ascii_hexdigit() && !c.is_ascii_uppercase())
}

#[derive(Debug, Clone, Deserialize, PartialEq, Eq)]
pub(super) struct Manifest {
    pub model_id: String,
    pub filename: String,
    pub size: u64,
    pub sha256: String,
}

impl Manifest {
    pub fn valid(&self) -> bool {
        valid_id(&self.model_id)
            && valid_id(&self.filename)
            && self
                .filename
                .rsplit_once('.')
                .is_some_and(|(stem, ext)| !stem.is_empty() && matches!(ext, "pkl" | "onnx"))
            && (1..=MAX_MODEL_SIZE).contains(&self.size)
            && valid_sha(&self.sha256)
    }

    pub fn cache_filename(&self) -> String {
        let (stem, suffix) = self.filename.rsplit_once('.').expect("validated manifest");
        format!("{stem}-{}.{suffix}", &self.sha256[..16])
    }
}

#[derive(Debug, Deserialize)]
pub(super) struct Entry {
    pub name: String,
    #[serde(default)]
    pub retired: bool,
    pub egpu: Manifest,
    pub jetson_spec: String,
}

pub(super) fn load(dir: &Directory) -> Result<BTreeMap<String, Entry>, ReadError> {
    let entries: BTreeMap<String, Entry> = json(dir, "catalog.json", 512 * 1024)?;
    if entries.len() > 128 {
        return Err(ReadError::TooLarge);
    }
    if entries
        .get(DEFAULT_EXTERNAL)
        .is_none_or(|entry| entry.retired)
    {
        return Err(ReadError::Malformed);
    }
    for (id, entry) in &entries {
        if !valid_id(id)
            || entry.name.trim().is_empty()
            || entry.name.len() > 256
            || entry.name.contains(char::is_control)
            || !valid_id(&entry.jetson_spec)
            || !entry.jetson_spec.ends_with(".json")
            || !entry.egpu.valid()
        {
            return Err(ReadError::Malformed);
        }
    }
    Ok(entries)
}

#[derive(Deserialize)]
struct JetsonSpec {
    sha256: String,
    input_shapes: BTreeMap<String, Value>,
}

fn cache_size(storage: Option<&Directory>, name: &str) -> Result<Option<u64>, ReadError> {
    match storage.map(|dir| dir.open_regular(name)) {
        None | Some(Err(ReadError::MissingFile)) => Ok(None),
        Some(Ok((_, metadata))) => Ok(Some(metadata.len())),
        Some(Err(error)) => Err(error),
    }
}

impl Entry {
    pub fn choice(
        self,
        id: String,
        catalog: &Directory,
        storage: Option<&Directory>,
        inventory: Option<&Inventory>,
    ) -> Result<Choice, ReadError> {
        let spec: JetsonSpec = json(catalog, &self.jetson_spec, 64 * 1024)?;
        if !valid_sha(&spec.sha256) {
            return Err(ReadError::Malformed);
        }
        let shapes = spec.input_shapes;
        let jetson_only = JETSON_ONLY.contains(&id.as_str());
        let noo = jetson_only
            || (shapes.get("nav_map") == Some(&serde_json::json!([1, 1, 256, 256]))
                && shapes.get("navigation") == Some(&serde_json::json!([1, 47])));
        let filename = self.egpu.cache_filename();
        let downloaded = cache_size(storage, &filename)? == Some(self.egpu.size);
        let partial_bytes = cache_size(storage, &format!("{filename}.part"))?.unwrap_or_default();
        Ok(Choice {
            id,
            name: self.name,
            noo,
            jetson_only,
            size: Some(self.egpu.size),
            downloaded,
            partial_bytes,
            jetson_bytes: inventory.and_then(|host| host.models.get(&spec.sha256).copied()),
        })
    }
}
