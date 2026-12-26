use super::{
    MAX_CAR_PARAMS, Params, SettingsWriter, WriteError,
    storage::{replace, version},
    valid_setting_text, vehicle_from_cp,
};
use crate::ReadError;
use rustix::fs::Dir;
use std::{collections::BTreeSet, path::Path};
#[cfg(test)]
use {super::storage::lock, crate::Directory};

const SELECTED: &str = "CarSelected3";
const MAX_NAME: u64 = 256;
const MAX_LIST: u64 = 64 * 1024;
const MAX_EXTRA_LISTS: usize = 8;
const MAX_DIRECTORY_ENTRIES: usize = 4096;
// manager.write_supported_cars_files writes one document name per line.
const SUPPORTED: &[&str] = &[
    "SupportedCars",
    "SupportedCars_gm",
    "SupportedCars_toyota",
    "SupportedCars_mazda",
    "SupportedCars_ford",
    "SupportedCars_vw",
    "SupportedCars_tesla",
];

#[derive(Debug, PartialEq, Eq)]
pub struct VehicleSelection {
    pub selected: Option<String>,
    pub fingerprint: Option<String>,
    pub version: String,
}

fn placeholder(text: &str) -> bool {
    text == "-" || text.eq_ignore_ascii_case("MOCK")
}

fn document_name(text: &str) -> bool {
    text.len() as u64 <= MAX_NAME
        && text == text.trim()
        && text.contains(' ')
        && valid_setting_text(text)
}

impl Params {
    // Older devices can have additional SupportedCars_<brand> lists. Keep the
    // manager's own keys independent of discovery limits and directory errors.
    fn extra_car_lists(&self) -> BTreeSet<String> {
        let mut keys = BTreeSet::new();
        let Ok(entries) = Dir::read_from(&self.0.0) else {
            return keys;
        };
        for entry in entries.take(MAX_DIRECTORY_ENTRIES).flatten() {
            let Ok(key) = entry.file_name().to_str() else {
                continue;
            };
            let Some(brand) = key.strip_prefix("SupportedCars_") else {
                continue;
            };
            if !brand.is_empty()
                && brand.bytes().all(|b| b.is_ascii_alphanumeric())
                && !SUPPORTED.contains(&key)
            {
                keys.insert(key.to_owned());
                if keys.len() > MAX_EXTRA_LISTS {
                    keys.pop_last();
                }
            }
        }
        keys
    }

    /// The installer and Android discovery need CarName itself, even if it is not a
    /// recognized platform. Never fall back to a cached fingerprint here.
    pub fn car_name(&self) -> Result<Option<String>, ReadError> {
        let bytes = match self.value("CarName", MAX_NAME) {
            Ok(bytes) => bytes,
            Err(ReadError::MissingKey) => return Ok(None),
            Err(error) => return Err(error),
        };
        let name = String::from_utf8(bytes).map_err(|_| ReadError::Malformed)?;
        if name.contains(char::is_control) {
            return Err(ReadError::Malformed);
        }
        Ok(Some(name))
    }

    fn selected_car(&self) -> Result<(Option<String>, String), ReadError> {
        let (bytes, meta) = match self.value_with_metadata(SELECTED, MAX_NAME) {
            Ok(value) => value,
            // Distinct from every file version, even a persisted default.
            Err(ReadError::MissingKey) => return Ok((None, "missing".into())),
            Err(error) => return Err(error),
        };
        let name = std::str::from_utf8(&bytes).map_err(|_| ReadError::Malformed)?;
        if !valid_setting_text(name) || name != name.trim() {
            return Err(ReadError::Malformed);
        }
        let selected = (!placeholder(name)).then(|| name.to_owned());
        Ok((selected, version(&meta, &bytes)))
    }

    fn fingerprint(&self) -> Option<String> {
        // car_helpers writes CarName before CP. An explicit MOCK supersedes stale CP.
        let model = match self.value("CarName", MAX_NAME) {
            Ok(bytes) => String::from_utf8(bytes).ok()?,
            Err(ReadError::MissingKey) => {
                let cp = self
                    .value("CarParamsPersistent", MAX_CAR_PARAMS as u64)
                    .ok()?;
                vehicle_from_cp(&cp)?.2
            }
            Err(_) => return None,
        };
        let model = model.trim();
        (super::valid_key(model) && !placeholder(model)).then(|| model.to_ascii_uppercase())
    }

    pub fn vehicle_selection(&self) -> Result<VehicleSelection, ReadError> {
        let (selected, version) = self.selected_car()?;
        Ok(VehicleSelection {
            selected,
            fingerprint: self.fingerprint(),
            version,
        })
    }

    /// These lists are discovery hints. They do not grant permission to select a model.
    pub fn supported_cars(&self) -> Vec<String> {
        let mut names = BTreeSet::new();
        let extra = self.extra_car_lists();
        for key in SUPPORTED
            .iter()
            .copied()
            .chain(extra.iter().map(String::as_str))
        {
            let Ok(bytes) = self.value(key, MAX_LIST) else {
                continue;
            };
            for line in bytes.split(|&b| b == b'\n') {
                let Ok(text) = std::str::from_utf8(line) else {
                    continue;
                };
                let Some((make, model)) = text.trim().split_once(' ') else {
                    continue;
                };
                let name = format!("{make} {}", model.trim_start());
                if document_name(&name) {
                    names.insert(name);
                }
            }
        }
        names.into_iter().collect()
    }

    /// The caller resolves an exact document name in the native selectable catalog.
    /// Only the manual selection is writable. The fingerprint is owned by card.
    pub fn select_vehicle(
        root: &Path,
        prefix: &str,
        expected_version: &str,
        name: &str,
    ) -> Result<VehicleSelection, WriteError> {
        if !document_name(name) {
            return Err(WriteError::Forbidden);
        }
        SettingsWriter::open(root, prefix)?.select_vehicle(expected_version, name)
    }
}

impl SettingsWriter {
    /// Reuse the existing native lock when selection is part of first setup.
    pub fn select_vehicle(
        &self,
        expected_version: &str,
        name: &str,
    ) -> Result<VehicleSelection, WriteError> {
        if !document_name(name) {
            return Err(WriteError::Forbidden);
        }
        let params = self.params();
        if params.selected_car()?.1 != expected_version {
            return Err(WriteError::Conflict);
        }
        replace(&self.root, &params.0, SELECTED, name)?;
        let saved = params.vehicle_selection()?;
        if saved.selected.as_deref() != Some(name) {
            return Err(WriteError::Unavailable);
        }
        Ok(saved)
    }
}

#[cfg(test)]
mod tests;
