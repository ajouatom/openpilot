use super::{
    MAX_CAR_PARAMS, Params, SettingsWriter, WriteError,
    storage::{replace, version},
    valid_setting_text, vehicle_from_cp,
};
use crate::ReadError;
use std::{collections::BTreeSet, path::Path};
#[cfg(test)]
use {super::storage::lock, crate::Directory};

const SELECTED: &str = "CarSelected3";
const MAX_NAME: u64 = 256;
const MAX_LIST: u64 = 64 * 1024;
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
        for key in SUPPORTED {
            let Ok(bytes) = self.value(key, MAX_LIST) else {
                continue;
            };
            let Ok(text) = std::str::from_utf8(&bytes) else {
                continue;
            };
            for name in text.lines().map(str::trim).filter(|s| document_name(s)) {
                names.insert(name.to_owned());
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
