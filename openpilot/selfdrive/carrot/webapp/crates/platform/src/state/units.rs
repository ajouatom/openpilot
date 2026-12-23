use super::{Fields, StateFile, StateFiles};
use crate::ReadError;
use serde_json::value::to_raw_value;
use std::collections::{BTreeMap, BTreeSet};

const MAX_ENTRIES: usize = 400;
// The legacy format omits ×1 from "units". Keep explicit resets separate so
// another browser's delayed one-time import cannot restore a stale preference.
const RESETS: &str = "unit_resets";

fn resets(fields: &Fields) -> Result<BTreeSet<String>, ReadError> {
    match fields.get(RESETS) {
        None => Ok(BTreeSet::new()),
        Some(raw) => serde_json::from_str(raw.get()).map_err(|_| ReadError::Malformed),
    }
}

// Persist indices, not factors. Keep the order of the legacy UNIT_CYCLE.
const MAX_INDEX: u8 = (StateFiles::UNIT_CYCLE.len() - 1) as u8;

impl StateFiles {
    pub const UNIT_CYCLE: [u8; 6] = [1, 2, 5, 10, 50, 100];

    pub fn unit_indices(&self) -> Result<BTreeMap<String, u8>, ReadError> {
        Ok(self.unit_fields()?.0)
    }

    fn unit_fields(&self) -> Result<(BTreeMap<String, u8>, Fields), ReadError> {
        let Some(bytes) = self.read(StateFile::UnitIndices)? else {
            return Ok((BTreeMap::new(), Fields::new()));
        };
        let mut fields = Self::decode_fields(&bytes)?;
        let raw = fields.remove("units").ok_or(ReadError::Malformed)?;
        let entries = Self::decode_fields(raw.get().as_bytes())?;
        if entries.len() > MAX_ENTRIES {
            return Err(ReadError::TooLarge);
        }
        let mut units = BTreeMap::new();
        for (name, value) in entries {
            let index: u8 = serde_json::from_str(value.get()).map_err(|_| ReadError::Malformed)?;
            if name.is_empty() || name.trim() != name || index > MAX_INDEX {
                return Err(ReadError::Malformed);
            }
            if index != 0 {
                units.insert(name, index);
            }
        }
        Ok((units, fields))
    }

    /// The caller validates catalog visibility and indices. For a valid patch,
    /// InvalidPatch means this key changed since the caller read it.
    pub fn set_unit_index(
        &self,
        name: &str,
        index: u8,
        expected: u8,
    ) -> Result<BTreeMap<String, u8>, ReadError> {
        if name.is_empty() || name.trim() != name || index > MAX_INDEX || expected > MAX_INDEX {
            return Err(ReadError::InvalidPatch);
        }
        let (mut units, mut fields) = self.unit_fields()?;
        if units.get(name).copied().unwrap_or_default() != expected {
            return Err(ReadError::InvalidPatch);
        }
        let mut defaults = resets(&fields)?;
        if index == 0 {
            units.remove(name);
            defaults.insert(name.to_owned());
        } else {
            defaults.remove(name);
            units.insert(name.to_owned(), index);
        }
        if units.len() > MAX_ENTRIES || defaults.len() > MAX_ENTRIES {
            return Err(ReadError::TooLarge);
        }
        if defaults.is_empty() {
            fields.remove(RESETS);
        } else {
            fields.insert(
                RESETS.into(),
                to_raw_value(&defaults).map_err(|_| ReadError::Io)?,
            );
        }
        self.write_units(&units, fields)?;
        Ok(units)
    }

    /// Merge under the existing state lock. Repeating a lost request must not
    /// overwrite a multiplier the owner has already set on another browser.
    pub fn import_unit_indices(
        &self,
        incoming: &mut BTreeMap<String, u8>,
    ) -> Result<(), ReadError> {
        let (mut units, fields) = self.unit_fields()?;
        let before = units.len();
        let defaults = resets(&fields)?;
        for (name, &index) in incoming.iter() {
            if name.is_empty() || name.trim() != name || !(1..=MAX_INDEX).contains(&index) {
                return Err(ReadError::InvalidPatch);
            }
            if !defaults.contains(name) {
                units.entry(name.clone()).or_insert(index);
            }
        }
        if units.len() > MAX_ENTRIES {
            return Err(ReadError::TooLarge);
        }
        if units.len() != before {
            self.write_units(&units, fields)?;
        }
        let (saved, fields) = self.unit_fields()?;
        let defaults = resets(&fields)?;
        for (name, index) in incoming {
            *index = match saved.get(name) {
                Some(&current) => current,
                None if defaults.contains(name) => 0,
                None => return Err(ReadError::Io),
            };
        }
        Ok(())
    }

    fn write_units(
        &self,
        units: &BTreeMap<String, u8>,
        mut fields: Fields,
    ) -> Result<(), ReadError> {
        fields.insert(
            "units".into(),
            to_raw_value(units).map_err(|_| ReadError::Io)?,
        );
        let bytes = serde_json::to_vec(&fields).map_err(|_| ReadError::Io)?;
        self.write(StateFile::UnitIndices, &bytes)
    }
}
