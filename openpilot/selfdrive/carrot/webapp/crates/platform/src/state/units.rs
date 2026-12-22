use super::{Fields, StateFile, StateFiles};
use crate::ReadError;
use serde_json::value::to_raw_value;
use std::collections::BTreeMap;

const MAX_ENTRIES: usize = 400;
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
        if index == 0 {
            units.remove(name);
        } else {
            units.insert(name.to_owned(), index);
            if units.len() > MAX_ENTRIES {
                return Err(ReadError::TooLarge);
            }
        }
        fields.insert(
            "units".into(),
            to_raw_value(&units).map_err(|_| ReadError::Io)?,
        );
        let bytes = serde_json::to_vec(&fields).map_err(|_| ReadError::Io)?;
        self.write(StateFile::UnitIndices, &bytes)?;
        Ok(units)
    }
}
