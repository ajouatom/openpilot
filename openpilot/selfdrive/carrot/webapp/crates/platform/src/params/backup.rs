use super::{Params, ReadError};

const MAX_BACKUP_VALUE: u64 = 4096;

/// Driving research is opt-in. Only the person using this web may turn it on, so
/// no backup, profile, assistant or bulk action may carry it.
pub const RESEARCH_MODE: &str = "CarrotResearchMode";

/// Applies to old backup files as well, even for keys that have no current default.
pub const BACKUP_EXCLUDED: &[&str] = &[
    "DriverMonitoringSessionDisabled",
    "JetsonLegacyUpdatePending",
    "DriverMonitoringEnabled",
    "ModelVSignalDecel",
    RESEARCH_MODE,
    // Keep the device's route sequence and updater progress across settings restores.
    "RouteCount",
    "LastUpdateRouteCount",
    "UptimeOnroad",
    "UptimeOffroad",
    "LastUpdateUptimeOnroad",
];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BackupKind {
    Bool,
    Int,
    Float,
    Text,
}

/// Only the generated table can supply fields. Do not accept arbitrary Params names.
#[derive(Debug)]
#[non_exhaustive]
pub struct BackupField {
    pub name: &'static str,
    pub kind: BackupKind,
    pub default: &'static str,
}

// Keep excluded names for QR fingerprints and short-code collision resolution.
include!(concat!(env!("OUT_DIR"), "/backup_keys.rs"));

impl BackupField {
    pub fn excluded(&self) -> bool {
        BACKUP_EXCLUDED.contains(&self.name)
    }

    fn decode(&self, bytes: &[u8]) -> Option<String> {
        if bytes.is_empty() {
            return None;
        }
        let text = std::str::from_utf8(bytes).ok();
        match self.kind {
            // params_pyx treats only the single byte '1' as true.
            BackupKind::Bool => Some(u8::from(bytes == b"1").to_string()),
            BackupKind::Int => Some(text?.trim().parse::<i64>().ok()?.to_string()),
            BackupKind::Float => {
                let number = text?.trim().parse::<f64>().ok()?;
                number.is_finite().then(|| format!("{number:?}"))
            }
            BackupKind::Text => text.map(str::to_owned),
        }
    }
}

impl Params {
    /// Legacy backups use the branch default for missing, empty or unparseable values.
    /// Propagate I/O, size and path failures so a failed read cannot look like a backup.
    pub fn backup_value(&self, field: &BackupField) -> Result<String, ReadError> {
        if field.excluded() {
            return Err(ReadError::InvalidPath);
        }
        let value = match self.value(field.name, MAX_BACKUP_VALUE) {
            Ok(bytes) => field.decode(&bytes),
            Err(ReadError::MissingKey) => None,
            Err(error) => return Err(error),
        };
        Ok(value.unwrap_or_else(|| field.default.to_owned()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;

    #[test]
    fn backup_uses_defaults_without_writing_or_exporting_exclusions() {
        let prefix = format!("carrot-backup-{:016x}", getrandom::u64().unwrap());
        let root = std::env::temp_dir().join(&prefix);
        fs::create_dir(&root).unwrap();
        let params = Params::open(&std::env::temp_dir(), &prefix).unwrap();
        assert!(
            BACKUP_FIELDS
                .windows(2)
                .all(|pair| pair[0].name < pair[1].name)
        );
        for field in BACKUP_FIELDS {
            let value = params.backup_value(field);
            if field.excluded() {
                assert_eq!(value, Err(ReadError::InvalidPath));
            } else {
                assert_eq!(value.unwrap(), field.default);
            }
        }
        assert_eq!(fs::read_dir(&root).unwrap().count(), 0);
        for (kind, raw, expected) in [
            (BackupKind::Bool, "1", Some("1")),
            (BackupKind::Bool, "true", Some("0")),
            (BackupKind::Int, " +007 ", Some("7")),
            (BackupKind::Int, "bad", None),
            (BackupKind::Float, "2.50", Some("2.5")),
            (BackupKind::Float, "NaN", None),
            (BackupKind::Text, "", None),
            (BackupKind::Text, "한글", Some("한글")),
        ] {
            // The registered float defaults are device counters: exercise the decoding
            // without assuming the catalog exports a field of each kind.
            let field = BackupField {
                name: "TestSetting",
                kind,
                default: "0",
            };
            fs::write(root.join(field.name), raw).unwrap();
            assert_eq!(
                params.backup_value(&field).unwrap(),
                expected.unwrap_or(field.default)
            );
        }
        let field = BACKUP_FIELDS.iter().find(|f| !f.excluded()).unwrap();
        fs::write(
            root.join(field.name),
            vec![0; MAX_BACKUP_VALUE as usize + 1],
        )
        .unwrap();
        assert_eq!(params.backup_value(field), Err(ReadError::TooLarge));
        fs::remove_dir_all(root).unwrap();
    }
}
