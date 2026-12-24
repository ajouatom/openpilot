use crate::settings::{SettingText, SettingValue};
use serde::{Deserialize, Serialize};

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct BackupQr {
    pub payload: String,
    pub count: usize,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct BackupInput {
    pub payload: String,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct BackupLabel {
    pub title: SettingText,
    pub default: SettingValue,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub display_unit: Option<String>,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct BackupChange {
    pub key: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub label: Option<BackupLabel>,
    pub current: String,
    pub value: String,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct BackupPreview {
    /// Present only when the comparison is bound to writable Params.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub revision: Option<String>,
    pub changes: Vec<BackupChange>,
    pub same: usize,
    pub skipped: Vec<String>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct BackupRestore {
    pub payload: String,
    pub keys: Vec<String>,
    pub expected_revision: String,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct PreviousBackup {
    pub values: std::collections::BTreeMap<String, String>,
}
