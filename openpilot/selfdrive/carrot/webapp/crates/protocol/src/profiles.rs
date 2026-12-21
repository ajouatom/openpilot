//! Saved profiles and explicit selection. Applying never takes values from the browser.
use crate::settings::SettingValue;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct ProfileIndex {
    pub revision: String,
    pub profiles: Vec<ProfileInfo>,
    pub can_manage: bool,
    pub limit: usize,
    pub name_limit: usize,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct ProfileInfo {
    pub id: String,
    pub name: String,
    pub updated_at: String,
    /// True for matching values, not evidence that an apply action ran.
    pub matches: bool,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct ProfileDetail {
    pub revision: String,
    pub id: String,
    pub name: String,
    pub current: BTreeMap<String, SettingValue>,
    pub values: BTreeMap<String, SettingValue>,
    pub skipped: usize,
}

#[derive(Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "snake_case")]
pub enum ProfileAction {
    Create,
    Edit,
    Rename,
    Overwrite,
    Delete,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct ProfileMutation {
    pub expected_revision: String,
    pub action: ProfileAction,
    pub id: Option<String>,
    pub name: Option<String>,
    pub values: Option<BTreeMap<String, SettingValue>>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct ApplyProfile {
    pub expected_revision: String,
    pub id: String,
    pub keys: Vec<String>,
}
