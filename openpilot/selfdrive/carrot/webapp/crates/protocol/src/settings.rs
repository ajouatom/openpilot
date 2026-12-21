//! The catalog defines defaults. Only successful reads appear in values.
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SettingsSnapshot {
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub is_metric: Option<bool>,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub vehicle_brand: Option<String>,
    pub ray_pedal_control: bool,
    pub max_gap_levels: u8,
    pub categories: Vec<SettingCategory>,
    pub items: BTreeMap<String, SettingItem>,
    pub values: BTreeMap<String, SettingValue>,
}

#[derive(Clone, Deserialize, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SettingText {
    pub ko: String,
    pub en: String,
    pub zh: String,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SettingCategory {
    pub id: String,
    pub labels: SettingText,
    pub groups: Vec<SettingGroup>,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SettingGroup {
    pub id: String,
    pub labels: SettingText,
    pub count: usize,
    pub sections: Vec<SettingSection>,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SettingSection {
    pub id: String,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub labels: Option<SettingText>,
    pub items: Vec<String>,
}

#[derive(Clone, Deserialize, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(untagged)]
pub enum SettingValue {
    Number(i64),
    Text(String),
}

#[derive(Clone, Deserialize, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SettingOptions {
    pub ko: Vec<String>,
    pub en: Vec<String>,
    pub zh: Vec<String>,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SettingItem {
    pub title: SettingText,
    pub description: SettingText,
    #[serde(flatten)]
    pub spec: SettingSpec,
}

#[derive(Clone, Deserialize, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SettingSpec {
    pub default: SettingValue,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub min: Option<i64>,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub nonzero_min: Option<i64>,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub max: Option<i64>,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub unit: Option<i64>,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub display_unit: Option<String>,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub control: Option<String>,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub options: Option<SettingOptions>,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub detail_parent: Option<String>,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub detail_section: Option<String>,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub zero_label: Option<SettingText>,
    #[serde(default)]
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub search_only: bool,
    #[serde(default)]
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub unit_sentinels: Vec<i64>,
}
