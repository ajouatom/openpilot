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
    /// Only editable values have a version. Omitted on a read-only host.
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    #[cfg_attr(feature = "openapi", schema(required = false))]
    pub versions: BTreeMap<String, String>,
    /// Positions in the device's multiplier cycle. Missing entries use index zero.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub unit_indices: Option<BTreeMap<String, u8>>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub unit_cycle: Option<Vec<u8>>,
    /// Only catalog entries visible to this vehicle, in saved order.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub favorites: Option<Vec<String>>,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    #[cfg_attr(feature = "openapi", schema(required = false))]
    pub can_customize: bool,
    /// The profile applied or saved last. Omitted when profiles cannot be read.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub profile: Option<ActiveProfile>,
    /// When a damaged change log was set aside and a new one started.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub history_restarted: Option<u64>,
}

#[derive(Debug, PartialEq, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct ActiveProfile {
    pub id: String,
    /// Empty for the built-in defaults.
    pub name: String,
    /// False after a setting covered by the profile was changed.
    pub matches: bool,
}

#[derive(Debug, Clone, PartialEq, Deserialize, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SettingChange {
    pub name: String,
    pub prev: SettingValue,
    pub next: SettingValue,
    pub source: String,
    /// Unix seconds. External changes use the time they were observed.
    pub ts: u64,
}

#[derive(Debug, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum Comparison {
    Missing,
    Incompatible,
    Same,
    Different,
    Unavailable,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SettingsAudit {
    pub fingerprint: String,
    pub count: usize,
    /// Revision of the vehicle, current values and the saved baseline together.
    pub revision: String,
    pub comparison: Comparison,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub baseline_ts: Option<u64>,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub baseline_code: Option<String>,
    pub can_save: bool,
    pub differences: Vec<SettingChange>,
}

#[derive(Debug, Clone, Copy, PartialEq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum HistoryFault {
    /// The record is cut off or is not a record.
    Unreadable,
    /// The record does not follow the one before it.
    Unlinked,
    /// The record no longer matches its own checksum.
    Altered,
}

#[derive(Debug, Clone, PartialEq, Deserialize, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct HistoryCheck {
    /// Records confirmed before the first fault, or all of them.
    pub checked: usize,
    /// Position of the first faulty record, counted from one.
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub broken_at: Option<usize>,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub reason: Option<HistoryFault>,
}

/// An earlier log that failed its check. The file itself was kept.
#[derive(Debug, Clone, PartialEq, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct HistoryRestart {
    pub ts: u64,
    pub check: HistoryCheck,
}

#[derive(Debug, PartialEq, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SettingsHistory {
    /// Changes for this vehicle, newest first.
    pub changes: Vec<SettingChange>,
    /// Matching changes before the limit.
    pub total: usize,
    /// Every source recorded for this vehicle, regardless of the filter.
    pub sources: Vec<String>,
    /// The whole current log, including records of other vehicles.
    pub check: HistoryCheck,
    pub restarts: Vec<HistoryRestart>,
    /// False if a change seen just now could not be recorded.
    pub recorded: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SaveBaseline {
    pub expected_revision: String,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct FavoritePatch {
    pub name: String,
    pub favorite: bool,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SettingFavorites {
    pub favorites: Vec<String>,
}

/// A single conditional update. The server selects the allowed keys.
#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SettingPatch {
    pub name: String,
    pub expected_version: String,
    pub value: SettingValue,
    /// How the value was chosen, for the change history. Typed values omit it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<EditSource>,
}

#[derive(Debug, Clone, Copy, PartialEq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum EditSource {
    Undo,
    ResetDefaults,
    Popular,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SavedSetting {
    pub name: String,
    pub value: SettingValue,
    pub version: String,
    /// The value was verified. Do not retry it to repair a missing history entry.
    pub history_failed: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SettingUnitPatch {
    pub name: String,
    pub index: u8,
    pub expected_index: u8,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SavedSettingUnit {
    pub name: String,
    pub index: u8,
}

/// A one-time browser import. The device always wins on existing keys.
#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SettingUnitImport {
    pub units: BTreeMap<String, u8>,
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

#[derive(Debug, Clone, PartialEq, Deserialize, Serialize)]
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
    /// `high` or `medium` when the catalog marks a setting for extra care.
    #[serde(default)]
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub risk: Option<String>,
    /// Settings that act together with this one. Some may be hidden on this vehicle.
    #[serde(default)]
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub related: Vec<String>,
}
