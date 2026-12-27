//! Public subset of the device web settings. Omitted keys retain their value.
use crate::support::SupportMode;
use serde::{Deserialize, Deserializer, Serialize};

#[derive(Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum WebLanguage {
    #[serde(rename = "")]
    Automatic,
    Ko,
    En,
    Zh,
}

// The schema derive ignores an empty serde rename. The legacy automatic
// language is the empty string on both sides of the wire.
#[cfg(feature = "openapi")]
impl utoipa::ToSchema for WebLanguage {}

#[cfg(feature = "openapi")]
impl utoipa::PartialSchema for WebLanguage {
    fn schema() -> utoipa::openapi::RefOr<utoipa::openapi::schema::Schema> {
        use utoipa::openapi::schema::{ObjectBuilder, Type};
        ObjectBuilder::new()
            .schema_type(Type::String)
            .enum_values(Some(["", "ko", "en", "zh"]))
            .into()
    }
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "lowercase")]
pub enum DisplayMode {
    Normal,
    Fit,
    Crop,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "lowercase")]
pub enum InsightsTab {
    Events,
    Graphs,
    Sensors,
    Advanced,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum DriveLayoutMode {
    #[serde(rename = "area_1")]
    Area1,
    #[serde(rename = "area_2")]
    Area2,
    #[serde(rename = "split")]
    Split,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "snake_case")]
pub enum DriveContent {
    Vision,
    Navigation,
    DriveInsights,
    /// Available only in area 2.
    Mapbox,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum SupportDuration {
    #[serde(rename = "900")]
    Quarter,
    #[serde(rename = "1800")]
    Half,
    #[serde(rename = "3600")]
    Hour,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum SupportTimeout {
    #[serde(rename = "15")]
    Seconds15,
    #[serde(rename = "30")]
    Seconds30,
    #[serde(rename = "60")]
    Seconds60,
    #[serde(rename = "120")]
    Seconds120,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct WebPreferences {
    pub web_language: WebLanguage,
    pub web_sound_enabled: bool,
    /// Decimal string from 0.00 through 1.00.
    pub web_sound_volume: String,
    pub vision_display_mode: DisplayMode,
    pub replay_hud_visible: bool,
    pub replay_insights_tab: InsightsTab,
    pub drive_hud_visible: bool,
    pub carrot_navi_horizontal_mode: DriveLayoutMode,
    pub carrot_navi_horizontal_area_1: DriveContent,
    pub carrot_navi_horizontal_area_2: DriveContent,
    /// Decimal string from 0.30 through 0.70 in steps of 0.05.
    pub carrot_navi_split_ratio: String,
    pub carrot_navi_vertical_mode: DriveLayoutMode,
    pub carrot_navi_vertical_area_1: DriveContent,
    pub carrot_navi_vertical_area_2: DriveContent,
    /// Decimal string from 0.30 through 0.70 in steps of 0.05.
    pub carrot_navi_vertical_split_ratio: String,
    /// The last choices for a remote support session.
    pub support_permission_mode: SupportMode,
    pub support_ttl_seconds: SupportDuration,
    pub support_command_timeout_seconds: SupportTimeout,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct UploadPreference {
    /// A nonblank or malformed override exists under either stored key.
    pub stored: bool,
}

// An omitted field is allowed. A supplied null is never a reset instruction.
fn supplied<'de, T: Deserialize<'de>, D: Deserializer<'de>>(de: D) -> Result<Option<T>, D::Error> {
    T::deserialize(de).map(Some)
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct WebPreferencesPatch {
    #[serde(
        default,
        deserialize_with = "supplied",
        skip_serializing_if = "Option::is_none"
    )]
    #[cfg_attr(feature = "openapi", schema(nullable = false))]
    pub web_language: Option<WebLanguage>,
    #[serde(
        default,
        deserialize_with = "supplied",
        skip_serializing_if = "Option::is_none"
    )]
    #[cfg_attr(feature = "openapi", schema(nullable = false))]
    pub web_sound_enabled: Option<bool>,
    #[serde(
        default,
        deserialize_with = "supplied",
        skip_serializing_if = "Option::is_none"
    )]
    #[cfg_attr(feature = "openapi", schema(nullable = false))]
    pub web_sound_volume: Option<String>,
    #[serde(
        default,
        deserialize_with = "supplied",
        skip_serializing_if = "Option::is_none"
    )]
    #[cfg_attr(feature = "openapi", schema(nullable = false))]
    pub vision_display_mode: Option<DisplayMode>,
    #[serde(
        default,
        deserialize_with = "supplied",
        skip_serializing_if = "Option::is_none"
    )]
    #[cfg_attr(feature = "openapi", schema(nullable = false))]
    pub replay_hud_visible: Option<bool>,
    #[serde(
        default,
        deserialize_with = "supplied",
        skip_serializing_if = "Option::is_none"
    )]
    #[cfg_attr(feature = "openapi", schema(nullable = false))]
    pub replay_insights_tab: Option<InsightsTab>,
    #[serde(
        default,
        deserialize_with = "supplied",
        skip_serializing_if = "Option::is_none"
    )]
    #[cfg_attr(feature = "openapi", schema(nullable = false))]
    pub drive_hud_visible: Option<bool>,
    #[serde(
        default,
        deserialize_with = "supplied",
        skip_serializing_if = "Option::is_none"
    )]
    #[cfg_attr(feature = "openapi", schema(nullable = false))]
    pub carrot_navi_horizontal_mode: Option<DriveLayoutMode>,
    #[serde(
        default,
        deserialize_with = "supplied",
        skip_serializing_if = "Option::is_none"
    )]
    #[cfg_attr(feature = "openapi", schema(nullable = false))]
    pub carrot_navi_horizontal_area_1: Option<DriveContent>,
    #[serde(
        default,
        deserialize_with = "supplied",
        skip_serializing_if = "Option::is_none"
    )]
    #[cfg_attr(feature = "openapi", schema(nullable = false))]
    pub carrot_navi_horizontal_area_2: Option<DriveContent>,
    #[serde(
        default,
        deserialize_with = "supplied",
        skip_serializing_if = "Option::is_none"
    )]
    #[cfg_attr(feature = "openapi", schema(nullable = false))]
    pub carrot_navi_split_ratio: Option<String>,
    #[serde(
        default,
        deserialize_with = "supplied",
        skip_serializing_if = "Option::is_none"
    )]
    #[cfg_attr(feature = "openapi", schema(nullable = false))]
    pub carrot_navi_vertical_mode: Option<DriveLayoutMode>,
    #[serde(
        default,
        deserialize_with = "supplied",
        skip_serializing_if = "Option::is_none"
    )]
    #[cfg_attr(feature = "openapi", schema(nullable = false))]
    pub carrot_navi_vertical_area_1: Option<DriveContent>,
    #[serde(
        default,
        deserialize_with = "supplied",
        skip_serializing_if = "Option::is_none"
    )]
    #[cfg_attr(feature = "openapi", schema(nullable = false))]
    pub carrot_navi_vertical_area_2: Option<DriveContent>,
    #[serde(
        default,
        deserialize_with = "supplied",
        skip_serializing_if = "Option::is_none"
    )]
    #[cfg_attr(feature = "openapi", schema(nullable = false))]
    pub carrot_navi_vertical_split_ratio: Option<String>,
    #[serde(
        default,
        deserialize_with = "supplied",
        skip_serializing_if = "Option::is_none"
    )]
    #[cfg_attr(feature = "openapi", schema(nullable = false))]
    pub support_permission_mode: Option<SupportMode>,
    #[serde(
        default,
        deserialize_with = "supplied",
        skip_serializing_if = "Option::is_none"
    )]
    #[cfg_attr(feature = "openapi", schema(nullable = false))]
    pub support_ttl_seconds: Option<SupportDuration>,
    #[serde(
        default,
        deserialize_with = "supplied",
        skip_serializing_if = "Option::is_none"
    )]
    #[cfg_attr(feature = "openapi", schema(nullable = false))]
    pub support_command_timeout_seconds: Option<SupportTimeout>,
}
