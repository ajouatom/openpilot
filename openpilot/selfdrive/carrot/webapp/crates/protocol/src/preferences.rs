//! Public subset of the device web settings. Omitted keys retain their value.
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
#[serde(deny_unknown_fields)]
pub struct WebPreferences {
    pub web_language: WebLanguage,
    pub web_sound_enabled: bool,
    /// Decimal string from 0.00 through 1.00.
    pub web_sound_volume: String,
    pub vision_display_mode: DisplayMode,
    pub replay_hud_visible: bool,
    pub replay_insights_tab: InsightsTab,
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
}
