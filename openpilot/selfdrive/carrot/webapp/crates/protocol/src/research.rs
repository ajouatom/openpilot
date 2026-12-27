use serde::{Deserialize, Serialize};

/// Pooled counts and error totals. Unknown fields are refused, so nothing else can leave the device.
#[derive(Debug, Deserialize, Serialize, PartialEq, Eq)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct SteeringSummary {
    pub schema: String,
    pub scale: u32,
    pub fields: Vec<String>,
    pub horizons_ms: Vec<u32>,
    pub groups: Vec<String>,
    /// One row for each horizon and group, with a column for each field.
    pub totals: Vec<Vec<u64>>,
}
