//! Upload plans bind one catalog selection and one server configuration.
use crate::jobs::Job;
use serde::{Deserialize, Serialize};

#[derive(Deserialize, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct UploadTarget {
    pub origin: String,
    pub default_origin: String,
    pub stored: bool,
    pub managed: bool,
    pub revision: String,
}

#[derive(Deserialize, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct UploadChange {
    pub address: String,
    pub revision: String,
}

#[derive(Deserialize, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct UploadTest {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub address: Option<String>,
}

#[derive(Deserialize, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct UploadSelection {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub route: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub revision: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub all: Option<bool>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ids: Option<Vec<String>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub recent: Option<usize>,
    pub include_all: bool,
}

#[derive(Deserialize, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct UploadSegmentInfo {
    pub segment: String,
    pub files: usize,
    pub bytes: u64,
    /// File names in the segment folder that this transfer includes.
    #[serde(default)]
    pub names: Vec<String>,
}

/// Files actually selected, excluding ineligible segments.
#[derive(Default, Deserialize, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct UploadFileCounts {
    pub qcamera: usize,
    pub rlog: usize,
    pub other: usize,
}

#[derive(Deserialize, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct UploadPreview {
    pub stamp: String,
    pub target: String,
    pub segments: Vec<UploadSegmentInfo>,
    pub file_counts: UploadFileCounts,
}

#[derive(Deserialize, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct UploadStart {
    pub key: String,
    pub selection: UploadSelection,
    pub stamp: String,
}

#[derive(Deserialize, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct UploadRetry {
    pub key: String,
}

#[derive(Deserialize, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct UploadDetails {
    pub job: Job,
    pub target: String,
    pub bytes: u64,
    pub total_bytes: u64,
    /// Recent payload throughput, available only while the transfer is running.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bytes_per_second: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub completed: Option<bool>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub notified: Option<bool>,
    /// The result as people paste it into the support channel, once the transfer ended.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub share_text: Option<String>,
    pub failed: Vec<String>,
    pub retryable: bool,
    #[serde(default)]
    pub include_all: bool,
    /// What the job sends, in transfer order.
    #[serde(default)]
    pub segments: Vec<UploadSegmentInfo>,
}
