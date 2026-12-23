//! Shared notification and history records, without commands, payloads or logs.
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "snake_case")]
pub enum JobKind {
    Diagnostics,
    LogUpload,
    GitUpdate,
    AssistantTools,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "snake_case")]
pub enum JobStatus {
    /// Accepted by the host, awaiting the worker's turn.
    Queued,
    Running,
    CancelRequested,
    /// The worker declined cancellation and is still running.
    CancelRefused,
    Succeeded,
    PartialFailure,
    Failed,
    Canceled,
    /// The final outcome is unknown. Verify the operation before retrying.
    Interrupted,
}

impl JobStatus {
    pub fn is_active(self) -> bool {
        matches!(
            self,
            Self::Queued | Self::Running | Self::CancelRequested | Self::CancelRefused
        )
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
#[serde(rename_all = "snake_case", tag = "action")]
pub enum JobNotice {
    SettingsCopied { count: u32 },
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct Job {
    pub job_id: String,
    /// Correlates the original submission within its server process.
    pub request_id: String,
    pub kind: JobKind,
    /// Localized by the reader. Contains counts only, never copied values.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub notice: Option<JobNotice>,
    pub status: JobStatus,
    pub cancelable: bool,
    pub total: u32,
    /// Only confirmed outcomes are counted, including after interruption.
    pub succeeded: u32,
    pub failed: u32,
    pub created_at_ms: u64,
    pub updated_at_ms: u64,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct JobSnapshot {
    /// Full reconnect snapshot in reverse update order.
    pub jobs: Vec<Job>,
}

#[test]
fn browser_job_examples_round_trip() {
    let examples: serde_json::Value =
        serde_json::from_str(include_str!("../../../schemas/fixtures/jobs.json")).unwrap();
    let snapshot: JobSnapshot = serde_json::from_value(examples.clone()).unwrap();
    assert_eq!(serde_json::to_value(snapshot).unwrap(), examples);
}
