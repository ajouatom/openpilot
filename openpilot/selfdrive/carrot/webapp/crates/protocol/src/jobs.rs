//! Shared notification and history records, without commands, payloads or logs.
use crate::update::{GitAction, GitOutcome};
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

/// What a finished Git job was asked to do and how it ended. Never contains command output.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct GitJobDetail {
    pub action: GitAction,
    pub outcome: GitOutcome,
    /// Abbreviated commits confirmed by the user before the job was accepted.
    pub head: String,
    pub target: String,
    /// The ref that holds the local changes this job saved.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub kept: Option<String>,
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
    /// Absent while running and for jobs recorded by older servers.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub git: Option<GitJobDetail>,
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
