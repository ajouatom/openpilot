//! Relay acknowledgements. Extra host-only details stay outside the strict result object.
use serde::{Deserialize, Serialize};

#[derive(Default, Clone, Copy, PartialEq, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "lowercase")]
pub enum AssistantLocale {
    #[default]
    Ko,
    En,
    Zh,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(tag = "status", rename_all = "snake_case")]
pub enum AssistantResult {
    Read {
        name: String,
        current: i64,
        min: i64,
        max: i64,
        step: i64,
    },
    Prepared {
        proposal_id: String,
        expires_in_seconds: u32,
        confirmation_required: bool,
        #[serde(flatten)]
        summary: AssistantSummary,
    },
    Applied {
        name: String,
        previous: i64,
        current: i64,
    },
    Cancelled {},
    NeedsInput {
        action: String,
    },
    Opened {
        action: String,
    },
    Requested {
        action: String,
    },
    Running {
        action: String,
        job_id: String,
    },
    Completed {
        action: String,
        job_id: String,
    },
    Unknown {
        action: String,
        job_id: String,
    },
    Failed {
        error: AssistantFailure,
    },
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "snake_case")]
pub enum AssistantFailure {
    JobFailed,
    PartialFailure,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(untagged)]
pub enum AssistantSummary {
    Setting {
        name: String,
        current: i64,
        proposed: i64,
        min: i64,
        max: i64,
        step: i64,
    },
    Tool {
        action: String,
        title: String,
        effect: String,
    },
}

#[derive(Debug, Clone, PartialEq, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct AssistantProgress {
    pub count: u32,
    pub applied: u32,
    pub skipped: u32,
}
