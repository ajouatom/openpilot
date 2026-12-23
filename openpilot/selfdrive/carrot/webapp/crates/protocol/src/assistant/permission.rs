//! Local permissions are independent of account pairing. Classification never executes a command.
use serde::{Deserialize, Serialize};

#[derive(Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(tag = "action", rename_all = "snake_case", deny_unknown_fields)]
pub enum AssistantPermissionRequest {
    Inspect {
        token: String,
    },
    Enable {
        confirmed: bool,
    },
    Disable {
        token: String,
    },
    Classify {
        token: String,
        command: AssistantCommand,
    },
    Speeds {
        token: String,
    },
}

#[derive(Serialize, Debug, PartialEq)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(tag = "status", rename_all = "snake_case")]
pub enum AssistantPermissionReply {
    Enabled,
    Disabled,
    Granted { token: String },
    Classified { target: AssistantTarget },
    Blocked { reason: AssistantBlock },
}

#[derive(Serialize, Debug, PartialEq)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "snake_case")]
pub enum AssistantTarget {
    SettingRead,
    SettingChange,
    Panel,
    Recording,
    Power,
    Diagnostics,
    Cancel,
}

#[derive(Serialize, Debug, PartialEq)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "snake_case")]
pub enum AssistantBlock {
    Expired,
    SettingUnavailable,
    Unsupported,
    StateUnavailable,
    NoProposal,
    NoJob,
    NoRequest,
    ControlUnavailable,
    SpeedUnavailable,
}

/// The legacy relay sends an absolute Unix deadline in milliseconds.
#[derive(Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct AssistantCommand {
    pub id: String,
    pub expires_at: u64,
    #[serde(flatten)]
    pub intent: AssistantIntent,
}

#[derive(Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(tag = "operation", rename_all = "snake_case", deny_unknown_fields)]
pub enum AssistantIntent {
    Read {
        name: String,
    },
    Prepare(AssistantPreparation),
    Commit {
        proposal_id: String,
    },
    Cancel {},
    Open {
        action: String,
    },
    Status {
        job_id: Option<String>,
        action: Option<String>,
        value: Option<i64>,
    },
    Execute {
        action: String,
        value: Option<i64>,
    },
}

#[derive(Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(untagged, deny_unknown_fields)]
pub enum AssistantPreparation {
    Setting {
        name: String,
        mode: AssistantMode,
        value: f64,
    },
    Tool {
        action: String,
    },
}

#[derive(Deserialize, Clone, Copy)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "snake_case")]
pub enum AssistantMode {
    Absolute,
    Delta,
    Percent,
}
