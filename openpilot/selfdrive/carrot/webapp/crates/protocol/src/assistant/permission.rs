//! Local permissions are independent of account pairing. Classification never executes a command.
use super::execution::{AssistantLocale, AssistantProgress, AssistantResult};
use serde::{Deserialize, Serialize};

#[derive(Deserialize, Clone, PartialEq)]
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
    Execute {
        token: String,
        command: AssistantCommand,
        #[serde(default)]
        locale: AssistantLocale,
    },
    Speeds {
        token: String,
    },
}

#[derive(Serialize, Debug, PartialEq, Clone)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(tag = "status", rename_all = "snake_case")]
pub enum AssistantPermissionReply {
    Enabled,
    Disabled,
    Granted {
        token: String,
    },
    Result {
        result: AssistantResult,
        #[serde(skip_serializing_if = "Option::is_none")]
        progress: Option<AssistantProgress>,
        #[serde(skip_serializing_if = "Option::is_none")]
        history_failed: Option<bool>,
    },
    /// The controller's receipt. A waiting request is not a completed manoeuvre.
    Drive {
        id: String,
        state: String,
        #[serde(skip_serializing_if = "Option::is_none")]
        reason: Option<String>,
        #[serde(skip_serializing_if = "Option::is_none")]
        direction: Option<String>,
        #[serde(skip_serializing_if = "Option::is_none")]
        previous: Option<f64>,
        #[serde(skip_serializing_if = "Option::is_none")]
        current: Option<f64>,
        #[serde(skip_serializing_if = "Option::is_none")]
        unit: Option<String>,
    },
    Speeds {
        vehicle_speed_kph: Option<f64>,
        set_speed_kph: Option<f64>,
        sample_age_ms: u64,
    },
    Classified {
        target: AssistantTarget,
    },
    Blocked {
        reason: AssistantBlock,
    },
}

#[derive(Serialize, Debug, PartialEq, Clone)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "snake_case")]
pub enum AssistantTarget {
    SettingRead,
    SettingChange,
    Panel,
    Recording,
    Power,
    Diagnostics,
    Backup,
    Cancel,
}

#[derive(Serialize, Deserialize, Debug, PartialEq, Clone)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "snake_case")]
pub enum AssistantBlock {
    Expired,
    SettingUnavailable,
    Unsupported,
    StateChanged,
    LocalReview,
    StateUnavailable,
    NoProposal,
    NoJob,
    NoRequest,
    ControlUnavailable,
    SpeedUnavailable,
}

/// The legacy relay sends an absolute Unix deadline in milliseconds.
#[derive(Serialize, Deserialize, Clone, PartialEq)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct AssistantCommand {
    pub id: String,
    pub expires_at: u64,
    #[serde(flatten)]
    pub intent: AssistantIntent,
}

#[derive(Serialize, Deserialize, Clone, PartialEq)]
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

#[derive(Serialize, Deserialize, Clone, PartialEq)]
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

#[derive(Serialize, Deserialize, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "snake_case")]
pub enum AssistantMode {
    Absolute,
    Delta,
    Percent,
}
