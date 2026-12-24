//! Owner and guest are separate protocols. Guest input never contains PTY bytes.
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Eq, PartialEq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum SupportMode {
    ApproveEach,
    AllowAll,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum SupportAction {
    Status,
    Size,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum SupportError {
    Invalid,
    Conflict,
    Forbidden,
    Busy,
    Unavailable,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum SupportOutcome {
    Approved,
    Rejected,
    Expired,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum SupportClose {
    Expired,
    Stopped,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum SupportOwnerCommand {
    Start {
        ttl_seconds: u32,
        permission_mode: SupportMode,
        command_timeout_seconds: u32,
        note: String,
    },
    Stop {
        session_id: String,
    },
    Decide {
        session_id: String,
        request_id: String,
        approve: bool,
    },
}

#[derive(Clone, Debug, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SupportPending {
    pub request_id: String,
    pub action: SupportAction,
    pub expires_in: u32,
}

#[derive(Clone, Debug, Serialize)]
#[serde(tag = "type", rename_all = "snake_case")]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum SupportOwnerEvent {
    Idle {},
    Active {
        session_id: String,
        guest_url: String,
        #[serde(skip_serializing_if = "Option::is_none")]
        pin: Option<String>,
        permission_mode: SupportMode,
        expires_in: u32,
        guest_count: u32,
        command_timeout_seconds: u32,
        note: String,
        pending: Vec<SupportPending>,
    },
    Error {
        code: SupportError,
    },
}

#[derive(Deserialize)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum SupportGuestCommand {
    Auth { pin: String },
    Request { action: SupportAction },
}

#[derive(Clone, Debug, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SupportReading {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub alive: Option<bool>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub clients: Option<u32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cols: Option<u32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rows: Option<u32>,
}

impl SupportReading {
    pub fn scoped(mut self, action: SupportAction) -> Self {
        match action {
            SupportAction::Status => {
                self.cols = None;
                self.rows = None;
            }
            SupportAction::Size => {
                self.alive = None;
                self.clients = None;
            }
        }
        self
    }
}

#[derive(Clone, Debug, Serialize)]
#[serde(tag = "type", rename_all = "snake_case")]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum SupportGuestEvent {
    Ready {
        permission_mode: SupportMode,
        expires_in: u32,
        control_granted: bool,
    },
    Pending {
        request_id: String,
        action: SupportAction,
        expires_in: u32,
    },
    Result {
        request_id: String,
        action: SupportAction,
        outcome: SupportOutcome,
        #[serde(skip_serializing_if = "Option::is_none")]
        terminal: Option<SupportReading>,
    },
    Closed {
        reason: SupportClose,
    },
    Error {
        code: SupportError,
    },
}
