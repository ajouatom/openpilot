//! Owner and guest are separate protocols. A guest asks for whole commands. Only a
//! session whose owner allows everything also passes its keystrokes on.
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Eq, PartialEq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum SupportMode {
    ApproveEach,
    AllowAll,
}

/// Keys that need no line of their own.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum SupportKey {
    CtrlC,
    Clear,
}

/// What a guest wants to happen in the owner's terminal.
#[derive(Clone, Debug, Eq, PartialEq, Deserialize, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum SupportRequest {
    Run { command: String },
    Key { key: SupportKey },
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
    /// Approved, but the terminal did not take it.
    Failed,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum SupportClose {
    Expired,
    Stopped,
}

/// What a session is waiting for before a guest can join.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum SupportStep {
    Page,
    /// The tunnel program is fetched once per device.
    Download,
    Tunnel,
}

/// Whether the support channel received the address and the PIN.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum SupportNotice {
    /// This host has no channel. The owner passes both on.
    Off,
    Sending,
    Sent,
    Failed,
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
    /// What the owner is writing. Guests only see it when they may type too.
    Typing {
        text: String,
    },
}

#[derive(Clone, Debug, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SupportPending {
    pub request_id: String,
    pub request: SupportRequest,
    pub expires_in: u32,
}

#[derive(Clone, Debug, Serialize)]
#[serde(tag = "type", rename_all = "snake_case")]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum SupportOwnerEvent {
    Idle {
        /// Where the last start stopped.
        #[serde(skip_serializing_if = "Option::is_none")]
        failed: Option<SupportStep>,
    },
    Starting {
        session_id: String,
        step: SupportStep,
        /// Of the download, once its size is known.
        #[serde(skip_serializing_if = "Option::is_none")]
        percent: Option<u32>,
    },
    Active {
        session_id: String,
        guest_url: String,
        pin: String,
        permission_mode: SupportMode,
        expires_in: u32,
        guest_count: u32,
        command_timeout_seconds: u32,
        note: String,
        notice: SupportNotice,
        pending: Vec<SupportPending>,
    },
    /// What a guest is writing. Empty once it stops.
    Typing {
        text: String,
    },
    Error {
        code: SupportError,
    },
}

#[derive(Deserialize)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum SupportGuestCommand {
    Auth {
        pin: String,
    },
    Request {
        request: SupportRequest,
    },
    /// Keystrokes. Refused unless the owner allows everything.
    Input {
        data: String,
    },
    Typing {
        text: String,
    },
    /// Ends the session for everyone.
    Stop,
}

/// Binary frames beside these carry the terminal's output.
#[derive(Clone, Debug, Serialize)]
#[serde(tag = "type", rename_all = "snake_case")]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum SupportGuestEvent {
    Ready {
        permission_mode: SupportMode,
        expires_in: u32,
        command_timeout_seconds: u32,
        control_granted: bool,
        /// Nothing runs while no owner looks at the device's web.
        owner_present: bool,
    },
    /// The PIN was wrong. So many tries are left.
    Denied {
        remaining: u32,
    },
    /// What the owner is writing. Empty once it stops.
    Typing {
        text: String,
    },
    /// The output that follows starts on an empty screen.
    Screen {
        cols: u32,
        rows: u32,
    },
    Resize {
        cols: u32,
        rows: u32,
    },
    Pending {
        request_id: String,
        expires_in: u32,
    },
    Result {
        request_id: String,
        outcome: SupportOutcome,
    },
    Closed {
        reason: SupportClose,
    },
    Error {
        code: SupportError,
    },
}
