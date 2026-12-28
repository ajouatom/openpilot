//! Classify a single relay request. No proposals, jobs or control files are
//! created here. A classification is not a receipt or a reusable authorization.
use super::{Role, grants, valid_token};
use crate::bluetooth;
use carrot_protocol::power::PowerAction;
use carrot_protocol::{
    ErrorCode::{self, Conflict, Forbidden, InvalidRequest, Unavailable},
    assistant::permission::{
        AssistantBlock as Block, AssistantCommand, AssistantIntent as Intent, AssistantMode,
        AssistantPermissionReply as Reply, AssistantPermissionRequest as Request,
        AssistantPreparation as Preparation, AssistantTarget as Target,
    },
};
use std::{path::Path, time::SystemTime};

pub(crate) enum Check {
    Setting(String, Option<(AssistantMode, f64)>),
    Panel(String),
    Commit(String),
    Cancel,
    Status(String),
    Tool(String, Tool),
}

#[derive(Clone, Copy)]
pub(crate) enum Tool {
    Recording(bool),
    Power(PowerAction),
    Backup,
    TmuxSave,
    TmuxSend,
}

impl Check {
    pub(crate) fn needs_stationary(&self) -> bool {
        matches!(
            self,
            Check::Tool(
                _,
                Tool::Power(_) | Tool::Backup | Tool::TmuxSave | Tool::TmuxSend
            )
        )
    }
}

pub(crate) fn stationary(runtime: &Path) -> Result<(), ErrorCode> {
    bluetooth::require_stationary(runtime).map_err(|error| match error {
        bluetooth::Failure::Conflict => Conflict,
        _ => Unavailable,
    })
}

pub(crate) fn handle(
    root: &Path,
    runtime: &Path,
    origin: &str,
    role: Role,
    input: Request,
    check: impl FnOnce(Check) -> Result<Target, Block>,
) -> Result<Reply, ErrorCode> {
    let authorized = |token: &str| grants::authorized(root, origin, role, token);
    let decision = match input {
        Request::Enable { confirmed: true } => {
            return grants::issue(root, origin, role, || stationary(runtime))
                .map(|token| Reply::Granted { token });
        }
        Request::Enable { confirmed: false } => return Err(InvalidRequest),
        Request::Inspect { token } => {
            return Ok(if authorized(&token)? {
                Reply::Enabled
            } else {
                Reply::Disabled
            });
        }
        Request::Disable { token } => {
            grants::disable(root, origin, role, &token)?;
            return Ok(Reply::Disabled);
        }
        Request::Speeds { .. } if role != Role::Drive => return Err(InvalidRequest),
        Request::Speeds { token } | Request::Classify { token, .. } if !authorized(&token)? => {
            return Err(Forbidden);
        }
        // Cruise-state speed is not carState.vCruise. Never substitute a different signal.
        Request::Speeds { .. } => Err(Block::SpeedUnavailable),
        Request::Classify { command, .. } => match plan(role, command, runtime)? {
            Ok(capability) => check(capability),
            Err(reason) => Err(reason),
        },
        // Execution requires a separate host capability and command ledger.
        Request::Execute { .. } => return Err(Unavailable),
    };
    Ok(match decision {
        Ok(target) => Reply::Classified { target },
        Err(reason) => Reply::Blocked { reason },
    })
}

pub(crate) fn now_ms() -> Result<u64, ErrorCode> {
    Ok(SystemTime::now()
        .duration_since(SystemTime::UNIX_EPOCH)
        .map_err(|_| Unavailable)?
        .as_millis() as u64)
}

pub(crate) fn plan(
    role: Role,
    command: AssistantCommand,
    runtime: &Path,
) -> Result<Result<Check, Block>, ErrorCode> {
    let decision = classify(role, command, now_ms()?)?;
    if decision.as_ref().is_ok_and(Check::needs_stationary) && stationary(runtime).is_err() {
        return Ok(Err(Block::StateUnavailable));
    }
    Ok(decision)
}

fn classify(
    role: Role,
    command: AssistantCommand,
    now: u64,
) -> Result<Result<Check, Block>, ErrorCode> {
    use PowerAction::*;
    use Role::*;
    if !valid_token(&command.id) {
        return Err(InvalidRequest);
    }
    let window = if role == Drive { 5_000 } else { 30_000 };
    let ttl = command.expires_at.saturating_sub(now);
    if ttl == 0 {
        return Ok(Err(Block::Expired));
    }
    if ttl > window {
        return Err(InvalidRequest);
    }
    match (role, command.intent) {
        (Settings, Intent::Read { name }) => Ok(Ok(Check::Setting(name, None))),
        (Settings, Intent::Prepare(Preparation::Setting { name, mode, value }))
            if value.abs() <= 1_000_000.0 =>
        {
            Ok(Ok(Check::Setting(name, Some((mode, value)))))
        }
        (Settings | Tools, Intent::Cancel {}) => Ok(Ok(Check::Cancel)),
        (Settings | Tools, Intent::Commit { proposal_id }) if valid_token(&proposal_id) => {
            // Only a proposal owned by this grant may identify a write.
            Ok(Ok(Check::Commit(proposal_id)))
        }
        (Tools, Intent::Open { action }) if panel(&action) => Ok(Ok(Check::Panel(action))),
        (Tools, Intent::Prepare(Preparation::Tool { action })) => {
            let tool = match action.as_str() {
                "record_start" => Tool::Recording(true),
                "record_stop" => Tool::Recording(false),
                "reboot" => Tool::Power(Reboot),
                "rebuild_all" => Tool::Power(RebuildAll),
                "reset_calib" => Tool::Power(ResetCameraCalibration),
                "delete_all_videos" => Tool::Power(DeleteVideos),
                "delete_all_logs" => Tool::Power(DeleteLogs),
                "send_tmux_log" => Tool::TmuxSave,
                "server_tmux_log" => Tool::TmuxSend,
                "backup_settings" => Tool::Backup,
                // Existing web Git operations have different effects.
                "git_pull" | "git_sync" | "git_reset_hard" | "git_reset_mixed"
                | "git_reset_soft" => return Ok(Err(Block::Unsupported)),
                _ => return Err(InvalidRequest),
            };
            Ok(Ok(Check::Tool(action, tool)))
        }
        (
            Tools,
            Intent::Status {
                job_id: Some(job),
                action: None,
                value: None,
            },
        ) if job.len() == 12
            && job
                .bytes()
                .all(|b| b.is_ascii_hexdigit() && !b.is_ascii_uppercase()) =>
        {
            Ok(Ok(Check::Status(job)))
        }
        (Drive, Intent::Execute { action, value }) if drive_value(&action, value) => {
            Ok(Err(Block::ControlUnavailable))
        }
        (
            Drive,
            Intent::Status {
                job_id: None,
                action,
                value,
            },
        ) if action
            .as_deref()
            .map_or(value.is_none(), |a| drive_value(a, value)) =>
        {
            Ok(Err(Block::NoRequest))
        }
        _ => Err(InvalidRequest),
    }
}

fn drive_value(action: &str, value: Option<i64>) -> bool {
    match action {
        "speed_set" | "speed_down" => matches!(value, Some(1..=199)),
        "gap_set" => matches!(value, Some(1..=4)),
        "lane_left" | "lane_right" | "speed_up" | "gap_min" | "gap_max" => value.is_none(),
        _ => false,
    }
}

fn panel(name: &str) -> bool {
    matches!(
        name,
        "tools"
            | "car_select"
            | "language"
            | "web_settings"
            | "device_info"
            | "bluetooth"
            | "assistant"
            | "git_branch"
            | "git_log"
            | "git_reset_repo"
            | "restore_settings"
            | "qr_backup_settings"
            | "qr_restore_settings"
            | "copy_settings"
            | "view_settings"
            | "egpu"
            | "naver_map"
    )
}
