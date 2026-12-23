//! Classify a single relay request. No proposals, jobs or control files are
//! created here. A classification is not a receipt or a reusable authorization.
use super::{Role, grants, valid_token};
use crate::bluetooth;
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
    Recording,
    Power,
    TmuxSave,
    TmuxSend,
}

fn stationary(runtime: &Path) -> Result<(), ErrorCode> {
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
        Request::Classify { command, .. } => {
            let now = SystemTime::now()
                .duration_since(SystemTime::UNIX_EPOCH)
                .map_err(|_| Unavailable)?
                .as_millis() as u64;
            classify(role, command, now, |capability| {
                if matches!(capability, Check::Power | Check::TmuxSave | Check::TmuxSend)
                    && stationary(runtime).is_err()
                {
                    return Err(Block::StateUnavailable);
                }
                check(capability)
            })?
        }
    };
    Ok(match decision {
        Ok(target) => Reply::Classified { target },
        Err(reason) => Reply::Blocked { reason },
    })
}

type Decision = Result<Target, Block>;

fn classify(
    role: Role,
    command: AssistantCommand,
    now: u64,
    check: impl FnOnce(Check) -> Decision,
) -> Result<Decision, ErrorCode> {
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
        (Settings, Intent::Read { name }) => Ok(check(Check::Setting(name, None))),
        (Settings, Intent::Prepare(Preparation::Setting { name, mode, value }))
            if value.abs() <= 1_000_000.0 =>
        {
            Ok(check(Check::Setting(name, Some((mode, value)))))
        }
        (Settings | Tools, Intent::Cancel {}) => Ok(Ok(Target::Cancel)),
        (Settings | Tools, Intent::Commit { proposal_id }) if valid_token(&proposal_id) => {
            // Only a proposal owned by this grant may identify a write.
            Ok(Err(Block::NoProposal))
        }
        (Tools, Intent::Open { action }) if panel(&action) => Ok(Ok(Target::Panel)),
        (Tools, Intent::Prepare(Preparation::Tool { action })) => match action.as_str() {
            "record_start" | "record_stop" => Ok(check(Check::Recording)),
            "reboot" | "rebuild_all" | "reset_calib" | "delete_all_videos" | "delete_all_logs" => {
                Ok(check(Check::Power))
            }
            "send_tmux_log" => Ok(check(Check::TmuxSave)),
            "server_tmux_log" => Ok(check(Check::TmuxSend)),
            // Existing web Git operations and browser downloads have different effects.
            "git_pull" | "git_sync" | "git_reset_hard" | "git_reset_mixed" | "git_reset_soft"
            | "backup_settings" => Ok(Err(Block::Unsupported)),
            _ => Err(InvalidRequest),
        },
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
            Ok(Err(Block::NoJob))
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

pub(crate) fn setting(
    params: &carrot_platform::Params,
    name: &str,
    change: Option<(AssistantMode, f64)>,
) -> Decision {
    use crate::settings::{edit::current_numeric, valid_setting};
    use carrot_protocol::settings::SettingValue::Number;
    if matches!(
        name,
        "DriverMonitoringEnabled" | "DriverMonitoringSessionDisabled" | "JetsonLegacyUpdatePending"
    ) {
        return Err(Block::SettingUnavailable);
    }
    let Some((spec, current)) = current_numeric(params, name) else {
        return Err(Block::SettingUnavailable);
    };
    let Some((mode, amount)) = change else {
        return Ok(Target::SettingRead);
    };
    let (Some(min), Some(max)) = (spec.min, spec.max) else {
        return Err(Block::SettingUnavailable);
    };
    let current_in_range = (min..=max).contains(&current);
    let target = match mode {
        AssistantMode::Absolute if amount.fract() == 0.0 => amount,
        AssistantMode::Delta if current_in_range => current as f64 + amount,
        AssistantMode::Percent if current_in_range => {
            current as f64 + (current as f64).abs() * amount / 100.0
        }
        _ => return Err(Block::SettingUnavailable),
    };
    let rounded = target.round() as i64;
    if !(min as f64..=max as f64).contains(&target)
        || rounded == current
        || !valid_setting(&spec, &Number(rounded))
    {
        return Err(Block::SettingUnavailable);
    }
    Ok(Target::SettingChange)
}
