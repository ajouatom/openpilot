//! The HTTP host supplies the same feature capabilities as the manual routes.
mod copy;
mod jobs;

use super::SettingsSource;
use crate::assistant::{
    Role,
    execution::{Commands, Effect, Ledger, Owner, Proposal, result},
    permissions::{self, Check, Tool},
    setting::{self, Reading},
};
use carrot_protocol::{
    ErrorCode::{self, Unavailable},
    assistant::{
        execution::{
            AssistantFailure, AssistantLocale, AssistantProgress, AssistantResult as Body,
            AssistantSummary as Summary,
        },
        permission::{
            AssistantBlock as Block, AssistantCommand, AssistantMode,
            AssistantPermissionReply as Reply, AssistantPermissionRequest as Request,
            AssistantTarget as Target,
        },
    },
    power::{PowerAction, PowerConfirmation, PowerPreview},
    settings::{SettingPatch, SettingValue},
};
use std::sync::MutexGuard;

fn blocked(error: ErrorCode) -> Block {
    match error {
        ErrorCode::Conflict => Block::StateChanged,
        _ => Block::StateUnavailable,
    }
}

impl SettingsSource {
    pub(super) fn command_lock(&self) -> Result<Option<MutexGuard<'_, Ledger>>, ErrorCode> {
        self.assistant_commands
            .as_ref()
            .map(|commands| commands.lock())
            .transpose()
    }

    pub(super) fn handle_assistant(
        &self,
        request_id: u64,
        origin: &str,
        role: Role,
        input: Request,
    ) -> Result<Reply, ErrorCode> {
        let runtime = self.assistant_runtime.as_deref().ok_or(Unavailable)?;
        let root = self.state_root.as_deref().ok_or(Unavailable)?;
        let handle = |input| {
            permissions::handle(root, runtime, origin, role, input, |check| {
                self.assistant_check(&check)
            })
        };
        if let Some(device) = self
            .assistant_commands
            .as_ref()
            .and_then(|commands| commands.device.as_ref())
        {
            match (&input, role) {
                (Request::Execute { token, command, .. }, Role::Drive | Role::Tools) => {
                    let _ledger = self.command_lock()?;
                    return device.run(root, origin, role, token, Some(command));
                }
                (Request::Speeds { token }, Role::Drive) => {
                    let _ledger = self.command_lock()?;
                    return device.run(root, origin, role, token, None);
                }
                _ => {}
            }
        }
        match input {
            Request::Execute {
                token,
                command,
                locale,
            } => {
                let commands = self.assistant_commands.as_deref().ok_or(Unavailable)?;
                commands.lock()?.dispatch(
                    root,
                    origin,
                    role,
                    (token, command, locale),
                    |state, owner, command| {
                        let decision =
                            permissions::plan(role, command.clone(), runtime)?.and_then(|check| {
                                let context = Dispatch {
                                    source: self,
                                    commands,
                                    request_id,
                                    owner,
                                    command,
                                };
                                context.run(state, check, locale)
                            });
                        Ok(decision.unwrap_or_else(|reason| Reply::Blocked { reason }))
                    },
                )
            }
            Request::Disable { token } => {
                let mut state = self.command_lock()?;
                let reply = handle(Request::Disable {
                    token: token.clone(),
                })?;
                if let Some(state) = &mut state {
                    state.disable(origin, role, &token);
                }
                Ok(reply)
            }
            _ => handle(input),
        }
    }

    fn inspect_setting(
        &self,
        name: &str,
        change: Option<(AssistantMode, f64)>,
    ) -> Result<Reading, Block> {
        if change.is_some() && !self.can_edit(name) {
            return Err(Block::SettingUnavailable);
        }
        setting::inspect(&self.params().map_err(blocked)?, name, change)
    }

    fn assistant_check(&self, check: &Check) -> Result<Target, Block> {
        use crate::http::{POWER_APPLY, RECORDING, TMUX_SAVE, TMUX_SEND};
        let (path, target) = match check {
            Check::Setting(name, change) => {
                self.inspect_setting(name, *change)?;
                return Ok(if change.is_some() {
                    Target::SettingChange
                } else {
                    Target::SettingRead
                });
            }
            Check::Commit(_) => return Err(Block::NoProposal),
            Check::Status(_) => return Err(Block::NoJob),
            Check::Cancel => return Ok(Target::Cancel),
            Check::Panel(_) => return Ok(Target::Panel),
            Check::Tool(_, tool) => match tool {
                Tool::Recording(_) => (RECORDING, Target::Recording),
                Tool::Power(_) => (POWER_APPLY, Target::Power),
                Tool::TmuxSave => (TMUX_SAVE, Target::Diagnostics),
                Tool::TmuxSend => (TMUX_SEND, Target::Diagnostics),
                Tool::Backup => {
                    return self
                        .assistant_commands
                        .as_ref()
                        .filter(|commands| commands.media.is_dir())
                        .map(|_| Target::Backup)
                        .ok_or(Block::StateUnavailable);
                }
            },
        };
        self.supports(path, "")
            .then_some(target)
            .ok_or(Block::StateUnavailable)
    }
}

struct Dispatch<'a> {
    source: &'a SettingsSource,
    commands: &'a Commands,
    request_id: u64,
    owner: &'a Owner,
    command: &'a AssistantCommand,
}

impl Dispatch<'_> {
    fn run(
        &self,
        state: &mut Ledger,
        check: Check,
        locale: AssistantLocale,
    ) -> Result<Reply, Block> {
        match check {
            Check::Setting(name, change) => {
                let reading = self.source.inspect_setting(&name, change)?;
                let Reading {
                    current,
                    min,
                    max,
                    step,
                    proposed,
                    ..
                } = reading;
                if let Some(proposed) = proposed {
                    state.prepare(
                        self.owner,
                        Effect::Setting(reading),
                        Summary::Setting {
                            name,
                            current,
                            proposed,
                            min,
                            max,
                            step,
                        },
                    )
                } else {
                    Ok(result(Body::Read {
                        name,
                        current,
                        min,
                        max,
                        step,
                    }))
                }
            }
            Check::Cancel => {
                state.cancel(self.owner);
                Ok(result(Body::Cancelled {}))
            }
            Check::Panel(action) => Ok(result(Body::NeedsInput { action })),
            Check::Tool(ref action, tool) => {
                let effect = match tool {
                    Tool::Recording(enabled) => Effect::Recording(enabled),
                    Tool::Power(kind) => {
                        let preview = self.source.preview_power(kind).map_err(blocked)?;
                        if preview.count == 0 {
                            return Err(Block::StateUnavailable);
                        }
                        Effect::Power(preview)
                    }
                    Tool::Backup => Effect::Backup,
                    Tool::TmuxSave | Tool::TmuxSend => return Err(Block::LocalReview),
                };
                self.source.assistant_check(&check)?;
                let summary = copy::describe(locale, action, &effect)?;
                state.prepare(self.owner, effect, summary)
            }
            Check::Commit(id) => {
                let proposal = state.take(self.owner, &id)?;
                self.commit(state, proposal)
            }
            Check::Status(id) => state.status(&self.commands.jobs, self.owner, id),
        }
    }

    fn commit(&self, state: &mut Ledger, proposal: Proposal) -> Result<Reply, Block> {
        if matches!(proposal.effect, Effect::Power(_) | Effect::Backup) {
            self.source.assistant_stationary()?;
        }
        match proposal.effect {
            Effect::Setting(reading) => {
                let current = reading.proposed.ok_or(Block::SettingUnavailable)?;
                let saved = self
                    .source
                    .save_assistant(SettingPatch {
                        name: reading.name,
                        expected_version: reading.version,
                        value: SettingValue::Number(current),
                        source: None,
                    })
                    .map_err(blocked)?;
                Ok(Reply::Result {
                    result: Body::Applied {
                        name: saved.name,
                        previous: reading.current,
                        current,
                    },
                    history_failed: saved.history_failed.then_some(true),
                    progress: None,
                })
            }
            Effect::Recording(enabled) => {
                self.source.request_recording(enabled).map_err(blocked)?;
                Ok(result(Body::Requested {
                    action: proposal.action,
                }))
            }
            Effect::Backup
            | Effect::Power(PowerPreview {
                action: PowerAction::DeleteVideos | PowerAction::DeleteLogs,
                ..
            }) => self.queue(state, proposal),
            Effect::Power(p) => {
                let receipt = self
                    .source
                    .apply_power(PowerConfirmation {
                        action: p.action,
                        ticket: p.ticket,
                    })
                    .map_err(blocked)?;
                let result = if receipt.requested && receipt.applied == receipt.count {
                    Body::Requested {
                        action: proposal.action,
                    }
                } else {
                    Body::Failed {
                        error: AssistantFailure::PartialFailure,
                    }
                };
                Ok(Reply::Result {
                    result,
                    history_failed: None,
                    progress: Some(AssistantProgress {
                        applied: receipt.applied,
                        count: receipt.count,
                        skipped: receipt.skipped,
                    }),
                })
            }
        }
    }
}
