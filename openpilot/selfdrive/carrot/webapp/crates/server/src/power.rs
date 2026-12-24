//! Bind a single confirmation to the observed device state. A ticket never owns
//! an open file, a Params lock, or a snapshot of user data between requests.
use crate::settings::defaults;
use carrot_platform::{
    Params, WriteError,
    dashcam::cleanup,
    models::{ModelError, ModelFiles},
    power::{self, Kind},
};
use carrot_protocol::{
    ErrorCode::{self, Conflict, Unavailable},
    power::{PowerAction as Action, PowerConfirmation, PowerPreview, PowerReceipt},
};
use std::{
    path::PathBuf,
    sync::Mutex,
    time::{Duration, Instant},
};

pub struct Power {
    data: PathBuf,
    videos: PathBuf,
    logs: PathBuf,
    gpu_present: Box<dyn Fn() -> bool + Send + Sync>,
    pending: Mutex<Option<Pending>>,
}

struct Pending {
    ticket: String,
    action: Action,
    created: Instant,
    targets: Targets,
}

#[derive(PartialEq, Eq)]
struct Targets {
    revision: String,
    count: u32,
    skipped: u32,
}

enum Plan<'a> {
    Cleanup(cleanup::Plan),
    Defaults(defaults::Plan),
    Device(power::Plan<'a>, Option<(&'a ModelFiles, String)>),
}

fn power_error(error: WriteError) -> ErrorCode {
    match error {
        WriteError::Conflict | WriteError::Forbidden => Conflict,
        WriteError::Unavailable => Unavailable,
    }
}

fn model_error(error: ModelError) -> ErrorCode {
    match error {
        ModelError::Conflict | ModelError::Invalid => Conflict,
        ModelError::Read(_) => Unavailable,
    }
}

impl Plan<'_> {
    fn targets(&self) -> Targets {
        match self {
            Self::Cleanup(p) => Targets {
                revision: p.revision(),
                count: p.count(),
                skipped: p.skipped(),
            },
            Self::Defaults(p) => Targets {
                revision: p.revision(),
                count: p.count(),
                skipped: p.skipped(),
            },
            Self::Device(p, compile) => {
                let mut revision = p.revision();
                if let Some((_, model)) = compile {
                    revision.push_str(model);
                }
                Targets {
                    revision,
                    count: p.count() + u32::from(compile.is_some()),
                    skipped: 0,
                }
            }
        }
    }
}

impl Power {
    /// The host supplies the launcher directory, the two separate media roots,
    /// and a live hardware probe. None can be set by the web client.
    pub fn new(
        data: PathBuf,
        videos: PathBuf,
        logs: PathBuf,
        gpu_present: impl Fn() -> bool + Send + Sync + 'static,
    ) -> Self {
        Self {
            data,
            videos,
            logs,
            gpu_present: Box::new(gpu_present),
            pending: Mutex::default(),
        }
    }

    /// Automatic install already holds the checkout and policy locks.
    pub(crate) fn request_automatic(&self, params: &Params) -> Result<(), ErrorCode> {
        let _slot = self.pending.try_lock().map_err(|_| Conflict)?;
        let plan = power::preview(params, &self.data, Kind::Reboot).map_err(power_error)?;
        plan.apply()
            .map(|_| ())
            .map_err(|failure| power_error(failure.error))
    }

    fn plan<'a>(
        &self,
        action: Action,
        params: &'a Params,
        models: Option<&'a ModelFiles>,
    ) -> Result<Plan<'a>, ErrorCode> {
        let kind = match action {
            Action::ResetSettings => return defaults::preview(params).map(Plan::Defaults),
            Action::DeleteVideos | Action::DeleteLogs => {
                let (root, media) = if action == Action::DeleteVideos {
                    (&self.videos, cleanup::Kind::Videos)
                } else {
                    (&self.logs, cleanup::Kind::Logs)
                };
                return cleanup::preview(root, media)
                    .map(Plan::Cleanup)
                    .map_err(|_| Unavailable);
            }
            Action::Reboot | Action::CompileRestart => Kind::Reboot,
            Action::Shutdown => Kind::Shutdown,
            Action::RebuildAll => Kind::Rebuild,
            Action::ResetCalibration => Kind::Calibration,
            Action::ResetCameraCalibration => Kind::CameraCalibration,
        };
        match params.setting_int("IsEngaged") {
            Ok(0) => (),
            Ok(1) => return Err(Conflict),
            _ => return Err(Unavailable),
        }
        let device = power::preview(params, &self.data, kind).map_err(power_error)?;
        let compile = if action == Action::CompileRestart {
            let files = models.ok_or(Unavailable)?;
            if params.setting_int("UsbGpuHardwareSeen") != Ok(1) || !(self.gpu_present)() {
                return Err(Conflict);
            }
            Some((files, files.compile_revision().map_err(model_error)?))
        } else {
            None
        };
        Ok(Plan::Device(device, compile))
    }

    pub(crate) fn preview(
        &self,
        action: Action,
        params: &Params,
        models: Option<&ModelFiles>,
    ) -> Result<PowerPreview, ErrorCode> {
        let mut slot = self.pending.try_lock().map_err(|_| Conflict)?;
        let targets = self.plan(action, params, models)?.targets();
        let ticket = crate::confirmation_ticket()?;
        let preview = PowerPreview {
            action,
            ticket: ticket.clone(),
            count: targets.count,
            skipped: targets.skipped,
        };
        *slot = Some(Pending {
            ticket,
            action,
            created: Instant::now(),
            targets,
        });
        Ok(preview)
    }

    pub(crate) fn apply(
        &self,
        input: PowerConfirmation,
        params: &Params,
        models: Option<&ModelFiles>,
        reset: impl FnOnce(defaults::Plan) -> Result<u32, ErrorCode>,
    ) -> Result<PowerReceipt, ErrorCode> {
        let mut slot = self.pending.try_lock().map_err(|_| Conflict)?;
        let action = input.action;
        let pending = slot
            .take_if(|p| p.ticket == input.ticket && p.action == action)
            .ok_or(Conflict)?;
        let targets = pending.targets;
        if targets.count == 0 || pending.created.elapsed() >= Duration::from_secs(300) {
            return Err(Conflict);
        }
        let plan = self.plan(action, params, models)?;
        if plan.targets() != targets {
            return Err(Conflict);
        }
        let (applied, requested) = match plan {
            Plan::Cleanup(p) => (p.apply(), false),
            Plan::Defaults(p) => (reset(p)?, false),
            Plan::Device(p, compile) => {
                let prepared = u32::from(compile.is_some());
                if let Some((files, revision)) = compile {
                    files.prepare_compile(&revision).map_err(model_error)?;
                }
                match p.apply() {
                    Ok(result) => (prepared + result.applied, result.requested),
                    // A failed final sync/readback leaves the handoff uncertain.
                    Err(failure) if failure.requested || prepared + failure.applied == 0 => {
                        return Err(power_error(failure.error));
                    }
                    Err(failure) => (prepared + failure.applied, false),
                }
            }
        };
        Ok(PowerReceipt {
            action,
            count: targets.count,
            skipped: targets.skipped,
            applied,
            requested,
        })
    }
}
