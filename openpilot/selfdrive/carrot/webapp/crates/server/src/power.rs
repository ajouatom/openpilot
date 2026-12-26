//! Bind a single confirmation to the observed device state. A ticket never owns
//! an open file, a Params lock, or a snapshot of user data between requests.
#[cfg(target_os = "linux")]
mod link;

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
    /// The device's own processes may be looked up.
    services: bool,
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
    Gpu(Option<Link>, Option<power::Plan<'a>>),
}

#[cfg(target_os = "linux")]
type Link = link::Service;
#[cfg(not(target_os = "linux"))]
type Link = std::convert::Infallible;

#[cfg(target_os = "linux")]
fn running() -> Option<Link> {
    Link::running()
}

#[cfg(not(target_os = "linux"))]
fn running() -> Option<Link> {
    None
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
            Self::Gpu(link, cycle) => Targets {
                revision: [
                    link.map(|link| link.revision()),
                    cycle.as_ref().map(power::Plan::revision),
                ]
                .map(Option::unwrap_or_default)
                .join("/"),
                count: u32::from(link.is_some()) + cycle.as_ref().map_or(0, power::Plan::count),
                skipped: 0,
            },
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
            services: false,
            pending: Mutex::default(),
        }
    }

    /// Only on the device. A rehearsal must not find a process of its machine.
    pub fn with_services(mut self) -> Self {
        self.services = true;
        self
    }

    /// Automatic install already holds the checkout and policy locks.
    pub(crate) fn request_automatic(&self, params: &Params) -> Result<(), ErrorCode> {
        let _slot = self.pending.try_lock().map_err(|_| Conflict)?;
        let plan = power::preview(params, &self.data, Kind::IdleReboot).map_err(power_error)?;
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
            Action::Reboot => Kind::Reboot,
            Action::CompileRestart => Kind::IdleReboot,
            Action::Shutdown => Kind::Shutdown,
            Action::RebuildAll => Kind::Rebuild,
            Action::ResetCalibration => Kind::Calibration,
            Action::ResetCameraCalibration => Kind::CameraCalibration,
            Action::Uninstall => Kind::Uninstall,
            Action::RestartGpu => Kind::GpuCycle,
        };
        // The user may restart the device at any time, also when this state cannot be read.
        if kind != Kind::Reboot {
            match params.setting_int("IsEngaged") {
                Ok(0) => (),
                Ok(1) => return Err(Conflict),
                _ => return Err(Unavailable),
            }
        }
        if action == Action::RestartGpu {
            return self.gpu_plan(params, models);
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

    /// An external computer has a service that can start again at any time. A USB GPU
    /// belongs to the driving processes, which run only with the ignition on. They
    /// start again in both cases, because they gave up on a GPU that was lost.
    fn gpu_plan<'a>(
        &self,
        params: &'a Params,
        models: Option<&'a ModelFiles>,
    ) -> Result<Plan<'a>, ErrorCode> {
        let external = models.ok_or(Unavailable)?.jetlink();
        // Never cut off an update of the other computer.
        if external.as_ref().is_some_and(|link| link.update.is_some()) {
            return Err(Conflict);
        }
        let link = external.filter(|_| self.services).and_then(|_| running());
        let usb = params.setting_int("UsbGpuPresent") == Ok(1) && (self.gpu_present)();
        let cycle = (params.setting_int("IsOnroad") == Ok(1) && (link.is_some() || usb))
            .then(|| power::preview(params, &self.data, Kind::GpuCycle).map_err(power_error))
            .transpose()?;
        Ok(Plan::Gpu(link, cycle))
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
            Plan::Gpu(link, cycle) => {
                let restarted = u32::from(link.is_some_and(|link| link.restart()));
                match cycle.map(power::Plan::apply) {
                    None => (restarted, restarted > 0),
                    Some(Ok(result)) => (restarted + result.applied, result.requested),
                    Some(Err(failure)) if restarted + failure.applied == 0 => {
                        return Err(power_error(failure.error));
                    }
                    Some(Err(failure)) => (restarted + failure.applied, false),
                }
            }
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
