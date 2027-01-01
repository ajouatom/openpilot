//! Bounded source recovery orchestration. Only the prepared worker is handed over.
use crate::{
    recovery_policy::{Budget, Policy, State, MAX_INTERNAL_WORK, TASK_SECONDS},
    recovery_prepare::{Preparation, UNUSABLE},
    recovery_task::{follow_frame_thread, Health, Task, GONE, LATE},
    usb_model::UsbModel,
    Error,
};
use openpilot_usbgpu::model_delivery::failure;
use std::{
    fs,
    path::{Path, PathBuf},
    sync::{atomic::Ordering, Arc},
};
pub const STATUS: &str = "/dev/shm/carrot-egpu-recovery.json";
pub const BUDGET: &str = "/dev/shm/carrot-egpu-recovery-budget.json";
/// How long the USB device may be missing during the first load.
const USB_GRACE: f64 = 3.;

pub struct Recovery {
    pub policy: Policy,
    preparation: Preparation,
    runtime_sha256: String,
    generic: bool,
    task: Option<Task<UsbModel>>,
    task_started: f64,
    health: Arc<Health>,
    status: PathBuf,
    budget: PathBuf,
    next_status: f64,
    last_wait_reason: Option<&'static str>,
    next_wait_log: f64,
    absent_since: Option<f64>,
    /// Why this side cancelled the first load; it is tried again.
    interrupted: Option<&'static str>,
    /// The step and reason of the last failure, one short line.
    pub detail: String,
}
impl Recovery {
    pub fn new(preparation: Preparation) -> Result<Self, Error> {
        Self::at(preparation, Path::new(STATUS), Path::new(BUDGET))
    }
    pub fn at(preparation: Preparation, status: &Path, budget: &Path) -> Result<Self, Error> {
        let saved = match fs::read(budget) {
            Ok(bytes) => Budget::parse(&bytes),
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => Budget::default(),
            Err(_) => Budget::SPENT,
        };
        let identity = &preparation.identity;
        let runtime_sha256 = preparation.runtime_sha256().to_owned();
        let generic =
            identity["format"] == "comma-generic-onnx" || identity["kind"] == "native-generic-hcq";
        Ok(Self {
            policy: Policy::new(saved),
            preparation,
            runtime_sha256,
            generic,
            task: None,
            task_started: 0.,
            health: Arc::new(Health::default()),
            status: status.to_owned(),
            budget: budget.to_owned(),
            next_status: 0.,
            last_wait_reason: None,
            next_wait_log: 0.,
            absent_since: None,
            interrupted: None,
            detail: String::new(),
        })
    }
    fn save(&self) -> Result<(), Error> {
        write(&self.budget, &self.policy.budget)
    }
    pub fn failed(&mut self, now: f64, detail: &str) -> Result<(), Error> {
        let rejected = self
            .preparation
            .model
            .parent()
            .is_none_or(|parent| parent.join("rejected").exists());
        self.policy.failed(
            now,
            retryable(detail, &self.runtime_sha256),
            rejected,
            self.generic,
        );
        if self.policy.state == State::Stopped {
            self.save()?;
        }
        self.detail = line("driving", detail);
        self.event("fallback", detail);
        if self.policy.state == State::Waiting {
            self.event(
                "retry_scheduled",
                "USB present and healthy internal output for 3s",
            );
        }
        self.publish(now, true);
        Ok(())
    }
    pub fn observe(
        &mut self,
        now: f64,
        published: bool,
        work: f64,
        dropped: bool,
        controlling: bool,
    ) -> Result<(), Error> {
        let tolerant = self.policy.tolerant(controlling);
        let good = published
            && (tolerant || (0. ..=MAX_INTERNAL_WORK).contains(&work) && !dropped)
            && (tolerant || self.policy.healthy(now));
        self.health.observe(good, tolerant);
        let was_stopped = self.policy.state == State::Stopped;
        // A loaded startup worker waiting for handover is idle; only a load in
        // progress can delay the internal model.
        let loading = self
            .task
            .as_ref()
            .is_some_and(|task| !(task.hold && task.ready()))
            && self.interrupted.is_none();
        if self
            .policy
            .observe(now, published, work, dropped, loading, controlling)
        {
            if let Some(task) = &self.task {
                task.cancelled.store(true, Ordering::Release);
            }
            if self.policy.starting() {
                self.interrupted = Some(LATE);
            }
            if !was_stopped {
                self.detail = line(&self.preparation.step(), LATE);
                self.save()?;
                self.event("retry_stopped", "internal_delayed");
            }
        }
        Ok(())
    }
    pub fn tick(
        &mut self,
        now: f64,
        present: bool,
        may_join: bool,
    ) -> Result<Option<UsbModel>, Error> {
        if let Some(task) = &self.task {
            if now - self.task_started >= TASK_SECONDS
                && !task.ready()
                && self.policy.state != State::Stopped
            {
                self.policy.stop("cleanup_timeout");
                task.cancelled.store(true, Ordering::Release);
                self.save()?;
            }
            let startup = self.policy.starting();
            if present {
                self.absent_since = None;
            } else if !startup || now - *self.absent_since.get_or_insert(now) >= USB_GRACE {
                task.cancelled.store(true, Ordering::Release);
                if startup {
                    self.interrupted.get_or_insert("USB absent");
                }
            }
            if task.finished() {
                let interrupted = self.interrupted.take();
                let detail = interrupted
                    .map(String::from)
                    .or_else(|| task.error())
                    .unwrap_or_else(|| "worker ended without handover".into());
                self.task = None;
                self.detail = line(&self.preparation.step(), &detail);
                self.event("retry_failed", &detail);
                self.policy.completed(
                    now,
                    retryable_preparation(&detail, &self.runtime_sha256)
                        || startup
                            && (interrupted.is_some()
                                || detail == LATE
                                || failure::pcie_not_ready(&detail)),
                    detail.starts_with(UNUSABLE),
                );
                self.save()?;
            } else if task.cancelled.load(Ordering::Acquire) {
                // `budget.stopped` may be left from an earlier ignition.
                if self.policy.state != State::Stopped {
                    self.policy.state = State::Recovering;
                }
            } else if task.ready() {
                // It may wait here longer than TASK_SECONDS; only the cleanup
                // that can follow is timed.
                self.task_started = now;
                if self.policy.state != State::Ready {
                    self.policy.state = State::Ready;
                    self.detail = String::new();
                    self.event(
                        "retry_ready",
                        "probe passed; waiting for handover permission",
                    );
                }
                if let Some(model) = (may_join && present).then(|| task.claim()).flatten() {
                    self.task = None;
                    // carrot's worker inherits modeld's priority when it loads;
                    // this one was loaded in the background. A frame has 0.15 s.
                    if let Some(Err(error)) = model.client.pid().map(follow_frame_thread) {
                        eprintln!("eGPU worker keeps its background priority: {error}");
                    }
                    self.policy.handed_over();
                    self.event("retry_selected", "prepared worker handed to modeld");
                    self.publish(now, true);
                    return Ok(Some(model));
                }
            }
        }
        let startup = self.policy.starting();
        if self.policy.begin(now, present, self.task.is_some()) {
            // Persist consumption before any preparer thread or child can start.
            self.save()?;
            let preparation = self.preparation.clone();
            let prepare = move |cancel| preparation.prepare(cancel, startup);
            self.task = Some(if startup {
                Task::start_held(Arc::clone(&self.health), prepare)
            } else {
                Task::start(Arc::clone(&self.health), prepare)
            });
            self.task_started = now;
            self.absent_since = None;
            self.interrupted = None;
            self.event("retry_started", "internal model remains active");
        }
        if self.policy.state == State::Waiting {
            let reason = if !present {
                "USB absent"
            } else if !self.policy.healthy_for_preparation(now) {
                "internal output not yet healthy for 3s"
            } else {
                "backoff delay"
            };
            if self.last_wait_reason != Some(reason) && now >= self.next_wait_log {
                self.event("retry_waiting", reason);
                self.last_wait_reason = Some(reason);
                self.next_wait_log = now + 5.;
            }
        }
        self.publish(now, false);
        Ok(None)
    }
    /// For the screen only: a failed write ends neither the eGPU nor the drive.
    fn publish(&mut self, now: f64, force: bool) {
        if force || now >= self.next_status {
            let waiting = if self.policy.state == State::Waiting {
                self.last_wait_reason.unwrap_or("")
            } else {
                ""
            };
            let detail = if self.detail.is_empty() {
                waiting
            } else {
                &self.detail
            };
            if let Err(error) = write(
                &self.status,
                &serde_json::json!({"state":self.policy.state,"reason":self.policy.reason,"detail":detail,"attempts":self.policy.budget.attempts,
                "limit":3,"updated":now,"retry_in_seconds":(self.policy.next_attempt-now).max(0.).round()}),
            ) {
                eprintln!("eGPU status not written: {error}");
            }
            self.next_status = now + 1.;
        }
    }
    fn event(&self, event: &str, detail: &str) {
        eprintln!(
            "eGPU {}",
            serde_json::json!({"event":event,"model":self.preparation.model.parent().and_then(Path::file_name).and_then(|name|name.to_str()),
              "attempt":self.policy.budget.attempts,"limit":3,"detail":detail,
              "retryable":retryable(detail,&self.runtime_sha256),"active_model":if event=="retry_selected" {"eGPU"} else {"internal"}})
        );
    }
}
/// The step and the last line of an error, short enough for a screen.
fn line(step: &str, error: &str) -> String {
    let last = error.trim_end().rsplit('\n').next().unwrap_or("");
    format!("{step}: {last}").chars().take(160).collect()
}
fn write(path: &Path, value: &impl serde::Serialize) -> Result<(), Error> {
    let stage = path.with_extension(format!("tmp-{}", std::process::id()));
    fs::write(&stage, serde_json::to_vec(value)?)?;
    fs::rename(stage, path)?;
    Ok(())
}
#[must_use]
pub fn retryable(detail: &str, runtime: &str) -> bool {
    failure::gpu_transport_failure(detail)
        || failure::gpu_usb_link_failure(detail, runtime)
        || failure::gpu_unreachable(detail)
        || detail == "precompiled eGPU worker timed out"
}
#[must_use]
pub fn retryable_preparation(detail: &str, runtime: &str) -> bool {
    let line = detail.trim_end().rsplit('\n').next().unwrap_or("");
    let line = line.strip_prefix("RuntimeError: ").unwrap_or(line);
    let pcie = line
        .strip_prefix("PCIe link not up (LTSSM=0x")
        .and_then(|tail| tail.strip_suffix(')'))
        .is_some_and(|digits| {
            !digits.is_empty() && digits.bytes().all(|value| value.is_ascii_hexdigit())
        });
    retryable(detail, runtime)
        || detail == "eGPU ready wait expired"
        || detail == GONE
        || failure::gpu_worker_busy(detail)
        || failure::gpu_bootloader_timeout(detail, "load")
        || failure::gpu_mapping_timeout(detail, "load")
        || pcie
}
/// JetlinkJoinDriving: the peer may also join while driving straight and
/// steady: fresh controls, moving, the wheel within WARM_JOIN_STEER_DEG, no
/// blinker and no desire (lane change or turn). The runtime adds that its
/// shadow frames kept the peer's history warm.
pub const WARM_JOIN_STEER_DEG: f64 = 5.;
#[must_use]
#[allow(clippy::too_many_arguments)]
pub fn may_join_warm(
    enabled: bool,
    now: f64,
    valid: [bool; 3],
    received: [f64; 3],
    v_ego: f64,
    steering_angle_deg: f64,
    blinker: bool,
    desire: u8,
) -> bool {
    enabled
        && valid
            .into_iter()
            .zip(received)
            .all(|(valid, received)| valid && (0. ..0.25).contains(&(now - received)))
        && v_ego > 3.
        && steering_angle_deg.abs() < WARM_JOIN_STEER_DEG
        && !blinker
        && desire == 0
}
/// Whether openpilot may be controlling the car (`Policy::tolerant`): an old
/// "no" is none. `now` is when the messages were read.
#[must_use]
pub fn may_control(now: f64, valid: bool, received: f64, active: bool) -> bool {
    active || !valid || !(0. ..0.25).contains(&(now - received))
}
#[must_use]
pub fn may_join(
    now: f64,
    valid: [bool; 3],
    received: [f64; 3],
    standstill: bool,
    v_ego: f64,
    steering_pressed: bool,
) -> bool {
    valid
        .into_iter()
        .zip(received)
        .all(|(valid, received)| valid && (0. ..0.25).contains(&(now - received)))
        && ((standstill && v_ego.abs() < 0.01) || steering_pressed)
}

#[cfg(test)]
mod warm_join_tests {
    use super::{may_control, may_join_warm};

    #[test]
    fn an_old_not_controlling_does_not_relax_the_first_load() {
        assert!(!may_control(10., true, 9.9, false));
        assert!(may_control(10., true, 9.9, true));
        assert!(may_control(10., true, 9.5, false));
        assert!(may_control(10., false, 9.9, false));
    }

    #[test]
    fn joins_warm_only_driving_straight_with_the_setting() {
        let ok = |enabled, v, angle, blinker, desire| {
            may_join_warm(enabled, 10., [true; 3], [9.9; 3], v, angle, blinker, desire)
        };
        assert!(ok(true, 25., 1.5, false, 0));
        assert!(!ok(false, 25., 1.5, false, 0), "setting off");
        assert!(!ok(true, 25., 8., false, 0), "in a curve");
        assert!(!ok(true, 25., 1.5, true, 0), "blinker");
        assert!(!ok(true, 25., 1.5, false, 3), "lane change desire");
        assert!(!ok(true, 1., 1.5, false, 0), "creeping");
        assert!(
            !may_join_warm(true, 10., [true; 3], [9.5; 3], 25., 1.5, false, 0),
            "stale controls"
        );
    }
}
