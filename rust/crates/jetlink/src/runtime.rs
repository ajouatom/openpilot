//! Single RPC worker at the frame thread's priority; native execution stays on
//! the frame thread.
use crate::{
    adapter::Adapter,
    contract,
    fault::{Diagnostics, FrameTrace},
    rpc::ProxyClient,
    transition::{ControlState, Decision, Outcome, Phase, Source, Transition},
    Deadline, Error,
};
use openpilot_modeld::prediction::DrivingPrediction;
use std::{
    net::Shutdown,
    os::unix::net::UnixStream,
    path::{Path, PathBuf},
    sync::mpsc::{self, Receiver, SyncSender, TryRecvError},
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

struct Model {
    client: ProxyClient,
    adapter: Adapter,
}
enum Work {
    Connect(PathBuf),
    Infer {
        model: Box<Model>,
        warped: Vec<u8>,
        packed: Vec<f32>,
        frame: u32,
        source_sof: u64,
        deadline: Deadline,
        started: Instant,
        /// When the frame thread handed the warped frame to the worker.
        prepared: Instant,
        trace: FrameTrace,
    },
}
/// Where one peer frame spent its time, in the order it happened: camera warp
/// and input packing on the frame thread, the wait for the RPC worker, the
/// request/reply with the daemon (USB and the peer's inference), and parsing.
/// carrot's model.py reports the same split for a slow frame.
#[derive(Clone, Copy, Debug)]
struct Stages {
    warp: Duration,
    handoff: Duration,
    roundtrip: Duration,
    parse: Duration,
}
impl Stages {
    fn total(&self) -> Duration {
        self.warp + self.handoff + self.roundtrip + self.parse
    }
}
fn slow_frame_line(frame: u32, stages: &Stages) -> String {
    let ms = |duration: Duration| duration.as_secs_f64() * 1000.0;
    format!(
        "Jetlink slow frame {frame}: {:.1} ms; warp {:.1}, handoff {:.1}, roundtrip {:.1}, parse {:.1}",
        ms(stages.total()),
        ms(stages.warp),
        ms(stages.handoff),
        ms(stages.roundtrip),
        ms(stages.parse),
    )
}
enum Complete {
    Connected(Box<Model>),
    Inferred {
        model: Box<Model>,
        output: Box<DrivingPrediction>,
        frame: u32,
        completed_ns: u64,
        stages: Stages,
    },
}
struct PendingFrame {
    frame: u32,
    source: Source,
    deadline: Deadline,
    handed_off: bool,
    trace: FrameTrace,
}
impl PendingFrame {
    fn standby_deadline(&self) -> Deadline {
        Deadline(
            self.deadline
                .0
                .saturating_sub(FRAME_BUDGET_NS - STANDBY_WAIT_NS),
        )
    }
}
#[derive(Clone, Debug)]
pub struct Status {
    pub decision: Decision,
    pub handoff_mono_time: u64,
    pub delay_mono_time: u64,
    pub generation: String,
    pub frame: u32,
    pub execution_ms: f64,
    pub validated: bool,
    pub link_warning: Option<LinkWarning>,
    pub lane_audit: Option<[f32; 7]>,
}
#[derive(Clone, Copy, Debug, serde::Serialize)]
pub struct LinkWarning {
    pub kind: &'static str,
    pub observed_at: f64,
    pub frame_id: u32,
    /// Elapsed time for this frame only. A lost RPC has no completed measurement.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub execution_ms: Option<f64>,
}

pub const LINK_WARNING_SECS: f64 = 2.0;
pub struct FrameInput {
    pub controls: ControlState,
    pub frame: u32,
    pub source_sof: u64,
    pub prepare_only: bool,
    pub camera_ready: bool,
    pub desire: [f32; 8],
    pub traffic: [f32; 2],
    pub action: [f32; 2],
    /// N16 `navigation` (zeros without a route); ignored by other graphs.
    pub navigation: [f32; crate::model_spec::NAVIGATION_FLOATS],
    pub navigation_mode: i64,
}
/// Hard limit for a peer frame and the normal wait without a ready standby.
/// Carrot uses the same client timeout (link.py `timeout=.15`).
pub const FRAME_BUDGET_NS: u64 = 150_000_000;
/// Limit the wait to one frame period when the internal output is ready.
const STANDBY_WAIT_NS: u64 = 50_000_000;
/// A shadow frame slower than this does not qualify the peer for joining.
pub const PROBE_BUDGET: Duration = Duration::from_millis(100);
/// A warm join (JetlinkJoinDriving) needs this many shadow frames in a row
/// answered within a frame period (5 s): a later answer skips the next frame
/// and the peer's history runs unevenly.
pub const WARM_JOIN_FRAMES: u32 = 100;
pub const WARM_FRAME: Duration = Duration::from_millis(50);

/// The peer's frame times over the last two seconds, judged against the
/// comma's 20 Hz. A recurrent graph (N16, Cinque Terre V3) steps its own
/// history once per frame it is sent; a phone that answers in 70 ms (N16 on a
/// Legion Y700's GPU) drops every third camera frame behind it, the graph
/// sees time run unevenly, and its path swung left and right in the car. Too
/// slow on average, the internal model drives and the peer only shadows;
/// it joins again at the usual gate (stopped, or the driver steering) once
/// it is fast again. One slow frame changes nothing.
#[derive(Default)]
pub struct SpeedGate {
    recent: std::collections::VecDeque<f64>,
}
impl SpeedGate {
    /// Joining needs this many frames averaging at most `JOIN_MEAN_MS`.
    pub const JOIN_FRAMES: usize = 20;
    pub const JOIN_MEAN_MS: f64 = 48.0;
    /// Driving, an average over this many frames above `LEAVE_MEAN_MS` leaves.
    pub const LEAVE_FRAMES: usize = 40;
    pub const LEAVE_MEAN_MS: f64 = 52.0;
    pub fn clear(&mut self) {
        self.recent.clear();
    }
    pub fn record(&mut self, ms: f64) {
        if self.recent.len() == Self::LEAVE_FRAMES {
            self.recent.pop_front();
        }
        self.recent.push_back(ms);
    }
    fn mean(&self, frames: usize) -> Option<f64> {
        (self.recent.len() >= frames)
            .then(|| self.recent.iter().rev().take(frames).sum::<f64>() / frames as f64)
    }
    pub fn may_join(&self) -> bool {
        self.mean(Self::JOIN_FRAMES)
            .is_some_and(|mean| mean <= Self::JOIN_MEAN_MS)
    }
    /// The average that makes the driving peer leave, if it is that slow.
    pub fn too_slow(&self) -> Option<f64> {
        self.mean(Self::LEAVE_FRAMES)
            .filter(|mean| *mean > Self::LEAVE_MEAN_MS)
    }
}

pub struct Runtime {
    work: Option<SyncSender<Work>>,
    results: Receiver<Result<Complete, Error>>,
    worker: Option<JoinHandle<()>>,
    identity: Option<contract::Identity>,
    jetson_peer: bool,
    selected_sha: String,
    abandoned: bool,
    path: PathBuf,
    transition: Transition,
    model: Option<Box<Model>>,
    pending: Option<PendingFrame>,
    connecting: bool,
    cancel: Option<UnixStream>,
    retry_at: Instant,
    /// Local outputs produced so far; a cold first execution precedes any join.
    small_runs: u32,
    controls: ControlState,
    deadline: Deadline,
    started: Instant,
    slow_logged: Option<Instant>,
    late_streak: u32,
    /// A shadow frame (sent while the internal model is published) answered
    /// within `PROBE_BUDGET` since the last loss. Joining waits for it, so a
    /// peer that stopped answering never blocks the frame thread.
    probe_passed: bool,
    /// Shadow frames in a row answered within WARM_FRAME.
    shadow_streak: u32,
    /// The connected graph takes N16 navigation inputs.
    navigation_model: bool,
    speed: SpeedGate,
    /// Stage times of the peer frame collected since the last `begin`.
    last_stages: Option<Stages>,
    frame: u32,
    trace: FrameTrace,
    diagnostics: Diagnostics,
    pub status: Status,
    pub detail: String,
}
impl Runtime {
    /// Construct before assigning the realtime frame thread's scheduler/affinity.
    pub fn new(path: &Path) -> Result<Self, Error> {
        let (work_tx, work_rx) = mpsc::sync_channel::<Work>(1);
        let (result_tx, results) = mpsc::sync_channel(1);
        let diagnostics = Diagnostics::start(path, "carrot-jetlink-model-diagnostics.jsonl");
        let worker_diagnostics = diagnostics.clone();
        let worker = thread::Builder::new()
            .name("jetlink-rpc".into())
            .spawn(move || {
                crate::platform::frame_worker();
                while let Ok(work) = work_rx.recv() {
                    let result = execute(work, &worker_diagnostics);
                    if result_tx.send(result).is_err() {
                        break;
                    }
                }
            })?;
        let now = Instant::now();
        Ok(Self {
            work: Some(work_tx),
            results,
            worker: Some(worker),
            identity: None,
            jetson_peer: false,
            selected_sha: contract::SHA256.into(),
            abandoned: false,
            path: path.to_owned(),
            transition: Transition::default(),
            model: None,
            pending: None,
            connecting: false,
            cancel: None,
            retry_at: now,
            small_runs: 0,
            controls: ControlState {
                join_allowed: false,
                warm_join: false,
            },
            deadline: Deadline(0),
            started: now,
            slow_logged: None,
            late_streak: 0,
            probe_passed: false,
            shadow_streak: 0,
            navigation_model: false,
            speed: SpeedGate::default(),
            last_stages: None,
            frame: 0,
            trace: FrameTrace::new(0),
            diagnostics,
            status: Status {
                decision: Decision {
                    source: Source::Native,
                    phase: Phase::Off,
                    loss_latched: false,
                    reset_required: false,
                },
                generation: String::new(),
                handoff_mono_time: 0,
                delay_mono_time: 0,
                frame: 0,
                execution_ms: 0.0,
                validated: false,
                link_warning: None,
                lane_audit: None,
            },
            detail: String::new(),
        })
    }
    fn send(&self, work: Work) -> Result<(), Error> {
        self.work
            .as_ref()
            .ok_or(Error::Closed)?
            .try_send(work)
            .map_err(|_| Error::Contract("RPC worker busy or stopped"))
    }
    fn cancel(&mut self) {
        if let Some(stream) = self.cancel.take() {
            if let Err(error) = stream.shutdown(Shutdown::Both) {
                if error.kind() != std::io::ErrorKind::NotConnected {
                    eprintln!("jetlink cancellation: {error}");
                }
            }
        }
    }
    fn lost(&mut self, error: impl std::fmt::Display) {
        self.status.lane_audit = None;
        let active = self.status.decision.source == Source::Jetlink;
        let active_frame = self
            .pending
            .as_ref()
            .filter(|pending| pending.source == Source::Jetlink && (active || pending.handed_off))
            .map(|pending| pending.frame)
            .or_else(|| active.then_some(self.frame));
        if let Some(frame) = active_frame {
            self.status.handoff_mono_time = crate::now_ns();
            self.warn_link("unstable", frame, None);
            let fault = self.path.with_file_name("carrot-jetlink-fault");
            if let Err(error) = crate::fault::write(&fault, crate::now_ns() as f64 * 1e-9) {
                eprintln!("could not persist active Jetlink fault: {error}");
            }
        }
        self.detail = error.to_string().chars().take(240).collect();
        self.probe_passed = false;
        self.late_streak = 0;
        self.shadow_streak = 0;
        self.speed.clear();
        self.status.decision = self.transition.update(false, self.controls, Outcome::Lost);
        self.cancel();
        self.model = None;
        self.identity = None;
        self.abandoned = true;
        self.retry_at = Instant::now() + Duration::from_secs(5);
        // A cancelled worker is drained before any new work is submitted.
    }
    fn warn_link(&mut self, kind: &'static str, frame_id: u32, execution_ms: Option<f64>) {
        self.status.link_warning = Some(LinkWarning {
            kind,
            observed_at: crate::now_ns() as f64 * 1e-9,
            frame_id,
            execution_ms,
        });
    }
    fn collect(
        &mut self,
        result: Result<Complete, Error>,
        standby: bool,
    ) -> Option<DrivingPrediction> {
        let output = if self.abandoned {
            self.abandoned = false;
            None
        } else {
            self.collect_live(result, standby)
        };
        self.pending = None;
        self.connecting = false;
        output
    }
    fn collect_live(
        &mut self,
        result: Result<Complete, Error>,
        standby: bool,
    ) -> Option<DrivingPrediction> {
        match result {
            Ok(Complete::Connected(_)) if !self.connecting => {
                self.frame_failed(Error::Contract("Unexpected Jetlink connection result"));
                None
            }
            Ok(Complete::Connected(model)) => {
                self.status.link_warning = None;
                self.status.delay_mono_time = 0;
                self.jetson_peer = model.client.jetson_peer;
                self.status.generation = crate::rpc::encode_generation(model.client.generation);
                self.identity = Some(model.client.identity.clone());
                self.selected_sha = model.client.session.spec.sha256.clone();
                self.navigation_model = model.client.session.spec.navigation();
                self.speed.clear();
                match model.client.cancel_handle() {
                    Ok(handle) => self.cancel = Some(handle),
                    Err(error) => {
                        self.lost(error);
                        return None;
                    }
                }
                self.model = Some(model);
                self.detail.clear();
                None
            }
            Ok(Complete::Inferred {
                model,
                output,
                frame,
                completed_ns,
                stages,
            }) => {
                let Some(pending) = self
                    .pending
                    .as_ref()
                    .filter(|pending| pending.frame == frame && completed_ns <= pending.deadline.0)
                else {
                    self.pending_trace().stage("frame_deadline_or_identity");
                    self.frame_failed(Error::Deadline);
                    return None;
                };
                let elapsed = stages.total();
                let sent_by = pending.source;
                let late_standby = standby && completed_ns > pending.standby_deadline().0;
                let discard = pending.handed_off || late_standby;
                if late_standby {
                    self.handoff_to_standby();
                } else if !discard
                    && self.jetson_peer
                    && sent_by == Source::Jetlink
                    && elapsed >= WARM_FRAME
                {
                    // Carry a single event across publications. A late reply
                    // drained after a handoff must not start another phrase.
                    self.status.delay_mono_time = completed_ns;
                }
                self.last_stages = Some(stages);
                // A response can arrive after a later iteration switched to
                // internal. Only work sent as shadow can qualify a new join.
                if sent_by == self.status.decision.source {
                    self.speed.record(elapsed.as_secs_f64() * 1000.0);
                    if sent_by == Source::Native {
                        self.probe_passed = elapsed <= PROBE_BUDGET && self.speed.may_join();
                        self.shadow_streak = if elapsed <= WARM_FRAME {
                            self.shadow_streak.saturating_add(1)
                        } else {
                            0
                        };
                    } else if let Some(mean) = self.speed.too_slow() {
                        // Leaves at the next `begin`; the link stays up.
                        self.probe_passed = false;
                        self.detail = format!(
                            "Jetlink frames average {mean:.0} ms, over the {} ms a 20 Hz frame allows; the internal model drives",
                            SpeedGate::LEAVE_MEAN_MS
                        );
                        eprintln!("{}", self.detail);
                    }
                }
                self.status.execution_ms = elapsed.as_secs_f64() * 1000.0;
                if elapsed > WARM_FRAME && sent_by == Source::Jetlink {
                    self.late_streak = self.late_streak.saturating_add(1);
                    self.warn_link(
                        if self.late_streak >= 2 {
                            "unstable"
                        } else {
                            "delay"
                        },
                        frame,
                        Some(self.status.execution_ms),
                    );
                } else {
                    self.late_streak = 0;
                }
                // As carrot's model.py: report a slow frame at most once a second.
                if elapsed > WARM_FRAME
                    && self
                        .slow_logged
                        .is_none_or(|at| at.elapsed() >= Duration::from_secs(1))
                {
                    self.slow_logged = Some(Instant::now());
                    eprintln!("{}", slow_frame_line(frame, &stages));
                }
                self.status.frame = frame;
                self.status.lane_audit =
                    if !discard && self.jetson_peer && sent_by == Source::Jetlink {
                        model.adapter.lane_audit
                    } else {
                        None
                    };
                self.model = Some(model);
                if discard {
                    None
                } else {
                    Some(*output)
                }
            }
            Err(error) => {
                if self.connecting {
                    self.detail = error.to_string().chars().take(240).collect();
                    self.retry_at = Instant::now() + Duration::from_secs(5);
                } else if self
                    .pending
                    .as_ref()
                    .is_some_and(|pending| pending.handed_off)
                {
                    self.pending_trace().stage("standby_rpc_result");
                    self.frame_failed(error);
                } else {
                    self.lost(error);
                }
                None
            }
        }
    }
    /// Whether frames should carry N16 navigation inputs.
    pub fn navigation_model(&self) -> bool {
        self.navigation_model
    }
    pub fn selected_sha(&self) -> &str {
        &self.selected_sha
    }
    pub fn begin(&mut self, input: FrameInput, warp: impl FnOnce() -> Result<Vec<u8>, Error>) {
        self.status.lane_audit = None;
        let FrameInput {
            controls,
            frame,
            source_sof,
            prepare_only,
            camera_ready,
            desire,
            traffic,
            action,
            navigation,
            navigation_mode,
        } = input;
        self.started = Instant::now();
        self.last_stages = None;
        self.deadline = Deadline(crate::now_ns().saturating_add(FRAME_BUDGET_NS));
        self.frame = frame;
        self.trace = FrameTrace::new(frame);
        self.controls = controls;
        if self.pending.is_some() || self.connecting {
            let deferred = !self.abandoned
                && self
                    .pending
                    .as_ref()
                    .is_some_and(|pending| pending.handed_off);
            let result = self.results.try_recv();
            let expired = deferred
                && matches!(&result, Err(TryRecvError::Empty))
                && self
                    .pending
                    .as_ref()
                    .is_some_and(|pending| pending.deadline.remaining().is_err());
            // A result can enter the queue between the first poll and the
            // expiry check. Its timestamp and the original deadline decide.
            let result = if expired {
                self.results.try_recv()
            } else {
                result
            };
            match result {
                Ok(result) => {
                    self.collect(result, false);
                }
                Err(TryRecvError::Empty) if expired => {
                    self.pending_trace().stage("standby_rpc_timeout");
                    self.frame_failed(Error::Deadline);
                }
                Err(TryRecvError::Empty) => {}
                Err(TryRecvError::Disconnected) => {
                    self.collect(Err(Error::Closed), false);
                }
            }
            if deferred && self.abandoned {
                self.status.validated = false;
                return;
            }
        }
        if self.model.is_none()
            && self.pending.is_none()
            && !self.connecting
            && Instant::now() >= self.retry_at
        {
            self.abandoned = false;
            match self.send(Work::Connect(self.path.clone())) {
                Ok(()) => self.connecting = true,
                Err(error) => self.lost(error),
            }
        }
        if self.status.decision.source == Source::Jetlink
            && self.model.as_ref().is_some_and(|model| model.client.dead())
        {
            self.lost(Error::Closed);
            self.status.validated = false;
            return;
        }
        let ready = self
            .model
            .as_ref()
            .is_some_and(|model| !model.client.dead())
            && camera_ready
            && self.small_runs >= 3
            && self.pending.is_none();
        self.status.validated = ready;
        self.update_source(ready);
        if !ready {
            return;
        }
        let Some(mut model) = self.model.take() else {
            return;
        };
        if self.status.decision.reset_required {
            model.adapter.reset();
        }
        // A camera gap (`prepare_only`) is not a reason to restart the peer
        // model. carrot's model.py runs the full recurrent graph for each
        // received pair and lets the gap show in pose validity. Resetting here
        // cleared the phone's history every few frames whenever its answers
        // took longer than a frame period, and the published path shook.
        let _ = prepare_only;
        let navigation = if navigation_mode == 2
            && model.client.session.spec.sha256 == crate::jetson_pick::T6W5_SHA
        {
            [0.; crate::model_spec::NAVIGATION_FLOATS]
        } else {
            navigation
        };
        self.trace.stage("warp");
        let prepared = warp().and_then(|warped| {
            self.trace.stage("pack");
            let packed = model.adapter.prepare_session(
                &warped,
                desire,
                traffic,
                action,
                &navigation,
                model.client.session.packed_count(),
            )?;
            Ok((warped, packed))
        });
        match prepared {
            Ok((warped, packed)) => {
                self.trace.stage("rpc_handoff");
                match self.send(Work::Infer {
                    model,
                    warped,
                    packed,
                    frame,
                    source_sof,
                    deadline: self.deadline,
                    started: self.started,
                    prepared: Instant::now(),
                    trace: self.trace,
                }) {
                    Ok(()) => {
                        self.pending = Some(PendingFrame {
                            frame,
                            source: self.status.decision.source,
                            deadline: self.deadline,
                            handed_off: false,
                            trace: self.trace,
                        });
                    }
                    Err(error) => self.frame_failed(error),
                }
            }
            Err(error) => self.frame_failed(error),
        }
    }
    fn update_source(&mut self, ready: bool) {
        // Probe before joining so an unresponsive peer never holds modeld
        // for the full frame budget while it is still qualifying.
        let controls = ControlState {
            warm_join: self.controls.warm_join && self.shadow_streak >= WARM_JOIN_FRAMES,
            ..self.controls
        };
        let previous = self.status.decision.source;
        self.status.decision =
            self.transition
                .update(ready && self.probe_passed, controls, Outcome::None);
        if previous != self.status.decision.source {
            self.shadow_streak = 0;
            if previous == Source::Jetlink {
                // Requalify on fresh shadow timings, including after a
                // healthy connection leaves because of its active average.
                self.probe_passed = false;
                self.speed.clear();
            }
        }
    }
    /// Warp, hand-off, round trip and parse of this iteration's peer frame in
    /// ms, when one was collected.
    pub fn frame_stages_ms(&self) -> Option<[f64; 4]> {
        let ms = |duration: Duration| duration.as_secs_f64() * 1000.0;
        self.last_stages.map(|stages| {
            [
                ms(stages.warp),
                ms(stages.handoff),
                ms(stages.roundtrip),
                ms(stages.parse),
            ]
        })
    }
    /// True between `begin` and `finish` when this frame went to the peer and
    /// the peer is the published model.
    pub fn awaiting_frame(&self) -> bool {
        self.status.decision.source == Source::Jetlink
            && self.pending.as_ref().is_some_and(|pending| {
                pending.frame == self.frame && pending.source == Source::Jetlink
            })
    }
    /// An internal output produced outside `finish` (the fallback run after a
    /// lost peer frame) counts toward the warm-up that precedes a join.
    pub fn count_native_output(&mut self) {
        self.small_runs = self.small_runs.saturating_add(1);
    }
    pub fn finish(&mut self, native: Option<DrivingPrediction>) -> Option<DrivingPrediction> {
        self.finish_frame(native, false)
    }
    /// Finish with a validated internal prediction from this same frame.
    /// Give the active peer one frame period to finish. If the internal
    /// prediction takes over, the outstanding RPC keeps its original deadline.
    pub fn finish_with_standby(&mut self, native: DrivingPrediction) -> Option<DrivingPrediction> {
        self.finish_frame(Some(native), true)
    }
    fn finish_frame(
        &mut self,
        native: Option<DrivingPrediction>,
        standby: bool,
    ) -> Option<DrivingPrediction> {
        if native.is_some() {
            self.small_runs = self.small_runs.saturating_add(1);
        }
        if self.status.decision.source != Source::Jetlink {
            return native;
        }
        if !self.awaiting_frame() {
            self.trace.stage("no_external_frame");
            self.diagnostics.record(self.trace, "primary_failed", None);
            self.lost("No external frame available");
            return native;
        }
        let result = self.deadline.remaining().and_then(|remaining| {
            let wait = self
                .pending
                .as_ref()
                .filter(|_| standby)
                .map_or(remaining, |pending| {
                    pending
                        .standby_deadline()
                        .remaining()
                        .unwrap_or(Duration::ZERO)
                        .min(remaining)
                });
            match self.results.recv_timeout(wait) {
                Ok(result) => Ok(Some(result)),
                Err(mpsc::RecvTimeoutError::Timeout) if standby => {
                    // Check once more for a worker completion racing the
                    // timeout. The worker timestamp enforces the original cutoff.
                    match self.results.try_recv() {
                        Ok(result) => Ok(Some(result)),
                        Err(TryRecvError::Empty) => Ok(None),
                        Err(TryRecvError::Disconnected) => Err(Error::Deadline),
                    }
                }
                Err(_) => Err(Error::Deadline),
            }
        });
        match result {
            Ok(Some(result)) => {
                let output = self.collect(result, standby);
                if output.is_none() {
                    return native;
                }
                if self.status.frame != self.frame || crate::now_ns() > self.deadline.0 {
                    self.trace.stage("frame_deadline_or_identity");
                    self.frame_failed(Error::Deadline);
                    native
                } else {
                    output
                }
            }
            Ok(None) if self.deadline.remaining().is_ok() => {
                self.handoff_to_standby();
                native
            }
            Ok(None) | Err(_) => {
                self.trace.stage("frame_thread_wait");
                self.frame_failed(Error::Deadline);
                native
            }
        }
    }
    fn handoff_to_standby(&mut self) {
        self.status.handoff_mono_time = crate::now_ns();
        if let Some(pending) = &mut self.pending {
            if self.jetson_peer && pending.source == Source::Jetlink && !pending.handed_off {
                self.status.delay_mono_time = self.status.handoff_mono_time;
            }
            pending.handed_off = true;
        }
        self.status.validated = false;
        self.update_source(false);
    }
    pub fn valid_at_publish(&mut self) -> bool {
        if self.status.decision.source == Source::Jetlink && crate::now_ns() > self.deadline.0 {
            self.trace.stage("publication_deadline");
            self.diagnostics
                .record(self.trace, "primary_failed", Some(&Error::Deadline));
            self.lost("Jetlink publication exceeded its frame budget");
            return false;
        }
        !(self.status.decision.loss_latched && crate::now_ns() > self.deadline.0)
    }
    fn pending_trace(&mut self) -> &mut FrameTrace {
        match &mut self.pending {
            Some(pending) if pending.handed_off => &mut pending.trace,
            _ => &mut self.trace,
        }
    }
    fn frame_failed(&mut self, error: Error) {
        // A true timeout also counts when selfdrived is not engaged. The
        // takeover alert always wins. A drained standby request already spoke.
        if self.jetson_peer && matches!(error, Error::Deadline) {
            let now = crate::now_ns();
            if self.pending.as_ref().is_some_and(|p| {
                p.source == Source::Jetlink && !p.handed_off && now >= p.standby_deadline().0
            }) {
                self.status.delay_mono_time = now;
            }
        }
        let trace = *self.pending_trace();
        self.diagnostics
            .record(trace, "primary_failed", Some(&error));
        self.lost(error);
    }
}
fn execute(work: Work, diagnostics: &Diagnostics) -> Result<Complete, Error> {
    match work {
        Work::Connect(path) => {
            let client = ProxyClient::connect(&path)?;
            let adapter = Adapter::for_spec(&client.session.spec)?;
            Ok(Complete::Connected(Box::new(Model { client, adapter })))
        }
        Work::Infer {
            mut model,
            warped,
            packed,
            frame,
            source_sof,
            deadline,
            started,
            prepared,
            mut trace,
        } => {
            let picked_up = Instant::now();
            model.client.set_source_sof(source_sof);
            let parsed = (|| {
                let values = model.client.infer_traced(
                    frame,
                    &warped,
                    &packed,
                    deadline,
                    model.adapter.reset_next(),
                    &mut trace,
                )?;
                let replied = Instant::now();
                trace.stage("parse");
                let output = Box::new(model.adapter.parse(&values, deadline)?);
                Ok::<_, Error>((output, replied))
            })();
            let (output, replied) = match parsed {
                Ok(output) => output,
                Err(error) => {
                    diagnostics.record(trace, "primary_failed", Some(&error));
                    return Err(error);
                }
            };
            Ok(Complete::Inferred {
                model,
                output,
                frame,
                completed_ns: crate::now_ns(),
                stages: Stages {
                    warp: prepared.saturating_duration_since(started),
                    handoff: picked_up.saturating_duration_since(prepared),
                    roundtrip: replied.saturating_duration_since(picked_up),
                    parse: replied.elapsed(),
                },
            })
        }
    }
}
impl Drop for Runtime {
    fn drop(&mut self) {
        self.cancel();
        self.work.take();
        // Connect is bounded at 500ms and inference by FRAME_BUDGET_NS.
        let until = Instant::now() + Duration::from_millis(600);
        while self
            .worker
            .as_ref()
            .is_some_and(|worker| !worker.is_finished())
            && Instant::now() < until
        {
            match self.results.recv_timeout(Duration::from_millis(5)) {
                Ok(_) => {}
                Err(mpsc::RecvTimeoutError::Timeout) => {}
                Err(mpsc::RecvTimeoutError::Disconnected) => break,
            }
        }
        if let Some(worker) = self.worker.take() {
            if worker.is_finished() {
                if worker.join().is_err() {
                    eprintln!("jetlink RPC worker panicked");
                }
            } else {
                eprintln!("jetlink RPC worker did not stop within 600ms");
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FRAME: u32 = 812;
    const STANDBY: f32 = 1.;
    const PEER: f32 = 2.;

    struct TestRuntime {
        runtime: Runtime,
        results: SyncSender<Result<Complete, Error>>,
        work: Receiver<Work>,
        dir: tempfile::TempDir,
    }
    impl TestRuntime {
        fn new() -> Self {
            let dir = tempfile::tempdir().unwrap();
            let mut runtime = Runtime::new(&dir.path().join("jetlink.sock")).unwrap();
            runtime.work.take();
            runtime.worker.take().unwrap().join().unwrap();
            let (work_tx, work) = mpsc::sync_channel(1);
            let (results, result_rx) = mpsc::sync_channel(1);
            runtime.work = Some(work_tx);
            runtime.results = result_rx;
            Self {
                runtime,
                results,
                work,
                dir,
            }
        }
        fn activate(&mut self) {
            self.runtime.controls.warm_join = true;
            self.runtime.shadow_streak = WARM_JOIN_FRAMES;
            self.runtime.probe_passed = true;
            self.runtime.update_source(true);
            assert_eq!(self.runtime.status.decision.source, Source::Jetlink);
            assert_eq!(self.runtime.shadow_streak, 0);
        }
        fn submit(&mut self, frame: u32, remaining_ns: u64) {
            self.runtime.frame = frame;
            self.runtime.trace = FrameTrace::new(frame);
            let deadline = Deadline(crate::now_ns() + remaining_ns);
            self.runtime.deadline = deadline;
            self.runtime.pending = Some(PendingFrame {
                frame,
                source: self.runtime.status.decision.source,
                deadline,
                handed_off: false,
                trace: self.runtime.trace,
            });
        }
        fn begin(&mut self, frame: u32, camera_ready: bool) {
            self.runtime.begin(
                FrameInput {
                    controls: self.runtime.controls,
                    frame,
                    source_sof: 0,
                    prepare_only: false,
                    camera_ready,
                    desire: [0.; 8],
                    traffic: [0.; 2],
                    action: [0.; 2],
                    navigation: [0.; crate::model_spec::NAVIGATION_FLOATS],
                    navigation_mode: 0,
                },
                || panic!("no new inference should start"),
            );
        }
        fn fault_exists(&self) -> bool {
            self.dir.path().join("carrot-jetlink-fault").exists()
        }
        fn assert_active_loss(&self) {
            assert_eq!(self.runtime.status.decision.source, Source::Native);
            assert_eq!(self.runtime.status.decision.phase, Phase::Lost);
            assert!(self.fault_exists());
            let warning = self.runtime.status.link_warning.unwrap();
            assert_eq!(warning.kind, "unstable");
            assert_eq!(warning.frame_id, FRAME);
            assert_eq!(warning.execution_ms, None);
            assert!(self.runtime.cancel.is_none());
        }
    }

    fn model() -> (Box<Model>, UnixStream) {
        let (stream, mut peer) = UnixStream::pair().unwrap();
        let hello = crate::rpc::Hello {
            ready: true,
            jetson_peer: true,
            generation: "0123456789abcdef0123456789abcdef".into(),
            spec: contract::contract().unwrap(),
            identity: contract::Identity::new(),
            protocol: 2,
            shared_input: false,
        };
        let mut reply = vec![b'J'];
        reply.extend(serde_json::to_vec(&hello).unwrap());
        crate::rpc::send_packet(
            &mut peer,
            &reply,
            Deadline::after(Duration::from_secs(2)).unwrap(),
        )
        .unwrap();
        let client = ProxyClient::from_stream(stream).unwrap();
        let adapter = Adapter::for_spec(&client.session.spec).unwrap();
        (Box::new(Model { client, adapter }), peer)
    }

    fn prediction(marker: f32) -> DrivingPrediction {
        use openpilot_modeld::parse::Normal;
        fn zeros<const N: usize>() -> Normal<N> {
            Normal {
                mean: [0.; N],
                std: [0.; N],
            }
        }
        let mut plan = [[0.; 15]; 33];
        plan[0][0] = marker;
        DrivingPrediction {
            plan,
            plan_std: [[0.; 15]; 33],
            pose: zeros(),
            wide_euler: zeros(),
            road_transform: zeros(),
            lanes: zeros(),
            edges: zeros(),
            leads: zeros(),
            lane_prob: [0.; 8],
            lead_prob: [0.; 3],
            meta: [0.; 55],
            desire_state: [0.; 8],
            desire_prediction: [0.; 32],
            direct_action: None,
            direct_curvature: None,
            noo_aux: None,
        }
    }

    fn complete(model: Box<Model>, frame: u32, completed_ns: u64, elapsed_ms: u64) -> Complete {
        Complete::Inferred {
            model,
            output: Box::new(prediction(PEER)),
            frame,
            completed_ns,
            stages: Stages {
                warp: Duration::ZERO,
                handoff: Duration::ZERO,
                roundtrip: Duration::from_millis(elapsed_ms),
                parse: Duration::ZERO,
            },
        }
    }

    #[test]
    fn link_warning_keeps_the_measured_frame_until_the_next_event() {
        let mut test = TestRuntime::new();
        let (mut model, _peer) = model();
        test.activate();
        for (frame, elapsed, kind, warned_frame, warned_ms) in [
            (28177, 59, "delay", 28177, 59.0),
            (28178, 38, "delay", 28177, 59.0),
            (28179, 61, "delay", 28179, 61.0),
            (28180, 66, "unstable", 28180, 66.0),
            (28181, 72, "unstable", 28181, 72.0),
        ] {
            test.submit(frame, FRAME_BUDGET_NS);
            let result = complete(model, frame, 0, elapsed);
            test.runtime.collect(Ok(result), false);
            let status = &test.runtime.status;
            assert_eq!(status.execution_ms, elapsed as f64);
            let warning = status.link_warning.unwrap();
            assert_eq!(warning.kind, kind);
            assert_eq!(warning.frame_id, warned_frame);
            assert_eq!(warning.execution_ms, Some(warned_ms));
            model = test.runtime.model.take().unwrap();
        }
        test.runtime.lost(Error::Deadline);
        assert_eq!(test.runtime.status.link_warning.unwrap().execution_ms, None);
        test.runtime.retry_at = Instant::now();
        test.begin(28182, false);
        assert!(matches!(test.work.try_recv(), Ok(Work::Connect(_))));
        test.runtime.collect(Ok(Complete::Connected(model)), false);
        assert!(test.runtime.status.link_warning.is_none());
    }

    #[test]
    fn delay_voice_for_a_primary_timeout_preserves_loss_and_excludes_early_disconnects() {
        for (remaining, audible) in [(0, true), (149_000_000, false)] {
            let mut test = TestRuntime::new();
            test.activate();
            test.runtime.jetson_peer = true;
            test.submit(FRAME, remaining);
            test.runtime.frame_failed(Error::Deadline);
            assert_eq!(test.runtime.status.delay_mono_time != 0, audible);
            assert!(test.fault_exists());
        }
    }

    #[test]
    fn voice_marks_only_slow_primary_jetson_work_and_clears_on_connect() {
        for (jetson, primary, elapsed, audible) in [
            (true, true, 49_999_999, false),
            (true, true, 50_000_000, true),
            (true, true, 51_000_000, true),
            (false, true, 51_000_000, false),
            (true, false, 51_000_000, false),
        ] {
            let mut test = TestRuntime::new();
            let (mut peer, _stream) = model();
            assert!(peer.client.jetson_peer);
            peer.client.jetson_peer = jetson;
            test.runtime.status.delay_mono_time = 999;
            test.runtime.connecting = true;
            test.runtime.collect(Ok(Complete::Connected(peer)), false);
            assert_eq!(test.runtime.status.delay_mono_time, 0);
            if primary {
                test.activate();
            }
            test.submit(FRAME, 90_000_000);
            let done = test.runtime.deadline.0 - FRAME_BUDGET_NS + elapsed;
            let mut result = complete(test.runtime.model.take().unwrap(), FRAME, done, 0);
            if let Complete::Inferred { stages, .. } = &mut result {
                stages.roundtrip = Duration::from_nanos(elapsed);
            }
            test.runtime.collect(Ok(result), false);
            assert_eq!(
                test.runtime.status.delay_mono_time,
                if audible { done } else { 0 }
            );
        }
    }

    #[test]
    fn standby_prioritizes_a_queued_on_time_peer_and_hands_off_a_51_ms_reply() {
        for elapsed_ms in [50, 51] {
            let mut test = TestRuntime::new();
            let (model, _peer) = model();
            test.runtime.cancel = Some(model.client.cancel_handle().unwrap());
            test.activate();
            // Call finish after the soft cutoff but with time left on the RPC.
            test.submit(FRAME, 80_000_000);
            let completed_ns = test.runtime.deadline.0 - (150 - elapsed_ms) * 1_000_000;
            test.results
                .send(Ok(complete(model, FRAME, completed_ns, elapsed_ms)))
                .unwrap();
            let output = test
                .runtime
                .finish_with_standby(prediction(STANDBY))
                .unwrap();
            assert_eq!(test.runtime.small_runs, 1);
            assert!(test.runtime.pending.is_none());
            assert!(test.runtime.cancel.is_some());
            assert!(!test.fault_exists());
            if elapsed_ms == 50 {
                assert_eq!(test.runtime.status.handoff_mono_time, 0);
                assert_eq!(output.plan[0][0], PEER);
                assert_eq!(test.runtime.status.decision.source, Source::Jetlink);
                assert!(test.runtime.status.link_warning.is_none());
            } else {
                assert_ne!(test.runtime.status.handoff_mono_time, 0);
                assert_eq!(output.plan[0][0], STANDBY);
                assert_eq!(test.runtime.status.decision.source, Source::Native);
                assert_eq!(test.runtime.status.link_warning.unwrap().kind, "delay");
                assert!(test.runtime.model.is_some());
                assert!(!test.runtime.probe_passed);
                assert_eq!(test.runtime.shadow_streak, 0);
            }
        }
    }

    #[test]
    fn standby_drains_the_original_rpc_before_accepting_new_work() {
        let mut test = TestRuntime::new();
        let (model, _peer) = model();
        test.runtime.jetson_peer = true;
        test.runtime.cancel = Some(model.client.cancel_handle().unwrap());
        test.activate();
        test.submit(FRAME, 80_000_000);
        test.runtime.warn_link("delay", FRAME - 1, Some(55.0));
        let deadline = test.runtime.deadline.0;
        let output = test
            .runtime
            .finish_with_standby(prediction(STANDBY))
            .unwrap();
        assert_eq!(output.plan[0][0], STANDBY);
        assert_eq!(test.runtime.status.decision.source, Source::Native);
        assert_eq!(
            test.runtime.status.link_warning.unwrap().frame_id,
            FRAME - 1
        );
        assert!(!test.fault_exists());
        test.begin(FRAME + 1, true);
        assert!(matches!(test.work.try_recv(), Err(TryRecvError::Empty)));
        let pending = test.runtime.pending.as_ref().unwrap();
        assert!(pending.handed_off);
        assert_eq!(pending.deadline.0, deadline);
        let announced = test.runtime.status.delay_mono_time;
        assert_ne!(announced, 0);
        // Collect after the original deadline, while the worker's stamp
        // still shows that its result completed within the original budget.
        let expired = crate::now_ns() - 1;
        test.runtime.pending.as_mut().unwrap().deadline = Deadline(expired);
        test.results
            .send(Ok(complete(model, FRAME, expired - 99_000_000, 51)))
            .unwrap();
        test.begin(FRAME + 2, false);
        assert!(test.runtime.pending.is_none());
        assert_eq!(test.runtime.status.delay_mono_time, announced);
        assert!(test.runtime.model.is_some());
        assert!(test.runtime.cancel.is_some());
        assert_eq!(test.runtime.status.decision.source, Source::Native);
        assert!(!test.fault_exists());
        assert!(test.runtime.speed.recent.is_empty());
        assert_eq!(test.runtime.shadow_streak, 0);
    }

    #[test]
    fn deferred_active_failure_keeps_the_original_fault_and_rejects_stale_results() {
        for case in [
            "rpc error",
            "wrong frame",
            "late response",
            "missing response",
        ] {
            let mut test = TestRuntime::new();
            let (model, _peer) = model();
            test.runtime.cancel = Some(model.client.cancel_handle().unwrap());
            test.activate();
            test.submit(FRAME, 80_000_000);
            assert!(test
                .runtime
                .finish_with_standby(prediction(STANDBY))
                .is_some());
            let deadline = test.runtime.pending.as_ref().unwrap().deadline.0;
            let stale = match case {
                "rpc error" => {
                    test.results.send(Err(Error::Closed)).unwrap();
                    None
                }
                "wrong frame" => {
                    test.results
                        .send(Ok(complete(model, FRAME + 1, deadline - 1, 149)))
                        .unwrap();
                    None
                }
                "late response" => {
                    test.results
                        .send(Ok(complete(model, FRAME, deadline + 1, 151)))
                        .unwrap();
                    None
                }
                _ => {
                    test.runtime.pending.as_mut().unwrap().deadline = Deadline(0);
                    Some(model)
                }
            };
            test.begin(FRAME + 1, true);
            test.assert_active_loss();
            assert!(matches!(test.work.try_recv(), Err(TryRecvError::Empty)));
            if let Some(model) = stale {
                assert!(test.runtime.pending.is_some());
                test.results
                    .send(Ok(complete(model, FRAME, deadline, 150)))
                    .unwrap();
                test.begin(FRAME + 2, true);
                assert!(test.runtime.pending.is_none());
                assert!(test.runtime.model.is_none());
                assert!(test.runtime.cancel.is_none());
                assert!(test.fault_exists());
                assert_eq!(test.runtime.status.link_warning.unwrap().frame_id, FRAME);
                assert_eq!(test.runtime.shadow_streak, 0);
            }
        }
    }

    #[test]
    fn legacy_finish_preserves_native_pass_through_and_the_normal_wait() {
        let mut test = TestRuntime::new();
        let output = test.runtime.finish(Some(prediction(STANDBY))).unwrap();
        assert_eq!(output.plan[0][0], STANDBY);
        assert_eq!(test.runtime.small_runs, 1);
        let (model, _peer) = model();
        test.activate();
        test.submit(FRAME, 80_000_000);
        let completed_ns = test.runtime.deadline.0 - 99_000_000;
        test.results
            .send(Ok(complete(model, FRAME, completed_ns, 51)))
            .unwrap();
        let output = test.runtime.finish(Some(prediction(STANDBY))).unwrap();
        assert_eq!(output.plan[0][0], PEER);
        assert_eq!(test.runtime.status.decision.source, Source::Jetlink);
        assert_eq!(test.runtime.small_runs, 2);
        assert!(!test.fault_exists());
        test.submit(FRAME, 0);
        assert!(test.runtime.finish(None).is_none());
        test.assert_active_loss();
        assert_eq!(test.runtime.small_runs, 2);
    }

    #[test]
    fn missing_active_submission_still_faults_with_a_ready_standby() {
        let mut test = TestRuntime::new();
        test.activate();
        test.runtime.frame = FRAME;
        let output = test
            .runtime
            .finish_with_standby(prediction(STANDBY))
            .unwrap();
        assert_eq!(output.plan[0][0], STANDBY);
        test.assert_active_loss();
        assert_eq!(test.runtime.small_runs, 1);
    }

    #[test]
    fn leaving_on_average_requires_a_new_run_of_shadow_frames() {
        let mut test = TestRuntime::new();
        let (mut model, _peer) = model();
        test.activate();
        for frame in 0..SpeedGate::LEAVE_FRAMES as u32 {
            test.submit(frame, FRAME_BUDGET_NS);
            assert!(test
                .runtime
                .collect(Ok(complete(model, frame, 0, 70)), false)
                .is_some());
            model = test.runtime.model.take().unwrap();
        }
        assert!(test.runtime.speed.too_slow().is_some());
        test.runtime.update_source(true);
        assert_eq!(test.runtime.status.decision.source, Source::Native);
        assert!(test.runtime.speed.recent.is_empty());
        assert!(!test.runtime.probe_passed);
        for frame in 0..WARM_JOIN_FRAMES {
            test.submit(frame, FRAME_BUDGET_NS);
            assert!(test
                .runtime
                .collect(Ok(complete(model, frame, 0, 20)), false)
                .is_some());
            model = test.runtime.model.take().unwrap();
            test.runtime.update_source(true);
            assert_eq!(
                test.runtime.status.decision.source,
                if frame + 1 == WARM_JOIN_FRAMES {
                    Source::Jetlink
                } else {
                    Source::Native
                },
            );
        }
        assert_eq!(test.runtime.shadow_streak, 0);
    }

    #[test]
    fn speed_gate_keeps_a_fast_peer_and_benches_a_slow_one() {
        let mut gate = SpeedGate::default();
        for _ in 0..19 {
            gate.record(45.);
        }
        assert!(!gate.may_join(), "too few frames to judge");
        gate.record(45.);
        assert!(gate.may_join());
        // The user's N16 on a Snapdragon 8 Gen 2 (route cb4): 45.5 ms on
        // average, one frame in thirty over 50 ms, a rare one near 97 ms.
        for i in 0..80 {
            gate.record(match i % 30 {
                0 => 52.,
                15 if i == 45 => 97.,
                _ => 45.5,
            });
        }
        assert!(
            gate.too_slow().is_none(),
            "a rare slow frame never benches it"
        );
        for _ in 0..20 {
            gate.record(45.5);
        }
        assert!(gate.may_join());
        // N16 on a Legion Y700's GPU.
        let mut slow = SpeedGate::default();
        for _ in 0..40 {
            slow.record(70.);
        }
        assert!(!slow.may_join());
        assert!(slow
            .too_slow()
            .is_some_and(|mean| (mean - 70.).abs() < 1e-9));
        slow.clear();
        assert!(slow.too_slow().is_none());
    }

    #[test]
    fn slow_frame_line_keeps_the_total_first_and_names_each_stage() {
        let stages = Stages {
            warp: Duration::from_micros(4_200),
            handoff: Duration::from_micros(300),
            roundtrip: Duration::from_micros(57_000),
            parse: Duration::from_micros(1_500),
        };
        assert_eq!(stages.total(), Duration::from_micros(63_000));
        assert_eq!(
            slow_frame_line(812, &stages),
            "Jetlink slow frame 812: 63.0 ms; warp 4.2, handoff 0.3, roundtrip 57.0, parse 1.5"
        );
    }
}
