//! Single RPC worker at the frame thread's priority. CPU camera preparation
//! runs there too, leaving the frame thread free to run the internal model.
use crate::{
    adapter::Adapter,
    contract,
    model_spec::WorldViewMode,
    noo_v8::{NooV8, Row, Turn},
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

/// Per-session camera buffers travel with the model. The frame thread writes
/// snapshots and GPU results, the RPC worker completes the wire image in place.
/// Only the worker owns the processor (including any LUTs and scratch space).
pub trait CameraWorker: Send + 'static {
    type Frame: AsRef<[u8]> + Send + 'static;
    fn allocate(&self, mode: WorldViewMode, warped_bytes: usize) -> Self::Frame;
    fn warp(&mut self, mode: WorldViewMode, camera: &mut Self::Frame) -> Result<(), Error>;
}

/// Clients that supply an already warped image via `Runtime::new`.
impl CameraWorker for () {
    type Frame = Vec<u8>;
    fn allocate(&self, _: WorldViewMode, _: usize) -> Self::Frame {
        Vec::new()
    }
    fn warp(&mut self, _: WorldViewMode, _: &mut Self::Frame) -> Result<(), Error> {
        Ok(())
    }
}

struct Model<F> {
    client: ProxyClient,
    camera: F,
    adapter: Adapter,
    /// carrot's Springbock NOO v8 only.
    noo: Option<NooV8>,
}
enum Work<F> {
    Connect(PathBuf),
    Infer {
        model: Box<Model<F>>,
        mode: WorldViewMode,
        packed: Vec<f32>,
        frame: u32,
        source_sof: u64,
        turn: Turn,
        deadline: Deadline,
        started: Instant,
        /// When the frame thread handed its buffers to the worker.
        prepared: Instant,
    },
}
/// Warp combines frame-thread preparation and worker-side camera processing.
/// Handoff counts only the wait for the RPC worker. Roundtrip includes USB
/// and the peer's inference.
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
enum Complete<F> {
    Connected(Box<Model<F>>),
    Inferred {
        model: Box<Model<F>>,
        output: Box<DrivingPrediction>,
        /// All of a Parallax graph's outputs, for the frame thread.
        row: Option<Row>,
        frame: u32,
        stages: Stages,
    },
}
#[derive(Clone, Debug)]
pub struct Status {
    pub decision: Decision,
    pub generation: String,
    pub frame: u32,
    pub execution_ms: f64,
    pub validated: bool,
}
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
    /// The car's speed and route, for a NOO v8 graph.
    pub turn: Turn,
    /// Motion/sensor/NOO tail for a Jetson-hosted Parallax v2 session.
    pub host_parallax_tail: Option<Vec<f32>>,
}
/// How long modeld waits for the peer's answer to one frame: carrot's local
/// client timeout (link.py `timeout=.15`). A frame slower than 50 ms is late,
/// not lost. With a 50 ms budget every late frame swapped the published model
/// to the internal one for five seconds and back, twice a minute in the car.
pub const FRAME_BUDGET_NS: u64 = 150_000_000;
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

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WorldViewSlices {
    pub traj: [usize; 2],
    pub mode_logits: [usize; 2],
    pub costs: [usize; 2],
    pub intent: [usize; 2],
    pub stop_reason: [usize; 2],
    pub ctrl: [usize; 2],
}

impl WorldViewSlices {
    pub fn from_spec(spec: &crate::model_spec::ModelSpec) -> Option<Self> {
        if !spec.worldview() {
            return None;
        }
        Some(Self {
            traj: spec.range("wv_traj").ok()?,
            mode_logits: spec.range("wv_mode_logits").ok()?,
            costs: spec.range("wv_costs").ok()?,
            intent: spec.range("wv_intent").ok()?,
            stop_reason: spec.range("wv_stop_reason").ok()?,
            ctrl: spec.range("wv_ctrl").ok()?,
        })
    }
}

pub struct Runtime<F = Vec<u8>> {
    work: Option<SyncSender<Work<F>>>,
    results: Receiver<Result<Complete<F>, Error>>,
    worker: Option<JoinHandle<()>>,
    identity: Option<contract::Identity>,
    selected_sha: String,
    abandoned: bool,
    path: PathBuf,
    transition: Transition,
    model: Option<Box<Model<F>>>,
    pending: bool,
    connecting: bool,
    cancel: Option<UnixStream>,
    retry_at: Instant,
    /// Local outputs produced so far; a cold first execution precedes any join.
    small_runs: u32,
    controls: ControlState,
    deadline: Deadline,
    started: Instant,
    slow_logged: Option<Instant>,
    /// A shadow frame (sent while the internal model is published) answered
    /// within `PROBE_BUDGET` since the last loss. Joining waits for it, so a
    /// peer that stopped answering never blocks the frame thread.
    probe_passed: bool,
    /// Shadow frames in a row answered within WARM_FRAME.
    shadow_streak: u32,
    /// The connected graph takes N16 navigation inputs.
    navigation_model: bool,
    /// It is Springbock with Parallax's camera features / with NOO v8 too.
    parallax_model: bool,
    noo_v8: bool,
    kr47: bool,
    /// Stable even while the model is on the RPC worker.
    worldview_mode: WorldViewMode,
    worldview_slices: Option<WorldViewSlices>,
    /// Negotiated Jetson-hosted Parallax/NOO v8 v2 wire mode, if any.
    host_parallax: Option<crate::parallax_wire::Mode>,
    /// The last collected frame's outputs, for a Parallax graph.
    row: Option<Row>,
    speed: SpeedGate,
    /// Stage times of the peer frame collected since the last `begin`.
    last_stages: Option<Stages>,
    frame: u32,
    pub status: Status,
    pub detail: String,
}
impl Runtime {
    pub fn new(path: &Path) -> Result<Self, Error> {
        Self::with_camera_worker(path, ())
    }
}
impl<F> Runtime<F> {
    pub fn with_camera_worker(
        path: &Path,
        mut camera: impl CameraWorker<Frame = F>,
    ) -> Result<Self, Error>
    where
        F: Send + 'static,
    {
        let (work_tx, work_rx) = mpsc::sync_channel::<Work<F>>(1);
        let (result_tx, results) = mpsc::sync_channel(1);
        let worker = thread::Builder::new()
            .name("jetlink-rpc".into())
            .spawn(move || {
                let off_core = crate::platform::frame_worker();
                while let Ok(work) = work_rx.recv() {
                    let result = execute(work, &mut camera, off_core);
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
            selected_sha: contract::SHA256.into(),
            abandoned: false,
            path: path.to_owned(),
            transition: Transition::default(),
            model: None,
            pending: false,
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
            probe_passed: false,
            shadow_streak: 0,
            navigation_model: false,
            parallax_model: false,
            noo_v8: false,
            kr47: false,
            worldview_mode: WorldViewMode::None,
            worldview_slices: None,
            host_parallax: None,
            row: None,
            speed: SpeedGate::default(),
            last_stages: None,
            frame: 0,
            status: Status {
                decision: Decision {
                    source: Source::Native,
                    phase: Phase::Off,
                    loss_latched: false,
                    reset_required: false,
                },
                generation: String::new(),
                frame: 0,
                execution_ms: 0.0,
                validated: false,
            },
            detail: String::new(),
        })
    }
    fn send(&self, work: Work<F>) -> Result<(), Error> {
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
        if self.status.decision.source == Source::Jetlink {
            let fault = self.path.with_file_name("carrot-jetlink-fault");
            if let Err(error) = crate::fault::write(&fault, crate::now_ns() as f64 * 1e-9) {
                eprintln!("could not persist active Jetlink fault: {error}");
            }
        }
        self.detail = error.to_string().chars().take(240).collect();
        self.probe_passed = false;
        self.shadow_streak = 0;
        self.status.decision = self.transition.update(false, self.controls, Outcome::Lost);
        self.cancel();
        self.model = None;
        self.kr47 = false;
        self.worldview_mode = WorldViewMode::None;
        self.worldview_slices = None;
        self.row = None;
        self.identity = None;
        self.abandoned = true;
        self.retry_at = Instant::now() + Duration::from_secs(5);
        // A cancelled worker is drained before any new work is submitted.
    }
    fn collect(&mut self, result: Result<Complete<F>, Error>) -> Option<DrivingPrediction> {
        let was_connecting = self.connecting;
        self.pending = false;
        self.connecting = false;
        if self.abandoned {
            self.abandoned = false;
            return None;
        }
        match result {
            Ok(Complete::Connected(model)) => {
                self.status.generation = crate::rpc::encode_generation(model.client.generation);
                self.identity = Some(model.client.identity.clone());
                self.selected_sha = model.client.session.spec.sha256.clone();
                self.host_parallax = model.client.session.host_parallax;
                self.navigation_model = model.client.session.spec.navigation()
                    || self
                        .host_parallax
                        .is_some_and(crate::parallax_wire::Mode::is_noo_v8);
                self.parallax_model =
                    model.client.session.spec.parallax() || self.host_parallax.is_some();
                self.noo_v8 = model.noo.is_some()
                    || self
                        .host_parallax
                        .is_some_and(crate::parallax_wire::Mode::is_noo_v8);
                // A named slice is a versioned opt-in, independent of the
                // filename. Do not inject history into N16 or NOO v8.
                let spec = &model.client.session.spec;
                self.worldview_mode = spec.worldview_mode();
                self.worldview_slices = WorldViewSlices::from_spec(spec);
                self.kr47 = self.navigation_model
                    && !self.parallax_model
                    && !self.noo_v8
                    && spec
                        .range(openpilot_modeld::prediction::KR_LATERAL)
                        .is_ok_and(|[a, b]| b - a == openpilot_modeld::prediction::KR_LATERAL_LEN)
                    && spec
                        .range("noo_aux")
                        .is_ok_and(|[a, b]| b - a == openpilot_modeld::prediction::NOO_AUX_LEN);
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
                row,
                frame,
                stages,
            }) => {
                self.row = row;
                let elapsed = stages.total();
                self.last_stages = Some(stages);
                // Collected for a frame sent while the internal model was
                // published: a shadow frame, which qualifies (or not) a join.
                self.speed.record(elapsed.as_secs_f64() * 1000.0);
                if self.status.decision.source != Source::Jetlink {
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
                self.status.execution_ms = elapsed.as_secs_f64() * 1000.0;
                // As carrot's model.py: a frame over 50 ms is reported, at most
                // once a second, and still used.
                if elapsed > Duration::from_millis(50)
                    && self
                        .slow_logged
                        .is_none_or(|at| at.elapsed() >= Duration::from_secs(1))
                {
                    self.slow_logged = Some(Instant::now());
                    eprintln!("{}", slow_frame_line(frame, &stages));
                }
                self.status.frame = frame;
                self.model = Some(model);
                Some(*output)
            }
            Err(error) => {
                if was_connecting {
                    self.detail = error.to_string().chars().take(240).collect();
                    self.retry_at = Instant::now() + Duration::from_secs(5);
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
    /// Use the same NOO encoding during warm-up. History needs a live frame.
    pub fn kr47_model(&self) -> bool {
        self.kr47
    }
    /// Only live frames can supply the approach history for KR47.
    pub fn kr47(&self) -> bool {
        self.kr47 && self.status.decision.source == Source::Jetlink
    }
    /// Whether the connected graph returns Parallax's camera features.
    pub fn parallax_model(&self) -> bool {
        self.parallax_model
    }
    /// Whether it is Springbock NOO v8, which needs the maneuver command.
    pub fn noo_v8(&self) -> bool {
        self.noo_v8
    }
    pub fn worldview_mode(&self) -> WorldViewMode {
        self.worldview_mode
    }
    pub fn worldview_model(&self) -> bool {
        self.worldview_slices.is_some()
    }
    /// Output slice ranges shared by all unified WorldView models.
    pub fn worldview_slices(&self) -> Option<WorldViewSlices> {
        self.worldview_slices
    }
    /// Negotiated Jetson-hosted Parallax/NOO v8 mode, when Parallax runs on the peer.
    pub fn host_parallax(&self) -> Option<crate::parallax_wire::Mode> {
        self.host_parallax
    }
    /// The outputs of the frame `finish` just answered with.
    pub fn row(&self) -> Option<&Row> {
        self.row.as_ref().filter(|row| row.frame == self.frame)
    }
    /// The last collected outputs, once: after `begin`, an earlier frame's.
    pub fn take_row(&mut self) -> Option<Row> {
        self.row.take()
    }
    pub fn selected_sha(&self) -> &str {
        &self.selected_sha
    }
    pub fn begin(
        &mut self,
        input: FrameInput,
        prepare: impl FnOnce(WorldViewMode, &mut F) -> Result<(), Error>,
    ) where
        F: AsRef<[u8]>,
    {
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
            turn,
            host_parallax_tail,
        } = input;
        self.started = Instant::now();
        self.last_stages = None;
        self.deadline = Deadline(crate::now_ns().saturating_add(FRAME_BUDGET_NS));
        self.frame = frame;
        self.controls = controls;
        if self.pending || self.connecting {
            match self.results.try_recv() {
                Ok(result) => {
                    self.collect(result);
                }
                Err(TryRecvError::Empty) => {}
                Err(TryRecvError::Disconnected) => self.lost(Error::Closed),
            }
        }
        if self.model.is_none()
            && !self.pending
            && !self.connecting
            && Instant::now() >= self.retry_at
        {
            self.abandoned = false;
            match self.send(Work::Connect(self.path.clone())) {
                Ok(()) => self.connecting = true,
                Err(error) => self.lost(error),
            }
        }
        let ready = self
            .model
            .as_ref()
            .is_some_and(|model| !model.client.dead())
            && camera_ready
            && self.small_runs >= 3
            && !self.pending;
        self.status.validated = ready;
        // carrot's JoiningModel switches on the first frame and, when the peer
        // does not answer, holds modeld for the whole 150 ms budget every 5 s
        // (dropped frames, commIssue at a standstill). Join only after a
        // shadow frame answered in time; until then frames still go to the
        // peer without being waited for.
        let controls = ControlState {
            warm_join: controls.warm_join && self.shadow_streak >= WARM_JOIN_FRAMES,
            ..controls
        };
        self.status.decision =
            self.transition
                .update(ready && self.probe_passed, controls, Outcome::None);
        if !ready {
            return;
        }
        let Some(mut model) = self.model.take() else {
            return;
        };
        if self.status.decision.reset_required {
            model.adapter.reset();
            if let Some(noo) = &mut model.noo {
                noo.reset();
            }
        }
        // A camera gap (`prepare_only`) is not a reason to restart the peer
        // model. carrot's model.py runs the full recurrent graph for each
        // received pair and lets the gap show in pose validity. Resetting here
        // cleared the phone's history every few frames whenever its answers
        // took longer than a frame period, and the published path shook.
        let _ = prepare_only;
        // collect() above may have just installed a different session.
        let mode = self.worldview_mode();
        let prepared = prepare(mode, &mut model.camera).and_then(|()| {
            // Packing only checks the negotiated byte count. The worker fills
            // in any deferred pixels before ProxyClient can read them.
            let warped = model.camera.as_ref();
            let packed = if let Some(mode) = model.client.session.host_parallax {
                let tail = host_parallax_tail.unwrap_or_else(|| vec![0.0; mode.wire_floats()]);
                model.adapter.prepare_host_parallax(
                    warped,
                    desire,
                    traffic,
                    action,
                    &tail,
                    model.client.session.packed_count(),
                )?
            } else {
                model.adapter.prepare_session(
                    warped,
                    desire,
                    traffic,
                    action,
                    &navigation,
                    model.client.session.packed_count(),
                )?
            };
            Ok(packed)
        });
        match prepared {
            Ok(packed) => {
                match self.send(Work::Infer {
                    model,
                    mode,
                    packed,
                    frame,
                    source_sof,
                    turn,
                    deadline: self.deadline,
                    started: self.started,
                    prepared: Instant::now(),
                }) {
                    Ok(()) => self.pending = true,
                    Err(error) => self.lost(error),
                }
            }
            Err(error) => self.lost(error),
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
    /// the peer is the published model. carrot's JoiningModel.run does not run
    /// the internal model for such a frame.
    pub fn awaiting_frame(&self) -> bool {
        self.pending && self.status.decision.source == Source::Jetlink
    }
    /// An internal output produced outside `finish` (the fallback run after a
    /// lost peer frame) counts toward the warm-up that precedes a join.
    pub fn count_native_output(&mut self) {
        self.small_runs = self.small_runs.saturating_add(1);
    }
    pub fn finish(&mut self, native: Option<DrivingPrediction>) -> Option<DrivingPrediction> {
        if native.is_some() {
            self.small_runs = self.small_runs.saturating_add(1);
        }
        // While the peer model is the published one its answer is used for
        // every received frame, including frames where the internal model only
        // advanced its history (`native` is None), as carrot's model.py does.
        if self.status.decision.source != Source::Jetlink {
            return native;
        }
        if !self.pending {
            self.lost("No external frame available");
            return native;
        }
        let result = self.deadline.remaining().and_then(|remaining| {
            self.results
                .recv_timeout(remaining)
                .map_err(|_| Error::Deadline)
        });
        match result {
            Ok(result) => {
                let output = self.collect(result);
                if output.is_none() {
                    return native;
                }
                if self.status.frame != self.frame || crate::now_ns() > self.deadline.0 {
                    self.lost(Error::Deadline);
                    native
                } else {
                    output
                }
            }
            Err(error) => {
                self.lost(error);
                native
            }
        }
    }
    pub fn valid_at_publish(&mut self) -> bool {
        if self.status.decision.source == Source::Jetlink && crate::now_ns() > self.deadline.0 {
            self.lost("Jetlink publication exceeded its frame budget");
            return false;
        }
        !(self.status.decision.loss_latched && crate::now_ns() > self.deadline.0)
    }
    /// Reject a Jetlink output that violates physical sanity (e.g. `velocity.x[0]`
    /// contradicts `carState.vEgo`), triggering immediate fallback to the native model.
    pub fn reject_output(&mut self, reason: impl std::fmt::Display) {
        self.lost(reason);
    }
}
fn execute<C: CameraWorker>(
    work: Work<C::Frame>,
    camera: &mut C,
    off_core: bool,
) -> Result<Complete<C::Frame>, Error> {
    match work {
        Work::Connect(path) => {
            let client = ProxyClient::connect(&path)?;
            let mode = client.session.spec.worldview_mode();
            // If Linux refused the affinity change, keep serving the existing
            // GPU-only graphs, but never run an extended warp on the pinned CPU.
            if !off_core
                && matches!(
                    mode,
                    WorldViewMode::DualWideV2 | WorldViewMode::NativeRgbV3 { .. }
                )
            {
                return Err(Error::Contract("off-core camera worker unavailable"));
            }
            let adapter = Adapter::for_session(&client.session)?;
            let noo = if client.session.host_parallax.is_some() {
                None
            } else {
                NooV8::for_spec(&client.session.spec)?
            };
            let buffers = camera.allocate(mode, client.session.warped_bytes());
            Ok(Complete::Connected(Box::new(Model {
                client,
                camera: buffers,
                adapter,
                noo,
            })))
        }
        Work::Infer {
            mut model,
            mode,
            packed,
            frame,
            source_sof,
            turn,
            deadline,
            started,
            prepared,
        } => {
            let picked_up = Instant::now();
            {
                // The scoped wide thread inherits this policy and joins before
                // restoration. Charge both scheduler changes to the warp.
                let _priority = match mode {
                    WorldViewMode::DualWideV2 | WorldViewMode::NativeRgbV3 { .. } => {
                        Some(crate::platform::lower_for_warp()?)
                    }
                    WorldViewMode::None | WorldViewMode::UnifiedV1 => None,
                };
                camera.warp(mode, &mut model.camera)?;
            }
            let warped = Instant::now();
            let worker_warp = warped.duration_since(picked_up);
            model.client.set_source_sof(source_sof);
            let mut values = model.client.infer(
                frame,
                model.camera.as_ref(),
                &packed,
                deadline,
                model.adapter.reset_next(),
            )?;
            let replied = Instant::now();
            let (stock_action, wide) = match &mut model.noo {
                Some(noo) => noo.apply(&mut values, &turn)?,
                None => (0., 0.),
            };
            let output = Box::new(model.adapter.parse(&values, deadline)?);
            let row = (model.client.session.spec.parallax()
                || model.client.session.host_parallax.is_some()
                || model.client.session.spec.worldview())
            .then_some(Row {
                frame,
                values,
                stock_action,
                wide,
            });
            Ok(Complete::Inferred {
                model,
                output,
                row,
                frame,
                stages: Stages {
                    warp: prepared.saturating_duration_since(started) + worker_warp,
                    handoff: picked_up.saturating_duration_since(prepared),
                    roundtrip: replied.saturating_duration_since(warped),
                    parse: replied.elapsed(),
                },
            })
        }
    }
}
impl<F> Drop for Runtime<F> {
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
    use crate::{
        client::tests::worldview_peer, owner::Server, session_contract::SessionContract,
        wire::Version, worldview_contract_tests::SPECS,
    };

    fn connected<C: CameraWorker>(
        path: &Path,
        camera: C,
        tokens: Option<PathBuf>,
    ) -> (Server, Runtime<C::Frame>) {
        let spec = serde_json::from_slice(SPECS[1].0).unwrap();
        let session = SessionContract::parse(spec, Version::V3).unwrap();
        let server = Server::spawn(worldview_peer(session, tokens), path).unwrap();
        let until = Instant::now() + Duration::from_secs(2);
        while !server.ready.load(std::sync::atomic::Ordering::Acquire) {
            assert!(Instant::now() < until, "{}", server.error.lock().unwrap());
            thread::sleep(Duration::from_millis(1));
        }
        let mut runtime = Runtime::with_camera_worker(path, camera).unwrap();
        runtime.begin(input(), |_, _| unreachable!());
        let connected = runtime
            .results
            .recv_timeout(Duration::from_secs(1))
            .unwrap();
        runtime.collect(connected);
        assert!(runtime.model.is_some(), "{}", runtime.detail);
        for _ in 0..3 {
            runtime.count_native_output();
        }
        (server, runtime)
    }

    fn input() -> FrameInput {
        FrameInput {
            controls: ControlState {
                join_allowed: true,
                warm_join: false,
            },
            frame: 1,
            source_sof: 0,
            prepare_only: false,
            camera_ready: true,
            desire: [0.; 8],
            traffic: [1., 0.],
            action: [0.; 2],
            navigation: [0.; crate::model_spec::NAVIGATION_FLOATS],
            turn: Turn::default(),
            host_parallax_tail: None,
        }
    }

    #[test]
    fn missing_tokens_close_active_proxy_before_owner_stop() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("owner.sock");
        let (mut server, mut runtime) = connected(&path, (), Some(dir.path().join("missing.wvu1")));
        // Start on an active frame, as after a successful shadow streak.
        runtime.probe_passed = true;
        let mut pixels = vec![0; SPECS[1].2];
        let start = Instant::now();
        runtime.begin(input(), |_, warped| {
            std::mem::swap(warped, &mut pixels);
            Ok(())
        });
        assert!(runtime.awaiting_frame());
        assert!(runtime.finish(None).is_none());
        let elapsed = start.elapsed();
        assert_eq!(runtime.detail, Error::Closed.to_string());
        assert_eq!(runtime.status.decision.source, Source::Native);
        assert_eq!(runtime.status.decision.phase, Phase::Lost);
        assert!(dir.path().join("carrot-jetlink-fault").is_file());
        eprintln!("missing WVU1 to native fallback: {elapsed:?}");
        assert!(elapsed < Duration::from_millis(20));
        server.stop(Duration::from_secs(1)).unwrap();
        assert!(server
            .error
            .lock()
            .unwrap()
            .contains("tokens missing or stale"));
    }

    #[test]
    fn speed_gate_counts_camera_work_on_the_rpc_thread() {
        struct SlowCamera;
        impl CameraWorker for SlowCamera {
            type Frame = Vec<u8>;
            fn allocate(&self, _: WorldViewMode, len: usize) -> Vec<u8> {
                vec![0; len]
            }
            fn warp(&mut self, mode: WorldViewMode, pixels: &mut Vec<u8>) -> Result<(), Error> {
                assert_eq!(mode, WorldViewMode::DualWideV2);
                assert_eq!(thread::current().name(), Some("jetlink-rpc"));
                thread::sleep(Duration::from_millis(55));
                pixels[contract::WARPED_BYTES] = 42;
                Ok(())
            }
        }
        let dir = tempfile::tempdir().unwrap();
        let (_server, mut runtime) = connected(&dir.path().join("owner.sock"), SlowCamera, None);
        for _ in 1..SpeedGate::JOIN_FRAMES {
            runtime.speed.record(SpeedGate::JOIN_MEAN_MS);
        }
        runtime.begin(input(), |_, _| Ok(()));
        assert!(!runtime.awaiting_frame());
        let result = runtime
            .results
            .recv_timeout(Duration::from_secs(1))
            .unwrap();
        assert!(runtime.collect(result).is_some(), "{}", runtime.detail);
        let [warp, handoff, rpc, parse] = runtime.frame_stages_ms().unwrap();
        let total = runtime.status.execution_ms;
        eprintln!("worker warp {warp:.3} ms, RPC {rpc:.3} ms, total {total:.3} ms");
        assert!(warp >= 55. && handoff + rpc + parse < SpeedGate::JOIN_MEAN_MS);
        assert!((total - (warp + handoff + rpc + parse)).abs() < 1e-6);
        assert!(runtime.speed.mean(SpeedGate::JOIN_FRAMES).unwrap() > SpeedGate::JOIN_MEAN_MS);
        assert!(!runtime.speed.may_join() && !runtime.probe_passed);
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
