use crate::{
    daemon::{buffer_drop_reason, Buffered, Daemon, FrameBuffer, Step, MAX_HOLD_NS},
    messages::{self, Payload, SERVICE},
    model::StripModel,
    recogniser::Recogniser,
    strip::Nv12,
};
use openpilot_messaging::services;
use openpilot_msgq::{MultiSubscriber, Publisher, Subscription, VisionClient, VisionStream};
use rustix::time::{clock_gettime, ClockId};
use std::{
    sync::{
        atomic::{AtomicBool, AtomicU64, AtomicU8, Ordering},
        Arc,
    },
    time::Duration,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Nv12Band {
    y_start: usize,
    y_end: usize,
    uv_start: usize,
    uv_end: usize,
}

impl Nv12Band {
    /// Computes the byte ranges `[y_start..y_end)` and `[uv_start..uv_end)` needed for an NV12
    /// strip spanning `y_min..=y_max`. Includes 1 guard row below `y_max` (clamped) and the
    /// full bilinear UV row pair `(y_min/2)..=(y_max/2 + 1)` (clamped) so both 1D and 2D paths
    /// read 100% valid pixels identical to a full-frame copy.
    fn from_y_bounds(
        y_min: usize,
        y_max: usize,
        width: usize,
        height: usize,
        stride: usize,
        uv_offset: usize,
        len: usize,
    ) -> Option<Self> {
        if width == 0
            || height < 2
            || width % 2 != 0
            || height % 2 != 0
            || stride < width
            || uv_offset < stride.checked_mul(height)?
            || y_min > y_max
            || y_max >= height
        {
            return None;
        }
        let ch = height / 2;
        let uv_plane_end = uv_offset.checked_add(stride.checked_mul(ch)?)?;
        if len < uv_plane_end {
            return None;
        }
        let y_row_end = (y_max + 1).min(height - 1);
        let uv_row_start = y_min / 2;
        let uv_row_end = (y_max / 2 + 1).min(ch - 1);
        Some(Self {
            y_start: y_min * stride,
            y_end: (y_row_end + 1) * stride,
            uv_start: uv_offset + uv_row_start * stride,
            uv_end: uv_offset + (uv_row_end + 1) * stride,
        })
    }
}

/// Copies `[offset..offset + dst.len())` from a live 8-byte-aligned VisionIPC mapping using the
/// exact atomic access widths (`AtomicU64` below `word_end`, `AtomicU8` for tail bytes) defined by
/// `openpilot-msgq`'s `ImageMemory`.
///
/// # Safety
/// `base_addr` must be an 8-byte-aligned exposed provenance address of a live mapping of at least
/// `data_len` bytes, and `offset + dst.len() <= data_len`.
unsafe fn copy_atomic_range(base_addr: usize, data_len: usize, offset: usize, dst: &mut [u8]) {
    debug_assert!(base_addr != 0 && base_addr % 8 == 0);
    debug_assert!(offset.checked_add(dst.len()).is_some_and(|e| e <= data_len));
    let word_end = data_len / 8 * 8;
    let base = std::ptr::with_exposed_provenance::<u8>(base_addr);
    let mut pos = offset;
    let end = offset + dst.len();
    let mut out = 0usize;
    let word_region_end = end.min(word_end);

    // 1. Leading unaligned prefix inside the first 8-byte atomic word.
    if pos < word_region_end && pos % 8 != 0 {
        let word_off = pos & !7;
        let word = AtomicU64::from_ptr(base.add(word_off).cast::<u64>() as *mut u64)
            .load(Ordering::Relaxed)
            .to_ne_bytes();
        let in_word = pos - word_off;
        let take = (8 - in_word).min(word_region_end - pos);
        dst[out..out + take].copy_from_slice(&word[in_word..in_word + take]);
        pos += take;
        out += take;
    }

    // 2. Bulk aligned 8-byte atomic words.
    let aligned_end = word_region_end & !7;
    while pos < aligned_end {
        let word =
            AtomicU64::from_ptr(base.add(pos).cast::<u64>() as *mut u64).load(Ordering::Relaxed);
        dst[out..out + 8].copy_from_slice(&word.to_ne_bytes());
        pos += 8;
        out += 8;
    }

    // 3. Trailing partial bytes inside the last complete 8-byte atomic word.
    if pos < word_region_end {
        let word = AtomicU64::from_ptr(base.add(pos).cast::<u64>() as *mut u64)
            .load(Ordering::Relaxed)
            .to_ne_bytes();
        let take = word_region_end - pos;
        dst[out..out + take].copy_from_slice(&word[..take]);
        pos += take;
        out += take;
    }

    // 4. Tail bytes beyond `word_end` (accessed via byte atomics).
    while pos < end {
        dst[out] = AtomicU8::from_ptr(base.add(pos) as *mut u8).load(Ordering::Relaxed);
        pos += 1;
        out += 1;
    }
}

/// Copies only the active Y and UV row bands of an NV12 frame into their matching offsets in `dst`.
///
/// # Safety
/// Same requirements as `copy_atomic_range`; `dst.len() >= data_len` and `band` lies within `data_len`.
unsafe fn copy_nv12_band_atomic(base_addr: usize, data_len: usize, band: Nv12Band, dst: &mut [u8]) {
    copy_atomic_range(
        base_addr,
        data_len,
        band.y_start,
        &mut dst[band.y_start..band.y_end],
    );
    copy_atomic_range(
        base_addr,
        data_len,
        band.uv_start,
        &mut dst[band.uv_start..band.uv_end],
    );
}

#[derive(Clone, Copy, Debug)]
struct RetainedSlot {
    index: usize,
    data_address: usize,
    generation: u64,
}

const INPUTS: [&str; 6] = [
    "modelV2",
    "liveCalibration",
    "carState",
    "deviceState",
    "roadCameraState",
    "radarState",
];

const OFFSET_BRACKET_MAX_NS: i64 = 200_000;
const OFFSET_SAMPLE_ATTEMPTS: usize = 3;
const OFFSET_JUMP_THRESHOLD_NS: u64 = 50_000_000;
/// Minimum interval between processed modelV2 frames for the 20 Hz (50 ms) Jetson budget,
/// leaving 10 ms headroom for normal scheduling jitter without skipping frames.
const MIN_SAMPLE_INTERVAL_NS: i64 = 40_000_000;
/// Start after the driving model has joined and remained healthy for two seconds.
/// The auxiliary socket is already live during shadow qualification.
const WARMUP_SETTLE_NS: i64 = 2_000_000_000;
const PRIMARY_ALIVE_NS: u64 = 150_000_000;
const WARMUP_RETRY_NS: i64 = 1_000_000_000;
const WARMUP_BACKOFF_NS: i64 = 10_000_000_000;

#[derive(Default)]
struct ParkedWarmup {
    generation: Option<[u8; 32]>,
    active_since: Option<i64>,
    retry_at: i64,
    logged: bool,
}

impl ParkedWarmup {
    /// A new owner can come up between liveness probes. Use modelV2's actual
    /// generation, not jetson_epoch (a short lease renewed only by visual BSD).
    fn observe(&mut self, model: Option<&(u64, messages::ModelV2)>, now: i64) -> bool {
        let generation = model.and_then(|(published, model)| {
            let age = u64::try_from(now).ok()?.checked_sub(*published)?;
            if *published == 0 || age >= PRIMARY_ALIVE_NS {
                return None;
            }
            model.active_generation
        });
        let Some(generation) = generation else {
            self.active_since = None;
            return false;
        };
        let changed = self.generation.is_some_and(|old| old != generation);
        if changed {
            *self = Self::default();
        }
        self.generation = Some(generation);
        self.active_since.get_or_insert(now);
        changed
    }

    fn due(&self, warm: bool, now: i64, car: Option<(messages::CarState, i64)>) -> bool {
        !warm
            && now >= self.retry_at
            && self
                .active_since
                .is_some_and(|since| now - since >= WARMUP_SETTLE_NS)
            && car.is_some_and(|(car, stamp)| {
                car.parked
                    && stamp > 0
                    && (0..crate::daemon::CAR_STATE_ALIVE_NS).contains(&(now - stamp))
            })
    }

    fn record(&mut self, result: crate::Result<()>, now: i64) {
        match result {
            Ok(()) => {
                eprintln!("ccnc_lane_type: parked auxiliary model warmup ready");
                self.retry_at = 0;
                self.logged = false;
            }
            Err(error) => {
                let text = error.to_string();
                self.retry_at = now
                    + match text.split(':').next() {
                        Some("loading" | "primary_busy" | "timeout" | "stale") => WARMUP_RETRY_NS,
                        _ => WARMUP_BACKOFF_NS,
                    };
                if !self.logged {
                    eprintln!("ccnc_lane_type: parked warmup pending: {text}");
                    self.logged = true;
                }
            }
        }
    }
}

fn clock_ns(clock: ClockId) -> i64 {
    let time = clock_gettime(clock);
    time.tv_sec * 1_000_000_000 + time.tv_nsec
}

fn monotonic_ns() -> i64 {
    clock_ns(ClockId::Monotonic)
}

fn sample_boottime_offset_raw(
    mut monotonic: impl FnMut() -> i64,
    mut boottime: impl FnMut() -> i64,
) -> (Option<i64>, i64) {
    let mut last = 0;
    for _ in 0..OFFSET_SAMPLE_ATTEMPTS {
        let m1 = monotonic();
        let b = boottime();
        let m2 = monotonic();
        let span = m2.saturating_sub(m1);
        let mid = m1.saturating_add(span / 2);
        last = b.saturating_sub(mid);
        if (0..=OFFSET_BRACKET_MAX_NS).contains(&span) {
            return (Some(last), last);
        }
    }
    (None, last)
}

fn sample_boottime_offset(
    monotonic: impl FnMut() -> i64,
    boottime: impl FnMut() -> i64,
) -> Option<i64> {
    sample_boottime_offset_raw(monotonic, boottime).0
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct BoottimeOffset {
    value: i64,
    calibrated: bool,
}

fn init_boottime_offset(
    monotonic: impl FnMut() -> i64,
    boottime: impl FnMut() -> i64,
) -> BoottimeOffset {
    let (clean, last) = sample_boottime_offset_raw(monotonic, boottime);
    match clean {
        Some(value) => BoottimeOffset {
            value,
            calibrated: true,
        },
        None => BoottimeOffset {
            value: last,
            calibrated: false,
        },
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum FrameEofAction {
    Process,
    Duplicate,
    Restarted,
}

fn sync_boottime_offset<B>(
    offset: &mut BoottimeOffset,
    frames: &mut FrameBuffer<B>,
    daemon: &mut Daemon,
    last_eof_boot: &mut Option<u64>,
    mut monotonic: impl FnMut() -> i64,
    boottime: impl FnMut() -> i64,
) -> Option<i64> {
    let sampled = sample_boottime_offset(&mut monotonic, boottime);
    let now = monotonic();
    let Some(sampled) = sampled else {
        return Some(now);
    };
    let jumped = sampled.abs_diff(offset.value) > OFFSET_JUMP_THRESHOLD_NS;
    if jumped {
        offset.value = sampled;
        offset.calibrated = true;
        frames.clear();
        *last_eof_boot = None;
        daemon.invalidate(now);
        return None;
    }
    if !offset.calibrated {
        offset.value = sampled;
        offset.calibrated = true;
        frames.clear();
    }
    Some(now)
}

fn check_camera_eof(
    last_eof_boot: &mut Option<u64>,
    daemon: &mut Daemon,
    eof_boot: u64,
    stamp: i64,
) -> FrameEofAction {
    if last_eof_boot.is_some_and(|last| eof_boot < last) {
        daemon.invalidate(stamp);
        *last_eof_boot = None;
        FrameEofAction::Restarted
    } else if *last_eof_boot == Some(eof_boot) {
        FrameEofAction::Duplicate
    } else {
        FrameEofAction::Process
    }
}

pub(crate) fn load_model() -> crate::Result<StripModel> {
    StripModel::load(
        include_bytes!("../assets/lane_strip_v4.json"),
        &std::env::current_exe()?
            .ancestors()
            .find_map(|root| {
                let asset =
                    root.join("openpilot/selfdrive/carrot/xiaoge/assets/lane_strip_v4.onnx");
                asset.is_file().then_some(asset)
            })
            .unwrap_or_else(|| {
                "/data/openpilot/openpilot/selfdrive/carrot/xiaoge/assets/lane_strip_v4.onnx".into()
            }),
    )
    .map_err(|error| format!("load StripNet v4 assets: {error}").into())
}

fn capacity(service: &str) -> usize {
    services::lookup(service)
        .expect("StripNet cereal service is registered")
        .queue_size
}

fn apply_startup_placement(
    watcher: &mut crate::tail::PlacementWatcher,
    on_device: bool,
    mut apply: impl FnMut(u64, i32) -> crate::tail::AppliedScheduling,
) -> crate::tail::Sides {
    let target = watcher.current();
    if !on_device {
        let observed = crate::tail::observe_scheduling();
        eprintln!(
            "ccnc_lane_type: placement requested_cpus={:#x} sides={} reason={} on_device=false {}",
            target.cpu_mask,
            target.sides.as_str(),
            target.reason.as_str(),
            observed.format_summary("observed"),
        );
        return target.sides;
    }
    let applied = apply(target.cpu_mask, crate::tail::DEFAULT_NICE);
    if applied.affinity_verified(target.cpu_mask) {
        watcher.commit(target);
        eprintln!(
            "ccnc_lane_type: placement requested_cpus={:#x} sides={} reason={} status=committed {}",
            target.cpu_mask,
            target.sides.as_str(),
            target.reason.as_str(),
            applied.format_summary("applied"),
        );
        target.sides
    } else {
        // Never enable a side worker when the target affinity mask was not verified by the kernel.
        let active_sides = if watcher.is_env_overridden() {
            target.sides
        } else {
            crate::tail::Sides::Seq
        };
        if !watcher.is_env_overridden() {
            watcher.mark_unapplied(applied.cpu_mask, active_sides);
        }
        eprintln!(
            "ccnc_lane_type: placement requested_cpus={:#x} sides={} active_sides={} reason={} status=deferred {}",
            target.cpu_mask,
            target.sides.as_str(),
            active_sides.as_str(),
            target.reason.as_str(),
            applied.format_summary("applied"),
        );
        active_sides
    }
}

fn apply_placement_transition(
    watcher: &mut crate::tail::PlacementWatcher,
    recogniser: &mut Recogniser,
    next: crate::tail::Placement,
    on_device: bool,
    mut apply: impl FnMut(u64, i32) -> crate::tail::AppliedScheduling,
) -> bool {
    if !on_device {
        let observed = crate::tail::observe_scheduling();
        recogniser.set_sides(next.sides);
        watcher.commit(next);
        eprintln!(
            "ccnc_lane_type: placement_switch requested_cpus={:#x} sides={} reason={} on_device=false {}",
            next.cpu_mask,
            next.sides.as_str(),
            next.reason.as_str(),
            observed.format_summary("observed"),
        );
        return true;
    }
    // Join and drop any existing worker thread before switching CPU affinity without mutating
    // `recogniser.sides` yet, so no stale worker survives on the old mask and a refused
    // affinity change never spawns a worker on the old core (e.g. core 4).
    recogniser.drop_worker();
    let applied = apply(next.cpu_mask, crate::tail::DEFAULT_NICE);
    if applied.affinity_verified(next.cpu_mask) {
        recogniser.set_sides(next.sides);
        watcher.commit(next);
        eprintln!(
            "ccnc_lane_type: placement_switch requested_cpus={:#x} sides={} reason={} status=committed {}",
            next.cpu_mask,
            next.sides.as_str(),
            next.reason.as_str(),
            applied.format_summary("applied"),
        );
        true
    } else {
        watcher.mark_unverified();
        eprintln!(
            "ccnc_lane_type: placement_switch requested_cpus={:#x} sides={} active_sides={} reason={} status=deferred {}",
            next.cpu_mask,
            next.sides.as_str(),
            recogniser.sides.as_str(),
            next.reason.as_str(),
            applied.format_summary("applied"),
        );
        false
    }
}

pub fn run() -> crate::Result<()> {
    let stopping = Arc::new(AtomicBool::new(false));
    for signal in [libc::SIGTERM, libc::SIGINT] {
        signal_hook::flag::register(signal, Arc::clone(&stopping))?;
    }
    let on_device = std::path::Path::new("/TICI").is_file();
    let mut placement_watcher = crate::tail::PlacementWatcher::for_runtime(monotonic_ns());
    let initial_sides = apply_startup_placement(
        &mut placement_watcher,
        on_device,
        crate::tail::apply_scheduling,
    );
    crate::tail::tune_allocator();
    let model = load_model()?;
    let specs = INPUTS.map(|endpoint| Subscription {
        endpoint,
        capacity: capacity(endpoint),
        polled: endpoint == "modelV2",
    });
    let mut input = MultiSubscriber::for_runtime(&specs)?;
    let mut output = Publisher::for_runtime(SERVICE, capacity(SERVICE))?;
    let mut camera = VisionClient::new("camerad", VisionStream::Road, false)?;
    let mut camera_generation = 0u64;
    let mut frames: FrameBuffer<RetainedSlot> = FrameBuffer::default();
    let mut pixels = Vec::new();
    let mut recogniser = Recogniser::new(model);
    recogniser.set_sides(initial_sides);
    let mut daemon = Daemon::new(recogniser);
    let mut last_error = None;
    let mut offset = init_boottime_offset(monotonic_ns, || clock_ns(ClockId::Boottime));
    let mut last_eof_boot: Option<u64> = None;
    let mut next_sample = 0;
    let mut next_probe = 0;
    let mut aux_ready = false;
    let mut warmup = ParkedWarmup::default();
    let mut aux_probe = openpilot_xiaoge::remote::Remote::default();
    let params = openpilot_params::Params::for_runtime()?;
    let mut display = openpilot_carrot_state::lane_marking::DisplayOptions::default();
    let mut auto_lc_block = false;
    while !stopping.load(Ordering::Relaxed) {
        if let Some(next_placement) = placement_watcher.poll(monotonic_ns()) {
            apply_placement_transition(
                &mut placement_watcher,
                &mut daemon.recogniser,
                next_placement,
                on_device,
                crate::tail::apply_scheduling,
            );
        }
        let mut model = None;
        for message in input.receive(Duration::from_millis(100))? {
            if let Some(event) = messages::parse(&message.bytes) {
                if let Payload::ModelV2(value) = event.payload {
                    model = Some((event.log_mono_time, value));
                } else {
                    daemon.latest.take(&event);
                }
            }
        }
        let sampled_at = monotonic_ns();
        if sampled_at >= next_probe {
            next_probe = sampled_at + 200_000_000;
            let [ordinary] = openpilot_params::CCNC_LANE_DISPLAY_KEYS
                .map(|key| params.get_bool(key).unwrap_or(false));
            display = openpilot_carrot_state::lane_marking::DisplayOptions {
                ordinary,
                blue: false,
            };
            auto_lc_block = params
                .get_bool(openpilot_params::CCNC_AUTO_LANE_CHANGE_BLOCK_KEY)
                .unwrap_or(false);
            let live = (display.any() || auto_lc_block) && aux_probe.available();
            if !live && aux_ready {
                warmup = ParkedWarmup::default();
                // Release mapped camera buffers and all retained classifications
                // when the peer goes away.
                frames.clear();
                daemon.invalidate(sampled_at);
                camera = VisionClient::new("camerad", VisionStream::Road, false)?;
                last_eof_boot = None;
            }
            aux_ready = live;
        }
        if !aux_ready {
            continue;
        }
        if !camera.is_connected() {
            warmup.active_since = None;
            if !frames.frames.is_empty() {
                daemon.invalidate(monotonic_ns());
                frames.clear();
                last_eof_boot = None;
            }
            if !camera.connect()? {
                continue;
            }
            camera_generation = camera_generation.wrapping_add(1);
        }
        for _ in 0..64 {
            let Some(frame) = camera.receive(Duration::ZERO)? else {
                break;
            };
            let metadata = *frame.metadata();
            let data_address = frame.data_address();
            // Live camerad publishes the legacy VIPC valid bit as false.
            frames.push(Buffered {
                frame_id: metadata.frame_id,
                eof: metadata.timestamp_eof,
                buf: RetainedSlot {
                    index: metadata.index,
                    data_address,
                    generation: camera_generation,
                },
                recv_ns: monotonic_ns(),
            });
        }
        // Recheck both message ages after the socket probe and any camera
        // connection work. A synthetic request never consumes a camera frame
        // in daemon.step; poll fresh inputs after the blocking exchange.
        let now = monotonic_ns();
        if warmup.observe(model.as_ref(), now) {
            daemon.recogniser.model.reset_warm();
        }
        if camera.is_connected()
            && warmup.due(daemon.recogniser.model.is_warm(), now, daemon.latest.car)
        {
            let result = daemon.recogniser.model.warmup();
            warmup.record(result, monotonic_ns());
            continue;
        }
        let Some((published, mut model)) = model else {
            continue;
        };
        if sampled_at < next_sample {
            continue;
        }
        // Native camerad and modelV2 EOF share BOOTTIME. Match in that domain,
        // then move both timestamps to cereal's MONOTONIC for ages and resets.
        let Some(now) = sync_boottime_offset(
            &mut offset,
            &mut frames,
            &mut daemon,
            &mut last_eof_boot,
            monotonic_ns,
            || clock_ns(ClockId::Boottime),
        ) else {
            continue;
        };
        if !u64::try_from(now)
            .ok()
            .and_then(|t| t.checked_sub(published))
            .is_some_and(|age| age <= MAX_HOLD_NS as u64)
        {
            continue;
        }
        let Some((frame, kind)) = frames.select(model.frame_id, model.timestamp_eof) else {
            continue;
        };
        let frame_eof_boot = frame.eof;
        let (Ok(eof), Ok(model_eof)) = (
            i64::try_from(frame_eof_boot),
            i64::try_from(model.timestamp_eof),
        ) else {
            continue;
        };
        let stamp = eof - offset.value;
        if !(0..MAX_HOLD_NS).contains(&(now - stamp)) {
            continue;
        }
        if matches!(
            check_camera_eof(&mut last_eof_boot, &mut daemon, frame_eof_boot, stamp),
            FrameEofAction::Duplicate
        ) {
            continue;
        }
        let Ok(model_eof) = (model_eof - offset.value).try_into() else {
            continue;
        };
        model.timestamp_eof = model_eof;
        let retained = camera.retained_buffer(frame.buf.index)?;
        let layout = retained.layout();
        // Never retain a Rust slice into a buffer which camerad can recycle.
        // Verify the producer ID around the single copy (only the active 4.5-20 m row band),
        // then infer on private bytes.
        let drop_reason = |now| {
            let id = retained
                .frame_id()
                .ok()
                .and_then(|id| u32::try_from(id).ok());
            id.map_or(Some("frame_id"), |id| {
                buffer_drop_reason(frame.frame_id, id, frame.recv_ns, now)
            })
        };
        if drop_reason(now).is_some() {
            continue;
        }
        if pixels.len() != layout.len {
            pixels.resize(layout.len, 0);
        }
        if let Some((y_min, y_max)) =
            daemon.strip_y_bounds(&model, now, stamp, layout.width, layout.height)
        {
            if let Some(band) = Nv12Band::from_y_bounds(
                y_min,
                y_max,
                layout.width,
                layout.height,
                layout.stride,
                layout.uv_offset,
                layout.len,
            ) {
                if frame.buf.generation == camera_generation
                    && frame.buf.data_address != 0
                    && frame.buf.data_address % 8 == 0
                {
                    // SAFETY: `retained` borrows `&camera` for the same connection generation,
                    // keeping the VisionIPC mapping live for `layout.len` bytes; `band` is
                    // bounds-checked within `layout.len`, and producer recycling is verified
                    // around the copy via `drop_reason`.
                    unsafe {
                        copy_nv12_band_atomic(
                            frame.buf.data_address,
                            layout.len,
                            band,
                            &mut pixels,
                        );
                    }
                } else {
                    retained.copy_into(&mut pixels)?;
                }
            } else {
                retained.copy_into(&mut pixels)?;
            }
        }
        if drop_reason(monotonic_ns()).is_some() {
            continue;
        }
        let Some(image) = Nv12::from_buffer(
            &pixels,
            layout.width,
            layout.height,
            layout.stride,
            layout.uv_offset,
        ) else {
            continue;
        };
        next_sample = sampled_at + MIN_SAMPLE_INTERVAL_NS;
        let step = daemon.step(
            &model,
            now,
            Some((frame.frame_id, stamp as u64, &image, kind, frame.recv_ns)),
            monotonic_ns,
            |now| (now - stamp >= MAX_HOLD_NS).then_some("hold"),
            display,
            auto_lc_block,
        );
        if daemon.last_stamp == Some(stamp) {
            last_eof_boot = Some(frame_eof_boot);
        }
        match step {
            Step::Published { packet, .. } => {
                let publish_time = packet["publishMonoTimeNanos"]
                    .as_u64()
                    .ok_or("invalid StripNet clock")?;
                output.send(&messages::encode(
                    &serde_json::to_vec(&packet)?,
                    publish_time,
                ))?;
                last_error = None;
            }
            Step::Error(error) => {
                if last_error.as_deref() != Some(error.as_str()) {
                    eprintln!("ccnc_lane_type: {error}");
                }
                last_error = Some(error);
            }
            // step already cleared what marking_daemon.py clears for these
            // (policy on stale/error, scanner on a late drop); the shown paint stays.
            Step::Stale | Step::Dropped(_) | Step::Mismatch => {}
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::messages::{CarState, ModelV2};

    const START: i64 = 10_000_000_000;

    fn parked(now: i64) -> Option<(CarState, i64)> {
        Some((
            CarState {
                parked: true,
                ..CarState::default()
            },
            now,
        ))
    }

    fn active(now: i64, id: u8) -> (u64, ModelV2) {
        (
            now as u64,
            ModelV2 {
                active_generation: Some([id; 32]),
                ..ModelV2::default()
            },
        )
    }

    #[test]
    fn parked_warmup_requires_fresh_park_and_a_cold_model() {
        let mut warmup = ParkedWarmup::default();
        let now = START + WARMUP_SETTLE_NS;
        assert!(!warmup.due(false, now, parked(now)));
        warmup.observe(Some(&active(START, 1)), START);
        assert!(!warmup.due(false, now - 1, parked(now - 1)));
        assert!(warmup.due(false, now, parked(now)));
        assert!(!warmup.due(true, now, parked(now)));
        assert!(!warmup.due(false, now, None));
        assert!(!warmup.due(false, now, Some((CarState::default(), now))));
        for stamp in [
            i64::MIN,
            0,
            now - crate::daemon::CAR_STATE_ALIVE_NS,
            now + 1,
        ] {
            assert!(!warmup.due(false, now, parked(stamp)));
        }
    }

    #[test]
    fn missing_stale_or_unhealthy_primary_restarts_settling() {
        let now = START + WARMUP_SETTLE_NS;
        for sample in [
            None,
            Some((now as u64, ModelV2::default())),
            Some(active(now - PRIMARY_ALIVE_NS as i64, 1)),
            Some(active(now + 1, 1)),
        ] {
            let mut warmup = ParkedWarmup::default();
            warmup.observe(Some(&active(START, 1)), START);
            assert!(!warmup.observe(sample.as_ref(), now));
            assert!(!warmup.due(false, now, parked(now)));
            assert!(!warmup.observe(Some(&active(now, 1)), now));
            assert!(!warmup.due(false, now, parked(now)));
            assert_eq!(warmup.active_since, Some(now));
        }
    }

    #[test]
    fn generation_change_invalidates_warmth_and_old_retry_deadline() {
        let mut warmup = ParkedWarmup::default();
        let now = START + WARMUP_SETTLE_NS;
        assert!(!warmup.observe(Some(&active(START, 1)), START));
        warmup.record(Err("model_failed: bad model".into()), now);
        assert!(!warmup.observe(Some(&active(now, 1)), now));
        assert_eq!(warmup.retry_at, now + WARMUP_BACKOFF_NS);
        assert!(warmup.observe(Some(&active(now, 2)), now));
        assert_eq!(warmup.retry_at, 0);
        assert!(!warmup.logged);
        assert!(!warmup.due(false, now, parked(now)));
        let later = now + WARMUP_SETTLE_NS;
        assert!(warmup.due(false, later, parked(later)));
    }

    #[test]
    fn warmup_retries_from_completion_only_while_still_parked() {
        let mut warmup = ParkedWarmup::default();
        warmup.observe(Some(&active(START, 1)), START);
        let now = START + WARMUP_SETTLE_NS;
        for error in [
            "loading: model",
            "primary_busy: ",
            "timeout: no reply",
            "stale: ",
        ] {
            warmup.record(Err(error.into()), now);
            let retry = now + WARMUP_RETRY_NS;
            assert!(!warmup.due(false, retry - 1, parked(retry - 1)));
            assert!(!warmup.due(false, retry, Some((CarState::default(), retry))));
            assert!(warmup.due(false, retry, parked(retry)));
        }
        warmup.record(Ok(()), now);
        assert_eq!(warmup.retry_at, 0);
        assert!(!warmup.logged);
        assert!(!warmup.due(true, now, parked(now)));
    }
}
