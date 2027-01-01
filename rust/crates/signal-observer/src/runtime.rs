//! Isolated classical producer. The optional neural owner is selected separately.
use crate::{
    process::Process,
    scheduling, transport,
    worker::{self, Capture, CapturePolicy},
};
use openpilot_msgq::{VisionClient, VisionStream};
use openpilot_plannerd::signal::transport::Mode;
use serde_json::{json, Value};
use std::{
    fs::{self, OpenOptions},
    path::{Path, PathBuf},
    sync::atomic::{AtomicBool, Ordering},
    thread,
    time::Duration,
};
pub type Error = Box<dyn std::error::Error>;
pub const DIRECTORY: &str = "/data/signal-color-shadow";
#[derive(Debug)]
pub struct Config {
    pub directory: PathBuf,
    pub start: PathBuf,
    pub prepare: PathBuf,
    pub display: PathBuf,
    pub frames: Option<u64>,
    pub duration: Option<Duration>,
}
impl Default for Config {
    fn default() -> Self {
        Self {
            directory: DIRECTORY.into(),
            start: transport::START_PATH.into(),
            prepare: transport::PREPARE_PATH.into(),
            display: transport::DISPLAY_PATH.into(),
            frames: None,
            duration: None,
        }
    }
}
/// Raw SignalAssistMode acquisition; shared by cached entry and fresh auto policy.
pub fn parameter_value(bytes: &[u8]) -> i64 {
    openpilot_beepd::integer(bytes).map(i64::from).unwrap_or(0)
}

pub fn monotonic_ns() -> u64 {
    let t = rustix::time::clock_gettime(rustix::time::ClockId::Monotonic);
    t.tv_sec as u64 * 1_000_000_000 + t.tv_nsec as u64
}
fn cpu() -> f64 {
    let t = rustix::time::clock_gettime(rustix::time::ClockId::ProcessCPUTime);
    t.tv_sec as f64 + t.tv_nsec as f64 / 1e9
}
fn now() -> f64 {
    monotonic_ns() as f64 / 1e9
}
fn session() -> String {
    format!("{}:{}", std::process::id(), monotonic_ns())
}
fn flag(config: &Config, name: &str) -> Result<bool, Error> {
    crate::auto_runtime::flag(config, name)
}
/// Runtime entry only permits the production classical selection. Neural owners
/// must be executed through their verified provider boundary, never substituted.
pub fn run_classical(
    config: &Config,
    stop: &AtomicBool,
    mode: &mut impl FnMut() -> Mode,
    event: &mut impl FnMut(&str, Value) -> Result<(), Error>,
) -> Result<(), Error> {
    run_classical_selected(config, stop, mode, event)
}
/// Source automatic tracking child forces comparison even while neural_enabled
/// remains set. It must never enter CPU neural inference as a fallback.
pub fn run_classical_comparison(
    config: &Config,
    stop: &AtomicBool,
    mode: &mut impl FnMut() -> Mode,
    event: &mut impl FnMut(&str, Value) -> Result<(), Error>,
) -> Result<(), Error> {
    run_classical_selected(config, stop, mode, event)
}
fn run_classical_selected(
    config: &Config,
    stop: &AtomicBool,
    mode: &mut impl FnMut() -> Mode,
    event: &mut impl FnMut(&str, Value) -> Result<(), Error>,
) -> Result<(), Error> {
    if !mode().enabled() || !mode().enabled() {
        return Ok(());
    }
    fs::create_dir_all(&config.directory)?;
    let lock = OpenOptions::new()
        .create(true)
        .truncate(true)
        .write(true)
        .open(config.directory.join("worker.lock"))?;
    match rustix::fs::flock(&lock, rustix::fs::FlockOperation::NonBlockingLockExclusive) {
        Ok(()) => {}
        Err(rustix::io::Errno::WOULDBLOCK) => return Ok(()),
        Err(e) => return Err(e.into()),
    }
    scheduling::configure()?;
    openpilot_opencv_runtime::initialize(1)?;
    scheduling::configure()?;
    let fixture: Value =
        serde_json::from_str(include_str!("../../../upstream/signal-source.json"))?;
    let algorithm = fixture["files"]["tools/signal_analysis/signal_tracker.py"]["sha256"]
        .as_str()
        .ok_or("missing signal source identity")?;
    let comparison_selection = flag(config, "daytime_comparison_enabled")?;
    let mut last_file = 0.;
    let mut tracker = Process::default();
    let mut paused = None;
    let mut camera_bytes = Vec::new();
    let mut road_pixels = None;
    let mut brake_observer = crate::lead_brake::runtime::Runtime::default();
    let mut wide = crate::wide::Wide::default();
    let mut identity = session();
    let mut client = VisionClient::new("camerad", VisionStream::Road, true)?;
    let mut capture = CapturePolicy::default();
    let start = now();
    event(
        "signalTrackingShadowLoaded",
        json!({"mode":"tracking_observation","algorithm_sha256":algorithm,"runtime":"4.13.0","pid":std::process::id(),"max_hz":20,"target_cpu_duty":0.5,"stream":"road","reference_width":1344,"reference_height":760,"control_permission":false,"assist_transport":false,"daytime_comparison":true,"revalidated":true,"single_tracker":true,"verified_lamps":true,"native_observer":true}),
    )?;
    let mut count = 0;
    while !stop.load(Ordering::Relaxed)
        && mode().enabled()
        && mode().enabled()
        && flag(config, "daytime_comparison_enabled")? == comparison_selection
        && config
            .duration
            .is_none_or(|limit| now() - start < limit.as_secs_f64())
        && config.frames.is_none_or(|limit| count < limit)
    {
        if !client.is_connected() && !client.connect()? {
            tracker = Process::default();
            identity = session();
            thread::sleep(Duration::from_millis(200));
            continue;
        }
        let Some(frame) = client.receive(Duration::from_millis(100))? else {
            tracker = Process::default();
            identity = session();
            continue;
        };
        let meta = *frame.metadata();
        let work_start = now();
        let cpu_start = cpu();
        let input_now = monotonic_ns();
        // C4 only. A paused frame carries no signal work, so it may come sooner.
        if paused.is_none()
            && (meta.width, meta.height) == (1344, 760)
            && capture.early(meta.frame_id, meta.timestamp_eof)
        {
            continue;
        }
        let (gap, reset) = match capture.receive(meta.frame_id, meta.timestamp_eof, input_now) {
            Capture::Duplicate => {
                thread::sleep(Duration::from_millis(5));
                continue;
            }
            Capture::Stale => {
                tracker = Process::default();
                identity = session();
                event(
                    "signalTrackingShadowSkipped",
                    json!({"frame_id":meta.frame_id,"timestamp_eof":meta.timestamp_eof,"reason":"stale_input","input_age_ms":(i128::from(input_now)-i128::from(meta.timestamp_eof)) as f64/1e6}),
                )?;
                thread::sleep(Duration::from_millis(50));
                continue;
            }
            Capture::Process { gap, reset } => (gap, reset),
        };
        if reset {
            tracker = Process::default();
            identity = session();
        }
        let rest = ((meta.width, meta.height) == (1344, 760))
            .then(|| brake_observer.rest())
            .flatten();
        if transition(
            &mut paused,
            rest,
            &mut tracker,
            &mut identity,
            config,
            meta.frame_id,
            event,
        )? {
            last_file = 0.;
        }
        if paused.is_some() {
            brake_observer.update_crop(
                crate::lead_brake::runtime::Frame {
                    mode_enabled: mode().enabled(),
                    rgb: |bounds| -> Result<_, Error> {
                        camera_bytes.resize(meta.len, 0);
                        frame.copy_into(&mut camera_bytes)?;
                        if frame.descriptor()?.buffer_frame_id != u64::from(meta.frame_id) {
                            return Err("brake camera buffer reused".into());
                        }
                        Ok(worker::brake_crop(
                            &camera_bytes,
                            meta.stride,
                            meta.uv_offset,
                            bounds,
                        )?)
                    },
                    frame_id: meta.frame_id,
                    stamp: meta.timestamp_eof as f64 / 1e9,
                    session: &identity,
                    work_start,
                },
                event,
            );
            wide.turn(false, meta.timestamp_eof);
            count += 1;
            thread::sleep(Duration::from_secs_f64(worker::next_delay(
                now() - work_start,
                cpu() - cpu_start,
                false,
            )));
            continue;
        }
        camera_bytes.resize(meta.len, 0);
        frame.copy_into(&mut camera_bytes)?;
        if frame.descriptor()?.buffer_frame_id != u64::from(meta.frame_id) {
            tracker = Process::default();
            identity = session();
            event(
                "signalTrackingShadowSkipped",
                json!({"frame_id":meta.frame_id,"timestamp_eof":meta.timestamp_eof,"reason":"buffer_reused_during_copy"}),
            )?;
            thread::sleep(Duration::from_millis(50));
            continue;
        }
        let stamp = meta.timestamp_eof as f64 / 1e9;
        let mut stopped = false;
        let mut confirmations = serde_json::Map::new();
        let full;
        let road;
        let result = if (meta.width, meta.height) == (1344, 760) {
            let pixels = road_pixels.get_or_insert_with(crate::process::RoadPixels::default);
            full = None;
            let result = tracker.process_road(
                pixels,
                &camera_bytes,
                meta.stride,
                meta.uv_offset,
                stamp,
                brake_observer.horizon(false),
                false,
            )?;
            stopped = brake_observer.stopped_in_drive();
            confirmations = tracker
                .confirm
                .apply(stamp, pixels.rgb(), &result, true, stopped);
            road = Some(pixels);
            result
        } else {
            let rgb = worker::copy_nv12_rgb(
                &camera_bytes,
                meta.width.try_into()?,
                meta.height.try_into()?,
                meta.stride,
                meta.uv_offset,
            )?;
            let result = tracker.process(&rgb, stamp, true)?;
            full = Some(rgb);
            road = None;
            result
        };
        let result_now = monotonic_ns();
        let fresh = worker::result_fresh(meta.timestamp_eof, result_now);
        let recorded_monotonic_ns = monotonic_ns();
        let waiting = road.is_some()
            && tracker.confirm.waiting(
                meta.timestamp_eof,
                stopped && fresh,
                &result,
                !confirmations.is_empty(),
            );
        let work_ms = (now() - work_start) * 1000.;
        let cpu_ms = (cpu() - cpu_start) * 1000.;
        let start_guard_transport = observation_requested(config, "start_guard_enabled", mode)?;
        let mut record = json!({"mode":"tracking_observation","algorithm_sha256":algorithm,"stream":"road","frame_id":meta.frame_id,"frame_gap":gap,"timestamp_eof":meta.timestamp_eof,"recorded_monotonic_ns":recorded_monotonic_ns,"reference_width":1344,"reference_height":760,"input_age_ms":(i128::from(input_now)-i128::from(meta.timestamp_eof)) as f64/1e6,"result_age_ms":(i128::from(result_now)-i128::from(meta.timestamp_eof)) as f64/1e6,"work_ms":work_ms,"cpu_ms":cpu_ms,"tracks":result["tracks"],"daytime_comparison":true,"start_guard_transport":start_guard_transport,"assist_transport":false,"revalidated":true,"single_tracker":true,"verified_lamps":true,"session":identity,"prediction":if fresh{result["state"].clone()}else{json!("unknown")},"fresh":fresh,"reason":if fresh{result["reason"].clone()}else{json!("stale_result")},"control_permission":false});
        // Beside the tracks, never in them: only the display reads these.
        record["confirmations"] = confirmations.into();
        record["drive_stopped"] = stopped.into();
        record["signal_wait_boost"] = waiting.into();
        event("signalTrackingShadow", record.clone())?;
        if let Some(latest) = &wide.latest {
            record["wide"] = latest.clone();
        }
        publish_classical(config, &record, mode, event)?;
        if now() - last_file >= 1. {
            let temp = config.directory.join("tracking_latest.tmp");
            fs::write(&temp, serde_json::to_vec(&record)?)?;
            fs::rename(temp, config.directory.join("tracking_latest.json"))?;
            last_file = now();
        }
        brake_observer.update_crop(
            crate::lead_brake::runtime::Frame {
                mode_enabled: mode().enabled(),
                rgb: |bounds| -> Result<_, Error> {
                    if let Some(pixels) = road {
                        return Ok(pixels.brake_crop(
                            &camera_bytes,
                            meta.stride,
                            meta.uv_offset,
                            bounds,
                        )?);
                    }
                    full.as_ref()
                        .and_then(|rgb| rgb.crop(bounds))
                        .ok_or_else(|| "invalid brake crop".into())
                },
                frame_id: meta.frame_id,
                stamp,
                session: &identity,
                work_start,
            },
            event,
        );
        count += 1;
        // The rest is for the road picture alone: with the wide one's it would miss the next.
        let road_cpu = cpu() - cpu_start;
        if wide.turn(brake_observer.first_in_line(), meta.timestamp_eof) {
            wide.read(
                road_pixels.get_or_insert_with(crate::process::RoadPixels::default),
                brake_observer.horizon(true),
                &identity,
                event,
            )?;
        }
        thread::sleep(Duration::from_secs_f64(worker::next_delay(
            now() - work_start,
            road_cpu,
            waiting,
        )));
    }
    if let Some(why) = paused {
        event(
            &format!("signal{why}Resumed"),
            json!({"reason":"worker_exit"}),
        )?;
    }
    Ok(())
}

fn transition(
    paused: &mut Option<&'static str>,
    rest: Option<&'static str>,
    tracker: &mut Process,
    identity: &mut String,
    config: &Config,
    frame_id: u32,
    event: &mut impl FnMut(&str, Value) -> Result<(), Error>,
) -> Result<bool, Error> {
    if *paused == rest {
        return Ok(false);
    }
    let name = match rest {
        Some(why) => format!("signal{why}Paused"),
        None => format!("signal{}Resumed", paused.unwrap_or_default()),
    };
    *paused = rest;
    *tracker = Process::default();
    *identity = session();
    if rest.is_some() {
        clear_signal_files(config, event)?;
    }
    event(
        &name,
        json!({"frame_id":frame_id,"monotonic_ns":monotonic_ns()}),
    )?;
    Ok(true)
}

fn clear_signal_files(
    config: &Config,
    event: &mut impl FnMut(&str, Value) -> Result<(), Error>,
) -> Result<(), Error> {
    let latest = config.directory.join("tracking_latest.json");
    for path in [&config.start, &config.prepare, &config.display, &latest] {
        if let Err(e) = fs::remove_file(path) {
            if e.kind() != std::io::ErrorKind::NotFound {
                event(
                    "signalMainlineCleanupFailed",
                    json!({"path":path,"error":e.to_string()}),
                )?;
            }
        }
    }
    Ok(())
}

/// Production enable override; isolated paths retain their source file flags.
pub fn observation_requested(
    config: &Config,
    name: &str,
    mode: &mut impl FnMut() -> Mode,
) -> Result<bool, Error> {
    if config.directory == Path::new(DIRECTORY) {
        Ok(mode().enabled())
    } else {
        flag(config, name)
    }
}
/// Preserve source record/start/prepare/display phase reads. Disabled payloads
/// are not rendered, and independent publication errors cannot enable control.
pub fn publish_classical(
    config: &Config,
    record: &Value,
    mode: &mut impl FnMut() -> Mode,
    event: &mut impl FnMut(&str, Value) -> Result<(), Error>,
) -> Result<(), Error> {
    for (name, path, flag, render) in [
        (
            "signalStartObservationPublishFailed",
            &config.start,
            "start_guard_enabled",
            transport::start as fn(&Value) -> _,
        ),
        (
            "signalPrepareObservationPublishFailed",
            &config.prepare,
            "stop_prepare_enabled",
            transport::prepare as fn(&Value) -> _,
        ),
    ] {
        let outcome = (|| -> Result<(), Error> {
            if observation_requested(config, flag, mode)? {
                transport::write(path, &render(record)?, 32768)?;
            }
            Ok(())
        })();
        if let Err(error) = outcome {
            event(name, json!({"error":error.to_string()}))?;
        }
    }
    // Source evaluates display_requested outside its exception handler.
    if observation_requested(config, "display_enabled", mode)? {
        if let Err(error) = transport::display(record)
            .and_then(|payload| transport::write(&config.display, &payload, 8192))
        {
            event(
                "signalDisplayPublishFailed",
                json!({"error":error.to_string()}),
            )?;
        }
    }
    Ok(())
}

#[cfg(test)]
mod mainline_tests {
    use super::*;
    #[test]
    fn once_per_transition_remove_stale_observations_and_restart() {
        let d = tempfile::tempdir().unwrap();
        let cfg = Config {
            directory: d.path().into(),
            start: d.path().join("start"),
            prepare: d.path().join("prepare"),
            display: d.path().join("display"),
            ..Default::default()
        };
        let paths = [
            cfg.start.clone(),
            cfg.prepare.clone(),
            cfg.display.clone(),
            cfg.directory.join("tracking_latest.json"),
        ];
        for p in &paths {
            fs::write(p, b"old").unwrap();
        }
        let mut log = Vec::new();
        let mut notify = |name: &str, _: Value| {
            log.push(name.to_owned());
            Ok(())
        };
        let mut process = Process::default();
        let mut id = String::from("old");
        let mut paused = None;
        assert!(transition(
            &mut paused,
            Some("Mainline"),
            &mut process,
            &mut id,
            &cfg,
            1,
            &mut notify
        )
        .unwrap());
        assert!(paused.is_some() && paths.iter().all(|p| !p.exists()));
        let paused_id = id.clone();
        assert!(!transition(
            &mut paused,
            Some("Mainline"),
            &mut process,
            &mut id,
            &cfg,
            2,
            &mut notify
        )
        .unwrap());
        assert_eq!(id, paused_id);
        assert!(transition(
            &mut paused,
            None,
            &mut process,
            &mut id,
            &cfg,
            3,
            &mut notify
        )
        .unwrap());
        assert_ne!(id, paused_id);
        assert!(paused.is_none());
        assert_eq!(process.snapshot(), Process::default().snapshot());
        for (id, rest) in [(4, Some("Park")), (5, None)] {
            fs::write(&cfg.start, b"old").unwrap();
            assert!(transition(
                &mut paused,
                rest,
                &mut process,
                &mut String::new(),
                &cfg,
                id,
                &mut notify
            )
            .unwrap());
            assert_eq!(cfg.start.exists(), rest.is_none());
        }
        assert_eq!(
            log,
            [
                "signalMainlinePaused",
                "signalMainlineResumed",
                "signalParkPaused",
                "signalParkResumed"
            ]
        );
    }
}
