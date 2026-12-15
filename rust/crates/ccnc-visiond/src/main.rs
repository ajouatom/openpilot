//! Jetlink-offloaded vehicle & class detector (`ccncVision`) for `ccnc_mapd`.
//!
//! Captures road & wide camera frames from VisionIPC, preprocesses in pure Rust,
//! dispatches YOLOX inference over Jetlink (`carrot_aux_v1`) to Jetson or Jetlink App,
//! and publishes `CcncVision` (`ccncVision`) for `ccnc_mapd`.
//!
//! When no Jetlink peer or model is available, idles quietly at 1 Hz heartbeat
//! (~0% CPU) while `ccnc_mapd` operates in radar+BSD mode.

mod calib;
mod night;
mod nv12;
mod pre;
mod remap;
mod remote_det;
mod vipc;
mod wcam;
mod yolox;

use calib::Calib;
use ccnc_vision_msg::{Calibration, Status, View, VisionOut, SERVICE};
use openpilot_messaging::services;
use openpilot_msgq::{MultiSubscriber, Publisher, Subscription, VisionStream};
use remote_det::RemoteDetector;
use rustix::time::{clock_gettime, ClockId};
use std::{
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    time::{Duration, Instant},
};

const INPUTS: [&str; 2] = ["liveCalibration", "carState"];
/// Max remote inference cadence (2 Hz -> 1 aux slot per 10 driving frames, preserving <= 50 ms driving latency).
const INFER_INTERVAL: Duration = Duration::from_millis(600);
const HEARTBEAT_INTERVAL: Duration = Duration::from_secs(1);
const PEER_PROBE_INTERVAL: Duration = Duration::from_secs(2);
const LOADING_BACKOFF: Duration = Duration::from_secs(1);
/// Side-view wide camera inference runs below this ego speed (m/s) or when a blinker is active.
const SIDE_MAX_SPEED_MPS: f32 = 20.0;

pub(crate) fn monotonic_ns() -> u64 {
    let t = clock_gettime(ClockId::Monotonic);
    t.tv_sec as u64 * 1_000_000_000 + t.tv_nsec as u64
}

pub(crate) fn boottime_ns() -> u64 {
    let t = clock_gettime(ClockId::Boottime);
    t.tv_sec as u64 * 1_000_000_000 + t.tv_nsec as u64
}

fn sof_to_mono_ns(timestamp_sof: u64) -> u64 {
    let boot_now = boottime_ns();
    let mono_now = monotonic_ns();
    mono_now.saturating_sub(boot_now.saturating_sub(timestamp_sof))
}

fn capacity(name: &str) -> usize {
    services::lookup(name)
        .expect("CCNC vision service is registered")
        .queue_size
}

fn publish_status(
    output: &mut Publisher,
    status: Status,
    calibration: Calibration,
) -> Result<(), Box<dyn std::error::Error>> {
    let now = monotonic_ns();
    let msg = VisionOut {
        status,
        frame_id: 0,
        timestamp_sof: 0,
        frame_mono_time: 0,
        view: View::CropFront,
        processing_ms: 0.0,
        night_corrected: false,
        calibration,
        boxes: Vec::new(),
        kinds: Vec::new(),
    };
    output.send(&ccnc_vision_msg::encode(&msg, now))?;
    Ok(())
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let stopped = Arc::new(AtomicBool::new(false));
    for signal in [libc::SIGINT, libc::SIGTERM] {
        signal_hook::flag::register(signal, Arc::clone(&stopped))?;
    }

    let specs = INPUTS.map(|endpoint| Subscription {
        endpoint,
        capacity: capacity(endpoint),
        polled: endpoint == "carState",
    });
    let mut input = MultiSubscriber::queued_for_runtime(&specs)?;
    let mut output = Publisher::for_runtime(SERVICE, capacity(SERVICE))?;

    let mut road = vipc::Client::new(VisionStream::Road, "camerad");
    let mut wide = vipc::Client::new(VisionStream::WideRoad, "camerad");
    let mut detector = RemoteDetector::new();
    let mut calib = Calib::default();
    let mut last_car = ccnc_vision_msg::CarStateInfo {
        v_ego: 0.0,
        left_blinker: false,
        right_blinker: false,
    };

    let mut peer_live = false;
    let mut last_probe = Instant::now() - PEER_PROBE_INTERVAL;
    let mut last_heartbeat = Instant::now() - HEARTBEAT_INTERVAL;
    let mut next_infer = Instant::now();
    let mut phase: u8 = 0;
    let mut last_err_log = Instant::now() - Duration::from_secs(10);

    while !stopped.load(Ordering::Relaxed) {
        // Drain calibration and carState updates cleanly via poll_ready.
        for index in input.poll_ready(Duration::from_millis(10))? {
            for _ in 0..32 {
                let Some(bytes) = input.receive_one(index)? else {
                    break;
                };
                if index == 0 {
                    if let Some(cal) = ccnc_vision_msg::live_calibration(&bytes) {
                        let _ = calib.update(&cal);
                    }
                } else if let Some(cs) = ccnc_vision_msg::car_state(&bytes) {
                    last_car = cs;
                }
            }
        }

        let Some(&cal) = calib.usable() else {
            if last_heartbeat.elapsed() >= HEARTBEAT_INTERVAL {
                publish_status(&mut output, Status::NotCalibrated, Calibration::UNKNOWN)?;
                last_heartbeat = Instant::now();
            }
            std::thread::sleep(Duration::from_millis(50));
            continue;
        };

        if !detector.has_model() {
            if last_heartbeat.elapsed() >= HEARTBEAT_INTERVAL {
                publish_status(&mut output, Status::Resting, cal)?;
                last_heartbeat = Instant::now();
            }
            std::thread::sleep(Duration::from_millis(100));
            continue;
        }

        if !peer_live || last_probe.elapsed() >= PEER_PROBE_INTERVAL {
            let was_live = peer_live;
            peer_live = detector.peer_available();
            last_probe = Instant::now();
            if peer_live != was_live {
                eprintln!("ccnc_visiond: Jetlink aux peer live={peer_live}");
            }
        }

        if !peer_live {
            if last_heartbeat.elapsed() >= HEARTBEAT_INTERVAL {
                publish_status(&mut output, Status::Resting, cal)?;
                last_heartbeat = Instant::now();
            }
            std::thread::sleep(Duration::from_millis(100));
            continue;
        }

        if Instant::now() < next_infer {
            std::thread::sleep(Duration::from_millis(25));
            continue;
        }

        let want_side = last_car.v_ego <= SIDE_MAX_SPEED_MPS
            || last_car.left_blinker
            || last_car.right_blinker;
        let view = if !want_side {
            View::CropFront
        } else {
            let v = match phase % 4 {
                0 | 2 => View::CropFront,
                1 => View::SideL,
                _ => View::SideR,
            };
            phase = phase.wrapping_add(1);
            v
        };

        let result = match view {
            View::CropFront => match road.poll() {
                Some(frame) => {
                    let mono = sof_to_mono_ns(frame.timestamp_sof);
                    detector
                        .detect_front(frame.layout, &frame.nv12, mono, cal)
                        .map(|det| (frame.frame_id, frame.timestamp_sof, mono, det))
                }
                None => {
                    if last_heartbeat.elapsed() >= HEARTBEAT_INTERVAL {
                        publish_status(&mut output, Status::NoCamera, cal)?;
                        last_heartbeat = Instant::now();
                    }
                    std::thread::sleep(Duration::from_millis(30));
                    continue;
                }
            },
            View::SideL | View::SideR => match wide.poll() {
                Some(frame) => {
                    let side = if view == View::SideL { 0 } else { 1 };
                    let mono = sof_to_mono_ns(frame.timestamp_sof);
                    detector
                        .detect_side(side, frame.layout, &frame.nv12, cal)
                        .map(|det| (frame.frame_id, frame.timestamp_sof, mono, det))
                }
                None => {
                    std::thread::sleep(Duration::from_millis(20));
                    continue;
                }
            },
            View::Full => continue,
        };

        match result {
            Ok((frame_id, timestamp_sof, frame_mono_time, det)) => {
                let msg = VisionOut {
                    status: Status::Frame,
                    frame_id,
                    timestamp_sof,
                    frame_mono_time,
                    view,
                    processing_ms: det.elapsed_ms,
                    night_corrected: det.night,
                    calibration: det.calibration,
                    boxes: det.boxes,
                    kinds: det.kinds,
                };
                output.send(&ccnc_vision_msg::encode(&msg, monotonic_ns()))?;
                last_heartbeat = Instant::now();
                next_infer = Instant::now() + INFER_INTERVAL;
            }
            Err(err) => {
                if last_err_log.elapsed() >= Duration::from_secs(5) {
                    eprintln!("ccnc_visiond: remote detect skipped: {err}");
                    last_err_log = Instant::now();
                }
                if err.starts_with("loading:") {
                    next_infer = Instant::now() + LOADING_BACKOFF;
                } else if err.starts_with("unavailable:") {
                    peer_live = false;
                    next_infer = Instant::now() + PEER_PROBE_INTERVAL;
                } else {
                    next_infer = Instant::now() + INFER_INTERVAL;
                }
                if last_heartbeat.elapsed() >= HEARTBEAT_INTERVAL {
                    publish_status(&mut output, Status::Resting, cal)?;
                    last_heartbeat = Instant::now();
                }
            }
        }
    }

    Ok(())
}

fn main() -> std::process::ExitCode {
    if let Err(err) = run() {
        eprintln!("ccnc_visiond: {err}");
        return std::process::ExitCode::FAILURE;
    }
    std::process::ExitCode::SUCCESS
}
