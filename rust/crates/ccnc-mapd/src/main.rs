mod vision;

use ccnc_map::{
    activation::{FAILURE_MARKER, SERVICE},
    cmap::{self, MapOut},
    input::map_events::Event,
    pipeline::{Pipeline, STALE_NS},
    vision::{Frame, Skipped},
};
use openpilot_messaging::services;
use openpilot_msgq::{MultiSubscriber, Publisher, Subscription};
use std::{
    io,
    path::Path,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    time::Duration,
};

const INPUTS: [&str; 6] = [
    "liveTracks",
    "livePose",
    "carState",
    "modelV2",
    "radarState",
    ccnc_vision_msg::SERVICE,
];

fn monotonic_ns() -> u64 {
    let time = rustix::time::clock_gettime(rustix::time::ClockId::Monotonic);
    time.tv_sec as u64 * 1_000_000_000 + time.tv_nsec as u64
}

fn on_device() -> bool {
    Path::new("/TICI").is_file()
}

fn configure() {
    if !on_device() {
        return;
    }
    let mut cores = rustix::thread::CpuSet::new();
    cores.set(4);
    if let Err(err) = rustix::thread::sched_setaffinity(None, &cores) {
        eprintln!("ccnc_mapd: sched_setaffinity skipped: {err}");
    }
    // SAFETY: sched_param is an integer-only native struct. The syscall
    // reads the initialized value synchronously and applies it to this thread.
    let mut parameter: libc::sched_param = unsafe { std::mem::zeroed() };
    parameter.sched_priority = env!("MAPD_RT_PRIORITY").parse().unwrap();
    if unsafe { libc::sched_setscheduler(0, libc::SCHED_FIFO, &parameter) } != 0 {
        eprintln!(
            "ccnc_mapd: sched_setscheduler skipped: {}",
            io::Error::last_os_error()
        );
    }
}

fn encode_output(mut map: MapOut, now: u64) -> Vec<u8> {
    if !now
        .checked_sub(map.radar_log_mono_time)
        .is_some_and(|age| age <= STALE_NS)
    {
        map.slots = [None; 5];
        map.valid = false;
    }
    cmap::encode_at(&map, now)
}

fn capacity(name: &str) -> usize {
    services::lookup(name)
        .expect("CCNC map service is registered")
        .queue_size
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let stopped = Arc::new(AtomicBool::new(false));
    for signal in [libc::SIGINT, libc::SIGTERM] {
        signal_hook::flag::register(signal, Arc::clone(&stopped))?;
    }
    // Start the geometry thread before the main thread gains real-time priority.
    let mut geometry = vision::Builder::start()
        .map_err(|err| eprintln!("ccnc_mapd: camera geometry disabled: {err}"))
        .ok();
    configure();
    let specs = INPUTS.map(|endpoint| Subscription {
        endpoint,
        capacity: capacity(endpoint),
        polled: endpoint == "liveTracks",
    });
    let mut input = MultiSubscriber::queued_for_runtime(&specs)?;
    let mut output = Publisher::for_runtime(SERVICE, capacity(SERVICE))?;
    let mut pipeline = Pipeline::new((monotonic_ns() / 1_000) as u32);
    let mut waiting: Vec<(u64, Frame)> = Vec::new();
    let mut packets = Vec::new();

    while !stopped.load(Ordering::Relaxed) {
        if let Some(built) = geometry.as_ref().and_then(vision::Builder::take) {
            pipeline.set_vision_geometry(built);
            for (stamp, frame) in waiting.drain(..) {
                let _ = pipeline.vision(stamp, &frame);
            }
        }
        // liveTracks drives the update. Context events are drained and ordered
        // by their publisher timestamps just as in the reference daemon.
        for index in input.poll_ready(Duration::from_millis(20))? {
            for _ in 0..64 {
                let Some(bytes) = input.receive_one(index)? else {
                    break;
                };
                if let Some(stamp) = Event::read(&bytes).map(|event| event.stamp) {
                    packets.push((stamp, bytes));
                }
            }
        }
        packets.sort_by_key(|(stamp, _)| *stamp);
        for (_, bytes) in packets.drain(..) {
            if let Some(message) = vision::message(&bytes) {
                message.observe_front(&mut pipeline);
                if let Some(frame) = message.frame {
                    if let Err(Skipped::NeedsGeometry(calib)) =
                        pipeline.vision(message.stamp, &frame)
                    {
                        if let Some(builder) = geometry.as_mut() {
                            builder.request(calib);
                            waiting.retain(|(_, other)| other.view != frame.view);
                            waiting.push((message.stamp, frame));
                        }
                    }
                }
                continue;
            }
            if let Some(map) = pipeline
                .ingest(&bytes)
                .map_err(|err| io::Error::other(format!("map update: {err:?}")))?
            {
                output.send(&encode_output(map, monotonic_ns()))?;
            }
        }
        let now = monotonic_ns();
        if let Some(map) = pipeline.expire(now) {
            output.send(&encode_output(map, now))?;
        }
    }
    Ok(())
}

fn main() -> std::process::ExitCode {
    if std::env::args_os()
        .nth(1)
        .is_some_and(|arg| arg == "--version")
    {
        println!(
            "ccnc_mapd {} {}",
            env!("CARGO_PKG_VERSION"),
            env!("CCNC_CORE_SOURCE_HASH")
        );
        return std::process::ExitCode::SUCCESS;
    }
    if let Err(error) = run() {
        eprintln!("ccnc_mapd: {error}");
        // A failing display worker must leave the manager and card running.
        if on_device() {
            if let Err(marker_error) = std::fs::write(FAILURE_MARKER, b"ccnc_mapd fatal error\n") {
                eprintln!("ccnc_mapd: could not record failure: {marker_error}");
            }
        }
        return std::process::ExitCode::FAILURE;
    }
    std::process::ExitCode::SUCCESS
}
