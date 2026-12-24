//! PC-only probe. The test harness owns the temporary namespace and replay.
use carrot_protocol::stream::Cluster;
use cereal_bridge::{ReadError, Service, Subscription, Value, decode};
use std::{
    fs,
    io::Write,
    path::Path,
    thread,
    time::{Duration, Instant},
};

fn resources() -> (usize, usize) {
    let fds = fs::read_dir("/proc/self/fd").unwrap().count();
    let maps = fs::read_to_string("/proc/self/maps").unwrap();
    let queues = maps
        .lines()
        .filter(|line| line.contains("/dev/shm/msgq_"))
        .count();
    (fds, queues)
}

fn cases() -> [(Service, &'static str, Value); 3] {
    [
        (
            Service::CarState,
            "carState",
            Value::Car {
                v_ego: 12.5,
                a_ego: Some(0.0),
                steering_angle_deg: Some(0.0),
                gear_shifter: None,
                cruise_speed_mps: None,
                cluster: Some(Cluster {
                    speed_mps: None,
                    set_speed_kph: None,
                    gear_step: None,
                    left_blinker: false,
                    right_blinker: false,
                    left_blindspot: false,
                    right_blindspot: false,
                    brake_lights: false,
                    left_lane_line: 0,
                    right_lane_line: 0,
                    lane_mode: false,
                    fuel: None,
                    urea: None,
                    tires_psi: [None; 4],
                    ev_active: false,
                }),
                main_cruise: vec![],
            },
        ),
        (
            Service::ControlsState,
            "controlsState",
            Value::Controls {
                curvature: -0.125,
                lateral_output: None,
                active_lane_line: Some(false),
            },
        ),
        (
            Service::DeviceState,
            "deviceState",
            Value::Device {
                memory_usage_percent: Some(0),
                free_space_percent: Some(37.5),
                cpu_temp_c: vec![],
                device_type: "unknown".into(),
                started: false,
            },
        ),
    ]
}

struct Stream {
    reader: Subscription,
    name: &'static str,
    expected: Value,
    stamp: u64,
    received: u64,
    count: usize,
}

fn receive() {
    let mut streams = cases().map(|(service, name, expected)| Stream {
        reader: Subscription::open(service).unwrap(),
        name,
        expected,
        stamp: 0,
        received: 0,
        count: 0,
    });
    // native.sh starts the independent replay only after every fresh queue exists.
    println!("ready");
    std::io::stdout().flush().unwrap();
    let deadline = Instant::now() + Duration::from_secs(10);
    const FINAL: u64 = 3_000_000_000; // End of the synthetic segment in replay.cpp.
    while streams.iter().any(|s| s.stamp != FINAL) {
        for stream in &mut streams {
            assert!(
                Instant::now() < deadline,
                "{}: last timestamp {}",
                stream.name,
                stream.stamp
            );
            let result = stream.reader.poll(Duration::from_millis(2)).unwrap();
            let Some(sample) = result.update else {
                assert_eq!(result.received_ns, stream.received);
                continue;
            };
            assert!(result.alive && result.received_ns > stream.received);
            assert!(sample.log_mono_time > stream.stamp && sample.log_mono_time <= FINAL);
            assert_eq!(sample.valid, sample.log_mono_time == FINAL);
            assert_eq!(sample.value, stream.expected);
            stream.received = result.received_ns;
            stream.stamp = sample.log_mono_time;
            stream.count += 1;
        }
    }
    // Quit the replay CLI over stdin, then observe all three liveness windows expire.
    println!("q");
    std::io::stdout().flush().unwrap();
    for mut stream in streams {
        let name = stream.name;
        assert!(
            stream.count >= 2,
            "{name}: missed the invalid-to-valid transition"
        );
        loop {
            assert!(Instant::now() < deadline, "{name}: never went stale");
            let idle = stream.reader.poll(Duration::from_millis(50)).unwrap();
            assert!(idle.update.is_none() && idle.received_ns == stream.received);
            if !idle.alive {
                break;
            }
        }
        eprintln!(
            "{name}: {} msgq updates, valid transition, final sample and expiry verified",
            stream.count
        );
    }
}

fn exercise(replay: &Path) {
    let prefix = std::env::var("OPENPILOT_PREFIX").unwrap();
    assert!(prefix.starts_with("cw-test-") && !prefix.contains('/'));
    let namespace = std::path::PathBuf::from(format!("/dev/shm/msgq_{prefix}"));
    for (service, name, expected) in cases() {
        let frame = fs::read(replay.join(name)).unwrap();
        let before = resources();
        let queue = namespace.join(name);
        assert!(!queue.try_exists().unwrap());
        for cycle in 0..1_000 {
            let mut reader = Subscription::open(service).unwrap();
            let wait = if cycle == 0 {
                Duration::from_millis(5)
            } else {
                Duration::ZERO
            };
            let idle = reader.poll(wait).unwrap();
            assert!(!idle.alive && idle.update.is_none() && idle.received_ns == 0);
            if cycle == 0 {
                assert!(matches!(
                    reader.poll(Duration::MAX),
                    Err(ReadError::TimeoutOutOfRange)
                ));
            }
            let sample = decode(service, &frame).unwrap();
            assert_eq!(sample.value, expected);
            assert!(sample.log_mono_time > 0 && sample.valid);
            drop(reader);
            // msgq unmaps on close but keeps the reader TID until eviction.
            // This probe exclusively owns the temporary queue. Don't recycle slots.
            fs::remove_file(&queue).unwrap();
        }
        assert_eq!(resources(), before);
        println!("{name}: 1000 isolated open/poll/drop and replay decodes, stable fd/map counts");
    }
}

fn main() {
    let Some(path) = std::env::args_os().nth(1) else {
        assert!(matches!(
            Subscription::open(Service::CarState),
            Err(ReadError::Unavailable)
        ));
        return;
    };
    if path == "--receive" {
        let before = resources();
        receive();
        assert_eq!(resources(), before);
        return;
    }
    // Join the receiver before re-subscribing from a different thread.
    for _ in 0..2 {
        thread::scope(|s| s.spawn(|| exercise(Path::new(&path))).join().unwrap());
    }
}
