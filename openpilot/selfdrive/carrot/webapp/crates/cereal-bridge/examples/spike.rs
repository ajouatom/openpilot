//! PC-only probe. Replay inputs are local files, never messages on a vehicle bus.
use cereal_bridge::{ReadError, Service, Subscription, Value, decode};
use std::{fs, path::Path, thread, time::Duration};

fn resources() -> (usize, usize) {
    let fds = fs::read_dir("/proc/self/fd").unwrap().count();
    let maps = fs::read_to_string("/proc/self/maps").unwrap();
    let queues = maps
        .lines()
        .filter(|line| line.contains("/dev/shm/msgq_"))
        .count();
    (fds, queues)
}

fn exercise(replay: &Path) {
    let prefix = std::env::var("OPENPILOT_PREFIX").unwrap();
    assert!(prefix.starts_with("cw-test-") && !prefix.contains('/'));
    let namespace = std::path::PathBuf::from(format!("/dev/shm/msgq_{prefix}"));
    let cases = [
        (Service::CarState, "carState", Value::SpeedMps(12.5)),
        (
            Service::ControlsState,
            "controlsState",
            Value::Curvature(-0.125),
        ),
        (
            Service::DeviceState,
            "deviceState",
            Value::FreeSpacePercent(37.5),
        ),
    ];
    for (service, name, expected) in cases {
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
    // Join the receiver before re-subscribing from a different thread.
    for _ in 0..2 {
        thread::scope(|s| s.spawn(|| exercise(Path::new(&path))).join().unwrap());
    }
}
