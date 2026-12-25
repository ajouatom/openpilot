//! Isolated Linux receiver. Only this child touches msgq and its signal policy.
//! The trial supervisor closes stdin to release all subscriptions.
//!
//! --reattach      keep running while publishers are absent and rejoin them
//! --navi          serve navigation frames on demand instead of the telemetry
//! --road          serve road pictures on demand instead of the telemetry
//! --cabin         the same for the driver camera, with the ignition
//! --device-queue  read the vehicle's own queues, see trial/live.rs
//! --manager-state add the manager heartbeat to the telemetry
//!
//! --encoder PROGRAM ARGS becomes that program, which then stops with the web
use cereal_bridge::{
    Capture, MAX_CAPTURE_BYTES, ManagerCapture, ManagerSubscription, ReadError, Service,
    Subscription, Value,
};
use std::{
    io::{self, Read},
    os::unix::{net::UnixDatagram, process::CommandExt},
    process::Command,
    sync::mpsc,
    thread,
    time::{Duration, Instant},
};

// Keep quiet sources fresh without forwarding every draw and control cycle.
const REFRESH: Duration = Duration::from_millis(250);
// The sensor runs at 104 Hz. A page that shows its tilt needs a tenth of that.
const TILT: Duration = Duration::from_millis(100);

#[derive(Default)]
struct MainPrompt {
    last_car_ns: u64,
    pressed_ns: Option<u64>,
    triggered: bool,
    sequence: u32,
}

impl MainPrompt {
    // Mirrors CruiseMainOpenpilotToggle. Consume every edge before coalescing
    // carState, and attach the counter only to a real selfdriveState update.
    fn observe(&mut self, capture: &mut Capture) {
        const FRESH_NS: u64 = 100_000_000;
        const HOLD_NS: u64 = 2_000_000_000;
        let stamp = capture.sample.log_mono_time;
        let fresh = capture.sample.valid && capture.received_ns - stamp < FRESH_NS;
        match &mut capture.sample.value {
            Value::Car { main_cruise, .. } => {
                if !fresh || stamp.saturating_sub(self.last_car_ns) >= FRESH_NS {
                    self.pressed_ns = None;
                }
                self.last_car_ns = stamp;
                if fresh {
                    for &pressed in main_cruise.iter() {
                        if !pressed {
                            self.pressed_ns = None;
                        } else if self.pressed_ns.is_none() {
                            self.pressed_ns = Some(stamp);
                            self.triggered = false;
                        }
                    }
                }
            }
            Value::SelfdriveState {
                enabled,
                prompt_sequence,
                ..
            } => {
                if !fresh || capture.received_ns.saturating_sub(self.last_car_ns) >= FRESH_NS {
                    self.pressed_ns = None;
                }
                if !*enabled
                    && !self.triggered
                    && self
                        .pressed_ns
                        .is_some_and(|start| stamp.saturating_sub(start) >= HOLD_NS)
                {
                    self.triggered = true;
                    self.sequence = self.sequence.wrapping_add(1);
                }
                *prompt_sequence = self.sequence;
            }
            _ => {}
        }
    }
}

/// Merges sensor samples that wait for the next datagram into their mean.
#[derive(Default)]
struct Merged {
    count: f32,
    low: [f32; 3],
    high: [f32; 3],
}

impl Merged {
    fn add(&mut self, waiting: Option<&Capture>, next: &mut Capture) {
        let valid = next.sample.valid;
        let Value::Accelerometer {
            acceleration,
            shake,
        } = &mut next.sample.value
        else {
            return;
        };
        let mean = match waiting.map(|capture| &capture.sample) {
            Some(sample) if sample.valid && valid => match &sample.value {
                Value::Accelerometer { acceleration, .. } => *acceleration,
                _ => return,
            },
            _ => {
                *self = Self {
                    count: 1.,
                    low: *acceleration,
                    high: *acceleration,
                };
                return;
            }
        };
        self.count += 1.;
        for axis in 0..3 {
            let value = acceleration[axis];
            self.low[axis] = self.low[axis].min(value);
            self.high[axis] = self.high[axis].max(value);
            *shake = shake.max(self.high[axis] - self.low[axis]);
            acceleration[axis] = mean[axis] + (value - mean[axis]) / self.count;
        }
    }
}

#[derive(Default)]
struct Latest {
    source_ns: u64,
    pending: Option<Capture>,
    last_sent: Option<(Instant, bool, Value)>,
    refresh: Option<Duration>,
    merged: Merged,
}

impl Latest {
    fn offer(&mut self, mut next: Capture, prompt: &mut MainPrompt) {
        let stamp = next.sample.log_mono_time;
        if stamp <= self.source_ns || stamp > next.received_ns {
            return;
        }
        self.source_ns = stamp;
        prompt.observe(&mut next);
        self.merged.add(self.pending.as_ref(), &mut next);
        self.pending = Some(next);
    }

    fn flush(&mut self, output: &UnixDatagram) -> io::Result<()> {
        let Some(next) = &self.pending else {
            return Ok(());
        };
        let sample = &next.sample;
        if let Some((sent, valid, value)) = &self.last_sent
            && sent.elapsed() < self.refresh.unwrap_or(REFRESH)
            && *valid == sample.valid
            && (!sample.valid || *value == sample.value)
        {
            return Ok(());
        }
        if let (Some((sent, true, _)), true, Value::Accelerometer { .. }) =
            (&self.last_sent, sample.valid, &sample.value)
            && sent.elapsed() < TILT
        {
            return Ok(());
        }
        let bytes = serde_json::to_vec(next)?;
        if bytes.len() > MAX_CAPTURE_BYTES {
            return Err(io::Error::other("oversized projection"));
        }
        // Retain only the most recent unsent sample with its original timestamps.
        match output.send(&bytes) {
            Ok(_) => {
                if matches!(
                    sample.value,
                    Value::UiDebug { .. }
                        | Value::SelfdriveState { .. }
                        | Value::CarrotMan { .. }
                        | Value::Plan { .. }
                        | Value::Accelerometer { .. }
                ) {
                    self.last_sent = Some((Instant::now(), sample.valid, sample.value.clone()));
                }
                self.pending = None;
            }
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => (),
            Err(e) => return Err(e),
        }
        Ok(())
    }
}

// A manager invalidation must not coalesce into the next valid heartbeat
// under backpressure. Keep one unsent datagram and leave the rest queued.
struct Manager {
    reader: Option<ManagerSubscription>,
    pending: Option<ManagerCapture>,
    retry: Instant,
}

impl Manager {
    fn attach(&mut self) -> Result<(), ReadError> {
        if self.reader.is_none() && Instant::now() >= self.retry {
            self.retry = Instant::now() + ABSENT;
            self.reader = Some(ManagerSubscription::attach()?);
        }
        Ok(())
    }

    fn collect(&mut self, output: &UnixDatagram, reattach: bool) -> io::Result<()> {
        if self.pending.is_none()
            && let Some(reader) = &mut self.reader
        {
            self.pending = match reader.poll() {
                Ok(capture) => capture,
                Err(ReadError::Decode(_)) => Some(ManagerCapture::ManagerLost),
                Err(_) if reattach => {
                    self.reader = None;
                    self.retry = Instant::now() + LOST;
                    Some(ManagerCapture::ManagerLost)
                }
                Err(error) => return Err(io::Error::other(format!("manager queue: {error:?}"))),
            };
        }
        if let Some(capture) = &self.pending {
            match output.send(&serde_json::to_vec(capture)?) {
                Ok(_) => self.pending = None,
                Err(error) if error.kind() == io::ErrorKind::WouldBlock => (),
                Err(error) => return Err(error),
            }
        }
        Ok(())
    }
}

fn collect(
    service: Service,
    reader: &mut Subscription,
    latest: &mut Latest,
    prompt: &mut MainPrompt,
    updates: bool,
) -> Result<(), ReadError> {
    // Bound work per service even if another publisher continually fills its queue.
    for _ in 0..32 {
        let result = if updates {
            reader.poll_for_updates(Duration::ZERO)
        } else {
            reader.poll(Duration::ZERO)
        };
        let poll = match result {
            Ok(poll) => poll,
            Err(ReadError::Decode(_)) => {
                if matches!(service, Service::CarState | Service::SelfdriveState) {
                    prompt.pressed_ns = None;
                }
                continue;
            }
            Err(error) => return Err(error),
        };
        let Some(sample) = poll.update else { break };
        latest.offer(
            Capture {
                received_ns: poll.received_ns,
                sample,
            },
            prompt,
        );
    }
    Ok(())
}

// A device publisher can start late, restart, or evict every reader of a full
// queue. Rejoin that one queue. The other services keep their readers.
const LOST: Duration = Duration::from_millis(100);
const ABSENT: Duration = Duration::from_secs(1);

struct Source {
    service: Service,
    reader: Option<Subscription>,
    latest: Latest,
    retry: Instant,
}

impl Source {
    fn attach(&mut self) -> Result<(), ReadError> {
        if self.reader.is_none() && Instant::now() >= self.retry {
            self.retry = Instant::now() + ABSENT;
            self.reader = Some(Subscription::attach(self.service)?);
        }
        Ok(())
    }

    fn collect(&mut self, prompt: &mut MainPrompt, updates: bool) -> Result<(), ReadError> {
        let Some(reader) = &mut self.reader else {
            return Ok(());
        };
        let result = collect(self.service, reader, &mut self.latest, prompt, updates);
        if result.is_err() {
            self.reader = None;
            self.retry = Instant::now() + LOST;
            if matches!(self.service, Service::CarState | Service::SelfdriveState) {
                prompt.pressed_ns = None;
            }
        }
        result
    }
}

#[derive(Debug, Default, PartialEq)]
struct Options {
    navi: bool,
    road: bool,
    cabin: bool,
    manager: bool,
    reattach: bool,
    device_queue: bool,
}

impl Options {
    fn parse(args: impl Iterator<Item = String>) -> io::Result<Self> {
        let mut options = Self::default();
        for arg in args {
            let flag = match arg.as_str() {
                "--navi" => &mut options.navi,
                "--road" => &mut options.road,
                "--cabin" => &mut options.cabin,
                "--manager-state" => &mut options.manager,
                "--reattach" => &mut options.reattach,
                "--device-queue" => &mut options.device_queue,
                _ => return Err(io::Error::other("unknown collector option")),
            };
            *flag = true;
        }
        let purposes = [options.navi, options.road, options.cabin, options.manager];
        let demand = options.navi || options.road || options.cabin;
        if purposes.into_iter().filter(|&set| set).count() > 1 {
            return Err(io::Error::other("one collector serves one purpose"));
        }
        if options.device_queue && !demand && !options.reattach {
            return Err(io::Error::other("a device reader must reattach"));
        }
        Ok(options)
    }
}

/// Returns only when the program could not be started.
/// A second publisher would end the first one. Manager still runs its own encoder
/// between an update and the reboot, and its pictures serve as well.
fn runs_already(command: &[String]) -> bool {
    let line = command.join("\0") + "\0";
    std::fs::read_dir("/proc").is_ok_and(|entries| {
        entries
            .flatten()
            .filter_map(|entry| std::fs::read(entry.path().join("cmdline")).ok())
            .any(|other| other == line.as_bytes())
    })
}

fn become_encoder(command: &[String]) -> io::Result<()> {
    let (program, args) = command.split_first().ok_or(io::ErrorKind::InvalidInput)?;
    if runs_already(command) {
        return Err(io::Error::other("another encoder is running"));
    }
    cereal_bridge::end_with_parent()?;
    Err(Command::new(program).args(args).exec())
}

fn main() -> io::Result<()> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    if let Some(("--encoder", command)) = args.split_first().map(|(a, rest)| (a.as_str(), rest)) {
        return become_encoder(command);
    }
    let options = Options::parse(args.into_iter())?;
    cereal_bridge::prepare_collector()?;
    if options.device_queue {
        cereal_bridge::select_device_queue()?;
    }
    if options.navi {
        return cereal_bridge::run_navi_collector();
    }
    if options.road || options.cabin {
        return cereal_bridge::run_road_collector(options.cabin);
    }
    let output = UnixDatagram::unbound()?;
    output.connect("capture.sock")?;
    output.set_nonblocking(true)?;
    // The benchmark does not opt in.
    let mut manager = options.manager.then(|| Manager {
        reader: None,
        pending: None,
        retry: Instant::now(),
    });
    let mut sources = [
        Service::CarState,
        Service::ControlsState,
        Service::DeviceState,
        Service::RoadCameraState,
        Service::LiveCalibration,
        Service::UiDebug,
        Service::SelfdriveState,
        Service::CarrotMan,
        Service::ModelV2,
        Service::RadarState,
        Service::CarControl,
        Service::LongitudinalPlan,
        Service::Accelerometer,
    ]
    .map(|service| Source {
        service,
        reader: None,
        // Ten periods at 100 Hz is shorter than the UI's quiet refresh.
        latest: Latest {
            refresh: (manager.is_some() && service == Service::SelfdriveState)
                .then_some(Duration::from_millis(50)),
            ..Latest::default()
        },
        retry: Instant::now(),
    });
    // The isolated tests require every publisher. A device does not.
    if let Some(manager) = &mut manager {
        let result = manager.attach();
        if !options.reattach {
            result.map_err(|error| io::Error::other(format!("manager attach: {error:?}")))?;
        }
    }
    for source in &mut sources {
        let result = source.attach();
        if !options.reattach {
            result.map_err(|e| io::Error::other(format!("attach: {e:?}")))?;
        }
    }

    let (stop, shutdown) = mpsc::channel();
    thread::spawn(move || {
        let _ = io::stdin().read(&mut [0]);
        let _ = stop.send(());
    });
    println!("ready");
    let mut prompt = MainPrompt::default();
    while shutdown.recv_timeout(Duration::from_millis(5)) == Err(mpsc::RecvTimeoutError::Timeout) {
        if let Some(manager) = &mut manager {
            if options.reattach {
                let _ = manager.attach();
            }
            manager.collect(&output, options.reattach)?;
        }
        for source in &mut sources {
            if options.reattach {
                let _ = source.attach();
            }
            let result = source.collect(&mut prompt, manager.is_some());
            if !options.reattach {
                result.map_err(|e| io::Error::other(format!("queue: {e:?}")))?;
            }
            source.latest.flush(&output)?;
        }
    }
    Ok(())
}

#[test]
fn only_explicit_and_compatible_modes_start() {
    let parse = |args: &[&str]| Options::parse(args.iter().map(|arg| arg.to_string()));
    assert_eq!(parse(&[]).unwrap(), Options::default());
    let device = parse(&["--reattach", "--device-queue"]).unwrap();
    assert!(device.reattach && device.device_queue && !device.manager);
    assert!(parse(&["--navi", "--device-queue"]).is_ok());
    assert!(parse(&["--manager-state"]).unwrap().manager);
    let web = parse(&["--reattach", "--manager-state", "--device-queue"]).unwrap();
    assert!(web.manager && web.reattach && web.device_queue);
    let road = parse(&["--road", "--device-queue"]).unwrap();
    assert!(road.road && road.device_queue && !road.navi);
    assert!(parse(&["--cabin", "--device-queue"]).unwrap().cabin);
    for refused in [
        &["--device-queue"][..],
        &["--cabin", "--road"],
        &["--manager-state", "--navi"],
        &["--navi", "--road"],
        &["--device"],
    ] {
        assert!(parse(refused).is_err(), "{refused:?}");
    }
}

#[test]
fn an_encoder_never_joins_a_running_one() {
    let command = ["/bin/sleep", "60.0625"].map(String::from);
    assert!(!runs_already(&command));
    let mut other = Command::new(&command[0]).arg(&command[1]).spawn().unwrap();
    // The new process carries its own name shortly after the spawn.
    let found = (0..100).any(|_| {
        thread::sleep(Duration::from_millis(10));
        runs_already(&command)
    });
    other.kill().unwrap();
    other.wait().unwrap();
    assert!(found && !runs_already(&command));
}

#[test]
fn main_prompt_requires_a_continuous_hold_and_disengagement() {
    let mut prompt = MainPrompt::default();
    let mut step = |ms, edges, valid, enabled| {
        let ns = ms * 1_000_000u64;
        let capture = |value| Capture {
            received_ns: ns,
            sample: cereal_bridge::Sample {
                log_mono_time: ns,
                valid,
                value,
            },
        };
        prompt.observe(&mut capture(Value::Car {
            v_ego: 0.,
            a_ego: None,
            steering_angle_deg: None,
            gear_shifter: None,
            cruise_speed_mps: None,
            cluster: None,
            main_cruise: edges,
        }));
        let mut state = capture(Value::SelfdriveState {
            alert: 0,
            enabled,
            prompt_sequence: 0,
            gap: None,
        });
        prompt.observe(&mut state);
        let Value::SelfdriveState {
            prompt_sequence, ..
        } = state.sample.value
        else {
            panic!()
        };
        prompt_sequence
    };
    for i in 1..=45 {
        let edges = if i == 1 || i == 5 { vec![true] } else { vec![] };
        assert_eq!(step(i * 50, edges, true, i >= 41), 0);
    }
    assert_eq!(step(2300, vec![], true, false), 1);
    assert_eq!(step(2350, vec![], true, false), 1);
    assert_eq!(step(2400, vec![false, true], true, false), 1);
    // A gap, invalid frame, or release must cancel the hold.
    for ms in (2600..=8900).step_by(50) {
        let edges = match ms {
            4700 | 6800 => vec![true],
            7800 => vec![false],
            _ => vec![],
        };
        assert_eq!(step(ms, edges, ms != 5700, false), 1);
    }
    for ms in (8950..=10950).step_by(50) {
        let edges = if ms == 8950 { vec![true] } else { vec![] };
        assert_eq!(
            step(ms, edges, true, false),
            if ms == 10950 { 2 } else { 1 }
        );
    }
}

#[test]
fn quiet_updates_refresh_periodically_but_changes_and_invalidations_send_immediately() {
    let (tx, rx) = UnixDatagram::pair().unwrap();
    rx.set_nonblocking(true).unwrap();
    let mut latest = Latest::default();
    let mut prompt = MainPrompt::default();
    let offer = |latest: &mut Latest, prompt: &mut MainPrompt, time, recording, valid| {
        latest.offer(
            Capture {
                received_ns: time,
                sample: cereal_bridge::Sample {
                    log_mono_time: time,
                    valid,
                    value: Value::UiDebug { recording },
                },
            },
            prompt,
        );
        latest.flush(&tx).unwrap();
    };
    let read = || {
        let mut bytes = [0; MAX_CAPTURE_BYTES];
        rx.recv(&mut bytes)
            .map(|n| serde_json::from_slice::<Capture>(&bytes[..n]).unwrap())
    };
    offer(&mut latest, &mut prompt, 1, false, true);
    assert_eq!(read().unwrap().received_ns, 1);
    offer(&mut latest, &mut prompt, 2, false, true);
    assert_eq!(read().unwrap_err().kind(), io::ErrorKind::WouldBlock);
    latest.last_sent.as_mut().unwrap().0 -= REFRESH;
    latest.flush(&tx).unwrap();
    assert_eq!(read().unwrap().received_ns, 2);
    offer(&mut latest, &mut prompt, 3, true, true);
    assert_eq!(read().unwrap().received_ns, 3);
    offer(&mut latest, &mut prompt, 4, true, false);
    assert!(!read().unwrap().sample.valid);
}

#[test]
fn a_full_socket_keeps_the_final_invalidation() {
    use cereal_bridge::Sample;
    let (tx, rx) = UnixDatagram::pair().unwrap();
    tx.set_nonblocking(true).unwrap();
    let mut latest = Latest::default();
    let sample = |time, valid| Capture {
        received_ns: time + 1,
        sample: Sample {
            log_mono_time: time,
            valid,
            value: Value::SpeedMps(0.0),
        },
    };
    let mut prompt = MainPrompt::default();
    latest.offer(sample(1, true), &mut prompt);
    while tx.send(&[0]).is_ok() {}
    latest.flush(&tx).unwrap();
    assert!(latest.pending.is_some());
    latest.offer(sample(3, false), &mut prompt);
    latest.offer(sample(2, true), &mut prompt);
    latest.flush(&tx).unwrap();
    rx.set_nonblocking(true).unwrap();
    while rx.recv(&mut [0]).is_ok() {}
    latest.flush(&tx).unwrap();
    let mut bytes = [0; MAX_CAPTURE_BYTES];
    let len = rx.recv(&mut bytes).unwrap();
    let last: Capture = serde_json::from_slice(&bytes[..len]).unwrap();
    assert!(!last.sample.valid && last.received_ns == 4 && latest.pending.is_none());
}

#[test]
fn sensor_samples_merge_into_a_mean_and_its_shake_until_the_next_datagram() {
    let (tx, rx) = UnixDatagram::pair().unwrap();
    rx.set_nonblocking(true).unwrap();
    let mut latest = Latest::default();
    let mut prompt = MainPrompt::default();
    let offer = |latest: &mut Latest, prompt: &mut MainPrompt, time, forward, valid| {
        latest.offer(
            Capture {
                received_ns: time,
                sample: cereal_bridge::Sample {
                    log_mono_time: time,
                    valid,
                    value: Value::Accelerometer {
                        acceleration: [forward, 0., -9.75],
                        shake: 0.,
                    },
                },
            },
            prompt,
        );
        latest.flush(&tx).unwrap();
    };
    let read = || {
        let mut bytes = [0; MAX_CAPTURE_BYTES];
        let count = rx.recv(&mut bytes).ok()?;
        let capture: Capture = serde_json::from_slice(&bytes[..count]).unwrap();
        let Value::Accelerometer {
            acceleration,
            shake,
        } = capture.sample.value
        else {
            panic!()
        };
        Some((
            capture.received_ns,
            capture.sample.valid,
            acceleration[0],
            shake,
        ))
    };
    // The first sample is shown at once. The rest wait and arrive as one.
    offer(&mut latest, &mut prompt, 1, 4., true);
    assert_eq!(read(), Some((1, true, 4., 0.)));
    for (time, forward) in [(2, 1.), (3, 2.), (4, 3.)] {
        offer(&mut latest, &mut prompt, time, forward, true);
        assert_eq!(read(), None);
    }
    latest.last_sent.as_mut().unwrap().0 -= TILT;
    latest.flush(&tx).unwrap();
    assert_eq!(read(), Some((4, true, 2., 2.)));
    // A failure is not averaged away, and nothing before it is kept.
    offer(&mut latest, &mut prompt, 5, 1., true);
    offer(&mut latest, &mut prompt, 6, 9., false);
    assert_eq!(read(), Some((6, false, 9., 0.)));
    offer(&mut latest, &mut prompt, 7, 5., true);
    assert_eq!(read(), Some((7, true, 5., 0.)));
}
