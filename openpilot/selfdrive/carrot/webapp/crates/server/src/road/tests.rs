use super::{Camera, RoadHub, Source, Viewer};
use crate::fmp4::samples::{CONFIG, DELTA, IDR};
use carrot_platform::Params;
use carrot_protocol::drive::RoadVideoStatus;
use std::{
    fs, io,
    os::unix::fs::PermissionsExt,
    path::PathBuf,
    process,
    time::{Duration, Instant},
};
use tokio::{
    io::{AsyncReadExt, AsyncWriteExt},
    net::UnixStream,
    sync::watch,
    task::JoinHandle,
    time::{sleep, timeout},
};
use wire::packet::{Order, Packet, Shot, State};

/// A web without its device program. A script takes that place and only stays
/// alive; the test speaks for it.
struct Vehicle {
    root: PathBuf,
    hub: RoadHub,
    stop: watch::Sender<bool>,
    run: JoinHandle<io::Result<()>>,
}

impl Vehicle {
    fn new(camera: Camera) -> Self {
        let id = getrandom::u64().unwrap();
        let root = std::env::temp_dir().join(format!("carrot-road-{id:016x}"));
        fs::create_dir_all(root.join("params/d")).unwrap();
        fs::write(root.join("params/.lock"), "").unwrap();
        if camera == Camera::Cabin {
            // As an earlier web left it when it was killed.
            fs::write(root.join("params/d/IsDriverViewEnabled"), "1").unwrap();
        }
        let log = root.join("log");
        let script = format!(
            "#!/bin/sh\necho start $3 $4 >> {0}\ntrap 'echo stop >> {0}; exit' TERM\nwhile kill -0 $PPID; do rm {1} 2>/dev/null && exit 3; sleep 0.02; done\n",
            log.display(),
            root.join("crash").display(),
        );
        // A new file is written by another process, or a test that forks meanwhile
        // would keep it open and make it busy.
        let program = root.join("carrot-vision");
        let written = process::Command::new("/bin/sh")
            .args(["-c", "printf '%s' \"$1\" > \"$2\"", "sh", &script])
            .arg(&program)
            .status();
        assert!(written.unwrap().success());
        fs::set_permissions(&program, fs::Permissions::from_mode(0o700)).unwrap();
        let source = Source {
            socket: root.join("road.sock"),
            program,
        };
        let params = Params::open(&root.join("params"), "d").unwrap();
        let (stop, signal) = watch::channel(false);
        let (hub, run) = RoadHub::run(camera, source, params, signal).unwrap();
        Self {
            root,
            hub,
            stop,
            run: tokio::spawn(run),
        }
    }

    fn set(&self, key: &str, value: &str) {
        fs::write(self.root.join("params/d").join(key), value).unwrap();
    }

    fn drive(&self) {
        self.set("CarrotVisionEnabled", "1");
        self.set("IsOnroad", "1");
    }

    fn log(&self) -> String {
        fs::read_to_string(self.root.join("log")).unwrap_or_default()
    }

    fn driver_view(&self) -> bool {
        fs::read_to_string(self.root.join("params/d/IsDriverViewEnabled")).is_ok_and(|v| v == "1")
    }

    async fn program(&self) -> Program {
        let socket = self.root.join("road.sock");
        Program(UnixStream::connect(socket).await.unwrap())
    }

    async fn finish(self) {
        self.stop.send_replace(true);
        let limit = Duration::from_secs(2);
        timeout(limit, self.run).await.unwrap().unwrap().unwrap();
        fs::remove_dir_all(self.root).unwrap();
    }
}

struct Program(UnixStream);

impl Program {
    async fn send(&mut self, packet: Packet<'_>) {
        let mut bytes = Vec::new();
        packet.write(&mut bytes);
        self.0.write_all(&bytes).await.unwrap();
    }

    async fn format(&mut self) {
        let format = Packet::Format {
            width: 64,
            height: 48,
            config: CONFIG,
        };
        self.send(format).await;
    }

    async fn picture(&mut self, frame: u32, key: bool) {
        self.send(Packet::Picture {
            shot: Shot {
                frame,
                key,
                wide: false,
            },
            values: b"values",
            unit: if key { IDR } else { DELTA },
        })
        .await;
    }

    async fn order(&mut self) -> Order {
        let mut bytes = [0; Order::LEN];
        let read = self.0.read_exact(&mut bytes);
        timeout(Duration::from_secs(3), read)
            .await
            .expect("an order")
            .unwrap();
        Order::read(bytes).unwrap()
    }
}

async fn until(what: &str, mut ready: impl FnMut() -> bool) {
    timeout(Duration::from_secs(10), async {
        while !ready() {
            sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .unwrap_or_else(|_| panic!("{what}"));
}

async fn kinds(viewer: &mut Viewer) -> Vec<u8> {
    sleep(Duration::from_millis(50)).await;
    std::iter::from_fn(|| viewer.next(true))
        .map(|m| m[0])
        .collect()
}

#[tokio::test]
async fn one_open_connection_follows_settings_ignition_and_a_new_program() {
    let vehicle = Vehicle::new(Camera::Road);
    let mut viewer = vehicle.hub.join().unwrap();
    let is = |viewer: &Viewer, expected| viewer.status() == expected;
    until("disabled", || is(&viewer, RoadVideoStatus::Disabled)).await;
    vehicle.set("CarrotVisionEnabled", "1");
    until("offroad", || is(&viewer, RoadVideoStatus::Offroad)).await;
    assert_eq!(vehicle.log(), "");
    vehicle.set("IsOnroad", "1");
    until("starting", || is(&viewer, RoadVideoStatus::Starting)).await;
    until("started", || vehicle.log() == "start --camera road\n").await;
    let mut program = vehicle.program().await;
    assert!(matches!(program.order().await, Order::Bitrate(1_500_000)));
    program.format().await;
    program.picture(100, true).await;
    program.picture(101, false).await;
    until("live", || is(&viewer, RoadVideoStatus::Live)).await;
    assert_eq!(kinds(&mut viewer).await, [1, 2, 2]);

    // A second browser changes nothing for the first and starts at once.
    let mut second = vehicle.hub.join().unwrap();
    assert_eq!(kinds(&mut second).await, [1, 2, 2]);
    drop(second);

    // Without the encoder the values go on.
    program.send(Packet::State(State::NoEncoder)).await;
    let shot = Shot {
        frame: 102,
        ..Shot::default()
    };
    let values = b"values";
    program.send(Packet::Values { shot, values }).await;
    until("no encoder", || is(&viewer, RoadVideoStatus::NoEncoder)).await;
    assert_eq!(kinds(&mut viewer).await, [3]);

    // The program crashes. The same viewer goes on with the next one.
    let crash = vehicle.root.join("crash");
    fs::write(&crash, "").unwrap();
    until("crashed", || !crash.exists()).await;
    drop(program);
    until("again", || vehicle.log().matches("start").count() == 2).await;
    let mut program = vehicle.program().await;
    program.format().await;
    program.picture(110, true).await;
    until("live again", || is(&viewer, RoadVideoStatus::Live)).await;
    assert!(kinds(&mut viewer).await.ends_with(&[2]));

    vehicle.set("IsOnroad", "0");
    until("parked", || is(&viewer, RoadVideoStatus::Offroad)).await;
    until("stopped", || vehicle.log().ends_with("stop\n")).await;
    vehicle.finish().await;
}

#[tokio::test]
async fn a_missing_key_is_ordered_once_and_the_web_never_leaves_a_program() {
    let vehicle = Vehicle::new(Camera::Road);
    vehicle.drive();
    sleep(Duration::from_millis(200)).await;
    assert_eq!(vehicle.log(), "", "nobody watches yet");
    let mut viewer = vehicle.hub.join().unwrap();
    until("started", || !vehicle.log().is_empty()).await;
    let mut program = vehicle.program().await;
    assert!(matches!(program.order().await, Order::Bitrate(_)));
    program.format().await;
    for frame in 100..110 {
        program.picture(frame, false).await;
    }
    assert!(matches!(program.order().await, Order::KeyFrame));
    let more = timeout(Duration::from_millis(300), program.order());
    assert!(more.await.is_err(), "one order is enough");
    assert_eq!(kinds(&mut viewer).await, [3], "the graphics move already");
    program.picture(110, true).await;
    assert_eq!(kinds(&mut viewer).await, [1, 2]);

    let log = vehicle.root.join("log");
    let begun = Instant::now();
    vehicle.stop.send_replace(true);
    until("the web stops it", || {
        fs::read_to_string(&log).unwrap().ends_with("stop\n")
    })
    .await;
    assert!(begun.elapsed() < Duration::from_millis(700));
    vehicle.finish().await;
}

#[tokio::test]
async fn the_number_of_viewers_is_bounded_and_a_place_is_free_again() {
    let hub = RoadHub::new(Camera::Road);
    let mut viewers: Vec<_> = std::iter::from_fn(|| hub.join()).collect();
    assert_eq!(viewers.len(), super::MAX_VIEWERS);
    viewers.pop();
    assert!(hub.join().is_some());
}

#[tokio::test]
async fn the_driver_camera_never_keeps_a_car_from_driving() {
    let vehicle = Vehicle::new(Camera::Cabin);
    until("a leftover is cleared", || !vehicle.driver_view()).await;
    // The device's own screen may ask, and nobody watches here.
    vehicle.set("IsDriverViewEnabled", "1");
    sleep(Duration::from_millis(100)).await;
    assert!(vehicle.driver_view());
    vehicle.set("IsDriverViewEnabled", "0");

    // The cameras start only after the program saw that the ignition is off.
    let mut viewer = vehicle.hub.join().unwrap();
    until("started", || vehicle.log() == "start --camera driver\n").await;
    let mut program = vehicle.program().await;
    program.send(Packet::State(State::NoCamera)).await;
    sleep(Duration::from_millis(1200)).await;
    assert!(!vehicle.driver_view());
    assert!(viewer.status() == RoadVideoStatus::Starting);
    program.send(Packet::Ignition(false)).await;
    until("asked", || vehicle.driver_view()).await;
    program.send(Packet::State(State::Ready)).await;
    program.format().await;
    program.picture(100, true).await;
    until("live", || viewer.status() == RoadVideoStatus::Live).await;
    assert_eq!(kinds(&mut viewer).await, [1, 2]);

    // The program sees the ignition while the driving software still waits.
    let begun = Instant::now();
    program.send(Packet::Ignition(true)).await;
    until("ignition", || viewer.status() == RoadVideoStatus::Onroad).await;
    until("released", || !vehicle.driver_view()).await;
    let took = begun.elapsed();
    assert!(took < Duration::from_millis(500), "{took:?}");
    until("the program ends", || vehicle.log().ends_with("stop\n")).await;
    vehicle.set("IsOnroad", "1");
    drop(viewer);
    let viewer = vehicle.hub.join().unwrap();
    sleep(Duration::from_millis(1200)).await;
    assert!(viewer.status() == RoadVideoStatus::Onroad && !vehicle.driver_view());

    // A program that dies or falls silent cannot see the ignition.
    let starts = |count| vehicle.log().matches("start").count() == count;
    vehicle.set("IsOnroad", "0");
    until("the next one", || starts(2)).await;
    let mut program = vehicle.program().await;
    program.send(Packet::Ignition(false)).await;
    until("asked again", || vehicle.driver_view()).await;
    drop(program);
    until("released with it", || !vehicle.driver_view()).await;
    until("the third", || starts(3)).await;
    let mut program = vehicle.program().await;
    program.send(Packet::Ignition(false)).await;
    until("asked once more", || vehicle.driver_view()).await;
    until("silence", || !vehicle.driver_view()).await;

    // So does a phone that vanishes, and a web that stops.
    program.send(Packet::Ignition(false)).await;
    until("asked for the last time", || vehicle.driver_view()).await;
    vehicle.stop.send_replace(true);
    until("the web stops", || !vehicle.driver_view()).await;
    drop(viewer);
    vehicle.finish().await;
}
