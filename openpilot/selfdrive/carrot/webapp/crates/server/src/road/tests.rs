use super::{Camera, RoadHub, SILENCE, Viewer};
use crate::fmp4::samples::{CONFIG, DELTA, IDR};
use carrot_platform::Params;
use carrot_protocol::drive::RoadVideoStatus;
use cereal_bridge::RoadHeader;
use std::{fs, io, path::PathBuf, time::Duration};
use tokio::{
    io::{AsyncReadExt, AsyncWriteExt},
    net::{UnixListener, UnixStream},
    process::Command,
    sync::watch,
    task::JoinHandle,
    time::{sleep, timeout},
};

struct Vehicle {
    root: PathBuf,
    hub: RoadHub,
    stop: watch::Sender<bool>,
    run: JoinHandle<io::Result<()>>,
}

impl Vehicle {
    fn new(encoder: Option<&str>) -> Self {
        Self::with(Camera::Road, encoder)
    }

    fn with(camera: Camera, encoder: Option<&str>) -> Self {
        let id = getrandom::u64().unwrap();
        let root = std::env::temp_dir().join(format!("carrot-road-{id:016x}"));
        fs::create_dir_all(root.join("params/d")).unwrap();
        fs::write(root.join("params/.lock"), "").unwrap();
        let listener = UnixListener::bind(root.join("road.sock")).unwrap();
        if camera == Camera::Cabin {
            // As an earlier web left it when it was killed.
            fs::write(root.join("params/d/IsDriverViewEnabled"), "1").unwrap();
        }
        let params = Params::open(&root.join("params"), "d").unwrap();
        let (stop, signal) = watch::channel(false);
        let command = encoder.map(|script| {
            let mut command = Command::new("/bin/sh");
            command.args(["-c", script]).current_dir(&root);
            command
        });
        let (hub, run) = RoadHub::run(camera, listener, params, command, signal);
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

    fn encoding(&self) -> bool {
        fs::read_to_string(self.root.join("params/d/CarrotVisionActive")).is_ok_and(|v| v == "1")
    }

    fn driver_view(&self) -> bool {
        fs::read_to_string(self.root.join("params/d/IsDriverViewEnabled")).is_ok_and(|v| v == "1")
    }

    async fn collector(&self) -> UnixStream {
        UnixStream::connect(self.root.join("road.sock"))
            .await
            .unwrap()
    }

    async fn finish(self) {
        self.stop.send_replace(true);
        timeout(Duration::from_secs(2), self.run)
            .await
            .unwrap()
            .unwrap()
            .unwrap();
        fs::remove_dir_all(self.root).unwrap();
    }
}

async fn picture(stream: &mut UnixStream, frame: u32, key: bool) {
    let header = RoadHeader {
        small: false,
        key,
        width: 64,
        height: 48,
        frame,
        count: frame,
    };
    let (config, data) = if key { (CONFIG, IDR) } else { (&[][..], DELTA) };
    let metadata = [&header.to_bytes(), config].concat();
    let sizes = [metadata.len() as u32, data.len() as u32].map(u32::to_be_bytes);
    let bytes = [&sizes.concat(), &metadata, data].concat();
    stream.write_all(&bytes).await.unwrap();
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

fn kinds(viewer: &mut Viewer) -> Vec<u8> {
    std::iter::from_fn(|| viewer.next()).map(|m| m[0]).collect()
}

#[tokio::test]
async fn one_open_connection_follows_settings_ignition_and_a_new_collector() {
    let vehicle = Vehicle::new(None);
    let mut collector = vehicle.collector().await;
    until("the collector is noticed", || vehicle.hub.online()).await;
    let mut viewer = vehicle.hub.join().unwrap();
    let status = |expected| {
        let viewer = &viewer;
        move || viewer.status() == expected
    };
    until("disabled", status(RoadVideoStatus::Disabled)).await;
    vehicle.set("CarrotVisionEnabled", "1");
    until("offroad", status(RoadVideoStatus::Offroad)).await;
    assert!(!vehicle.encoding());
    vehicle.set("IsOnroad", "1");
    until("starting", status(RoadVideoStatus::Starting)).await;
    until("the encoder is asked", || vehicle.encoding()).await;
    assert_eq!(collector.read_u8().await.unwrap(), 1);
    picture(&mut collector, 100, true).await;
    picture(&mut collector, 101, false).await;
    timeout(Duration::from_secs(1), viewer.changed())
        .await
        .unwrap();
    until("live", || viewer.status() == RoadVideoStatus::Live).await;
    sleep(Duration::from_millis(50)).await;
    assert_eq!(kinds(&mut viewer), [1, 2, 3]);

    // A second browser changes nothing for the first and starts at once.
    let mut second = vehicle.hub.join().unwrap();
    assert_eq!(kinds(&mut second), [1, 2, 3]);
    drop(second);

    // A replaced collector is asked again, and the same viewer continues.
    drop(collector);
    let mut collector = vehicle.collector().await;
    assert_eq!(collector.read_u8().await.unwrap(), 1);
    picture(&mut collector, 102, false).await;
    picture(&mut collector, 110, true).await;
    sleep(Duration::from_millis(50)).await;
    assert_eq!(kinds(&mut viewer), [2]);

    // Without pictures the small stream is requested as well.
    let small = timeout(SILENCE + Duration::from_secs(1), collector.read_u8());
    assert_eq!(small.await.unwrap().unwrap(), 2);

    vehicle.set("IsOnroad", "0");
    until("ignition off", || {
        viewer.status() == RoadVideoStatus::Offroad
    })
    .await;
    assert_eq!(collector.read_u8().await.unwrap(), 0);
    until("the encoder is idle", || !vehicle.encoding()).await;
    drop(viewer);
    vehicle.finish().await;
}

#[tokio::test]
async fn the_encoder_starts_with_a_viewer_returns_after_a_crash_and_ends_with_the_drive() {
    // Crashes once. Afterwards it stays until it is asked to stop.
    let script = "echo start >> log; test -e again || { touch again; exit 3; }; \
                  trap 'echo stop >> log; exit' TERM; while :; do sleep 0.05; done";
    let vehicle = Vehicle::new(Some(script));
    let log = {
        let path = vehicle.root.join("log");
        move || fs::read_to_string(&path).unwrap_or_default()
    };
    vehicle.drive();
    sleep(Duration::from_millis(200)).await;
    assert_eq!(log(), "", "nobody watches yet");
    let viewer = vehicle.hub.join().unwrap();
    until("restarted", || log() == "start\nstart\n").await;
    vehicle.set("IsOnroad", "0");
    until("stopped", || log() == "start\nstart\nstop\n").await;
    vehicle.set("IsOnroad", "1");
    until("next drive", || log().ends_with("stop\nstart\n")).await;
    sleep(Duration::from_millis(100)).await;
    // The web never leaves an encoder or its request behind.
    drop(viewer);
    let root = vehicle.root.clone();
    vehicle.stop.send_replace(true);
    until("the web stops it", || log().ends_with("start\nstop\n")).await;
    until("the request is withdrawn", || !vehicle.encoding()).await;
    assert!(root.exists());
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
    let vehicle = Vehicle::with(Camera::Cabin, None);
    until("a leftover is cleared", || !vehicle.driver_view()).await;
    // The device's own screen may ask, and nobody watches here.
    vehicle.set("IsDriverViewEnabled", "1");
    let mut wanted = vehicle.hub.wanted();
    assert!(!*wanted.borrow_and_update());
    sleep(Duration::from_millis(100)).await;
    assert!(vehicle.driver_view());

    let mut viewer = vehicle.hub.join().unwrap();
    until("starting", || {
        viewer.status() == RoadVideoStatus::Starting && *wanted.borrow()
    })
    .await;
    assert!(vehicle.driver_view());
    let mut collector = vehicle.collector().await;
    assert_eq!(collector.read_u8().await.unwrap(), 1);
    picture(&mut collector, 100, true).await;
    until("live", || viewer.status() == RoadVideoStatus::Live).await;
    assert_eq!(kinds(&mut viewer), [1, 2]);

    // The collector sees the ignition while the driving software still waits.
    collector.write_all(&[0; 8]).await.unwrap();
    until("ignition", || viewer.status() == RoadVideoStatus::Onroad).await;
    assert!(!vehicle.driver_view());
    until("the reader ends", || !*wanted.borrow()).await;
    vehicle.set("IsOnroad", "1");
    drop(viewer);
    let viewer = vehicle.hub.join().unwrap();
    sleep(Duration::from_millis(1200)).await;
    assert!(viewer.status() == RoadVideoStatus::Onroad && !vehicle.driver_view());
    drop(viewer);

    // A phone that vanishes ends it as well, and so does a web that stops.
    vehicle.set("IsOnroad", "0");
    sleep(super::run::LINGER + Duration::from_millis(1500)).await;
    let viewer = vehicle.hub.join().unwrap();
    until("asked again", || vehicle.driver_view()).await;
    drop(viewer);
    until("nobody watches", || !vehicle.driver_view()).await;
    let _viewer = vehicle.hub.join().unwrap();
    until("asked once more", || vehicle.driver_view()).await;
    vehicle.stop.send_replace(true);
    until("the web stops", || !vehicle.driver_view()).await;
    vehicle.finish().await;
}
