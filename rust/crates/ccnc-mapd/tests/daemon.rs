use std::{
    fs,
    path::PathBuf,
    process::{Child, Command, Stdio},
    time::{Duration, Instant},
};

use ccnc_map::{activation::SERVICE, cmap};
use openpilot_cereal::{car_capnp::car_state, log_capnp::event};
use openpilot_messaging::services;
use openpilot_msgq::{Publisher, Subscriber};

struct Daemon {
    child: Child,
    queues: PathBuf,
}

impl Drop for Daemon {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
        let _ = fs::remove_dir_all(&self.queues);
    }
}

fn now_ns() -> u64 {
    let t = rustix::time::clock_gettime(rustix::time::ClockId::Monotonic);
    t.tv_sec as u64 * 1_000_000_000 + t.tv_nsec as u64
}

fn capacity(name: &str) -> usize {
    services::lookup(name).unwrap().queue_size
}

fn event(stamp: u64, fill: impl FnOnce(event::Builder<'_>)) -> Vec<u8> {
    let mut message = capnp::message::Builder::new_default();
    let mut event = message.init_root::<event::Builder>();
    event.set_log_mono_time(stamp);
    fill(event);
    capnp::serialize::write_message_to_words(&message)
}

#[test]
fn ccnc_map_daemon_consumes_cereal_and_invalidates_a_stale_snapshot() {
    let prefix = format!("rust-probe-ccnc-map-{}-{}", std::process::id(), now_ns());
    std::env::set_var("OPENPILOT_PREFIX", &prefix);
    let queues = PathBuf::from("/dev/shm").join(format!("msgq_{prefix}"));
    fs::create_dir(&queues).unwrap();
    let mut car = Publisher::with_capacity("carState", capacity("carState")).unwrap();
    let mut model = Publisher::with_capacity("modelV2", capacity("modelV2")).unwrap();
    let mut tracks = Publisher::with_capacity("liveTracks", capacity("liveTracks")).unwrap();
    let mut pose = Publisher::with_capacity("livePose", capacity("livePose")).unwrap();
    let mut radar = Publisher::with_capacity("radarState", capacity("radarState")).unwrap();
    let mut map = Subscriber::with_capacity(SERVICE, true, capacity(SERVICE)).unwrap();

    let mut daemon = Daemon {
        child: Command::new(env!("CARGO_BIN_EXE_openpilot-ccnc-mapd"))
            .stdin(Stdio::null())
            .spawn()
            .unwrap(),
        queues,
    };

    let deadline = Instant::now() + Duration::from_secs(3);
    let first = loop {
        // The radar motion proof is accumulated at the real 20 Hz cadence.
        std::thread::sleep(Duration::from_millis(45));
        assert!(Instant::now() < deadline, "no valid display snapshot");
        assert!(
            daemon.child.try_wait().unwrap().is_none(),
            "map daemon exited"
        );
        let stamp = now_ns();
        car.send(&event(stamp, |event| {
            let mut car = event.init_car_state();
            car.set_v_ego(10.);
            car.set_can_valid(true);
            car.set_left_blindspot(true);
            car.set_gear_shifter(car_state::GearShifter::Drive);
        }))
        .unwrap();
        model
            .send(&event(stamp + 1, |event| {
                let mut model = event.init_model_v2();
                let mut probs = model.reborrow().init_lane_line_probs(4);
                for i in 0..4 {
                    probs.set(i, 1.);
                }
                let mut lines = model.init_lane_lines(4);
                for (i, y) in [-5.25, -1.75, 1.75, 5.25].into_iter().enumerate() {
                    let mut line = lines.reborrow().get(i as u32);
                    let xs = [0., 5., 10., 20., 40., 80.];
                    let mut line_x = line.reborrow().init_x(6);
                    for (j, x) in xs.into_iter().enumerate() {
                        line_x.set(j as u32, x);
                    }
                    let mut line_y = line.init_y(6);
                    for j in 0..6 {
                        line_y.set(j, y);
                    }
                }
            }))
            .unwrap();
        pose.send(&event(stamp + 2, |event| {
            let mut angular = event.init_live_pose().init_angular_velocity_device();
            angular.set_valid(true);
            angular.set_z(0.001);
        }))
        .unwrap();
        radar
            .send(&event(stamp + 3, |event| {
                let mut lead = event.init_radar_state().init_lead_one();
                lead.set_status(true);
                lead.set_d_rel(24.);
                lead.set_radar(true);
                lead.set_radar_track_id(42);
                lead.set_model_prob(0.99);
            }))
            .unwrap();
        tracks
            .send(&event(stamp + 4, |event| {
                let mut points = event.init_live_tracks().init_points(1);
                let mut point = points.reborrow().get(0);
                point.set_track_id(42);
                point.set_d_rel(24.);
                point.set_v_lead(10.);
                point.set_track_state(2);
                point.set_measured(true);
            }))
            .unwrap();
        if let Some(bytes) = map.receive(Duration::from_millis(50)).unwrap() {
            let mut slice = bytes.as_slice();
            let message =
                capnp::serialize::read_message_from_flat_slice(&mut slice, Default::default())
                    .unwrap();
            let event = message.get_root::<event::Reader<'_>>().unwrap();
            let event::Which::CcncMap(value) = event.which().unwrap() else {
                panic!("wrong topic")
            };
            let value = value.unwrap();
            assert_eq!(value.get_slots().unwrap().len(), 5);
            let decoded = cmap::decode(&bytes).unwrap();
            assert_eq!(event.get_valid(), decoded.valid);
            assert_eq!(value.get_generation(), decoded.generation);
            if decoded.valid && decoded.slots[0].is_some() {
                break decoded;
            }
        }
    };
    assert!(first.slots[1..3].iter().all(Option::is_none));
    assert!(first.slots[4].is_none());
    let bsd = first.slots[3].expect("left BSD-only animation");
    assert_eq!((bsd.vid, bsd.vision), (0, 0));
    assert!((-20. ..=-10.).contains(&bsd.distance));
    assert_ne!(first.status & cmap::STATUS_REAR_ANIMATED[0], 0);
    assert_eq!(first.status & cmap::STATUS_BSD_LEFT, cmap::STATUS_BSD_LEFT);
    let expired = loop {
        assert!(Instant::now() < deadline, "map did not expire");
        if let Some(bytes) = map.receive(Duration::from_millis(50)).unwrap() {
            let value = cmap::decode(&bytes).unwrap();
            if !value.valid {
                break value;
            }
        }
    };
    assert_eq!(expired.slots, [None; 5]);
    assert_eq!(expired.radar_log_mono_time, first.radar_log_mono_time);
    assert_ne!(expired.generation, first.generation);
}

#[test]
fn ccnc_vision_wire_matches_cereal_and_rejects_noo() {
    use ccnc_vision_msg::{Calibration, KindResult, Status, View, VisionBox, VisionOut};

    let xyxy = [11., 22., 33., 44.];
    let output = VisionOut {
        status: Status::Kinds,
        frame_id: 42,
        timestamp_sof: 5678,
        frame_mono_time: 1234,
        view: View::SideR,
        processing_ms: 1.25,
        night_corrected: true,
        calibration: Calibration {
            rpy_calib: [0.125, 0.25, 0.5],
            wide_from_device_euler: [0.625, 0.75, 0.875],
            height: 1.22,
        },
        boxes: vec![VisionBox {
            xyxy,
            confidence: 0.875,
            class_id: 7,
            cut: true,
        }],
        kinds: vec![KindResult {
            frame_mono_time: 1233,
            view: View::SideL,
            xyxy,
            kind: ccnc_vision_msg::KIND_TRUCK,
            prob: 0.75,
        }],
    };
    let bytes = ccnc_vision_msg::encode(&output, 9999);
    let mut slice = bytes.as_slice();
    let message =
        capnp::serialize::read_message_from_flat_slice(&mut slice, Default::default()).unwrap();
    let root = message.get_root::<event::Reader<'_>>().unwrap();
    let event::Which::CcncVision(Ok(vision)) = root.which().unwrap() else {
        panic!("wrong topic");
    };
    assert_eq!(root.get_log_mono_time(), 9999);
    assert_eq!(vision.get_frame_id(), output.frame_id);
    assert_eq!(vision.get_timestamp_sof(), output.timestamp_sof);
    assert_eq!(vision.get_frame_mono_time(), output.frame_mono_time);
    assert_eq!(vision.get_view(), output.view as u8);
    assert_eq!(vision.get_status(), output.status as u16);
    assert_eq!(vision.get_processing_ms(), output.processing_ms);
    assert!(vision.get_night_corrected());
    assert_eq!(vision.get_rpy_calib_yaw(), output.calibration.rpy_calib[2]);
    assert_eq!(
        vision.get_wide_from_device_yaw(),
        output.calibration.wide_from_device_euler[2]
    );
    assert_eq!(vision.get_height(), output.calibration.height);
    let boxes = vision.get_boxes().unwrap();
    assert_eq!(boxes.len(), 1);
    let boxed = boxes.get(0);
    assert_eq!(boxed.get_x1(), xyxy[0]);
    assert_eq!(boxed.get_y2(), xyxy[3]);
    assert_eq!(boxed.get_confidence(), output.boxes[0].confidence);
    assert_eq!(boxed.get_class_id(), output.boxes[0].class_id);
    assert!(boxed.get_cut());
    let kinds = vision.get_kinds().unwrap();
    assert_eq!(kinds.len(), 1);
    let kind = kinds.get(0);
    assert_eq!(kind.get_frame_mono_time(), output.kinds[0].frame_mono_time);
    assert_eq!(kind.get_view(), output.kinds[0].view as u8);
    assert_eq!(kind.get_kind(), output.kinds[0].kind);
    assert_eq!(kind.get_prob(), output.kinds[0].prob);

    let noo = event(10000, |event| {
        event.init_noo_aux().init_raw(17);
    });
    assert!(ccnc_vision_msg::decode(&noo).is_none());
    let noo = event(10000, |event| {
        event.init_noo_input().init_vector(47);
    });
    assert!(cmap::decode(&noo).is_none());
}
