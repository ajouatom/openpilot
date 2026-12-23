//! Daemon scenarios of joongyu01/carrot-wip-dev `monitoring/test_dm2d.py`.
use openpilot_cereal::{car_capnp::car_state::button_event, log_capnp::event};
use openpilot_dmonitoringd::controller::{Controller, TOPICS};
use openpilot_messaging::state::{Options, State};
use openpilot_params::Params;

const SESSION: &str = "DriverMonitoringSessionDisabled";

/// A carState with this gear of the engine mode, 0 = off.
fn geared(stamp: u64, gear: u8) -> Vec<u8> {
    let mut message = capnp::message::Builder::new_default();
    let mut root = message.init_root::<event::Builder>();
    root.set_valid(true);
    root.set_log_mono_time(stamp);
    let mut car = root.init_car_state();
    car.set_can_valid(true);
    car.set_virtual_gear(gear);
    capnp::serialize::write_message_to_words(&message)
}

fn cancel(stamp: u64, pressed: bool) -> Vec<u8> {
    let mut message = capnp::message::Builder::new_default();
    let mut root = message.init_root::<event::Builder>();
    root.set_valid(true);
    root.set_log_mono_time(stamp);
    let mut car = root.init_car_state();
    car.set_can_valid(true);
    let mut button = car.init_button_events(1).get(0);
    button.set_type(button_event::Type::Cancel);
    button.set_pressed(pressed);
    capnp::serialize::write_message_to_words(&message)
}

fn disabled(bytes: &[u8]) -> bool {
    let message = capnp::serialize::read_message(
        std::io::Cursor::new(bytes),
        capnp::message::ReaderOptions::new(),
    )
    .unwrap();
    let root = message.get_root::<event::Reader>().unwrap();
    let event::DriverMonitoringState(state) = root.which().unwrap() else {
        panic!("expected driverMonitoringState");
    };
    state.unwrap().get_dm2_disabled()
}

/// Twenty 20 Hz frames. The wheel CANCEL is pressed on frames 0, 2, 4 and
/// again on 6, 8, 10, and released on the frames between. Returns
/// `dm2Disabled` of every published packet and the session marker after the
/// third and the sixth press.
fn six_presses(params: &Params) -> (Vec<bool>, [Option<Vec<u8>>; 2]) {
    let state = State::new(TOPICS, Options::default()).unwrap();
    let mut controller = Controller::new(params).unwrap();
    let mut marker = [None, None];
    let packets = (0..20u64)
        .map(|frame| {
            let stamp = 100_000_000_000 + 50_000_000 * frame;
            let now = stamp as f64 / 1e9;
            controller.refresh(params).unwrap();
            if frame < 12 {
                controller
                    .car_packet(&cancel(stamp, frame % 2 == 0), now, params)
                    .unwrap();
            }
            if frame == 4 || frame == 10 {
                marker[usize::from(frame == 10)] = params.get(SESSION).unwrap();
            }
            disabled(&controller.prepare_at(&state, now).unwrap().unwrap().bytes)
        })
        .collect();
    (packets, marker)
}

/// `test_three_more_cancel_presses_reenable_a_session_disabled_monitor`
/// (owner 12-13): three presses turn DM off for the drive, three more turn
/// it back on; the setting stays untouched.
#[test]
fn three_more_cancel_presses_reenable_a_session_disabled_monitor() {
    let root = tempfile::tempdir().unwrap();
    let params = Params::open(root.path(), "d").unwrap();
    params.put_bool("DriverMonitoringEnabled", true).unwrap();
    let (packets, marker) = six_presses(&params);
    assert_eq!(marker, [Some(b"1".to_vec()), Some(b"0".to_vec())]);
    assert!(params.get_bool("DriverMonitoringEnabled").unwrap());
    // On until the third press, off from that frame, and on again on the
    // frame after the sixth press.
    let expected: Vec<bool> = (0..20).map(|frame| (4..=10).contains(&frame)).collect();
    assert_eq!(packets, expected);
}

/// A DM turned off in the settings is not touched by the gesture.
#[test]
fn the_gesture_never_turns_on_a_monitor_that_is_off_in_the_settings() {
    let root = tempfile::tempdir().unwrap();
    let params = Params::open(root.path(), "d").unwrap();
    params.put_bool("DriverMonitoringEnabled", false).unwrap();
    let (packets, marker) = six_presses(&params);
    assert_eq!(marker, [None, None]);
    assert_eq!(packets, [true; 20]);
    assert!(!params.get_bool("DriverMonitoringEnabled").unwrap());
}

/// Owner 12-23: no monitoring in the engine mode. It is on again on the frame after
/// the mode ends, or once the car has been silent for 0.25 s, and no setting changes.
#[test]
fn the_engine_mode_switches_the_monitor_off_only_while_it_runs() {
    let root = tempfile::tempdir().unwrap();
    let params = Params::open(root.path(), "d").unwrap();
    params.put_bool("DriverMonitoringEnabled", true).unwrap();
    let state = State::new(TOPICS, Options::default()).unwrap();
    // Per 50 ms frame: the gear that carState shows, or no carState at all.
    let run = |gears: &[Option<u8>]| -> Vec<bool> {
        let mut controller = Controller::new(&params).unwrap();
        (0u64..)
            .zip(gears)
            .map(|(frame, gear)| {
                let stamp = 100_000_000_000 + 50_000_000 * frame;
                let now = stamp as f64 / 1e9;
                controller.refresh(&params).unwrap();
                if let Some(gear) = gear {
                    controller
                        .car_packet(&geared(stamp, *gear), now, &params)
                        .unwrap();
                }
                disabled(&controller.prepare_at(&state, now).unwrap().unwrap().bytes)
            })
            .collect()
    };
    let (off, on) = (Some(0), Some(3));
    assert_eq!(
        run(&[off, on, on, on, off, off]),
        [false, false, true, true, true, false]
    );
    assert_eq!(
        run(&[on, on, None, None, None, None, None, None, None]),
        [false, true, true, true, true, true, true, false, false]
    );
    assert!(params.get_bool("DriverMonitoringEnabled").unwrap());
    assert_eq!(params.get(SESSION).unwrap(), None);
    // It never turns on a monitor that is off in the settings.
    params.put_bool("DriverMonitoringEnabled", false).unwrap();
    assert_eq!(run(&[off, on, on, off, off, off]), [true; 6]);
}

#[test]
fn hyundai_window_uses_physical_edges_even_when_openpilot_requests_cancel() {
    for (brand, openpilot_long, interval_ms, trigger) in [
        ("hyundai", true, 100, true),
        ("hyundai", true, 125, true),
        ("hyundai", true, 200, false),
        ("hyundai", false, 100, false),
        ("toyota", false, 200, true),
    ] {
        let root = tempfile::tempdir().unwrap();
        let params = Params::open(root.path(), "d").unwrap();
        params.put_bool("DriverMonitoringEnabled", true).unwrap();
        let mut dm = Controller::new(&params).unwrap();
        let mut cp = capnp::message::Builder::new_default();
        let mut car = cp.init_root::<openpilot_cereal::car_capnp::car_params::Builder>();
        car.set_brand(brand);
        car.set_openpilot_longitudinal_control(openpilot_long);
        dm.configure_cancel_filter(car.reborrow_as_reader())
            .unwrap();
        for frame in 0..6 {
            let stamp: u64 = 100_000_000_000 + frame * interval_ms * 1_000_000;
            let now = stamp as f64 / 1e9;
            if brand == "hyundai" {
                let mut message = capnp::message::Builder::new_default();
                let mut root = message.init_root::<event::Builder>();
                root.set_log_mono_time(stamp);
                root.set_valid(true);
                root.init_car_control()
                    .init_cruise_control()
                    .set_cancel(true);
                dm.control_packet(&capnp::serialize::write_message_to_words(&message), now)
                    .unwrap();
            }
            dm.car_packet(&cancel(stamp, frame % 2 == 0), now, &params)
                .unwrap();
        }
        assert_eq!(
            params.get_bool(SESSION).unwrap(),
            trigger,
            "{brand} {openpilot_long} {interval_ms}"
        );
    }
}
