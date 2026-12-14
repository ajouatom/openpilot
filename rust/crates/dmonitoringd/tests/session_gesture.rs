//! Daemon scenarios of joongyu01/carrot-wip-dev `monitoring/test_dm2d.py`.
use openpilot_cereal::{car_capnp::car_state::button_event, log_capnp::event};
use openpilot_dmonitoringd::controller::{Controller, TOPICS};
use openpilot_messaging::state::{Options, State};
use openpilot_params::Params;

const SESSION: &str = "DriverMonitoringSessionDisabled";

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
