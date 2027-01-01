//! An MQB car from its first frame through engage, steering and cancel. The
//! expected values are what carrot-wip af620d102's `CarInterface` gives for the
//! same bytes (its `test_volkswagen.py` checks the first speed update only).
use super::{parameters, ParamsInput, Setup, Volkswagen};
use crate::core::{ApplyInput, Message};
use openpilot_can::{Frame, Packet};
use openpilot_cereal::car_capnp::{
    car_control::{self, actuators::LongControlState},
    car_state::{self, button_event::Type as Button},
};
use openpilot_params::Params;
use std::path::Path;

fn frames(rows: &[(u32, u8, &str)]) -> Vec<Frame> {
    rows.iter()
        .map(|&(address, bus, hex)| Frame {
            address,
            bus,
            data: (0..hex.len() / 2)
                .map(|i| u8::from_str_radix(&hex[2 * i..2 * i + 2], 16).unwrap())
                .collect(),
        })
        .collect()
}

/// Wheels 36, 54, 72 and 90 km/h, EPS ready with -0.81 Nm, main switch on, belt closed.
const DRIVING: [(u32, u8, &str); 8] = [
    (0xb2, 0, "8025e02ec012201c"),
    (0x9f, 0, "2f01000003518000"),
    (0x120, 0, "3000000200000000"),
    (0x3dc, 0, "0000000000050000"),
    (0x12b, 0, "9911010000000000"), // SET held
    (0x30c, 0, "63110e0040000000"),
    (0x520, 0, "0000000000030000"),
    (0x397, 2, "0000000000e10000"),
];
const RELEASED: [(u32, u8, &str); 3] = [
    (0x12b, 0, "c912000000000000"), // SET released
    (0x12b, 0, "c9"),               // cut short: Python's card would end here
    (0x3be, 0, "0000001000000000"), // brake pedal
];

/// Sent frames as `address/bus data`.
fn drive(alpha_long: bool) -> [Vec<String>; 3] {
    let temp = tempfile::tempdir().unwrap();
    let settings = Params::open(temp.path(), "d").unwrap();
    // Getriebe_11: automatic. HCA_01 on the camera bus: factory lane assist.
    let fingerprints = [(0, vec![(0xad, 8)]), (2, vec![(0x126, 8)])];
    let cp = parameters(ParamsInput {
        candidate: "VOLKSWAGEN_GOLF_MK7",
        fingerprints: &fingerprints,
        firmware: &[],
        alpha_long,
        settings: &settings,
    })
    .unwrap();
    let mut car = Volkswagen::new(Setup {
        params_bytes: &capnp::serialize::write_message_to_words(&cp),
        dbc_root: &Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../opendbc_repo/opendbc/dbc"),
        settings,
        fingerprints: &fingerprints,
        now_ns: 1_000_000_000,
    })
    .unwrap();
    [&[][..], &DRIVING, &RELEASED].map(|rows| {
        let step = [0, DRIVING.len(), RELEASED.len()]
            .iter()
            .position(|&n| n == rows.len())
            .unwrap();
        let now = 1_010_000_000 + 10_000_000 * step as u64;
        let packet = Packet {
            mono_time: now,
            frames: frames(rows),
        };
        let packets = if step == 0 { vec![] } else { vec![packet] };
        let message = car.update(&packets, now).unwrap();
        let cs = message.get_root_as_reader::<car_state::Reader>().unwrap();
        let cruise = cs.get_cruise_state().unwrap();
        let moving = step > 0;
        assert_eq!(cs.get_standstill(), !moving);
        assert_eq!(cs.get_v_ego_raw(), if moving { 17.5 } else { 0. });
        assert_eq!(cs.get_steering_torque(), if moving { -81. } else { 0. });
        assert_eq!(cs.get_steering_pressed(), moving);
        assert!(!cs.get_steer_fault_temporary());
        // No EPS frame yet reads as status 0, DISABLED.
        assert_eq!(cs.get_steer_fault_permanent(), !moving);
        assert_eq!(cs.get_seatbelt_unlatched(), !moving);
        assert_eq!(cs.get_brake_pressed(), step == 2);
        assert_eq!(cruise.get_available(), moving);
        assert_eq!(cruise.get_non_adaptive(), !moving, "no ACC time gap yet");
        let stock = moving && !alpha_long;
        assert_eq!(cruise.get_speed(), if stock { 20. } else { 0. });
        let buttons: Vec<_> = cs
            .get_button_events()
            .unwrap()
            .iter()
            .map(|b| (b.get_type().unwrap(), b.get_pressed()))
            .collect();
        let expected = [
            vec![],
            vec![(Button::SetCruise, true)],
            vec![(Button::SetCruise, false)],
        ];
        assert_eq!(buttons, expected[step]);
        assert_eq!(
            cs.get_button_enable(),
            alpha_long && step == 2,
            "on the release"
        );

        let mut control = Message::new_default();
        let mut cc = control.init_root::<car_control::Builder>();
        cc.set_enabled(moving);
        cc.set_lat_active(moving);
        cc.set_long_active(moving);
        cc.reborrow().init_cruise_control().set_cancel(step == 2);
        let mut hud = cc.reborrow().init_hud_control();
        if moving {
            hud.set_set_speed(20.);
            hud.set_lead_distance_bars(2);
            let mut actuators = cc.init_actuators();
            actuators.set_torque(0.5);
            actuators.set_accel(0.5);
            actuators.set_long_control_state(LongControlState::Pid);
        }
        car.apply(ApplyInput {
            control: control.get_root_as_reader().unwrap(),
            now_ns: now,
            subscribers: None,
            initialized: true,
            lateral_ready: true,
            impact_reboot: false,
            vision: None,
            monotonic_ns: now,
            model: None,
            radar: None,
        })
        .unwrap()
        .can
        .iter()
        .map(|f| {
            let data: String = f.data.iter().map(|b| format!("{b:02x}")).collect();
            format!("{:x}/{} {data}", f.address, f.bus)
        })
        .collect()
    })
}

#[test]
fn a_golf_with_its_own_acc_steers_and_cancels() {
    let sent = drive(false);
    assert_eq!(
        sent[0],
        [
            "126/0 e030000003fe0700",
            "9f/2 6a00000000000000",
            "397/0 00000000507d0000",
        ]
    );
    assert!(sent[1].is_empty());
    assert_eq!(
        sent[2],
        [
            "126/0 8731044005fe0700",
            "9f/2 2f01000003518000",
            "12b/0 fa33000000000000",
        ]
    );
}

#[test]
fn a_golf_with_openpilot_longitudinal_starts_on_the_set_release() {
    let sent = drive(true);
    assert_eq!(
        sent[0],
        [
            "126/0 e030000003fe0700",
            "9f/2 6a00000000000000",
            "122/0 780008fe1f000000",
            "12e/0 ace07f00fe00c0ff",
            "397/0 00000000507d0000",
            "30c/0 3400000040300000",
        ]
    );
    assert!(sent[1].is_empty());
    assert_eq!(
        sent[2],
        [
            "126/0 8731044005fe0700",
            "9f/2 2f01000003518000",
            "122/0 720148081e505030",
            "12e/0 a2e17f08fe0000c1",
        ]
    );
}
