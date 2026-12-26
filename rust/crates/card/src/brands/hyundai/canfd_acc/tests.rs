//! Ported from carrot-wip `opendbc/car/hyundai/tests/test_stopping.py`
//! (`test_stop_trial_preserves_real_lead...`, `test_receding_lead_stop_state...`).
use super::*;
use std::path::Path;

fn writer() -> CanWriter {
    CanWriter::new(
        &Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc"),
    )
    .unwrap()
}
/// A stock camera SCC frame with every signal at zero.
fn stock(writer: &CanWriter) -> Values {
    let message = writer.packer.dbc.message("SCC_CONTROL").unwrap();
    message
        .signals
        .iter()
        .map(|signal| (std::sync::Arc::<str>::from(signal.name.as_str()), 0.))
        .collect()
}
/// Stopped in drive, cruise available, nothing pressed.
fn state(original: &Values) -> SccState<'_> {
    SccState {
        original: Some(original),
        wheels: [0.; 4],
        v_ego: 0.,
        v_ego_raw: 0.,
        a_ego: 0.,
        brake: false,
        gas: false,
        brake_hold: false,
        parking_brake: false,
        can_valid: true,
        can_timeout: false,
        drive: true,
        available: true,
        standstill: false,
        paddle: 0,
        soft_hold: false,
        scc_hold: false,
    }
}
/// A stop request with a real lead 5.1 m ahead moving at `v_rel`.
fn input(v_rel: f64) -> AccInput {
    AccInput {
        bus: 0,
        enabled: true,
        accel_last: 0.,
        value_last: 0.,
        accel: -0.5,
        stopping: true,
        gas_override: false,
        set_speed: 30.,
        gap: 2.,
        jerk_u: 1.,
        jerk_l: 1.,
        carrot_cruise: 0,
        carrot_accel: 0.,
        lead: [5.1, -0.1, v_rel, if v_rel > 0.3 { 1. } else { 2. }],
        signal_stop_object: false,
        has_lead: true,
        engaging: false,
        pedal_request: None,
        drag: None,
    }
}
fn signal(writer: &CanWriter, frame: &Frame, name: &str) -> f64 {
    let message = writer.packer.dbc.message("SCC_CONTROL").unwrap();
    let signal = message.signals.iter().find(|s| s.name == name).unwrap();
    signal.physical(&signal.raw(&frame.data).unwrap()).unwrap()
}
fn send(
    writer: &mut CanWriter,
    state: &SccState<'_>,
    controller: Option<&mut CanfdStopping>,
    input: &AccInput,
) -> Frame {
    camera_acc(writer, state, controller, input)
        .unwrap()
        .0
        .unwrap()
}

#[test]
fn final_stop_promotes_a_real_lead_and_release_restores_its_own_state() {
    for v_rel in [-0.4, 0., 0.3, 0.31, 0.6] {
        let mut writer = writer();
        let original = stock(&writer);
        let state = state(&original);
        let mut controller = CanfdStopping::default();
        let frame = send(&mut writer, &state, Some(&mut controller), &input(v_rel));
        assert_eq!(signal(&writer, &frame, "StopReq"), 1., "{v_rel}");
        assert_eq!(signal(&writer, &frame, "HUD_LEAD_INFO"), 2., "{v_rel}");
        assert!((signal(&writer, &frame, "ACC_ObjDist") - 5.1).abs() < 0.051);
        assert!((signal(&writer, &frame, "ACC_ObjRelSpd") - v_rel).abs() <= 0.051);
        let released = AccInput {
            stopping: false,
            ..input(v_rel)
        };
        let frame = send(&mut writer, &state, Some(&mut controller), &released);
        assert_eq!(signal(&writer, &frame, "StopReq"), 0., "{v_rel}");
        assert_eq!(
            signal(&writer, &frame, "HUD_LEAD_INFO"),
            if v_rel > 0.3 { 1. } else { 2. },
            "{v_rel}"
        );
    }
}

#[test]
fn receding_lead_stop_state_follows_final_admission() {
    for scenario in [
        "approach",
        "disabled",
        "override",
        "brake",
        "gas",
        "can_invalid",
        "reverse",
        "legacy",
        "soft_hold",
    ] {
        let mut writer = writer();
        let original = stock(&writer);
        let mut state = state(&original);
        let mut input = input(0.6);
        let mut controller = Some(CanfdStopping::default());
        match scenario {
            "approach" => {
                state.v_ego = 1.;
                state.v_ego_raw = 1.;
                state.wheels = [1.; 4];
            }
            "disabled" => input.enabled = false,
            "override" => input.gas_override = true,
            "brake" => state.brake = true,
            "gas" => state.gas = true,
            "can_invalid" => state.can_valid = false,
            "reverse" => state.drive = false,
            "legacy" => controller = None,
            _ => {
                state.soft_hold = true;
                input.enabled = false;
                input.stopping = false;
            }
        }
        let frame = send(&mut writer, &state, controller.as_mut(), &input);
        assert_eq!(
            signal(&writer, &frame, "HUD_LEAD_INFO"),
            if scenario == "soft_hold" { 2. } else { 1. },
            "{scenario}"
        );
        assert!((signal(&writer, &frame, "ACC_ObjDist") - 5.1).abs() < 0.051);
        assert!((signal(&writer, &frame, "ACC_ObjRelSpd") - 0.6).abs() <= 0.051);
    }
}

/// Moving at `kph`, slowing at `a_ego`.
fn moving(original: &Values, kph: f64, a_ego: f64) -> SccState<'_> {
    SccState {
        v_ego: kph / 3.6,
        v_ego_raw: kph / 3.6,
        wheels: [kph / 3.6; 4],
        a_ego,
        ..state(original)
    }
}
/// What the controller does with `value_last` and `scc_released`, packet by packet.
fn drive(packets: &[(SccState<'_>, AccInput)]) -> Vec<f64> {
    let mut writer = writer();
    let mut stopping = CanfdStopping::default();
    let (mut value_last, mut engaging) = (0., true);
    packets
        .iter()
        .map(|(state, input)| {
            let input = AccInput {
                value_last,
                engaging,
                ..*input
            };
            let (frame, value) =
                camera_acc(&mut writer, state, Some(&mut stopping), &input).unwrap();
            (value_last, engaging) = (value, released(state, &input));
            let sent = signal(&writer, &frame.unwrap(), "aReqValue");
            assert!((sent - value).abs() < 0.0051);
            value
        })
        .collect()
}
fn close(values: &[f64], expected: &[f64]) {
    assert_eq!(values.len(), expected.len());
    for (value, expected) in values.iter().zip(expected) {
        assert!((value - expected).abs() < 1e-9, "{values:?}");
    }
}

#[test]
fn engaging_goes_on_from_the_braking_that_is_there() {
    let original = stock(&writer());
    let go = |accel| AccInput {
        accel,
        stopping: false,
        ..input(0.)
    };
    let off = AccInput {
        enabled: false,
        ..go(0.)
    };
    let over = AccInput {
        gas_override: true,
        ..go(0.)
    };
    let at = |a_ego| moving(&original, 35., a_ego);
    // Route 54 2:56, and the jerk limit from there on (jerk_l 1.0: 0.02 a packet).
    close(
        &drive(&[
            (at(-1.73), off),
            (at(-1.73), go(-1.46)),
            (at(-1.7), go(-1.55)),
        ]),
        &[0., -1.46, -1.48],
    );
    // Braking less than the request: from the measured value, jerk limited.
    close(
        &drive(&[(at(-0.8), over), (at(-0.8), go(-1.5)), (at(-0.8), go(-1.5))]),
        &[0., -0.82, -0.84],
    );
    // Speeding up, no braking asked for, or no measurement: from 0 as before.
    close(&drive(&[(at(1.), over), (at(1.), go(-1.))]), &[0., -0.02]);
    close(&drive(&[(at(-1.), off), (at(-1.), go(0.5))]), &[0., 0.02]);
    close(
        &drive(&[(at(-1.), off), (at(f64::NAN), go(-1.))]),
        &[0., 0.],
    );
    // Only the edge: a packet in between keeps the plain jerk limit.
    close(
        &drive(&[(at(0.), off), (at(0.), go(0.)), (at(-2.), go(-1.))]),
        &[0., 0., -0.02],
    );
}

#[test]
fn a_released_packet_sends_zero_and_the_next_one_is_an_engagement() {
    let original = stock(&writer());
    let go = AccInput {
        accel: -1.,
        stopping: false,
        ..input(0.)
    };
    let changes: [fn(&mut SccState<'_>, &mut AccInput); 7] = [
        |_, i| i.enabled = false,
        |_, i| i.gas_override = true,
        |s, _| s.gas = true,
        |s, _| s.brake = true,
        |s, _| s.paddle = 1,
        |s, _| s.available = false,
        |s, _| s.brake_hold = true,
    ];
    for (index, change) in changes.into_iter().enumerate() {
        let (mut state, mut input) = (moving(&original, 50., -3.), go);
        change(&mut state, &mut input);
        assert!(released(&state, &input), "{index}");
        let next = || (moving(&original, 50., -3.), go);
        close(&drive(&[next(), (state, input), next()]), &[-1., 0., -1.]);
    }
    assert!(!released(&moving(&original, 50., -3.), &go));
}

#[test]
fn an_engagement_into_a_stop_request_keeps_the_braking_too() {
    let original = stock(&writer());
    let stop = AccInput {
        accel: -1.2,
        ..input(0.)
    };
    let off = AccInput {
        enabled: false,
        ..stop
    };
    let at = || moving(&original, 10., -1.5);
    close(&drive(&[(at(), off), (at(), stop)]), &[0., -1.2]);
    // Standing still the stop sequence sends 0, whatever aEgo says.
    let still = || SccState {
        a_ego: -0.4,
        ..state(&original)
    };
    close(&drive(&[(still(), off), (still(), stop)]), &[0., 0.]);
}

/// VirtualShiftTest: the last gate before a request against the pressed pedal.
#[test]
fn a_pedal_request_needs_the_foot_on_the_gas_and_off_the_brake() {
    for (scenario, mode) in [
        ("on the gas", 1.),
        ("lifted", 2.),
        ("brake", 2.),
        ("reverse", 2.),
        ("can_invalid", 2.),
        ("can_timeout", 2.),
        ("not a number", 2.),
        ("paddle gap", 0.),
        ("disabled", 0.),
        ("brake hold", 0.),
    ] {
        for accel in [0.8, -1.5] {
            let mut writer = writer();
            let original = stock(&writer);
            let mut state = state(&original);
            state.gas = true;
            let mut input = AccInput {
                gas_override: true,
                stopping: false,
                pedal_request: Some(accel),
                ..input(0.6)
            };
            match scenario {
                "lifted" => state.gas = false,
                "brake" => state.brake = true,
                "reverse" => state.drive = false,
                "can_invalid" => state.can_valid = false,
                "can_timeout" => state.can_timeout = true,
                "not a number" => input.pedal_request = Some(f64::NAN),
                "paddle gap" => state.paddle = 1,
                "disabled" => input.enabled = false,
                "brake hold" => state.brake_hold = true,
                _ => {}
            }
            let mut controller = CanfdStopping::default();
            let frame = send(&mut writer, &state, Some(&mut controller), &input);
            assert_eq!(signal(&writer, &frame, "ACCMode"), mode, "{scenario}");
            let expected = if mode == 1. { accel } else { 0. };
            for name in ["aReqRaw", "aReqValue"] {
                let sent = signal(&writer, &frame, name);
                assert!((sent - expected).abs() < 0.006, "{scenario} {name} {sent}");
            }
            assert_eq!(signal(&writer, &frame, "StopReq"), 0.);
        }
    }
}

/// Feel 1 and 2 of the virtual gears: a shift down while openpilot brakes.
#[test]
fn a_drag_never_asks_for_less_braking_than_there_would_be_without_it() {
    for accel in [0.3, -0.5, -1.7, -2.5, -3., -3.4, -4.] {
        // The jerk limit is still on its way, or in the engine mode there is none.
        for (value_last, carrot_cruise) in [(0., 0), (-2., 0), (-4., 0), (accel, 2)] {
            let frames = [None, Some(1.2), Some(0.)].map(|drag| {
                let mut writer = writer();
                let original = stock(&writer);
                let state = moving(&original, 60., accel);
                let input = AccInput {
                    accel,
                    value_last,
                    carrot_cruise,
                    carrot_accel: accel,
                    stopping: false,
                    drag,
                    ..input(-3.)
                };
                let mut stopping = CanfdStopping::default();
                let frame = send(&mut writer, &state, Some(&mut stopping), &input);
                ["aReqRaw", "aReqValue"].map(|name| signal(&writer, &frame, name))
            });
            let [without, with, back] = frames;
            for (without, with) in without.into_iter().zip(with) {
                let least = (without - 1.2).max(-3.).min(without);
                assert!(
                    (with - least).abs() < 0.011,
                    "{accel} {value_last}: {frames:?}"
                );
                assert!(with <= without && with > -4.001);
            }
            assert_eq!(without, back);
        }
    }
}
