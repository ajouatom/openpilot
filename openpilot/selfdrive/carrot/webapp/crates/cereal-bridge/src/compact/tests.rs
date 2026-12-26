//! `integration-tests/feeds.py` compares every service with the Python encoder.
use super::*;
use crate::{FEEDS, Feed, Picture};
use capnp::{message::Builder, serialize::write_message_to_words};

fn event(fill: impl FnOnce(event::Builder)) -> Vec<u8> {
    let mut message = Builder::new_default();
    fill(message.init_root());
    write_message_to_words(&message)
}

fn feed(name: &str) -> &'static Feed {
    FEEDS.iter().find(|feed| feed.name == name).unwrap()
}

#[test]
fn a_damaged_or_foreign_event_makes_no_frame() {
    let car = event(|event| {
        event.init_car_state().set_v_ego(3.5);
    });
    let state = feed("carState");
    let frame = state.compact(&car, 7).unwrap();
    assert_eq!(&frame[..8], b"CVS1\x01\x00\x07\x00");
    assert_eq!(state.compact(&car, 7), Some(frame));
    assert!(state.compact(&car[..car.len() - 8], 1).is_none());
    assert!(state.compact(b"", 1).is_none());
    assert!(feed("deviceState").compact(&car, 1).is_none());
    assert!(feed("deviceState").json(&car).is_none());
    assert!(feed("gyroscope").compact(&car, 1).is_none());
}

#[test]
fn numbers_print_like_python() {
    for (value, text) in [
        (1., "1.0"),
        (-2.5, "-2.5"),
        (0.0001, "0.0001"),
        (0.00001, "1e-05"),
        (-207.194_244_384_765_62, "-207.19424438476562"),
        (1e15, "1000000000000000.0"),
        (1.5e16, "1.5e+16"),
        (f32::MAX.into(), "3.4028234663852886e+38"),
        (f64::NEG_INFINITY, "-inf"),
    ] {
        assert_eq!(decimal(value), text);
    }
}

#[test]
fn json_keeps_what_a_program_can_use() {
    let text = feed("carState").json(&event(|mut event| {
        event.set_log_mono_time(u64::MAX);
        event.set_valid(true);
        let mut state = event.init_car_state();
        state.set_v_ego(f32::NAN);
        state.set_gear_shifter(crate::car_capnp::car_state::GearShifter::Drive);
        state.init_button_events(2);
    }));
    let json: serde_json::Value = serde_json::from_str(&text.unwrap()).unwrap();
    assert_eq!(json["service"], "carState");
    assert_eq!(json["log_mono_time"], u64::MAX.to_string());
    assert_eq!(json["valid"], true);
    assert!(json["data"]["vEgo"].is_null());
    assert_eq!(json["data"]["gearShifter"], "drive");
    assert_eq!(json["data"]["buttonEvents"].as_array().unwrap().len(), 2);
    assert!(json["data"]["wheelSpeeds"].is_null());
    let long = event(|event| {
        let text = "a".repeat(1024 * 1024);
        event.init_carrot_man().set_sz_pos_road_name(&text[..]);
    });
    assert!(feed("carrotMan").json(&long).is_none());
}

#[test]
fn only_a_road_camera_event_is_a_picture() {
    let picture = Picture::read(&event(|event| {
        let mut frame = event.init_road_encode_data();
        frame.set_header(&[1, 2]);
        frame.set_data(&[3]);
        frame.set_width(1928);
        let mut index = frame.init_idx();
        index.set_frame_id(9);
        index.set_flags(8);
        index.set_type(crate::log_capnp::encode_index::Type::QcameraH264);
    }))
    .unwrap();
    assert_eq!(
        (picture.frame_id, picture.flags, picture.width),
        (9, 8, 1928)
    );
    assert_eq!(
        (picture.kind.as_str(), picture.header),
        ("qcameraH264", vec![1, 2])
    );
    assert!(
        Picture::read(&event(|event| {
            event.init_driver_encode_data();
        }))
        .is_none()
    );
}
