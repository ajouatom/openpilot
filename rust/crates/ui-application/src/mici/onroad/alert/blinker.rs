//! carrot `parallax_blinker_alert` (`mici/onroad/alert_renderer.py`): while
//! Parallax steers, tell the driver that the turn signal reached it. Display
//! only: Carrot still owns the lane change and its prompts.
use crate::{onroad::alert::Alert, state::messages, Error};
use openpilot_cereal::log_capnp::LaneChangeState;
use openpilot_messaging::state::State;

const LANE_CHANGE_SPEED_MIN: f64 = 30. / 3.6;
const MAX_AGE: f64 = 0.15;

/// The notice for one turn signal, or for a car beside it, while no other
/// alert is up.
pub(super) fn seen(state: &State, now: f64) -> Result<Option<Alert>, Error> {
    let car = messages::car_state(state)?;
    let left = car.get_left_blinker();
    if left == car.get_right_blinker()
        || !messages::controls_state(state)?.get_parallax_steering_active()
    {
        return Ok(None);
    }
    let ss = messages::selfdrive_state(state)?;
    let model = messages::model(state)?;
    let action = model.get_action()?;
    // `uses_steering`: mode 2, or mode 3 in its SECTION (1) and CROSSING (3).
    let steers = match action.get_parallax_mode() {
        2 => true,
        3 => matches!(action.get_parallax_section(), 1 | 3),
        _ => false,
    };
    if !(ss.get_active() && ss.get_enabled())
        || u16::from(ss.get_alert_size()?) != 0
        || !ss.get_alert_type()?.is_empty()
        || u16::from(ss.get_alert_hud_visual()?) != 0
        || u16::from(ss.get_alert_sound()?) != 0
        || model.get_parallax_head()?.is_empty()
        || !steers
        || model.get_meta()?.get_lane_change_state()? != LaneChangeState::Off
    {
        return Ok(None);
    }
    for name in ["selfdriveState", "controlsState", "carState", "modelV2"] {
        let topic = state.topic(name)?;
        let age = now - topic.log_mono_time as f64 * 1e-9;
        if !(topic.seen && topic.valid && topic.alive && (0. ..MAX_AGE).contains(&age)) {
            return Ok(None);
        }
    }
    let blindspot = if left {
        car.get_left_blindspot()
    } else {
        car.get_right_blindspot()
    };
    let (text, status, kind) = if blindspot && f64::from(car.get_v_ego()) >= LANE_CHANGE_SPEED_MIN {
        ("Car in Blindspot", 1, "laneChangeBlocked/warning")
    } else if left {
        ("Blinker seen", 0, "parallaxBlinkerLeft/warning")
    } else {
        ("Blinker seen", 0, "parallaxBlinkerRight/warning")
    };
    Ok(Some(Alert {
        text1: text.into(),
        size: 1,
        status,
        alert_type: kind.into(),
        ..Default::default()
    }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_cereal::{
        car_capnp::car_control::h_u_d_control::{AudibleAlert, VisualAlert},
        log_capnp::{event, selfdrive_state::AlertSize},
    };
    use openpilot_messaging::state::{Mirror, Options};

    const NAMES: [&str; 4] = ["selfdriveState", "controlsState", "carState", "modelV2"];

    #[derive(Clone, Copy)]
    struct Case {
        blinkers: [bool; 2],
        blindspots: [bool; 2],
        speed: f32,
        steering: bool,
        engaged: [bool; 2],
        alert: (AlertSize, AudibleAlert, VisualAlert, &'static str),
        head: &'static str,
        action: (u8, u8),
        lane_change: LaneChangeState,
        /// Valid, alive and stamp (ns) of one message.
        message: (usize, bool, bool, u64),
    }
    const STAMP: u64 = 10_000_000_000;
    const BASE: Case = Case {
        blinkers: [true, false],
        blindspots: [false; 2],
        speed: 20.,
        steering: true,
        engaged: [true; 2],
        alert: (AlertSize::None, AudibleAlert::None, VisualAlert::None, ""),
        head: openpilot_jetlink::parallax::HEAD,
        action: (2, 0),
        lane_change: LaneChangeState::Off,
        message: (0, true, true, STAMP),
    };

    fn look(case: Case) -> Option<(String, u16, String)> {
        let encode = |build: &dyn Fn(event::Builder<'_>)| {
            let mut message = capnp::message::Builder::new_default();
            build(message.init_root());
            capnp::serialize::write_message_to_words(&message)
        };
        let events = [
            encode(&|event| {
                let mut ss = event.init_selfdrive_state();
                ss.set_enabled(case.engaged[0]);
                ss.set_active(case.engaged[1]);
                ss.set_alert_size(case.alert.0);
                ss.set_alert_sound(case.alert.1);
                ss.set_alert_hud_visual(case.alert.2);
                ss.set_alert_type(case.alert.3);
            }),
            encode(&|event| {
                event
                    .init_controls_state()
                    .set_parallax_steering_active(case.steering);
            }),
            encode(&|event| {
                let mut car = event.init_car_state();
                car.set_left_blinker(case.blinkers[0]);
                car.set_right_blinker(case.blinkers[1]);
                car.set_left_blindspot(case.blindspots[0]);
                car.set_right_blindspot(case.blindspots[1]);
                car.set_v_ego(case.speed);
            }),
            encode(&|event| {
                let mut model = event.init_model_v2();
                model.set_parallax_head(case.head);
                model
                    .reborrow()
                    .init_meta()
                    .set_lane_change_state(case.lane_change);
                let mut action = model.init_action();
                action.set_parallax_mode(case.action.0);
                action.set_parallax_section(case.action.1);
            }),
        ];
        let mut state = State::new(&NAMES, Options::default()).unwrap();
        let entries: Vec<_> = (0..4)
            .map(|i| {
                let (_, valid, alive, log_mono_time) = if i == case.message.0 {
                    case.message
                } else {
                    BASE.message
                };
                Mirror {
                    name: NAMES[i],
                    event: Some(&events[i][..]),
                    valid,
                    alive,
                    receive_time: 10.,
                    log_mono_time,
                }
            })
            .collect();
        state.mirror(&entries).unwrap();
        seen(&state, 10.05)
            .unwrap()
            .map(|alert| (alert.text1, alert.status, alert.alert_type))
    }

    #[test]
    fn one_signal_is_acknowledged_and_a_car_beside_it_is_named_instead() {
        for (side, name) in [(0, "Left"), (1, "Right")] {
            let mut case = BASE;
            case.blinkers = [side == 0, side == 1];
            case.blindspots = [side == 1, side == 0];
            let kind = format!("parallaxBlinker{name}/warning");
            let plain = Some(("Blinker seen".to_owned(), 0, kind));
            for action in [(2, 0), (3, 1), (3, 3)] {
                assert_eq!(look(Case { action, ..case }), plain);
            }
            case.blindspots = [true; 2];
            for speed in [0., 8.3] {
                assert_eq!(look(Case { speed, ..case }), plain);
            }
            let beside = look(Case { speed: 8.4, ..case }).unwrap();
            assert_eq!((beside.1, &*beside.2), (1, "laneChangeBlocked/warning"));
        }
        for blinkers in [[false; 2], [true; 2]] {
            assert_eq!(look(Case { blinkers, ..BASE }), None);
        }
    }

    #[test]
    fn only_fresh_messages_of_a_steering_parallax_count() {
        for index in 0..4 {
            for message in [
                (index, false, true, STAMP),
                (index, true, false, STAMP),
                (index, true, true, 9_800_000_000),
                (index, true, true, 10_060_000_000),
            ] {
                assert_eq!(look(Case { message, ..BASE }), None);
            }
        }
        for action in [(0, 0), (1, 0), (3, 4), (3, 5)] {
            assert_eq!(look(Case { action, ..BASE }), None);
        }
        for engaged in [[true, false], [false, true]] {
            assert_eq!(look(Case { engaged, ..BASE }), None);
        }
        let steering = false;
        assert_eq!(look(Case { steering, ..BASE }), None);
        assert_eq!(look(Case { head: "", ..BASE }), None);
    }

    #[test]
    fn carrots_own_alerts_and_lane_changes_come_first() {
        for lane_change in [
            LaneChangeState::PreLaneChange,
            LaneChangeState::LaneChangeStarting,
            LaneChangeState::LaneChangeFinishing,
        ] {
            assert_eq!(
                look(Case {
                    lane_change,
                    ..BASE
                }),
                None
            );
        }
        let (size, sound, visual, kind) = BASE.alert;
        for alert in [
            (AlertSize::Mid, sound, visual, kind),
            (size, AudibleAlert::Prompt, visual, kind),
            (size, sound, VisualAlert::SteerRequired, kind),
            (size, sound, visual, "preLaneChangeLeft/warning"),
        ] {
            assert_eq!(look(Case { alert, ..BASE }), None);
        }
    }
}
