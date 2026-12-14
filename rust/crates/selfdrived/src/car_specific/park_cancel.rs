//! joongyu01/carrot-wip-dev car_specific.py (owner 12-13): in P the cancel
//! (pause) button shuts the device down only after a 1 s hold. A brush used
//! to do it.

/// Cancel held this long in P shuts the device down: 1 s of 10 ms frames.
pub const PARK_SHUTDOWN_HOLD_FRAMES: u32 = 100;

/// Frames a qualifying cancel press has been held in P (`None`: no press).
#[derive(Default)]
pub struct ParkCancel(Option<u32>);

impl ParkCancel {
    /// One 10 ms frame. `cancel`: this frame's last cancel button event
    /// (pressed or released), if any; `park`: the gear is P. True from the
    /// frame the hold is long enough. A press outside P never counts, also
    /// when the car is then put in P with the button still down.
    pub fn update(&mut self, cancel: Option<bool>, park: bool) -> bool {
        if let Some(pressed) = cancel {
            self.0 = pressed.then_some(0);
        }
        if !park {
            self.0 = None;
        } else if let Some(frames) = &mut self.0 {
            *frames = frames.saturating_add(1);
        }
        self.0
            .is_some_and(|frames| frames >= PARK_SHUTDOWN_HOLD_FRAMES)
    }
}

/// Scenarios of test_park_cancel_shutdown.py.
#[cfg(test)]
mod tests {
    use super::super::{
        Brand, ButtonType, CarControl, CarInputs, CarParams, CarSpecificEvents, CarSpecificParams,
        CarState, CommonOptions, GearShifter, NetworkLocation,
    };
    use super::*;
    use crate::events::Catalog;
    use openpilot_cereal::car_capnp::car_state;

    #[test]
    fn a_hold_for_one_second_in_park_shuts_down() {
        let mut hold = ParkCancel::default();
        assert!(!hold.update(Some(true), true));
        for _ in 0..PARK_SHUTDOWN_HOLD_FRAMES - 2 {
            assert!(!hold.update(None, true));
        }
        assert!(hold.update(None, true));
    }

    #[test]
    fn a_brush_or_short_press_does_not_shut_down() {
        let mut hold = ParkCancel::default();
        hold.update(Some(true), true);
        for _ in 0..PARK_SHUTDOWN_HOLD_FRAMES / 2 {
            hold.update(None, true);
        }
        assert!(!hold.update(Some(false), true));
        for _ in 0..PARK_SHUTDOWN_HOLD_FRAMES * 2 {
            assert!(!hold.update(None, true));
        }
    }

    #[test]
    fn a_hold_outside_park_does_not_count() {
        let mut hold = ParkCancel::default();
        hold.update(Some(true), false);
        for _ in 0..PARK_SHUTDOWN_HOLD_FRAMES * 2 {
            assert!(!hold.update(None, true));
        }
    }

    struct Writes(Vec<(String, bool)>);
    impl CarSpecificParams for Writes {
        type Error = std::convert::Infallible;
        fn get_bool(&mut self, _: &str) -> Result<bool, Self::Error> {
            Ok(false)
        }
        fn put_bool(&mut self, key: &str, value: bool) -> Result<(), Self::Error> {
            self.0.push((key.to_owned(), value));
            Ok(())
        }
    }

    fn inputs(cancel: Option<bool>) -> CarInputs {
        let mut message = capnp::message::Builder::new_default();
        let mut cs = message.init_root::<car_state::Builder<'_>>();
        cs.set_gear_shifter(GearShifter::Park);
        cs.reborrow().init_cruise_state().set_available(true);
        if let Some(pressed) = cancel {
            let mut button = cs.init_button_events(1).get(0);
            button.set_type(ButtonType::Cancel);
            button.set_pressed(pressed);
        }
        let state = CarState::read(
            message
                .get_root_as_reader::<car_state::Reader<'_>>()
                .unwrap(),
        )
        .unwrap();
        CarInputs {
            current: state.clone(),
            previous: state,
            control: CarControl {
                enabled: false,
                accel: 0.,
            },
        }
    }

    /// Through the common events: DoShutdown is written once, at the frame
    /// the hold reaches 1 s, and not by the press itself.
    #[test]
    fn the_common_events_write_do_shutdown_after_the_hold() {
        let mut events = CarSpecificEvents::new(CarParams {
            brand: Brand::Hyundai,
            min_steer_speed: 0.,
            min_enable_speed: 0.,
            pcm_cruise: false,
            openpilot_longitudinal_control: true,
            network_location: NetworkLocation::FwdCamera,
        });
        let catalog = Catalog::load(false).unwrap();
        let mut params = Writes(Vec::new());
        for frame in 0..PARK_SHUTDOWN_HOLD_FRAMES * 2 {
            let cancel = (frame == 0).then_some(true);
            events
                .create_common_events(
                    &inputs(cancel),
                    &mut params,
                    (&catalog, CommonOptions::default()),
                )
                .unwrap();
            let expected = usize::from(frame + 1 >= PARK_SHUTDOWN_HOLD_FRAMES);
            assert_eq!(params.0.len(), expected, "frame {frame}");
        }
        assert_eq!(params.0, [("DoShutdown".to_owned(), true)]);
    }
}
