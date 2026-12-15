//! Native policy port of openpilot/selfdrive/car/car_specific.py (CarSpecificEvents).
//! MockCarState's GPS selection is a separate runtime responsibility.
mod brands;
mod common;
mod input;
mod park_cancel;
pub use common::CommonOptions;
use park_cancel::ParkCancel;

use crate::callbacks::{AlertParams, NativeParams};
use crate::events::Catalog;
pub use input::{
    Brand, Button, ButtonType, CarControl, CarInputs, CarParams, CarState, CruiseState,
    GearShifter, InputError, NetworkLocation,
};
use openpilot_cereal::log_capnp::onroad_event::EventName;
use serde::Serialize;
use std::collections::VecDeque;

pub const HYUNDAI_PREV_BUTTON_SAMPLES: usize = 8;
pub const BLUETOOTH_CANCEL: i16 = -3;
pub const MAX_CTRL_SPEED: f64 = (145.0 + 4.0) * (1.0 / 3.6);
pub const VW_DEFAULT_MIN_STEER_SPEED: f64 = 0.4;

/// Ordered synchronous effects; reads/writes use the original Params bool semantics.
pub trait CarSpecificParams {
    type Error;
    fn get_bool(&mut self, key: &str) -> Result<bool, Self::Error>;
    fn put_bool(&mut self, key: &str, value: bool) -> Result<(), Self::Error>;
}

impl CarSpecificParams for NativeParams<'_> {
    type Error = crate::callbacks::Error;

    fn get_bool(&mut self, key: &str) -> Result<bool, Self::Error> {
        self.boolean(key)
    }

    fn put_bool(&mut self, key: &str, value: bool) -> Result<(), Self::Error> {
        match self.params.put_bool(key, value) {
            Ok(()) | Err(openpilot_params::Error::Io(_)) => Ok(()),
            Err(error) => Err(error.into()),
        }
    }
}

#[derive(Debug, thiserror::Error)]
pub enum Error<E> {
    #[error("CarSpecificEvents Params effect failed: {0}")]
    Parameter(E),
    #[error("CarSpecificEvents counter exhausted its native range")]
    CounterOverflow,
}

#[derive(Serialize)]
pub struct CarSpecificEvents {
    #[serde(rename = "CP")]
    cp: CarParams,
    steering_unpressed: u64,
    low_speed_alert: bool,
    no_steer_warning: bool,
    silent_steer_warning: u64,
    cruise_buttons: VecDeque<bool>,
    do_shutdown: bool,
    frame: u64,
    mute_door: bool,
    mute_seatbelt: bool,
    #[serde(rename = "vCruise_prev")]
    v_cruise_prev: f64,
    #[serde(rename = "carrotCruise_prev")]
    carrot_cruise_prev: i16,
    tesla_lkas_button_prev: bool,
    tesla_standstill_steer_fault_frames: u64,
    /// joongyu01 `park_cancel_frames`: a cancel press being held in P.
    #[serde(skip)]
    park_cancel: ParkCancel,
}

impl CarSpecificEvents {
    pub fn new(cp: CarParams) -> Self {
        Self {
            cp,
            steering_unpressed: 0,
            low_speed_alert: false,
            no_steer_warning: false,
            silent_steer_warning: 1,
            cruise_buttons: VecDeque::with_capacity(HYUNDAI_PREV_BUTTON_SAMPLES),
            do_shutdown: false,
            frame: 0,
            mute_door: false,
            mute_seatbelt: false,
            v_cruise_prev: 250.0,
            carrot_cruise_prev: 0,
            tesla_lkas_button_prev: false,
            tesla_standstill_steer_fault_frames: 0,
            park_cancel: ParkCancel::default(),
        }
    }

    pub fn update<P: CarSpecificParams>(
        &mut self,
        input: &CarInputs,
        params: &mut P,
        catalog: &Catalog,
    ) -> Result<Vec<EventName>, Error<P::Error>> {
        self.frame = self.frame.checked_add(1).ok_or(Error::CounterOverflow)?;
        self.update_params(params)?;
        let mut events = self.brand_events(input, params, catalog)?;
        let cs = &input.current;
        match &self.cp.brand {
            Brand::Tesla => {
                // carrot-wip d40c8d247: the 3-finger infotainment press toggles AlwaysLateral.
                for button in &cs.button_events {
                    if button.kind != ButtonType::Lkas {
                        continue;
                    }
                    if button.pressed && !self.tesla_lkas_button_prev {
                        let value = !params.get_bool("AlwaysLateral").map_err(Error::Parameter)?;
                        params
                            .put_bool("AlwaysLateral", value)
                            .map_err(Error::Parameter)?;
                    }
                    self.tesla_lkas_button_prev = button.pressed;
                }
            }
            Brand::Body
            | Brand::Mock
            | Brand::Ford
            | Brand::Nissan
            | Brand::Chrysler
            | Brand::Honda
            | Brand::Toyota
            | Brand::Gm
            | Brand::Volkswagen
            | Brand::Hyundai
            | Brand::Other(_) => {}
        }
        if input.control.enabled && self.v_cruise_prev == 0.0 && cs.v_cruise > 0.0 {
            events.push(EventName::AudioPrompt);
        }
        if self.carrot_cruise_prev != cs.carrot_cruise {
            events.push(EventName::AudioPrompt);
        }
        self.carrot_cruise_prev = cs.carrot_cruise;
        self.v_cruise_prev = cs.v_cruise;
        events.sort_by_key(|event| u16::from(*event));
        Ok(events)
    }

    pub fn update_params<P: CarSpecificParams>(
        &mut self,
        params: &mut P,
    ) -> Result<(), Error<P::Error>> {
        if self.frame.is_multiple_of(100) {
            self.mute_seatbelt = params.get_bool("MuteSeatbelt").map_err(Error::Parameter)?;
            self.mute_door = params.get_bool("MuteDoor").map_err(Error::Parameter)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_cereal::car_capnp::car_state;
    use std::collections::BTreeMap;

    struct Values(BTreeMap<String, bool>);
    impl CarSpecificParams for Values {
        type Error = std::convert::Infallible;
        fn get_bool(&mut self, key: &str) -> Result<bool, Self::Error> {
            Ok(self.0.get(key).copied().unwrap_or(false))
        }
        fn put_bool(&mut self, key: &str, value: bool) -> Result<(), Self::Error> {
            self.0.insert(key.to_owned(), value);
            Ok(())
        }
    }

    fn lkas(pressed: Option<bool>) -> CarInputs {
        let mut message = capnp::message::Builder::new_default();
        let cs = message.init_root::<car_state::Builder<'_>>();
        if let Some(pressed) = pressed {
            let mut button = cs.init_button_events(1).get(0);
            button.set_type(ButtonType::Lkas);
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

    /// carrot-wip d40c8d247 car_specific.py: one toggle per press; the last
    /// LKAS event, not the frame, decides when the press has ended.
    #[test]
    fn a_tesla_three_finger_press_toggles_always_lateral() {
        let mut events = CarSpecificEvents::new(CarParams {
            brand: Brand::Tesla,
            min_steer_speed: 0.,
            min_enable_speed: 0.,
            pcm_cruise: true,
            openpilot_longitudinal_control: true,
            network_location: NetworkLocation::FwdCamera,
        });
        let catalog = Catalog::load(false).unwrap();
        let mut params = Values(BTreeMap::new());
        for (press, expected) in [
            (Some(true), true),
            (None, true),
            (Some(true), true),
            (Some(false), true),
            (Some(true), false),
        ] {
            events.update(&lkas(press), &mut params, &catalog).unwrap();
            let value = params.0.get("AlwaysLateral").copied();
            assert_eq!(value, Some(expected), "{press:?}");
        }
        assert!(!params.0.contains_key("ExperimentalMode"));
    }
}
