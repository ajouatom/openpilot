use crate::Error;
use openpilot_cereal::{car_capnp as car, log_capnp as log};
use openpilot_messaging::state::State;

pub struct Input<'a> {
    pub messages: &'a State,
    pub model: log::model_data_v2::Reader<'a>,
    pub radar: log::radar_state::Reader<'a>,
    pub car: car::car_state::Reader<'a>,
    pub params: car::car_params::Reader<'a>,
    pub calibration: log::live_calibration_data::Reader<'a>,
    pub longitudinal: log::longitudinal_plan::Reader<'a>,
    pub lateral: log::lateral_plan::Reader<'a>,
    pub controls: log::controls_state::Reader<'a>,
    pub selfdrive: log::selfdrive_state::Reader<'a>,
    pub output: car::car_output::Reader<'a>,
}
macro_rules! reader {
    ($state:expr,$name:literal,$variant:ident) => {
        match $state.topic($name)?.event()?.which()? {
            log::event::Which::$variant(value) => value?,
            _ => return Err(Error::Contract(concat!("model renderer expected ", $name))),
        }
    };
}
impl<'a> Input<'a> {
    pub fn new(messages: &'a State) -> Result<Self, Error> {
        Ok(Self {
            messages,
            model: reader!(messages, "modelV2", ModelV2),
            radar: reader!(messages, "radarState", RadarState),
            car: reader!(messages, "carState", CarState),
            params: reader!(messages, "carParams", CarParams),
            calibration: reader!(messages, "liveCalibration", LiveCalibration),
            longitudinal: reader!(messages, "longitudinalPlan", LongitudinalPlan),
            lateral: reader!(messages, "lateralPlan", LateralPlan),
            controls: reader!(messages, "controlsState", ControlsState),
            selfdrive: reader!(messages, "selfdriveState", SelfdriveState),
            output: reader!(messages, "carOutput", CarOutput),
        })
    }
    pub fn valid(&self, name: &str) -> Result<bool, Error> {
        Ok(self.messages.topic(name)?.valid)
    }
    pub fn alive(&self, name: &str) -> Result<bool, Error> {
        Ok(self.messages.topic(name)?.alive)
    }
    pub fn updated(&self, name: &str) -> Result<bool, Error> {
        Ok(self.messages.topic(name)?.updated)
    }
    /// The sides the corner radar keeps a lane change from (carrot-wip 287004ab7
    /// `hazard::corner_blocked`): only in D. A car beside a parked one is no news.
    pub fn corner_blocked(&self, now: f64) -> Result<[bool; 2], Error> {
        for name in ["carState", "modelV2", "radarState"] {
            if !self.messages.topic(name)?.fresh(now, 0.35) {
                return Ok([false; 2]);
            }
        }
        if self.car.get_gear_shifter()? != car::car_state::GearShifter::Drive {
            return Ok([false; 2]);
        }
        let meta = self.model.get_meta()?;
        Ok([
            meta.get_corner_blocked_left(),
            meta.get_corner_blocked_right(),
        ])
    }
    pub fn current(&self, started_frame: i64) -> Result<bool, Error> {
        Ok(
            self.messages.topic("modelV2")?.receive_frame >= started_frame
                && self.messages.topic("liveCalibration")?.receive_frame >= started_frame,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use car::car_state::GearShifter;
    use openpilot_messaging::state::Options;

    #[test]
    fn the_corner_radar_lights_a_side_in_d_only_and_from_fresh_messages() {
        let names = [
            "modelV2",
            "radarState",
            "carState",
            "carParams",
            "liveCalibration",
            "longitudinalPlan",
            "lateralPlan",
            "controlsState",
            "selfdriveState",
            "carOutput",
        ];
        let blocked = |gear, age, missing: &str| {
            let mut state = State::new(&names, Options::default()).unwrap();
            let messages: Vec<_> = ["carState", "radarState", "modelV2"]
                .into_iter()
                .filter(|name| *name != missing)
                .map(|name| {
                    let mut message = capnp::message::Builder::new_default();
                    let mut event = message.init_root::<log::event::Builder>();
                    event.set_valid(true);
                    match name {
                        "carState" => event.init_car_state().set_gear_shifter(gear),
                        "radarState" => drop(event.init_radar_state()),
                        _ => event
                            .init_model_v2()
                            .init_meta()
                            .set_corner_blocked_left(true),
                    }
                    capnp::serialize::write_message_to_words(&message)
                })
                .collect();
            state.update(10., &messages).unwrap();
            Input::new(&state)
                .unwrap()
                .corner_blocked(10. + age)
                .unwrap()
        };
        assert_eq!(blocked(GearShifter::Drive, 0.05, ""), [true, false]);
        assert_eq!(blocked(GearShifter::Drive, 0.4, ""), [false; 2]);
        for name in ["carState", "radarState", "modelV2"] {
            assert_eq!(blocked(GearShifter::Drive, 0.05, name), [false; 2]);
        }
        for gear in [
            GearShifter::Park,
            GearShifter::Reverse,
            GearShifter::Neutral,
        ] {
            assert_eq!(blocked(gear, 0.05, ""), [false; 2]);
        }
    }
}
