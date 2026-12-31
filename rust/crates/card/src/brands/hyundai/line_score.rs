//! `over_line` for the Kick: once for every model frame, with the car as card has it.
use super::kick_pulse::Score;
use openpilot_cereal::{
    car_capnp::{car_control, car_state},
    log_capnp::{model_data_v2, radar_state},
};
use openpilot_control_policy::over_line::{Frame, OverLine};

#[derive(Default)]
pub struct LineScore {
    frame_id: Option<u32>,
    line: OverLine,
    over: [f64; 2],
}

impl LineScore {
    pub fn score(&self) -> Score {
        Score {
            over: self.over,
            colour: self.line.colour,
        }
    }

    /// `model`: None while modelV2 is stale, which no score outlives; `radar` likewise.
    pub fn update(
        &mut self,
        now: f64,
        model: Option<model_data_v2::Reader<'_>>,
        car: car_state::Reader<'_>,
        control: car_control::Reader<'_>,
        radar: Option<radar_state::Reader<'_>>,
    ) {
        let frame_id = model.map(|model| model.get_frame_id());
        if frame_id.is_some() && frame_id == self.frame_id {
            return;
        }
        self.frame_id = frame_id;
        let frame = model.and_then(|model| Frame::read(now, model, car, control, radar));
        self.over = frame.map_or([0.; 2], |frame| self.line.update(&frame));
    }
}
