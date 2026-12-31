use serde::{Deserialize, Serialize};

/// 5 s of model frames after the last blinker. ldw.py means 5 s too, but counts the 20 Hz
/// frames as 100 Hz ones and waits 25 s.
const BLINKER_FRAMES: u64 = 100;

#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Prediction {
    pub left_probability: f64,
    pub right_probability: f64,
    pub left_visibility: f64,
    pub right_visibility: f64,
    pub left_y: f64,
    pub right_y: f64,
}

#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LaneDepartureInput {
    pub frame: u64,
    pub speed: f64,
    pub left_blinker: bool,
    pub right_blinker: bool,
    pub lateral_active: bool,
    pub prediction: Option<Prediction>,
}

#[derive(Clone, Copy, Debug, Default, Serialize)]
pub struct Warning {
    pub left: bool,
    pub right: bool,
}

#[derive(Debug, Default)]
pub struct LaneDeparture {
    last_blinker_frame: u64,
    warning: Warning,
}

impl LaneDeparture {
    pub fn update(&mut self, input: &LaneDepartureInput) -> Warning {
        if input.left_blinker || input.right_blinker {
            self.last_blinker_frame = input.frame;
        }
        let recent_blinker = input.frame.saturating_sub(self.last_blinker_frame) < BLINKER_FRAMES;
        self.warning = match input.prediction {
            Some(prediction)
                if input.speed > 31. * (1.609344 * (1. / 3.6))
                    && !recent_blinker
                    && !input.lateral_active =>
            {
                Warning {
                    left: prediction.left_probability > 0.1
                        && prediction.left_visibility > 0.5
                        && prediction.left_y > -(1.08 + 0.04),
                    right: prediction.right_probability > 0.1
                        && prediction.right_visibility > 0.5
                        && prediction.right_y < 1.08 - 0.04,
                }
            }
            Some(_) | None => Warning::default(),
        };
        self.warning
    }
}

impl LaneDeparture {
    pub fn update_model(
        &mut self,
        frame: u64,
        model: &crate::model::Model,
        car: &crate::car_state::CarState,
        lateral_active: bool,
    ) -> Result<Warning, crate::Error> {
        if car.left_blinker || car.right_blinker {
            self.last_blinker_frame = frame;
        }
        let allowed = car.v_ego > 31. * (1.609344 * (1. / 3.6))
            && frame.saturating_sub(self.last_blinker_frame) >= BLINKER_FRAMES
            && !lateral_active;
        let prediction = if !model.meta.desire_prediction.is_empty() && allowed {
            let value = |values: &[f64], index| {
                values
                    .get(index)
                    .copied()
                    .ok_or(crate::Error::Contract("missing lane-departure value"))
            };
            let right = value(&model.lane_line_probs, 2)?;
            let left = value(&model.lane_line_probs, 1)?;
            let left_probability = value(&model.meta.desire_prediction, 3)?;
            let right_probability = value(&model.meta.desire_prediction, 4)?;
            let lane_y = |index: usize| -> Result<f64, crate::Error> {
                let lane = model
                    .lane_lines
                    .get(index)
                    .ok_or(crate::Error::Contract("missing departure lane"))?;
                value(&lane.y, 0)
            };
            Some(Prediction {
                left_probability,
                right_probability,
                left_visibility: left,
                right_visibility: right,
                left_y: if left > 0.5 { lane_y(1)? } else { 0. },
                right_y: if right > 0.5 { lane_y(2)? } else { 0. },
            })
        } else {
            None
        };
        Ok(self.update(&LaneDepartureInput {
            frame,
            speed: car.v_ego,
            left_blinker: car.left_blinker,
            right_blinker: car.right_blinker,
            lateral_active,
            prediction,
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn five_seconds_without_a_blinker() -> Result<(), crate::Error> {
        let mut detector = LaneDeparture::default();
        let mut car = crate::car_state::CarState {
            v_ego: 20.,
            ..Default::default()
        };
        let mut model = crate::model::Model::default();
        model.meta.desire_prediction = vec![0., 0., 0., 0.9, 0.9];
        model.lane_line_probs = vec![0., 1., 1., 0.];
        model.lane_lines.resize_with(3, Default::default);
        model.lane_lines[1].y.push(-0.8);
        model.lane_lines[2].y.push(0.8);
        let mut warned = Vec::new();
        for frame in 1..=400 {
            car.left_blinker = frame == 150;
            car.right_blinker = frame == 280;
            let warning = detector.update_model(frame, &model, &car, frame > 390)?;
            assert_eq!(warning.left, warning.right);
            if warning.left {
                warned.push(frame);
            }
        }
        // From the start, after each side's blinker, and never while openpilot steers.
        assert!(warned
            .into_iter()
            .eq((100..150).chain(250..280).chain(380..391)));
        Ok(())
    }
}
