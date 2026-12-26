use super::{CarrotPlanner, Input};
use crate::{lane_change_gap::Leaving, number::timestamp_seconds, Error};
use openpilot_cereal::log_capnp::{LaneChangeDirection, LaneChangeState};

impl CarrotPlanner {
    pub(super) fn update_desire(&mut self, input: &Input<'_>) -> Result<(), Error> {
        let meta = &input.model.meta;
        let car = input.car;
        self.lane_change_active = matches!(
            meta.lane_change_state,
            LaneChangeState::LaneChangeStarting | LaneChangeState::LaneChangeFinishing
        );
        let starting = meta.lane_change_state == LaneChangeState::LaneChangeStarting;
        // Require a single lamp on the model's chosen side before using
        // the destination lane to relax the following gap.
        let lamps = (car.left_blinker, car.right_blinker);
        let direction = match (meta.lane_change_direction, lamps) {
            (LaneChangeDirection::Left, (true, false)) => -1,
            (LaneChangeDirection::Right, (false, true)) => 1,
            _ => 0,
        };
        let desire = match direction {
            -1 => meta.desire_state.get(3),
            1 => meta.desire_state.get(4),
            _ => None,
        }
        .copied()
        .filter(|p| (0. ..=1.).contains(p));
        // A partial prediction must neither terminate planning nor grant gap
        // relief. Keep lane_change_active so other acceleration assists stay off.
        let valid = input.lane_valid
            && (!starting || desire.is_some())
            && input.model_ns != 0
            && input.radar_ns != 0
            && input.model_ns.abs_diff(input.radar_ns) <= 200_000_000;
        if !self.lane_change_active {
            self.leaving = Leaving::default();
        }
        if !self.lane_change_active || !valid || direction == 0 {
            self.desire_state = 0.;
            self.desire_state_count = 0;
            self.leaving.suspend();
            return Ok(());
        }
        if let Some(probability) = desire.filter(|_| starting) {
            self.desire_state = probability;
            if direction != self.leaving.direction() {
                self.desire_state_count = 0;
            }
            if self.model_updated {
                self.desire_state_count = self.desire_state_count.saturating_add(1);
            }
        } else {
            self.desire_state = 0.;
            self.desire_state_count = 0;
        }
        self.leaving.update(
            timestamp_seconds(input.radar_ns)?,
            direction,
            car.v_ego,
            &input.radar.lead_one,
        );
        Ok(())
    }
}
