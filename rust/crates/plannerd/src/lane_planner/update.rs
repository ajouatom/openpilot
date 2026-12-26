use super::{math, LanePathInput, LanePlanner};
use crate::{parameters::Parameters, Error};
use openpilot_control_policy::math::{clip, interp, maximum, minimum, sign};

impl LanePlanner {
    pub fn apply(
        &mut self,
        input: LanePathInput<'_>,
        parameters: &mut impl Parameters,
        path: &mut [[f64; 3]; 33],
    ) -> Result<bool, Error> {
        let width: [f64; 33] = std::array::from_fn(|i| self.right_y[i] - self.left_y[i]);
        let mut modifiers = [0.; 3];
        for (index, time) in [0., 1.5, 3.].into_iter().enumerate() {
            let width_at_time = interp(time * (input.speed + 7.), &self.x, &width)?;
            modifiers[index] = interp(width_at_time, &[4.5, 6.], &[1., 0.])?;
        }
        let modifier = minimum(minimum(modifiers[0], modifiers[1]), modifiers[2]);
        let left =
            self.probabilities[0] * modifier * interp(self.deviations[0], &[0.15, 0.3], &[1., 0.])?;
        let right =
            self.probabilities[1] * modifier * interp(self.deviations[1], &[0.15, 0.3], &[1., 0.])?;
        let current_width = width[0].abs();
        let both = left > 0.5 && right > 0.5 && input.change_multiplier > 0.5;
        if both {
            self.width_last = self.width_filter.update(current_width);
        } else {
            self.width_filter.update(self.width_last);
        }
        self.lane_width = self.width_filter.value();
        self.d_probability = if both { 1. } else { maximum(left, right) };
        self.side_widths = input.side_widths;
        for (filter, width) in self.side_filters.iter_mut().zip(input.side_widths) {
            if width.is_finite() && width > 0. {
                filter.update(width);
            }
        }
        let left_width = self.side_filters[0].value();
        let right_width = self.side_filters[1].value();
        let adjustment = f64::from(parameters.integer("AdjustLaneOffset")?) * 0.01;
        let curve_offset = if input.curve_speed.is_finite() {
            interp(input.curve_speed.abs(), &[50., 200.], &[adjustment, 0.])?
                * sign(input.curve_speed)
        } else {
            0.
        };
        let lane_offset =
            if (left_width > 2.2 && right_width > 2.2) || (left_width < 2. && right_width < 2.) {
                0.
            } else if left_width > right_width {
                interp(self.lane_width, &[2.5, 2.9], &[0., adjustment])?
            } else {
                interp(self.lane_width, &[2.5, 2.9], &[0., -adjustment])?
            };
        let offset = if curve_offset * lane_offset < 0. {
            clip(curve_offset + lane_offset + 0., -0.4, 0.4)
        } else {
            let selected = if lane_offset.abs() > curve_offset.abs() {
                lane_offset
            } else {
                curve_offset
            };
            clip(selected + 0., -0.4, 0.4)
        };
        self.d_probability *= input.change_multiplier;
        let hold_offset = input.change_multiplier < 0.5;
        if !hold_offset {
            self.offset_filter
                .update(interp(self.d_probability, &[0., 0.3], &[0., offset])?);
        }
        self.d_probability *= interp(input.speed * 3.6, &[5., 10.], &[0., 1.])?;
        self.probability_count = if self.d_probability > 0.3 {
            self.probability_count.saturating_add(1)
        } else {
            0
        };
        let active = input.lane_mode && self.probability_count > 20;
        if active {
            if ![1, 33].contains(&input.times.len()) {
                return Err(Error::Contract("lane interpolation dimensions"));
            }
            let adjustment = parameters.float("LatMpcInputOffset")? * 0.01;
            let time_adjustment = if adjustment.is_finite() {
                adjustment
            } else {
                0.
            };
            // Join only the samples that will be interpolated. The model
            // horizon is fixed and can contain unavailable trailing times.
            let half_width = minimum(4., self.lane_width) / 2.;
            let prefer_right = right > 0.5 && right_width < left_width;
            let prefer_left = !prefer_right && (left > 0.5 || left > right);
            let mut times = [0.; 33];
            let mut centers = [0.; 33];
            let mut count = 0;
            for (index, time) in self.times.iter().copied().enumerate() {
                // modelV2 gives every lane point the plan does not reach the plan's last time.
                // Keep the first of them. The last lies 192 m ahead, in a tight bend 60-130 m
                // to the side: as the end of the path it made the solver ask for too little.
                if !time.is_finite() || (count > 0 && time <= times[count - 1]) {
                    continue;
                }
                let a = self.left_y[index] + half_width;
                let b = self.right_y[index] - half_width;
                times[count] = time;
                centers[count] = if self.lane_width < 2.5 {
                    if prefer_left {
                        a
                    } else {
                        b
                    }
                } else if left > 0.7 && right > 0.7 {
                    (a + b) / 2.
                } else {
                    (left * a + right * b) / (left + right + 0.0001)
                };
                count += 1;
            }
            // In a bend modelV2 draws the lane ahead too tight and the car turns less than asked,
            // so it settled off the middle, inside or out. Count its offset twice there, by at
            // most 0.3 m more: from 0.5 m/s² on, in full at 1.5. A driver who pushes the wheel
            // chose the place, mostly inside: do not pull harder against the hand.
            let bend = interp(input.lateral_accel, &[0.5, 1.5], &[0., 1.])?;
            let aside = clip(centers[0] + self.offset_filter.value(), -0.3, 0.3);
            let pull = if bend > 0. && !input.steering_pressed {
                bend * aside
            } else {
                0.
            };
            for (index, point) in path.iter_mut().enumerate() {
                let query = math::value(input.times, index)? * (1. + time_adjustment);
                let lane = pull + interp(query, &times[..count], &centers[..count])?;
                point[1] = self.d_probability * lane + (1. - self.d_probability) * point[1];
            }
        }
        for point in path {
            point[1] += 0. + self.offset_filter.value();
        }
        self.offset_total = self.offset_filter.value();
        Ok(active)
    }
}
