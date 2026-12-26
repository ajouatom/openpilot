use super::{
    obstacles::Obstacles, trajectory, Input, LongitudinalMpc, MpcSource, PlannerMode, TIMES,
};
use crate::gap_recovery::{GapForecast, GapSample};
use openpilot_control_policy::math::{clip, maximum, minimum};

/// Seconds of the predicted path that the rolling relief must keep in reserve.
const QUEUE_HORIZON: f64 = 3.;

/// Shift only the soft distance residual, never the obstacle or danger
/// constraint: spend no more than the predicted reserve and fade out within
/// three seconds.
fn queue_relief(
    rolling: f64,
    gaps: &[f64; 13],
    danger: &[f64; 13],
    stop: f64,
) -> Option<[f64; 13]> {
    let reserve: [f64; 13] =
        std::array::from_fn(|i| trajectory::numpy_min(&[gaps[i] - stop, danger[i] - 0.5]));
    let admitted = reserve
        .iter()
        .zip(TIMES)
        .all(|(value, time)| value.is_finite() && (time > QUEUE_HORIZON || *value >= 0.));
    let relief = std::array::from_fn(|i| {
        minimum(rolling, maximum(0., reserve[i])) * clip(QUEUE_HORIZON - TIMES[i], 0., 1.)
    });
    (admitted && relief.iter().any(|value| *value != 0.)).then_some(relief)
}

/// The solved path of a queue trial still has the room it was admitted with.
pub(super) fn queue_reserve(gaps: &[f64; 13], danger: &[f64; 13], stop: f64) -> bool {
    gaps.iter().chain(danger).all(|value| value.is_finite())
        && (0..13)
            .filter(|i| TIMES[*i] <= QUEUE_HORIZON)
            .all(|i| gaps[i] >= stop && danger[i] >= 0.5)
}

impl LongitudinalMpc {
    /// The speeds of the last solution, moved to the speed we have now.
    pub(super) fn planned_speeds(&self) -> [f64; 13] {
        self.x
            .map(|row| trajectory::numpy_max_zero(row[1] + self.initial[1] - self.x[0][1]))
    }

    pub(super) fn gaps(
        &mut self,
        input: &Input<'_>,
        mode: PlannerMode,
        following: f64,
        trajectories: &[[[f64; 2]; 13]; 2],
        physical: &[[f64; 2]; 13],
        obstacles: &Obstacles,
    ) -> ([[f64; 2]; 13], bool) {
        let speed = self.initial[1];
        let predicted_speed = self.planned_speeds();
        self.gap_predicted_speed = predicted_speed;
        let mut integral = 0.;
        let mut previous_time = 0.;
        let predicted_distance: [f64; 13] = std::array::from_fn(|i| {
            let velocity = if i == 0 {
                predicted_speed[0]
            } else {
                (predicted_speed[i] + predicted_speed[i - 1]) * 0.5
            };
            integral += (TIMES[i] - previous_time) * velocity;
            previous_time = TIMES[i];
            integral
        });
        self.gap_margins.fill([0.; 2]);
        let mut reliefs = [[0.; 2]; 13];
        let mut queue_trial = false;
        for (index, lead) in [&input.radar.lead_one, &input.radar.lead_two]
            .into_iter()
            .enumerate()
        {
            let eligible = mode == PlannerMode::Acc
                && input.gap_enabled
                && !input.reset
                && !input.carrot.lane_change_active
                && input.track_frames[index] >= 3
                && lead.status
                && lead.radar;
            self.gap_states[index].update(GapSample {
                level: input.carrot.lead_response,
                track_id: lead.radar_track_id,
                enabled: eligible,
                dt: self.dt,
                ego_speed: speed,
                lead_speed: if eligible { lead.v_lead } else { 0. },
                relative_speed: if eligible { lead.v_rel } else { 0. },
                distance: if eligible { lead.d_rel } else { 0. },
                desired_distance: self.base_desired_distances[index],
                base_tf: following,
                stop_distance: input.carrot.config.stop_distance,
            });
            let lead_speeds = trajectories[index].map(|row| row[1]);
            let distances =
                std::array::from_fn(|i| trajectories[index][i][0] - predicted_distance[i]);
            let desired = std::array::from_fn(|i| {
                trajectory::desired_distance(
                    predicted_speed[i],
                    lead_speeds[i],
                    following,
                    input.carrot.comfort_brake,
                    input.carrot.config.stop_distance,
                )
            });
            let margins = self.gap_states[index].margins(GapForecast {
                level: input.carrot.lead_response,
                times: &TIMES,
                ego_speeds: &predicted_speed,
                lead_speeds: &lead_speeds,
                base_tf: following,
                stop_distance: input.carrot.config.stop_distance,
                lead_distances: Some(&distances),
                desired_distances: Some(&desired),
            });
            let danger = std::array::from_fn(|i| {
                physical[i][index]
                    - predicted_distance[i]
                    - self.parameters[0][5]
                        * trajectory::safe_distance(
                            predicted_speed[i],
                            following,
                            input.carrot.comfort_brake,
                            input.carrot.config.stop_distance,
                        )
            });
            let comfort = &mut self.comfort_states[index];
            comfort.update(crate::braking_gap::Observation {
                enabled: eligible,
                track_id: lead.radar_track_id,
                dt: self.dt,
                distance: if eligible { lead.d_rel } else { 0. },
                relative_speed: if eligible { lead.v_rel } else { 0. },
            });
            let mut relief = comfort.comfort_relief(crate::braking_gap::ComfortInput {
                dt: self.dt,
                enabled: eligible && margins[0] <= 0.01,
                base_tf: following,
                ego_speeds: &predicted_speed,
                lead_speeds: &lead_speeds,
                lead_accel: if eligible { lead.a_lead_k } else { 0. },
                physical_gaps: &distances,
                danger_margins: &danger,
                times: &TIMES,
                stop_distance: input.carrot.config.stop_distance,
            });
            let stop = input.carrot.config.stop_distance;
            let rolling = input.rolling_relief;
            if index == 0
                && eligible
                && rolling > 0.
                && rolling <= 0.5
                && input.tesla_stop_distance.is_none()
                && speed > 0.1
                && speed < 2.3
                && lead.v_lead > 0.1
                && lead.v_lead <= 2.5
                && lead.v_rel >= -0.45
                && stop >= 4.5 + rolling
                && matches!(self.source, MpcSource::Lead0 | MpcSource::Cruise)
                && input.carrot.lead_response == 5
                // StopGoStopStrength is adding distance to this lead.
                && self.close_extra == 0.
                && relief.iter().all(|value| *value == 0.)
                && !input.radar.lead_two.status
                && (0..13).all(|i| obstacles.rows[i][0] == physical[i][0])
            {
                if let Some(trial) = queue_relief(rolling, &distances, &danger, stop) {
                    relief = trial;
                    queue_trial = true;
                }
            }
            for (i, margin) in margins.into_iter().enumerate() {
                self.gap_margins[i][index] = margin - relief[i];
                reliefs[i][index] = relief[i];
            }
        }
        self.displayed_gap(input, physical, obstacles);
        self.gap_reference(&predicted_speed, obstacles);
        (reliefs, queue_trial)
    }

    pub(super) fn displayed_gap(
        &mut self,
        input: &Input<'_>,
        physical: &[[f64; 2]; 13],
        obstacles: &Obstacles,
    ) {
        let preferred: [f64; 2] =
            std::array::from_fn(|index| obstacles.rows[0][index] - self.gap_margins[0][index]);
        let statuses = [input.radar.lead_one.status, input.radar.lead_two.status];
        let valid: [bool; 2] = std::array::from_fn(|i| {
            statuses[i]
                && preferred[i].is_finite()
                && self.base_desired_distances[i].is_finite()
                && physical[0][i].is_finite()
        });
        self.desired_distance = if valid.iter().any(|v| *v) {
            let selected = trajectory::argmin(&std::array::from_fn::<_, 2, _>(|i| {
                if valid[i] {
                    preferred[i]
                } else {
                    f64::INFINITY
                }
            }));
            let relief = physical[0][selected] - obstacles.rows[0][selected];
            maximum(
                0.,
                self.base_desired_distances[selected] + self.gap_margins[0][selected] + relief,
            )
        } else {
            0.
        };
    }

    pub(super) fn gap_reference(&mut self, predicted_speed: &[f64; 13], obstacles: &Obstacles) {
        for (i, speed) in predicted_speed.iter().enumerate() {
            let mut preferred = obstacles.rows[i];
            for (column, value) in preferred[..2].iter_mut().enumerate() {
                *value -= self.gap_margins[i][column];
            }
            let shift = trajectory::numpy_min(&obstacles.rows[i][..obstacles.columns])
                - trajectory::numpy_min(&preferred[..obstacles.columns]);
            self.reference[i][0] = shift / (trajectory::numpy_max_zero(*speed) + 10.);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn queue_relief_spends_only_the_reserve_and_fades_within_three_seconds() {
        let roomy = queue_relief(0.5, &[9.; 13], &[9.; 13], 5.3).unwrap();
        for (relief, time) in roomy.into_iter().zip(TIMES) {
            assert_eq!(relief, 0.5 * (3. - time).clamp(0., 1.));
        }
        // 0.2 m over the stop distance, then 0.3 m over the danger margin.
        assert_eq!(
            queue_relief(0.5, &[5.5; 13], &[9.; 13], 5.3).unwrap()[0],
            5.5 - 5.3
        );
        assert_eq!(
            queue_relief(0.5, &[9.; 13], &[0.8; 13], 5.3).unwrap()[0],
            0.8 - 0.5
        );
        for bad in [5.2, f64::NAN, f64::INFINITY] {
            for i in 0..13 {
                let near = TIMES[i] <= 3.;
                let mut gaps = [9.; 13];
                gaps[i] = bad;
                // Infinite room is capped by the danger margin, as in numpy.
                let blocked = bad.is_nan() || (bad == 5.2 && near);
                assert_eq!(
                    queue_relief(0.5, &gaps, &[9.; 13], 5.3).is_none(),
                    blocked,
                    "{bad} {i}"
                );
                assert_eq!(
                    queue_reserve(&gaps, &[9.; 13], 5.3),
                    !(blocked || bad.is_infinite()),
                    "{bad} {i}"
                );
                let mut danger = [9.; 13];
                danger[i] = 0.4;
                assert_eq!(queue_reserve(&[9.; 13], &danger, 5.3), !near, "{i}");
                assert_eq!(
                    queue_relief(0.5, &[9.; 13], &danger, 5.3).is_none(),
                    near,
                    "{i}"
                );
            }
        }
        assert!(queue_reserve(&[5.3; 13], &[0.5; 13], 5.3));
        assert!(queue_relief(0.5, &[5.3; 13], &[9.; 13], 5.3).is_none());
    }
}
