use super::{
    obstacles::Obstacles, trajectory, Input, LongitudinalMpc, MpcSource, PlannerMode, TIMES,
};
use crate::gap_recovery::{GapForecast, GapSample};
use openpilot_control_policy::math::{clip, maximum, minimum};

/// The share of the following distance that the solver keeps as its limit, and the most of it
/// behind a moving lead that comes closer.
pub(super) const LEAD_DANGER: f64 = 0.8;
const MOVING_LEAD_DANGER: f64 = 0.9;

/// Seconds of the predicted path that the rolling relief must keep in reserve.
const QUEUE_HORIZON: f64 = 3.;

/// The solver compares gap + E with factor * S, where E is the stopping distance of the lead, so
/// 0.8 lets much more than a fifth of the real gap S - E go behind a moving lead. Adding
/// (1 - factor) * E / S keeps 80 % of that gap. Fades in with the measured closing speed and with
/// the time as the lead, and leaves every stage alone that another obstacle or a relief decides.
fn danger_factors(
    input: &Input<'_>,
    source: MpcSource,
    rows: &[[f64; 4]; 13],
    physical: &[[f64; 2]; 13],
    trajectory: &[[f64; 2]; 13],
    safe: &[f64; 13],
) -> [f64; 13] {
    let lead = &input.radar.lead_one;
    if !(input.moving_lead_enabled
        && !input.reset
        && !input.carrot.lane_change_active
        && input.tesla_stop_distance.is_none()
        && source == MpcSource::Lead0
        && input.track_frames[0] >= 3
        && lead.status
        && lead.radar
        && lead.radar_track_id >= 0
        && lead.v_lead > 0.
        && lead.v_lead.is_finite()
        && lead.v_rel < 0.
        && lead.v_rel.is_finite()
        // Beside our path it is leaving, or it is a car of the next lane.
        && lead.d_path.abs() <= 1.)
    {
        return [LEAD_DANGER; 13];
    }
    let trust = minimum(input.track_frames[0] as f64 / trajectory::TRUST_FRAMES, 1.);
    let closing = clip((-lead.v_rel - 0.1) / 0.7, 0., 1.) * trust;
    std::array::from_fn(|i| {
        let ratio = trajectory::stopped_equivalence(trajectory[i][1]) / safe[i];
        let primary =
            rows[i][0] == physical[i][0] && rows[i][1..].iter().all(|other| rows[i][0] < *other);
        if !primary || trajectory[i][1] <= 0. || safe[i] <= 0. || !ratio.is_finite() {
            return LEAD_DANGER;
        }
        let increase = minimum((1. - LEAD_DANGER) * ratio, MOVING_LEAD_DANGER - LEAD_DANGER);
        LEAD_DANGER + closing * increase
    })
}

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
        if mode == PlannerMode::Acc {
            let safe = predicted_speed.map(|speed| {
                trajectory::safe_distance(
                    speed,
                    following,
                    input.carrot.comfort_brake,
                    input.carrot.config.stop_distance,
                )
            });
            let factors = danger_factors(
                input,
                self.source,
                &obstacles.rows,
                physical,
                &trajectories[0],
                &safe,
            );
            for (row, factor) in self.parameters.iter_mut().zip(factors) {
                row[5] = factor;
            }
        }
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
                    - self.parameters[i][5]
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
    fn only_a_closing_moving_lead_that_decides_the_stage_tightens_the_limit() {
        use crate::{
            carrot::CarrotPlanner, lead::Lead, longitudinal_mpc::Reference, parameters::Parameters,
            radar::Radar, stop_go_assist::Hook, types::Personality, Error,
        };
        struct Settings;
        impl Parameters for Settings {
            fn integer(&mut self, _: &'static str) -> Result<i32, Error> {
                Ok(0)
            }
            fn float(&mut self, _: &'static str) -> Result<f64, Error> {
                Ok(0.)
            }
        }
        struct Scene<'a> {
            input: Input<'a>,
            lead: Lead,
            source: MpcSource,
            rows: [[f64; 4]; 13],
            speed: f64,
            safe: f64,
        }
        // A lead at 15 m/s (E = 45 m) behind which S is 80 m: 0.2 * 45 / 80 is over the cap.
        let factors = |change: fn(&mut Scene<'_>)| {
            let mut carrot = CarrotPlanner::new(&mut Settings).unwrap();
            let radar = Radar::default();
            let mut scene = Scene {
                input: Input {
                    carrot: &mut carrot,
                    radar: &radar,
                    reset: false,
                    cruise: 20.,
                    reference: Reference {
                        x: [0.; 13],
                        speed: [0.; 13],
                        acceleration: [0.; 13],
                        jerk: [0.; 13],
                    },
                    personality: Personality::Standard,
                    previous_accel_constraint: true,
                    change_cost_starting: 10.,
                    response_enabled: false,
                    gap_enabled: true,
                    track_frames: [60, 0],
                    measured_acceleration: 0.,
                    cutout_enabled: true,
                    moving_lead_enabled: true,
                    tesla_stop_distance: None,
                    rolling_relief: 0.,
                    assist: Hook {
                        mode: 0,
                        stop_strength: 0,
                        start_strength: 0,
                        blocked: true,
                        lead_one_only: true,
                        signal_stop: false,
                        lead: &radar.lead_one,
                        v_ego: 0.,
                        a_target: 0.,
                        stop_distance: 6.,
                        v_cruise: 0.,
                        since_standstill: 0.,
                        track_stable: false,
                    },
                },
                lead: Lead {
                    status: true,
                    radar: true,
                    radar_track_id: 7,
                    v_lead: 15.,
                    v_rel: -1.,
                    ..Lead::default()
                },
                source: MpcSource::Lead0,
                rows: [[70., 90., 90., 90.]; 13],
                speed: 15.,
                safe: 80.,
            };
            change(&mut scene);
            let radar = Radar {
                lead_one: scene.lead,
                ..Radar::default()
            };
            let input = Input {
                radar: &radar,
                ..scene.input
            };
            danger_factors(
                &input,
                scene.source,
                &scene.rows,
                &[[70., 90.]; 13],
                &[[25., scene.speed]; 13],
                &[scene.safe; 13],
            )
        };
        let near = |all: [f64; 13], value: f64| {
            assert!(all.iter().all(|f| (f - value).abs() < 1e-12), "{all:?}");
        };
        near(factors(|_| ()), 0.9);
        near(factors(|s| s.input.track_frames[0] = 30), 0.85);
        near(factors(|s| s.input.track_frames[0] = 600), 0.9);
        near(factors(|s| s.lead.d_path = -1.), 0.9);
        near(factors(|s| s.lead.v_rel = -0.45), 0.85);
        near(factors(|s| s.lead.v_rel = -0.1), 0.8);
        near(factors(|s| (s.speed, s.safe) = (5., 50.)), 0.82);
        let unchanged: [fn(&mut Scene<'_>); 24] = [
            |s| s.input.moving_lead_enabled = false,
            |s| s.input.reset = true,
            |s| s.input.carrot.lane_change_active = true,
            |s| s.input.tesla_stop_distance = Some(30.),
            |s| s.source = MpcSource::Cruise,
            |s| s.input.track_frames[0] = 2,
            |s| s.lead.status = false,
            |s| s.lead.radar = false,
            |s| s.lead.radar_track_id = -1,
            |s| s.lead.v_lead = 0.,
            |s| s.lead.v_lead = f64::NAN,
            |s| s.lead.v_rel = 0.5,
            |s| s.lead.v_rel = f64::NEG_INFINITY,
            |s| s.lead.d_path = 1.1,
            |s| s.lead.d_path = -1.1,
            |s| s.lead.d_path = f64::NAN,
            |s| s.speed = 0.,
            |s| s.speed = f64::NAN,
            |s| s.safe = 0.,
            |s| s.safe = f64::NAN,
            // A cutout relief, then a second lead or a signal that decides, or ties.
            |s| s.rows = [[71., 90., 90., 90.]; 13],
            |s| s.rows = [[70., 69., 90., 90.]; 13],
            |s| s.rows = [[70., 90., 90., 70.]; 13],
            |s| s.rows = [[70., f64::NAN, 90., 90.]; 13],
        ];
        for (index, change) in unchanged.into_iter().enumerate() {
            assert_eq!(factors(change), [0.8; 13], "condition {index}");
        }
        // Stage by stage.
        let mut expected = [0.9; 13];
        expected[4] = 0.8;
        let one = factors(|s| s.rows[4][3] = 60.);
        assert!(one.iter().zip(expected).all(|(a, b)| (a - b).abs() < 1e-12));
    }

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
