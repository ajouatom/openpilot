use super::{trajectory, Input, LongitudinalMpc, MpcSource, PlannerMode, TIMES};
use crate::{
    carrot::CarrotPlanner,
    lead_obstacles::{cutout_relief, FollowGeometry},
    radar::Radar,
    traffic_stop, Error,
};
use openpilot_control_policy::math::clip;

pub(super) struct Obstacles {
    pub rows: [[f64; 4]; 13],
    pub columns: usize,
    signal: Option<(f64, f64)>,
}

impl Obstacles {
    // All columns compete in the lead-gap frame. Only this comparison
    // coordinate can be negative, never the physical signal distance.
    fn set_traffic(&mut self, target: (f64, f64), lead_gap: f64) -> f64 {
        let (distance, gap) = target;
        self.signal = (gap != lead_gap).then_some(target);
        if self.signal.is_some() {
            distance + (lead_gap - gap)
        } else {
            distance
        }
    }

    pub(super) fn solver_target(&self, stage: usize, lead_gap: f64) -> (f64, f64) {
        let row = &self.rows[stage][..self.columns];
        if let Some(signal) = self.signal {
            // The cost subtracts the entire gap but the safety constraint
            // subtracts only danger_factor * gap. Both need the original pair.
            if trajectory::argmin(row) == 3 {
                return signal;
            }
        }
        (trajectory::numpy_min(row), lead_gap)
    }
}

fn traffic_target(
    stop: f64,
    cruise: f64,
    adjustment: f64,
    lead_gap: f64,
    signal_gap: Option<f64>,
    tesla_stop: Option<f64>,
    approaching: bool,
) -> Result<(f64, f64), Error> {
    // A Tesla endpoint already includes its stop buffer and shares the E2E column.
    if let Some(distance) = tesla_stop {
        let traffic = traffic_stop::obstacle_distance(stop, cruise, adjustment)?;
        return Ok((traffic.min(distance + lead_gap), lead_gap));
    }
    traffic_stop::signal_obstacle(
        stop,
        cruise,
        adjustment,
        lead_gap,
        signal_gap.filter(|_| approaching),
    )
}

/// The room that a lane change gives away in front of the lead it leaves.
fn leaving_relief(
    carrot: &CarrotPlanner,
    radar: &Radar,
    speed: f64,
    planned: &[f64; 13],
    follow: f64,
) -> [f64; 13] {
    let config = &carrot.config;
    let beside = if carrot.leaving.direction() == -1 {
        &radar.lead_left
    } else {
        &radar.lead_right
    };
    let beside = beside.status.then(|| trajectory::lead(beside, speed, 0).0);
    carrot.leaving.relief(
        config.lane_change_ratio,
        &trajectory::lead(&radar.lead_one, speed, 0).0,
        beside.as_ref(),
        planned,
        config.stop_distance,
        |speed| {
            trajectory::safe_distance(speed, follow, carrot.comfort_brake, config.stop_distance)
        },
    )
}

impl LongitudinalMpc {
    pub(super) fn obstacles(
        &mut self,
        input: &mut Input<'_>,
        mode: PlannerMode,
        cruise: f64,
        stop_x: f64,
        physical: &[[f64; 2]; 13],
        follow: f64,
    ) -> Result<Obstacles, Error> {
        let mut result = Obstacles {
            rows: [[0.; 4]; 13],
            signal: None,
            columns: if mode == PlannerMode::Acc { 4 } else { 2 },
        };
        match mode {
            PlannerMode::Acc => {
                let mut integral = 0.;
                let mut previous = 0.;
                let cruise_obstacles: [f64; 13] = std::array::from_fn(|i| {
                    let lower = self.initial[1] + (TIMES[i] * self.cruise_minimum_accel * 1.05);
                    let upper = self.initial[1] + (TIMES[i] * self.maximum_accel * 1.05);
                    let speed = clip(cruise, lower, upper);
                    integral += (TIMES[i] - previous) * speed;
                    previous = TIMES[i];
                    integral
                        + trajectory::safe_distance(
                            speed,
                            follow,
                            input.carrot.comfort_brake,
                            input.carrot.config.stop_distance,
                        )
                });
                let adjustment = traffic_stop::distance_adjust(
                    input.carrot.config.traffic_stop_adjust,
                    self.initial[1],
                    input.carrot.traffic_stop_model_lead_offset,
                );
                let tesla_stop = input
                    .tesla_stop_distance
                    .filter(|d| !input.reset && d.is_finite() && (0. ..255.).contains(d));
                let lead_gap = input.carrot.config.stop_distance;
                let target = traffic_target(
                    stop_x,
                    cruise_obstacles[0],
                    adjustment,
                    lead_gap,
                    input.carrot.signal_gap,
                    tesla_stop,
                    !input.reset && self.initial[1] > 0.1,
                )?;
                let traffic = result.set_traffic(target, lead_gap);
                let mut relief = [0.; 13];
                if input.cutout_enabled && !input.reset {
                    if input.carrot.lane_change_active {
                        relief = leaving_relief(
                            input.carrot,
                            input.radar,
                            self.initial[1],
                            &self.planned_speeds(),
                            follow,
                        );
                    } else {
                        relief = cutout_relief(
                            &input.radar.lead_one,
                            FollowGeometry {
                                speed: self.initial[1],
                                follow_time: follow,
                                stop_distance: input.carrot.config.stop_distance,
                            },
                            &TIMES,
                        );
                    }
                }
                for i in 0..13 {
                    result.rows[i] = [
                        physical[i][0] + relief[i],
                        physical[i][1],
                        cruise_obstacles[i],
                        traffic,
                    ];
                }
                self.source = [
                    MpcSource::Lead0,
                    MpcSource::Lead1,
                    MpcSource::Cruise,
                    MpcSource::E2e,
                ][trajectory::argmin(&result.rows[0])];
                if cruise == 0. && self.source == MpcSource::Cruise {
                    for row in &mut self.parameters {
                        row[0] = -input.carrot.config.navigation_decel;
                    }
                }
                input.reference.x.fill(0.);
                input.reference.speed.fill(0.);
                input.reference.acceleration.fill(0.);
                input.reference.jerk.fill(0.);
                self.danger_factor = 0.8;
                for row in &mut self.parameters {
                    row[5] = self.danger_factor;
                }
            }
            PlannerMode::Blended => {
                for row in &mut self.parameters {
                    row[5] = 1.;
                }
                let origin = input.reference.x[0];
                let mut position = origin;
                for i in 0..13 {
                    result.rows[i][..2].copy_from_slice(&physical[i]);
                    let target = TIMES[i] * clip(cruise, self.initial[1] - 2., 1e3) + origin;
                    if i > 0 {
                        position += ((input.reference.speed[i] + input.reference.speed[i - 1])
                            / 2.)
                            * (TIMES[i] - TIMES[i - 1]);
                    }
                    if i == 1 {
                        self.source = if position < target {
                            MpcSource::E2e
                        } else {
                            MpcSource::Cruise
                        };
                    }
                    input.reference.x[i] = trajectory::numpy_min(&[position, target]);
                }
            }
        }
        Ok(result)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{lead::Lead, parameters::Parameters};

    #[test]
    fn a_lane_change_asks_the_car_ahead_on_its_own_side() -> Result<(), Error> {
        struct Settings;
        impl Parameters for Settings {
            fn integer(&mut self, _: &'static str) -> Result<i32, Error> {
                Ok(0)
            }
            fn float(&mut self, _: &'static str) -> Result<f64, Error> {
                Ok(0.)
            }
        }
        let car = |d_rel, v_lead| Lead {
            status: true,
            radar: true,
            d_rel,
            v_lead,
            v_rel: v_lead - 28.,
            ..Lead::default()
        };
        let mut carrot = CarrotPlanner::new(&mut Settings)?;
        carrot.config.lane_change_ratio = 0.6;
        let beside = |lead_left, lead_right| Radar {
            lead_one: car(60., 23.),
            lead_left,
            lead_right,
            ..Radar::default()
        };
        let (none, slow) = (Lead::default(), car(40., 20.));
        for (direction, own, other) in [
            (-1, beside(slow, none), beside(none, slow)),
            (1, beside(none, slow), beside(slow, none)),
        ] {
            carrot.leaving = Default::default();
            carrot.leaving.update(1., direction, 28., &own.lead_one);
            let relief = |radar: &Radar| leaving_relief(&carrot, radar, 28., &[28.; 13], 0.95);
            let open = relief(&beside(none, none));
            assert!(open[6] > 1.);
            assert_eq!(relief(&other), open);
            assert_eq!(relief(&own), [0.; 13]);
        }
        Ok(())
    }

    #[test]
    fn signal_cost_and_safety_constraint_use_the_same_gap_only_when_selected() -> Result<(), Error>
    {
        for stop in [1., 9.65, 51.5, 58.] {
            for gap in [3., 4., 6.] {
                let expected = traffic_stop::obstacle_distance(stop, 80. + gap, -1.5)?;
                for lead in [2., 4., 6.] {
                    let mut obstacles = Obstacles {
                        rows: [[100.; 4]; 13],
                        columns: 4,
                        signal: None,
                    };
                    let target =
                        traffic_target(stop, 80. + lead, -1.5, lead, Some(gap), None, true)?;
                    let column = obstacles.set_traffic(target, lead);
                    obstacles.rows[0][3] = column;
                    let (x, selected) = obstacles.solver_target(0, lead);
                    assert_eq!((x, selected), (expected, gap));
                    for factor in [1., 0.8] {
                        let margin = x - factor * trajectory::safe_distance(7., 1.5, 2.5, selected);
                        let reference =
                            expected - factor * trajectory::safe_distance(7., 1.5, 2.5, gap);
                        assert_eq!(margin, reference);
                    }
                    // A tie belongs to the earlier column, even during a handover.
                    for index in 0..3 {
                        obstacles.rows[1] = [100., 100., 100., column];
                        obstacles.rows[1][index] = column;
                        assert_eq!(obstacles.solver_target(1, lead), (column, lead));
                        obstacles.rows[1][index] = column - 1.;
                        assert_eq!(obstacles.solver_target(1, lead), (column - 1., lead));
                    }
                }
            }
        }
        Ok(())
    }

    #[test]
    fn linked_gap_preserves_the_legacy_minimum_and_gap() -> Result<(), Error> {
        let mut obstacles = Obstacles {
            rows: [[100.; 4]; 13],
            columns: 4,
            signal: None,
        };
        for stop in [1., 25., 51.5, 58., 110.] {
            let old = traffic_stop::obstacle_distance(stop, 84., -1.5)?;
            let target = traffic_target(stop, 84., -1.5, 4., None, None, true)?;
            let column = obstacles.set_traffic(target, 4.);
            for lead in [2., 100., f64::NAN] {
                obstacles.rows[0] = [lead, 100., 84., column];
                let (x, gap) = obstacles.solver_target(0, 4.);
                assert_eq!(
                    x.to_bits(),
                    trajectory::numpy_min(&[lead, 100., 84., old]).to_bits()
                );
                assert_eq!(gap, 4.);
            }
        }
        Ok(())
    }

    #[test]
    fn tesla_and_inactive_approaches_retain_the_linked_gap() -> Result<(), Error> {
        for approaching in [false, true] {
            for distance in [2., 90.] {
                let target =
                    traffic_target(25., 84., -1.5, 4., Some(3.), Some(distance), approaching)?;
                assert_eq!(target, (23.5_f64.min(distance + 4.), 4.));
            }
        }
        assert_eq!(
            traffic_target(25., 84., -1.5, 4., Some(3.), None, false)?,
            (23.5, 4.)
        );
        Ok(())
    }
}
