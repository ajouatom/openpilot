use super::{limits, Error};
use openpilot_cereal::car_capnp::car_control::actuators::LongControlState;
use openpilot_control_policy::math::clip;
use std::collections::VecDeque;

/// Above this speed (m/s) Carrot cruise and the engine mode never push.
pub const CARROT_SPEED: f64 = 10. / 3.6;

#[derive(Debug)]
pub struct HyundaiJerk {
    pub jerk: f64,
    pub jerk_u: f64,
    pub jerk_l: f64,
    pub band_upper: f64,
    pub band_lower: f64,
    pub carrot_cruise: u8,
    pub carrot_accel: f64,
    history: VecDeque<f64>,
    error_values: [f64; 40],
}

impl Default for HyundaiJerk {
    fn default() -> Self {
        Self {
            jerk: 0.,
            jerk_u: 0.,
            jerk_l: 0.,
            band_upper: 0.,
            band_lower: 0.,
            carrot_cruise: 1,
            carrot_accel: 0.,
            history: VecDeque::with_capacity(50),
            error_values: [0.; 40],
        }
    }
}

pub struct JerkInput {
    pub canfd: bool,
    pub state: LongControlState,
    pub accel: f64,
    pub measured_accel: f64,
    pub actuator_jerk: f64,
    pub brake: bool,
    pub gas: bool,
}

pub struct CruiseInput {
    pub decel: f64,
    pub atc_decel: f64,
    pub atc_distance: f64,
    pub carrot_cruise: i32,
    pub override_active: bool,
    /// The command already used the Carrot Cruise policy.
    pub parallax: bool,
    pub soft_hold: bool,
    pub stopping: bool,
    pub speed: f64,
    pub target_accel: f64,
    /// A car is ahead: in the engine mode the target counts too.
    pub lead: bool,
    pub accel: f64,
    pub measured_accel: f64,
    /// VirtualShiftTest: `decel` is the virtual engine's. Only this share is eased
    /// in, faster than in Carrot cruise and never from the push of a foot just
    /// lifted. A planner that wants more braking gets it at once.
    pub engine_brake: bool,
}

impl HyundaiJerk {
    pub fn make(&mut self, i: JerkInput) -> Result<(), Error> {
        let min = if i.canfd { 1. } else { 0.5 };
        self.jerk = match i.state {
            LongControlState::Stopping => min / 2. - i.measured_accel,
            LongControlState::Pid => i.actuator_jerk,
            LongControlState::Off | LongControlState::Starting => 0.,
        };
        if i.state == LongControlState::Off {
            self.jerk_u = 5.;
            self.jerk_l = 5.;
            self.band_upper = 0.;
            self.band_lower = 0.;
            self.history.clear();
            self.error_values = [0.; 40];
        } else if i.canfd {
            let active = i.state == LongControlState::Pid && !i.brake && !i.gas;
            let mut filtered = 0.;
            if active {
                if self.history.len() == 50 {
                    self.history.pop_front();
                }
                self.history.push_back(i.accel);
                let mut sustained = false;
                let mut error = 0.;
                if self.history.len() == 50 {
                    if let Some(delayed) = self.history.front() {
                        sustained =
                            *delayed < -1. && i.accel < -1. && (i.accel - delayed).abs() < 0.5;
                        if sustained {
                            error = (i.measured_accel - delayed).min(i.measured_accel - i.accel);
                        }
                    }
                }
                if sustained && self.jerk <= 0.1 && error > 0. {
                    self.error_values.rotate_left(1);
                    self.error_values[39] = error;
                    filtered = source_float_sum(&self.error_values) / 40.;
                } else {
                    self.error_values = [0.; 40];
                }
            } else {
                self.history.clear();
                self.error_values = [0.; 40];
            }
            [self.jerk_u, self.jerk_l] = limits::jerk_limits(i.accel, self.jerk, filtered)?;
            self.band_upper = 0.;
            self.band_lower = 0.;
        } else {
            let up = self.jerk * 2.;
            let down = -self.jerk * 4.;
            self.jerk_u = if up > min { up.min(5.) } else { min };
            self.jerk_l = if down > 1. { down.min(5.) } else { 1. };
            self.band_upper = clip(0.9 + i.accel * 0.2, 0., 1.2);
            self.band_lower = clip(0.8 + i.accel * 0.2, 0., 1.2);
        }
        Ok(())
    }

    pub fn check_cruise(&mut self, i: CruiseInput) {
        let decel = if i.atc_decel >= 0. && i.atc_distance > 0. && i.atc_distance < 500. {
            i.decel.max(i.atc_decel)
        } else {
            i.decel
        };
        self.carrot_cruise = 0;
        if i.carrot_cruise > 0
            && !i.override_active
            && !i.parallax
            && !i.soft_hold
            && !i.stopping
            && i.speed > CARROT_SPEED
        {
            if decel < 0. {
                if i.target_accel > -0.1 || i.accel > -0.1 {
                    self.carrot_cruise = 1;
                    self.carrot_accel = 0.;
                }
            } else {
                self.carrot_cruise = 2;
                self.carrot_accel = if i.engine_brake {
                    // Slowed by the engine the car falls behind the speed of the plan. That
                    // error is in accel and hides braking: what was sent was 0.3 m/s2 or more
                    // weaker than the target for 12 of the 183 s in which the plan wanted over
                    // 0.7 (12-22 to 12-24). Behind a car the target counts like the engine,
                    // eased in as well: one that comes into view is no jolt. With nothing
                    // ahead it would brake for limits and lights that turn green.
                    let wanted = if i.lead { i.target_accel } else { 0. };
                    let eased = (-decel * 0.01)
                        .min(wanted)
                        .max(self.carrot_accel.min(0.) - 0.03);
                    i.accel.min(eased)
                } else {
                    i.accel.min(-decel * 0.01).max(self.carrot_accel - 0.01)
                };
            }
        }
        if self.carrot_cruise == 0 {
            self.carrot_accel = i.measured_accel;
        }
    }
}

pub fn source_float_sum(values: &[f64]) -> f64 {
    let mut total = 0f64;
    let mut correction = 0f64;
    for value in values {
        let next = total + value;
        correction += if total.abs() >= value.abs() {
            (total - next) + value
        } else {
            (value - next) + total
        };
        total = next;
    }
    if correction != 0. && correction.is_finite() {
        total + correction
    } else {
        total
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// test_jerk.py: a Parallax command already used the Carrot Cruise policy.
    #[test]
    fn a_parallax_command_is_not_slowed_twice() {
        for (parallax, expected) in [(false, 2), (true, 0), (false, 2)] {
            let mut jerk = HyundaiJerk::default();
            jerk.check_cruise(CruiseInput {
                decel: 50.,
                atc_decel: -1.,
                atc_distance: 0.,
                carrot_cruise: 1,
                override_active: false,
                parallax,
                soft_hold: false,
                stopping: false,
                speed: 15.,
                target_accel: 0.,
                lead: false,
                accel: 0.3,
                measured_accel: 0.1,
                engine_brake: false,
            });
            assert_eq!(jerk.carrot_cruise, expected);
        }
    }

    /// The accelerations sent for a planner's, 10 ms each, from `start` on.
    fn sent(engine_brake: bool, start: f64, planner: &[f64]) -> Vec<f64> {
        let mut jerk = HyundaiJerk {
            carrot_accel: start,
            ..HyundaiJerk::default()
        };
        let run = |&accel: &f64| {
            jerk.check_cruise(CruiseInput {
                decel: 50.,
                atc_decel: -1.,
                atc_distance: 0.,
                carrot_cruise: 1,
                override_active: false,
                parallax: false,
                soft_hold: false,
                stopping: false,
                speed: 15.,
                target_accel: accel,
                lead: false,
                accel,
                measured_accel: 0.,
                engine_brake,
            });
            assert_eq!(jerk.carrot_cruise, 2);
            jerk.carrot_accel
        };
        planner.iter().map(run).collect()
    }
    fn near(sent: &[f64], expected: &[f64]) -> bool {
        sent.len() == expected.len() && sent.iter().zip(expected).all(|(a, b)| (a - b).abs() < 1e-9)
    }

    #[test]
    fn the_engine_brake_eases_in_but_never_holds_the_planner_back() {
        // Foot just lifted at +0.8 m/s2, the planner would speed up: 3 m/s3.
        let eased = sent(true, 0.8, &[1.; 20]);
        assert!(near(&eased[..3], &[-0.03, -0.06, -0.09]), "{eased:?}");
        assert!(near(&eased[16..], &[-0.5; 4]), "{eased:?}");
        // More than the engine: in the first cycle, whatever went before.
        for start in [0.8, 0., -0.5] {
            let hard = sent(true, start, &[-3., -3., 0., 0.]);
            assert!(near(&hard, &[-3., -3., -0.5, -0.5]), "{start} {hard:?}");
        }
        // Less than the engine but more than it has reached yet.
        let light = sent(true, 0., &[-0.3; 10]);
        assert!(near(&light[..2], &[-0.3, -0.33]) && near(&light[8..], &[-0.5; 2]));
    }

    /// The two lines this formula had before the engine mode.
    #[test]
    fn carrot_cruise_itself_is_as_it_was() {
        let planner = [1., -0.2, -3., -3., 0., 0.4, -0.7];
        let mut last = 0.8_f64;
        let expected: Vec<_> = planner
            .iter()
            .map(|accel: &f64| {
                last = accel.min(-50. * 0.01).max(last - 0.01);
                last
            })
            .collect();
        assert_eq!(sent(false, 0.8, &planner), expected);
    }
}
