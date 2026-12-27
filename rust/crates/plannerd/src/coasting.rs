use openpilot_control_policy::math::{maximum, minimum};
use serde::Deserialize;

#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CoastingInput {
    pub enabled: bool,
    /// Cruise is off or starts over in this cycle.
    pub restart: bool,
    pub speed: f64,
    pub percent: f64,
    pub set_speed: f64,
    pub target: f64,
    pub external_limit: f64,
    pub dt: f64,
}

#[derive(Debug, Default)]
pub struct CruiseCoastingPlan {
    target: f64,
    set_speed: f64,
    percent: f64,
    stable_time: f64,
    /// Kept through `reset`, like `slowing`: a car ahead or a camera ends the
    /// coasting, not what the driver asked for.
    asked: f64,
    /// The set speed was lowered and the car is not down at it yet.
    slowing: bool,
}

impl CruiseCoastingPlan {
    pub fn reset(&mut self) {
        *self = Self {
            asked: self.asked,
            slowing: self.slowing,
            ..Self::default()
        };
    }

    pub fn update(&mut self, input: &CoastingInput) -> f64 {
        let percent = if input.percent.is_finite() {
            minimum(10., maximum(0., input.percent)).trunc()
        } else {
            0.
        };
        self.slowing = !input.restart
            && input.speed > input.target
            && (self.slowing || input.set_speed < self.asked - 0.001);
        self.asked = input.set_speed;
        if !input.enabled
            || self.slowing
            || percent == 0.
            || ![
                input.set_speed,
                input.target,
                input.external_limit,
                input.dt,
            ]
            .iter()
            .all(|value| value.is_finite())
            || input.target <= 10. / 3.6
            || input.dt <= 0.
        {
            self.reset();
            return 0.;
        }
        let changed = percent != self.percent || (input.set_speed - self.set_speed).abs() > 0.001;
        let reference = if changed { input.target } else { self.target };
        if input.external_limit <= maximum(input.target, reference) * (1. + percent / 100.) {
            self.reset();
            return 0.;
        }
        if changed {
            self.target = input.target;
            self.set_speed = input.set_speed;
            self.percent = percent;
            self.stable_time = 0.;
        } else {
            self.stable_time = minimum(1., self.stable_time + input.dt);
        }
        if self.stable_time >= 1. {
            self.target
        } else {
            0.
        }
    }

    pub const fn stable_time(&self) -> f64 {
        self.stable_time
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_control_policy::math::clip;

    const DT: f64 = 0.05;

    /// The planner's part on a road: the speed follows the set speed at up to
    /// 1 m/s2, or stays where it is while coasting eases the braking.
    struct Road {
        plan: CruiseCoastingPlan,
        input: CoastingInput,
    }

    impl Road {
        fn at(kph: f64) -> Self {
            let mut road = Self {
                plan: CruiseCoastingPlan::default(),
                input: CoastingInput {
                    enabled: true,
                    restart: false,
                    speed: kph / 3.6,
                    percent: 10.,
                    set_speed: kph,
                    target: kph / 3.6,
                    external_limit: 250. / 3.6,
                    dt: DT,
                },
            };
            assert!(road.run(2.) > 0., "coasting is on at the set speed");
            road
        }
        fn set(&mut self, kph: f64) {
            self.input.set_speed = kph;
            self.input.target = kph / 3.6;
        }
        /// The last coasting target after this many seconds.
        fn run(&mut self, seconds: f64) -> f64 {
            let mut target = 0.;
            let mut time = 0.;
            while time < seconds {
                target = self.plan.update(&self.input);
                if target == 0. {
                    self.input.speed +=
                        clip(self.input.target - self.input.speed, -1. * DT, 1. * DT);
                }
                time += DT;
            }
            target
        }
        fn over(&self) -> f64 {
            (self.input.speed - self.input.target) * 3.6
        }
    }

    #[test]
    fn a_lower_set_speed_is_reached_before_coasting_comes_back() {
        for drop in [1., 5., 20., 40.] {
            let mut road = Road::at(100.);
            road.set(100. - drop);
            while road.over() > 0. {
                assert_eq!(road.run(DT), 0., "{drop} km/h lower, {} over", road.over());
            }
            assert!(road.run(2.) > 0., "coasting is back after {drop} km/h");
            // A hill may push the car over the set speed again.
            road.input.speed += 1.;
            assert!(road.run(2.) > 0.);
        }
    }

    #[test]
    fn presses_in_a_row_and_a_press_back_up_follow_the_last_set_speed() {
        let mut road = Road::at(100.);
        for kph in [95., 90., 85.] {
            road.set(kph);
            assert_eq!(road.run(0.5), 0.);
        }
        // Up again, still under the car: that speed is reached as well.
        road.set(90.);
        assert_eq!(road.run(1.05), 0.);
        assert!(road.over() > 0.);
        // Up to where the car is: nothing left to slow for.
        road.set(100.);
        assert!(road.run(2.) > 0.);
        // Raising alone never counts as slowing.
        road.input.speed = 111. / 3.6;
        road.set(110.);
        assert!(road.run(2.) > 0.);
    }

    #[test]
    fn a_limit_or_a_car_ahead_is_not_a_lower_set_speed() {
        let mut road = Road::at(100.);
        road.input.speed += 1.;
        // A camera or a bend: the set speed stays.
        road.input.external_limit = 80. / 3.6;
        assert_eq!(road.run(1.), 0.);
        road.input.external_limit = 250. / 3.6;
        road.input.speed = 101. / 3.6;
        assert!(road.run(1.05) > 0., "as before, a second after the limit");
        // A car ahead turns coasting off; the press under it is not forgotten.
        road.input.enabled = false;
        road.set(90.);
        road.run(1.);
        road.input.enabled = true;
        assert!(road.over() > 0.);
        assert_eq!(road.run(1.5), 0.);
        // Neither when another owner clears the plan.
        road.plan.reset();
        assert_eq!(road.run(1.05), 0.);
        // Cruise set anew at a lower speed is a new start.
        road.input.restart = true;
        road.set(70.);
        road.plan.update(&road.input);
        road.input.restart = false;
        road.input.speed = 71. / 3.6;
        assert!(road.run(1.05) > 0.);
    }

    #[test]
    fn a_set_speed_raised_on_a_roll_downhill_and_lowered_again_is_reached() {
        let mut road = Road::at(90.);
        road.input.speed = 97. / 3.6;
        // The planner clears the plan on every cycle of a roll.
        road.set(100.);
        for _ in 0..40 {
            road.plan.update(&road.input);
            road.plan.reset();
        }
        road.set(95.);
        assert_eq!(road.run(0.5), 0.);
        while road.over() > 0. {
            assert_eq!(road.run(DT), 0.);
        }
        assert!(road.run(2.) > 0.);
    }

    #[test]
    fn a_car_with_the_setting_at_zero_never_coasts() {
        let mut road = Road::at(100.);
        road.input.percent = 0.;
        for kph in [100., 80., 100., 99.] {
            road.set(kph);
            assert_eq!(road.run(3.), 0.);
        }
    }
}
