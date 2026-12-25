use openpilot_control_policy::math::{maximum, minimum};

/// The outside cap counts as it will be in this many seconds while it comes
/// down (a camera, a curve or a bump ahead).
const CAP_AHEAD: f64 = 3.;
/// The set gap to a car ahead must still be there after this many seconds: to
/// gain speed, and to roll back.
const CLEAR: [f64; 2] = [12., 6.];

#[derive(Clone, Copy, Debug)]
pub struct CoastingInput {
    pub enabled: bool,
    /// Only the set speed asks for less speed.
    pub own: bool,
    /// No curve, turn or lane change is in the way of more speed.
    pub free: bool,
    pub percent: f64,
    pub set_speed: f64,
    pub target: f64,
    pub speed: f64,
    pub external_limit: f64,
    pub dt: f64,
}

/// `target` 0 leaves the planner's command. Otherwise the car may roll back to
/// that speed (m/s) and, with `percent` above 0, gain that much over it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Coasting {
    pub target: f64,
    pub percent: i32,
}

#[derive(Debug, Default)]
pub struct CruiseCoastingPlan {
    set_speed: f64,
    percent: f64,
    /// The car has come down to this set speed. Until then the driver has just
    /// asked for less speed.
    reached: bool,
    external: f64,
    /// How fast the outside cap comes down (m/s2, at most 0), over a second. A
    /// cap that jumps about, as a curve estimate does, counts as coming down.
    fall: f64,
    stable_time: f64,
    lost_time: f64,
}

impl CruiseCoastingPlan {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// `clear`: at this speed the set gap to the cars ahead stays for so many
    /// seconds.
    pub fn update(&mut self, input: &CoastingInput, clear: impl Fn(f64, f64) -> bool) -> Coasting {
        let percent = if input.percent.is_finite() {
            minimum(10., maximum(0., input.percent)).trunc()
        } else {
            0.
        };
        if !input.enabled
            || percent == 0.
            || ![
                input.set_speed,
                input.target,
                input.speed,
                input.external_limit,
                input.dt,
            ]
            .iter()
            .all(|value| value.is_finite())
            || input.target <= 10. / 3.6
            || input.dt <= 0.
        {
            self.reset();
            return Coasting::default();
        }
        if percent != self.percent || (input.set_speed - self.set_speed).abs() > 0.001 {
            *self = Self {
                set_speed: input.set_speed,
                percent,
                reached: self.reached && input.set_speed > self.set_speed,
                external: input.external_limit,
                ..Self::default()
            };
        }
        self.reached |= input.speed <= input.target * 1.01;
        let change = minimum(0., (input.external_limit - self.external) / input.dt);
        self.fall += minimum(1., input.dt) * (change - self.fall);
        self.external = input.external_limit;

        let ceiling = input.target * (1. + percent / 100.);
        // 1 km/h under the outside cap, so that it is never passed.
        let limit = input.external_limit - 1. / 3.6;
        let top = minimum(ceiling, limit + CAP_AHEAD * self.fall);
        let room = maximum(0., ((top / input.target - 1.) * 100. + 1e-6).floor());
        let free = input.own
            && input.free
            && room >= 1.
            && clear(input.target * (1. + room / 100.), CLEAR[0]);
        // A lead that shows for a moment does not start the second again.
        if free {
            self.stable_time = minimum(1., self.stable_time + input.dt);
            self.lost_time = 0.;
        } else {
            self.lost_time += input.dt;
            if self.lost_time > 1. {
                self.stable_time = 0.;
            }
        }
        if !(input.own
            && self.reached
            && input.speed <= minimum(ceiling, limit) * 1.01
            && clear(input.speed, CLEAR[1]))
        {
            return Coasting::default();
        }
        Coasting {
            target: input.target,
            percent: if free && self.stable_time >= 1. {
                room as i32
            } else {
                0
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 72 km/h set and driven, 10 % allowed, no cap.
    fn input() -> CoastingInput {
        CoastingInput {
            enabled: true,
            own: true,
            free: true,
            percent: 10.,
            set_speed: 72.,
            target: 20.,
            speed: 20.,
            external_limit: 250. / 3.6,
            dt: 0.05,
        }
    }
    fn run(plan: &mut CruiseCoastingPlan, input: &CoastingInput, frames: u32) -> Coasting {
        let mut out = Coasting::default();
        for _ in 0..frames {
            out = plan.update(input, |_, _| true);
        }
        out
    }
    const ROLL_BACK: Coasting = Coasting {
        target: 20.,
        percent: 0,
    };
    const FULL: Coasting = Coasting {
        target: 20.,
        percent: 10,
    };

    #[test]
    fn a_lead_that_shows_for_a_moment_does_not_start_the_second_again() {
        let mut plan = CruiseCoastingPlan::default();
        assert_eq!(run(&mut plan, &input(), 19), ROLL_BACK);
        assert_eq!(run(&mut plan, &input(), 2), FULL);
        for (frames, after) in [(8, FULL), (12, ROLL_BACK)] {
            for _ in 0..frames {
                // Close enough to matter at the top speed only.
                assert_eq!(plan.update(&input(), |speed, _| speed < 21.), ROLL_BACK);
                assert_eq!(plan.update(&input(), |_, _| false), Coasting::default());
            }
            assert_eq!(run(&mut plan, &input(), 1), after);
            run(&mut plan, &input(), 20);
        }
        let curve = CoastingInput {
            free: false,
            ..input()
        };
        assert_eq!(run(&mut plan, &curve, 1), ROLL_BACK);
        let lead = CoastingInput {
            own: false,
            ..input()
        };
        assert_eq!(run(&mut plan, &lead, 1), Coasting::default());
    }

    #[test]
    fn a_lower_set_speed_brakes_as_before_until_the_car_is_there() {
        let mut plan = CruiseCoastingPlan::default();
        run(&mut plan, &input(), 40);
        let mut lower = CoastingInput {
            set_speed: 68.4,
            target: 19.,
            ..input()
        };
        assert_eq!(run(&mut plan, &lower, 60), Coasting::default());
        lower.speed = 19.1;
        let there = run(&mut plan, &lower, 1);
        assert_eq!((there.target, there.percent), (19., 10));
        // A higher one goes on.
        let higher = CoastingInput {
            set_speed: 72.,
            target: 20.,
            speed: 20.5,
            ..lower
        };
        assert_eq!(run(&mut plan, &higher, 1), ROLL_BACK);
        // A pedal, a stop or a new engagement starts from nothing.
        run(
            &mut plan,
            &CoastingInput {
                enabled: false,
                ..lower
            },
            1,
        );
        lower.speed = 20.;
        assert_eq!(run(&mut plan, &lower, 60), Coasting::default());
    }

    #[test]
    fn an_outside_cap_lowers_the_ceiling_and_is_never_passed() {
        for (cap, percent) in [(80., 9), (76.5, 4), (73.5, 0), (72.5, 0)] {
            let mut plan = CruiseCoastingPlan::default();
            let capped = CoastingInput {
                external_limit: cap / 3.6,
                ..input()
            };
            let out = run(&mut plan, &capped, 40);
            assert_eq!(out.percent, percent, "{cap}");
            assert!(20. * (1. + f64::from(out.percent) / 100.) <= (cap - 1.).max(72.) / 3.6);
            // Over the cap the planner brakes.
            let over = CoastingInput {
                speed: (cap + 0.5) / 3.6,
                ..capped
            };
            assert_eq!(run(&mut plan, &over, 1), Coasting::default(), "{cap}");
        }
        // A camera ahead: the cap comes down by 3 km/h a second from 110 km/h. The
        // car stops gaining before the cap is down at the speed it could have.
        let mut plan = CruiseCoastingPlan::default();
        run(&mut plan, &input(), 40);
        let mut last = 0.;
        for frame in 0..400 {
            let cap = 110. - 0.15 * f64::from(frame);
            let falling = CoastingInput {
                external_limit: cap / 3.6,
                ..input()
            };
            if plan.update(&falling, |_, _| true).percent > 0 {
                last = cap;
            }
        }
        assert!((79. ..88.).contains(&last), "{last}");
    }

    #[test]
    fn a_bad_value_or_a_zero_setting_leaves_the_planner_alone() {
        let mut plan = CruiseCoastingPlan::default();
        for bad in [
            CoastingInput {
                percent: 0.,
                ..input()
            },
            CoastingInput {
                percent: f64::NAN,
                ..input()
            },
            CoastingInput {
                speed: f64::NAN,
                ..input()
            },
            CoastingInput {
                external_limit: f64::NAN,
                ..input()
            },
            CoastingInput {
                target: 2.,
                ..input()
            },
        ] {
            run(&mut plan, &input(), 40);
            assert_eq!(run(&mut plan, &bad, 40), Coasting::default());
        }
    }
}
