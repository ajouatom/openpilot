//! `CruiseCoastingPercent`: let the car roll downhill over the set speed.
//!
//! The IONIQ 5 PE follows an acceleration request on any slope, so a request of
//! 0 holds the speed, downhill by regeneration. Only the MPC's cruise speed is
//! raised here: cars ahead, stops and curves keep their full braking.
use openpilot_control_policy::math::{maximum, minimum};

/// Ahead of a cap that comes down (a camera, a curve, a bump) the car aims to be back
/// at the set speed this long before the cap is (s), at this deceleration (m/s2).
const CAP_BACK: [f64; 2] = [4., 0.2];
/// The most acceleration that rolling asks for, m/s2.
pub const ROLL_MAX: f64 = 0.4;

/// The acceleration (m/s2) with neither motor nor brake torque: the slope and the
/// road drag. The drag is from the motor torque of an IONIQ 5 PE on the OBD port
/// against aEgo and the road pitch (3,811 samples, 0.08 m/s2 rms).
// shortcut: that drag for every car, measure another one's before it uses the setting.
pub fn free_roll(speed: f64, pitch: f64) -> f64 {
    -9.81 * pitch.sin() - (0.147 + 0.000205 * speed * speed)
}

#[derive(Clone, Copy, Debug)]
pub struct CoastingInput {
    pub enabled: bool,
    /// The set speed is the cruise speed: nothing lower is in force.
    pub own: bool,
    /// No curve, turn, lane change or cut-in is in the way of more speed.
    pub free: bool,
    pub percent: f64,
    pub set_speed: f64,
    pub target: f64,
    pub speed: f64,
    pub external_limit: f64,
    /// Road pitch (rad, uphill positive), when known.
    pub pitch: Option<f64>,
    pub dt: f64,
}

/// What the MPC gets instead of the set speed: a cruise speed and the most
/// acceleration, that of the rolling car.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Coasting {
    pub speed: f64,
    pub accel: f64,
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
    /// The cruise speed that the car rolls back with, 0 when it did not roll.
    held: f64,
}

impl CruiseCoastingPlan {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// `clear`: at this speed the set gap to the cars ahead stays for a while.
    pub fn update(
        &mut self,
        input: &CoastingInput,
        clear: impl Fn(f64) -> bool,
    ) -> Option<Coasting> {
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
            return None;
        }
        if percent != self.percent || (input.set_speed - self.set_speed).abs() > 0.001 {
            let higher = input.set_speed > self.set_speed;
            *self = Self {
                set_speed: input.set_speed,
                percent,
                reached: self.reached && higher,
                held: if higher { self.held } else { 0. },
                external: input.external_limit,
                ..Self::default()
            };
        }
        self.reached |= input.speed <= input.target * 1.01;
        let change = minimum(0., (input.external_limit - self.external) / input.dt);
        self.fall += minimum(1., input.dt) * (change - self.fall);
        self.external = input.external_limit;

        // 1 km/h under the outside cap, so that it is never passed.
        let limit = input.external_limit - 1. / 3.6;
        let ceiling = minimum(input.target * (1. + percent / 100.), limit);
        let top = if self.fall < -0.05 {
            let left = (limit - input.target) / -self.fall - CAP_BACK[0];
            minimum(ceiling, input.target + CAP_BACK[1] * maximum(0., left))
        } else {
            ceiling
        };
        let permitted = input.own && input.free && top > input.target * 1.005 && clear(top);
        // A lead that shows for a moment does not start the second again.
        if permitted {
            self.stable_time = minimum(1., self.stable_time + input.dt);
            self.lost_time = 0.;
        } else {
            self.lost_time += input.dt;
            if self.lost_time > 1. {
                self.stable_time = 0.;
            }
        }
        if !input.own || !self.reached {
            self.held = 0.;
            return None;
        }
        let roll = input
            .pitch
            .filter(|pitch| pitch.is_finite())
            .map_or(0., |pitch| free_roll(input.speed, pitch));
        if permitted && self.stable_time >= 1. && roll > 0. && input.speed <= top {
            self.held = top;
            // Up to the set speed as before; cruise holds it 0.3 to 1.2 % under.
            let approach = 0.5 * (input.target - input.speed);
            return (input.speed > input.target * 0.975).then(|| Coasting {
                speed: top,
                accel: maximum(minimum(ROLL_MAX, roll), approach),
            });
        }
        // Back to the set speed as the car rolls, or at 0.15 m/s2 downhill. For a
        // cap that comes down, soon enough; at the cap itself, at once.
        let least = if input.speed > top { 0.25 } else { 0.15 };
        self.held = minimum(self.held, input.speed) - maximum(least, -roll) * input.dt;
        self.held = minimum(self.held, ceiling);
        if self.held <= input.target {
            self.held = 0.;
            return None;
        }
        Some(Coasting {
            speed: self.held,
            accel: ROLL_MAX,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 72 km/h set and driven down a 5 % grade, 10 % allowed, no cap.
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
            pitch: Some(-0.05),
            dt: 0.05,
        }
    }
    fn run(plan: &mut CruiseCoastingPlan, input: &CoastingInput, frames: u32) -> Option<Coasting> {
        let mut out = None;
        for _ in 0..frames {
            out = plan.update(input, |_| true);
        }
        out
    }
    fn speed(out: Option<Coasting>) -> f64 {
        out.map_or(0., |coasting| coasting.speed)
    }
    #[track_caller]
    fn near(a: f64, b: f64) {
        assert!((a - b).abs() < 1e-3, "{a} {b}");
    }

    #[test]
    fn the_car_gains_what_the_slope_gives_and_rolls_back() {
        let mut plan = CruiseCoastingPlan::default();
        assert_eq!(run(&mut plan, &input(), 19), None);
        let out = run(&mut plan, &input(), 2).unwrap();
        assert_eq!((out.speed, out.accel), (22., free_roll(20., -0.05)));
        assert!((0.2..0.3).contains(&out.accel));
        let at = |speed: f64, pitch: Option<f64>| CoastingInput {
            speed,
            pitch,
            ..input()
        };
        // A steep road counts as 0.4 m/s2; under the set speed the car comes up to it.
        near(run(&mut plan, &at(20., Some(-0.15)), 1).unwrap().accel, 0.4);
        near(
            run(&mut plan, &at(19.6, Some(-0.03)), 1).unwrap().accel,
            0.2,
        );
        assert_eq!(run(&mut plan, &at(19., Some(-0.05)), 1), None);
        // Level road at 21 m/s: from there down with the road drag, 0.237 m/s2.
        run(&mut plan, &at(21., Some(-0.05)), 1);
        near(speed(run(&mut plan, &at(21., Some(0.)), 20)), 20.763);
        // Without a road pitch 0.15 m/s2, and never up again after a brake.
        near(speed(run(&mut plan, &at(21., None), 20)), 20.613);
        near(speed(run(&mut plan, &at(20.3, None), 1)), 20.293);
        near(speed(run(&mut plan, &at(20.5, None), 1)), 20.285);
        assert_eq!(run(&mut plan, &at(20.5, None), 60), None);
    }

    #[test]
    fn a_lead_that_shows_for_a_moment_does_not_start_the_second_again() {
        let mut plan = CruiseCoastingPlan::default();
        for (frames, resumes) in [(16, true), (24, false)] {
            run(&mut plan, &input(), 30);
            let rolling = CoastingInput {
                speed: 21.,
                ..input()
            };
            near(speed(run(&mut plan, &rolling, 1)), 22.);
            for i in 1..=frames {
                // The car rolls back meanwhile; the MPC sees the lead itself.
                let out = plan.update(&rolling, |speed| speed < 21.);
                near(speed(out), 21. - 0.0075 * f64::from(i));
            }
            let after = speed(run(&mut plan, &rolling, 1));
            assert_eq!(after == 22., resumes);
        }
        // A cut-in, a curve or a lane change: no gain.
        let blocked = CoastingInput {
            free: false,
            ..input()
        };
        assert_eq!(run(&mut plan, &blocked, 60), None);
        // A lower cruise speed from the navigation, a pedal or a stop: at once.
        for stop in [false, true] {
            run(&mut plan, &input(), 30);
            let now = CoastingInput {
                own: stop,
                enabled: !stop,
                speed: 21.,
                ..input()
            };
            assert_eq!(run(&mut plan, &now, 1), None);
        }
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
        assert_eq!(run(&mut plan, &lower, 60), None);
        lower.speed = 19.1;
        near(speed(run(&mut plan, &lower, 1)), 20.9);
        // A higher one goes on from there.
        let higher = CoastingInput {
            speed: 20.5,
            ..input()
        };
        near(speed(run(&mut plan, &higher, 1)), 20.493);
    }

    #[test]
    fn an_outside_cap_lowers_the_ceiling_and_is_never_passed() {
        for (cap, top) in [(90., 22.), (77., 21.111), (73.5, 20.139), (73., 0.)] {
            let mut plan = CruiseCoastingPlan::default();
            let capped = CoastingInput {
                external_limit: cap / 3.6,
                ..input()
            };
            near(speed(run(&mut plan, &capped, 40)), top);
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
            let out = plan.update(&falling, |_| true);
            assert!(speed(out) <= (cap - 1.) / 3.6 + 1e-3, "{cap}");
            if out.is_some() {
                last = cap;
            }
        }
        assert!((79. ..88.).contains(&last), "{last}");
    }

    #[test]
    fn a_bad_value_or_a_zero_setting_leaves_the_planner_alone() {
        let mut plan = CruiseCoastingPlan::default();
        let bad = |change: fn(&mut CoastingInput)| {
            let mut input = input();
            change(&mut input);
            input
        };
        for bad in [
            bad(|i| i.percent = 0.),
            bad(|i| i.percent = f64::NAN),
            bad(|i| i.speed = f64::NAN),
            bad(|i| i.external_limit = f64::NAN),
            bad(|i| i.pitch = Some(f64::NAN)),
            bad(|i| i.pitch = None),
            bad(|i| i.pitch = Some(0.)),
            bad(|i| i.target = 2.),
        ] {
            run(&mut plan, &input(), 40);
            assert_eq!(run(&mut plan, &bad, 40), None);
        }
    }
}
