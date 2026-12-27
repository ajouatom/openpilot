//! `CruiseCoastingPercent` downhill: roll over the set speed, within the posted limit.
//!
//! The IONIQ 5 PE follows an acceleration request on any slope, so a request of 0
//! holds the speed with regeneration. Only the MPC's cruise speed is raised here:
//! cars ahead, stops and curves keep their full braking.
use openpilot_control_policy::math::{maximum, minimum};

/// Ahead of a limit that comes down (a camera, a curve, a bump) the car aims to be
/// back at the set speed this long before the limit is (s), at this deceleration (m/s2).
const LIMIT_BACK: [f64; 2] = [4., 0.2];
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
pub struct DownhillInput {
    pub enabled: bool,
    /// Cruise is off or starts over in this cycle.
    pub restart: bool,
    /// No car ahead, curve, lane change or blinker is in the way of more speed.
    pub free: bool,
    pub percent: f64,
    pub set_speed: f64,
    pub target: f64,
    pub speed: f64,
    /// The lower of the posted limit and the navigation's cap, when known.
    pub limit: Option<f64>,
    /// Road pitch (rad, uphill positive), when known.
    pub pitch: Option<f64>,
    pub dt: f64,
}

/// What the MPC gets instead of the set speed: a cruise speed and the most
/// acceleration, that of the rolling car.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Roll {
    pub speed: f64,
    pub accel: f64,
}

#[derive(Debug, Default)]
pub struct Downhill {
    set_speed: f64,
    limit: f64,
    /// How fast the limit comes down (m/s2, at most 0), over a second. A limit that
    /// jumps about, as a curve estimate does, counts as coming down.
    fall: f64,
    stable_time: f64,
    lost_time: f64,
    /// The cruise speed that the car rolls back with, 0 when it did not roll.
    held: f64,
    /// The car is still over the set speed that it rolled past, however the roll ended.
    /// The controller's relief waits for that: it would hold the car up there, also
    /// over a posted limit that came down.
    pub over: bool,
}

impl Downhill {
    pub fn update(&mut self, input: &DownhillInput) -> Option<Roll> {
        let over = self.over;
        let roll = self.roll(input);
        self.over = !input.restart && input.speed > input.target && (over || roll.is_some());
        roll
    }

    fn roll(&mut self, input: &DownhillInput) -> Option<Roll> {
        if !input.enabled
            || ![
                input.percent,
                input.set_speed,
                input.target,
                input.speed,
                input.limit.unwrap_or(0.),
                input.dt,
            ]
            .iter()
            .all(|value| value.is_finite())
            || input.target <= 10. / 3.6
            || input.dt <= 0.
        {
            *self = Self::default();
            return None;
        }
        if input.set_speed < self.set_speed {
            self.held = 0.;
        }
        self.set_speed = input.set_speed;
        // shortcut: a cap that comes down is seen only once it is under the posted limit,
        // follow the two apart before a set speed well under the limit is advised.
        if let Some(limit) = input.limit {
            let change = minimum(0., (limit - self.limit) / input.dt);
            self.fall += minimum(1., input.dt) * (change - self.fall);
            self.limit = limit;
        }

        // 1 km/h under the limit, so that it is never passed. Without a limit only back
        // to the set speed.
        let limit = input.limit.map(|limit| limit - 1. / 3.6);
        let ceiling = minimum(
            input.target * (1. + minimum(10., input.percent) / 100.),
            limit.unwrap_or(0.),
        );
        let top = if self.fall < -0.05 {
            let left = (limit.unwrap_or(0.) - input.target) / -self.fall - LIMIT_BACK[0];
            minimum(ceiling, input.target + LIMIT_BACK[1] * maximum(0., left))
        } else {
            ceiling
        };
        // A car ahead that shows for a moment does not start the second again.
        let permitted = input.free && top > input.target * 1.005;
        if permitted {
            self.stable_time = minimum(1., self.stable_time + input.dt);
            self.lost_time = 0.;
        } else {
            self.lost_time += input.dt;
            if self.lost_time > 1. {
                self.stable_time = 0.;
            }
        }
        let roll = input
            .pitch
            .filter(|pitch| pitch.is_finite())
            .map_or(0., |pitch| free_roll(input.speed, pitch));
        // Never from over the set speed: the driver may just have lowered it.
        let begun = self.held > 0. || input.speed <= input.target;
        if permitted && begun && self.stable_time >= 1. && roll > 0. && input.speed <= top {
            // Up to the set speed as before; cruise holds it 0.3 to 1.2 % under.
            if input.speed <= input.target * 0.975 {
                self.held = 0.;
                return None;
            }
            self.held = top;
            let approach = 0.5 * (input.target - input.speed);
            return Some(Roll {
                speed: top,
                accel: maximum(minimum(ROLL_MAX, roll), approach),
            });
        }
        // Back to the set speed as the car rolls, or at 0.15 m/s2 downhill. For a
        // limit that comes down, soon enough; at the limit itself, at once.
        let least = if input.speed > top { 0.25 } else { 0.15 };
        self.held = minimum(self.held, input.speed) - maximum(least, -roll) * input.dt;
        self.held = minimum(self.held, limit.unwrap_or(self.held));
        if self.held <= input.target {
            self.held = 0.;
            return None;
        }
        Some(Roll {
            speed: self.held,
            accel: ROLL_MAX,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 72 km/h set and driven down a 5 % grade, 10 % allowed, 100 km/h posted.
    fn input() -> DownhillInput {
        DownhillInput {
            enabled: true,
            restart: false,
            free: true,
            percent: 10.,
            set_speed: 72.,
            target: 20.,
            speed: 20.,
            limit: Some(100. / 3.6),
            pitch: Some(-0.05),
            dt: 0.05,
        }
    }
    fn run(downhill: &mut Downhill, input: &DownhillInput, frames: u32) -> Option<Roll> {
        let mut out = None;
        for _ in 0..frames {
            out = downhill.update(input);
        }
        out
    }
    fn speed(out: Option<Roll>) -> f64 {
        out.map_or(0., |roll| roll.speed)
    }
    #[track_caller]
    fn near(a: f64, b: f64) {
        assert!((a - b).abs() < 1e-3, "{a} {b}");
    }

    #[test]
    fn the_car_gains_what_the_slope_gives_and_rolls_back() {
        let mut downhill = Downhill::default();
        assert_eq!(run(&mut downhill, &input(), 19), None);
        let out = run(&mut downhill, &input(), 2).unwrap();
        assert_eq!((out.speed, out.accel), (22., free_roll(20., -0.05)));
        assert!((0.2..0.3).contains(&out.accel));
        let at = |speed: f64, pitch: Option<f64>| DownhillInput {
            speed,
            pitch,
            ..input()
        };
        // A steep road counts as 0.4 m/s2; under the set speed the car comes up to it.
        near(
            run(&mut downhill, &at(20., Some(-0.15)), 1).unwrap().accel,
            0.4,
        );
        near(
            run(&mut downhill, &at(19.6, Some(-0.03)), 1).unwrap().accel,
            0.2,
        );
        assert_eq!(run(&mut downhill, &at(19., Some(-0.05)), 1), None);
        // Level road at 21 m/s: from there down with the road drag, 0.237 m/s2.
        run(&mut downhill, &at(20., Some(-0.05)), 1);
        near(speed(run(&mut downhill, &at(21., Some(0.)), 20)), 20.763);
        // Without a road pitch 0.15 m/s2, and never up again after a brake.
        near(speed(run(&mut downhill, &at(21., None), 20)), 20.613);
        near(speed(run(&mut downhill, &at(20.3, None), 1)), 20.293);
        near(speed(run(&mut downhill, &at(20.5, None), 1)), 20.285);
        assert_eq!(run(&mut downhill, &at(20.5, None), 60), None);
    }

    #[test]
    fn the_posted_limit_ends_the_roll_and_an_unknown_one_allows_none() {
        // A set speed at or over the limit gets nothing; under it, up to 1 km/h below.
        for (limit, top) in [
            (Some(90.), 22.),
            (Some(77.), 21.111),
            (Some(73.5), 20.139),
            (Some(73.), 0.),
            (Some(72.), 0.),
            (Some(50.), 0.),
            (None, 0.),
        ] {
            let limited = DownhillInput {
                limit: limit.map(|kph| kph / 3.6),
                ..input()
            };
            near(speed(run(&mut Downhill::default(), &limited, 40)), top);
        }
        // Lost on the way: back to the set speed at 0.25 m/s2, without a jump.
        let mut downhill = Downhill::default();
        run(&mut downhill, &input(), 40);
        let lost = DownhillInput {
            speed: 21.,
            limit: None,
            ..input()
        };
        near(speed(run(&mut downhill, &lost, 20)), 20.75);
        assert_eq!(run(&mut downhill, &lost, 61), None);
    }

    #[test]
    fn a_limit_that_comes_down_is_never_passed() {
        // A camera ahead: its cap falls by 3 km/h a second from 110 km/h. The car
        // stops gaining before the cap is down at the speed it could have.
        let mut downhill = Downhill::default();
        run(&mut downhill, &input(), 40);
        let mut last = 0.;
        for frame in 0..400 {
            let cap = 110. - 0.15 * f64::from(frame);
            let falling = DownhillInput {
                limit: Some(cap / 3.6),
                ..input()
            };
            let out = downhill.update(&falling);
            assert!(speed(out) <= (cap - 1.) / 3.6 + 1e-3, "{cap}");
            if out.is_some() {
                last = cap;
            }
        }
        assert!((79. ..88.).contains(&last), "{last}");
        // One that is under the car all at once: down to it, not gently past it.
        let mut downhill = Downhill::default();
        run(&mut downhill, &input(), 40);
        let under = DownhillInput {
            speed: 21.5,
            limit: Some(75. / 3.6),
            ..input()
        };
        near(speed(run(&mut downhill, &under, 1)), 74. / 3.6);
    }

    #[test]
    fn the_car_counts_as_over_until_it_is_back_at_the_set_speed() {
        let rolled = DownhillInput {
            speed: 21.5,
            ..input()
        };
        // The posted limit is the set speed all at once, a pedal, an unknown limit.
        for end in [
            DownhillInput {
                limit: Some(20.),
                ..rolled
            },
            DownhillInput {
                enabled: false,
                ..rolled
            },
            DownhillInput {
                limit: None,
                ..rolled
            },
        ] {
            let mut downhill = Downhill::default();
            run(&mut downhill, &input(), 40);
            assert!(!downhill.over, "at the set speed");
            run(&mut downhill, &rolled, 1);
            assert!(downhill.over);
            assert_eq!(run(&mut downhill, &end, 200), None);
            assert!(downhill.over, "the roll is over, the car is not down yet");
            let down = DownhillInput { speed: 20., ..end };
            run(&mut downhill, &down, 1);
            assert!(!downhill.over);
            // A car over the set speed for another reason is none that rolled.
            run(&mut downhill, &end, 1);
            assert!(!downhill.over);
        }
        let mut downhill = Downhill::default();
        run(&mut downhill, &input(), 40);
        run(&mut downhill, &rolled, 1);
        let restart = DownhillInput {
            enabled: false,
            restart: true,
            ..rolled
        };
        run(&mut downhill, &restart, 1);
        assert!(!downhill.over);
    }

    #[test]
    fn a_car_ahead_or_a_blinker_ends_the_gain_but_a_flicker_does_not() {
        for (frames, resumes) in [(16, true), (24, false)] {
            let mut downhill = Downhill::default();
            run(&mut downhill, &input(), 30);
            let mut rolling = DownhillInput {
                speed: 21.,
                ..input()
            };
            near(speed(run(&mut downhill, &rolling, 1)), 22.);
            for i in 1..=frames {
                rolling.free = false;
                let out = downhill.update(&rolling);
                near(speed(out), 21. - 0.0075 * f64::from(i));
            }
            rolling.free = true;
            let after = speed(run(&mut downhill, &rolling, 1));
            assert_eq!(after == 22., resumes);
        }
        let blocked = DownhillInput {
            free: false,
            ..input()
        };
        assert_eq!(run(&mut Downhill::default(), &blocked, 60), None);
    }

    #[test]
    fn it_starts_at_the_set_speed_not_over_a_lowered_one() {
        let mut downhill = Downhill::default();
        run(&mut downhill, &input(), 40);
        let mut lower = DownhillInput {
            set_speed: 68.4,
            target: 19.,
            ..input()
        };
        assert_eq!(run(&mut downhill, &lower, 60), None);
        lower.speed = 19.1;
        assert_eq!(run(&mut downhill, &lower, 1), None);
        lower.speed = 19.;
        near(speed(run(&mut downhill, &lower, 1)), 20.9);
        // A pedal, a stop or another owner of the speed ends it at once.
        let other = DownhillInput {
            enabled: false,
            ..lower
        };
        assert_eq!(run(&mut downhill, &other, 1), None);
        assert_eq!(run(&mut downhill, &lower, 19), None);
    }

    #[test]
    fn a_bad_value_or_a_zero_setting_leaves_the_planner_alone() {
        let bad = |change: fn(&mut DownhillInput)| {
            let mut input = input();
            change(&mut input);
            input
        };
        for bad in [
            bad(|i| i.percent = 0.),
            bad(|i| i.percent = f64::NAN),
            bad(|i| i.speed = f64::NAN),
            bad(|i| i.limit = Some(f64::NAN)),
            bad(|i| i.pitch = Some(f64::NAN)),
            bad(|i| i.pitch = None),
            bad(|i| i.pitch = Some(0.)),
            bad(|i| i.target = 2.),
        ] {
            let mut downhill = Downhill::default();
            run(&mut downhill, &input(), 40);
            assert_eq!(run(&mut downhill, &bad, 40), None);
        }
    }
}
