use super::{limits, virtual_shift::TAP_GAP, Error};
use openpilot_cereal::car_capnp::car_control::actuators::LongControlState;
use openpilot_control_policy::math::clip;
use std::collections::VecDeque;

/// Above this speed (m/s) Carrot cruise and the engine mode never push.
pub const CARROT_SPEED: f64 = 10. / 3.6;
/// What a paddle leaves behind (`AfterPaddle`) keeps this share from one cycle (10 ms) to
/// the next: gone with 3 s, its fourth power with 0.75 s.
const PADDLE_FADE: f64 = 1. - 0.01 / 3.;
/// The speed error stays out for so many cycles before it fades back in.
const ERROR_BACK: i32 = 100;

/// Every paddle used to set the planner to the car (`paddlePause`): to its speed, so that
/// the speed error in accel was gone, and to its deceleration. Now the planner goes on, and
/// both are made up for in the request, or it would brake less than it did. In the 396
/// presses of 12-22 to 12-24 the two plans came together about as fast as this fades, and
/// the target took over half of what the regen in a gap was harder than the plan.
#[derive(Debug)]
struct AfterPaddle {
    /// Cycles since the paddle, or since its gap, and whether SCC stayed on for it.
    since: i32,
    kept: bool,
    /// What the car did at the end of it (m/s2), and by how much that was more than asked.
    start: f64,
    extra: f64,
}

impl AfterPaddle {
    const NONE: Self = Self {
        since: i32::MAX,
        kept: false,
        start: 0.,
        extra: 0.,
    };
}

#[derive(Debug)]
pub struct HyundaiJerk {
    pub jerk: f64,
    pub jerk_u: f64,
    pub jerk_l: f64,
    pub band_upper: f64,
    pub band_lower: f64,
    pub carrot_cruise: u8,
    pub carrot_accel: f64,
    /// How much of the target that accel hides was asked for because of a car ahead (m/s2).
    for_lead: f64,
    history: VecDeque<f64>,
    error_values: [f64; 40],
    after_paddle: AfterPaddle,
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
            for_lead: 0.,
            history: VecDeque::with_capacity(50),
            error_values: [0.; 40],
            after_paddle: AfterPaddle::NONE,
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

#[derive(Default)]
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
    /// A car ahead makes openpilot brake: in the engine mode the target counts too.
    pub lead: bool,
    pub accel: f64,
    pub measured_accel: f64,
    /// VirtualShiftTest: `decel` is the virtual engine's. Only this share is eased
    /// in, faster than in Carrot cruise and never from the push of a foot just
    /// lifted. A planner that wants more braking gets it at once.
    pub engine_brake: bool,
    /// openpilot drives, with no foot on a pedal.
    pub active: bool,
    /// A paddle is down or in its gap, and whether SCC stays on for it (`VirtualShift::brakes`).
    pub paddle: Option<bool>,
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

    /// accel, or in the engine mode more braking than that for a while after a paddle.
    fn after_paddle(&mut self, i: &CruiseInput) -> f64 {
        if !i.engine_brake || !i.active {
            // Also the braking of a foot on either pedal is not to go on.
            self.after_paddle = AfterPaddle::NONE;
            return i.accel;
        }
        let after = &mut self.after_paddle;
        after.since = i.paddle.map_or(after.since.saturating_add(1), |_| 0);
        after.kept = i.paddle.unwrap_or(after.kept);
        let fresh = PADDLE_FADE.powi(after.since);
        let hidden = PADDLE_FADE.powi((after.since - ERROR_BACK).max(0));
        // panda drops the whole message under -4 m/s2, and the target may go there.
        let request = i.accel - hidden * (i.accel - i.target_accel.max(-4.)).max(0.);
        // SCC stayed on: the gap would have ended this long after the paddle.
        let late = if after.kept { i32::from(TAP_GAP) } else { 1 };
        let ends = after.since < late;
        if ends {
            // Not under -2, as the planner did.
            after.start = i.measured_accel.clamp(-2., 0.);
            let taken = if after.kept { 1. } else { 0.5 };
            after.extra = (after.start - request).min(0.) * taken;
        }
        let share = match (after.kept, ends) {
            // The car follows this very request: it would run away.
            (true, true) => 0.,
            (true, false) => fresh,
            (false, _) => fresh.powi(4),
        };
        let request = (request + after.extra * share).max(request.min(after.start));
        // Eased in like the braking of the engine.
        i.accel.min(request.max(self.carrot_accel.min(0.) - 0.03))
    }

    pub fn check_cruise(&mut self, i: CruiseInput) {
        let accel = self.after_paddle(&i);
        let i = CruiseInput { accel, ..i };
        let decel = if i.atc_decel >= 0. && i.atc_distance > 0. && i.atc_distance < 500. {
            i.decel.max(i.atc_decel)
        } else {
            i.decel
        };
        let starts = self.carrot_cruise != 2;
        self.carrot_cruise = 0;
        let for_lead = std::mem::take(&mut self.for_lead);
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
                    // 0.7 (12-22 to 12-24). Behind a car that has to be braked for the target counts
                    // like the engine, eased in as well: one that comes into view is no jolt.
                    // Else it would brake for limits and lights that turn green. And it goes
                    // as it came: a car that speeds up again is no jolt either.
                    let hidden = (i.accel - i.target_accel).max(0.);
                    let more = if i.lead {
                        hidden
                    } else {
                        (for_lead - 0.03).clamp(0., hidden)
                    };
                    let eased = (-decel * 0.01)
                        .min(i.accel - more)
                        .max(self.carrot_accel.min(0.) - 0.03);
                    let request = i.accel.min(eased);
                    self.for_lead = more.min(i.accel - request);
                    request
                } else {
                    // Eased in from what the car does, so that a pull-away fades out, but
                    // never with more than the plan asks for: the push of a foot just lifted
                    // went on for seconds, and over 2.5 m/s2 panda drops the whole message.
                    let start = if starts { i.accel } else { f64::INFINITY };
                    i.accel
                        .min(-decel * 0.01)
                        .max(self.carrot_accel.min(start) - 0.01)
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
                active: true,
                paddle: None,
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
                active: true,
                paddle: None,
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

    /// One cycle of the engine mode, the engine braking with 0.3 m/s2. `car`: what it does.
    fn ask(jerk: &mut HyundaiJerk, plan: [f64; 2], car: f64, paddle: Option<bool>) -> f64 {
        let [accel, target_accel] = plan;
        jerk.check_cruise(CruiseInput {
            decel: 30.,
            atc_decel: -1.,
            carrot_cruise: 1,
            speed: 15.,
            target_accel,
            accel,
            measured_accel: car,
            engine_brake: true,
            active: true,
            paddle,
            ..CruiseInput::default()
        });
        jerk.carrot_accel
    }
    fn asks(
        jerk: &mut HyundaiJerk,
        plan: [f64; 2],
        car: f64,
        paddle: Option<bool>,
        cycles: u32,
    ) -> Vec<f64> {
        (0..cycles).map(|_| ask(jerk, plan, car, paddle)).collect()
    }

    /// Route 6f seg 14, 17.6 s: the plan wanted -1.7 m/s2 a second after a paddle, and its
    /// speed was 0.9 m/s ahead of the car. Set to the car by the gap of the paddle it was not.
    #[test]
    fn after_a_paddle_the_speed_error_of_the_plan_hides_no_braking() {
        let plan = [-0.8, -1.7];
        for kept in [true, false] {
            let mut jerk = HyundaiJerk::default();
            assert!((asks(&mut jerk, plan, -0.8, None, 200)[199] + 0.8).abs() < 1e-9);
            let mut down = vec![-0.8];
            down.extend(asks(&mut jerk, plan, -0.8, Some(kept), 40));
            // Eased in, then the target.
            assert!(down
                .windows(2)
                .all(|two| (-0.0301..1e-9).contains(&(two[1] - two[0]))));
            assert!((down[40] + 1.7).abs() < 1e-9, "{down:?}");
            let on = asks(&mut jerk, plan, -0.8, None, 2000);
            assert!((on[80] + 1.7).abs() < 1e-9 && on[250] < -1.2, "{}", on[250]);
            assert!(on.windows(2).all(|two| two[1] >= two[0]));
            assert!((on[1999] + 0.8).abs() < 0.01, "{}", on[1999]);
        }
    }

    #[test]
    fn after_a_paddle_the_braking_goes_on_from_that_of_the_car() {
        // Its regen in the gap, and the plan wants nothing: as before gone in about a second.
        let mut jerk = HyundaiJerk::default();
        asks(&mut jerk, [0.; 2], 0., None, 200);
        assert!((asks(&mut jerk, [0.; 2], -1.4, Some(false), 25)[24] + 0.7).abs() < 1e-9);
        let on = asks(&mut jerk, [0.; 2], -1.4, None, 200);
        assert!((on[0] + 0.7).abs() < 0.02 && on[40] < -0.4 && on[80] > -0.301);
        // It never adds up with braking that the plan begins only then.
        let mut jerk = HyundaiJerk::default();
        asks(&mut jerk, [0.5, 0.], -1.4, Some(false), 25);
        assert!(asks(&mut jerk, [-1.5; 2], -1.4, None, 200)
            .iter()
            .all(|accel| *accel >= -1.5 - 1e-9));
        // With SCC on the car does what it is asked: a paddle held down must not run away.
        let mut jerk = HyundaiJerk::default();
        let mut car = -1.;
        for _ in 0..300 {
            car = ask(&mut jerk, [-1.; 2], car, Some(true)) - 0.1;
        }
        assert!((jerk.carrot_accel + 1.).abs() < 1e-9);
        // Harder than asked at the end of it: that is let go of more slowly.
        let on = asks(&mut jerk, [-1.; 2], -2.6, None, 400);
        assert!(on[40] < -1.8 && on[150] < -1.5 && on[399] > -1.3);
    }

    #[test]
    fn a_paddle_never_asks_for_more_than_panda_lets_through() {
        for kept in [true, false] {
            for plan in [[2.5, -4.32], [-4., -4.32], [-4., 2.5], [f64::NAN, -4.32]] {
                let mut jerk = HyundaiJerk::default();
                asks(&mut jerk, [2.5, -4.32], -9., Some(kept), 200);
                let on = asks(&mut jerk, plan, -9., None, 200);
                assert!(on.iter().all(|accel| (-4.0..=0.).contains(accel)));
            }
        }
        // A foot on either pedal ends it: route 6f seg 15, 25.2 s, the driver braked with 2 m/s2.
        let mut jerk = HyundaiJerk::default();
        asks(&mut jerk, [0., -2.], -2., Some(true), 200);
        jerk.check_cruise(CruiseInput {
            carrot_cruise: 1,
            speed: 15.,
            measured_accel: -2.,
            engine_brake: true,
            paddle: Some(true),
            ..CruiseInput::default()
        });
        assert!((asks(&mut jerk, [0., -2.], 0., None, 50)[49] + 0.3).abs() < 1e-9);
    }

    /// The two lines this formula had before the engine mode, but for where it starts.
    #[test]
    fn carrot_cruise_itself_is_as_it_was_but_for_its_start() {
        let planner = [1., -0.2, -3., -3., 0., 0.4, -0.7];
        for start in [2.8_f64, 0.8, 0., -0.3] {
            let mut last = start.min(planner[0]);
            let expected: Vec<_> = planner
                .iter()
                .map(|accel: &f64| {
                    last = accel.min(-50. * 0.01).max(last - 0.01);
                    last
                })
                .collect();
            assert_eq!(sent(false, start, &planner), expected);
        }
    }

    /// One cycle before Carrot cruise takes over and 50 after it, the plan and the car as given.
    fn starts(foot: bool, plan: f64, car: f64) -> Vec<f64> {
        let mut jerk = HyundaiJerk::default();
        let mut cycle = |before: bool| {
            jerk.check_cruise(CruiseInput {
                decel: 50.,
                atc_decel: -1.,
                carrot_cruise: 1,
                override_active: before && foot,
                speed: if before && !foot { 2.7 } else { 2.8 },
                accel: if before && foot { 0. } else { plan },
                measured_accel: car,
                active: !(before && foot),
                ..CruiseInput::default()
            });
            assert_eq!(jerk.carrot_cruise, if before { 0 } else { 2 });
            jerk.carrot_accel
        };
        cycle(true);
        (0..50).map(|_| cycle(false)).collect()
    }

    #[test]
    fn carrot_cruise_starts_from_the_smaller_of_the_car_and_the_plan() {
        let fade = |from: f64| {
            (1..=50)
                .map(|n| from - f64::from(n) * 0.01)
                .collect::<Vec<_>>()
        };
        // A pull-away through 10 km/h (route 58): it fades with 1 m/s3, no cut to 0.
        assert!(near(&starts(false, 1.62, 1.58), &fade(1.58)));
        assert!(near(&starts(false, 1.2, 1.58), &fade(1.2)));
        // A foot lifted at a push that panda would not let through: no more than the plan.
        assert!(near(&starts(true, 0.7, 2.8), &fade(0.7)));
        assert!(near(&starts(true, 2.5, 3.1), &fade(2.5)));
        // A car that slows already goes on from there.
        assert!(near(
            &starts(true, 0.7, -0.3),
            &[&fade(-0.3)[..20], &[-0.5; 30]].concat()
        ));
    }
}
