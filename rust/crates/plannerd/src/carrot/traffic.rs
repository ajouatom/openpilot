use super::{CarrotPlanner, EventName, Input, TrafficState, XState};
use crate::{traffic_stop::entry_allowed, Error};
use openpilot_control_policy::math::{clip, interp, maximum, minimum};

/// Frames (20 Hz) a model start sign must last before it releases a stop
/// that is being approached. carrot released on its first green (0.25 s):
/// approaching a red light at 40-70 km/h the model's end speed hovered at the
/// start/stop thresholds, red and green alternated every ~0.5 s, every green
/// dropped the stop and the car accelerated toward the light until the driver
/// braked (route 00000cb1, three times). A real green still releases, 1 s later.
pub(super) const GREEN_RELEASE_FRAMES: u64 = 20;
/// The driving model plans a stop if its end speed is under 3 m/s or this share of the
/// present speed. carrot's 0.7 also takes a hump, a bend or far tail lamps for a red.
const PLANNED_STOP: f64 = 0.6;
/// Frames (20 Hz) for which a red seen by the camera lets 0.7 count.
const CAMERA_RED_FRAMES: u64 = 20;
/// Frames after which a green that went out, with no red yet, is a yellow: 0.2 to 3 s.
const CAMERA_YELLOW_FRAMES: std::ops::RangeInclusive<u64> = 4..=60;
/// Frames for which that green must have been on without a break: a colour billboard read
/// as a green flickers (12-28 18:29, route 7c segment 25: 0.4 s at most).
const CAMERA_GREEN_FRAMES: u64 = 10;

/// Below 35 km/h only the camera begins a stop: it names a red from 60 m on, and the
/// model alone also stops in car parks, estates and alleys.
const PLAN_ALONE_SPEED: f64 = 35. / 3.6;

/// Where the driving model has planned to stop over the last half second.
#[derive(Debug, Default)]
pub(super) struct PlannedStop {
    /// Per model frame the distance driven and the planned stop, from where the plan began.
    points: std::collections::VecDeque<[f64; 2]>,
}
impl PlannedStop {
    const FRAMES: usize = 11;
    pub(super) fn clear(&mut self) {
        self.points.clear();
    }
    /// The distance to the end of a path that ends in a stop, else `None`.
    fn observe(&mut self, distance: Option<f64>, travel: f64) {
        let Some(distance) = distance else {
            return self.clear();
        };
        let driven = self.points.back().map_or(0., |p| p[0] + travel);
        if self.points.len() == Self::FRAMES {
            self.points.pop_front();
        }
        self.points.push_back([driven, driven + distance]);
    }
    fn begun(&self) -> bool {
        !self.points.is_empty()
    }
    /// A light stays where it is; what only slows the car down moves along with it.
    fn holds(&self) -> bool {
        match (self.points.front(), self.points.back()) {
            (Some(a), Some(b)) if self.points.len() == Self::FRAMES => {
                (b[1] - a[1]).abs() < 0.5 * (b[0] - a[0])
            }
            _ => false,
        }
    }
}

/// Where the driving model's path ends, m, and how fast, m/s.
struct PlanEnd {
    distance: f64,
    /// The mean end speed of the last ten frames.
    speed: f64,
    /// The speed the path begins with, and the acceleration of its last 2.3 s, m/s2.
    first: f64,
    acceleration: f64,
}
impl PlanEnd {
    /// Will the car stand where this path ends, or does it only slow down for a hump, a
    /// bend, a turn or tail lamps? The logarithm of the odds. A path that ends in a
    /// standstill or still brakes there says most, one that speeds up again the opposite.
    ///
    /// Logistic regression on what the car then did at 2,600 places in 98 h of the owner's
    /// drives (8 to 12-24, by hand and with the cruise). Neither ten more inputs nor 200
    /// trees in place of the sum tell the two apart better. A turn signal is left out: it
    /// may be on by itself or for a later turn. A turn that has begun shows in the path to
    /// the side and in the wheel, which keep a stop from beginning.
    fn stands(&self, car: &crate::car_state::CarState, red: bool) -> f64 {
        let flag = |on: bool| f64::from(u8::from(on));
        0.93 - 0.7 * clip(self.speed / maximum(self.first, 1.), 0., 1.2)
            + 0.53 * clip(3. - self.speed, 0., 3.)
            - 1.83 * clip(self.acceleration, -2., 0.5)
            - 1.26 * clip(self.distance / 100., 0., 1.5)
            - 0.66 * flag(car.navi_without_limit)
            + flag(red) * 2.61 * clip(self.first / 20., 0., 1.)
    }
}

/// With the cruise cancelled no lamp lights by itself, but card keeps the lamp of a lane
/// change on up to the line. That says nothing about a junction, so `doubtful_red`
/// counts a lamp there only for as long as the lever alone lights it.
#[derive(Debug, Default)]
pub(super) struct LeverLamp {
    counts: [u8; 2],
    /// Model frames (20 Hz) for which the lamp is still the lever's own.
    frames: u32,
}
impl LeverLamp {
    /// The longest carState showed it in 100 h of drives: 2.7 s from a one-touch press,
    /// 0.9 s from letting a latched lever go.
    const PRESSED: u32 = 54;
    const RELEASED: u32 = 18;
    fn update(&mut self, car: &crate::car_state::CarState, model_updated: bool) {
        if std::mem::replace(&mut self.counts, car.stalk_counts) != car.stalk_counts {
            self.frames = Self::PRESSED;
        } else if car.blinker_lever != 0 {
            self.frames = self.frames.max(Self::RELEASED);
        } else if model_updated {
            self.frames = self.frames.saturating_sub(1);
        }
    }
    fn signals(&self, car: &crate::car_state::CarState) -> bool {
        let (left, right) = (car.left_blinker, car.right_blinker);
        left && right || (left || right) && (!car.cruise_cancel_state || self.frames > 0)
    }
    #[cfg(test)]
    pub(super) fn after(counts: [u8; 2], frames: u32) -> Self {
        Self { counts, frames }
    }
}

#[test]
fn the_lamp_is_the_levers_own_for_as_long_as_the_car_keeps_it_on() {
    let mut car = crate::car_state::CarState {
        right_blinker: true,
        cruise_cancel_state: true,
        ..Default::default()
    };
    let mut lamp = LeverLamp::default();
    let mut lit = |car: &crate::car_state::CarState| {
        (0..200)
            .take_while(|_| {
                // The planner may run twice on one camera frame.
                lamp.update(car, false);
                lamp.update(car, true);
                lamp.signals(car)
            })
            .count()
    };
    assert_eq!(lit(&car), 0);
    car.stalk_counts[1] = 1;
    assert_eq!(lit(&car), 53);
    car.blinker_lever = 2;
    assert_eq!(lit(&car), 200);
    car.blinker_lever = 0;
    assert_eq!(lit(&car), 17);
}

impl CarrotPlanner {
    pub(super) fn check_stopping(
        &mut self,
        input: &Input<'_>,
        cruise: f64,
        resumed: bool,
    ) -> Result<(), Error> {
        self.lever_lamp.update(input.car, self.model_updated);
        let velocities = &input.model.velocity.x;
        let last_v = *velocities
            .last()
            .ok_or(Error::Contract("missing traffic model velocity"))?;
        let first_v = velocities[0];
        let model_x = *input
            .model
            .position
            .x
            .last()
            .ok_or(Error::Contract("missing traffic model position"))?;
        // Resuming detection clears the velocity window in signal_policy.
        if self.model_updated || resumed {
            self.velocity_filter.push(last_v);
        }
        let model_v = self.velocity_filter.mean()?;
        if self.model_updated {
            let planned = model_v < 3. || model_v < first_v * PLANNED_STOP;
            self.planned_stop
                .observe(planned.then_some(model_x), input.car.v_ego * 0.05);
        }
        let start = model_v > 5. || model_v > first_v + 2.;
        let speed_kph = input.car.v_ego * 3.6;
        let stop = if speed_kph < 1. {
            model_x < 20. && model_v < 10.
        } else if speed_kph < 82. {
            // joongyu01: a paddle stop looks for the light past a moving lead.
            let distance = if input.traffic_lead() && !self.paddle.moving_lead {
                input.radar.lead_one.d_rel
            } else {
                1000.
            };
            let y = *input
                .model
                .position
                .y
                .last()
                .ok_or(Error::Contract("missing traffic model lateral position"))?;
            let red = self.frames_since_camera_red <= CAMERA_RED_FRAMES;
            // A path to the side is a turn, unless there is a red at the end of the bend.
            let side = if red { maximum(5., 0.25 * model_x) } else { 5. };
            let last = input.model.acceleration.x.iter().rev().take(5);
            let plan = PlanEnd {
                distance: model_x,
                speed: model_v,
                first: first_v,
                acceleration: last.sum::<f64>() / 5.,
            };
            model_x < distance - 3.
                && model_x < interp(first_v * 3.6, &[60., 80.], &[120., 150.])?
                && (model_v < 3. || model_v < first_v * 0.7)
                && y.abs() < side
                && !(cruise != 0. && self.x_state == XState::E2eCruise && input.car.a_ego < -1.)
                && (self.stopping()
                    || !self.doubtful_red(input.car) && self.sure(input.car, &plan, red))
        } else {
            false
        };
        // A changed radar or car observation may still veto a start immediately.
        if !stop {
            self.stop_sign_count = 0;
        } else if self.model_updated || self.stop_sign_count == 0 {
            self.stop_sign_count = self.stop_sign_count.saturating_add(1);
        }
        if !start || stop {
            self.start_sign_count = 0;
        } else if self.model_updated {
            self.start_sign_count = self.start_sign_count.saturating_add(1);
        }
        self.traffic_state = if self.stop_sign_count > 0 {
            TrafficState::Red
        } else if self.start_sign_count > 4 {
            TrafficState::Green
        } else {
            TrafficState::Off
        };
        Ok(())
    }

    /// The plan ends in a stop: by odds of 3 to 1, and of 7 to 1 with a red at low speed,
    /// where the car often only slows down. At 12 to 1 the car passed one of 18 real
    /// reds that it came up to slowly. The driver's paddle, a yellow, and a red from
    /// 40 km/h on, where 20 m matter, need no odds. Only for the entry into a stop.
    ///
    /// In 98 h the light stop slowed the car for nothing at 37 places instead of 89, and
    /// made 349 of 520 real stops, before 348 (replay).
    fn sure(&self, car: &crate::car_state::CarState, plan: &PlanEnd, red: bool) -> bool {
        self.paddle.stop
            || self.yellow()
            || red && car.v_ego * 3.6 >= 40.
            || plan.stands(car, red) >= if red { 2. } else { 1.1 }
    }

    /// A steady green has just gone out and the model plans a stop.
    fn yellow(&self) -> bool {
        CAMERA_YELLOW_FRAMES.contains(&self.frames_since_camera_green)
            && self.camera_green_frames >= CAMERA_GREEN_FRAMES
            && self.planned_stop.begun()
    }

    /// The model slows down, but not for a light: the camera looks and sees no red, and
    /// the model does not plan to stop at one place, or the car is slow, or the road is one
    /// without lights (a turn signal says that it ends at one). A green that has just gone
    /// out is a yellow (12-22 23:49, route 6f segment 2): then the plan counts at once.
    /// Only for the entry into a stop.
    ///
    /// Measured where the owner drove by hand, 162 km off motorways (11-08..12-23), by what
    /// the car then did: of 135 places where carrot's rule began a stop, no red came and the
    /// owner drove on, 30 are left; of 67 red lights one is not begun, at 17 km/h.
    /// Half of the days alone gives the same numbers for the other half. In 8 h with the
    /// cruise on every stop at a red is still begun (18), and 4 of 11 wrong ones are left.
    /// Asking for the camera's red alone would leave about 5, but it named one red only 5 m
    /// before the line.
    fn doubtful_red(&self, car: &crate::car_state::CarState) -> bool {
        self.camera_looks
            && self.frames_since_camera_red > CAMERA_RED_FRAMES
            && !(self.paddle.stop || self.paddle.hint || self.paddle.moving_lead)
            && !self.yellow()
            && (car.v_ego < PLAN_ALONE_SPEED
                || !self.planned_stop.holds()
                || car.navi_without_limit && !self.lever_lamp.signals(car))
    }

    /// Frames (20 Hz) for which a stop must go on after the pedal to be taken up again, and
    /// the braking, m/s2, up to which it is: beyond that the car would stop past the line.
    const RESTOP_FRAMES: u32 = 10;
    const RESTOP_DECEL: f64 = 3.;

    /// The driver's pedal or a green from the navigation still keeps a red from
    /// beginning a stop.
    pub(super) fn red_ignored(&self) -> bool {
        self.traffic_starting_count > 0 && self.red_after_gas != Some(Self::RESTOP_FRAMES)
    }

    /// After the pedal the car still has to stop, and can: the camera and the model see
    /// the red, or the model plans to stand with no car ahead. The latter is a left turn
    /// lane, where the camera names the green beside it. A turn signal says nothing: it may
    /// be on by itself. To pass, for a right turn as well, the driver presses twice.
    fn stop_goes_on(&self, input: &Input<'_>) -> bool {
        let end = &input.model.position;
        let (Some(x), Some(y)) = (end.x.last(), end.y.last()) else {
            return false;
        };
        let red = self.traffic_state == TrafficState::Red && self.frames_since_camera_red == 0;
        let stands = !self.signal_detection_suspended
            && !input.traffic_lead()
            && y.abs() < 5.
            && self.velocity_filter.mean().is_ok_and(|v| v < 3.);
        !input.car.gas_pressed
            && (red || stands)
            && input.car.v_ego.powi(2) <= 2. * Self::RESTOP_DECEL * maximum(*x, 1.)
    }

    pub(super) fn transition(
        &mut self,
        input: &Input<'_>,
        cruise: &mut f64,
        stop: [f64; 2],
        stop_model: &mut f64,
        (previous_traffic, stop_hold): (TrafficState, bool),
        clock: &mut impl FnMut() -> f64,
    ) -> Result<(), Error> {
        let [stop_raw, stop_rl] = stop;
        let car = input.car;
        let lead_present = input.traffic_lead();
        let follow = input.lead_in_stop_range(stop_raw);
        if car.gas_pressed || car.brake_pressed {
            self.user_stop_distance = -1.;
        }
        let held = std::mem::replace(&mut self.gas_pressed, car.gas_pressed);
        let pressed = car.gas_pressed && !held;
        match self.red_after_gas {
            // The second press means it, however soon it comes.
            Some(_) if pressed => self.red_after_gas = None,
            Some(frames) if frames < Self::RESTOP_FRAMES => {
                self.red_after_gas = Some(if self.stop_goes_on(input) {
                    frames + u32::from(self.model_updated)
                } else {
                    0
                });
            }
            _ => {}
        }
        if self.soft_hold_active > 0 {
            self.signal_stop_owned = false;
            self.x_state = XState::E2eStopped;
            if matches!(previous_traffic, TrafficState::Off | TrafficState::Red)
                && self.traffic_state == TrafficState::Green
            {
                self.add_signal_event(EventName::TrafficSignChanged, clock);
            }
        } else {
            match self.x_state {
                XState::E2eStopped => {
                    // What the pedal said was about this light, not the next one.
                    self.traffic_starting_count = 0;
                    let driver_start = self.start_decision.as_ref().is_some_and(|d| d.driver_start);
                    // A tap can retire the previous camera hold, but the
                    // model still owns any independent stop it sees now.
                    if car.gas_pressed {
                        // The pedal can arrive one cycle before longActive drops.
                        // Preserve an owned camera stop until the release edge
                        // without asserting a control veto during override.
                        if !self.signal_stop_owned || !self.start_guard.holding() {
                            self.x_state = XState::E2eCruise;
                        }
                    } else if driver_start && self.traffic_state != TrafficState::Red {
                        self.x_state = XState::E2eCruise;
                    } else if follow {
                        self.x_state = XState::Lead;
                    } else if self.stopping_count == 0
                        && self.traffic_state == TrafficState::Green
                        && !self.carrot_stay_stop
                        && (!car.left_blinker
                            || self.start_decision.as_ref().is_some_and(|d| d.left_arrow))
                        && self.config.traffic_light_mode != 1
                    {
                        self.x_state = XState::E2eCruise;
                        self.add_signal_event(EventName::TrafficSignGreen, clock);
                    }
                    if self.model_updated {
                        self.stopping_count = self.stopping_count.saturating_sub(1);
                    }
                    *cruise = 0.;
                }
                XState::E2eStop => {
                    self.stopping_count = 0;
                    if car.gas_pressed {
                        self.x_state = XState::E2eCruise;
                        // A brush of the pedal does not pass a red (12-24, route 77
                        // segment 292: 40 to 55 km/h toward it). A second one before the
                        // count has run out does: the driver goes on, for 10 s.
                        self.red_after_gas = (self.traffic_starting_count == 0).then_some(0);
                        self.traffic_starting_count = 200;
                    } else if follow && !self.paddle.moving_lead {
                        self.x_state = XState::Lead;
                    } else if self.traffic_state == TrafficState::Green
                        && self.start_sign_count >= GREEN_RELEASE_FRAMES
                        && !stop_hold
                    {
                        self.add_signal_event(EventName::TrafficSignGreen, clock);
                        self.x_state = XState::E2eCruise;
                    } else {
                        self.comfort_brake = minimum(self.comfort_brake, 2.4 * 0.9);
                        let ratio = interp(car.v_ego * 3.6, &[0., 100.], &[1., 0.7])?;
                        let stop = stop_rl * interp(stop_rl, &[0., 50.], &[1., ratio])?;
                        if stop_hold {
                            // Refine the line at low speed only if both the
                            // filtered decision and the raw model plan a stop.
                            let v = &input.model.velocity.x;
                            let planned_stop = match (v.first(), v.last()) {
                                (Some(first), Some(last)) => *last < maximum(3., first * 0.7),
                                _ => false,
                            };
                            // joongyu01: a paddle stop refines at any speed on
                            // every frame whose model plans the stop.
                            let update = self.model_updated
                                && planned_stop
                                && (self.paddle.stop
                                    || (car.v_ego < 3. && self.traffic_state == TrafficState::Red));
                            if update && self.actual_stop_distance > 10. {
                                if let Some(&x) = input.model.position.x.get(31) {
                                    let hold = x * interp(x, &[0., 50.], &[1., ratio])?;
                                    self.actual_stop_distance +=
                                        0.1 * (hold - self.actual_stop_distance);
                                }
                            }
                        } else if self.model_updated && stop > 10. {
                            self.actual_stop_distance = stop;
                        }
                        *stop_model = 0.;
                        self.fake_cruise_distance = if self.actual_stop_distance > 10. {
                            0.
                        } else {
                            10.
                        };
                        if car.v_ego < 0.3 {
                            self.stopping_count = 10;
                            self.x_state = XState::E2eStopped;
                        }
                    }
                }
                XState::E2ePrepare => {
                    if lead_present {
                        self.x_state = XState::Lead;
                    } else if self.atc_active {
                        if car.gas_pressed {
                            self.x_state = XState::E2eCruise;
                        }
                    } else if !self.signal_detection_suspended
                        && car.v_ego * 3.6 < 5.
                        && self.traffic_state != TrafficState::Green
                    {
                        self.x_state = XState::E2eStop;
                        self.actual_stop_distance = 5.;
                    } else if car.v_ego * 3.6 > 5. {
                        self.x_state = XState::E2eCruise;
                    }
                }
                XState::Lead | XState::Cruise | XState::E2eCruise | XState::E2eStopPrepare => {
                    if self.model_updated {
                        self.traffic_starting_count = self.traffic_starting_count.saturating_sub(1);
                    }
                    if lead_present
                        && !(self.paddle.moving_lead && self.traffic_state == TrafficState::Red)
                    {
                        self.x_state = XState::Lead;
                    } else if self.traffic_state == TrafficState::Red
                        && entry_allowed(car.steering_angle_deg)
                        && !self.red_ignored()
                        // joongyu01: a gas still held when the red appears is
                        // no answer to a stop yet. Entering here let the next
                        // frame's gas arm the 10 s red-ignore.
                        && !car.gas_pressed
                    {
                        self.add_signal_event(EventName::TrafficStopping, clock);
                        self.x_state = XState::E2eStop;
                        self.actual_stop_distance = stop_rl;
                    } else {
                        self.x_state = XState::E2eCruise;
                    }
                }
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::PlanEnd;
    use crate::car_state::CarState;

    /// Real frames of 12-13 to 12-24 and what the Python that learnt the weights says.
    #[test]
    fn the_score_is_the_one_that_was_learnt() {
        #[rustfmt::skip]
        let frames = [
            // distance, end speed, first speed, end acceleration | red, left, right, no limit
            ([77.62, 2.133, 12.756, -0.959], [true, false, false, false], 3.713),
            ([54.12, 1.702, 9.422, -0.642], [true, false, true, false], 3.213),
            ([99.03, 3.576, 15.693, -1.187], [false, false, false, false], 1.696),
            ([60.16, 6.678, 10.387, 0.201], [false, false, false, false], -0.647),
            ([39.12, 3.606, 8.437, 0.546], [false, true, false, true], -1.437),
            ([26.00, 0.490, 5.680, -0.026], [true, false, false, false], 2.660),
            ([28.96, 2.512, 4.013, -0.193], [true, true, true, false], 1.262),
        ];
        for ([distance, speed, first, acceleration], [red, left, right, alley], score) in frames {
            let plan = PlanEnd {
                distance,
                speed,
                first,
                acceleration,
            };
            let car = CarState {
                left_blinker: left,
                right_blinker: right,
                navi_without_limit: alley,
                ..CarState::default()
            };
            assert!((plan.stands(&car, red) - score).abs() < 5e-3, "{distance}");
        }
    }
}
