use super::{CarrotPlanner, EventName, Input, TrafficState, XState};
use crate::{traffic_stop::entry_allowed, Error};
use openpilot_control_policy::math::{interp, maximum, minimum};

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
/// Frames after which a green that went out, with no red yet, is a yellow: 0.5 to 3 s.
/// A steady green is lost for up to 0.25 s (12-24, route 71 segment 10): until then only
/// a plan to stand, under 3 m/s, is a red.
const CAMERA_YELLOW_FRAMES: std::ops::RangeInclusive<u64> = 10..=60;
/// Below 30 km/h only the camera begins a stop: it names a red from 60 m on, and the
/// model alone also stops in car parks, estates and alleys.
const PLAN_ALONE_SPEED: f64 = 30. / 3.6;
/// Frames (20 Hz) for which a stop must go on after the pedal to be taken up again, and
/// the braking, m/s2, up to which it is: beyond that the car would stop past the line.
const RESTOP_FRAMES: u32 = 10;
const RESTOP_DECEL: f64 = 3.;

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

/// A model path that ends to the side is a turn, where the model slows down
/// without a red light. carrot allowed 5 m at any distance, but a curved road
/// reaches 10-13 m at 100 m, which hides a red light at the end of the curve
/// until 65 m (measured on route 00000d1d seg 13, 64 km/h). Curves measured up to 0.15 of
/// the distance and most junction turns above it. The wider limit needs a real
/// planned stop, because a turn often ends at a lower speed as well.
fn straight_enough(model_x: f64, model_y: f64, model_v: f64) -> bool {
    model_y.abs() < 5. || (model_v < 3. && model_y.abs() < 0.15 * model_x)
}

impl CarrotPlanner {
    pub(super) fn check_stopping(
        &mut self,
        input: &Input<'_>,
        cruise: f64,
        resumed: bool,
    ) -> Result<(), Error> {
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
            model_x < distance - 3.
                && model_x < interp(first_v * 3.6, &[60., 80.], &[120., 150.])?
                && (model_v < 3. || model_v < first_v * 0.7)
                && straight_enough(model_x, y, model_v)
                && !(cruise != 0. && self.x_state == XState::E2eCruise && input.car.a_ego < -1.)
                && (self.stopping() || !self.doubtful_red(input.car, model_v))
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
    ///
    /// With a green in view or just gone out, a plan that only slows down is no stop. In the
    /// drives of 12-10 to 12-24 the cruise began 9 stops within a second of a green and then
    /// drove on; 1 is left, with a red in between.
    fn doubtful_red(&self, car: &crate::car_state::CarState, model_v: f64) -> bool {
        self.camera_looks
            && self.frames_since_camera_red > CAMERA_RED_FRAMES
            && car.v_ego >= 2.5
            && !(self.paddle.stop || self.paddle.hint || self.paddle.moving_lead)
            && !(CAMERA_YELLOW_FRAMES.contains(&self.frames_since_camera_green)
                && self.planned_stop.begun())
            && (car.v_ego < PLAN_ALONE_SPEED
                || !self.planned_stop.holds()
                || self.frames_since_camera_green < *CAMERA_YELLOW_FRAMES.start() && model_v >= 3.
                || car.navi_without_limit && !(car.left_blinker || car.right_blinker))
    }

    /// The driver's pedal or a green from the navigation still keeps a red from
    /// beginning a stop.
    pub(super) fn red_ignored(&self) -> bool {
        self.traffic_starting_count > 0 && self.red_after_gas != Some(RESTOP_FRAMES)
    }

    /// After the pedal the car still has to stop, and can: the camera and the model see
    /// the red, or the model plans to stand with no car ahead. The latter is a left turn
    /// lane, where the camera names the green beside it. With the right signal on the
    /// driver turns there, and one pedal is enough to say so.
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
        !(input.car.gas_pressed || input.car.right_blinker)
            && (red || stands)
            && input.car.v_ego.powi(2) <= 2. * RESTOP_DECEL * maximum(*x, 1.)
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
        if !self.engaged {
            // By hand the pedal only drives the car: it says nothing about the light.
            self.traffic_starting_count = 0;
        }
        match self.red_after_gas {
            // The second press means it, however soon it comes.
            Some(_) if pressed => self.red_after_gas = None,
            Some(frames) if frames < RESTOP_FRAMES => {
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
