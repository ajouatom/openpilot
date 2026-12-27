use crate::{
    config::Config,
    inputs::{Inputs, Parallax},
    parameters::Parameters,
    Error,
};
use openpilot_control_policy::{
    math::{clip, minimum},
    pid::{Gains, Pid, Step},
};
use openpilot_messaging::lead_entry::MAX_ENTRY_BRAKE;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    Off,
    Pid,
    Stopping,
    Starting,
}
/// What the lead entry preview asks for in this cycle.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Entry {
    pub accel: Option<f64>,
}
pub struct Longitudinal {
    pub state: State,
    pub pid: Pid,
    pub last: f64,
    pub correction: f64,
    pub parallax_trim: f64,
    /// Counts down from 1 s after the gas pedal was last pressed.
    pub recent_gas: f64,
    /// carrot-wip `lead_entry` handover; `None` with `LeadFollowRefine` 0.
    pub entry: Option<Entry>,
    pub stopping_accel: f64,
    pub reads: u8,
}
/// carrot `is_ray_pedal_control`: the Ray EV Comma Pedal keeps adjustable
/// speed PID gains instead of Hyundai's fixed longitudinal tuning.
pub fn ray_pedal_control(config: &Config) -> bool {
    const REQUIRED: u32 = (1 << 31) | (1 << 29); // CC_ONLY_CAR | PEDAL_INTERCEPTOR
    config.brand == "hyundai"
        && config.openpilot_long
        && config.fingerprint == "KIA_RAY_EV"
        && config.flags & REQUIRED == REQUIRED
}

fn apply_tuning(gains: &mut Gains, kp: f64, ki: f64, kf: f64) {
    // strtof accepts NaN and infinity. Keep the previous tuning as a set.
    if [kp, ki, kf].into_iter().all(f64::is_finite) {
        gains.p.y.clear();
        gains.p.y.push(kp);
        gains.i.y.clear();
        gains.i.y.push(ki);
        gains.f = kf;
    }
}

impl Longitudinal {
    fn refresh_tuning(
        &mut self,
        config: &Config,
        params: &mut impl Parameters,
    ) -> Result<(), Error> {
        if config.brand == "hyundai" && !ray_pedal_control(config) {
            return Ok(());
        }
        if config.long_gains.p.x.len() == 1 && config.long_gains.i.x.len() == 1 {
            let kp = params.float("LongTuningKpV")? * 0.01;
            let ki = params.float("LongTuningKiV")? * 0.001;
            let kf = params.float("LongTuningKf")? * 0.01;
            apply_tuning(&mut self.pid.gains, kp, ki, kf);
        }
        Ok(())
    }

    pub fn new(config: &Config, params: &mut impl Parameters) -> Result<Self, Error> {
        let ray = ray_pedal_control(config);
        let gains = if config.brand == "hyundai" && !ray {
            Gains::constants(1., 0., 1.)
        } else {
            config.long_gains.clone()
        };
        let mut out = Self {
            state: State::Off,
            pid: Pid::new(gains, [-1e308, 1e308]),
            last: 0.,
            correction: 0.,
            parallax_trim: 0.,
            recent_gas: 0.,
            entry: None,
            stopping_accel: 0.,
            reads: 0,
        };
        out.refresh_stop(params)?;
        if ray {
            out.refresh_tuning(config, params)?;
        }
        Ok(out)
    }
    fn refresh_stop(&mut self, params: &mut impl Parameters) -> Result<(), Error> {
        let value = params.float("StoppingAccel")?;
        self.stopping_accel =
            clip(if value.is_finite() { value } else { -50. }, -100., -50.) * 0.01;
        Ok(())
    }
    pub fn reset(&mut self) {
        self.pid.reset();
        self.correction = 0.;
    }
    fn transition(&mut self, config: &Config, active: bool, input: &Inputs, stop: bool) {
        let cs = &input.car;
        let starting = !stop && !cs.cruise_standstill && !cs.brake;
        self.state = if !active {
            State::Off
        } else {
            match self.state {
                State::Off if !starting => State::Stopping,
                State::Off | State::Stopping if starting => {
                    if config.starting_state {
                        State::Starting
                    } else {
                        State::Pid
                    }
                }
                State::Starting | State::Pid if stop => {
                    if cs.accel > self.stopping_accel
                        || (input.radar.lead.status && input.radar.lead.distance < 4.)
                        || self.state == State::Starting
                    {
                        State::Stopping
                    } else {
                        self.state
                    }
                }
                State::Starting | State::Pid if cs.speed > config.starting_speed => State::Pid,
                other => other,
            }
        };
        if active && cs.soft_hold {
            self.state = State::Stopping;
        }
    }
    pub fn update(
        &mut self,
        config: &Config,
        params: &mut impl Parameters,
        active: bool,
        input: &Inputs,
        parallax: Option<Parallax>,
        limits: [f64; 2],
    ) -> Result<[f64; 3], Error> {
        self.recent_gas = if input.car.gas {
            1.
        } else {
            (self.recent_gas - 0.01).max(0.)
        };
        self.reads += 1;
        if self.reads >= 100 {
            self.reads = 0;
            self.refresh_stop(params)?;
        } else if self.reads == 10 {
            self.refresh_tuning(config, params)?;
        }
        self.pid.low = limits[0];
        self.pid.high = limits[1];
        let plan = &input.longitudinal;
        let (acceleration, speed, stop) = crate::parallax::targets(parallax, input);
        self.transition(config, active, input, stop);
        let mut output = match self.state {
            State::Off => {
                self.reset();
                0.
            }
            State::Stopping => {
                let mut output = if input.car.soft_hold {
                    config.stop_accel
                } else {
                    self.last
                };
                if output > self.stopping_accel {
                    output = minimum(output, 0.) - config.stop_rate * 0.01;
                }
                self.reset();
                output
            }
            State::Starting => {
                self.reset();
                config.start_accel
            }
            State::Pid => {
                let relief = if parallax.is_none_or(|r| r.decel_only()) {
                    eligible_relief(config.openpilot_long, input, limits[1])
                } else {
                    0.
                };
                if relief == 0. {
                    self.correction = 0.;
                }
                let error = if config.brand == "toyota" {
                    acceleration - input.car.accel
                } else {
                    speed - input.car.speed
                };
                let mut step = Step::new(error, input.car.speed, acceleration);
                let previous = self.pid.i;
                let mut output = self.pid.update(step)?;
                if relief > 0. && output < 0. {
                    self.pid.i = previous;
                    step.freeze = true;
                    output = self.pid.update(step)?;
                    self.correction =
                        minimum(-output * minimum(1., relief), self.correction + 0.5 * 0.01);
                    output = minimum(0., output + self.correction);
                } else {
                    self.correction = 0.;
                }
                output
            }
        };
        if let Some(entry) = self.entry.filter(|_| self.state == State::Pid) {
            // On re-entry the reset plan can still hold the driver's own
            // acceleration: never push toward a close, slowing lead then.
            let lead = &input.radar.lead;
            if config.brand == "hyundai"
                && !ray_pedal_control(config)
                && self.recent_gas > 0.
                && output > 0.
                && !input.car.gas
                && input.car.speed > 0.3
                && input.car.speed < 3.
                && lead.status
                && lead.radar
                && lead.distance > 0.
                && lead.distance < 8.
                && lead.relative_speed < -0.2
            {
                output = 0.;
            }
            // A preview may replace stale propulsion, never soften braking.
            if let Some(accel) = entry.accel.filter(|accel| {
                active
                    && !stop
                    && !input.car.gas
                    && !input.car.brake
                    && parallax.is_none()
                    && (0. ..=0.12).contains(&input.plan_age)
                    && (-MAX_ENTRY_BRAKE..=0.).contains(accel)
            }) {
                output = output.min(accel);
            }
        }
        self.parallax_trim =
            if active && self.state == State::Pid && !stop && (0. ..=0.2).contains(&input.plan_age)
            {
                crate::parallax::brake_trim(parallax, self.parallax_trim, output)
            } else {
                0.
            };
        let accel = limit_accel(output - self.parallax_trim, limits, &mut self.last);
        Ok([accel, acceleration, plan.jerk])
    }
}
/// joongyu01/carrot-wip-dev controlsd.py: the Hyundai camera SCC drops our
/// accel under a held paddle (ACCMode 0) while the car brakes on regen
/// (carState.paddlePause). The controller runs as off then, like a gas
/// override: longControlState off also resets the planner, so on release
/// the plan restarts from the real speed instead of a stale target (IONIQ 9
/// 11-16: vTarget 2 m/s above vEgo, a +1.53 m/s2 surge).
pub fn active(long_active: bool, car: &crate::inputs::CarState) -> bool {
    long_active && !car.paddle_pause
}

fn limit_accel(output: f64, limits: [f64; 2], last: &mut f64) -> f64 {
    let accel = clip(output, limits[0], limits[1]);
    // Keep the offending value for sanitize::apply, but seed Stopping
    // with the zero that the sanitizer actually sends on a bad frame.
    let valid = (accel as f32).is_finite();
    *last = if valid { accel } else { 0. };
    accel
}

fn eligible_relief(openpilot_long: bool, input: &Inputs, upper: f64) -> f64 {
    let p = &input.longitudinal;
    let cs = &input.car;
    let radar = &input.radar;
    if p.coast_target > 0.
        && p.coast_percent > 0
        && openpilot_long
        && input.stop_object_inputs
        && input.model_checks
        && cs.can_valid
        && !cs.can_timeout
        && !input.vehicle_fault
        && (0. ..=0.2).contains(&input.plan_age)
        && !p.has_lead
        && p.cruise_source
        && !p.fcw
        && !p.stop
        && !cs.brake
        && !cs.gas
        && !cs.carrot_cruise
        && (p.cruise_target - cs.cruise).abs() < 0.001
        && !cs.cruise_standstill
        && !radar.lead.status
        && !radar.lead_two
        && !radar.cut_in
        && cs.accel.is_finite()
        && p.acceleration.is_finite()
        && p.speed.is_finite()
        && upper >= 0.
    {
        relief(cs.speed, p.coast_target, f64::from(p.coast_percent))
    } else {
        0.
    }
}
pub fn relief(speed: f64, target: f64, percent: f64) -> f64 {
    if !(speed.is_finite()
        && target.is_finite()
        && percent.is_finite()
        && target > 10. / 3.6
        && percent > 0.
        && percent <= 10.)
    {
        return 0.;
    }
    let progress = (speed - target) / (target * percent / 100.);
    fn smooth(x: f64) -> f64 {
        let x = clip(x, 0., 1.);
        x * x * (3. - 2. * x)
    }
    smooth(progress / 0.1) * (1. - smooth((progress - 0.6) / 0.4))
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_cereal::car_capnp::car_params;

    struct NoParams;
    impl Parameters for NoParams {
        fn integer(&mut self, _: &'static str) -> Result<i32, Error> {
            Ok(0)
        }
        fn float(&mut self, _: &'static str) -> Result<f64, Error> {
            Ok(0.)
        }
        fn boolean(&mut self, _: &'static str) -> Result<bool, Error> {
            Ok(false)
        }
        fn string(&mut self, _: &'static str) -> Result<Option<String>, Error> {
            Ok(None)
        }
        fn put_integer(&mut self, _: &'static str, _: i32) -> Result<(), Error> {
            Ok(())
        }
        fn put_boolean(&mut self, _: &'static str, _: bool) -> Result<(), Error> {
            Ok(())
        }
    }

    fn hyundai() -> Config {
        let mut message = capnp::message::Builder::new_default();
        let mut cp = message.init_root::<car_params::Builder<'_>>();
        cp.set_brand("hyundai");
        cp.set_openpilot_longitudinal_control(true);
        Config::decode(&capnp::serialize::write_message_to_words(&message)).unwrap()
    }

    #[test]
    fn a_held_paddle_runs_the_controller_as_off_and_its_release_restarts_it() {
        let (config, mut params) = (hyundai(), NoParams);
        let mut loc = Longitudinal::new(&config, &mut params).unwrap();
        let mut input = Inputs::default();
        input.car.speed = 20.;
        input.longitudinal.speed = 22.;
        input.longitudinal.acceleration = 0.5;
        // One controlsd frame with CC.longActive set.
        let mut frame = |loc: &mut Longitudinal, input: &Inputs| {
            let on = active(true, &input.car);
            if !on {
                loc.reset();
            }
            loc.update(&config, &mut params, on, input, None, [-3.5, 2.])
                .unwrap()[0]
        };
        assert!(frame(&mut loc, &input) > 0.);
        assert_eq!(loc.state, State::Pid);
        input.car.paddle_pause = true;
        assert_eq!(frame(&mut loc, &input), 0.);
        assert_eq!(loc.state, State::Off, "what resets the planner");
        input.car.paddle_pause = false;
        assert!(frame(&mut loc, &input) > 0.);
        assert_eq!(loc.state, State::Pid);
        assert!(!active(false, &input.car), "never on without longActive");
    }

    #[test]
    fn stopping_history_tracks_the_sanitized_command() {
        let limits = [-2., 1.];
        let mut last = 0.;
        assert_eq!(limit_accel(2., limits, &mut last), 1.);
        assert_eq!(last, 1.);
        assert!(limit_accel(f64::NAN, limits, &mut last).is_nan());
        assert_eq!(last, 0.);
        assert_eq!(limit_accel(-3., limits, &mut last), -2.);
        assert_eq!(last, -2.);
    }

    #[test]
    fn tuning_reuses_buffers_and_keeps_the_previous_set_on_a_bad_value() {
        let mut gains = Gains::constants(1., 0., 1.);
        let buffers = (gains.p.y.as_ptr(), gains.i.y.as_ptr());
        apply_tuning(&mut gains, 2., 0.1, 0.9);
        assert_eq!(buffers, (gains.p.y.as_ptr(), gains.i.y.as_ptr()));
        for [p, i, f] in [
            [f64::NAN, 1., 0.],
            [3., f64::INFINITY, 0.],
            [3., 1., f64::NEG_INFINITY],
        ] {
            apply_tuning(&mut gains, p, i, f);
            assert_eq!(gains.p.y, [2.]);
            assert_eq!(gains.i.y, [0.1]);
            assert_eq!(gains.f, 0.9);
        }
    }

    #[test]
    fn coasting_needs_current_clear_radar_and_a_matching_plan() {
        let mut input = Inputs::default();
        input.stop_object_inputs = true;
        input.model_checks = true;
        input.car.can_valid = true;
        input.car.speed = 21.;
        input.car.cruise = 72.;
        input.longitudinal.cruise_target = 72.;
        input.longitudinal.cruise_source = true;
        input.longitudinal.coast_target = 20.;
        input.longitudinal.coast_percent = 10;
        assert!(eligible_relief(true, &input, 1.) > 0.);
        input.stop_object_inputs = false;
        assert_eq!(eligible_relief(true, &input, 1.), 0.);
        input.stop_object_inputs = true;
        input.longitudinal.has_lead = true;
        assert_eq!(eligible_relief(true, &input, 1.), 0.);
        input.longitudinal.has_lead = false;
        input.car.can_timeout = true;
        assert_eq!(eligible_relief(true, &input, 1.), 0.);
        input.car.can_timeout = false;
        input.model_checks = false;
        assert_eq!(eligible_relief(true, &input, 1.), 0.);
        input.model_checks = true;
        assert!(eligible_relief(true, &input, 1.) > 0.);
    }
}
