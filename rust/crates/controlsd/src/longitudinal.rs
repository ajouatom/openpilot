use crate::{config::Config, inputs::Inputs, parameters::Parameters, Error};
use openpilot_control_policy::{
    math::{clip, minimum},
    pid::{Gains, Pid, Step},
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    Off,
    Pid,
    Stopping,
    Starting,
}
pub struct Longitudinal {
    pub state: State,
    pub pid: Pid,
    pub last: f64,
    pub correction: f64,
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

impl Longitudinal {
    fn refresh_tuning(
        &mut self,
        config: &Config,
        params: &mut impl Parameters,
    ) -> Result<(), Error> {
        if config.brand == "hyundai" && !ray_pedal_control(config) {
            self.pid.gains = Gains::constants(1., 0., 1.);
        } else if config.long_gains.p.x.len() == 1 && config.long_gains.i.x.len() == 1 {
            self.pid.gains.p.y = vec![params.float("LongTuningKpV")? * 0.01];
            self.pid.gains.i.y = vec![params.float("LongTuningKiV")? * 0.001];
            self.pid.gains.f = params.float("LongTuningKf")? * 0.01;
        }
        Ok(())
    }

    pub fn new(config: &Config, params: &mut impl Parameters) -> Result<Self, Error> {
        let mut out = Self {
            state: State::Off,
            pid: Pid::new(config.long_gains.clone(), [-1e308, 1e308]),
            last: 0.,
            correction: 0.,
            stopping_accel: 0.,
            reads: 0,
        };
        out.refresh_stop(params)?;
        if config.brand == "hyundai" && !ray_pedal_control(config) {
            out.pid.gains = Gains::constants(1., 0., 1.);
        } else if ray_pedal_control(config) {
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
    fn transition(&mut self, config: &Config, active: bool, input: &Inputs) {
        let cs = &input.car;
        let stop = input.longitudinal.stop;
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
        limits: [f64; 2],
    ) -> Result<[f64; 3], Error> {
        self.reads += 1;
        if self.reads >= 100 {
            self.reads = 0;
            self.refresh_stop(params)?;
        } else if self.reads == 10 {
            self.refresh_tuning(config, params)?;
        }
        self.pid.low = limits[0];
        self.pid.high = limits[1];
        self.transition(config, active, input);
        let plan = &input.longitudinal;
        let output = match self.state {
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
                let relief = eligible_relief(config, input, limits[1]);
                if relief == 0. {
                    self.correction = 0.;
                }
                let error = if config.brand == "toyota" {
                    plan.acceleration - input.car.accel
                } else {
                    plan.speed - input.car.speed
                };
                let mut step = Step::new(error, input.car.speed, plan.acceleration);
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
        self.last = clip(output, limits[0], limits[1]);
        Ok([self.last, plan.acceleration, plan.jerk])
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
fn eligible_relief(config: &Config, input: &Inputs, upper: f64) -> f64 {
    let p = &input.longitudinal;
    let cs = &input.car;
    let radar = &input.radar;
    if p.coast_target > 0.
        && p.coast_percent > 0
        && config.openpilot_long
        && (0. ..=0.2).contains(&input.plan_age)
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
            loc.update(&config, &mut params, on, input, [-3.5, 2.])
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
}
