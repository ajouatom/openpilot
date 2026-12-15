use crate::{
    config::{Config, Torque, Tuning},
    inputs::{CarState, Inputs, LiveParameters},
    interface::ControlInterface,
    parameters::Parameters,
    torque_neural::Neural,
    Error,
};
use openpilot_control_policy::{
    math::clip,
    pid::{Gain, Pid, Step},
    vehicle::VehicleModel,
};

#[derive(Clone, Copy)]
pub struct Request<'a> {
    pub config: &'a Config,
    pub vm: &'a VehicleModel,
    pub input: &'a Inputs,
    pub live: &'a LiveParameters,
    pub active: bool,
    pub curvature: f64,
    pub limited: bool,
    pub curvature_limited: bool,
}

#[derive(Default)]
pub struct Log {
    pub active: bool,
    pub angle: f64,
    pub rate: f64,
    pub desired: f64,
    pub error: f64,
    pub p: f64,
    pub i: f64,
    pub d: f64,
    pub f: f64,
    pub output: f64,
    pub actual_accel: f64,
    pub desired_accel: f64,
    pub saturated: bool,
}
pub struct Lateral {
    pub saturation: f64,
    pub limit: f64,
    pub pid: Option<Pid>,
    pub torque: Option<Torque>,
    pub defaults: Option<Torque>,
    pub custom: i32,
    pub frame: u64,
    pub neural: Option<Neural>,
}

// The physical response path divides by the acceleration factor. Apply
// the three coefficients together, preserving the last usable calibration.
fn set_scale(torque: &mut Torque, factor: f32, offset: f32, friction: f32) -> bool {
    if !factor.is_finite() || factor <= 0. || !offset.is_finite() || !friction.is_finite() {
        return false;
    }
    torque.factor = factor;
    torque.offset = offset;
    torque.friction = friction;
    true
}

fn set_constant(gain: &mut Gain, value: f64) {
    gain.x.clear();
    gain.x.push(0.);
    gain.y.clear();
    gain.y.push(value);
}

impl Lateral {
    pub fn new(
        config: &Config,
        interface: &ControlInterface,
        params: &mut impl Parameters,
    ) -> Result<Self, Error> {
        let mut out = Self {
            saturation: 0.,
            limit: config.saturation_time,
            pid: None,
            torque: None,
            defaults: None,
            custom: 0,
            frame: 0,
            neural: None,
        };
        if !config.angle {
            match &config.tuning {
                Tuning::Pid(gains) => out.pid = Some(Pid::new(gains.clone(), [-1., 1.])),
                Tuning::Torque(torque) => {
                    out.pid = Some(Pid::new(torque.gains.clone(), [-1., 1.]));
                    out.torque = Some(torque.clone());
                    out.defaults = Some(torque.clone());
                    out.custom = params.integer("LateralTorqueCustom")?;
                    out.neural = Some(Neural::new(config, interface, params)?);
                }
                Tuning::Other => return Err(Error::Contract("unsupported lateral tuning")),
            }
        }
        Ok(out)
    }
    pub fn reset(&mut self) {
        self.saturation = 0.;
        if self.torque.is_none() {
            if let Some(pid) = &mut self.pid {
                pid.reset();
            }
        }
    }
    pub(crate) fn saturation(
        &mut self,
        saturated: bool,
        car: &CarState,
        limited: bool,
        curvature_limited: bool,
        minimum: f64,
    ) -> bool {
        if (saturated || curvature_limited)
            && car.speed > minimum
            && !limited
            && !car.steering_pressed
        {
            self.saturation += 0.01;
        } else {
            self.saturation -= 0.01;
        }
        self.saturation = clip(self.saturation, 0., self.limit);
        self.saturation > self.limit - 1e-3
    }
    pub fn live(&mut self, input: &Inputs) {
        if self.custom <= 0 && input.torque_checks && input.torque.use_params {
            if let Some(torque) = &mut self.torque {
                let live = &input.torque;
                set_scale(torque, live.factor, live.offset, live.friction);
            }
        }
    }
    pub(crate) fn refresh(&mut self, params: &mut impl Parameters) -> Result<(), Error> {
        self.frame += 1;
        if !self.frame.is_multiple_of(10) {
            return Ok(());
        }
        let custom = params.integer("LateralTorqueCustom")?;
        let torque = self
            .torque
            .as_mut()
            .ok_or(Error::Contract("torque tuning"))?;
        let defaults = self
            .defaults
            .as_ref()
            .ok_or(Error::Contract("torque defaults"))?;
        if custom > 0 {
            let factor = (params.float("LateralTorqueAccelFactor")? * 0.001) as f32;
            let friction = (params.float("LateralTorqueFriction")? * 0.001) as f32;
            let p = params.float("LateralTorqueKpV")? * 0.01;
            let i = params.float("LateralTorqueKiV")? * 0.01;
            let f = params.float("LateralTorqueKf")? * 0.01;
            let d = params.float("LateralTorqueKd")? * 0.01;
            let pid = self.pid.as_mut().ok_or(Error::Contract("torque PID"))?;
            if ![p, i, f, d].into_iter().all(f64::is_finite) {
                return Ok(());
            }
            if !set_scale(torque, factor, defaults.offset, friction) {
                return Ok(());
            }
            set_constant(&mut pid.gains.p, p);
            set_constant(&mut pid.gains.i, i);
            set_constant(&mut pid.gains.d, d);
            pid.gains.f = f;
        } else if self.custom > 0 {
            // Turned off (1 -> 0): back to the car's values, gains included.
            // carrot checked `> 1`, which the 0..1 setting never reaches, so
            // the custom values stayed until restart.
            torque.factor = defaults.factor;
            torque.friction = defaults.friction;
            torque.offset = defaults.offset;
            if let Some(pid) = self.pid.as_mut() {
                pid.gains = defaults.gains.clone();
            }
        }
        self.custom = custom;
        Ok(())
    }
    pub fn update(
        &mut self,
        interface: &ControlInterface,
        params: &mut impl Parameters,
        request: Request<'_>,
    ) -> Result<(f64, f64, Log), Error> {
        let Request {
            config,
            vm,
            input,
            live,
            active,
            curvature,
            limited,
            curvature_limited,
        } = request;
        let cs = &input.car;
        if config.angle {
            let angle = if active {
                vm.steer(-curvature, cs.speed, live.roll)?.to_degrees() + live.offset
            } else {
                cs.steer_angle
            };
            let log = Log {
                active,
                angle: cs.steer_angle,
                desired: if cs.steering_pressed {
                    cs.steer_angle
                } else {
                    angle
                },
                saturated: self.saturation(
                    (angle - cs.steer_angle).abs() > 3.,
                    cs,
                    limited,
                    curvature_limited,
                    5.,
                ),
                ..Log::default()
            };
            return Ok((0., angle, log));
        }
        if self.torque.is_some() {
            return self.torque_update(interface, params, request);
        }
        let no_offset = vm.steer(-curvature, cs.speed, live.roll)?.to_degrees();
        let angle = no_offset + live.offset;
        let mut log = Log {
            angle: cs.steer_angle,
            rate: cs.steer_rate,
            desired: angle,
            error: angle - cs.steer_angle,
            ..Log::default()
        };
        let pid = self.pid.as_mut().ok_or(Error::Contract("lateral PID"))?;
        let output = if active {
            let mut step = Step::new(
                log.error,
                cs.speed,
                interface.identity.steer_feedforward(no_offset, cs.speed),
            );
            step.driver_override = cs.steering_pressed;
            let output = pid.update(step)?;
            log.active = true;
            log.p = pid.p;
            log.i = pid.i;
            log.f = pid.f;
            log.output = output;
            log.saturated = self.saturation(
                1. - output.abs() < 1e-3,
                cs,
                limited,
                curvature_limited,
                10.,
            );
            output
        } else {
            pid.reset();
            0.
        };
        Ok((output, angle, log))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_control_policy::pid::Gains;

    struct Settings {
        custom: i32,
        factor: f64,
        feedforward: f64,
    }

    impl Parameters for Settings {
        fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
            assert_eq!(key, "LateralTorqueCustom");
            Ok(self.custom)
        }

        fn float(&mut self, key: &'static str) -> Result<f64, Error> {
            Ok(match key {
                "LateralTorqueAccelFactor" => self.factor,
                "LateralTorqueFriction" => 250.,
                "LateralTorqueKpV" => 125.,
                "LateralTorqueKiV" => 50.,
                "LateralTorqueKf" => self.feedforward,
                "LateralTorqueKd" => 25.,
                _ => unreachable!(),
            })
        }

        fn boolean(&mut self, _: &'static str) -> Result<bool, Error> {
            unreachable!()
        }

        fn string(&mut self, _: &'static str) -> Result<Option<String>, Error> {
            unreachable!()
        }

        fn put_integer(&mut self, _: &'static str, _: i32) -> Result<(), Error> {
            unreachable!()
        }

        fn put_boolean(&mut self, _: &'static str, _: bool) -> Result<(), Error> {
            unreachable!()
        }
    }

    fn controller() -> Lateral {
        let defaults = Torque {
            gains: Gains::constants(1., 0., 1.),
            factor: 2.,
            offset: 0.125,
            friction: 0.5,
            steering_angle: true,
            deadzone: 0.,
        };
        Lateral {
            saturation: 0.,
            limit: 1.,
            pid: Some(Pid::new(defaults.gains.clone(), [-1., 1.])),
            torque: Some(defaults.clone()),
            defaults: Some(defaults),
            custom: 0,
            frame: 9,
            neural: None,
        }
    }

    #[test]
    fn custom_torque_is_atomic_and_reuses_the_gain_buffers() -> Result<(), Error> {
        let mut lateral = controller();
        let mut settings = Settings {
            custom: 1,
            factor: 3000.,
            feedforward: 75.,
        };
        let gains = &lateral.pid.as_ref().unwrap().gains;
        let buffers = (gains.p.x.as_ptr(), gains.i.y.as_ptr(), gains.d.y.as_ptr());
        lateral.refresh(&mut settings)?;
        assert_eq!(lateral.custom, 1);
        for (factor, feedforward) in [(0., 100.), (f64::NAN, 100.), (5000., f64::INFINITY)] {
            settings.factor = factor;
            settings.feedforward = feedforward;
            lateral.frame += 9;
            lateral.refresh(&mut settings)?;
            let torque = lateral.torque.as_ref().unwrap();
            assert_eq!((torque.factor, torque.friction), (3., 0.25));
            let gains = &lateral.pid.as_ref().unwrap().gains;
            let next = (gains.p.x.as_ptr(), gains.i.y.as_ptr(), gains.d.y.as_ptr());
            assert_eq!(buffers, next);
            assert_eq!(gains.p.y, [1.25]);
            assert_eq!(gains.i.y, [0.5]);
            assert_eq!(gains.d.y, [0.25]);
            assert_eq!(gains.f, 0.75);
        }
        settings.custom = 0;
        lateral.frame += 9;
        lateral.refresh(&mut settings)?;
        assert_eq!(lateral.custom, 0);
        assert_eq!(lateral.torque.as_ref().unwrap().factor, 2.);
        assert_eq!(lateral.pid.as_ref().unwrap().gains.d.y, [0.]);
        Ok(())
    }

    #[test]
    fn invalid_live_torque_keeps_the_last_complete_calibration() {
        let mut lateral = controller();
        let mut input = Inputs::default();
        input.torque_checks = true;
        input.torque.use_params = true;
        input.torque.factor = 3.;
        input.torque.offset = 0.25;
        input.torque.friction = 0.75;
        lateral.live(&input);
        for (factor, offset, friction) in [
            (0., 1., 1.),
            (-1., 1., 1.),
            (f32::INFINITY, 1., 1.),
            (1., f32::NAN, 1.),
            (1., 1., f32::NAN),
        ] {
            input.torque.factor = factor;
            input.torque.offset = offset;
            input.torque.friction = friction;
            lateral.live(&input);
            let torque = lateral.torque.as_ref().unwrap();
            let kept = (torque.factor, torque.offset, torque.friction);
            assert_eq!(kept, (3., 0.25, 0.75));
        }
    }
}
