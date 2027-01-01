use crate::{
    carrot_cruise::{brake_trim, decel_only, longitudinal_targets},
    config::Config,
    inputs::{Inputs, Parallax},
    parameters::Parameters,
    ready_follow::{ready_trim, ReadyFollow},
    Error,
};
use openpilot_control_policy::{
    lead_entry::MAX_ENTRY_BRAKE,
    math::{clip, maximum, minimum},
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
    /// The first plan and the first valid carState have come. Until then one of the two speeds
    /// reads 0, and a controlsd that restarts while the cruise drives would brake or pull with
    /// all it has.
    speeds_known: bool,
    pub pid: Pid,
    pub last: f64,
    pub correction: f64,
    /// Extra braking of a decel-only Parallax candidate.
    pub parallax_trim: f64,
    ready: ReadyFollow,
    /// Extra braking of `ready`.
    pub ready_trim: f64,
    pub stopping_accel: f64,
    /// Seconds left of the second after the driver released the gas.
    pub recent_gas: f64,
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

/// Brands whose gains no setting may change (carrot `_refresh_longitudinal_tuning`).
fn fixed_gains(config: &Config) -> Option<Gains> {
    match config.brand.as_str() {
        "hyundai" if !ray_pedal_control(config) => Some(Gains::constants(1., 0., 1.)),
        // Toyota's own controller closes the acceleration loop at the PCM send
        // rate; a second one here would correct the same error twice.
        "toyota" => Some(Gains::constants(0., 0., 1.)),
        _ => None,
    }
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
        if fixed_gains(config).is_some() {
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
        let gains = fixed_gains(config).unwrap_or_else(|| config.long_gains.clone());
        let mut out = Self {
            state: State::Off,
            speeds_known: false,
            pid: Pid::new(gains, [-1e308, 1e308]),
            last: 0.,
            correction: 0.,
            parallax_trim: 0.,
            ready: ReadyFollow::default(),
            ready_trim: 0.,
            stopping_accel: 0.,
            recent_gas: 0.,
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
        self.parallax_trim = 0.;
        self.ready_trim = 0.;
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
                    if config.starting_state && self.speeds_known {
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
    #[allow(clippy::too_many_arguments)]
    pub fn update(
        &mut self,
        config: &Config,
        params: &mut impl Parameters,
        active: bool,
        input: &Inputs,
        limits: [f64; 2],
        parallax: Option<&Parallax>,
        entry: Option<f64>,
    ) -> Result<[f64; 3], Error> {
        let waits = active && parallax.is_none() && self.recent_gas == 0.;
        let ready = self.ready.update(input, waits, params);
        self.recent_gas = if input.car.gas {
            1.
        } else {
            maximum(0., self.recent_gas - 0.01)
        };
        self.speeds_known |= input.long_time != 0 && input.car.can_valid;
        let plan = &input.longitudinal;
        let (acceleration, speed, stop) = longitudinal_targets(
            parallax,
            input.car.speed,
            plan.acceleration,
            plan.speed,
            plan.stop,
        );
        // No plan yet: a car that brakes goes on braking as it does.
        let acceleration = if active && input.long_time == 0 {
            minimum(acceleration, input.car.accel)
        } else {
            acceleration
        };
        let decel = parallax.filter(|action| decel_only(action));
        self.reads += 1;
        if self.reads >= 100 {
            self.reads = 0;
            self.refresh_stop(params)?;
        } else if self.reads == 10 {
            self.refresh_tuning(config, params)?;
        }
        self.pid.low = limits[0];
        self.pid.high = limits[1];
        self.transition(config, active, input, stop);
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
                let relief = if parallax.is_none() || decel.is_some() {
                    eligible_relief(config.openpilot_long, input, limits[1])
                } else {
                    0.
                };
                if relief == 0. {
                    self.correction = 0.;
                }
                // Not off: that makes the planner start over, and a car that brakes then brakes
                // less for seconds.
                let error = if !self.speeds_known {
                    0.
                } else if config.brand == "toyota" {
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
        let output = if self.state == State::Pid {
            let fixed = config.brand == "hyundai" && !ray_pedal_control(config);
            let entry = entry.filter(|_| parallax.is_none());
            reentry(input, output, fixed && self.recent_gas > 0., entry)
        } else {
            output
        };
        self.parallax_trim = match decel {
            Some(action)
                if active
                    && self.state == State::Pid
                    && !stop
                    && (0. ..=0.2).contains(&input.plan_age) =>
            {
                brake_trim(action, self.parallax_trim, output)
            }
            _ => 0.,
        };
        self.ready_trim = match ready {
            Some(ready)
                if self.state == State::Pid
                    && !stop
                    && entry.is_none()
                    && (0. ..=0.2).contains(&input.plan_age) =>
            {
                ready_trim(self.ready_trim, ready, output, plan.acceleration)
            }
            _ => 0.,
        };
        let output = output - self.parallax_trim - self.ready_trim;
        let accel = limit_accel(output, limits, &mut self.last);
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

/// carrot-wip bb2e1232b. On re-entry the reset plan can still contain the
/// driver's positive aEgo: never add propulsion toward a close, slowing lead
/// then. The preview may replace stale propulsion, never soften braking.
fn reentry(input: &Inputs, mut output: f64, after_gas: bool, entry: Option<f64>) -> f64 {
    let (cs, lead) = (&input.car, &input.radar.lead);
    if after_gas
        && output > 0.
        && !cs.gas
        && 0.3 < cs.speed
        && cs.speed < 3.
        && lead.status
        && lead.radar
        && 0. < lead.distance
        && lead.distance < 8.
        && lead.relative_speed < -0.2
    {
        output = 0.;
    }
    match entry {
        Some(entry)
            if !input.longitudinal.stop
                && !cs.gas
                && !cs.brake
                && (0. ..=0.12).contains(&input.plan_age)
                && (-MAX_ENTRY_BRAKE..=0.).contains(&entry) =>
        {
            minimum(output, entry)
        }
        _ => output,
    }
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
        && cs.carrot_cruise == 0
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
    fn a_restarted_controller_follows_the_plan_alone_until_it_knows_both_speeds() {
        let config = Config {
            starting_state: true,
            start_accel: 1.,
            ..hyundai()
        };
        // (a plan has come, CAN valid, speed) -> command
        let car_first = [(false, true, 21., -1.), (true, true, 21., -2.5)];
        let plan_first = [(true, false, 0., -1.5), (true, true, 21., -2.5)];
        for order in [car_first, plan_first] {
            let mut loc = Longitudinal::new(&config, &mut NoParams).unwrap();
            // The last one: a later gap changes nothing.
            for (plan, valid, speed, expected) in
                order.into_iter().chain([(true, false, 21., -2.5)])
            {
                let mut input = Inputs::default();
                if plan {
                    input.long_time = 1;
                    (input.longitudinal.speed, input.longitudinal.acceleration) = (20., -1.5);
                }
                (input.car.can_valid, input.car.speed) = (valid, speed);
                input.car.accel = if valid { -1. } else { 0. };
                let [accel, ..] = loc
                    .update(&config, &mut NoParams, true, &input, [-3.5, 2.], None, None)
                    .unwrap();
                assert_eq!((accel, loc.state), (expected, State::Pid));
            }
        }
        let mut input = Inputs::default();
        input.car.accel = -1.;
        let mut loc = Longitudinal::new(&config, &mut NoParams).unwrap();
        let off = loc
            .update(
                &config,
                &mut NoParams,
                false,
                &input,
                [-3.5, 2.],
                None,
                None,
            )
            .unwrap();
        assert_eq!(off, [0.; 3], "nor a target while off");
    }

    #[test]
    fn a_held_paddle_runs_the_controller_as_off_and_its_release_restarts_it() {
        let (config, mut params) = (hyundai(), NoParams);
        let mut loc = Longitudinal::new(&config, &mut params).unwrap();
        let mut input = Inputs::default();
        input.car.speed = 20.;
        input.longitudinal.speed = 22.;
        input.longitudinal.acceleration = 0.5;
        (input.car.can_valid, input.long_time) = (true, 1);
        // One controlsd frame with CC.longActive set.
        let mut frame = |loc: &mut Longitudinal, input: &Inputs| {
            let on = active(true, &input.car);
            if !on {
                loc.reset();
            }
            loc.update(&config, &mut params, on, input, [-3.5, 2.], None, None)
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
    fn toyota_passes_the_plan_through_whatever_the_stored_gains() {
        let (mut config, mut params) = (hyundai(), NoParams);
        let mut input = Inputs::default();
        input.car.speed = 20.;
        input.car.accel = 0.1;
        input.longitudinal.speed = 20.;
        input.longitudinal.acceleration = -0.2;
        let mut last = |config: &Config| {
            let mut loc = Longitudinal::new(config, &mut params).unwrap();
            // Past the first two reads of the settings (all 0 here).
            (0..120)
                .map(|_| {
                    loc.update(config, &mut params, true, &input, [-3.5, 2.], None, None)
                        .unwrap()[0]
                })
                .collect::<Vec<_>>()
        };
        config.long_gains = Gains::constants(1., 0., 1.);
        config.brand = "toyota".into();
        assert_eq!(last(&config), [-0.2; 120]);
        // Another brand takes the stored gains at its 10th frame.
        config.brand = "ford".into();
        assert_eq!(last(&config)[8..10], [-0.2, 0.]);
    }

    fn near_lead(speed: f64, target: f64, closing: f64) -> Inputs {
        let mut input = Inputs::default();
        input.car.speed = speed;
        input.longitudinal.speed = speed;
        input.longitudinal.acceleration = target;
        input.long_time = 1;
        input.radar.lead.status = true;
        input.radar.lead.radar = true;
        input.radar.lead.distance = 5.5;
        input.radar.lead.relative_speed = -closing;
        input
    }

    #[test]
    fn a_gas_release_behind_a_close_slowing_lead_adds_no_propulsion() {
        let config = hyundai();
        for (closing, target, expected) in [(1., 0.4, 0.), (1., -0.4, -0.4), (-0.3, 0.4, 0.4)] {
            let mut loc = Longitudinal::new(&config, &mut NoParams).unwrap();
            let mut input = near_lead(1.8, target, closing);
            let mut frame = |input: &Inputs, active: bool| {
                loc.update(
                    &config,
                    &mut NoParams,
                    active,
                    input,
                    [-3.5, 2.],
                    None,
                    None,
                )
                .unwrap()[0]
            };
            input.car.gas = true;
            frame(&input, false);
            input.car.gas = false;
            for _ in 0..35 {
                frame(&input, false);
            }
            assert_eq!(frame(&input, true), expected);
            for _ in 0..100 {
                frame(&input, true);
            }
            assert_eq!(frame(&input, true), target, "one second later");
        }
    }

    #[test]
    fn a_preview_never_commands_while_off_or_weakens_braking() {
        let config = hyundai();
        for (active, target, preview, age, expected) in [
            (false, 0.4, -0.2, 0., 0.),
            (true, 0.4, -0.2, 0., -0.2),
            (true, -1.5, -0.2, 0., -1.5),
            (true, 0.4, -0.2, 0.5, 0.4),
            (true, 0.4, f64::NAN, 0., 0.4),
            (true, 0.4, -0.5, 0., 0.4),
        ] {
            let mut input = near_lead(1.8, target, 1.);
            input.plan_age = age;
            let frame = |input: &Inputs, action: Option<&Parallax>| {
                let mut loc = Longitudinal::new(&config, &mut NoParams).unwrap();
                let (limits, entry) = ([-3.5, 2.], Some(preview));
                loc.update(&config, &mut NoParams, active, input, limits, action, entry)
                    .unwrap()[0]
            };
            assert_eq!(frame(&input, None), expected);
            // A Parallax candidate rules the preview out.
            let action = Parallax {
                mode: 1,
                acceleration: 1.,
                ..Parallax::default()
            };
            let plain = if active { target } else { 0. };
            assert_eq!(frame(&input, Some(&action)), plain);
            input.car.brake = true;
            assert!(frame(&input, None) <= 0., "stopping");
        }
    }

    #[test]
    fn a_moving_preview_hands_over_to_the_planner() {
        use openpilot_control_policy::lead_entry::{Lead, LeadEntry, Sample, Source};

        let config = hyundai();
        for speed in [11., 22.22, 33.33] {
            let mut loc = Longitudinal::new(&config, &mut NoParams).unwrap();
            let mut observer = LeadEntry::controller();
            let mut input = near_lead(speed, 0.46, 3.);
            input.entry = Sample {
                current: true,
                speed,
                accel: 0.2,
                ready: true,
                source: Source::Cruise,
                desired_distance: 1.5 * speed,
                lead: Lead {
                    tracked: true,
                    track: 22,
                    distance: 1.5 * speed,
                    relative_speed: -3.,
                    speed: speed - 3.,
                    accel: -0.8,
                    probability: 0.99,
                    ..Lead::default()
                },
                ..Sample::default()
            };
            for i in 0..15 {
                let active = i >= 12;
                input.entry.now = 1. + f64::from(i) * 0.01;
                input.entry.radar_time = (input.entry.now * 1e9) as u64 - 1_000_000;
                input.entry.lead.distance -= 0.03;
                input.entry.gas = !active;
                input.car.gas = !active;
                if i == 14 {
                    input.longitudinal.acceleration = -1.5;
                }
                let entry = observer.update(&input.entry, true, active);
                let output = loc
                    .update(
                        &config,
                        &mut NoParams,
                        active,
                        &input,
                        [-3.5, 2.],
                        None,
                        entry,
                    )
                    .unwrap()[0];
                let expected = match i {
                    0..12 => 0.,
                    14 => -1.5,
                    _ => -0.02 * f64::from(i - 11),
                };
                assert!((output - expected).abs() < 1e-9, "{speed} {i} {output}");
            }
        }
    }

    fn trimmed(section: u8) -> Parallax {
        Parallax {
            mode: 3,
            section,
            acceleration: -2.,
            ..Parallax::default()
        }
    }
    fn step(loc: &mut Longitudinal, input: &Inputs, action: Option<&Parallax>) -> [f64; 3] {
        loc.update(
            &hyundai(),
            &mut NoParams,
            true,
            input,
            [-3.5, 2.],
            action,
            None,
        )
        .unwrap()
    }

    #[test]
    fn a_ready_forecast_trims_the_pid_alone_and_never_a_stop() {
        use crate::ready_follow::tests::{sample, Mode};
        let config = hyundai();
        let new = || Longitudinal::new(&config, &mut NoParams).unwrap();
        let (mut stock, mut assisted) = (new(), new());
        let run = |loc: &mut Longitudinal, i: &Inputs, entry, action: Option<&Parallax>| {
            loc.update(&config, &mut Mode(3), true, i, [-3.5, 2.], action, entry)
                .unwrap()
        };
        for tick in 0..150 {
            let mut input = sample(1 + tick / 5);
            input.model.ready.as_mut().unwrap().accel = -2.;
            let [accel, target, jerk] = run(&mut assisted, &input, None, None);
            input.model.ready = None;
            let [plain, same_target, same_jerk] = run(&mut stock, &input, None, None);
            let trim = ((f64::from(tick) - 49.) * 0.005).clamp(0., 0.35);
            assert!((plain - trim - accel).abs() < 1e-12, "tick {tick}");
            assert_eq!((target, jerk), (same_target, same_jerk));
            assert_eq!(assisted.pid.i, stock.pid.i);
        }
        let input = sample(31);
        run(&mut assisted, &input, Some(-0.3), None);
        assert_eq!(assisted.ready_trim, 0.);
        run(&mut assisted, &input, None, None);
        assert!(assisted.ready_trim > 0.);
        run(&mut assisted, &input, None, Some(&trimmed(4)));
        assert_eq!(assisted.ready_trim, 0.);
        for frame in 32..50 {
            let mut input = sample(frame);
            input.longitudinal.stop = true;
            run(&mut assisted, &input, None, None);
            assert_eq!(assisted.ready_trim, 0.);
        }
    }

    // test_cruise_coasting.py test_parallax_brake_trim_is_bounded_and_preserves_pid_and_stop
    #[test]
    fn a_decel_only_candidate_adds_a_bounded_trim_and_leaves_the_pid_alone() {
        for section in [4, 5] {
            let new = || Longitudinal::new(&hyundai(), &mut NoParams).unwrap();
            let (mut stock, mut assisted) = (new(), new());
            let mut input = Inputs::default();
            input.car.speed = 15.;
            input.car.accel = -0.2;
            input.longitudinal.speed = 15.;
            input.longitudinal.acceleration = -0.2;
            let action = trimmed(section);
            for tick in 1..=100 {
                let [plain, target, _] = step(&mut stock, &input, None);
                let [accel, same, _] = step(&mut assisted, &input, Some(&action));
                let trim = (f64::from(tick) * 0.005).min(0.35);
                assert!((plain - trim - accel).abs() < 1e-12, "{tick}");
                assert_eq!((target, stock.pid.i), (same, assisted.pid.i));
                assert_eq!(assisted.last, accel);
            }
            assert!(assisted.parallax_trim > 0.);
            input.plan_age = 0.21;
            let plain = step(&mut stock, &input, None);
            assert_eq!(plain, step(&mut assisted, &input, Some(&action)));
            input.plan_age = 0.;
            step(&mut assisted, &input, Some(&action));
            assert_eq!(plain, step(&mut assisted, &input, None));
            // The plan already brakes harder, then asks for a stop.
            input.longitudinal.acceleration = -2.5;
            assert_eq!(
                step(&mut stock, &input, None),
                step(&mut assisted, &input, Some(&action))
            );
            input.longitudinal.stop = true;
            assert_eq!(
                step(&mut stock, &input, None),
                step(&mut assisted, &input, Some(&action))
            );
            assert_eq!(
                (assisted.state, stock.state),
                (State::Stopping, State::Stopping)
            );
            assisted.parallax_trim = 0.2;
            assisted.reset();
            assert_eq!(assisted.parallax_trim, 0.);
        }
    }

    // test_longcontrol_hyundai_tuning.py test_parallax_respects_planner_and_pid_bounds
    #[test]
    fn a_full_candidate_only_lowers_the_planner_target_and_can_request_the_stop() {
        for (request, expected) in [(-0.7, -0.7), (1.5, 0.2)] {
            let mut loc = Longitudinal::new(&hyundai(), &mut NoParams).unwrap();
            let mut input = Inputs::default();
            input.car.speed = 14.;
            input.longitudinal.speed = 14.;
            input.longitudinal.acceleration = 0.2;
            input.long_time = 1;
            let mut action = Parallax {
                mode: 1,
                acceleration: request,
                ..Parallax::default()
            };
            let [accel, target, _] = step(&mut loc, &input, Some(&action));
            assert_eq!(target, expected);
            assert!((-3.5..=2.).contains(&accel) && accel <= 0.2);
            assert_eq!(loc.parallax_trim, 0.);
            assert_eq!(step(&mut loc, &input, None)[1], 0.2);
            action.stop = true;
            step(&mut loc, &input, Some(&action));
            assert_eq!(loc.state, State::Stopping);
        }
    }

    // test_cruise_coasting.py, veto 'parallax_auto'
    #[test]
    fn a_full_candidate_blocks_coasting_and_a_decel_only_one_keeps_it() {
        let mut input = Inputs {
            stop_object_inputs: true,
            model_checks: true,
            ..Inputs::default()
        };
        input.car.can_valid = true;
        input.car.speed = 21.;
        input.car.cruise = 72.;
        input.longitudinal.speed = 20.;
        input.longitudinal.acceleration = -0.2;
        input.longitudinal.cruise_target = 72.;
        input.longitudinal.cruise_source = true;
        input.longitudinal.coast_target = 20.;
        input.longitudinal.coast_percent = 10;
        input.long_time = 1;
        let mut loc = Longitudinal::new(&hyundai(), &mut NoParams).unwrap();
        for _ in 0..300 {
            step(&mut loc, &input, None);
        }
        assert!(loc.last > -0.1 && loc.correction > 0.);
        step(&mut loc, &input, Some(&trimmed(4)));
        assert!(loc.correction > 0.);
        let action = Parallax {
            mode: 1,
            acceleration: 0.5,
            ..Parallax::default()
        };
        let [accel, ..] = step(&mut loc, &input, Some(&action));
        assert!((accel + 1.2).abs() < 1e-12);
        assert_eq!(loc.correction, 0.);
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
