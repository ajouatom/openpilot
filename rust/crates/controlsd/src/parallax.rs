//! carrot-wip `controls/lib/carrot_cruise.py`, CarrotCruiseMode 1–3: a
//! fresh Parallax request is used only inside the ordinary permissions, and
//! only while the driver has Carrot Cruise on and touches no pedal.
use crate::{
    inputs::{Inputs, Parallax},
    parameters::Parameters,
    Error,
};

impl Parallax {
    pub fn decel_only(&self) -> bool {
        self.mode == 3 && matches!(self.section, 4 | 5)
    }
    pub fn steers(&self) -> bool {
        self.mode == 2 || (self.mode == 3 && matches!(self.section, 1 | 3))
    }
    fn selected(&self, input: &Inputs) -> bool {
        let cs = &input.car;
        if self.mode != 3 {
            return matches!(self.mode, 1 | 2) && cs.carrot_cruise;
        }
        if !matches!(self.section, 1 | 3..=5)
            || cs.parallax_auto != self.section
            || cs.steering_pressed
            || cs.cancel
            || cs.brake_hold
            || cs.parking_brake
            || !cs.drive
            || !cs.can_valid
        {
            return false;
        }
        if self.section == 1 {
            return true;
        }
        let p = &input.longitudinal;
        if cs.standstill
            || cs.blinker
            || p.fcw
            || p.stop
            || p.traffic_state == 1
            || p.signal_blocked
        {
            return false;
        }
        !self.decel_only()
            || ((25. ..82.).contains(&(cs.speed * 3.6))
                && p.acceleration.is_finite()
                && !self.stop
                && self.curvature == 0.
                && self.acceleration < p.acceleration.min(0.))
    }
}

/// Deceleration-only sections trim the final PID output. They never change
/// its integral, target speed or the request to stop.
pub fn brake_trim(request: Option<Parallax>, previous: f64, output: f64) -> f64 {
    match request {
        Some(r) if r.decel_only() && r.acceleration < 0. => (output - r.acceleration)
            .max(0.)
            .min(previous + 0.005)
            .min(0.35),
        _ => 0.,
    }
}

/// The request this control frame may use.
pub fn candidate(
    input: &Inputs,
    longitudinal: bool,
    params: &mut impl Parameters,
) -> Result<Option<Parallax>, Error> {
    let cs = &input.car;
    let Some(request) = input.model.parallax else {
        return Ok(None);
    };
    let usable = longitudinal
        && request.selected(input)
        && !(cs.brake || cs.gas || cs.soft_hold)
        && input.parallax_inputs
        && (0. ..0.2).contains(&(input.now - request.frame_time as f64 * 1e-9))
        && (-3.5..=2.).contains(&request.acceleration)
        && request.curvature.is_finite()
        && params.integer("CarrotCruiseMode")? == i32::from(request.mode);
    Ok(usable.then_some(request))
}

/// carrot-wip `controls/lib/parallax_steering.py` (b90ea9e312): when an
/// admitted Parallax request may steer. It yields to the driver's hands, a
/// lane change and the unwinding after a turn; the longitudinal channel is
/// not affected.
#[derive(Clone, Copy, Debug, Default)]
pub struct Steering {
    pub active: bool,
    turn: f64,
    exit_until: f64,
    hold_until: f64,
}
impl Steering {
    pub fn select(&mut self, input: &Inputs, request: Option<Parallax>, lateral: bool) -> bool {
        let (now, model) = (input.now, &input.model);
        self.active = false;
        if !lateral {
            *self = Self::default();
            return false;
        }
        // Observed even while the request is refused: a turn desire can end
        // several seconds before the wheel unwinds.
        let turning = model.turn != 0;
        if turning {
            self.turn = f64::from(model.turn);
            self.exit_until = now + 6.;
        }
        if input.car.steering_pressed || model.lane_changing {
            // Bridge short gaps in steeringPressed and the end of a lane change.
            self.hold_until = self.hold_until.max(now + 0.75);
        }
        let Some(request) = request.filter(Parallax::steers) else {
            return false;
        };
        // Positive curvature turns right. A renewed request into the old turn
        // is refused once the normal path is straight or points the other way.
        if !turning
            && now < self.exit_until
            && self.turn * model.desired_curvature <= 0.
            && self.turn * request.curvature > 0.003
        {
            self.hold_until = self.hold_until.max(self.exit_until);
        }
        self.active = now >= self.hold_until;
        self.active
    }

    /// The curvature to aim at: small highway corrections through a 100 ms
    /// filter, faded out before bends; a large new request and every other
    /// case go straight through.
    pub fn target(input: &Inputs, raw: f64, previous: f64, dt: f64) -> f64 {
        let (cs, model) = (&input.car, &input.model);
        if cs.speed <= 20. || cs.blinker || model.lane_change || !model.no_desire {
            return raw;
        }
        let accel = raw.abs().max(previous.abs()) * cs.speed * cs.speed;
        let weight = 1f64
            .min((cs.speed - 20.) / 2.)
            .min((0.8 - accel).max(0.) / 0.4);
        raw + weight * (-dt / 0.1).exp() * (previous - raw)
    }
}

/// `longitudinal_targets`: acceleration, speed and stop. Parallax can only
/// ask for less than the plan; the plan's stronger braking always stays.
pub fn targets(request: Option<Parallax>, input: &Inputs) -> (f64, f64, bool) {
    let plan = &input.longitudinal;
    let Some(request) = request.filter(|r| !r.decel_only()) else {
        return (plan.acceleration, plan.speed, plan.stop);
    };
    let mut speed = plan.speed;
    if request.acceleration < plan.acceleration {
        speed = speed.min((input.car.speed + 0.05 * request.acceleration).max(0.));
    }
    let acceleration = plan.acceleration.min(request.acceleration);
    (acceleration, speed, plan.stop || request.stop)
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Mode(i32);
    impl Parameters for Mode {
        fn integer(&mut self, _: &'static str) -> Result<i32, Error> {
            Ok(self.0)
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
    fn request() -> Inputs {
        let mut input = Inputs {
            now: 10.1,
            parallax_inputs: true,
            ..Inputs::default()
        };
        input.car.carrot_cruise = true;
        input.car.speed = 10.;
        input.longitudinal.acceleration = 0.5;
        input.longitudinal.speed = 10.2;
        input.model.parallax = Some(Parallax {
            mode: 2,
            section: 0,
            acceleration: -1.,
            curvature: 0.01,
            stop: false,
            frame_time: 10_000_000_000,
        });
        input
    }

    #[test]
    fn any_pedal_an_old_frame_or_another_mode_drops_the_request() {
        let used =
            |input: &Inputs, long, mode| candidate(input, long, &mut Mode(mode)).unwrap().is_some();
        assert!(used(&request(), true, 2));
        assert!(!used(&request(), true, 1) && !used(&request(), true, 0));
        assert!(!used(&request(), false, 2));
        let changes: [fn(&mut Inputs); 8] = [
            |i| i.car.carrot_cruise = false,
            |i| i.car.gas = true,
            |i| i.car.brake = true,
            |i| i.car.soft_hold = true,
            |i| i.parallax_inputs = false,
            |i| i.now = 10.21,
            |i| i.model.parallax.as_mut().unwrap().acceleration = 2.1,
            |i| i.model.parallax.as_mut().unwrap().curvature = f64::NAN,
        ];
        for change in changes {
            let mut input = request();
            change(&mut input);
            assert!(!used(&input, true, 2));
        }
    }

    #[test]
    fn it_only_ever_asks_for_less_than_the_plan() {
        let mut input = request();
        let parallax = input.model.parallax;
        assert_eq!(targets(None, &input), (0.5, 10.2, false));
        let (acceleration, speed, stop) = targets(parallax, &input);
        assert_eq!((acceleration, stop), (-1., false));
        assert!((speed - 9.95).abs() < 1e-9);
        input.longitudinal.acceleration = -2.;
        input.longitudinal.stop = true;
        assert_eq!(targets(parallax, &input), (-2., 10.2, true));
    }

    #[test]
    fn automatic_braking_cannot_start_steer_or_override_the_plan() {
        let automatic = || {
            let mut i = request();
            i.car.carrot_cruise = false;
            i.car.drive = true;
            i.car.can_valid = true;
            i.car.parallax_auto = 4;
            let r = i.model.parallax.as_mut().unwrap();
            r.mode = 3;
            r.section = 4;
            r.curvature = 0.;
            i
        };
        let i = automatic();
        let auto = |input: &Inputs| candidate(input, true, &mut Mode(3)).unwrap();
        let r = auto(&i);
        assert!(!r.unwrap().steers());
        assert_eq!(targets(r, &i), targets(None, &i));
        assert_eq!(brake_trim(r, 0., 0.), 0.005);
        assert_eq!(brake_trim(r, 0.35, 0.), 0.35);
        assert_eq!(brake_trim(r, 0.2, -1.1), 0.);
        assert_eq!(brake_trim(None, 0.2, 0.), 0.);
        let changes: [fn(&mut Inputs); 10] = [
            |i| i.car.parallax_auto = 5,
            |i| i.car.gas = true,
            |i| i.car.standstill = true,
            |i| i.car.steering_pressed = true,
            |i| i.car.blinker = true,
            |i| i.longitudinal.stop = true,
            |i| i.longitudinal.signal_blocked = true,
            |i| i.longitudinal.acceleration = -1.5,
            |i| i.model.parallax.as_mut().unwrap().curvature = 0.01,
            |i| i.model.parallax.as_mut().unwrap().stop = true,
        ];
        for change in changes {
            let mut changed = automatic();
            change(&mut changed);
            assert!(auto(&changed).is_none());
        }
    }

    #[test]
    fn parallax_steering_yields_to_the_driver_and_after_a_turn() {
        let mut input = request();
        let parallax = input.model.parallax;
        let mut steering = Steering::default();
        assert!(steering.select(&input, parallax, true));
        assert!(!steering.select(&input, parallax, false));
        // The driver's hands, then 0.75 s more.
        input.car.steering_pressed = true;
        assert!(!steering.select(&input, parallax, true));
        input.car.steering_pressed = false;
        input.now += 0.7;
        assert!(!steering.select(&input, parallax, true));
        input.now += 0.1;
        assert!(steering.select(&input, parallax, true));
        // A right turn ends; the path is straight again and Parallax still
        // asks for the right: held until 6 s after the turn.
        input.model.turn = 1;
        assert!(steering.select(&input, parallax, true));
        let turn_end = input.now;
        input.model.turn = 0;
        input.now += 1.;
        assert!(!steering.select(&input, parallax, true));
        input.now = turn_end + 6.;
        assert!(steering.select(&input, parallax, true));
        // A request the model does not steer with is never selected.
        assert!(!steering.select(&input, None, true));
    }

    #[test]
    fn small_highway_corrections_are_smoothed_and_bends_are_not() {
        let mut input = request();
        input.model.no_desire = true;
        input.car.speed = 30.;
        let smoothed = Steering::target(&input, 0.0002, 0., 0.01);
        assert!(smoothed > 0. && smoothed < 0.0002 * 0.2);
        // 0.002 1/m at 30 m/s is 1.8 m/s2: a bend, straight through.
        assert_eq!(Steering::target(&input, 0.002, 0., 0.01), 0.002);
        input.car.blinker = true;
        assert_eq!(Steering::target(&input, 0.0002, 0., 0.01), 0.0002);
        input.car.blinker = false;
        input.car.speed = 15.;
        assert_eq!(Steering::target(&input, 0.0002, 0., 0.01), 0.0002);
    }
}
