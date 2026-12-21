//! carrot-wip `controls/lib/carrot_cruise.py`, CarrotCruiseMode 1 and 2: a
//! fresh Parallax request is used only inside the ordinary permissions, and
//! only while the driver has Carrot Cruise on and touches no pedal.
use crate::{
    inputs::{Inputs, Parallax},
    parameters::Parameters,
    Error,
};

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
        && cs.carrot_cruise
        && !(cs.brake || cs.gas || cs.soft_hold)
        && input.parallax_inputs
        && (0. ..0.2).contains(&(input.now - request.frame_time as f64 * 1e-9))
        && (-3.5..=2.).contains(&request.acceleration)
        && request.curvature.is_finite()
        && params.integer("CarrotCruiseMode")? == i32::from(request.mode);
    Ok(usable.then_some(request))
}

/// `longitudinal_targets`: acceleration, speed and stop. Parallax can only
/// ask for less than the plan; the plan's stronger braking always stays.
pub fn targets(request: Option<Parallax>, input: &Inputs) -> (f64, f64, bool) {
    let plan = &input.longitudinal;
    let Some(request) = request else {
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
}
