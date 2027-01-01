//! carrot `controls/lib/carrot_cruise.py`: use a fresh optional Carrot Cruise
//! candidate only inside the normal control permissions.
use crate::{
    inputs::{Inputs, Parallax},
    parameters::Parameters,
    Error,
};
use openpilot_control_policy::math::{maximum, minimum};

// carState.parallaxAutoState and the echoed parallaxSection.
const SECTION: u8 = 1;
const CROSSING: u8 = 3;
const CURVE: u8 = 4;
const STOPPED_LEAD: u8 = 5;

pub fn decel_only(action: &Parallax) -> bool {
    action.mode == 3 && matches!(action.section, CURVE | STOPPED_LEAD)
}

pub fn uses_steering(action: &Parallax) -> bool {
    action.mode == 2 || (action.mode == 3 && matches!(action.section, SECTION | CROSSING))
}

/// Only trims the normal PID result. Never feeds back a modified speed,
/// integral or stop request.
pub fn brake_trim(action: &Parallax, previous: f64, output: f64) -> f64 {
    if !decel_only(action) || action.acceleration >= 0. {
        return 0.;
    }
    minimum(
        minimum(0.35, previous + 0.5 * 0.01),
        maximum(0., output - action.acceleration),
    )
}

/// `enabled` is `longitudinal::active`: CC.longActive without a held paddle.
pub fn candidate(
    input: &Inputs,
    enabled: bool,
    params: &mut impl Parameters,
) -> Result<Option<Parallax>, Error> {
    let action = input.model.parallax;
    let cs = &input.car;
    let requested = match action.mode {
        1 | 2 => cs.carrot_cruise > 0,
        3 => {
            matches!(action.section, SECTION | CROSSING | CURVE | STOPPED_LEAD)
                && cs.parallax_auto_state == action.section
                && !cs.steering_pressed
                && !cs.cruise_cancel
                && !cs.brake_hold
                && !cs.parking_brake
                && cs.activate_cruise >= 0
                && cs.drive
                && cs.can_valid
        }
        _ => false,
    };
    if !requested
        || !enabled
        || cs.brake
        || cs.gas
        || cs.soft_hold
        || params.integer("CarrotCruiseMode")? != i32::from(action.mode)
        || !input.parallax_services
        || !(0. ..0.2).contains(&(input.now - input.model.timestamp_eof as f64 * 1e-9))
        || !(-3.5..=2.).contains(&action.acceleration)
        || !action.curvature.is_finite()
    {
        return Ok(None);
    }
    if action.mode == 3 && action.section != SECTION {
        let plan = &input.longitudinal;
        if cs.standstill
            || cs.blinker
            || plan.fcw
            || plan.stop
            || plan.traffic_state == 1
            || plan.signal_assist_action == 1
            || matches!(plan.signal_observation_color, 1 | 3)
        {
            return Ok(None);
        }
        if decel_only(&action)
            && (!(25. ..82.).contains(&(cs.speed * 3.6))
                || !plan.acceleration.is_finite()
                || action.stop
                || action.curvature != 0.
                || action.acceleration >= minimum(0., plan.acceleration))
        {
            return Ok(None);
        }
    }
    Ok(Some(action))
}

/// (acceleration, speed, stop) for the controller. Keeps stronger braking,
/// speed constraints, stop requests and the existing jerk controls.
pub fn longitudinal_targets(
    action: Option<&Parallax>,
    speed: f64,
    accel: f64,
    velocity: f64,
    stop: bool,
) -> (f64, f64, bool) {
    let Some(action) = action.filter(|a| !decel_only(a)) else {
        return (accel, velocity, stop);
    };
    let target = minimum(accel, action.acceleration);
    let velocity = if target < accel {
        minimum(velocity, maximum(0., speed + 0.05 * target))
    } else {
        velocity
    };
    (target, velocity, stop || action.stop)
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Mode(i32);
    impl Parameters for Mode {
        fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
            assert_eq!(key, "CarrotCruiseMode");
            Ok(self.0)
        }
        fn float(&mut self, _: &'static str) -> Result<f64, Error> {
            unreachable!()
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

    fn good(mode: u8, section: u8) -> Inputs {
        let mut input = Inputs {
            now: 20.,
            parallax_services: true,
            ..Inputs::default()
        };
        input.model.timestamp_eof = 19_950_000_000;
        input.model.parallax = Parallax {
            mode,
            section,
            acceleration: -0.6,
            ..Parallax::default()
        };
        input.car.speed = 15.;
        input.car.can_valid = true;
        input.car.drive = true;
        input.car.parallax_auto_state = section;
        input.car.carrot_cruise = i32::from(mode != 3);
        input
    }
    fn accepted(input: &Inputs) -> bool {
        candidate(input, true, &mut Mode(i32::from(input.model.parallax.mode)))
            .unwrap()
            .is_some()
    }

    // test_carrot_parallax.py test_controls_gate, plus the mode 3 conditions.
    #[test]
    fn every_missing_permission_rejects_the_candidate() {
        type Break = fn(&mut Inputs);
        let common: &[Break] = &[
            |i| i.car.gas = true,
            |i| i.car.brake = true,
            |i| i.car.soft_hold = true,
            |i| i.parallax_services = false,
            |i| i.model.timestamp_eof -= 300_000_000,
            |i| i.model.timestamp_eof += 60_000_000,
            |i| i.model.parallax.curvature = f64::NAN,
            |i| i.model.parallax.acceleration = f64::NAN,
            |i| i.model.parallax.acceleration = -3.6,
            |i| i.model.parallax.acceleration = 2.1,
            |i| i.model.parallax.mode = 0,
        ];
        let automatic: &[Break] = &[
            |i| i.car.parallax_auto_state = 6,
            |i| i.model.parallax.section = 2,
            |i| i.car.steering_pressed = true,
            |i| i.car.cruise_cancel = true,
            |i| i.car.brake_hold = true,
            |i| i.car.parking_brake = true,
            |i| i.car.activate_cruise = -1,
            |i| i.car.drive = false,
            |i| i.car.can_valid = false,
        ];
        let sections: &[Break] = &[
            |i| i.car.standstill = true,
            |i| i.car.blinker = true,
            |i| i.longitudinal.fcw = true,
            |i| i.longitudinal.stop = true,
            |i| i.longitudinal.traffic_state = 1,
            |i| i.longitudinal.signal_assist_action = 1,
            |i| i.longitudinal.signal_observation_color = 1,
            |i| i.longitudinal.signal_observation_color = 3,
        ];
        let decel: &[Break] = &[
            |i| i.car.speed = 24.9 / 3.6,
            |i| i.car.speed = 82. / 3.6,
            |i| i.longitudinal.acceleration = f64::NAN,
            |i| i.longitudinal.acceleration = -0.6,
            |i| i.model.parallax.stop = true,
            |i| i.model.parallax.curvature = 0.001,
            |i| i.model.parallax.acceleration = 0.,
        ];
        for (mode, section) in [(1, 0), (2, 0), (3, 1), (3, 3), (3, 4), (3, 5)] {
            let mut breaks = common.to_vec();
            if mode == 3 {
                breaks.extend(automatic);
            } else {
                breaks.push(|i| i.car.carrot_cruise = 0);
            }
            if section > 1 {
                breaks.extend(sections);
            }
            if section > 3 {
                breaks.extend(decel);
            }
            assert!(accepted(&good(mode, section)), "{mode}/{section}");
            for (n, change) in breaks.into_iter().enumerate() {
                let mut input = good(mode, section);
                change(&mut input);
                assert!(!accepted(&input), "{mode}/{section} condition {n}");
            }
            let input = good(mode, section);
            // no longActive or a held paddle, then another selected mode.
            assert!(candidate(&input, false, &mut Mode(i32::from(mode)))
                .unwrap()
                .is_none());
            assert!(candidate(&input, true, &mut Mode(0)).unwrap().is_none());
        }
    }

    #[test]
    fn section_requests_ignore_the_signal_and_speed_limits_of_the_others() {
        let mut input = good(3, SECTION);
        input.car.standstill = true;
        input.car.blinker = true;
        input.longitudinal.stop = true;
        input.longitudinal.traffic_state = 1;
        assert!(accepted(&input));
    }

    #[test]
    fn longitudinal_limits() {
        let mut action = Parallax {
            acceleration: -1.,
            ..Parallax::default()
        };
        let targets = longitudinal_targets;
        assert_eq!(targets(None, 10., 0.4, 11., false), (0.4, 11., false));
        assert_eq!(
            targets(Some(&action), 10., 0.4, 11., false),
            (-1., 9.95, false)
        );
        assert_eq!(targets(Some(&action), 10., -2., 8., true), (-2., 8., true));
        action.stop = true;
        assert_eq!(
            targets(Some(&action), 0., 0.1, 0.01, false),
            (-1., 0., true)
        );
        (action.mode, action.section) = (3, CURVE);
        assert_eq!(
            targets(Some(&action), 10., 0.4, 11., false),
            (0.4, 11., false)
        );
    }
}
