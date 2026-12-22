//! carrot `controls/lib/parallax_steering.py`: selects only the lateral
//! channel. Longitudinal admission stays in `carrot_cruise`.
use crate::{
    carrot_cruise::uses_steering,
    inputs::{CarState, Model, Parallax},
};
use openpilot_control_policy::math::{maximum, minimum};

#[derive(Default)]
pub struct ParallaxSteering {
    pub active: bool,
    turn: i8,
    exit_until: f64,
    hold_until: f64,
}
impl ParallaxSteering {
    pub fn select(
        &mut self,
        now: f64,
        cs: &CarState,
        model: &Model,
        action: Option<&Parallax>,
        lateral: bool,
    ) -> bool {
        if !lateral {
            *self = Self::default();
            return false;
        }
        self.active = false;
        // Observe even while candidate() rejects the automatic section or a
        // pedal is held. A turn desire can end several seconds before the
        // steering wheel unwinds.
        if model.turn != 0 {
            self.turn = model.turn;
            self.exit_until = now + 6.;
        }
        if cs.steering_pressed || model.lane_changing {
            // Bridge short gaps in steeringPressed and the end of the change.
            self.hold_until = maximum(self.hold_until, now + 0.75);
        }
        let Some(action) = action.filter(|action| uses_steering(action)) else {
            return false;
        };
        // Positive curvature turns right. Veto a renewed request into the old
        // turn once the normal path has straightened or points the other way.
        let turn = f64::from(self.turn);
        if model.turn == 0
            && now < self.exit_until
            && turn * model.desired_curvature <= 0.
            && turn * action.curvature > 0.003
        {
            self.hold_until = maximum(self.hold_until, self.exit_until);
        }
        self.active = now >= self.hold_until;
        self.active
    }
}

/// Fades the 100 ms filter out before bends. Does not delay a large new
/// request or filter the first straight samples out of a sharp bend.
pub fn target(cs: &CarState, model: &Model, raw: f64, previous: f64) -> f64 {
    if cs.speed <= 20. || cs.blinker || model.lane_change || model.desire_requested {
        return raw;
    }
    let accel = maximum(raw.abs(), previous.abs()) * cs.speed.powi(2);
    let weight = minimum(
        minimum(1., (cs.speed - 20.) / 2.),
        maximum(0., (0.8 - accel) / 0.4),
    );
    raw + weight * (-0.01f64 / 0.1).exp() * (previous - raw)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame() -> (ParallaxSteering, CarState, Model, Parallax) {
        let cs = CarState {
            speed: 29.,
            ..CarState::default()
        };
        let action = Parallax {
            mode: 2,
            ..Parallax::default()
        };
        (ParallaxSteering::default(), cs, Model::default(), action)
    }

    #[test]
    fn normal_steering_through_a_lane_change_and_its_release() {
        for mode in [2, 3] {
            let (mut gate, cs, mut model, mut action) = frame();
            (action.mode, action.section) = (mode, 1);
            model.lane_change = true; // preLaneChange
            assert!(gate.select(0., &cs, &model, Some(&action), true));
            model.lane_changing = true;
            assert!(!gate.select(0.1, &cs, &model, Some(&action), true));
            (model.lane_change, model.lane_changing) = (false, false);
            assert!(!gate.select(0.2, &cs, &model, Some(&action), true));
            assert!(gate.select(1., &cs, &model, Some(&action), true));
        }
    }

    #[test]
    fn exit_reversal_and_reset() {
        for turn in [-1, 1] {
            let sign = f64::from(turn);
            let (mut gate, mut cs, mut model, mut action) = frame();
            cs.speed = 5.;
            model.turn = turn;
            assert!(!gate.select(1., &cs, &model, None, true));
            model.turn = 0;
            model.desired_curvature = sign * 0.012;
            action.curvature = sign * 0.028;
            assert!(gate.select(4., &cs, &model, Some(&action), true));
            model.desired_curvature = -sign * 0.006;
            assert!(!gate.select(4.1, &cs, &model, Some(&action), true));
            action.curvature = 0.;
            assert!(!gate.select(4.4, &cs, &model, Some(&action), true));
            assert!(gate.select(7.1, &cs, &model, Some(&action), true));
            model.turn = turn;
            assert!(gate.select(8., &cs, &model, Some(&action), true));
            assert!(!gate.select(8.1, &cs, &model, Some(&action), false));
            model.turn = 0;
            action.curvature = sign * 0.03;
            assert!(gate.select(8.2, &cs, &model, Some(&action), true));
        }
    }

    #[test]
    fn intervention_without_a_candidate_and_no_longitudinal_promotion() {
        let (mut gate, mut cs, model, mut action) = frame();
        cs.steering_pressed = true;
        assert!(!gate.select(0., &cs, &model, Some(&action), true));
        assert!(!gate.select(1., &cs, &model, None, true));
        cs.steering_pressed = false;
        assert!(!gate.select(1.5, &cs, &model, Some(&action), true));
        assert!(gate.select(1.8, &cs, &model, Some(&action), true));
        action.mode = 1;
        assert!(!gate.select(2., &cs, &model, Some(&action), true));
        (action.mode, action.section) = (3, 4);
        assert!(!gate.select(3., &cs, &model, Some(&action), true));
        assert!(!gate.active);
    }

    #[test]
    fn filters_only_on_highway_straights() {
        let (_, mut cs, mut model, _) = frame();
        let raw = 0.0002;
        let first = target(&cs, &model, raw, 0.);
        assert!(0. < first && first < raw * 0.11);
        assert_eq!(target(&cs, &model, -0.003, 0.), -0.003);
        assert_eq!(target(&cs, &model, raw, -0.003), raw);
        cs.speed = 20.;
        assert_eq!(target(&cs, &model, raw, 0.), raw);
        (cs.speed, cs.blinker) = (29., true);
        assert_eq!(target(&cs, &model, raw, 0.), raw);
        (cs.blinker, model.desire_requested) = (false, true);
        assert_eq!(target(&cs, &model, raw, 0.), raw);
    }
}
