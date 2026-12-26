use super::{CarrotPlanner, Input, LongitudinalPlanner};
use crate::{
    carrot::{Navigation, XState},
    coasting::{Coasting, CoastingInput},
    radar::Radar,
    types::PlannerMode,
};
use openpilot_control_policy::math::minimum;

/// Before the car gains speed, the set gap to the cars ahead must still be there
/// after this many seconds at the higher speed.
const CLEAR: f64 = 12.;

pub(super) struct Conditions {
    pub cruise_kph: f64,
    pub cruise: f64,
    pub reset: bool,
    pub turn_blocked: bool,
    pub cutin: Option<f64>,
}

/// The navigation's cap for the car's own speed, m/s.
fn external_limit(navigation: Option<&Navigation>, cruise_kph: f64, ratio: f64) -> f64 {
    navigation.map_or(250. * (1. / 3.6), |navigation| {
        let desired = navigation.desired_speed;
        let road = navigation.road_limit;
        // A set speed within the posted limit stays within it.
        let within = (30. ..=130.).contains(&road) && cruise_kph <= road + 0.5;
        let cap = if within {
            minimum(desired, road)
        } else {
            desired
        };
        cap * (1. / 3.6) * ratio
    })
}

/// The set gap to both cars ahead is still there after `CLEAR` seconds at this speed.
fn clear(radar: &Radar, follow: f64, stop: f64, speed: f64) -> bool {
    [&radar.lead_one, &radar.lead_two].into_iter().all(|lead| {
        !lead.status
            || lead.d_rel + CLEAR * (lead.v_lead + minimum(0., lead.a_lead_k) - speed)
                > follow * speed + stop
    })
}

impl LongitudinalPlanner {
    /// The cruise speed and acceleration of a rolling car for this cycle's MPC.
    pub(super) fn update_coasting(
        &mut self,
        input: &Input<'_>,
        carrot: &CarrotPlanner,
        conditions: Conditions,
        clock: &mut impl FnMut() -> f64,
    ) -> Option<Coasting> {
        self.coasting_target = 0.;
        if self.coasting_percent <= 0 {
            self.coasting.reset();
            return None;
        }
        let car = input.carrot.car;
        let radar = input.carrot.radar;
        let navigation = input.carrot.current_navigation(clock);
        let current = !input.navigation_seen || navigation.is_some();
        let ratio = if car.v_clu_ratio > 0.5 {
            car.v_clu_ratio
        } else {
            1.
        };
        let stop_line = self.stop_line_decision.as_ref().is_some_and(|d| d.active);
        let enabled = self.vehicle.longitudinal_control
            && !conditions.reset
            && self.reset_decel_timer == 0
            && input.coasting_checks
            && self.mpc.mode == PlannerMode::Acc
            && self.mpc.solution_status == 0
            && current
            && !input.force_deceleration
            && !self.should_stop
            && !self.fcw
            && !stop_line
            && !car.gas_pressed
            && !car.brake_pressed
            && car.carrot_cruise == 0
            && !car.standstill
            && carrot.soft_hold_active == 0
            && matches!(
                carrot.x_state,
                XState::Lead | XState::Cruise | XState::E2eCruise
            );
        let own = carrot.eco_target_speed == 0.
            && (self.cruise_kph - conditions.cruise_kph).abs() < 0.001
            && (carrot.cruise_speed - conditions.cruise).abs() < 0.001;
        let (follow, stop) = (self.mpc.following_time, carrot.config.stop_distance);
        let coasting = self.coasting.update(
            &CoastingInput {
                enabled,
                own,
                free: !conditions.turn_blocked
                    && !carrot.atc_active
                    && !carrot.lane_change_active
                    && !radar.lead_cut_in_risk.status
                    && conditions.cutin.is_none(),
                percent: f64::from(self.coasting_percent),
                set_speed: conditions.cruise_kph,
                target: conditions.cruise,
                speed: car.v_ego,
                external_limit: external_limit(navigation, conditions.cruise_kph, ratio),
                pitch: input.pitch,
                dt: self.dt,
            },
            |speed| clear(radar, follow, stop, speed),
        );
        self.coasting_target = coasting.map_or(0., |coasting| coasting.speed);
        coasting
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lead::Lead;

    #[test]
    fn a_camera_caps_every_roll_and_the_posted_limit_a_set_speed_within_it() {
        let cap = |desired_speed: f64, road_limit: f64, cruise_kph: f64| {
            let navigation = Navigation {
                desired_speed,
                road_limit,
                ..Navigation::default()
            };
            (external_limit(Some(&navigation), cruise_kph, 1.02) * 3.6 / 1.02).round()
        };
        // A camera at 100 km/h: its target is 107 % of that.
        assert_eq!(cap(107., 100., 110.), 107.);
        assert_eq!(cap(107., 100., 100.), 100.);
        // A camera below the posted limit counts for a set speed within that limit, too.
        assert_eq!(cap(53., 100., 40.), 53.);
        // No camera, and a road without a known limit.
        assert_eq!(cap(200., 100., 110.), 200.);
        assert_eq!(cap(107., 0., 100.), 107.);
    }

    #[test]
    fn both_cars_ahead_must_be_far_enough_for_the_higher_speed() {
        let lead = |d_rel: f64, a_lead_k: f64| Lead {
            status: true,
            d_rel,
            v_lead: 100. / 3.6,
            a_lead_k,
            ..Lead::default()
        };
        // At 110 km/h the car comes 33 m closer in 12 s; 1.5 s and 6 m must be left.
        let free = |lead_one, lead_two| {
            let radar = Radar {
                lead_one,
                lead_two,
                ..Radar::default()
            };
            clear(&radar, 1.5, 6., 110. / 3.6)
        };
        let none = Lead::default();
        assert!(free(none, none));
        assert!(free(lead(100., 0.), lead(100., 0.)));
        assert!(!free(lead(60., 0.), none));
        assert!(!free(none, lead(60., 0.)));
        // It slows down.
        assert!(!free(lead(100., -2.), none));
    }
}
