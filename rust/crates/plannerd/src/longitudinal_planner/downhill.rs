use super::{coasting::Conditions, CarrotPlanner, Input, LongitudinalPlanner};
use crate::{
    car_state::CarState,
    carrot::{Navigation, XState},
    downhill::{DownhillInput, Roll},
    radar::Radar,
};
use openpilot_control_policy::math::minimum;

/// The lower of the navigation's cap and the posted limit, km/h. Only a posted limit
/// of now counts: without an app, carrot-man keeps the last one while the car gives none.
fn road_limit_of(navigation: &Navigation, car_limit: f64) -> Option<f64> {
    let live = navigation.external_navigation_connected || car_limit > 0.;
    (live && (30. ..=130.).contains(&navigation.road_limit))
        .then(|| minimum(navigation.desired_speed, navigation.road_limit))
}

/// No car ahead, and none that may come; no lane change, and none that the driver asks for.
fn road_free(carrot: &CarrotPlanner, car: &CarState, radar: &Radar) -> bool {
    !(radar.lead_one.status
        || radar.lead_two.status
        || radar.lead_cut_in_risk.status
        || carrot.atc_active
        || carrot.lane_change_active
        || car.left_blinker
        || car.right_blinker)
}

impl LongitudinalPlanner {
    /// The cruise speed and acceleration of a car that rolls downhill, for this cycle's MPC.
    pub(super) fn update_downhill(
        &mut self,
        input: &Input<'_>,
        carrot: &CarrotPlanner,
        conditions: &Conditions,
        curve: bool,
        clock: &mut impl FnMut() -> f64,
    ) -> Option<Roll> {
        let car = input.carrot.car;
        let limit = input
            .carrot
            .current_navigation(clock)
            .and_then(|navigation| road_limit_of(navigation, car.speed_limit))
            .map(|kph| kph / 3.6 * self.cluster_ratio);
        let stop_line = self.stop_line_decision.as_ref().is_some_and(|d| d.active);
        self.downhill.update(&DownhillInput {
            enabled: self.steady_cruise(input, carrot, conditions)
                && !stop_line
                && matches!(
                    carrot.x_state,
                    XState::Lead | XState::Cruise | XState::E2eCruise
                ),
            restart: conditions.reset,
            free: !curve
                && conditions.cutin.is_none()
                && road_free(carrot, car, input.carrot.radar),
            percent: f64::from(self.coasting_percent),
            set_speed: conditions.cruise_kph,
            target: conditions.cruise,
            speed: car.v_ego,
            limit,
            pitch: input.pitch,
            dt: self.dt,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{parameters::Parameters, Error};

    #[test]
    fn only_a_posted_limit_of_now_counts() {
        let limit = |desired_speed: f64, road_limit: f64, app: bool, car: f64| {
            let navigation = Navigation {
                desired_speed,
                road_limit,
                external_navigation_connected: app,
                ..Navigation::default()
            };
            road_limit_of(&navigation, car)
        };
        // From the car, from an app, and left over from the last road.
        assert_eq!(limit(200., 100., false, 100.), Some(100.));
        assert_eq!(limit(200., 100., true, 0.), Some(100.));
        assert_eq!(limit(200., 100., false, 0.), None);
        // An app that knows none for this road, and no limit sign's number.
        assert_eq!(limit(200., 0., true, 100.), None);
        assert_eq!(limit(200., 200., false, 200.), None);
        // A camera or a curve below it.
        assert_eq!(limit(53., 100., false, 100.), Some(53.));
        assert_eq!(limit(107., 100., true, 0.), Some(100.));
    }

    #[test]
    fn any_car_ahead_or_change_of_lane_is_in_the_way() {
        struct Settings;
        impl Parameters for Settings {
            fn integer(&mut self, _: &'static str) -> Result<i32, Error> {
                Ok(3)
            }
            fn float(&mut self, _: &'static str) -> Result<f64, Error> {
                Ok(0.)
            }
        }
        let check = |change: fn(&mut CarrotPlanner, &mut CarState, &mut Radar)| {
            let mut carrot = CarrotPlanner::new(&mut Settings).unwrap();
            let (mut car, mut radar) = (CarState::default(), Radar::default());
            change(&mut carrot, &mut car, &mut radar);
            road_free(&carrot, &car, &radar)
        };
        assert!(check(|_, _, _| ()));
        for blocked in [
            check(|_, _, radar| radar.lead_one.status = true),
            check(|_, _, radar| radar.lead_two.status = true),
            check(|_, _, radar| radar.lead_cut_in_risk.status = true),
            check(|_, car, _| car.left_blinker = true),
            check(|_, car, _| car.right_blinker = true),
            check(|carrot, _, _| carrot.lane_change_active = true),
            check(|carrot, _, _| carrot.atc_active = true),
        ] {
            assert!(!blocked);
        }
    }
}
