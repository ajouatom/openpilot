use super::{settings::Settings, speed::current_speed, CarState};
use openpilot_navd::stock_turn::Turn;

const COMFORT_DECEL: f64 = 1.0;
const MIN_MARGIN: f64 = 8.;
const MAX_TICK_GAP: f64 = 0.25;

#[derive(Clone, Copy, Debug)]
pub struct Junction {
    pub turn: Turn,
    pub distance: f64,
}

#[derive(Clone, Debug, Default)]
pub struct Profile {
    last: Option<(Turn, f64, f64)>,
}

impl Profile {
    pub fn update(
        &mut self,
        settings: &Settings,
        input: Option<(&CarState, Junction)>,
        now: f64,
    ) -> Option<(f64, &'static str)> {
        let previous = self.last.take();
        let (car, junction) = input.filter(|(car, _)| {
            settings.vehicle_route_drive
                && car.can_valid
                && !car.can_timeout
                && !car.gas_pressed
                && !car.brake_pressed
        })?;
        let city = junction.turn.city;
        let (target, end_seconds, source) = if city {
            if !matches!(settings.auto_turn_control, 2 | 3) {
                return None;
            }
            (
                settings.auto_turn_speed,
                settings.auto_turn_end,
                "stock_turn",
            )
        } else {
            if !settings.vehicle_curve_control
                || !settings.vehicle_ramp_curve_control
                || !car.vehicle_navi_curve_is_ramp
            {
                return None;
            }
            (
                car.vehicle_navi_curve_target_speed,
                settings.vehicle_curve_control_end,
                "stock_ramp",
            )
        };
        let decel = settings.deceleration.min(COMFORT_DECEL);
        let ratio = if (0.5..=1.2).contains(&car.v_clu_ratio) {
            car.v_clu_ratio
        } else {
            1.
        };
        let target_ms = target * ratio / 3.6;
        let ego = car.v_ego;
        let cruise = car.v_cruise.min(145.);
        if !settings.deceleration.is_finite()
            || decel <= 0.
            || !(1. ..=145.).contains(&target)
            || !(target..255.).contains(&car.v_cruise)
            || !ego.is_finite()
            || !end_seconds.is_finite()
        {
            return None;
        }

        let margin = (target_ms * end_seconds).max(MIN_MARGIN);
        let start = (ego.powi(2) - target_ms.powi(2)).max(0.) / (2. * decel) + margin;
        let continuous = previous.filter(|(turn, stamp, _)| {
            *turn == junction.turn && (0. ..=MAX_TICK_GAP).contains(&(now - stamp))
        });
        if continuous.is_none() && (junction.distance > start || ego <= target_ms) {
            return None;
        }
        let physical_cap = current_speed(
            junction.distance,
            (target_ms * 3.6, margin / target_ms),
            decel,
        );
        // A fresh profile starts from the car's own speed, not the set speed:
        // starting at cruise would waste seconds descending to where the car
        // already is, then arrive at the junction above the target.
        let fresh_start = cruise.min((ego * 3.6 / ratio).max(physical_cap / ratio));
        let (stamp, last_cap) =
            continuous.map_or((now, fresh_start), |(_, stamp, cap)| (stamp, cap));
        // Bound the descending target even if the junction is first matched
        // late or the position estimate jumps. The planner's cruise path and
        // its existing filters handle release as soon as the match is lost.
        // While the same junction stays matched the cap never rises: a
        // re-match that moves the junction further away must not lift it.
        let cap = (physical_cap / ratio)
            .max(last_cap.min(cruise) - decel * 3.6 / ratio * (now - stamp))
            .min(last_cap)
            .min(cruise);
        self.last = Some((junction.turn, now, cap));
        (cap < cruise).then_some((cap, source))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn settings() -> Settings {
        serde_json::from_value(serde_json::json!({
            "bump_speed": 28., "bump_time": 1., "bump_end_distance": 0.,
            "control_end": 0., "rear_hold_distance": 0., "control_mode": 2,
            "vehicle_can_control": 1, "school_control": false, "camera_control_mode": 0,
            "safety_factor": 1., "deceleration": 1.6, "countdown_mode": 0,
            "turn_speed_mode": 0, "map_turn_factor": 1., "auto_turn_speed": 32.,
            "auto_turn_map_change": 0, "auto_turn_control": 2, "auto_turn_end": 1.,
            "curve_lower_limit": 0., "is_metric": true, "road_limit_offset": -1.,
            "curve_factor": 0., "language": "en", "vehicle_route_drive": true
        }))
        .unwrap()
    }

    fn approaching() -> (CarState, Junction) {
        (
            CarState {
                can_valid: true,
                v_ego: 16.,
                v_cruise: 57.6,
                ..CarState::default()
            },
            Junction {
                turn: Turn {
                    epoch: 1,
                    stamp: 2,
                    side: 2,
                    city: true,
                },
                distance: 220.,
            },
        )
    }

    #[test]
    fn late_right_turn_starts_without_a_step_and_never_descends_above_comfort_decel() {
        let settings = settings();
        let (car, mut junction) = approaching();
        let mut profile = Profile::default();
        assert_eq!(profile.update(&settings, Some((&car, junction)), 0.), None);
        junction.distance = 22.;
        assert_eq!(profile.update(&settings, Some((&car, junction)), 1.), None);
        let mut previous = car.v_cruise;
        for tick in 1..=200 {
            let now = 1. + f64::from(tick) * 0.05;
            let (cap, reason) = profile
                .update(&settings, Some((&car, junction)), now)
                .unwrap();
            assert_eq!(reason, "stock_turn");
            assert!((previous - cap) / (0.05 * 3.6) <= COMFORT_DECEL + 1e-9);
            previous = cap;
        }
        junction.distance = 7.;
        for tick in 1..=120 {
            let now = 11. + f64::from(tick) * 0.05;
            let (cap, _) = profile
                .update(&settings, Some((&car, junction)), now)
                .unwrap();
            assert!((previous - cap) / (0.05 * 3.6) <= COMFORT_DECEL + 1e-9);
            previous = cap;
        }
        assert!((previous - 32.).abs() < 1e-9);
        assert_eq!(profile.update(&settings, None, 18.), None);
        assert_eq!(
            profile.update(&settings, Some((&car, junction)), 18.05),
            None
        );
    }

    #[test]
    fn a_car_below_the_set_speed_starts_descending_from_its_own_speed() {
        let settings = settings();
        let (mut car, mut junction) = approaching();
        car.v_cruise = 80.;
        car.v_ego = 40. / 3.6;
        junction.distance = 25.;
        let mut profile = Profile::default();
        let (cap, _) = profile
            .update(&settings, Some((&car, junction)), 1.)
            .unwrap();
        assert!(cap <= 40. + 1e-9, "starts at the car's speed, got {cap}");
        let (next, _) = profile
            .update(&settings, Some((&car, junction)), 1.05)
            .unwrap();
        assert!(next < cap);
        assert!((cap - next) / (0.05 * 3.6) <= COMFORT_DECEL + 1e-9);
    }

    #[test]
    fn a_rematch_further_away_never_lifts_the_cap() {
        let settings = settings();
        let (mut car, mut junction) = approaching();
        car.v_cruise = 80.;
        car.v_ego = 40. / 3.6;
        junction.distance = 25.;
        let mut profile = Profile::default();
        let (mut previous, _) = profile
            .update(&settings, Some((&car, junction)), 1.)
            .unwrap();
        for (tick, distance) in [(1, 45.), (2, 60.), (3, 24.), (4, 45.)] {
            junction.distance = distance;
            let (cap, _) = profile
                .update(
                    &settings,
                    Some((&car, junction)),
                    1. + f64::from(tick) * 0.05,
                )
                .unwrap();
            assert!(
                cap <= previous + 1e-9,
                "{distance} m lifted {previous} to {cap}"
            );
            previous = cap;
        }
    }

    #[test]
    fn camera_reacquisition_and_driver_set_speed_take_priority() {
        let mut settings = settings();
        settings.camera_control_mode = 1;
        let mut serv = super::super::CarrotServ::new(settings);
        let (mut car, mut junction) = approaching();
        junction.distance = 40.;
        car.speed_limit = 30.;
        car.v_cruise = 80.;
        let mut step = |now, distance, cruise| {
            car.speed_limit_distance = distance;
            car.v_cruise = cruise;
            let input = super::super::TickInput {
                now,
                car: Some(car.clone()),
                selfdrive_alive: true,
                distance_traveled: 0.,
                vision_speed: 250.,
                route_speed: 250.,
                gps: Default::default(),
                nav_instruction: None,
                lane_change_wait: 0,
            };
            let decision = serv.tick_with_stock_junction(input, Some(junction));
            let bytes = crate::wire::carrot(&serv, &decision, "", 1, "").unwrap();
            let msg = capnp::serialize::read_message(&bytes[..], Default::default()).unwrap();
            use openpilot_cereal::log_capnp::event;
            let event::CarrotMan(Ok(man)) =
                msg.get_root::<event::Reader>().unwrap().which().unwrap()
            else {
                panic!("missing carrotMan");
            };
            let cap = man.get_stock_junction_target_speed();
            if decision.source == "stock_turn" {
                assert_eq!(cap, decision.desired_speed as f32);
                assert!(f64::from(cap) <= cruise);
            } else {
                assert_eq!(cap, 0.);
            }
            decision.source
        };
        assert_eq!(step(1., 10., 80.), "hda");
        assert_eq!(step(1.05, 0., 80.), "stock_turn");
        assert_eq!(step(1.10, 10., 80.), "hda");
        assert_ne!(step(1.15, 0., 25.), "stock_turn");
        assert_eq!(step(1.20, 0., 80.), "stock_turn");
    }

    #[test]
    fn gas_override_or_param_off_removes_the_junction_cap() {
        let mut settings = settings();
        let (mut car, mut junction) = approaching();
        junction.distance = 40.;
        let mut profile = Profile::default();
        profile.update(&settings, Some((&car, junction)), 1.);
        assert!(profile
            .update(&settings, Some((&car, junction)), 1.05)
            .is_some());
        car.gas_pressed = true;
        assert_eq!(
            profile.update(&settings, Some((&car, junction)), 1.10),
            None
        );
        car.gas_pressed = false;
        settings.vehicle_route_drive = false;
        let mut serv = super::super::CarrotServ::new(settings);
        let input = super::super::TickInput {
            now: 2.,
            car: Some(CarState {
                speed_bump_distance: 20.,
                ..car
            }),
            selfdrive_alive: true,
            distance_traveled: 0.,
            vision_speed: 250.,
            route_speed: 250.,
            gps: Default::default(),
            nav_instruction: None,
            lane_change_wait: 0,
        };
        let baseline = serv.clone().tick(input.clone());
        let with_match = serv.tick_with_stock_junction(input, Some(junction));
        assert_eq!(baseline.source, "hda_bump");
        assert_eq!(baseline.source, with_match.source);
        assert_eq!(baseline.desired_speed, with_match.desired_speed);
    }
}
