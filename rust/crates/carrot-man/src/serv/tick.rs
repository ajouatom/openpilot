use super::{
    speed::{countdown, current_speed},
    turn::turn_mapping,
    CarrotServ, TickInput,
};
use crate::speed_calib::camera_target_kph;
use serde::Serialize;

#[derive(Clone, Debug, Serialize)]
pub struct Decision {
    pub desired_speed: f64,
    pub source: String,
    pub atc_type: String,
    pub route_speed: f64,
    pub vturn_speed: f64,
    pub published_road_limit: f64,
    pub rear_holding: bool,
    pub rear_remaining: f64,
    pub vehicle_display: (bool, i64, bool),
    pub vehicle_available: bool,
    pub vehicle_curve_display: (f64, bool),
    pub vehicle_junction_display: (u8, u8, i32),
    pub safety_rejection: String,
    pub decel_provider: String,
    pub debug_text: String,
    pub position_speed: f64,
}

impl CarrotServ {
    pub fn tick(&mut self, input: TickInput) -> Decision {
        let car = input.car.as_ref().filter(|_| input.selfdrive_alive);
        let (v_ego, delta) = if let Some(car) = car {
            let delta = if input.distance_traveled.is_finite() && input.distance_traveled >= 0. {
                let moved = input.distance_traveled - self.speed.total_distance;
                self.speed.total_distance = input.distance_traveled;
                moved.max(0.)
            } else {
                0.
            };
            (car.v_ego, delta)
        } else {
            (0., 0.)
        };
        self.gps.bearing = self.update_gps(&input.gps, (v_ego, input.now));
        self.nav.speed_distance = (self.nav.speed_distance - delta).max(-1000.);
        // Waze (100/101) keeps its own alert lifetime outside the Carrot SDI
        // mode (carrot_serv `_external_sdi_active`).
        if !matches!(self.nav.speed_type, 100 | 101)
            && (self.settings.control_mode <= 0
                || (self.nav.speed_type == 22 && self.settings.control_mode < 2)
                || (self.nav.speed_type == 7 && self.settings.control_mode < 3))
        {
            self.disabled_safety = self.safety_identity();
            self.nav.speed_type = -1;
            self.nav.speed_limit = 0.;
            self.nav.speed_distance = 0.;
        }
        self.nav.x_turn_distance -= delta;
        self.nav.x_next_turn_distance -= delta;
        self.nav.active_count = (self.nav.active_count - 1).max(0);
        self.nav.active_sdi_count = (self.nav.active_sdi_count - 1).max(0);
        self.nav.active_kisa_count = (self.nav.active_kisa_count - 1).max(0);
        let route_connected = self.navi_active || self.nav.active_count > 0;
        if route_connected {
            // c5bbdfd8f: a Carrot session owns speed and guidance; Waze must
            // send fresh data after it disconnects, not revive an old link.
            self.nav.active_kisa_count = 0;
        }
        let navigation_changed = self.update_external();
        if !self.speed.external_active {
            if let Some(car) = car.filter(|c| c.speed_limit > 0.) {
                self.nav.road_limit = car.speed_limit;
            }
        }
        let road_changed = self.nav.road_limit != self.nav.last_road_limit;
        self.nav.last_road_limit = self.nav.road_limit;
        self.nav.active_carrot = if self.nav.active_kisa_count > 0 {
            2
        } else if self.nav.active_count > 0 {
            if self.nav.active_sdi_count > 0 {
                2
            } else {
                1
            }
        } else {
            0
        };
        let mut limit_speed = 200.;
        if self.settings.road_limit_offset >= 0.
            && self.nav.active_carrot >= 2
            && (!self.has_control || self.road_limit_valid)
            && self.nav.road_limit >= 30.
        {
            let offset = if self.settings.is_metric {
                self.settings.road_limit_offset
            } else {
                self.settings.road_limit_offset * 0.621371192237334
            };
            limit_speed = self.nav.road_limit + offset;
        }
        if self.nav.active_carrot <= 1 {
            self.nav.speed_type = -1;
            self.nav.turn_info = -1;
            self.nav.next_turn_info = -1;
            self.nav.sdi_type = -1;
            self.nav.block_type = -1;
            self.nav.secondary_block_type = -1;
            self.nav.turn_type = -1;
            self.nav.next_turn_type = -1;
            self.nav.road_category = 8;
            self.nav.goal_distance = 0.;
        }
        let mut debug_text = String::new();
        let mapbox_active = !route_connected && input.nav_instruction.is_some();
        if !route_connected {
            // c5bbdfd8f: Mapbox has no next-TBT field. Never keep an old
            // external turn, or a Mapbox turn once its instruction is stale.
            self.nav.turn_info = -1;
            self.nav.next_turn_info = -1;
            self.nav.x_turn_distance = 0.;
            self.nav.x_next_turn_distance = 0.;
            self.nav.goal_distance = 0.;
            self.nav.goal_time = 0.;
            self.nav.main_text.clear();
            if let Some(instruction) = &input.nav_instruction {
                self.nav.goal_distance = instruction.distance_remaining.trunc();
                self.nav.goal_time = instruction.time_remaining.trunc();
                if self.nav.active_kisa_count <= 0 && instruction.speed_limit > 0. {
                    self.nav.road_limit =
                        (instruction.speed_limit * 3.6).round_ties_even().max(30.);
                }
                self.nav.x_turn_distance = instruction.maneuver_distance.trunc();
                self.nav.main_text = instruction.primary_text.clone();
                self.main_text_python_json = None;
                self.nav.turn_info = -1;
                for kind in [
                    12, 16, 1000, 1001, 1002, 1003, 1006, 1007, 13, 19, 102, 105, 112, 115, 101,
                    104, 111, 114, 7, 44, 17, 75, 76, 118, 6, 43, 73, 74, 123, 124, 117, 131, 132,
                    140, 141, 133, 134, 135, 136, 137, 138, 139, 142, 14, 201, 51, 52, 53, 54, 55,
                    153, 154, 249,
                ] {
                    let mapping = turn_mapping(kind, true);
                    if mapping.0 == instruction.kind && mapping.1 == instruction.modifier {
                        self.nav.turn_info = mapping.2;
                        break;
                    }
                }
                let display = if self.settings.is_metric {
                    self.nav.road_limit
                } else {
                    self.nav.road_limit * 0.621371192237334
                };
                debug_text = format!(
                    "{display:.0},{},{} ",
                    instruction.kind, instruction.modifier
                );
            }
        }
        self.apply_vehicle_tbt(car, delta, input.now, mapbox_active);
        let (rear_speed, rear_remaining) = self.rear_camera(car, delta);
        // GpsSpeedCalib: camera and section targets mean true speed (not
        // cruise, curve or bump targets).
        let (k, clu_ratio) = (
            self.settings.gps_speed_ratio,
            car.map_or(0., |c| c.v_clu_ratio),
        );
        let camera_target = |kph: f64| camera_target_kph(kph, k, clu_ratio);
        let rear_speed = camera_target(rear_speed);
        if self.nav.speed_type < 0
            || (!matches!(self.nav.speed_type, 100 | 101) && self.nav.speed_distance <= 0.)
            || (matches!(self.nav.speed_type, 100 | 101) && self.nav.speed_distance < -250.)
        {
            self.nav.speed_type = -1;
            self.nav.speed_distance = 0.;
            self.nav.speed_limit = 0.;
        }
        if self.nav.turn_info < 0 || self.nav.x_turn_distance < -50. {
            if self.nav.x_turn_distance > 0. {
                self.nav.x_turn_distance = 0.;
            }
            self.nav.turn_info = -1;
            self.nav.x_next_turn_distance = 0.;
            self.nav.next_turn_info = -1;
        }
        let mut sdi_speed = 250.;
        let legacy = self.external_sdi()
            && (self.nav.speed_type != 22 || self.bump_active(self.nav.speed_distance));
        if legacy {
            let safe_sec = if self.nav.speed_type == 22 {
                self.settings.bump_time
            } else {
                self.settings.control_end
            };
            let sdi_limit = if self.nav.speed_type == 22 {
                self.nav.speed_limit
            } else {
                camera_target(self.nav.speed_limit)
            };
            sdi_speed = 250_f64.min(current_speed(
                self.nav.speed_distance,
                (sdi_limit, safe_sec),
                self.settings.deceleration,
            ));
            self.nav.active_carrot = if self.nav.speed_type == 22 { 5 } else { 3 };
            if self.nav.speed_type == 4
                || (matches!(self.nav.speed_type, 100 | 101) && self.nav.speed_distance <= 0.)
            {
                sdi_speed = sdi_limit;
                self.nav.active_carrot = 4;
            }
        }
        let mut vehicle_camera = 250.;
        let mut vehicle_bump = 250.;
        let mut vehicle_curve = 250.;
        let mut vehicle_curve_is_ramp = false;
        let mut school = 250.;
        let mut section = 250.;
        // carrot_serv `_update_map_ramp_curves`: mapsd's ramp curves stand in
        // only while stock navigation has no curve data of its own.
        let ramp_target = car
            .filter(|c| {
                self.settings.vehicle_ramp_curve_control
                    && !self.speed.external_active
                    && self.vehicle_tbt.active
                    && c.vehicle_navi_curve_road_allowed
                    && !Self::vehicle_curve_available(c)
            })
            .map(|_| {
                (
                    self.settings.curve_lower_limit,
                    self.settings.vehicle_curve_speed_factor,
                )
            });
        self.map_ramp.update(
            input.now,
            v_ego,
            self.speed.fork_cancel.paused,
            ramp_target,
            super::map_status::read_ramp_status,
        );
        self.update_bump_passed(car, delta);
        let mut bump_distance = self.speed.bump_hold.update(
            car,
            self.vehicle_bump_enabled(),
            self.settings.bump_end_distance,
            delta,
            input.now,
        );
        if self.speed.bump_passed {
            self.speed.bump_hold.clear();
            bump_distance = 0.;
        }
        if let Some(car) = car {
            if self.vehicle_camera(car) {
                vehicle_camera = current_speed(
                    car.speed_limit_distance,
                    (
                        camera_target(car.speed_limit * self.settings.safety_factor),
                        self.settings.vehicle_control_end,
                    ),
                    self.settings.deceleration,
                );
            }
            if self.bump_active(bump_distance) {
                vehicle_bump = current_speed(
                    bump_distance,
                    (self.settings.bump_speed, self.settings.bump_time),
                    self.settings.deceleration,
                );
                self.nav.active_carrot = 5;
            }
            vehicle_curve = self.vehicle_curve_speed(car);
            vehicle_curve_is_ramp = car.vehicle_navi_curve_is_ramp;
            let map_ramp = self.map_ramp.speed(
                self.settings.vehicle_curve_control_end,
                self.settings.deceleration,
            );
            if map_ramp < vehicle_curve {
                (vehicle_curve, vehicle_curve_is_ramp) = (map_ramp, true);
            }
            if vehicle_curve < 250. {
                self.nav.active_carrot = 6;
            }
            if self.vehicle_school(car) {
                school = 30.;
                self.nav.active_carrot = 6;
            }
            if self.vehicle_section(car) {
                let target = self.section_target(car);
                // card's section average already converts its allowance
                section = if self.settings.section_avg_control {
                    target
                } else {
                    camera_target(target)
                };
                self.nav.active_carrot = 4;
            }
        }
        self.speed.tick_now = input.now;
        let highway = super::atc::highway(
            self.projected.as_ref().map(|p| &p.selection),
            route_connected,
            car,
        );
        // Stock navigation also knows an IC/JC ramp (LinkClass 2), where forks
        // carry ramp speed signs.
        let controlled_access = highway
            || (self.vehicle_tbt.active
                && car.is_some_and(|c| c.can_valid && c.vehicle_navi_curve_road_allowed));
        self.speed.atc_road = (highway, controlled_access);
        let mut atc = self.auto_turn((self.nav.turn_info, self.nav.x_turn_distance), car, true);
        let mut next_atc = self.auto_turn(
            (self.nav.next_turn_info, self.nav.x_next_turn_distance),
            car,
            false,
        );
        self.note_turn(&atc.kind, input.now);
        let curve_floor = self.curve_floor(input.now);
        let atc_mode = if self.vehicle_tbt.active && self.settings.vehicle_navi_atc_separate {
            self.settings.vehicle_navi_atc_mode
        } else {
            self.settings.auto_turn_control
        };
        if !matches!(atc_mode, 2 | 3) {
            atc.desired = 250.;
            next_atc.desired = 250.;
        }
        if !matches!(atc_mode, 1 | 2) {
            atc.kind = "none".into();
        }
        let car_current = car.is_some_and(|c| c.can_valid && !c.can_timeout);
        let gap = self.gap.update(&super::gap::GapInput {
            enabled: self.settings.atc_gap_seek && car_current && !self.off_route,
            now: input.now,
            kind: &atc.kind,
            car,
            waiting: input.lane_change_wait,
            turn_distance: self.nav.x_turn_distance,
            ego_kph: car.map_or(0., cluster_kph),
        });
        // Before the rear camera (carrot_serv `bump_target`).
        let bump_target = if legacy && self.nav.speed_type == 22 {
            (sdi_speed, "bump")
        } else {
            (vehicle_bump, "hda_bump")
        };
        let rear_holding = rear_speed < 250. && rear_speed <= sdi_speed;
        sdi_speed = sdi_speed.min(rear_speed);
        if rear_holding {
            self.nav.active_carrot = 3;
        }
        let sdi_source = if rear_holding {
            "cam"
        } else {
            match self.nav.speed_type {
                22 => "bump",
                4 => "section",
                100 => "police",
                101 => "waze",
                _ => "cam",
            }
        };
        let mode = self.settings.turn_speed_mode;
        let mut vision_cap = if matches!(mode, 1 | 2) {
            input.vision_speed.abs().max(curve_floor)
        } else {
            f64::INFINITY
        };
        if let Some(car) = car {
            if vision_hold(input.path_bend, car.v_ego, self.settings.curve_factor) {
                vision_cap = vision_cap.max(cluster_kph(car));
            }
        }
        let route_speed = (input.route_speed * self.settings.map_turn_factor).max(curve_floor);
        let use_route =
            (mode == 2 && self.nav.x_turn_distance.abs() < 500.) || matches!(mode, 3 | 4);
        let route_cap = if use_route {
            route_speed
        } else {
            f64::INFINITY
        };
        // Do not store a reduced SET to recover later. This candidate
        // expires with its source, before pedal overrides and the planner.
        let (approach, approach_reason) = car
            .filter(|c| {
                car_current
                    && (1.0..=250.0).contains(&c.vehicle_navi_temporary_target)
                    && c.vehicle_navi_temporary_target < c.v_cruise_cluster
            })
            .map_or((250., "road"), |c| {
                let reason = if matches!(c.vehicle_navi_link_class, 2 | 3) {
                    "hda_link"
                } else {
                    "road"
                };
                (c.vehicle_navi_temporary_target, reason)
            });
        let candidates = [
            (
                atc.desired,
                if self.vehicle_tbt.active {
                    "hda_atc"
                } else {
                    "atc"
                },
            ),
            (next_atc.desired, "atc2"),
            (sdi_speed, sdi_source),
            // carrot_serv order: a section ties ahead of the spot camera.
            (section, "hda_section"),
            (vehicle_camera, "hda"),
            (vehicle_bump, "hda_bump"),
            (
                vehicle_curve,
                if vehicle_curve_is_ramp {
                    "hda_ramp"
                } else {
                    "hda_curve"
                },
            ),
            (school, "school"),
            (approach, approach_reason),
            (limit_speed, "road"),
            (gap, "gap"),
            (vision_cap, "vturn"),
            (route_cap, "route"),
        ];
        let (desired, source) = candidates
            .iter()
            .copied()
            .filter(|(speed, _)| speed.is_finite())
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .unwrap_or((250., "none"));
        let (desired_speed, source) = if let Some(car) = car {
            self.navigation_overrides(
                car,
                (desired, source),
                road_changed,
                input.now,
                bump_target,
                &candidates,
            )
        } else {
            (desired, source.into())
        };
        // Shown like the ramp's curves, but on its own in the gas floor: a tap
        // on the ramp's limit must not cancel the curve that follows.
        let source = source.replace("hda_link", "hda_ramp");
        if car.is_some() {
            debug_text.push_str(&format!("route={route_speed:.1}"));
        }
        let (left_speed, speed_distance, speed_rearmed, left_turn, turn_distance, turn_rearmed) =
            if self.settings.countdown_mode > 0 {
                let (speed, sd, sr) = countdown(
                    self.countdown_distance(car),
                    (
                        self.speed.speed_countdown_distance,
                        self.speed.left_speed_seconds,
                    ),
                    v_ego,
                );
                let (turn, td, tr) = countdown(
                    self.nav.x_turn_distance,
                    (
                        self.speed.turn_countdown_distance,
                        self.speed.left_turn_seconds,
                    ),
                    v_ego,
                );
                (speed, sd, sr, turn, td, tr)
            } else {
                (100, 0., false, 100, 0., false)
            };
        self.speed.speed_countdown_distance = speed_distance;
        self.speed.turn_countdown_distance = turn_distance;
        self.speed.left_speed_seconds = left_speed;
        self.speed.left_turn_seconds = left_turn;
        self.countdown_alert(
            if navigation_changed || speed_rearmed || turn_rearmed {
                100
            } else {
                left_speed.min(left_turn)
            },
            &source,
            v_ego * 3.6,
        );
        self.update_command();
        let selection = self.projected.as_ref().map(|p| &p.selection);
        let owner = selection.and_then(|s| s.snapshot.as_ref());
        // 0: the app or KISA knows no limit for this road. The last road's would
        // count as a live one in card.
        let app = owner.is_some() || self.nav.active_kisa_count > 0;
        let road_limit = if app && !self.road_limit_valid {
            0.
        } else {
            self.nav.road_limit
        };
        let safety_rejection = selection
            .and_then(|s| {
                crate::sources::safety::navigation_safety(
                    s,
                    crate::sources::safety::SafetyPolicy {
                        mode: self.settings.control_mode,
                        safety_factor: self.settings.safety_factor,
                        bump_speed_kph: self.settings.bump_speed,
                    },
                )
                .1
            })
            .unwrap_or(if owner.is_some() && !self.external_safety() {
                "passed"
            } else {
                ""
            })
            .into();
        let provider = if matches!(
            source.as_str(),
            "hda" | "hda_bump" | "hda_section" | "hda_curve" | "hda_ramp" | "hda_atc" | "school"
        ) {
            "hda"
        } else if owner.is_some()
            && matches!(
                source.as_str(),
                "cam" | "bump" | "section" | "navi" | "atc" | "atc2" | "route"
            )
        {
            owner.map_or("none", |s| s.source.name())
        } else if source == "vturn" {
            "vision"
        } else {
            "none"
        };
        Decision {
            desired_speed,
            source,
            atc_type: atc.kind,
            route_speed,
            vturn_speed: input.vision_speed,
            published_road_limit: road_limit,
            rear_holding,
            rear_remaining,
            vehicle_display: self.vehicle_display(car),
            vehicle_available: car.is_some_and(|c| c.vehicle_navi_available),
            vehicle_curve_display: self.vehicle_curve_display(car),
            vehicle_junction_display: self.vehicle_junction_display(car),
            safety_rejection,
            decel_provider: provider.into(),
            debug_text,
            position_speed: v_ego * 3.6,
        }
    }
}

/// In a curve the vision limit asks for no less than the present speed while
/// the sharpest point the model sees in the next 6 s stays under 1.4 of the
/// curve's lateral budget, 2.5 m/s2 at most. The car reaches a curve above the
/// curve speed, so carrot's rule kept braking in it and past its apex: on 20
/// curves the owner drove with cruise it asked 14 times for more than 3 km/h
/// less after the apex. By hand the owner takes curves at 2.1-2.3 m/s2 (median,
/// 40-110 km/h). Over the bound it brakes as before, past the apex too, and so
/// it does with no view ahead. From bin9208 779ca69ec.
fn vision_hold(bend: Option<(f64, f64)>, v_ego: f64, factor: f64) -> bool {
    let Some((now, ahead)) = bend.filter(|(n, a)| n.is_finite() && a.is_finite()) else {
        return false;
    };
    if !v_ego.is_finite() || v_ego <= 0. || !factor.is_finite() || factor <= 0. {
        return false;
    }
    let squared = v_ego * v_ego;
    let budget = crate::curve::LATERAL_BUDGET / factor.clamp(0.5, 3.);
    now.abs() * squared >= HOLD_MIN_LAT
        && now.abs().max(ahead.abs()) * squared <= (budget * 1.4).min(HOLD_MAX_LAT)
}
const HOLD_MIN_LAT: f64 = 1.0;
const HOLD_MAX_LAT: f64 = 2.5;

/// The ego speed in the speed targets' units (cluster km/h).
fn cluster_kph(car: &super::types::CarState) -> f64 {
    let ratio = if car.v_clu_ratio > 0.5 && car.v_clu_ratio <= 1.2 {
        car.v_clu_ratio
    } else {
        1.
    };
    car.v_ego * 3.6 / ratio
}

#[cfg(test)]
mod camera_tests {
    use super::{current_speed, CarrotServ, TickInput};
    use crate::{
        navigation::Projected,
        serv::{settings::Settings, CarState},
        sources::{Control, Instruction, Lifecycle, SafetyItem, Selection, Snapshot, Source},
    };

    #[test]
    fn camera_time_follows_the_active_hazard_during_release_and_reacquisition() {
        let root = tempfile::tempdir().unwrap();
        let params = openpilot_params::Params::open(root.path(), "d").unwrap();
        for (key, value) in [
            ("AutoCurveSpeedLowerLimit", "30"),
            ("AutoNaviSpeedCtrlMode", "2"),
            ("VehicleSpeedCameraControlMode", "1"),
            ("AutoNaviSpeedSafetyFactor", "100"),
            ("AutoNaviSpeedDecelRate", "135"),
            ("AutoRoadSpeedLimitOffset", "-1"),
            ("AutoNaviSpeedCtrlEnd", "3"),
            ("VehicleNaviSpeedCtrlEnd", "12"),
        ] {
            params.put(key, value.as_bytes()).unwrap();
        }
        let mut s = CarrotServ::new(Settings::read(&params).unwrap());
        let mut input = TickInput {
            now: 1.,
            car: Some(CarState {
                speed_limit: 60.,
                speed_limit_distance: 180.,
                ..CarState::default()
            }),
            selfdrive_alive: true,
            distance_traveled: 0.,
            vision_speed: 250.,
            path_bend: None,
            route_speed: 250.,
            gps: Default::default(),
            nav_instruction: None,
            lane_change_wait: 0,
        };
        s.nav.active_count = 80;
        s.nav.active_sdi_count = 80;
        let stock = s.tick(input.clone());
        assert_eq!((stock.source.as_str(), stock.desired_speed), ("hda", 60.));
        // The external camera takes priority even when its speed is higher.
        s.nav.speed_type = 1;
        s.nav.speed_limit = 60.;
        s.nav.speed_distance = 180.;
        let external = s.tick(input.clone());
        assert_eq!(external.source, "cam");
        assert_eq!(external.desired_speed, current_speed(180., (60., 3.), 1.35));

        input.distance_traveled = 180.;
        let stock = s.tick(input.clone());
        assert!(s.speed.external_active);
        assert_eq!((stock.source.as_str(), stock.desired_speed), ("hda", 60.));
        input.car.as_mut().unwrap().speed_limit_distance = 0.;
        assert_eq!(s.tick(input.clone()).source, "road");
        input.car.as_mut().unwrap().speed_limit_distance = 180.;
        s.settings.vehicle_control_end = 6.;
        let next_stock = s.tick(input.clone());
        assert_eq!(next_stock.source, "hda");
        assert_eq!(
            next_stock.desired_speed,
            current_speed(180., (60., 6.), 1.35)
        );
        s.nav.speed_type = 1;
        s.nav.speed_limit = 60.;
        s.nav.speed_distance = 180.;
        let next_external = s.tick(input);
        assert_eq!(next_external.source, "cam");
        assert_eq!(next_external.desired_speed, external.desired_speed);
    }

    /// carrot's test_external_navigation_priority fixture, without ATC.
    fn fixture(control_end: f64) -> CarrotServ {
        CarrotServ::new(serde_json::from_value(serde_json::json!({"bump_speed":22.,"bump_time":5.,"bump_end_distance":6.,"control_end":control_end,"rear_hold_distance":100.,"control_mode":2,"vehicle_can_control":1,"school_control":true,"camera_control_mode":1,"safety_factor":1.,"deceleration":1.35,"countdown_mode":2,"turn_speed_mode":0,"map_turn_factor":0.,"auto_turn_speed":0.,"auto_turn_map_change":0,"auto_turn_control":0,"auto_turn_end":0.,"curve_lower_limit":30.,"is_metric":true,"road_limit_offset":-1.,"curve_factor":0.,"language":"en"})).unwrap())
    }

    fn run(s: &mut CarrotServ, car: &CarState, traveled: f64) -> super::Decision {
        s.tick(TickInput {
            now: 1.,
            car: Some(car.clone()),
            selfdrive_alive: true,
            distance_traveled: traveled,
            vision_speed: 250.,
            path_bend: None,
            route_speed: 250.,
            gps: Default::default(),
            nav_instruction: None,
            lane_change_wait: 0,
        })
    }

    /// A legacy packet's timers and SDI (carrot_serv.update).
    fn legacy(s: &mut CarrotServ, (kind, limit, distance): (i64, f64, f64)) {
        (s.nav.active_count, s.nav.active_sdi_count) = (80, 200);
        (s.nav.speed_type, s.nav.speed_limit, s.nav.speed_distance) = (kind, limit, distance);
    }

    fn owner(source: Source, sequence: u64, control: Control) -> Projected {
        Projected {
            selection: Selection {
                snapshot: Some(Snapshot {
                    source,
                    session_id: "camera".into(),
                    sequence,
                    lifecycle: Lifecycle::Guiding,
                    received_mono_s: 0.,
                    activation_epoch: 0,
                    control,
                    owner_received_mono_s: None,
                    original_json: None,
                }),
                reason: "",
                owner_age_s: None,
                safety_age_s: None,
                road_category_age_s: None,
                projection_revision: 0,
                transport_loss_age_s: None,
                secondary_safety_age_s: None,
            },
            session_id: "camera".into(),
            sequences: [sequence, 0, 0, 0, 0, 0],
        }
    }

    /// A 60 km/h camera `distance` m ahead, none at 0.
    fn camera(distance: f64) -> Option<SafetyItem> {
        (distance > 0.).then(|| {
            serde_json::from_value(serde_json::json!({"type": 1, "distance_m": distance, "speed_limit_kph": 60., "received_mono_s": 0.})).unwrap()
        })
    }

    /// test_connected_rear_hold_blocks_stock_camera_until_its_endpoint and
    /// test_connected_external_warning_blocks_lower_stock_camera_until_clear
    #[test]
    fn an_external_warning_or_rear_hold_keeps_the_stock_camera_off_until_clear() {
        let car = CarState {
            v_ego: 22. / 3.6,
            speed_limit: 30.,
            speed_limit_distance: 10.,
            vehicle_navi_active: true,
            ..CarState::default()
        };
        let mut s = fixture(10.);
        legacy(&mut s, (75, 60., 20.));
        assert_eq!(run(&mut s, &car, 0.).source, "cam");
        legacy(&mut s, (-1, 0., 0.));
        let d = run(&mut s, &car, 119.);
        assert_eq!((d.source.as_str(), d.desired_speed), ("cam", 60.));
        assert_eq!(s.speed.left_speed_seconds, 100);
        assert!(!d.vehicle_display.0);
        let d = run(&mut s, &car, 120.);
        assert_eq!(
            (d.source.as_str(), d.desired_speed, d.vehicle_display.0),
            ("hda", 30., true)
        );
        for kind in [4, 7, 22, 100, 101] {
            let mut s = fixture(10.);
            s.settings.control_mode = 3;
            legacy(&mut s, (kind, 60., 20.));
            let d = run(&mut s, &car, 0.);
            assert!(d.desired_speed == 60. && !d.vehicle_display.0, "{kind}");
            if matches!(kind, 100 | 101) {
                assert_eq!(run(&mut s, &car, 250.).desired_speed, 60.);
            }
            let d = run(&mut s, &car, 271.);
            assert_eq!((d.source.as_str(), d.desired_speed), ("hda", 30.), "{kind}");
        }
    }

    /// An app or KISA that knows no limit for this road must not keep the last
    /// road's: card took it for a live limit.
    #[test]
    fn an_app_without_a_limit_publishes_none() {
        let car = CarState::default();
        for source in [Source::CarrotNaviV2, Source::NaverV1] {
            let mut s = fixture(6.);
            for (sequence, limit) in [(1, Some(110.)), (2, None), (3, Some(50.))] {
                let control = Control {
                    speed_present: true,
                    road_limit_kph: limit,
                    ..Control::default()
                };
                s.project(owner(source, sequence, control));
                let published = run(&mut s, &car, 0.).published_road_limit;
                assert_eq!(published, limit.unwrap_or(0.), "{source:?} {sequence}");
            }
        }
        let mut s = fixture(6.);
        s.nav.road_limit = 60.;
        for (kisa, valid, published) in [(100, true, 60.), (100, false, 0.), (0, false, 60.)] {
            (s.nav.active_kisa_count, s.road_limit_valid) = (kisa, valid);
            assert_eq!(run(&mut s, &car, 0.).published_road_limit, published);
        }
    }

    /// test_waze_camera_still_has_priority_with_carrot_sdi_off
    #[test]
    fn a_waze_camera_keeps_priority_with_the_carrot_sdi_off() {
        let mut s = fixture(6.);
        (s.settings.control_mode, s.settings.vehicle_can_control) = (0, 0);
        let car = CarState {
            v_ego: 20.,
            speed_limit: 30.,
            speed_limit_distance: 10.,
            ..CarState::default()
        };
        // native::kisa: a 60 km/h road and a Waze camera 50 m ahead
        s.nav.active_kisa_count = 100;
        s.nav.road_limit = 60.;
        (s.nav.speed_type, s.nav.speed_limit, s.nav.speed_distance) = (101, 60., 50.);
        let d = run(&mut s, &car, 0.);
        assert_eq!((d.source.as_str(), d.desired_speed), ("waze", 60.));
        let d = run(&mut s, &car, 301.);
        assert_eq!((d.source.as_str(), d.desired_speed), ("hda", 30.));
    }

    /// test_camera_time_follows_hazard_during_guidance_and_reacquisition
    #[test]
    fn stock_camera_and_junction_follow_the_external_hazard_and_route() {
        for source in [Source::TmapLegacy, Source::CarrotNaviV2] {
            let legacy = source == Source::TmapLegacy;
            // legacy guidance is nGoPosDist, carrotNavi's guidanceActive
            let send = |s: &mut CarrotServ, sequence, sdi, guiding| {
                s.project(owner(
                    source,
                    sequence,
                    Control {
                        safety: camera(sdi),
                        speed_present: true,
                        route_present: legacy,
                        remaining_distance_m: if legacy && guiding { 3000. } else { 0. },
                        guidance_active: !legacy && guiding,
                        status_present: !legacy,
                        ..Control::default()
                    },
                ));
            };
            let mut s = fixture(3.);
            s.settings.vehicle_control_end = 12.;
            s.settings.rear_hold_distance = 0.;
            let mut car = CarState {
                v_ego: 20.,
                speed_limit: 60.,
                speed_limit_distance: 180.,
                vehicle_navi_active: true,
                vehicle_navi_speed: 60.,
                vehicle_navi_junction_type: 1,
                vehicle_navi_junction_side: 2,
                vehicle_navi_junction_distance: 130.,
                ..CarState::default()
            };
            // At 60 km/h the 12 s stock margin is 200 m, the 3 s external one 50 m.
            send(&mut s, 1, 0., false);
            let d = run(&mut s, &car, 0.);
            assert!(s.speed.external_active);
            assert_eq!(d.vehicle_junction_display, (1, 2, 130));
            assert_eq!(
                (d.source.as_str(), d.desired_speed, d.vehicle_display),
                ("hda", 60., (true, 60, false))
            );
            send(&mut s, 2, 180., true);
            let d = run(&mut s, &car, 0.);
            assert_eq!(d.vehicle_junction_display.0, 0);
            assert_eq!((d.source.as_str(), d.desired_speed.trunc()), ("cam", 90.));
            assert!(!d.vehicle_display.0);
            let d = run(&mut s, &car, 180.);
            assert!(s.speed.external_active && crate::wire::external_route_connected(&s));
            assert_eq!((d.source.as_str(), d.desired_speed), ("hda", 60.));
            assert_eq!(s.speed.left_speed_seconds, 8);
            s.settings.control_end = 5.;
            assert_eq!(run(&mut s, &car, 180.).desired_speed, 60.);
            car.speed_limit_distance = 0.;
            assert_eq!(run(&mut s, &car, 180.).source, "road");
            car.speed_limit_distance = 180.;
            s.settings.vehicle_control_end = 10.;
            let d = run(&mut s, &car, 180.);
            assert_eq!((d.source.as_str(), d.desired_speed.trunc()), ("hda", 63.));
            send(&mut s, 3, 190., true);
            let d = run(&mut s, &car, 180.);
            assert_eq!((d.source.as_str(), d.desired_speed.trunc()), ("cam", 85.));
            send(&mut s, 4, 0., false);
            let d = run(&mut s, &car, 180.);
            assert_eq!(
                (d.source.as_str(), d.vehicle_junction_display.0),
                ("hda", 1)
            );
        }
    }

    /// test_off_route_restores_stock_camera_and_junction_while_connected
    #[test]
    fn off_route_restores_the_stock_camera_and_junction_while_connected() {
        let mut s = fixture(6.);
        s.settings.vehicle_control_end = 12.;
        let car = CarState {
            v_ego: 20.,
            speed_limit: 30.,
            speed_limit_distance: 10.,
            vehicle_navi_junction_type: 1,
            vehicle_navi_junction_distance: 120.,
            ..CarState::default()
        };
        for (off_route, expected) in [(false, ("cam", 0)), (true, ("hda", 1))] {
            s.project(owner(
                Source::CarrotNaviV2,
                1,
                Control {
                    safety: camera(20.),
                    speed_present: true,
                    guidance_active: true,
                    status_present: true,
                    off_route,
                    ..Control::default()
                },
            ));
            let d = run(&mut s, &car, 0.);
            assert!(s.speed.external_active);
            assert_eq!((d.source.as_str(), d.vehicle_junction_display.0), expected);
        }
    }

    /// test_junction_returns_when_only_legacy_turn_expires
    #[test]
    fn the_junction_returns_when_only_the_legacy_turn_expires() {
        let mut s = fixture(6.);
        let car = CarState {
            v_ego: 20.,
            vehicle_navi_junction_type: 2,
            vehicle_navi_junction_distance: 150.,
            ..CarState::default()
        };
        let turn = Instruction {
            present: true,
            turn_type: 12,
            distance_m: 100.,
            ..Instruction::default()
        };
        s.project(owner(
            Source::TmapLegacy,
            1,
            Control {
                current: turn,
                speed_present: true,
                ..Control::default()
            },
        ));
        assert_eq!(run(&mut s, &car, 0.).vehicle_junction_display.0, 0);
        let d = run(&mut s, &car, 151.);
        assert!(s.speed.external_active);
        assert_eq!(d.vehicle_junction_display.0, 2);
    }

    /// test_stock_camera_reloads_its_own_margin_on_pedal_release
    #[test]
    fn the_stock_camera_resumes_with_its_own_margin_after_the_pedal() {
        let mut s = fixture(3.);
        s.settings.vehicle_control_end = 12.;
        s.settings.camera_control_mode = 3;
        let mut car = CarState {
            v_ego: 20.,
            speed_limit: 60.,
            speed_limit_distance: 180.,
            ..CarState::default()
        };
        legacy(&mut s, (-1, 0., 0.)); // connected without an SDI
        assert_eq!(run(&mut s, &car, 0.).desired_speed, 60.);
        car.gas_pressed = true;
        assert_ne!(run(&mut s, &car, 0.).source, "hda");
        (s.settings.control_end, s.settings.vehicle_control_end) = (12., 3.);
        car.gas_pressed = false;
        let d = run(&mut s, &car, 0.);
        assert_eq!((d.source.as_str(), d.desired_speed.trunc()), ("hda", 90.));
        s.settings.camera_control_mode = 0;
        assert_ne!(run(&mut s, &car, 0.).source, "hda");
    }
}

#[cfg(test)]
mod camera_target_tests {
    use crate::serv::{settings::Settings, CarState, CarrotServ, GpsInput, TickInput};

    fn serv(gps_speed_ratio: f64, section_avg_control: bool) -> CarrotServ {
        let mut settings: Settings = serde_json::from_value(serde_json::json!({"bump_speed":30.,"bump_time":2.,"bump_end_distance":0.,"control_end":6.,"rear_hold_distance":0.,"control_mode":2,"vehicle_can_control":1,"school_control":false,"camera_control_mode":1,"safety_factor":1.,"deceleration":1.,"countdown_mode":0,"turn_speed_mode":0,"map_turn_factor":0.,"auto_turn_speed":0.,"auto_turn_map_change":0,"auto_turn_control":0,"auto_turn_end":0.,"curve_lower_limit":0.,"is_metric":true,"road_limit_offset":0.,"curve_factor":0.,"language":"en"})).unwrap();
        assert_eq!(settings.gps_speed_ratio, 0.);
        settings.gps_speed_ratio = gps_speed_ratio;
        settings.section_avg_control = section_avg_control;
        CarrotServ::new(settings)
    }

    fn desired(gps_speed_ratio: f64, section_avg_control: bool, car: &CarState) -> (f64, String) {
        tick(&mut serv(gps_speed_ratio, section_avg_control), car)
    }

    fn tick(serv: &mut CarrotServ, car: &CarState) -> (f64, String) {
        let decision = serv.tick(TickInput {
            now: 1.,
            car: Some(car.clone()),
            selfdrive_alive: true,
            distance_traveled: 0.,
            vision_speed: 250.,
            path_bend: None,
            route_speed: 250.,
            gps: GpsInput::default(),
            nav_instruction: None,
            lane_change_wait: 0,
        });
        (decision.desired_speed, decision.source)
    }

    #[test]
    fn ramp_target_lasts_only_on_link_and_yields_to_a_lower_camera_target() {
        let mut car = CarState {
            can_valid: true,
            v_ego: 23.,
            v_cruise_cluster: 100.,
            vehicle_navi_temporary_target: 76.6,
            vehicle_navi_link_class: 3,
            ..CarState::default()
        };
        assert_eq!(desired(0., false, &car), (76.6, "hda_ramp".into()));
        car.speed_limit = 50.;
        car.speed_limit_distance = 10.;
        assert_eq!(desired(0., false, &car), (50., "hda".into()));
        car.speed_limit_distance = 0.;
        car.vehicle_navi_section_active = true;
        car.vehicle_navi_speed = 70.;
        assert_eq!(desired(0., true, &car), (70., "hda_section".into()));
        car.vehicle_navi_section_active = false;
        car.vehicle_navi_temporary_target = 0.;
        assert!(desired(0., false, &car).0 >= car.v_cruise_cluster);
        car.vehicle_navi_temporary_target = 76.6;
        car.can_valid = false;
        assert!(desired(0., false, &car).0 >= car.v_cruise_cluster);
    }

    #[test]
    fn a_gas_tap_on_the_ramp_limit_leaves_the_ramp_curve_active() {
        let mut s = serv(0., false);
        s.settings.vehicle_ramp_curve_control = true;
        s.settings.vehicle_curve_speed_factor = 1.;
        let mut car = CarState {
            can_valid: true,
            v_ego: 23.,
            v_cruise_cluster: 100.,
            vehicle_navi_temporary_target: 76.6,
            vehicle_navi_link_class: 2,
            ..CarState::default()
        };
        assert_eq!(tick(&mut s, &car), (76.6, "hda_ramp".into()));
        for gas in [true, false] {
            car.gas_pressed = gas;
            assert_eq!(tick(&mut s, &car).1, "gas");
        }
        car.vehicle_navi_curve_road_allowed = true;
        car.vehicle_navi_curve_route_active = true;
        car.vehicle_navi_curve_is_ramp = true;
        car.vehicle_navi_curve_curvature = 0.02;
        car.vehicle_navi_curve_speed = 45.;
        let (speed, source) = tick(&mut s, &car);
        assert_eq!((speed.round(), source.as_str()), (45., "hda_ramp"));
    }

    #[test]
    fn a_gas_tap_over_a_bump_leaves_the_camera_behind_it() {
        let mut s = serv(0., false);
        let mut car = CarState {
            can_valid: true,
            v_ego: 23.,
            v_cruise_cluster: 100.,
            speed_bump_distance: 10.,
            speed_limit: 50.,
            speed_limit_distance: 10.,
            ..CarState::default()
        };
        assert_eq!(tick(&mut s, &car), (30., "hda_bump".into()));
        car.gas_pressed = true;
        assert_eq!(tick(&mut s, &car).1, "gas");
        car.gas_pressed = false;
        assert_eq!(tick(&mut s, &car), (50., "hda".into()));
        car.speed_limit_distance = 0.;
        assert_eq!(tick(&mut s, &car).1, "gas");
    }

    /// carrot-wip-dev test_carrot_serv_stops_slowing_only_when_enabled_and_the_pose_is_alive:
    /// the front wheels hit the bump 25 m before the navigation's point.
    #[test]
    fn a_bump_the_car_shook_over_stops_slowing_only_with_the_setting_and_a_pose() {
        use crate::serv::bump_shake::Pose;
        let rate = |x: f64| match x {
            _ if x < 0. || x >= 8. => 0.,
            _ if x < 1.6 => -0.17 * (1. - x / 1.6),
            _ if x < 3.2 => 0.24 * (x - 1.6) / 1.6,
            _ if x < 4.8 => 0.24 - 0.19 * (x - 3.2) / 1.6,
            _ if x < 6.4 => 0.05 - 0.18 * (x - 4.8) / 1.6,
            _ => -0.13 * (1. - (x - 6.4) / 1.6),
        };
        for (enabled, alive, early) in [
            (true, true, true),
            (false, true, false),
            (true, false, false),
        ] {
            let mut s = serv(0., false);
            s.settings.bump_shake_release = enabled;
            s.settings.bump_end_distance = 2.;
            let (mut x, mut released) = (0., None);
            for step in 1..400 {
                x += 0.35;
                let car = CarState {
                    speed_bump_distance: f64::max(0., 100. - x),
                    v_ego: 7.,
                    v_cruise: 60.,
                    pose: alive.then(|| Pose {
                        time: f64::from(step) * 0.05,
                        pitch: rate(x - 75.),
                        roll: 0.,
                    }),
                    ..CarState::default()
                };
                let decision = s.tick(TickInput {
                    now: f64::from(step) * 0.05,
                    car: Some(car),
                    selfdrive_alive: true,
                    distance_traveled: x,
                    vision_speed: 250.,
                    path_bend: None,
                    route_speed: 250.,
                    gps: GpsInput::default(),
                    nav_instruction: None,
                    lane_change_wait: 0,
                });
                let (speed, source) = (decision.desired_speed, decision.source);
                if x > 60. && (source != "hda_bump" || speed > 60.) {
                    released = Some(x);
                    break;
                }
            }
            let at = released.unwrap();
            assert!(
                if early { at < 86. } else { at >= 98. },
                "{enabled} {alive}: {at}"
            );
        }
    }

    /// The next bump is announced as far ahead as the last one was when the setting went off.
    #[test]
    fn a_bump_after_the_setting_was_off_is_not_the_one_passed_before() {
        use crate::serv::bump_shake::Pose;
        let mut s = serv(0., false);
        s.settings.bump_end_distance = 2.;
        let mut x = 0.;
        // Drive to `to` with the bump at `hit` and its point at `point`; where it is passed.
        let mut drive = |on: bool, to: f64, hit: f64, point: f64| {
            s.settings.bump_shake_release = on;
            let mut passed = None;
            while x < to {
                x += 0.35;
                let rate = match x - hit {
                    d if (0. ..1.6).contains(&d) => -0.17,
                    d if (2.4..4.).contains(&d) => 0.24,
                    _ => 0.,
                };
                let car = CarState {
                    speed_bump_distance: point - x,
                    pose: Some(Pose {
                        time: x / 7.,
                        pitch: rate,
                        roll: 0.,
                    }),
                    ..CarState::default()
                };
                s.update_bump_passed(Some(&car), 0.35);
                if s.speed.bump_passed {
                    passed = passed.or(Some(x));
                }
            }
            passed
        };
        assert!(drive(true, 85., 75., 100.).is_some_and(|x| x < 85.));
        assert_eq!(drive(false, 185., 75., 100.), None);
        let at = drive(true, 203., 195., 203.).unwrap();
        assert!(at > 198., "{at}");
    }

    /// carrot_serv.update_navi: camera and section targets go through the
    /// true-speed conversion, a bump target does not.
    #[test]
    fn camera_and_section_targets_mean_true_speed() {
        // owner's car: k = 1 / 1.022, vCluRatio = 1.022 / 1.063: 100 true is 106.3 on the cluster
        let (k, ratio) = (1. / 1.022, 1.022 / 1.063);
        let car = CarState {
            v_ego: 25.,
            v_clu_ratio: ratio,
            ..CarState::default()
        };
        let section = CarState {
            vehicle_navi_section_active: true,
            vehicle_navi_speed: 100.,
            ..car.clone()
        };
        let camera = CarState {
            speed_limit: 100.,
            speed_limit_distance: 10.,
            ..car.clone()
        };
        let bump = CarState {
            speed_bump_distance: 10.,
            ..car
        };
        // VehicleNaviSectionAvgControl: card already converts the section
        // target, so only the camera is converted here.
        assert_eq!(desired(k, true, &section), (100., "hda_section".to_owned()));
        let (speed, _) = desired(k, true, &camera);
        assert!((speed - 106.3).abs() < 1e-9, "{speed}");
        for (car, source, off, on) in [
            (section, "hda_section", 100., 106.3),
            (camera, "hda", 100., 106.3),
            (bump, "hda_bump", 30., 30.),
        ] {
            assert_eq!(desired(0., false, &car), (off, source.to_owned()));
            let (speed, from) = desired(k, false, &car);
            assert!((speed - on).abs() < 1e-9, "{source}: {speed}");
            assert_eq!(from, source);
        }
    }

    /// test_section_source_wins_tie_over_spot_camera_source
    #[test]
    fn a_section_wins_a_tie_with_the_spot_camera() {
        let car = CarState {
            v_ego: 25.,
            vehicle_navi_section_active: true,
            vehicle_navi_speed: 100.,
            speed_limit: 100.,
            speed_limit_distance: 10.,
            ..CarState::default()
        };
        assert_eq!(desired(0., false, &car), (100., "hda_section".to_owned()));
    }
}

#[cfg(test)]
mod curve_hold_tests {
    use super::vision_hold;
    use crate::{
        curve::{curve_speed, path_bend, CurveInput, ModelPath, VisionCurveSpeed},
        serv::{settings::Settings, CarState, CarrotServ, TickInput},
    };

    #[test]
    fn in_a_curve_the_vision_limit_holds_the_speed_up_to_the_lateral_bound() {
        let v = 70. / 3.6;
        let k = |lateral: f64| lateral / (v * v);
        assert!(vision_hold(Some((k(1.6), k(2.2))), v, 1.));
        assert!(vision_hold(Some((k(-1.6), k(2.2))), v, 1.), "either side");
        assert!(!vision_hold(Some((k(1.6), k(2.6))), v, 1.), "sharper ahead");
        assert!(!vision_hold(Some((k(0.8), k(2.0))), v, 1.), "not in it yet");
        assert!(!vision_hold(Some((k(1.6), k(2.2))), v, 1.25), "less budget");
        assert!(!vision_hold(None, v, 1.));
        assert!(!vision_hold(Some((f64::NAN, 0.)), v, 1.));
    }

    /// A constant-speed path of `v` m/s bent by `k(seconds ahead)`, 1/m.
    fn path(v: f64, k: impl Fn(f64) -> f64) -> ModelPath {
        let t: Vec<f64> = (0..33).map(|i| 10. * f64::from(i * i) / 1024.).collect();
        ModelPath {
            x: t.iter().map(|t| t * v).collect(),
            y: vec![0.; 33],
            z: vec![0.; 33],
            velocity: vec![v; 33],
            yaw_rate: t.iter().map(|t| k(*t) * v).collect(),
        }
    }

    /// The speed limits (km/h) that the whole tick gives a car at `v` m/s for
    /// these paths, 0.1 s apart.
    fn limits(v: f64, paths: &[ModelPath]) -> Vec<f64> {
        let mut settings: Settings = serde_json::from_value(serde_json::json!({"bump_speed":30.,"bump_time":2.,"bump_end_distance":0.,"control_end":6.,"rear_hold_distance":0.,"control_mode":2,"vehicle_can_control":1,"school_control":false,"camera_control_mode":1,"safety_factor":1.,"deceleration":1.,"countdown_mode":0,"turn_speed_mode":1,"map_turn_factor":0.,"auto_turn_speed":0.,"auto_turn_map_change":0,"auto_turn_control":0,"auto_turn_end":0.,"curve_lower_limit":30.,"is_metric":true,"road_limit_offset":0.,"curve_factor":1.,"language":"en"})).unwrap();
        settings.curve_factor = 1.;
        let mut s = CarrotServ::new(settings);
        let mut vision = VisionCurveSpeed::default();
        let limit = |(i, path): (usize, &ModelPath)| {
            let now = i as f64 * 0.1;
            let curve = curve_speed(
                path,
                CurveInput {
                    v_ego: v,
                    sensitivity: 1.,
                    lower_limit_kph: 30.,
                    speed_ratio: 1.,
                    a_ego: 0.,
                },
            );
            s.tick(TickInput {
                now,
                car: Some(CarState {
                    can_valid: true,
                    v_ego: v,
                    ..CarState::default()
                }),
                selfdrive_alive: true,
                distance_traveled: 0.,
                vision_speed: vision.update(curve, now, None),
                path_bend: path_bend(path),
                route_speed: 250.,
                gps: Default::default(),
                nav_instruction: None,
                lane_change_wait: 0,
            })
            .desired_speed
        };
        paths.iter().enumerate().map(limit).collect()
    }

    /// 20 m/s, 2.8 and 3.2 m/s2 of lateral acceleration, a part of the view ahead
    /// lost: it was taken for the end of the curve, and the limit rose to 72 km/h.
    #[test]
    fn a_missing_view_ahead_is_not_the_end_of_the_curve() {
        for lost in [3..=9, 10..=17, 10..=10, 17..=17, 24..=24] {
            for (velocity, yaw_rate) in [(20., f64::NAN), (2.9, 0.)] {
                let blind = |k: f64, points: std::ops::RangeInclusive<usize>| {
                    let mut path = path(20., |_| k);
                    path.velocity[points.clone()].fill(velocity);
                    path.yaw_rate[points].fill(yaw_rate);
                    path
                };
                let l = limits(
                    20.,
                    &[
                        blind(0.009, lost.clone()),
                        blind(0.007, lost.clone()),
                        blind(0.008, lost.clone()),
                    ],
                );
                assert!(l.iter().all(|l| *l < 60.), "{l:?}");
            }
        }
        // 2.0 m/s2 with the view: the present speed. Without it: carrot's limit.
        let seen = path(20., |_| 0.005);
        for lost in [3..=3, 3..=9, 9..=9, 12..=12, 24..=24] {
            let mut unseen = seen.clone();
            unseen.yaw_rate[lost.clone()].fill(f64::NAN);
            let l = limits(20., &[seen.clone(), unseen, seen.clone()]);
            assert_eq!((l[0], l[2]), (72., 72.));
            assert!(l[1] < 71., "{lost:?} {l:?}");
        }
    }

    #[test]
    fn past_the_apex_it_holds_under_the_bound_and_not_for_a_sharper_bend_beyond() {
        let bend = |now: f64, from: f64, later: f64| {
            path(20., move |t| if t < from { now } else { later })
        };
        // Unwinding at 2.2 m/s2 into a straight; the same with 3 m/s2 to come 5 s ahead.
        assert_eq!(limits(20., &[bend(0.0055, 1., 0.)]), [72.]);
        assert!(limits(20., &[bend(0.0055, 5., -0.0075)])[0] < 71.);
        // 2.0 m/s2 now, 3.4 m/s2 only 0.09-0.8 s ahead: it slows until past it.
        let near = path(20., |t| {
            if (0.05..0.9).contains(&t) {
                0.0085
            } else {
                0.005
            }
        });
        assert!(limits(20., &[near])[0] < 60.);
        // Unwinding from 3.6 m/s2: over 2.5 it still slows, then it holds.
        let l = limits(
            20.,
            &[
                bend(0.009, 9., 0.),
                bend(0.007, 0.9, 0.),
                bend(0.006, 0.9, 0.),
            ],
        );
        assert!(l[0] < 60. && l[1] < 60. && l[2] == 72., "{l:?}");
        // It tightens again: the limit is back at once.
        let l = limits(20., &[bend(0.006, 0.9, 0.), bend(0.006, 1., 0.009)]);
        assert!(l[0] == 72. && l[1] < 71., "{l:?}");
    }
}
