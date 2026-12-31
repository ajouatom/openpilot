//! Navigation as the phone apps send it, driven through what `actor_tick`
//! runs: the messages, the source store, the guidance and the 20 Hz tick.
use super::Owner;
use crate::{
    navigation::v2::{Coordinate, Payload},
    serv::{CarState, Decision, TickInput},
};
use serde_json::json;

const LEFT: i64 = 12;

/// A carrotNavi drive with a route and a left turn `distance` m ahead, in a
/// 50 zone. The TMAP app resends its items about once a second.
fn guiding(distance: i64) -> Payload {
    let mut p = Payload {
        schema_version: 1,
        connected: true,
        session_id: "phone".into(),
        ..Payload::default()
    };
    for meta in [
        &mut p.guidance_current.meta,
        &mut p.vehicle.meta,
        &mut p.speed.meta,
        &mut p.route.meta,
        &mut p.navigation_status.meta,
    ] {
        meta.present = true;
    }
    p.guidance_current.turn_type = LEFT;
    p.guidance_current.distance_m = distance;
    (p.vehicle.latitude, p.vehicle.longitude) = (37.5415, 126.9731);
    p.vehicle.heading_deg = 90.;
    (p.speed.road_limit_valid, p.speed.road_limit_kph) = (true, 50);
    p.route.polyline = [126.9731, 126.9741, 126.9751]
        .map(|longitude| Coordinate {
            latitude: 37.5415,
            longitude,
        })
        .to_vec();
    p.navigation_status.guidance_active = true;
    p.navigation_status.route_present = true;
    p
}

fn drop_turn(p: &mut Payload) {
    p.guidance_current = Default::default();
}
fn drop_route(p: &mut Payload) {
    p.route = Default::default();
}

struct Phone {
    owner: Owner,
    now: f64,
    odometer: f64,
    sequence: u64,
    v_ego: f64,
    /// Lengths of the navRoute messages, in order.
    routes: Vec<usize>,
}

impl Phone {
    fn new() -> Self {
        let settings = serde_json::from_value(json!({
            "bump_speed":35.,"bump_time":1.,"bump_end_distance":2.,"control_end":3.,
            "rear_hold_distance":0.,"control_mode":2,"vehicle_can_control":0,
            "school_control":false,"camera_control_mode":0,"safety_factor":1.,
            "deceleration":1.35,"countdown_mode":0,"turn_speed_mode":2,"map_turn_factor":1.,
            "auto_turn_speed":20.,"auto_turn_map_change":0,"auto_turn_control":2,
            "auto_turn_end":6.,"curve_lower_limit":30.,"is_metric":true,
            "road_limit_offset":0.,"curve_factor":1.,"language":"en"
        }))
        .unwrap();
        Self {
            owner: Owner::new(settings),
            now: 100.,
            odometer: 0.,
            sequence: 0,
            v_ego: 0.,
            routes: Vec::new(),
        }
    }

    /// One 50 ms tick, with a message when there is one.
    fn tick(&mut self, message: Option<Payload>) -> Decision {
        self.now += 0.05;
        self.odometer += self.v_ego * 0.05;
        let id = self.routes.len() as u64 + 1;
        let (_, route) = self
            .owner
            .navigate(self.now, id, message, true, Some(self.odometer))
            .unwrap();
        self.routes.extend(route.map(|(points, _)| points.len()));
        self.owner.serv.tick(TickInput {
            now: self.now,
            car: Some(CarState {
                v_ego: self.v_ego,
                v_clu_ratio: 1.,
                ..CarState::default()
            }),
            selfdrive_alive: true,
            distance_traveled: self.odometer,
            vision_speed: 250.,
            path_bend: None,
            route_speed: 250.,
            gps: Default::default(),
            nav_instruction: None,
            lane_change_wait: 0,
        })
    }

    /// `p` with every item sent anew, then the ticks to the next message.
    fn send(&mut self, p: &Payload, seconds: f64) -> Decision {
        self.sequence += 1;
        let mut p = p.clone();
        for meta in [
            &mut p.guidance_current.meta,
            &mut p.guidance_next.meta,
            &mut p.vehicle.meta,
            &mut p.speed.meta,
            &mut p.route.meta,
            &mut p.navigation_status.meta,
        ] {
            meta.sequence = self.sequence;
        }
        let mut decision = self.tick(Some(p));
        let end = self.now + seconds - 0.05;
        while self.now < end - 1e-6 {
            decision = self.tick(None);
        }
        decision
    }
}

/// The driver cancels the route 25 m before a left turn and the app goes on
/// with the limit and the position (recorded on a Palisade: mode "guidance",
/// guidanceActive true, routePresent false). The turn stayed for 80 m or
/// 5 minutes and kept its speed target and its turn request.
#[test]
fn a_cancelled_route_takes_its_turn_with_it() {
    // The items reach us one after the other, in any order.
    for order in [
        [0, 1, 2],
        [0, 2, 1],
        [1, 0, 2],
        [1, 2, 0],
        [2, 0, 1],
        [2, 1, 0],
    ] {
        for idle in [false, true] {
            let mut phone = Phone::new();
            phone.v_ego = 3.;
            let mut p = guiding(28);
            let before = phone.send(&p, 1.);
            assert_eq!(before.atc_type, "turn left");
            assert!(before.desired_speed < 50.);
            for item in order {
                match item {
                    0 => drop_turn(&mut p),
                    1 => drop_route(&mut p),
                    _ => {
                        p.navigation_status.route_present = false;
                        p.navigation_status.guidance_active = !idle;
                    }
                }
                phone.send(&p, 0.25);
            }
            phone.send(&p, 1.);
            let after = phone.send(&p, 0.25);
            assert_eq!(phone.owner.serv.nav.turn_info, -1, "{order:?} {idle}");
            assert_eq!(after.atc_type, "none", "{order:?} {idle}");
            // The limit is the road's, not the route's.
            assert_eq!((after.source.as_str(), after.desired_speed), ("road", 50.));
        }
    }
}

/// Arriving: TMAP ends the route some way before the point, and the target of
/// 1 km/h must end with it.
#[test]
fn an_arrival_does_not_keep_the_car_crawling() {
    let mut phone = Phone::new();
    phone.v_ego = 5.;
    let mut p = guiding(60);
    p.guidance_current.turn_type = 201;
    assert!(phone.send(&p, 1.).desired_speed < 50.);
    drop_turn(&mut p);
    drop_route(&mut p);
    p.navigation_status.route_present = false;
    for _ in 0..6 {
        phone.send(&p, 0.25);
    }
    assert_eq!(phone.send(&p, 0.25).desired_speed, 50.);
}

/// 00000cff: the phone's position jumps at a red light and TMAP drops the
/// turn, but the route goes on. One odd status in between changes nothing.
#[test]
fn a_position_jump_at_a_red_light_still_keeps_the_turn() {
    let mut phone = Phone::new();
    let mut p = guiding(29);
    for _ in 0..20 {
        phone.send(&p, 1.);
    }
    drop_turn(&mut p);
    phone.send(&p, 1.);
    let mut odd = p.clone();
    drop_route(&mut odd);
    odd.navigation_status.route_present = false;
    phone.send(&odd, 0.5);
    for _ in 0..60 {
        phone.send(&p, 1.);
    }
    assert_eq!(phone.owner.serv.nav.turn_info, 1);
    assert_eq!(phone.owner.serv.nav.x_turn_distance, 29.);
}

/// The speed item stops changing while the distance to a far turn goes on:
/// the 30 zone is left after 50 m and must not come back at 16 s.
#[test]
fn a_limit_left_behind_does_not_come_back() {
    let mut phone = Phone::new();
    phone.v_ego = 10.;
    let mut p = guiding(900);
    p.speed.road_limit_kph = 30;
    p.speed.meta.received_mono_time_nanos = 100_050_000_000;
    let mut limits = Vec::new();
    for _ in 0..50 {
        p.guidance_current.distance_m -= 10;
        phone.send(&p, 1.);
        limits.push(phone.owner.serv.road_limit_valid);
    }
    let left = limits.iter().position(|valid| !valid).unwrap();
    assert!((9..12).contains(&left), "{left}");
    assert!(limits[left..].iter().all(|valid| !valid), "{limits:?}");
}

/// A turn is held at a red light: its old position must not pass for a new
/// one, so the car's own position is used after 3 s.
#[test]
fn a_held_turn_does_not_renew_an_old_position() {
    let mut phone = Phone::new();
    let mut p = guiding(29);
    phone.send(&p, 1.);
    assert_eq!(phone.owner.serv.gps.position_source, "external_navi");
    drop_turn(&mut p);
    p.vehicle = Default::default();
    phone.send(&p, 1.);
    assert_eq!(phone.owner.serv.gps.position_source, "external_navi");
    for _ in 0..3 {
        phone.send(&p, 1.);
    }
    assert_eq!(phone.owner.serv.nav.turn_info, 1);
    assert_eq!(phone.owner.serv.gps.position_source, "none");
}

/// An app that sends its position only (it opens, or its map stays on
/// without guidance): the position counts, and nothing else is taken over.
#[test]
fn a_position_without_guidance_is_a_position() {
    let mut phone = Phone::new();
    phone.owner.route.source.mapbox = vec![(36., 126.), (36.1, 126.1)];
    let mut p = guiding(0);
    drop_turn(&mut p);
    drop_route(&mut p);
    p.speed = Default::default();
    p.navigation_status = Default::default();
    phone.send(&p, 1.);
    let serv = &phone.owner.serv;
    assert_eq!(serv.gps.position_source, "external_navi");
    assert_eq!((serv.gps.latitude, serv.gps.longitude), (37.5415, 126.9731));
    assert_eq!((serv.navi_active, serv.nav.active_carrot), (false, 0));
    assert_eq!(
        phone.owner.route.source.route().len(),
        2,
        "Mapbox's own route"
    );
    // The same item again is not a new position.
    p.vehicle.meta.received_mono_time_nanos = 100_500_000_000;
    phone.send(&p, 3.);
    assert_eq!(phone.owner.serv.gps.position_source, "none");
}

/// A legacy road packet without nPosAngle: the position stays where the app
/// says, it is not driven north. 0 is north.
#[test]
fn a_position_without_a_heading_is_not_driven_north() {
    for (heading, north) in [(None, false), (Some(0), true)] {
        let mut phone = Phone::new();
        phone.v_ego = 20.;
        let mut packet = json!({"nRoadLimitSpeed":50,"vpPosPointLat":37.5,"vpPosPointLon":127.});
        if let Some(heading) = heading {
            packet["nPosAngle"] = heading.into();
        }
        let fields = crate::navigation::parse_legacy(&packet, phone.now).unwrap();
        assert!(phone.owner.navigation.accept_legacy(fields, "s", phone.now));
        for _ in 0..40 {
            phone.tick(None);
        }
        let gps = &phone.owner.serv.gps;
        assert_eq!(gps.position_source, "external_navi");
        assert_eq!(gps.position_heading_valid, north);
        assert_eq!(gps.latitude > 37.5003, north, "{}", gps.latitude);
        assert_eq!(gps.longitude, 127.);
    }
}

/// carrot test_turn_sequence.py test_partial_route: a route line missing from
/// one message in the last 50 m does not publish an empty route.
#[test]
fn a_route_line_missing_from_one_message_stays_before_a_turn() {
    let run = |change: fn(&mut Payload), seconds: f64| {
        let mut phone = Phone::new();
        phone.v_ego = 4.;
        let mut p = guiding(25);
        phone.send(&p, 0.25);
        p.guidance_current.distance_m = 24;
        drop_route(&mut p);
        change(&mut p);
        phone.send(&p, seconds);
        phone.routes
    };
    let kept: fn(&mut Payload) = |_| ();
    assert_eq!(run(kept, 0.25), [3], "one message");
    assert_eq!(run(kept, 0.5), [3, 0], "0.35 s at most");
    for change in [
        (|p| p.navigation_status.route_present = false) as fn(&mut Payload),
        |p| p.navigation_status.guidance_active = false,
        |p| p.navigation_status.off_route = true,
        |p| p.guidance_current.distance_m = 15,
        |p| p.session_id = "other".into(),
        |p| p.route.meta.present = true,
    ] {
        assert_eq!(run(change, 0.25), [3, 0]);
    }
}
