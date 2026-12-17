use crate::{navigation::v2::*, Error};
use openpilot_cereal::custom_capnp::carrot_navi_state::{self, guidance, item_meta};

fn text(value: capnp::text::Reader<'_>) -> String {
    value.to_str().unwrap_or_default().to_owned()
}
fn meta(value: item_meta::Reader<'_>) -> Meta {
    Meta {
        present: value.get_present(),
        sequence: value.get_sequence(),
        received_mono_time_nanos: value.get_received_mono_time_nanos(),
    }
}
fn guidance(value: guidance::Reader<'_>, present: bool) -> Result<Guidance, Error> {
    let mut item = meta(value.get_meta()?);
    item.present = present;
    Ok(Guidance {
        meta: item,
        distance_m: i64::from(value.get_distance_m()),
        turn_type: i64::from(value.get_turn_type()),
        main_text: text(value.get_main_text()?),
        near_direction: text(value.get_near_direction()?),
        far_direction: text(value.get_far_direction()?),
    })
}
pub fn read(value: carrot_navi_state::Reader<'_>) -> Result<Payload, Error> {
    let v = value.get_vehicle()?;
    let s = value.get_speed()?;
    let r = value.get_route()?;
    let t = value.get_traffic_signal()?;
    let status = value.get_navigation_status()?;
    let lane = value.get_lane_current()?;
    let claims = openpilot_navd::external::v2_route_claims(value)?;
    Ok(Payload {
        route_claims: Some(claims),
        schema_version: i64::from(value.get_schema_version()),
        connected: value.get_connected(),
        session_id: text(value.get_session_id()?),
        guidance_current: guidance(value.get_guidance_current()?, claims.current)?,
        guidance_next: guidance(value.get_guidance_next()?, claims.next)?,
        vehicle: Vehicle {
            meta: meta(v.get_meta()?),
            latitude: v.get_latitude(),
            longitude: v.get_longitude(),
            heading_deg: f64::from(v.get_heading_deg()),
            speed_kph: f64::from(v.get_speed_kph()),
            road_name: text(v.get_road_name()?),
        },
        speed: Speed {
            meta: meta(s.get_meta()?),
            road_limit_valid: s.get_road_limit_valid(),
            road_limit_kph: i64::from(s.get_road_limit_kph()),
            sdi_present: s.get_sdi_present(),
            sdi_type: i64::from(s.get_sdi_type()),
            sdi_distance_m: i64::from(s.get_sdi_distance_m()),
            sdi_speed_limit_kph: i64::from(s.get_sdi_speed_limit_kph()),
            sdi_section_type: i64::from(s.get_sdi_section_type()),
            sdi_block_type: i64::from(s.get_sdi_block_type()),
            sdi_block_speed_kph: i64::from(s.get_sdi_block_speed_kph()),
            sdi_block_distance_m: i64::from(s.get_sdi_block_distance_m()),
            secondary_sdi_present: s.get_secondary_sdi_present(),
            secondary_sdi_type: i64::from(s.get_secondary_sdi_type()),
            secondary_sdi_distance_m: i64::from(s.get_secondary_sdi_distance_m()),
            secondary_sdi_speed_limit_kph: i64::from(s.get_secondary_sdi_speed_limit_kph()),
            secondary_sdi_section_type: i64::from(s.get_secondary_sdi_section_type()),
            secondary_sdi_block_type: i64::from(s.get_secondary_sdi_block_type()),
            secondary_sdi_block_speed_kph: i64::from(s.get_secondary_sdi_block_speed_kph()),
            secondary_sdi_block_distance_m: i64::from(s.get_secondary_sdi_block_distance_m()),
            section_present: s.get_section_present(),
            section_active: s.get_section_active(),
            section_suspended: s.get_section_suspended(),
            section_off_route: s.get_section_off_route(),
            section_speed_limit_kph: i64::from(s.get_section_speed_limit_kph()),
            section_remaining_distance_m: f64::from(s.get_section_remaining_distance_m()),
        },
        route: Route {
            meta: meta(r.get_meta()?),
            remaining_distance_m: i64::from(r.get_remaining_distance_m()),
            remaining_time_sec: i64::from(r.get_remaining_time_sec()),
            polyline: r
                .get_polyline()?
                .iter()
                .take(256)
                .map(|p| Coordinate {
                    latitude: p.get_latitude(),
                    longitude: p.get_longitude(),
                })
                .collect(),
        },
        navigation_status: Status {
            meta: meta(status.get_meta()?),
            mode: text(status.get_mode()?),
            off_route: status.get_off_route(),
            guidance_active: status.get_guidance_active(),
        },
        lane_current: Lane {
            meta: meta(lane.get_meta()?),
            road_category: i64::from(lane.get_road_category()),
            visible: lane.get_visible(),
            count: i64::from(lane.get_count()),
            current_lane: i64::from(lane.get_current_lane()),
            distance_m: i64::from(lane.get_distance_m()),
            available: lane.get_available()?.iter().map(i64::from).collect(),
        },
        traffic_signal: Traffic {
            meta: meta(t.get_meta()?),
            visible: t.get_visible(),
            distance_m: i64::from(t.get_distance_m()),
            source: text(t.get_source()?),
            red_valid: t.get_red_valid(),
            red_on: t.get_red_on(),
            red_remain_sec: i64::from(t.get_red_remain_sec()),
            left_valid: t.get_left_valid(),
            left_on: t.get_left_on(),
            left_remain_sec: i64::from(t.get_left_remain_sec()),
            green_valid: t.get_green_valid(),
            green_on: t.get_green_on(),
            green_remain_sec: i64::from(t.get_green_remain_sec()),
            right_valid: t.get_right_valid(),
            right_on: t.get_right_on(),
            right_remain_sec: i64::from(t.get_right_remain_sec()),
            uturn_valid: t.get_uturn_valid(),
            uturn_on: t.get_uturn_on(),
            uturn_remain_sec: i64::from(t.get_uturn_remain_sec()),
            ui_counter_valid: t.get_ui_counter_valid(),
            ui_counter_remain_sec: i64::from(t.get_ui_counter_remain_sec()),
        },
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        navigation::NavigationRuntime,
        serv::{settings::Settings, stock_turn::Junction, CarState, CarrotServ, TickInput},
        wire,
    };
    use openpilot_cereal::log_capnp::event;
    use openpilot_navd::stock_turn::Turn;

    fn turn_setup(
        mut nav: carrot_navi_state::Builder<'_>,
    ) -> Result<(CarrotServ, TickInput, Option<Junction>), Error> {
        let root = tempfile::tempdir()?;
        let params = openpilot_params::Params::open(root.path(), "d")?;
        params.put("AutoCurveSpeedLowerLimit", b"30")?;
        let mut settings = Settings::read(&params)?;
        settings.vehicle_route_drive = true;
        settings.turn_speed_mode = 0;
        settings.auto_turn_control = 2;
        settings.auto_turn_speed = 32.;
        settings.auto_turn_end = 1.;
        settings.deceleration = 1.35;
        settings.road_limit_offset = -1.;
        nav.set_connected(true);
        nav.set_schema_version(1);
        nav.set_session_id("speed");
        let mut status = nav.reborrow().init_navigation_status();
        status.reborrow().init_meta().set_present(true);
        status.set_mode("guiding");
        status.set_guidance_active(true);
        let mut current = nav.reborrow().init_guidance_current();
        current.reborrow().init_meta().set_present(true);
        current.set_road_name("\0");
        let mut speed = nav.reborrow().init_speed();
        speed.reborrow().init_meta().set_present(true);
        speed.set_road_limit_valid(true);
        speed.set_road_limit_kph(50);

        let junction = Some(Junction {
            turn: Turn {
                epoch: 1,
                stamp: 2,
                side: 1,
                city: true,
            },
            distance: 40.,
        });
        let input = TickInput {
            now: 10.,
            car: Some(CarState {
                can_valid: true,
                v_ego: 16.,
                v_cruise: 80.,
                ..CarState::default()
            }),
            selfdrive_alive: true,
            distance_traveled: 0.,
            vision_speed: 250.,
            route_speed: 250.,
            gps: Default::default(),
            nav_instruction: None,
            lane_change_wait: 0,
        };
        Ok((CarrotServ::new(settings), input, junction))
    }

    #[test]
    fn rerouting_releases_the_held_left_turn_before_the_new_right_turn() -> Result<(), Error> {
        let mut runtime = NavigationRuntime::default();
        let mut message = capnp::message::Builder::new_default();
        let mut nav = message.init_root::<carrot_navi_state::Builder>();
        let (mut serv, mut input, junction) = turn_setup(nav.reborrow())?;
        serv.settings.atc_merge = true;
        let mut current = nav.reborrow().get_guidance_current()?;
        current.set_turn_type(12);
        current.set_distance_m(29);
        let mut next = nav.reborrow().init_guidance_next();
        next.reborrow().init_meta().set_present(true);
        next.set_turn_type(12);
        next.set_distance_m(80);
        let mut route = nav.reborrow().init_route();
        route.reborrow().init_meta().set_present(true);
        route.set_remaining_distance_m(400);
        let mut line = route.init_polyline(2);
        line.reborrow().get(0).set_latitude(37.);
        line.reborrow().get(1).set_latitude(37.001);
        let mut speed = nav.reborrow().get_speed()?;
        speed.set_sdi_present(true);
        speed.set_sdi_type(1);
        speed.set_sdi_speed_limit_kph(50);
        speed.set_sdi_distance_m(180);

        // Unchanged odometer. Ordinary loss of TBT must still latch the turn.
        for second in [10_u32, 11] {
            input.now = f64::from(second);
            nav.reborrow()
                .get_speed()?
                .get_meta()?
                .set_sequence(second.into());
            nav.reborrow()
                .get_guidance_current()?
                .get_meta()?
                .set_present(second == 10);
            assert!(runtime.accept_v2(read(nav.reborrow_as_reader())?, input.now));
            serv.project(runtime.select(input.now, Some(0.)).unwrap());
            assert_eq!(serv.nav.x_turn_distance, 29.);
            assert_eq!(serv.tick(input.clone()).atc_type, "turn left");
        }

        // The old items are repeated alongside fresh speed. Only the new
        // status still claims the route after the original 10 s lease.
        nav.reborrow()
            .get_guidance_current()?
            .get_meta()?
            .set_present(true);
        let mut status = nav.reborrow().get_navigation_status()?;
        status.set_mode("rerouting");
        status.set_off_route(false);
        status.set_guidance_active(false);
        status.get_meta()?.set_sequence(2);
        serv.nav.merge_ahead = Some(crate::serv::merge::MergeAhead {
            distance: 40.,
            left: true,
        });
        for second in [20_u32, 21, 22] {
            if second == 22 {
                // A status-only recovery must not re-arm cached guidance.
                let mut status = nav.reborrow().get_navigation_status()?;
                status.set_mode("guiding");
                status.set_guidance_active(true);
                status.get_meta()?.set_sequence(3);
            }
            input.now = f64::from(second);
            nav.reborrow()
                .get_speed()?
                .get_meta()?
                .set_sequence(second.into());
            assert!(runtime.accept_v2(read(nav.reborrow_as_reader())?, input.now));
            let view = runtime.select(input.now, Some(0.)).unwrap();
            let c = &view.selection.snapshot.as_ref().unwrap().control;
            assert!(view.external_route_active && !c.off_route);
            assert!(c.speed_present && c.safety.is_some());
            assert!(!c.current.present && !c.next.present);
            assert!(!c.route_present && c.route_points.is_empty());
            serv.project(view);
            let decision = serv.tick_with_stock_junction(input.clone(), junction);
            assert_eq!(decision.atc_type, "none");
            assert!(!matches!(
                decision.source.as_str(),
                "atc" | "atc2" | "stock_turn"
            ));
            assert_eq!((serv.nav.x_turn_distance, serv.nav.goal_distance), (0., 0.));
        }

        let mut current = nav.reborrow().get_guidance_current()?;
        current.reborrow().get_meta()?.set_sequence(4);
        current.set_turn_type(13);
        current.set_distance_m(26);
        let mut route = nav.reborrow().get_route()?;
        route
            .reborrow()
            .get_meta()?
            .set_received_mono_time_nanos(23_000_000_000);
        route.get_polyline()?.get(1).set_longitude(127.001);
        nav.reborrow().get_speed()?.get_meta()?.set_sequence(23);
        input.now = 23.;
        assert!(runtime.accept_v2(read(nav.reborrow_as_reader())?, input.now));
        let view = runtime.select(input.now, Some(0.)).unwrap();
        let c = &view.selection.snapshot.as_ref().unwrap().control;
        assert_eq!(c.route_points[1], (37.001, 127.001));
        assert!(!c.next.present);
        serv.project(view);
        assert_eq!((serv.nav.turn_type, serv.nav.x_turn_distance), (13, 26.));
        assert_eq!(serv.tick(input).atc_type, "turn right");
        Ok(())
    }

    #[test]
    fn speed_only_guiding_keeps_the_stock_turn_until_real_guidance_arrives() -> Result<(), Error> {
        let mut runtime = NavigationRuntime::default();
        let mut message = capnp::message::Builder::new_default();
        let mut nav = message.init_root::<carrot_navi_state::Builder>();
        let (mut serv, mut input, junction) = turn_setup(nav.reborrow())?;
        assert_eq!(
            serv.tick_with_stock_junction(input.clone(), junction)
                .source,
            "stock_turn"
        );
        input.now += 0.05;
        input.distance_traveled = 0.8;
        assert!(runtime.accept_v2(read(nav.reborrow_as_reader())?, input.now));
        serv.project(runtime.select(input.now, None).unwrap());
        let decision = serv.tick_with_stock_junction(input.clone(), junction);
        assert_eq!(decision.source, "stock_turn");
        assert!(serv.speed.external_active);
        let bytes = wire::carrot(&serv, &decision, "", 1, "")?;
        let msg = capnp::serialize::read_message(&bytes[..], Default::default())?;
        let event::CarrotMan(man) = msg.get_root::<event::Reader>()?.which()? else {
            panic!()
        };
        let man = man?;
        assert!(!man.get_external_route_active());
        assert!(!man.get_navi_owner()?.is_empty());
        let bytes = wire::instruction(&serv, &decision, None, 1)?;
        let msg = capnp::serialize::read_message(&bytes[..], Default::default())?;
        let event = msg.get_root::<event::Reader>()?;
        assert!(event.get_valid());
        let event::NavInstructionCarrot(instruction) = event.which()? else {
            panic!()
        };
        let instruction = instruction?;
        assert!(instruction.get_all_maneuvers()?.is_empty());
        assert_eq!(instruction.get_maneuver_distance(), 0.);
        assert!((instruction.get_speed_limit() - 50. / 3.6).abs() < 0.001);
        for (gas, brake) in [(true, false), (false, true)] {
            let mut driver = input.clone();
            let car = driver.car.as_mut().unwrap();
            car.gas_pressed = gas;
            car.brake_pressed = brake;
            assert_ne!(
                serv.clone()
                    .tick_with_stock_junction(driver, junction)
                    .source,
                "stock_turn"
            );
        }
        // Same speed owner, but the maneuver changes from Mapbox to the app.
        let mut handover = serv.clone();
        let mut map = input.clone();
        map.nav_instruction = Some(crate::serv::InstructionInput {
            kind: "turn".into(),
            modifier: "left".into(),
            primary_text: "Mapbox".into(),
            maneuver_distance: 100.,
            distance_remaining: 200.,
            time_remaining: 20.,
            speed_limit: 0.,
        });
        handover.tick(map);
        assert_eq!(
            (handover.nav.turn_info, handover.nav.x_turn_distance),
            (1, 100.)
        );
        let mut turns = NavigationRuntime::default();
        let mut p = read(nav.reborrow_as_reader())?;
        p.guidance_current.meta.present = true;
        p.guidance_current.turn_type = 13;
        p.guidance_next.meta.present = true;
        p.guidance_next.turn_type = 12;
        p.guidance_next.distance_m = 80;
        assert!(turns.accept_v2(p.clone(), 11.));
        handover.project(turns.select(11., None).unwrap());
        assert_eq!(
            (handover.nav.turn_info, handover.nav.x_turn_distance),
            (2, 0.)
        );
        assert_eq!(handover.nav.x_next_turn_distance, 80.);
        handover.nav.x_turn_distance = -2.;
        p.guidance_next.distance_m = 0;
        p.guidance_next.meta.sequence += 1;
        assert!(turns.accept_v2(p, 12.));
        handover.project(turns.select(12., None).unwrap());
        assert_eq!(handover.nav.x_turn_distance, -2.);
        assert_eq!(handover.nav.x_next_turn_distance, 0.);

        nav.reborrow()
            .get_navigation_status()?
            .set_route_present(true);
        input.now += 0.05;
        assert!(runtime.accept_v2(read(nav.reborrow_as_reader())?, input.now));
        serv.project(runtime.select(input.now, None).unwrap());
        assert!(serv.external_route_active());
        assert_ne!(
            serv.tick_with_stock_junction(input.clone(), junction)
                .source,
            "stock_turn"
        );
        // A route revision can briefly have neither a polyline nor a turn.
        nav.reborrow()
            .get_navigation_status()?
            .set_route_present(false);
        assert!(runtime.accept_v2(read(nav.reborrow_as_reader())?, 11.));
        assert!(runtime.select(11., None).unwrap().external_route_active);
        assert!(runtime.accept_v2(read(nav.reborrow_as_reader())?, 21.));
        assert!(!runtime.select(21., None).unwrap().external_route_active);
        Ok(())
    }
}
