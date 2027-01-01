use crate::{
    serv::{CarrotServ, Decision},
    Error,
};
use num_traits::ToPrimitive;
use openpilot_cereal::log_capnp::{event, nav_instruction};
use openpilot_navd::geometry::Coordinate;

fn integer(value: f64) -> Result<i32, Error> {
    value
        .trunc()
        .to_i32()
        .ok_or(Error::Contract("cereal Int32 conversion"))
}
fn float(value: f64) -> Result<f32, Error> {
    value
        .to_f32()
        .ok_or(Error::Contract("cereal Float32 conversion"))
}
fn count(value: usize) -> Result<u32, Error> {
    u32::try_from(value).map_err(|_| Error::Contract("cereal list size"))
}

/// navRoute, stamped with carrot_man's `carrotRouteId` (RouteSource).
pub fn route(coordinates: &[Coordinate], route_id: u64, timestamp: u64) -> Result<Vec<u8>, Error> {
    let mut output = capnp::message::Builder::new_default();
    let mut event = output.init_root::<event::Builder>();
    event.set_log_mono_time(timestamp);
    event.set_valid(true);
    let mut route = event.init_nav_route();
    route.set_carrot_route_id(route_id);
    let mut list = route.init_coordinates(count(coordinates.len())?);
    for (i, coordinate) in coordinates.iter().enumerate() {
        let mut point = list.reborrow().get(count(i)?);
        point.set_latitude(float(coordinate.latitude)?);
        point.set_longitude(float(coordinate.longitude)?);
    }
    Ok(capnp::serialize::write_message_to_words(&output))
}

pub fn carrot(
    state: &CarrotServ,
    decision: &Decision,
    remote: &str,
    timestamp: u64,
    paths: &str,
) -> Result<Vec<u8>, Error> {
    if state.main_text_python_json.is_some() {
        return Err(Error::Contract("cereal main text UTF-8 encoding"));
    }
    if state.command.handler_failed || !state.command.command_text || !state.command.argument_text {
        return Err(Error::Contract("command publication text"));
    }
    let mut output = capnp::message::Builder::new_default();
    let mut event = output.init_root::<event::Builder>();
    event.set_log_mono_time(timestamp);
    event.set_valid(true);
    let mut carrot = event.init_carrot_man();
    carrot.set_active_carrot(
        i32::try_from(state.nav.active_carrot)
            .map_err(|_| Error::Contract("active carrot Int32"))?,
    );
    carrot.set_n_road_limit_speed(integer(decision.published_road_limit)?);
    carrot.set_remote(remote);
    carrot.set_x_spd_type(
        i32::try_from(state.nav.speed_type).map_err(|_| Error::Contract("speed type Int32"))?,
    );
    carrot.set_x_spd_limit(integer(state.nav.speed_limit)?);
    carrot.set_x_spd_dist(integer(state.nav.speed_distance)?);
    // x_spd_limit includes the user's control margin: never the posted limit.
    if matches!(state.nav.speed_type, 0 | 1 | 7 | 8 | 75 | 76)
        && state.nav.speed_distance > 0.
        && state.nav.sdi_limit > 0.
        && state.nav.sdi_limit <= 300.
    {
        carrot.set_x_spd_posted_kph(integer(state.nav.sdi_limit)?.try_into().unwrap_or(0));
    }
    carrot.set_x_spd_count_down(
        i32::try_from(state.speed.left_speed_seconds)
            .map_err(|_| Error::Contract("speed countdown Int32"))?,
    );
    carrot.set_x_turn_info(
        i32::try_from(state.nav.turn_info).map_err(|_| Error::Contract("turn Int32"))?,
    );
    carrot.set_x_dist_to_turn(integer(state.nav.x_turn_distance)?);
    carrot.set_x_turn_count_down(
        i32::try_from(state.speed.left_turn_seconds)
            .map_err(|_| Error::Contract("turn countdown Int32"))?,
    );
    carrot.set_atc_type(decision.atc_type.as_str());
    carrot.set_v_turn_speed(integer(decision.vturn_speed)?);
    carrot.set_sz_pos_road_name(format!("{} {}", state.nav.road_name, decision.debug_text).trim());
    carrot.set_sz_t_b_t_main_text(state.nav.main_text.as_str());
    carrot.set_desired_speed(integer(decision.desired_speed)?);
    carrot.set_desired_source(decision.source.as_str());
    carrot.set_carrot_cmd_index(
        i32::try_from(state.command.command_index).map_err(|_| Error::Contract("command Int32"))?,
    );
    carrot.set_carrot_cmd(state.command.command.as_str());
    carrot.set_carrot_arg(state.command.argument.as_str());
    carrot.set_traffic_state(
        i32::try_from(state.traffic_state).map_err(|_| Error::Contract("traffic Int32"))?,
    );
    carrot.set_x_pos_angle(float(state.gps.bearing)?);
    carrot.set_x_pos_lat(float(state.gps.latitude)?);
    carrot.set_x_pos_lon(float(state.gps.longitude)?);
    carrot.set_x_pos_speed(float(decision.position_speed)?);
    carrot.set_position_fix_mono_time((state.gps.last_calculate * 1e9).max(0.) as u64);
    carrot.set_position_mono_time((state.gps.position_mono_time * 1e9).max(0.) as u64);
    carrot.set_position_source(state.gps.position_source);
    carrot.set_position_heading_valid(state.gps.position_heading_valid);
    carrot.set_n_go_pos_dist(integer(state.nav.goal_distance)?);
    carrot.set_n_go_pos_time(integer(state.nav.goal_time)?);
    carrot.set_sz_sdi_descr(state.sdi_description(decision).as_str());
    carrot.set_navi_paths(paths);
    carrot.set_left_sec(
        i32::try_from(state.speed.carrot_left_seconds)
            .map_err(|_| Error::Contract("left seconds Int32"))?,
    );
    carrot.set_vehicle_navi_active(decision.vehicle_display.0);
    carrot.set_vehicle_navi_speed(
        i32::try_from(decision.vehicle_display.1)
            .map_err(|_| Error::Contract("vehicle speed Int32"))?,
    );
    carrot.set_vehicle_navi_section_active(decision.vehicle_display.2);
    carrot.set_vehicle_navi_available(decision.vehicle_available);
    let selection = state.projected.as_ref().map(|p| &p.selection);
    let owner = selection.and_then(|s| s.snapshot.as_ref());
    carrot.set_navi_owner(owner.map_or("", |s| s.source.name()));
    carrot.set_external_route_active(external_route_connected(state));
    // The planner's junction assist stays off while any app is connected.
    carrot.set_external_navigation_connected(state.speed.external_active);
    carrot.set_navi_session_id(owner.map_or("", |s| s.session_id.as_str()));
    carrot.set_navi_sequence(owner.map_or(0, |s| s.sequence));
    carrot.set_navi_owner_age_ms(
        selection
            .and_then(|s| s.owner_age_s)
            .map_or(Ok(-1), |v| integer(v * 1000.))?,
    );
    carrot.set_navi_safety_age_ms(
        selection
            .and_then(|s| s.safety_age_s)
            .map_or(Ok(-1), |v| integer(v * 1000.))?,
    );
    carrot.set_navi_lifecycle(owner.map_or("idle", |s| match s.lifecycle {
        crate::sources::Lifecycle::Idle => "idle",
        crate::sources::Lifecycle::Guiding => "guiding",
        crate::sources::Lifecycle::Stopped => "stopped",
        crate::sources::Lifecycle::Arrived => "arrived",
    }));
    carrot.set_navi_control_allowed(owner.is_some() && state.has_control);
    carrot.set_navi_safety_rejection(decision.safety_rejection.as_str());
    carrot.set_decel_provider(decision.decel_provider.as_str());
    carrot.set_decel_reason(decision.source.as_str());
    let lanes_text = format!(
        "{}{}",
        state
            .nav
            .atc_lanes
            .map_or(String::new(), |(here, before)| format!("{here},{before}")),
        state
            .nav
            .atc_lane_changes
            .map_or(String::new(), |k| format!(",t{k}"))
    );
    carrot.set_atc_lanes(lanes_text.as_str());
    carrot.set_vehicle_navi_curve_current_speed(float(decision.vehicle_curve_display.0)?);
    carrot.set_vehicle_navi_curve_is_ramp(decision.vehicle_curve_display.1);
    carrot.set_vehicle_navi_junction_type(decision.vehicle_junction_display.0);
    carrot.set_vehicle_navi_junction_side(decision.vehicle_junction_display.1);
    carrot.set_vehicle_navi_junction_distance(decision.vehicle_junction_display.2);
    carrot.set_vehicle_navi_atc_active(state.vehicle_tbt.active);
    Ok(capnp::serialize::write_message_to_words(&output))
}

/// carrot_serv `_external_navigation_connected`: connection freshness, not
/// active guidance.
#[cfg(test)]
fn external_navigation_connected(state: &CarrotServ) -> bool {
    state.navi_active || state.nav.active_count > 0 || state.nav.active_kisa_count > 0
}

/// carrot c5bbdfd8f `_external_route_connected`: a Carrot app owning TBT and
/// the route. Waze (KISA) supplies speed and hazards only, so Mapbox guidance
/// keeps running beside it.
pub fn external_route_connected(state: &CarrotServ) -> bool {
    state.navi_active || state.nav.active_count > 0
}

pub fn instruction(
    state: &CarrotServ,
    decision: &Decision,
    fallback: Option<nav_instruction::Reader<'_>>,
    timestamp: u64,
) -> Result<Vec<u8>, Error> {
    let mut output = capnp::message::Builder::new_default();
    let mut event = output.init_root::<event::Builder>();
    event.set_log_mono_time(timestamp);
    event.set_valid(false);
    // carrot_serv: TMAP's own guidance only while an external navigation is
    // connected; a stock bump/curve/section (activeCarrot 4-6) alone must not
    // publish an empty instruction over the navd (Mapbox) one.
    if state.speed.external_active
        && state.nav.active_carrot > 1
        && state.nav.active_kisa_count <= 0
    {
        event.set_valid(true);
        let mut instruction = event.init_nav_instruction_carrot();
        instruction.set_distance_remaining(float(state.nav.goal_distance)?);
        instruction.set_time_remaining(float(state.nav.goal_time)?);
        instruction.set_time_remaining_typical(float(state.nav.goal_time)?);
        instruction.set_speed_limit(float(if decision.published_road_limit > 0. {
            decision.published_road_limit / 3.6
        } else {
            0.
        })?);
        instruction.set_maneuver_distance(float(state.nav.turn_distance)?);
        let secondary = if state.nav.far_direction.is_empty() {
            state.nav.near_direction.clone()
        } else {
            format!("{}[{}]", state.nav.near_direction, state.nav.far_direction)
        };
        instruction.set_maneuver_secondary_text(secondary.as_str());
        instruction.set_maneuver_primary_text(state.nav.main_text.as_str());
        let current = crate::serv::turn_mapping(state.nav.turn_type, true);
        let next = crate::serv::turn_mapping(state.nav.next_turn_type, true);
        instruction.set_maneuver_type(current.0);
        instruction.set_maneuver_modifier(current.1);
        let length = if state.nav.turn_type < 0 {
            0
        } else if state.nav.next_turn_distance >= state.nav.turn_distance {
            2
        } else {
            1
        };
        let mut maneuvers = instruction.init_all_maneuvers(length);
        if length > 0 {
            let mut item = maneuvers.reborrow().get(0);
            item.set_distance(float(state.nav.x_turn_distance)?);
            item.set_type(current.0);
            item.set_modifier(current.1);
        }
        if length > 1 {
            let mut item = maneuvers.reborrow().get(1);
            item.set_distance(float(state.nav.next_turn_distance)?);
            item.set_type(next.0);
            item.set_modifier(next.1);
        }
    } else if state.vehicle_tbt.active && state.nav.turn_info > 0 {
        // carrot_serv: the stock TBT maneuver (Valhalla names), one maneuver.
        match crate::serv::vehicle_tbt_maneuver(state.vehicle_tbt.display_type, state.nav.turn_info)
        {
            Some((kind, modifier)) => {
                event.set_valid(true);
                let distance = state.nav.x_turn_distance.max(0.);
                let text = state.nav.main_text.as_str();
                stock_instruction(
                    event.init_nav_instruction_carrot(),
                    state,
                    (kind, modifier, distance, text),
                )?;
            }
            None => {
                event.init_nav_instruction_carrot();
            }
        }
    } else if let Some(g) = &state.vehicle_tbt.guidance {
        // Stock straight (continue) or roundabout guidance: no ATC.
        event.set_valid(true);
        stock_instruction(
            event.init_nav_instruction_carrot(),
            state,
            (g.kind, g.modifier, g.distance, g.label),
        )?;
    } else if let Some(fallback) = fallback.filter(|_| !external_route_connected(state)) {
        // carrot_serv.py: with no Carrot route app connected, navd's (Mapbox)
        // instruction is republished, valid, so a destination set on Carrot
        // Web drives the N16 navigation inputs without a phone app. Waze's
        // road limit replaces Mapbox's while Waze is connected (c5bbdfd8f).
        event.set_valid(true);
        event.set_nav_instruction_carrot(fallback)?;
        if state.nav.active_kisa_count > 0 {
            let limit = if state.nav.road_limit > 0. {
                state.nav.road_limit / 3.6
            } else {
                0.
            };
            if let event::NavInstructionCarrot(Ok(mut instruction)) =
                event.reborrow().which().map_err(capnp::Error::from)?
            {
                instruction.set_speed_limit(float(limit)?);
            }
        }
    } else {
        event.init_nav_instruction_carrot();
    }
    Ok(capnp::serialize::write_message_to_words(&output))
}

fn stock_instruction(
    mut instruction: nav_instruction::Builder<'_>,
    state: &CarrotServ,
    (kind, modifier, distance, text): (&str, &str, f64, &str),
) -> Result<(), Error> {
    let limit = if state.nav.road_limit > 0. {
        state.nav.road_limit / 3.6
    } else {
        0.
    };
    instruction.set_speed_limit(float(limit)?);
    instruction.set_maneuver_distance(float(distance)?);
    instruction.set_maneuver_primary_text(text);
    instruction.set_maneuver_type(kind);
    instruction.set_maneuver_modifier(modifier);
    let mut item = instruction.init_all_maneuvers(1).get(0);
    item.set_distance(float(distance)?);
    item.set_type(kind);
    item.set_modifier(modifier);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn serv() -> CarrotServ {
        let settings = serde_json::from_value(serde_json::json!({"bump_speed":0.,"bump_time":0.,"bump_end_distance":0.,"control_end":0.,"rear_hold_distance":0.,"control_mode":0,"vehicle_can_control":0,"school_control":false,"camera_control_mode":0,"safety_factor":0.,"deceleration":0.,"countdown_mode":0,"turn_speed_mode":0,"map_turn_factor":0.,"auto_turn_speed":0.,"auto_turn_map_change":0,"auto_turn_control":0,"auto_turn_end":0.,"curve_lower_limit":0.,"is_metric":true,"road_limit_offset":0.,"curve_factor":0.,"language":"en"})).unwrap();
        CarrotServ::new(settings)
    }

    fn read_instruction(bytes: &[u8]) -> (bool, String, String, f32, u32) {
        let mut slice = bytes;
        let message = capnp::serialize::read_message_from_flat_slice(
            &mut slice,
            capnp::message::ReaderOptions::new(),
        )
        .unwrap();
        let event = message.get_root::<event::Reader>().unwrap();
        let event::NavInstructionCarrot(Ok(i)) = event.which().unwrap() else {
            panic!("not navInstructionCarrot");
        };
        (
            event.get_valid(),
            i.get_maneuver_type().unwrap().to_str().unwrap().to_owned(),
            i.get_maneuver_modifier()
                .unwrap()
                .to_str()
                .unwrap()
                .to_owned(),
            i.get_maneuver_distance(),
            i.get_all_maneuvers().unwrap().len(),
        )
    }

    /// carrot_man send_routes: navRoute carries the selection's carrotRouteId.
    #[test]
    fn a_route_carries_its_carrot_route_id() {
        let bytes = route(&[Coordinate::new(37.5, 127.25)], 42, 1).unwrap();
        let mut slice = bytes.as_slice();
        let message = capnp::serialize::read_message_from_flat_slice(
            &mut slice,
            capnp::message::ReaderOptions::new(),
        )
        .unwrap();
        let event = message.get_root::<event::Reader>().unwrap();
        let event::NavRoute(Ok(r)) = event.which().unwrap() else {
            panic!("not navRoute");
        };
        assert_eq!(r.get_carrot_route_id(), 42);
        let point = r.get_coordinates().unwrap().get(0);
        assert_eq!(
            (point.get_latitude(), point.get_longitude()),
            (37.5, 127.25)
        );
    }

    fn stock_decision(state: &mut CarrotServ, car: crate::serv::CarState) -> Decision {
        state.tick(crate::serv::TickInput {
            now: 1.,
            car: Some(car),
            selfdrive_alive: true,
            distance_traveled: 0.,
            vision_speed: 250.,
            path_bend: None,
            route_speed: 250.,
            gps: Default::default(),
            nav_instruction: None,
            lane_change_wait: 0,
        })
    }

    /// carrot_serv test_vehicle_bump_active_carrot_does_not_clobber_stock_navi_instruction
    /// and test_carplay_tmap_0x2a3_0x41_straight_and_0x93_0x95_ramps
    #[test]
    fn stock_tbt_publishes_its_own_instruction_and_a_stock_bump_none() {
        let mut state = serv();
        state.settings.vehicle_can_control = 1;
        state.settings.control_mode = 2;
        state.settings.bump_end_distance = 2.;
        state.settings.bump_speed = 25.;
        state.settings.bump_time = 4.;
        state.settings.deceleration = 1.2;
        state.settings.auto_turn_control = 2;
        state.settings.auto_turn_speed = 25.;
        state.settings.auto_turn_end = 5.;
        let car = crate::serv::CarState {
            v_ego: 30. / 3.6,
            speed_limit: 50.,
            speed_bump_distance: 20.,
            vehicle_navi_active: true,
            vehicle_navi_available: true,
            vehicle_navi_turn_info: 2,
            vehicle_navi_turn_distance: 80.,
            vehicle_navi_turn_display_type: 0x10,
            ..Default::default()
        };
        let decision = stock_decision(&mut state, car.clone());
        assert_eq!(state.nav.active_carrot, 5);
        assert!(!state.vehicle_tbt.active);
        assert!(!read_instruction(&instruction(&state, &decision, None, 1).unwrap()).0);
        state.settings.vehicle_navi_route_drive = true;
        let decision = stock_decision(&mut state, car.clone());
        assert_eq!(state.nav.active_carrot, 5);
        assert!(state.vehicle_tbt.active);
        let (valid, kind, modifier, distance, count) =
            read_instruction(&instruction(&state, &decision, None, 1).unwrap());
        assert!(valid);
        assert_eq!(
            (kind.as_str(), modifier.as_str(), count),
            ("turn", "right", 1)
        );
        assert!((distance - 80.).abs() < 1e-3);
        // CarPlay 0x41 straight: no ATC, a continue/straight instruction
        let straight = crate::serv::CarState {
            vehicle_navi_turn_info: 9,
            vehicle_navi_turn_distance: 1200.,
            vehicle_navi_turn_display_type: 0x41,
            ..car.clone()
        };
        let decision = stock_decision(&mut state, straight);
        assert_eq!(
            (state.nav.turn_info, decision.atc_type.as_str()),
            (-1, "none")
        );
        let (valid, kind, modifier, distance, _) =
            read_instruction(&instruction(&state, &decision, None, 1).unwrap());
        assert!(valid);
        assert_eq!((kind.as_str(), modifier.as_str()), ("continue", "straight"));
        assert!((distance - 1200.).abs() < 1e-3);
        state.settings.vehicle_navi_route_drive = false;
        let decision = stock_decision(&mut state, car);
        assert!(!state.vehicle_tbt.active);
        assert!(!read_instruction(&instruction(&state, &decision, None, 1).unwrap()).0);
    }

    /// test_stock_atc_applies_separate_settings_only_to_stock_guidance
    #[test]
    fn separate_stock_atc_settings_apply_only_to_stock_guidance() {
        for (separate, mode, expected_turn, expected_speed, slows) in [
            (false, 0, true, 30., true),
            (true, 0, false, 15., false),
            (true, 1, true, 15., false),
            (true, 2, true, 15., true),
            (true, 3, false, 15., true),
        ] {
            let mut state = serv();
            state.settings.vehicle_navi_route_drive = true;
            state.settings.vehicle_navi_atc_separate = separate;
            state.settings.vehicle_navi_atc_mode = mode;
            state.settings.vehicle_navi_atc_turn_speed = 15.;
            state.settings.vehicle_navi_atc_turn_end = 12.;
            state.settings.vehicle_navi_atc_map_change = true;
            state.settings.auto_turn_control = 2;
            state.settings.auto_turn_speed = 30.;
            state.settings.auto_turn_end = 5.;
            state.settings.deceleration = 1.5;
            state.speed.atc_activate_count = 1;
            let car = crate::serv::CarState {
                v_ego: 20.,
                vehicle_navi_turn_info: 2,
                vehicle_navi_turn_distance: 35.,
                vehicle_navi_turn_display_type: 0x43,
                ..Default::default()
            };
            let decision = stock_decision(&mut state, car);
            assert!(state.vehicle_tbt.active);
            assert_eq!(
                decision.atc_type != "none",
                expected_turn,
                "{separate} {mode}"
            );
            assert_eq!(decision.source == "hda_atc", slows, "{separate} {mode}");
            let shown = state.command.command == "DISPLAY" && state.command.argument == "MAP";
            assert_eq!(shown, separate, "{separate} {mode}");
            let atc = state.auto_turn((2, 35.), None, false);
            assert_eq!(atc.speed, expected_speed);
            let end = if separate { 12. } else { 5. };
            assert!((atc.distance - end * expected_speed / 3.6).abs() < 1e-9);
        }
    }

    /// carrot_serv: carrotMan.vehicleNaviAtcActive is the stock TBT driving
    /// ATC (test_waze_mapbox_navigation: `vehicleNaviAtcActive == (not external)`).
    #[test]
    fn carrot_man_flags_stock_tbt_guidance() {
        let atc_active = |state: &CarrotServ, decision: &Decision| {
            let bytes = carrot(state, decision, "", 1, "").unwrap();
            let mut slice = bytes.as_slice();
            let message = capnp::serialize::read_message_from_flat_slice(
                &mut slice,
                capnp::message::ReaderOptions::new(),
            )
            .unwrap();
            let event = message.get_root::<event::Reader>().unwrap();
            let event::CarrotMan(Ok(c)) = event.which().unwrap() else {
                panic!("not carrotMan");
            };
            c.get_vehicle_navi_atc_active()
        };
        let mut state = serv();
        state.settings.vehicle_navi_route_drive = true;
        let car = crate::serv::CarState {
            v_ego: 20.,
            vehicle_navi_turn_info: 2,
            vehicle_navi_turn_distance: 80.,
            vehicle_navi_turn_display_type: 0x43,
            ..Default::default()
        };
        let decision = stock_decision(&mut state, car.clone());
        assert!(atc_active(&state, &decision));
        // an external navigation owns ATC
        state.navi_active = true;
        let decision = stock_decision(&mut state, car);
        assert!(!atc_active(&state, &decision));
    }

    /// navd's instruction stands in only while no external navigation is
    /// connected, as carrot_serv's `elif not _external_navigation_connected()`.
    #[test]
    fn navd_instruction_only_without_external_navigation() {
        let mut state = serv();
        assert!(!external_navigation_connected(&state));
        state.navi_active = true;
        assert!(external_navigation_connected(&state));
        state.navi_active = false;
        state.nav.active_count = 1;
        assert!(external_navigation_connected(&state));
        state.nav.active_count = 0;
        state.nav.active_kisa_count = 1;
        assert!(external_navigation_connected(&state));
    }
}
