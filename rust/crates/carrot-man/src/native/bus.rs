use crate::{
    curve::ModelPath,
    navigation::v2,
    serv::{CarState, GpsInput, InstructionInput},
    Error,
};
use openpilot_cereal::{
    car_capnp::car_state,
    log_capnp::{event, nav_instruction, LaneChangeDirection, LaneChangeState},
};
use openpilot_messaging::state::State;
use openpilot_navd::{
    geometry::Coordinate,
    stock_turn::{Candidate, Turn},
};

#[path = "bus_v2.rs"]
mod navi;

pub struct Inputs {
    pub car: Option<CarState>,
    pub selfdrive_alive: bool,
    pub distance_traveled: f64,
    pub selfdrive_active: bool,
    pub model: ModelPath,
    pub model_usable: bool,
    pub model_stamp: u64,
    pub gps: GpsInput,
    pub v2: Option<v2::Payload>,
    pub v2_alive: bool,
    pub navd_route: Option<Vec<Coordinate>>,
    pub instruction: Option<InstructionInput>,
    pub x_state: i64,
    pub traffic_state: i64,
    pub network_connected: bool,
    /// preLaneChange side from modelV2.meta: 1 left, 2 right, 0 not waiting.
    pub lane_change_wait: u8,
}

macro_rules! topic {
    ($state:expr,$name:expr,$variant:ident) => {{
        let event::$variant(value) = $state.topic($name)?.event()?.which()? else {
            return Err(Error::Contract("cereal service union"));
        };
        value?
    }};
}

fn text(value: capnp::text::Reader<'_>) -> Result<String, Error> {
    value
        .to_str()
        .map(str::to_owned)
        .map_err(|_| Error::Contract("invalid cereal UTF-8"))
}
pub fn car(reader: car_state::Reader<'_>) -> Result<CarState, Error> {
    Ok(CarState {
        v_ego: f64::from(reader.get_v_ego()),
        a_ego: f64::from(reader.get_a_ego()),
        v_clu_ratio: f64::from(reader.get_v_clu_ratio()),
        v_ego_cluster: f64::from(reader.get_v_ego_cluster()),
        v_cruise: f64::from(reader.get_v_cruise()),
        cruise_speed: f64::from(reader.get_cruise_state()?.get_speed()),
        log_carrot: text(reader.get_log_carrot()?)?,
        speed_limit: f64::from(reader.get_speed_limit()),
        speed_limit_distance: f64::from(reader.get_speed_limit_distance()),
        speed_bump_distance: f64::from(reader.get_speed_bump_distance()),
        school_zone_active: reader.get_school_zone_active(),
        vehicle_navi_active: reader.get_vehicle_navi_active(),
        vehicle_navi_speed: f64::from(reader.get_vehicle_navi_speed()),
        vehicle_navi_section_active: reader.get_vehicle_navi_section_active(),
        vehicle_navi_available: reader.get_vehicle_navi_available(),
        vehicle_navi_curve_distance: f64::from(reader.get_vehicle_navi_curve_distance()),
        vehicle_navi_curve_speed: f64::from(reader.get_vehicle_navi_curve_speed()),
        vehicle_navi_curve_curvature: f64::from(reader.get_vehicle_navi_curve_curvature()),
        vehicle_navi_curve_route_active: reader.get_vehicle_navi_curve_route_active(),
        vehicle_navi_curve_route_state: reader.get_vehicle_navi_curve_route_state(),
        vehicle_navi_curve_target_speed: f64::from(reader.get_vehicle_navi_curve_target_speed()),
        vehicle_navi_curve_is_ramp: reader.get_vehicle_navi_curve_is_ramp(),
        vehicle_navi_curve_road_allowed: reader.get_vehicle_navi_curve_road_allowed(),
        vehicle_navi_junction_type: reader.get_vehicle_navi_junction_type(),
        vehicle_navi_junction_side: reader.get_vehicle_navi_junction_side(),
        vehicle_navi_junction_distance: f64::from(reader.get_vehicle_navi_junction_distance()),
        vehicle_navi_junction_lane: reader.get_vehicle_navi_junction_lane(),
        vehicle_navi_frw_info: reader.get_vehicle_navi_frw_info(),
        gas_pressed: reader.get_gas_pressed(),
        brake_pressed: reader.get_brake_pressed(),
        steering_pressed: reader.get_steering_pressed(),
        steering_torque: f64::from(reader.get_steering_torque()),
        steering_angle_deg: f64::from(reader.get_steering_angle_deg()),
        can_valid: reader.get_can_valid(),
        can_timeout: reader.get_can_timeout(),
        left_blindspot: reader.get_left_blindspot(),
        right_blindspot: reader.get_right_blindspot(),
    })
}

pub fn instruction(reader: nav_instruction::Reader<'_>) -> Result<InstructionInput, Error> {
    Ok(InstructionInput {
        distance_remaining: f64::from(reader.get_distance_remaining()),
        time_remaining: f64::from(reader.get_time_remaining()),
        speed_limit: f64::from(reader.get_speed_limit()),
        maneuver_distance: f64::from(reader.get_maneuver_distance()),
        primary_text: text(reader.get_maneuver_primary_text()?)?,
        kind: text(reader.get_maneuver_type()?)?,
        modifier: text(reader.get_maneuver_modifier()?)?,
    })
}
pub fn fallback(state: &State) -> Result<Option<nav_instruction::Reader<'_>>, Error> {
    let topic = state.topic("navInstruction")?;
    if !topic.alive || !topic.valid {
        return Ok(None);
    }
    Ok(Some(topic!(state, "navInstruction", NavInstruction)))
}

pub fn stock_junction(state: &State, now: f64) -> Option<crate::serv::stock_turn::Junction> {
    // Do not reuse the last 800 ms match while mapsd withdraws it.
    if fallback(state)
        .ok()?
        .is_some_and(|nav| !openpilot_navd::external::speed_limit_only(nav))
    {
        return None;
    }
    let fresh = |name: &str, age| {
        state.topic(name).ok().filter(|topic| {
            topic.seen && topic.valid && (0. ..=age).contains(&(now - topic.receive_time))
        })
    };
    if let Some(topic) = fresh("carrotNavi", 1.) {
        let event::CarrotNavi(Ok(nav)) = topic.event().ok()?.which().ok()? else {
            return None;
        };
        if openpilot_navd::external::v2_route_claim(nav, now).ok()? {
            return None;
        }
    }
    let event::CarState(Ok(car)) = fresh("carState", 0.25)?.event().ok()?.which().ok()? else {
        return None;
    };
    let event::CarControl(Ok(control)) = fresh("carControl", 0.25)?.event().ok()?.which().ok()?
    else {
        return None;
    };
    if !control.get_long_active() || car.get_gas_pressed() || car.get_brake_pressed() {
        return None;
    }
    let candidate = Candidate::read(car, (now * 1e9) as u64)?;
    if !candidate.driver_allows(
        [car.get_left_blinker(), car.get_right_blinker()],
        [control.get_left_blinker(), control.get_right_blinker()],
    ) {
        return None;
    }
    let event = fresh("mapRenderState", 0.8)?.event().ok()?;
    let observed = event.get_log_mono_time();
    let now_ns = (now * 1e9) as u64;
    if observed < candidate.turn.stamp || now_ns.checked_sub(observed)? > 800_000_000 {
        return None;
    }
    let event::MapRenderState(Ok(map)) = event.which().ok()? else {
        return None;
    };
    let matched = map.get_stock_junction();
    let turn = Turn {
        epoch: matched.get_route_start_mono_time(),
        stamp: matched.get_turn_mono_time(),
        side: matched.get_side(),
        city: matched.get_city_turn(),
    };
    let distance = candidate.remaining(
        turn,
        f64::from(matched.get_distance()),
        f64::from(matched.get_stock_distance()),
    )?;
    Some(crate::serv::stock_turn::Junction { turn, distance })
}

pub fn read(state: &State, gps_service: &str) -> Result<Inputs, Error> {
    let car_topic = state.topic("carState")?;
    let car = if car_topic.alive {
        let mut sample = car(topic!(state, "carState", CarState))?;
        sample.can_valid &= car_topic.valid;
        Some(sample)
    } else {
        None
    };
    let selfdrive_topic = state.topic("selfdriveState")?;
    let selfdrive_alive = selfdrive_topic.alive && selfdrive_topic.valid;
    let selfdrive = topic!(state, "selfdriveState", SelfdriveState);
    let model = topic!(state, "modelV2", ModelV2);
    let model_topic = state.topic("modelV2")?;
    let model_usable = car_topic.alive && car_topic.valid && model_topic.alive && model_topic.valid;
    let meta = model.get_meta()?;
    let lane_change_wait = if model_usable
        && meta.get_lane_change_state().ok() == Some(LaneChangeState::PreLaneChange)
    {
        match meta.get_lane_change_direction().ok() {
            Some(LaneChangeDirection::Left) => 1,
            Some(LaneChangeDirection::Right) => 2,
            _ => 0,
        }
    } else {
        0
    };
    let xyz = model.get_position()?;
    let model_path = ModelPath {
        x: xyz.get_x()?.iter().map(f64::from).collect(),
        y: xyz.get_y()?.iter().map(f64::from).collect(),
        z: xyz.get_z()?.iter().map(f64::from).collect(),
        velocity: model
            .get_velocity()?
            .get_x()?
            .iter()
            .map(f64::from)
            .collect(),
        yaw_rate: model
            .get_orientation_rate()?
            .get_z()?
            .iter()
            .map(f64::from)
            .collect(),
    };
    let gps = if gps_service == "gpsLocationExternal" {
        topic!(state, gps_service, GpsLocationExternal)
    } else {
        topic!(state, gps_service, GpsLocation)
    };
    let gps_topic = state.topic(gps_service)?;
    let vehicle = topic!(state, "carState", CarState).get_vehicle_gps()?;
    let gps = GpsInput {
        gps_alive: gps_topic.alive,
        gps_valid: gps_topic.valid,
        gps_received: gps_topic.receive_time,
        gps_speed: f64::from(gps.get_speed()),
        car_valid: car_topic.alive && car_topic.valid,
        vehicle_valid: vehicle.get_valid(),
        vehicle_latitude: vehicle.get_latitude(),
        vehicle_longitude: vehicle.get_longitude(),
        vehicle_stamp: vehicle.get_sample_mono_time() as f64 / 1e9,
        vehicle_heading: vehicle
            .get_heading_valid()
            .then(|| f64::from(vehicle.get_heading_deg())),
        car_updated: car_topic.updated,
        control_updated: state.topic("carControl")?.updated,
        gps_updated: state.topic(gps_service)?.updated,
        has_fix: gps.get_has_fix(),
        bearing_deg: f64::from(gps.get_bearing_deg()),
        latitude: gps.get_latitude(),
        longitude: gps.get_longitude(),
    };
    let navi_topic = state.topic("carrotNavi")?;
    let v2_alive = navi_topic.alive && navi_topic.valid;
    let v2 = if v2_alive && navi_topic.updated {
        Some(navi::read(topic!(state, "carrotNavi", CarrotNavi))?)
    } else {
        None
    };
    let navd_route = if state.topic("navRouteNavd")?.updated {
        Some(
            topic!(state, "navRouteNavd", NavRouteNavd)
                .get_coordinates()?
                .iter()
                .map(|p| Coordinate::new(f64::from(p.get_latitude()), f64::from(p.get_longitude())))
                .collect(),
        )
    } else {
        None
    };
    let instruction = fallback(state)?.map(instruction).transpose()?;
    let plan_topic = state.topic("longitudinalPlan")?;
    let plan = topic!(state, "longitudinalPlan", LongitudinalPlan);
    let device = topic!(state, "deviceState", DeviceState);
    Ok(Inputs {
        car,
        selfdrive_alive,
        distance_traveled: f64::from(selfdrive.get_distance_traveled()),
        selfdrive_active: selfdrive_alive && selfdrive.get_active(),
        model: model_path,
        model_usable,
        model_stamp: model_topic.log_mono_time,
        gps,
        v2,
        v2_alive,
        navd_route,
        instruction,
        x_state: if plan_topic.alive {
            i64::from(plan.get_x_state())
        } else {
            0
        },
        traffic_state: if plan_topic.alive {
            i64::from(plan.get_traffic_state())
        } else {
            0
        },
        network_connected: device.get_network_type()?
            != openpilot_cereal::log_capnp::device_state::NetworkType::None,
        lane_change_wait,
    })
}

#[cfg(test)]
mod stock_tests {
    use super::*;

    fn sample(stamp: u64, fill: impl FnOnce(event::Builder<'_>)) -> Vec<u8> {
        let mut message = capnp::message::Builder::new_default();
        let mut e = message.init_root::<event::Builder>();
        e.set_valid(true);
        e.set_log_mono_time(stamp);
        fill(e);
        capnp::serialize::write_message_to_words(&message)
    }

    #[test]
    fn stock_match_must_be_live_and_for_the_current_turn() {
        const NOW: u64 = 10_000_000_000;
        let mut state = State::new(
            &[
                "carState",
                "carControl",
                "mapRenderState",
                "navInstruction",
                "carrotNavi",
            ],
            Default::default(),
        )
        .unwrap();
        let car = sample(NOW, |e| {
            let mut car = e.init_car_state();
            car.set_can_valid(true);
            car.set_gear_shifter(car_state::GearShifter::Drive);
            car.set_vehicle_navi_map_turn_side(1);
            let mut route = car.init_vehicle_navi_display_route();
            route.set_status(2);
            route.set_start_mono_time(1);
            route.set_turn_mono_time(2);
            route.set_turn_side(1);
            route.set_turn_distance(50.);
            route.set_city_turn(true);
        });
        let control = |active| sample(NOW, |e| e.init_car_control().set_long_active(active));
        let map = |at, turn| {
            sample(at, |e| {
                let mut matched = e.init_map_render_state().init_stock_junction();
                matched.set_route_start_mono_time(1);
                matched.set_turn_mono_time(turn);
                matched.set_side(1);
                matched.set_city_turn(true);
                matched.set_distance(64.);
                matched.set_stock_distance(60.);
            })
        };
        state
            .update(10., &[car, control(true), map(NOW, 2)])
            .unwrap();
        assert_eq!(stock_junction(&state, 10.).unwrap().distance, 54.);
        assert!(stock_junction(&state, 10.26).is_none(), "car input expired");
        for (now, invalid) in [
            (10.01, map(NOW, 3)),
            (10.02, map(NOW - 800_000_001, 2)),
            (10.03, map(NOW + 100_000_000, 2)),
        ] {
            state.update(now, &[invalid]).unwrap();
            assert!(stock_junction(&state, now).is_none());
        }
        state.update(10.04, &[map(NOW, 2), control(false)]).unwrap();
        assert!(stock_junction(&state, 10.04).is_none());
        let speed_only = sample(NOW, |e| e.init_nav_instruction().set_speed_limit(10.));
        state.update(10.05, &[control(true), speed_only]).unwrap();
        assert!(stock_junction(&state, 10.05).is_some());
        let route = sample(NOW, |e| {
            e.init_nav_instruction().set_distance_remaining(500.)
        });
        state.update(10.06, &[route]).unwrap();
        assert!(stock_junction(&state, 10.06).is_none());
    }
}
