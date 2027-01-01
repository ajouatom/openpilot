use crate::Error;
use openpilot_cereal::{
    car_capnp::car_state,
    custom_capnp::carrot_man,
    log_capnp::{self, model_data_v2, radar_state},
};
use openpilot_desire::{
    atc::{Atc, ExitPoint},
    helper::DesireHelper,
    types::{Car, Indicator, Input, Lead, Model, Navigation, State},
};

fn floats(values: capnp::primitive_list::Reader<'_, f32>) -> Vec<f64> {
    values.iter().map(f64::from).collect()
}

fn lead(value: radar_state::lead_data::Reader<'_>) -> Lead {
    Lead {
        status: value.get_status(),
        d_rel: value.get_d_rel().into(),
        v_rel: Some(value.get_v_rel().into()),
        v_lead: Some(value.get_v_lead().into()),
        radar_track_id: value.get_radar_track_id().into(),
        d_path: value.get_d_path().into(),
    }
}

pub fn desire_input(
    car: car_state::Reader<'_>,
    model: model_data_v2::Reader<'_>,
    navigation: carrot_man::Reader<'_>,
    radar: radar_state::Reader<'_>,
    lateral_active: bool,
    indicator: Indicator,
) -> Result<Input, Error> {
    let lanes = model.get_lane_lines()?;
    let edges = model.get_road_edges()?;
    let probs = model.get_lane_line_probs()?;
    let meta = model.get_meta()?;
    let desires = meta.get_desire_state()?;
    if lanes.len() != 4 || edges.len() != 2 || probs.len() != 4 || desires.len() != 8 {
        return Err(Error::Contract("invalid model geometry for desire"));
    }
    let mut lane_line_x = std::array::from_fn(|_| Vec::new());
    let mut lane_lines = std::array::from_fn(|_| Vec::new());
    for (i, lane) in lanes.iter().enumerate() {
        lane_line_x[i] = floats(lane.get_x()?);
        lane_lines[i] = floats(lane.get_y()?);
    }
    let road_edges = [floats(edges.get(0).get_y()?), floats(edges.get(1).get_y()?)];
    let position = model.get_position()?;
    let radar_errors = radar.get_radar_errors()?;
    Ok(Input {
        car: Car {
            // A cached CAN bit cannot authorize a maneuver on a stale control/model frame.
            can_valid: indicator.valid && car.get_can_valid() && !car.get_can_timeout(),
            left_blinker: car.get_left_blinker(),
            right_blinker: car.get_right_blinker(),
            v_ego: car.get_v_ego().into(),
            a_ego: car.get_a_ego().into(),
            trailer_connected: car.get_trailer_connected(),
            steering_torque: car.get_steering_torque().into(),
            steering_pressed: car.get_steering_pressed(),
            steering_angle_deg: car.get_steering_angle_deg().into(),
            left_lane_line: car.get_left_lane_line().into(),
            right_lane_line: car.get_right_lane_line().into(),
            left_blindspot: car.get_left_blindspot(),
            right_blindspot: car.get_right_blindspot(),
            long_dist: [
                car.get_left_long_dist().into(),
                car.get_right_long_dist().into(),
            ],
            rear_long_dist: [
                car.get_left_rear_long_dist().into(),
                car.get_right_rear_long_dist().into(),
            ],
            blindspot_vision: [
                car.get_left_blindspot_onnx(),
                car.get_right_blindspot_onnx(),
            ],
            blinker_lever: car.get_blinker_lever(),
            blinker_lamp: car.get_blinker_lamp(),
            stalk_counts: [
                car.get_left_blinker_stalk_count(),
                car.get_right_blinker_stalk_count(),
            ],
            drive: car.get_gear_shifter() == Ok(car_state::GearShifter::Drive),
            driving_gear: openpilot_messaging::driving_gear(car.get_gear_shifter()),
            steer_fault_temporary: car.get_steer_fault_temporary(),
            steer_fault_permanent: car.get_steer_fault_permanent(),
            lane_line_info_mono_time: car.get_lane_line_info_mono_time(),
            cruise_cancel_state: car.get_cruise_cancel_state(),
            cancel_button_count: car.get_cancel_button_count(),
            auto_blinker_paused: car.get_auto_blinker_paused(),
            lane_change_banned: car.get_navi_tunnel() || car.get_navi_roundabout(),
            turn_signal_driver_valid: car.get_turn_signal_driver_valid(),
            turn_signal_driver_direction: car.get_turn_signal_driver_direction(),
            auto_turn_signal_ready_request_id: car.get_auto_turn_signal_ready_request_id(),
            vehicle_sensors_invalid: car.get_vehicle_sensors_invalid(),
            standstill: car.get_standstill(),
            wheel_lane_event: car.get_tesla_wheel_lane_event(),
        },
        model: Model {
            lane_lines,
            road_edges,
            lane_line_probs: std::array::from_fn(|i| f64::from(probs.get(i as u32))),
            desire_state: std::array::from_fn(|i| f64::from(desires.get(i as u32))),
            orientation_rate_z: floats(model.get_orientation_rate()?.get_z()?),
            lane_line_x,
            position_t: floats(position.get_t()?),
            position_x: floats(position.get_x()?),
            position_y: floats(position.get_y()?),
            frame_id: model.get_frame_id(),
            road_edge_stds: {
                let stds = model.get_road_edge_stds()?;
                std::array::from_fn(|i| {
                    if (i as u32) < stds.len() {
                        f64::from(stds.get(i as u32))
                    } else {
                        f64::NAN
                    }
                })
            },
            desire_prediction: floats(meta.get_desire_prediction()?),
        },
        navigation: Navigation {
            atc_type: navigation.get_atc_type()?.to_str()?.to_owned(),
            command_index: navigation.get_carrot_cmd_index().into(),
            command: navigation.get_carrot_cmd()?.to_str()?.to_owned(),
            argument: navigation.get_carrot_arg()?.to_str()?.to_owned(),
            x_turn_info: navigation.get_x_turn_info(),
            x_dist_to_turn: f64::from(navigation.get_x_dist_to_turn()),
            // Filled by the caller from the NOO aux head.
            noo_line_block: [false; 2],
        },
        leads: [lead(radar.get_lead_left()?), lead(radar.get_lead_right()?)],
        objects: [
            radar.get_leads_left()?.iter().map(lead).collect(),
            radar.get_leads_right()?.iter().map(lead).collect(),
        ],
        lateral_active,
        lane_change_prob: f64::from(desires.get(3)) + f64::from(desires.get(4)),
        indicator,
        atc: Atc {
            radar_error: radar_errors.get_can_error()
                || radar_errors.get_radar_fault()
                || radar_errors.get_wrong_config()
                || radar_errors.get_radar_unavailable_temporary(),
            blindspot_oem: [car.get_left_blindspot_oem(), car.get_right_blindspot_oem()],
            rear_inputs_available: car.get_tbt_rear_inputs_available(),
            right_rear_blocked: car.get_tbt_right_rear_blocked(),
            controlled_access_road: car.get_vehicle_navi_controlled_access_road()
                || car.get_navi_motorway()
                || car.get_vehicle_navi_curve_road_allowed(),
            motorway_or_ramp: car.get_vehicle_navi_curve_road_allowed(),
            junction_type: car.get_vehicle_navi_junction_type(),
            junction_side: car.get_vehicle_navi_junction_side(),
            junction_distance: car.get_vehicle_navi_junction_distance().into(),
            current_lane: car.get_vehicle_navi_current_lane(),
            lane_count: car.get_vehicle_navi_lane_count(),
            exit_points: car
                .get_vehicle_navi_exit_points()?
                .iter()
                .map(|p| ExitPoint {
                    source: p.get_source(),
                    side: p.get_side(),
                    distance: p.get_distance().into(),
                    length: p.get_length().into(),
                })
                .collect(),
        },
        turn_navigation: None,
    })
}

pub fn apply_desire(
    mut model: model_data_v2::Builder<'_>,
    helper: &DesireHelper,
    // A stopped radarState leaves the last cars standing.
    radar_fresh: bool,
) -> Result<(), Error> {
    let mut meta = model.reborrow().get_meta()?;
    meta.set_corner_blocked_left(radar_fresh && helper.left.corner_blocked);
    meta.set_corner_blocked_right(radar_fresh && helper.right.corner_blocked);
    meta.set_lane_change_state(match helper.lane_change_state {
        State::Off => log_capnp::LaneChangeState::Off,
        State::PreLaneChange => log_capnp::LaneChangeState::PreLaneChange,
        State::Starting => log_capnp::LaneChangeState::LaneChangeStarting,
        State::Finishing => log_capnp::LaneChangeState::LaneChangeFinishing,
    });
    meta.set_lane_change_direction(log_capnp::LaneChangeDirection::try_from(u16::from(
        helper.lane_change_direction,
    ))?);
    meta.set_desire_log(&helper.desire_log);
    meta.set_lane_change_blinker_hold(log_capnp::LaneChangeDirection::try_from(u16::from(
        helper.blinker_hold_direction,
    ))?);
    meta.set_lever_turn(helper.lever_turn);
    meta.set_lane_change_double(helper.lane_change_double);
    meta.set_lane_width_left(helper.left.lane_width as f32);
    meta.set_lane_width_right(helper.right.lane_width as f32);
    meta.set_distance_to_road_edge_left(helper.left.dist_to_edge as f32);
    meta.set_distance_to_road_edge_right(helper.right.dist_to_edge as f32);
    meta.set_desire(log_capnp::Desire::try_from(u16::from(helper.desire))?);
    meta.set_lane_change_prob(helper.lane_change_ll_prob as f32);
    meta.set_model_turn_speed(200.0);
    meta.set_lane_change_available_left(helper.lane_change_available_left);
    meta.set_lane_change_available_right(helper.lane_change_available_right);
    let direction = |value: u8| log_capnp::LaneChangeDirection::try_from(u16::from(value));
    let nanos = |seconds: f64| (seconds * 1e9) as u64;
    meta.set_auto_turn_signal(direction(helper.auto_turn_signal)?);
    meta.set_auto_turn_signal_lane_change(helper.auto_turn_signal_lane_change);
    meta.set_atc_lane_change(helper.atc_lane_change);
    meta.set_auto_turn_signal_direction(direction(helper.tesla.signal_direction)?);
    meta.set_auto_turn_signal_request_id(helper.tesla.signal_request_id);
    meta.set_assistant_lane_signal_id(helper.assistant.signal_id());
    meta.set_assistant_lane_signal_route(helper.assistant.signal_route());
    let boundary = &helper.boundary_indicator;
    meta.set_manual_lane_indicator(direction(boundary.request_direction)?);
    meta.set_manual_lane_indicator_mono_time(nanos(boundary.request_time));
    let observation = helper.model_indicator.active.as_ref();
    meta.set_observed_indicator(direction(observation.map_or(0, |a| a.direction()))?);
    meta.set_observed_indicator_mono_time(nanos(helper.model_indicator.request_time));
    meta.set_observed_indicator_source(helper.model_indicator.reason);
    meta.set_indicator_isolation_mask(boundary.blocked);
    meta.set_indicator_journal_mono_time(nanos(helper.indicator_journal_time));
    let (prepare, source) = helper.indicator_preparation();
    meta.set_indicator_prepare_direction(direction(prepare)?);
    meta.set_indicator_prepare_source(source);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use capnp::message::Builder;

    #[test]
    fn a_lead_keeps_its_distance_from_our_path() {
        let mut message = Builder::new_default();
        message
            .init_root::<radar_state::lead_data::Builder<'_>>()
            .set_d_path(2.5);
        assert_eq!(lead(message.get_root_as_reader().unwrap()).d_path, 2.5);
    }

    /// joongyu01/carrot-wip-dev modeld.py: `meta.laneChangeDouble`, read by
    /// card's cluster_lane_change.rs.
    #[test]
    fn the_double_lane_change_reaches_model_v2() {
        for double in [false, true] {
            let mut helper = DesireHelper::default();
            helper.lane_change_double = double;
            let mut message = Builder::new_default();
            apply_desire(message.init_root(), &helper, true).unwrap();
            let model = message
                .get_root_as_reader::<model_data_v2::Reader<'_>>()
                .unwrap();
            assert_eq!(model.get_meta().unwrap().get_lane_change_double(), double);
        }
    }

    /// `desire_input` of this carState, the other messages empty.
    fn input_of(car: &Builder<capnp::message::HeapAllocator>) -> Input {
        let mut model = Builder::new_default();
        let mut md = model.init_root::<model_data_v2::Builder<'_>>();
        md.reborrow().init_lane_lines(4);
        md.reborrow().init_road_edges(2);
        md.reborrow().init_lane_line_probs(4);
        md.init_meta().init_desire_state(8);
        let mut navigation = Builder::new_default();
        navigation.init_root::<carrot_man::Builder<'_>>();
        let mut radar = Builder::new_default();
        radar.init_root::<radar_state::Builder<'_>>();
        desire_input(
            car.get_root_as_reader().unwrap(),
            model.get_root_as_reader().unwrap(),
            navigation.get_root_as_reader().unwrap(),
            radar.get_root_as_reader().unwrap(),
            true,
            Indicator::default(),
        )
        .unwrap()
    }

    /// The route's road class alone may be an ordinary two-way road: only the
    /// stock link class opens a yellow line.
    #[test]
    fn a_motorway_or_ramp_needs_the_stock_link_class() {
        for (route_class, link_class) in [(true, false), (false, true)] {
            let mut car = Builder::new_default();
            let mut cs = car.init_root::<car_state::Builder<'_>>();
            cs.set_vehicle_navi_controlled_access_road(route_class);
            cs.set_vehicle_navi_curve_road_allowed(link_class);
            let atc = input_of(&car).atc;
            assert!(atc.controlled_access_road);
            assert_eq!(atc.motorway_or_ramp, link_class);
        }
    }

    /// joongyu01/carrot-wip-dev desire_helper.py `_process_sides`: each
    /// side's front-corner and rear-corner distance and its vision BSD.
    #[test]
    fn the_rear_release_inputs_come_from_car_state() {
        let mut car = Builder::new_default();
        let mut cs = car.init_root::<car_state::Builder<'_>>();
        cs.set_left_long_dist(1.);
        cs.set_right_long_dist(2.);
        cs.set_left_rear_long_dist(3.);
        cs.set_right_rear_long_dist(4.);
        cs.set_right_blindspot_onnx(true);
        let input = input_of(&car);
        assert_eq!(input.car.long_dist, [1., 2.]);
        assert_eq!(input.car.rear_long_dist, [3., 4.]);
        assert_eq!(input.car.blindspot_vision, [false, true]);
    }

    #[test]
    fn desire_keeps_lane_axes_and_road_edges_in_model_order() -> Result<(), Error> {
        let mut message = Builder::new_default();
        let mut model = message.init_root::<model_data_v2::Builder>();
        let mut lanes = model.reborrow().init_lane_lines(4);
        for i in 0..4 {
            let mut lane = lanes.reborrow().get(i);
            lane.set_x(&[10. + i as f32][..])?;
            lane.set_y(&[i as f32 - 2.][..])?;
        }
        let mut edges = model.reborrow().init_road_edges(2);
        edges.reborrow().get(0).set_y(&[-6_f32][..])?;
        edges.get(1).set_y(&[7_f32][..])?;
        model.reborrow().init_lane_line_probs(4);
        model.init_meta().init_desire_state(8);

        let mut car = Builder::new_default();
        let mut nav = Builder::new_default();
        let mut radar = Builder::new_default();
        car.init_root::<car_state::Builder>()
            .set_gear_shifter(car_state::GearShifter::Sport);
        nav.init_root::<carrot_man::Builder>();
        radar.init_root::<radar_state::Builder>();
        let input = desire_input(
            car.get_root_as_reader()?,
            message.get_root_as_reader()?,
            nav.get_root_as_reader()?,
            radar.get_root_as_reader()?,
            false,
            Indicator::default(),
        )?;
        assert_eq!(input.model.lane_line_x.map(|x| x[0]), [10., 11., 12., 13.]);
        assert_eq!(input.model.lane_lines.map(|y| y[0]), [-2., -1., 0., 1.]);
        assert_eq!(input.model.road_edges.map(|y| y[0]), [-6., 7.]);
        assert_eq!((input.car.drive, input.car.driving_gear), (false, true));
        Ok(())
    }
}
