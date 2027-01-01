use crate::{config::text, inputs::*, Error};
use openpilot_cereal::{
    car_capnp::car_state::{button_event::Type as ButtonType, GearShifter},
    log_capnp::{self, event},
};
use openpilot_control_policy::lead_entry;
use openpilot_messaging::{
    driving_gear,
    state::{State, Topic},
};

macro_rules! service {
    ($state:expr, $name:literal, $variant:ident) => {
        match $state.topic($name)?.event()?.which()? {
            event::$variant(value) => value?,
            _ => return Err(Error::Contract("unexpected subscribed service")),
        }
    };
}
fn floats(values: capnp::primitive_list::Reader<'_, f32>) -> Vec<f64> {
    values.iter().map(f64::from).collect()
}
fn ordinal<T: Into<u16>>(value: Result<T, capnp::NotInSchema>) -> u16 {
    match value {
        Ok(v) => v.into(),
        Err(capnp::NotInSchema(v)) => v,
    }
}

pub fn decode_model(state: &State, centering: bool) -> Result<Model, Error> {
    let model = service!(state, "modelV2", ModelV2);
    let meta = model.get_meta()?;
    let jetlink = model.get_jetlink()?;
    let phase = meta.get_lane_change_state().ok();
    let route = meta
        .get_assistant_lane_signal_route()
        .ok()
        .and_then(|t| t.to_str().ok());
    // A malformed route must not fall back to the ordinary lamp path.
    let side = phase
        .and(route)
        .and_then(|_| meta.get_lane_change_direction().ok());
    let action = model.get_action()?;
    let desire = meta.get_desire();
    let mut value = Model {
        desired_curvature: f64::from(action.get_desired_curvature()),
        parallax: Parallax {
            mode: action.get_parallax_mode(),
            section: action.get_parallax_section(),
            acceleration: f64::from(action.get_parallax_acceleration()),
            curvature: f64::from(action.get_parallax_curvature()),
            stop: action.get_parallax_should_stop(),
        },
        timestamp_eof: model.get_timestamp_eof(),
        turn: match desire {
            Ok(log_capnp::Desire::TurnLeft) => -1,
            Ok(log_capnp::Desire::TurnRight) => 1,
            _ => 0,
        },
        desire_requested: desire != Ok(log_capnp::Desire::None),
        jetlink_latched: jetlink.get_loss_latched(),
        jetlink: jetlink.get_source() == Ok(log_capnp::jetlink_frame_status::Source::Jetlink),
        // An unknown phase inhibits centering but cannot request a lamp.
        lane_change: phase != Some(log_capnp::LaneChangeState::Off),
        lane_change_starting: phase == Some(log_capnp::LaneChangeState::LaneChangeStarting),
        lane_changing: matches!(
            phase,
            Some(
                log_capnp::LaneChangeState::LaneChangeStarting
                    | log_capnp::LaneChangeState::LaneChangeFinishing
            )
        ),
        lane_left: side == Some(log_capnp::LaneChangeDirection::Left),
        lane_right: side == Some(log_capnp::LaneChangeDirection::Right),
        assistant_id: meta
            .get_assistant_lane_signal_id()
            .ok()
            .and_then(|t| t.to_str().ok())
            .unwrap_or_default()
            .to_owned(),
        assistant_route: route.unwrap_or_default().to_owned(),
        desire: floats(meta.get_desire_state()?),
        orientation_x: floats(model.get_orientation()?.get_x()?),
        orientation_y: floats(model.get_orientation()?.get_y()?),
        acceleration_y: floats(model.get_acceleration()?.get_y()?),
        ..Model::default()
    };
    let noo = model.get_noo_readout()?;
    let ready = noo.get_ready_forecast()?;
    if noo.get_present() && ready.get_present() && !ready.get_parked_test() {
        let velocity = model.get_velocity()?;
        value.ready = Some(ReadyForecast {
            frame: model.get_frame_id(),
            source_frame: ready.get_source_frame(),
            source_eof: ready.get_source_eof(),
            accel: f64::from(ready.get_accel()),
            speed3: f64::from(ready.get_speed3()),
            speed5: f64::from(ready.get_speed5()),
            times: floats(velocity.get_t()?),
            speeds: floats(velocity.get_x()?),
        });
    }
    if centering {
        let lines = model.get_lane_lines()?;
        if lines.len() > 1 {
            let left = lines.get(1);
            value.lane_x = floats(left.get_x()?);
            value.left_y = floats(left.get_y()?);
        }
        if lines.len() > 2 {
            value.right_y = floats(lines.get(2).get_y()?);
        }
        let probs = model.get_lane_line_probs()?;
        if probs.len() > 1 {
            value.left_prob = f64::from(probs.get(1));
        }
        if probs.len() > 2 {
            value.right_prob = f64::from(probs.get(2));
        }
        if lines.len() > 3 && probs.len() > 3 {
            value.outer_y = floats(lines.get(3).get_y()?);
            value.outer_prob = f64::from(probs.get(3));
        }
        let position = model.get_position()?;
        value.path_x = floats(position.get_x()?);
        value.path_y = floats(position.get_y()?);
    }
    Ok(value)
}

// Both the stop-object display and coasting depend on a current plan and
// radar. A stalled control loop or delayed delivery must not extend 200 ms.
fn current_motion(topic: &Topic, frame: i64, now: f64) -> bool {
    let now_ns = (now * 1e9).round() as u64;
    (0..=20).contains(&frame.saturating_sub(topic.receive_frame))
        && topic.fresh(now, 0.2)
        && topic.log_mono_time != 0
        && now_ns
            .checked_sub(topic.log_mono_time)
            .is_some_and(|age| age <= 200_000_000)
}

pub fn decode(state: &State, now: f64) -> Result<Inputs, Error> {
    decode_with_model(state, now, decode_model(state, true)?)
}

pub fn decode_with_model(state: &State, now: f64, model: Model) -> Result<Inputs, Error> {
    let car = service!(state, "carState", CarState);
    let cruise = car.get_cruise_state()?;
    let gear = car.get_gear_shifter();
    let cancel = model.ready.is_some()
        && car
            .get_button_events()?
            .iter()
            .any(|event| event.get_type() == Ok(ButtonType::Cancel));
    let entry = lead_entry::Sample::read(state, car, now).unwrap_or_default();
    let car = CarState {
        speed: f64::from(car.get_v_ego()),
        accel: f64::from(car.get_a_ego()),
        steer_angle: f64::from(car.get_steering_angle_deg()),
        steer_rate: f64::from(car.get_steering_rate_deg()),
        steer_torque: f64::from(car.get_steering_torque()),
        steering_pressed: car.get_steering_pressed(),
        blinker: car.get_left_blinker() || car.get_right_blinker(),
        blindspot: [car.get_left_blindspot(), car.get_right_blindspot()],
        lane_colour: [car.get_left_lane_line(), car.get_right_lane_line()].map(i32::from),
        can_valid: car.get_can_valid(),
        can_timeout: car.get_can_timeout(),
        drive: gear == Ok(GearShifter::Drive),
        parking_brake: car.get_parking_brake(),
        brake_hold: car.get_brake_hold_active(),
        driving_gear: driving_gear(gear),
        lat_enabled: car.get_lat_enabled(),
        fault_temporary: car.get_steer_fault_temporary(),
        fault_permanent: car.get_steer_fault_permanent(),
        standstill: car.get_standstill(),
        paddle_pause: car.get_paddle_pause(),
        brake: car.get_brake_pressed(),
        gas: car.get_gas_pressed(),
        soft_hold: car.get_soft_hold_active() > 0,
        carrot_cruise: i32::from(car.get_carrot_cruise()),
        parallax_auto_state: car.get_parallax_auto_state(),
        cruise_cancel: car.get_cruise_cancel_state(),
        activate_cruise: i32::from(car.get_activate_cruise()),
        cruise_enabled: cruise.get_enabled(),
        cruise_standstill: cruise.get_standstill(),
        cruise: f64::from(car.get_v_cruise()),
        cluster: f64::from(car.get_v_cruise_cluster()),
        cluster_ratio: f64::from(car.get_v_clu_ratio()),
        steer_curvature: f64::from(car.get_steering_curvature()),
    };
    let live = service!(state, "liveParameters", LiveParameters);
    let center_to_front_ratio = f64::from(live.get_center_to_front_ratio());
    let live = LiveParameters {
        stiffness: f64::from(live.get_stiffness_factor()),
        ratio: f64::from(live.get_steer_ratio()),
        offset: f64::from(live.get_angle_offset_deg()),
        roll: f64::from(live.get_roll()),
        valid: live.get_valid(),
        sensor_valid: live.get_sensor_valid(),
        posenet_valid: live.get_posenet_valid(),
    };
    let torque = service!(state, "liveTorqueParameters", LiveTorqueParameters);
    let torque = TorqueParameters {
        use_params: torque.get_use_params(),
        factor: torque.get_lat_accel_factor_filtered(),
        offset: torque.get_lat_accel_offset_filtered(),
        friction: torque.get_friction_coefficient_filtered(),
    };
    let driving = service!(state, "selfdriveState", SelfdriveState);
    let topic = state.topic("selfdriveState")?;
    // Use the service's ordinary ten-period liveness window, including during replay.
    let current = topic.seen
        && topic.valid
        && (0. ..10. / topic.service.frequency).contains(&(now - topic.receive_time));
    let selfdrive = Selfdrive {
        current,
        enabled: current && driving.get_enabled(),
        active: current && driving.get_active(),
        soft_disabling: driving.get_state()
            == Ok(log_capnp::selfdrive_state::OpenpilotState::SoftDisabling),
        personality: ordinal(driving.get_personality()),
        visual_alert: ordinal(driving.get_alert_hud_visual()),
        alert_type: driving
            .get_alert_type()
            .ok()
            .and_then(|text| text.to_str().ok())
            .unwrap_or_default()
            .to_owned(),
    };
    let plan = service!(state, "longitudinalPlan", LongitudinalPlan);
    let longitudinal = LongPlan {
        acceleration: f64::from(plan.get_a_target()),
        speed: f64::from(plan.get_v_target_now()),
        jerk: f64::from(plan.get_j_target_now()),
        stop: plan.get_should_stop(),
        speeds: floats(plan.get_speeds()?),
        has_lead: plan.get_has_lead(),
        x_state: plan.get_x_state(),
        coast_target: f64::from(plan.get_cruise_coasting_target()),
        coast_percent: plan.get_cruise_coasting_percent(),
        cruise_source: plan.get_longitudinal_plan_source()
            == Ok(log_capnp::longitudinal_plan::LongitudinalPlanSource::Cruise),
        fcw: plan.get_fcw(),
        cruise_target: f64::from(plan.get_cruise_target()),
        traffic_state: plan.get_traffic_state(),
        desired_distance: f64::from(plan.get_desired_distance()),
        signal_assist_action: plan.get_signal_assist_action(),
        signal_observation_color: plan.get_signal_observation_color(),
    };
    let lateral = service!(state, "lateralPlan", LateralPlan);
    let lateral = LateralPlan {
        lane_lines: lateral.get_use_lane_lines(),
        solution_valid: lateral.get_mpc_solution_valid(),
        psis: floats(lateral.get_psis()?),
        curvatures: floats(lateral.get_curvatures()?),
        distances: floats(lateral.get_distances()?),
    };
    let radar = service!(state, "radarState", RadarState);
    let errors = radar.get_radar_errors()?;
    let radar_healthy = !errors.get_can_error()
        && !errors.get_radar_fault()
        && !errors.get_wrong_config()
        && !errors.get_radar_unavailable_temporary();
    let lead = radar.get_lead_one()?;
    let beside =
        |cars: capnp::struct_list::Reader<'_, log_capnp::radar_state::lead_data::Owned>| {
            cars.iter()
                .any(|car| car.get_d_rel() < 10. && car.get_y_rel().abs() < 4.6)
        };
    let radar = Radar {
        beside: [
            beside(radar.get_leads_left()?),
            beside(radar.get_leads_right()?),
        ],
        lead: Lead {
            status: lead.get_status(),
            distance: f64::from(lead.get_d_rel()),
            relative_speed: f64::from(lead.get_v_rel()),
            radar: lead.get_radar(),
            path: f64::from(lead.get_d_path()),
            left: f64::from(lead.get_y_rel()),
        },
        lead_two: radar.get_lead_two()?.get_status(),
        cut_in: radar.get_lead_cut_in_risk()?.get_status(),
    };
    let output = service!(state, "carOutput", CarOutput).get_actuators_output()?;
    let carrot = if state.topic("carrotMan")?.fresh(now, 1.) {
        let carrot = service!(state, "carrotMan", CarrotMan);
        Carrot {
            desired: f64::from(carrot.get_desired_speed()),
            turn_speed: f64::from(carrot.get_v_turn_speed()),
            active: carrot.get_active_carrot(),
            turn_distance: f64::from(carrot.get_x_dist_to_turn()),
            speed_type: carrot.get_x_spd_type(),
            speed_limit: f64::from(carrot.get_x_spd_limit()),
            turn_type: text(carrot.get_atc_type()?)?,
            road_limit: f64::from(carrot.get_n_road_limit_speed()),
            turn_info: carrot.get_x_turn_info(),
            sdi: text(carrot.get_sz_sdi_descr()?)?,
            desired_source: text(carrot.get_desired_source()?)?,
        }
    } else {
        Carrot::default()
    };
    let carrot_fresh = carrot.desired > 0. && carrot.desired <= 250.;
    let plan_topic = state.topic("longitudinalPlan")?;
    let radar_topic = state.topic("radarState")?;
    let model_topic = state.topic("modelV2")?;
    let assistance = state.topic("driverAssistance")?;
    let startup = crate::readiness::decode(state)?;
    let current = |topic: &Topic| {
        topic.valid
            && topic.alive
            && (0. ..0.15).contains(&(now - topic.log_mono_time as f64 * 1e-9))
    };
    let parallax_services = current(state.topic("modelV2")?)
        && current(plan_topic)
        && current(state.topic("carState")?);
    let mut input = Inputs {
        startup,
        car,
        live,
        torque,
        selfdrive,
        model,
        longitudinal,
        lateral,
        radar,
        carrot,
        output_torque: f64::from(output.get_torque()),
        output_angle: f64::from(output.get_steering_angle_deg()),
        output_curvature: f64::from(output.get_curvature()),
        delay: f64::from(service!(state, "liveDelay", LiveDelay).get_lateral_delay()),
        override_long: service!(state, "onroadEvents", OnroadEvents)
            .iter()
            .any(|event| event.get_override_longitudinal()),
        vehicle_fault: service!(state, "onroadEvents", OnroadEvents)
            .iter()
            .any(|event| {
                matches!(
                    event.get_name(),
                    Ok(log_capnp::onroad_event::EventName::PandaCanFault
                        | log_capnp::onroad_event::EventName::StockSccFault)
                )
            }),
        monitoring_disabled: service!(state, "driverMonitoringState", DriverMonitoringState)
            .get_dm2_disabled(),
        distracted: service!(state, "driverMonitoringState", DriverMonitoringState)
            .get_alert_level()
            == Ok(log_capnp::driver_monitoring_state::AlertLevel::Three),
        assistance_valid: assistance.seen && assistance.valid && assistance.alive,
        torque_checks: state.all_checks(&["liveTorqueParameters"])?,
        model_checks: startup.services.model.checks,
        model_age: if model_topic.seen {
            (state.frame() - model_topic.receive_frame) as f64 * 0.01
        } else {
            0.
        },
        carrot_fresh,
        // Only export a current, enabled DM warning (including AlwaysOnDM).
        driver_monitoring_alert: {
            let dm = service!(state, "driverMonitoringState", DriverMonitoringState);
            if !state.all_checks(&["driverMonitoringState"])? || dm.get_dm2_disabled() {
                0
            } else {
                match dm.get_alert_level() {
                    Ok(log_capnp::driver_monitoring_state::AlertLevel::One) => 1,
                    Ok(log_capnp::driver_monitoring_state::AlertLevel::Two) => 2,
                    Ok(log_capnp::driver_monitoring_state::AlertLevel::Three) => 3,
                    _ => 0,
                }
            }
        },
        center_to_front_ratio,
        stop_object_inputs: radar_healthy
            && current_motion(plan_topic, state.frame(), now)
            && current_motion(radar_topic, state.frame(), now)
            && state.all_checks(&["longitudinalPlan", "radarState"])?,
        entry,
        car_current: lead_entry::current(state.topic("carState")?, now),
        frame: state.frame(),
        now,
        parallax_services,
        parallax_radar: current(radar_topic),
        ready_follow_clear: !cancel && !lead.get_fcw() && lead.get_cut_out_confidence() == 0.,
        plan_age: (state.frame() - plan_topic.receive_frame) as f64 * 0.01,
        long_time: plan_topic.log_mono_time,
        model_time: model_topic.log_mono_time,
        ..Inputs::default()
    };
    if input.assistance_valid {
        let assistance = service!(state, "driverAssistance", DriverAssistance);
        input.left_depart = assistance.get_left_lane_departure();
        input.right_depart = assistance.get_right_lane_departure();
    }
    if state.topic("liveCalibration")?.updated {
        let values = service!(state, "liveCalibration", LiveCalibration).get_rpy_calib()?;
        if values.len() != 3 {
            return Err(Error::Contract("calibration dimensions"));
        }
        input.calibration = Some([values.get(0), values.get(1), values.get(2)].map(f64::from));
    }
    if state.topic("livePose")?.updated {
        let pose = service!(state, "livePose", LivePose);
        let orientation = pose.get_orientation_n_e_d()?;
        let angular = pose.get_angular_velocity_device()?;
        input.pose = Some(Pose {
            orientation: [
                orientation.get_x(),
                orientation.get_y(),
                orientation.get_z(),
            ]
            .map(f64::from),
            angular: [angular.get_x(), angular.get_y(), angular.get_z()].map(f64::from),
        });
    }
    Ok(input)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_ready_forecast_is_read_from_a_noo_frame_only() {
        for (noo, present, parked, expected) in [
            (true, true, false, true),
            (false, true, false, false),
            (true, false, false, false),
            (true, true, true, false),
        ] {
            let mut state = State::new(&crate::SERVICES, Default::default()).unwrap();
            let mut message = capnp::message::Builder::new_default();
            let mut event = message.init_root::<event::Builder>();
            event.set_valid(true);
            let mut model = event.init_model_v2();
            model.set_frame_id(42);
            let mut readout = model.reborrow().init_noo_readout();
            readout.set_present(noo);
            let mut ready = readout.init_ready_forecast();
            ready.set_present(present);
            ready.set_parked_test(parked);
            ready.set_source_frame(41);
            ready.set_source_eof(500_000_000);
            ready.set_accel(-1.5);
            ready.set_speed3(13.);
            ready.set_speed5(11.);
            let mut velocity = model.init_velocity();
            velocity.set_x(&[15., 13., 11.]).unwrap();
            velocity.set_t(&[0., 3., 5.]).unwrap();
            let bytes = capnp::serialize::write_message_to_words(&message);
            state.update(1., &[bytes]).unwrap();
            let ready = decode_model(&state, false).unwrap().ready;
            assert_eq!(ready.is_some(), expected);
            if let Some(ready) = ready {
                assert_eq!((ready.frame, ready.source_frame), (42, 41));
                assert_eq!(ready.source_eof, 500_000_000);
                assert_eq!((ready.accel, ready.speed3, ready.speed5), (-1.5, 13., 11.));
                assert_eq!(ready.speeds, [15., 13., 11.]);
                assert_eq!(ready.times, [0., 3., 5.]);
            }
        }
    }

    #[test]
    fn expired_lane_departure_is_not_replayed_on_the_hud() {
        let mut state = State::new(&crate::SERVICES, Default::default()).unwrap();
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_valid(true);
        event.init_driver_assistance().set_left_lane_departure(true);
        let bytes = capnp::serialize::write_message_to_words(&message);
        state.update(1., &[bytes]).unwrap();
        assert!(decode(&state, 1.).unwrap().left_depart);
        state.update(3., &[]).unwrap();
        let expired = decode(&state, 3.).unwrap();
        assert!(!expired.assistance_valid && !expired.left_depart);
    }

    #[test]
    fn a_queued_or_future_plan_is_not_made_current_by_delivery() {
        let mut state = State::new(&crate::SERVICES, Default::default()).unwrap();
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_valid(true);
        event.set_log_mono_time(1_000_000_000);
        let _ = event.init_longitudinal_plan();
        let bytes = capnp::serialize::write_message_to_words(&message);
        state.update(1.05, &[bytes]).unwrap();
        let plan = state.topic("longitudinalPlan").unwrap();
        let frame = state.frame();
        assert!(current_motion(plan, frame + 20, 1.2));
        assert!(!current_motion(plan, frame + 21, 1.2));
        assert!(!current_motion(plan, frame, 1.200_001));
        assert!(!current_motion(plan, frame, 1.04));
        message
            .get_root::<event::Builder>()
            .unwrap()
            .set_log_mono_time(2_000_000_000);
        let bytes = capnp::serialize::write_message_to_words(&message);
        state.update(1.3, &[bytes]).unwrap();
        let future = state.topic("longitudinalPlan").unwrap();
        assert!(!current_motion(future, state.frame(), 1.3));
    }

    #[test]
    fn navigation_expires_for_steering_and_display_even_while_the_topic_is_alive() {
        let mut state = State::new(&crate::SERVICES, Default::default()).unwrap();
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_valid(true);
        let mut carrot = event.init_carrot_man();
        carrot.set_desired_speed(75);
        carrot.set_v_turn_speed(-50);
        carrot.set_atc_type("turn left");
        carrot.set_active_carrot(3);
        let bytes = capnp::serialize::write_message_to_words(&message);
        state.update(10., std::slice::from_ref(&bytes)).unwrap();

        let fresh = decode(&state, 11.).unwrap();
        assert!(fresh.carrot_fresh);
        assert_eq!(fresh.carrot.turn_speed, -50.);
        assert_eq!(fresh.carrot.turn_type, "turn left");
        state.update(11.01, &[]).unwrap();
        assert!(state.topic("carrotMan").unwrap().alive);
        let expired = decode(&state, 11.01).unwrap();
        assert!(!expired.carrot_fresh);
        assert_eq!(expired.carrot.turn_speed, 0.);
        assert!(expired.carrot.turn_type.is_empty());
        assert_eq!(expired.carrot.active, 0);
        state.update(12., &[bytes]).unwrap();
        assert!(!decode(&state, 11.99).unwrap().carrot_fresh);
        assert!(decode(&state, 12.).unwrap().carrot_fresh);
    }

    #[test]
    fn engagement_expires_between_publications_and_returns_with_a_valid_state() {
        let mut state = State::new(&crate::SERVICES, Default::default()).unwrap();
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_valid(true);
        let mut driving = event.init_selfdrive_state();
        driving.set_active(true);
        driving.set_enabled(true);
        let bytes = capnp::serialize::write_message_to_words(&message);
        state.update(1., std::slice::from_ref(&bytes)).unwrap();
        assert!(decode(&state, 1.02).unwrap().selfdrive.enabled);
        let expired = decode(&state, 1.11).unwrap().selfdrive;
        assert!(!expired.current && !expired.active && !expired.enabled);
        state.update(1.12, &[bytes]).unwrap();
        assert!(decode(&state, 1.13).unwrap().selfdrive.active);
        message
            .get_root::<event::Builder>()
            .unwrap()
            .set_valid(false);
        state
            .update(1.14, &[capnp::serialize::write_message_to_words(&message)])
            .unwrap();
        assert!(!decode(&state, 1.14).unwrap().selfdrive.enabled);
    }

    #[test]
    fn the_age_of_the_model_counts_from_its_last_message() {
        let mut state = State::new(&crate::SERVICES, Default::default()).unwrap();
        for i in 0..50 {
            state.update(f64::from(i) * 0.01, &[]).unwrap();
        }
        assert_eq!(decode(&state, 0.5).unwrap().model_age, 0.);
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_valid(true);
        let _ = event.init_model_v2();
        let bytes = capnp::serialize::write_message_to_words(&message);
        state.update(0.5, &[bytes]).unwrap();
        assert_eq!(decode(&state, 0.5).unwrap().model_age, 0.);
        for i in 1..=150 {
            state.update(0.5 + f64::from(i) * 0.01, &[]).unwrap();
        }
        assert_eq!(decode(&state, 2.).unwrap().model_age, 1.5);
    }

    #[test]
    fn the_paddle_pause_of_car_state_reaches_the_controls() {
        let mut state = State::new(&crate::SERVICES, Default::default()).unwrap();
        assert!(!decode(&state, 1.).unwrap().car.paddle_pause);
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_valid(true);
        event.init_car_state().set_paddle_pause(true);
        let bytes = capnp::serialize::write_message_to_words(&message);
        state.update(1., &[bytes]).unwrap();
        assert!(decode(&state, 1.).unwrap().car.paddle_pause);
    }

    #[test]
    fn the_carrot_cruise_candidate_and_its_permissions_are_decoded() {
        let mut state = State::new(&crate::SERVICES, Default::default()).unwrap();
        let packet = |time: u64, fill: &dyn Fn(event::Builder)| {
            let mut message = capnp::message::Builder::new_default();
            let mut event = message.init_root::<event::Builder>();
            event.set_valid(true);
            event.set_log_mono_time(time);
            fill(event);
            capnp::serialize::write_message_to_words(&message)
        };
        let car = packet(1_000_000_000, &|event| {
            let mut car = event.init_car_state();
            car.set_parallax_auto_state(3);
            car.set_cruise_cancel_state(true);
            car.set_activate_cruise(-2);
            car.set_carrot_cruise(1);
        });
        let model = packet(1_000_000_000, &|event| {
            let mut model = event.init_model_v2();
            model.set_timestamp_eof(990_000_000);
            {
                let mut meta = model.reborrow().init_meta();
                meta.set_desire(log_capnp::Desire::TurnLeft);
                meta.set_lane_change_state(log_capnp::LaneChangeState::LaneChangeFinishing);
            }
            let mut action = model.init_action();
            action.set_parallax_mode(3);
            action.set_parallax_section(4);
            action.set_parallax_acceleration(-1.5);
            action.set_parallax_curvature(0.25);
            action.set_parallax_should_stop(true);
        });
        let plan = packet(1_000_000_000, &|event| {
            let mut plan = event.init_longitudinal_plan();
            plan.set_signal_assist_action(1);
            plan.set_signal_observation_color(3);
        });
        assert!(!decode(&state, 1.).unwrap().parallax_services);
        state.update(1., &[car, model, plan]).unwrap();
        let input = decode(&state, 1.1).unwrap();
        assert!(input.parallax_services);
        assert_eq!(input.now, 1.1);
        let candidate = Parallax {
            mode: 3,
            section: 4,
            acceleration: -1.5,
            curvature: 0.25,
            stop: true,
        };
        assert_eq!(input.model.parallax, candidate);
        assert_eq!(input.model.timestamp_eof, 990_000_000);
        assert_eq!(input.model.turn, -1);
        assert!(input.model.desire_requested);
        assert!(input.model.lane_changing && !input.model.lane_change_starting);
        assert_eq!(input.car.parallax_auto_state, 3);
        assert_eq!(input.car.activate_cruise, -2);
        assert_eq!(input.car.carrot_cruise, 1);
        assert!(input.car.cruise_cancel);
        assert_eq!(input.longitudinal.signal_assist_action, 1);
        assert_eq!(input.longitudinal.signal_observation_color, 3);
        assert!(!decode(&state, 1.16).unwrap().parallax_services);
        assert!(!decode(&state, 0.99).unwrap().parallax_services);
        let invalid = packet(1_100_000_000, &|mut event| {
            event.set_valid(false);
            let _ = event.init_longitudinal_plan();
        });
        state.update(1.1, &[invalid]).unwrap();
        assert!(!decode(&state, 1.1).unwrap().parallax_services);
    }

    #[test]
    fn both_vehicle_controller_faults_block_the_controls() {
        // carrot test_vehicle_faults.py: inhibit_faulted_controls stops on
        // pandaCanFault and stockSccFault, not on an unrelated event.
        use openpilot_cereal::log_capnp::onroad_event::EventName;
        for (name, fault) in [
            (EventName::PandaCanFault, true),
            (EventName::StockSccFault, true),
            (EventName::GasPressedOverride, false),
        ] {
            let mut state = State::new(&crate::SERVICES, Default::default()).unwrap();
            let mut message = capnp::message::Builder::new_default();
            let mut event = message.init_root::<event::Builder>();
            event.set_valid(true);
            event.init_onroad_events(1).get(0).set_name(name);
            let bytes = capnp::serialize::write_message_to_words(&message);
            state.update(1., &[bytes]).unwrap();
            assert_eq!(decode(&state, 1.).unwrap().vehicle_fault, fault, "{name:?}");
        }
    }
}
