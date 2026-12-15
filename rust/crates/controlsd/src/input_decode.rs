use crate::{config::text, inputs::*, Error};
use openpilot_cereal::{
    car_capnp::car_state::GearShifter,
    log_capnp::{self, event},
};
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
    let jetlink_phase = jetlink.get_phase().ok().map(|phase| phase.as_bytes());
    let route = meta
        .get_assistant_lane_signal_route()
        .ok()
        .and_then(|t| t.to_str().ok());
    // A malformed route must not fall back to the ordinary lamp path.
    let side = phase
        .and(route)
        .and_then(|_| meta.get_lane_change_direction().ok());
    let mut value = Model {
        desired_curvature: f64::from(model.get_action()?.get_desired_curvature()),
        jetlink_latched: jetlink.get_loss_latched(),
        jetlink_lost: jetlink_phase == Some(b"LOST"),
        jetlink_validated: jetlink_phase == Some(b"ACTIVE") && jetlink.get_validated(),
        native_standby: jetlink.get_native_standby(),
        standby_guard: jetlink.get_standby_guard(),
        handoff_mono_time: jetlink.get_handoff_mono_time(),
        preparing_with_peer: jetlink_phase == Some(b"PREPARING") && jetlink.get_validated(),
        standby_frame_matches: jetlink.get_frame_id() == model.get_frame_id(),
        source: jetlink.get_source().ok(),
        // An unknown phase inhibits centering but cannot request a lamp.
        lane_change: phase != Some(log_capnp::LaneChangeState::Off),
        lane_change_starting: phase == Some(log_capnp::LaneChangeState::LaneChangeStarting),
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
    (0..=20).contains(&frame.saturating_sub(topic.receive_frame))
        && published_within(topic, now, 0.2)
}

fn published_within(topic: &Topic, now: f64, max_age: f64) -> bool {
    let now_ns = (now * 1e9).round() as u64;
    topic.fresh(now, max_age)
        && topic.log_mono_time != 0
        && now_ns
            .checked_sub(topic.log_mono_time)
            .is_some_and(|age| age <= (max_age * 1e9).round() as u64)
}

pub fn decode(state: &State, now: f64) -> Result<Inputs, Error> {
    decode_with_model(state, now, decode_model(state, true)?)
}

pub fn decode_with_model(state: &State, now: f64, model: Model) -> Result<Inputs, Error> {
    let car = service!(state, "carState", CarState);
    let cruise = car.get_cruise_state()?;
    let gear = car.get_gear_shifter();
    let regen_braking = car.get_regen_braking();
    let car = CarState {
        speed: f64::from(car.get_v_ego()),
        accel: f64::from(car.get_a_ego()),
        steer_angle: f64::from(car.get_steering_angle_deg()),
        steer_rate: f64::from(car.get_steering_rate_deg()),
        steer_torque: f64::from(car.get_steering_torque()),
        steering_pressed: car.get_steering_pressed(),
        blinker: car.get_left_blinker() || car.get_right_blinker(),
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
        brake: car.get_brake_pressed(),
        gas: car.get_gas_pressed(),
        soft_hold: car.get_soft_hold_active() > 0,
        carrot_cruise: car.get_carrot_cruise() != 0,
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
        state: driving.get_state().ok(),
        fresh: published_within(topic, now, 10. / topic.service.frequency),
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
    };
    let lateral = service!(state, "lateralPlan", LateralPlan);
    let lateral = LateralPlan {
        model_time: lateral.get_model_mono_time(),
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
    let radar = Radar {
        lead: Lead {
            status: lead.get_status(),
            distance: f64::from(lead.get_d_rel()),
            relative_speed: f64::from(lead.get_v_rel()),
            radar: lead.get_radar(),
            path: f64::from(lead.get_d_path()),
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
    let assistance = state.topic("driverAssistance")?;
    let model_topic = state.topic("modelV2")?;
    let events = service!(state, "onroadEvents", OnroadEvents);
    let startup = crate::readiness::decode(state)?;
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
        override_long: events.iter().any(|event| event.get_override_longitudinal()),
        link_soft_disable_only: !regen_braking
            && events.iter().any(|event| {
                event.get_soft_disable()
                    && event.get_name() == Ok(log_capnp::onroad_event::EventName::CommIssue)
            })
            && !events.iter().any(|event| {
                event.get_user_disable()
                    || event.get_immediate_disable()
                    || event.get_override_lateral()
                    || event.get_override_longitudinal()
                    || (event.get_soft_disable()
                        && event.get_name() != Ok(log_capnp::onroad_event::EventName::CommIssue))
            }),
        inhibit_handoff: regen_braking
            || events.iter().any(|event| {
                event.get_user_disable()
                    || event.get_immediate_disable()
                    || event.get_soft_disable()
                    || event.get_override_lateral()
                    || matches!(
                        event.get_name(),
                        Ok(log_capnp::onroad_event::EventName::CommIssue
                            | log_capnp::onroad_event::EventName::CommIssueAvgFreq)
                    )
            }),
        vehicle_fault: events
            .iter()
            .any(|event| event.get_name() == Ok(log_capnp::onroad_event::EventName::PandaCanFault)),
        monitoring_disabled: service!(state, "driverMonitoringState", DriverMonitoringState)
            .get_dm2_disabled(),
        distracted: service!(state, "driverMonitoringState", DriverMonitoringState)
            .get_alert_level()
            == Ok(log_capnp::driver_monitoring_state::AlertLevel::Three),
        assistance_valid: assistance.seen && assistance.valid && assistance.alive,
        torque_checks: state.all_checks(&["liveTorqueParameters"])?,
        model_checks: startup.services.model.checks,
        model_fresh: current_motion(model_topic, state.frame(), now),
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
        frame: state.frame(),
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
    fn lost_native_model_still_has_to_pass_the_monitored_service_checks() {
        use log_capnp::jetlink_frame_status::Source;
        use openpilot_messaging::state::{Options, Poll};

        let mut state = State::new(
            &crate::SERVICES,
            Options {
                poll: Poll::One("selfdriveState".into()),
                ..Default::default()
            },
        )
        .unwrap();
        let model_packet = |stamp: u64, valid: bool, source: Source, phase: &'static str| {
            let mut message = capnp::message::Builder::new_default();
            let mut root = message.init_root::<event::Builder>();
            root.set_valid(valid);
            root.set_log_mono_time(stamp);
            let mut model = root.init_model_v2();
            model.set_frame_id(42);
            let mut status = model.init_jetlink();
            status.set_source(source);
            status.set_phase(phase);
            status.set_frame_id(if valid { 42 } else { 41 });
            status.set_native_standby(phase == "LOST");
            status.set_validated(source == Source::Jetlink);
            capnp::serialize::write_message_to_words(&message)
        };
        let jetlink = model_packet(1_000_000_000, true, Source::Jetlink, "ACTIVE");
        state.update(1., &[jetlink]).unwrap();
        let initial = decode(&state, 1.).unwrap();
        assert!(initial.model.jetlink_validated);
        assert!(!initial.model_checks);

        let native = model_packet(1_050_000_000, true, Source::Native, "LOST");
        state.update(1.05, &[native]).unwrap();
        let input = decode(&state, 1.05).unwrap();
        assert_eq!(input.model.source, Some(Source::Native));
        assert!(input.model.jetlink_lost && !input.model.jetlink_latched);
        assert!(input.model.native_standby && input.model.standby_frame_matches);
        assert!(input.model_checks && input.model_fresh);

        state.update(1.26, &[]).unwrap();
        let delayed = decode(&state, 1.26).unwrap();
        assert!(delayed.model_checks && !delayed.model_fresh);
        state.update(1.56, &[]).unwrap();
        assert!(!decode(&state, 1.56).unwrap().model_checks);

        let invalid = model_packet(1_610_000_000, false, Source::Native, "READY");
        state.update(1.61, &[invalid]).unwrap();
        let input = decode(&state, 1.61).unwrap();
        assert!(!input.model.standby_frame_matches);
        assert!(!input.model_checks && !input.model_fresh);
    }

    #[test]
    fn only_an_isolated_link_soft_disable_is_eligible_for_existing_grace() {
        use log_capnp::onroad_event::EventName;
        for (immediate, driver, expected) in [
            (false, false, true),
            (true, false, false),
            (false, true, false),
        ] {
            let mut state = State::new(&crate::SERVICES, Default::default()).unwrap();
            let mut message = capnp::message::Builder::new_default();
            let mut root = message.init_root::<event::Builder>();
            root.set_valid(true);
            let mut event = root.init_onroad_events(1).get(0);
            event.set_name(EventName::CommIssue);
            event.set_soft_disable(true);
            event.set_immediate_disable(immediate);
            event.set_override_lateral(driver);
            state
                .update(1., &[capnp::serialize::write_message_to_words(&message)])
                .unwrap();
            let input = decode(&state, 1.).unwrap();
            assert!(input.inhibit_handoff);
            assert_eq!(input.link_soft_disable_only, expected);
        }
    }

    #[test]
    fn a_communication_event_inhibits_the_handoff_even_before_soft_disable() {
        let mut state = State::new(&crate::SERVICES, Default::default()).unwrap();
        let mut message = capnp::message::Builder::new_default();
        let mut root = message.init_root::<event::Builder>();
        root.set_valid(true);
        let mut event = root.init_onroad_events(1).get(0);
        event.set_name(log_capnp::onroad_event::EventName::CommIssueAvgFreq);
        let bytes = capnp::serialize::write_message_to_words(&message);
        state.update(1., &[bytes]).unwrap();
        assert!(decode(&state, 1.).unwrap().inhibit_handoff);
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
}
