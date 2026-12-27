use crate::car_state::CarState;
use openpilot_cereal::car_capnp::car_state;

pub fn state(value: car_state::Reader<'_>) -> CarState {
    CarState {
        v_ego: f64::from(value.get_v_ego()),
        a_ego: f64::from(value.get_a_ego()),
        v_ego_cluster: f64::from(value.get_v_ego_cluster()),
        v_clu_ratio: f64::from(value.get_v_clu_ratio()),
        gas_pressed: value.get_gas_pressed(),
        standstill_gas_tap_time: value.get_standstill_gas_tap_time(),
        brake_pressed: value.get_brake_pressed(),
        standstill: value.get_standstill(),
        steering_angle_deg: f64::from(value.get_steering_angle_deg()),
        steering_torque: f64::from(value.get_steering_torque()),
        steering_pressed: value.get_steering_pressed(),
        left_blinker: value.get_left_blinker(),
        right_blinker: value.get_right_blinker(),
        blinker_lever: value.get_blinker_lever(),
        stalk_counts: [
            value.get_left_blinker_stalk_count(),
            value.get_right_blinker_stalk_count(),
        ],
        cruise_cancel_state: value.get_cruise_cancel_state(),
        left_blindspot: value.get_left_blindspot(),
        right_blindspot: value.get_right_blindspot(),
        soft_hold_active: i32::from(value.get_soft_hold_active()),
        brake_hold_active: value.get_brake_hold_active(),
        carrot_cruise: i32::from(value.get_carrot_cruise()),
        use_lane_line_speed: f64::from(value.get_use_lane_line_speed()),
        v_cruise: f64::from(value.get_v_cruise()),
        v_cruise_cluster: f64::from(value.get_v_cruise_cluster()),
        navi_without_limit: value.get_vehicle_navi_active()
            && value.get_vehicle_navi_speed() == 0.,
        speed_limit: f64::from(value.get_speed_limit()),
        paddle_stop_active: value.get_paddle_stop_active(),
        engine_cruise_returns: value
            .get_log_carrot()
            .is_ok_and(|log| log == openpilot_control_policy::ENGINE_CRUISE_RETURNS),
    }
}

#[test]
fn the_cruise_that_the_engine_mode_asks_for_is_told_by_its_log() {
    let mut message = capnp::message::Builder::new_default();
    let mut cs = message.init_root::<car_state::Builder<'_>>();
    for (log, expected) in [
        ("", false),
        ("Cruise on (gas pressed)", false),
        (openpilot_control_policy::ENGINE_CRUISE_RETURNS, true),
    ] {
        cs.set_log_carrot(log);
        let car = state(cs.reborrow_as_reader());
        assert_eq!(car.engine_cruise_returns, expected, "{log}");
    }
}

#[test]
fn standstill_tap_time_is_optional_and_preserves_monotonic_seconds() {
    let mut message = capnp::message::Builder::new_default();
    let mut cs = message.init_root::<car_state::Builder<'_>>();
    assert_eq!(state(cs.reborrow_as_reader()).standstill_gas_tap_time, 0.);
    cs.set_standstill_gas_tap_time(12345.56789);
    assert_eq!(
        state(cs.reborrow_as_reader()).standstill_gas_tap_time,
        12345.56789
    );
}
