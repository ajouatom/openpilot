use super::{
    flags as f,
    parser_inputs::{Channel, Inputs},
    state::State,
    state_fields::{self, float32, int16},
    wire::{get, Values},
    Error,
};
use num_traits::ToPrimitive;
use openpilot_cereal::car_capnp::car_state::{self, GearShifter};

pub(super) fn pt(state: &mut State, input: (&str, &str), now: u64) -> Result<f64, Error> {
    state.inputs.signal(Channel::Pt, input.0, input.1, now)
}

/// joongyu01 carstate.py paddlePause: under a held paddle (+0.3 s bridge)
/// the camera SCC message goes out with ACCMode 0 and the car brakes on
/// regen, so our accel is not applied; controlsd runs LoC off meanwhile.
/// Moving only: at a standstill LoC is in stopping and must keep the
/// stop-lead filter and StopReq it has there.
fn paddle_pause(flags: u32, paddle_hold: u8, standstill: bool) -> bool {
    flags & f::CAMERA_SCC != 0 && paddle_hold > 0 && !standstill
}

pub fn update(state: &mut State, mut ret: car_state::Builder<'_>, now: u64) -> Result<(), Error> {
    let flags = state.config.flags;
    let observation = state.steering_touch.update_parser(&mut state.inputs.pt)?;
    let mut touch = ret.reborrow().init_steering_touch();
    if let Some(observation) = observation {
        touch.set_available(observation.available);
        touch.set_valid(observation.valid);
        touch.set_touched(observation.touched);
        touch.set_sample_mono_time(observation.sample_mono_time);
        touch.set_raw_status(observation.raw_status);
        touch.set_raw_touch1(observation.raw_touch1);
        touch.set_raw_touch2(observation.raw_touch2);
    }

    let brake = super::fd_powertrain::update(state, ret.reborrow(), now)?;
    state_fields::wheels(
        state,
        ret.reborrow(),
        (
            "WHEEL_SPEEDS",
            [
                "WHEEL_SPEED_1",
                "WHEEL_SPEED_2",
                "WHEEL_SPEED_3",
                "WHEEL_SPEED_4",
            ],
        ),
        now,
    )?;
    // carrot 51058773: optional fresh observations share one clock.
    let latest = state
        .inputs
        .pt
        .last_update
        .max(state.inputs.cam.last_update);
    let lamp_412 = super::canfd_signals::fresh_values(
        &state.inputs,
        Channel::Pt,
        "BRAKE_LIGHT_412",
        8,
        latest,
        300_000_000,
    )?
    .is_some_and(|lamp| lamp.get("STOP_LAMP") == Some(&1.));
    ret.set_brake_lights(
        brake
            || pt(state, ("TCS", "BrakeLight"), now)? == 1.
            || lamp_412
            || ret.reborrow_as_reader().get_a_ego() < -0.5,
    );
    if let Some(imu) = super::canfd_signals::fresh_values(
        &state.inputs,
        Channel::Pt,
        "IMU_01_10MS",
        32,
        latest,
        150_000_000,
    )? {
        if let Some(yaw) = imu.get("IMU_YawRtVal") {
            ret.set_yaw_rate(float32(yaw.to_radians())?);
        }
    }
    let angle = if flags & f::ANGLE_CONTROL != 0 {
        pt(state, ("MDPS", "STEERING_ANGLE_2"), now)?
    } else {
        pt(state, ("STEERING_SENSORS", "STEERING_ANGLE"), now)?
    };
    ret.set_steering_angle_deg(float32(-angle)?);
    // 0x125 carries an unsigned magnitude on this shared layout; its direction
    // comes from the same sensor, angle-control cars included (carrot 51058773).
    let mut rate_sign = std::mem::take(&mut state.steering_rate_sign);
    let rate = rate_sign.update(&state.inputs, latest);
    state.steering_rate_sign = rate_sign;
    ret.set_steering_rate_deg(float32(rate?)?);
    let previous_trailer = state.trailer_connected;
    let trailer = state
        .inputs
        .captured("trailer_status")?
        .is_some_and(|data| {
            data.get("TRAILER_CONNECTED")
                .is_some_and(|value| *value != 0.)
        });
    if trailer {
        state.trailer_count = 0;
        state.trailer_connected = true;
    } else if state.trailer_connected {
        state.trailer_count += 1;
        if state.trailer_count > 500 {
            state.trailer_connected = false;
        }
    } else {
        state.trailer_count = 0;
    }
    ret.set_trailer_connected(state.trailer_connected);
    if state.trailer_connected != previous_trailer {
        state.inputs.diagnostics.prints.push(format!(
            "[TRAILER_DEBUG] connected={} timeout={}",
            if state.trailer_connected {
                "True"
            } else {
                "False"
            },
            state.trailer_count
        ));
    }
    ret.set_steering_torque(float32(pt(state, ("MDPS", "STEERING_COL_TORQUE"), now)?)?);
    ret.set_steering_torque_eps(float32(pt(state, ("MDPS", "STEERING_OUT_TORQUE"), now)?)?);
    let pressed =
        f64::from(ret.reborrow_as_reader().get_steering_torque()).abs() > state.limits.threshold;
    ret.set_steering_pressed(state.steering_pressed.update(pressed, 5));
    ret.set_steer_fault_temporary(
        pt(state, ("MDPS", "LKA_FAULT"), now)? != 0.
            || pt(state, ("MDPS", "LFA2_FAULT"), now)? != 0.,
    );
    let stalk_sample = match state.inputs.captured("blinker_stalks")? {
        Some(data) => Some([
            get(&data, "LEFT_BLINKER")? != 0.,
            get(&data, "RIGHT_BLINKER")? != 0.,
            get(&data, "LEFT_BLINKER_TAP")? != 0.,
            get(&data, "RIGHT_BLINKER_TAP")? != 0.,
        ]),
        None => None,
    };
    let [lever, left_count, right_count] = state.stalks.update(stalk_sample);
    ret.set_blinker_lever(lever);
    ret.set_left_blinker_stalk_count(left_count);
    ret.set_right_blinker_stalk_count(right_count);
    let blink = state
        .inputs
        .captured("blinkers")?
        .or(state.inputs.captured("blinkers_alt")?);
    if let Some(data) = blink {
        let lamps = [
            get(&data, "LEFT_LAMP")? != 0. || get(&data, "LEFT_LAMP_ALT")? != 0.,
            get(&data, "RIGHT_LAMP")? != 0. || get(&data, "RIGHT_LAMP_ALT")? != 0.,
        ];
        let blink = state.blinkers.lamp(50, lamps[0], lamps[1]);
        ret.set_left_blinker(blink[0]);
        ret.set_right_blinker(blink[1]);
        ret.set_blinker_lamp(if lamps[0] {
            1
        } else if lamps[1] {
            2
        } else {
            0
        });
    }
    // carrot 51058773: an admitted front-corner BSD adds to either rear side.
    let front = super::canfd_signals::front_bsd(&state.inputs, latest)?;
    if state.config.bsm {
        if let Some(channel) = state.bsm_channel {
            let left =
                state
                    .inputs
                    .signal(channel, "BLINDSPOTS_REAR_CORNERS", "FL_INDICATOR", now)?
                    + state.inputs.signal(
                        channel,
                        "BLINDSPOTS_REAR_CORNERS",
                        "INDICATOR_LEFT_TWO",
                        now,
                    )?
                    + state.inputs.signal(
                        channel,
                        "BLINDSPOTS_REAR_CORNERS",
                        "INDICATOR_LEFT_FOUR",
                        now,
                    )?;
            let right =
                state
                    .inputs
                    .signal(channel, "BLINDSPOTS_REAR_CORNERS", "FR_INDICATOR", now)?
                    + state.inputs.signal(
                        channel,
                        "BLINDSPOTS_REAR_CORNERS",
                        "INDICATOR_RIGHT_TWO",
                        now,
                    )?
                    + state.inputs.signal(
                        channel,
                        "BLINDSPOTS_REAR_CORNERS",
                        "INDICATOR_RIGHT_FOUR",
                        now,
                    )?;
            ret.set_left_blindspot(left > 0.);
            ret.set_right_blindspot(right > 0.);
            // carrot rear_gap.tbt_bsd_inputs: fresh OEM right BSD only, for the
            // optional TBT physical-indicator trigger.
            let available = state.inputs.message_fresh(
                channel,
                "BLINDSPOTS_REAR_CORNERS",
                24,
                latest,
                150_000_000,
            );
            let front_right = front.is_some_and(|front| front[1]);
            ret.set_tbt_rear_inputs_available(available);
            ret.set_tbt_right_rear_blocked(!available || right != 0. || front_right);
        } else if state.inputs.pt.seen_addresses.contains(&442) {
            state.bsm_channel = Some(Channel::Pt);
            state
                .inputs
                .diagnostics
                .prints
                .push("######## BSM in ECAN".into());
        } else if state.inputs.cam.seen_addresses.contains(&442) {
            state.bsm_channel = Some(Channel::Cam);
            state
                .inputs
                .diagnostics
                .prints
                .push("######## BSM in CAM".into());
        }
    }
    if state.config.bsm {
        if let Some([left, right]) = front {
            let reader = ret.reborrow_as_reader();
            let (rear_left, rear_right) =
                (reader.get_left_blindspot(), reader.get_right_blindspot());
            ret.set_left_blindspot(rear_left || left);
            ret.set_right_blindspot(rear_right || right);
        }
    }
    let previous_main = super::fd_buttons::main(state, now)?;
    super::fd_cruise::update(state, ret.reborrow(), now)?;
    super::fd_corner::update(state, ret.reborrow())?;
    super::lane_hold::update(state, ret.reborrow())?;
    super::motorway::update(state, ret.reborrow())?;
    ret.set_cluster_speed_limit(float32(super::lane_hold::cluster_speed_limit(
        state, latest,
    )?)?);
    let mut camera = false;
    if let Some(data) = state.inputs.captured("hda_info_4a3")? {
        let mut limit = get(&data, "SPEED_LIMIT")?;
        if !state.metric {
            limit *= 1.609344;
        }
        ret.set_speed_limit(float32(if limit < 255. { limit } else { 0. })?);
        camera = get(&data, "MapSource")?.trunc() == 2.;
        if state.time_zone.is_none() {
            if let Some(zone) = hda_zone(&state.inputs, &data)? {
                state.time_zone = Some(zone);
                state.zone = Some(super::local_time::Zone::load(zone)?);
            }
        }
    }
    if state.config.candidate == super::parser_inputs::GV80_PE
        && state.metric
        && ret.reborrow_as_reader().get_speed_limit() == 0.
        && state.inputs.message_fresh(
            Channel::Alt,
            "CANFD_NAVI_STATUS_380",
            24,
            now,
            1_000_000_000,
        )
    {
        // carrot-wip da550a805: A-CAN 0x380 byte 12 carries the cluster speed
        // limit (km/h) when 0x4A3 reports 0.
        if let Some(data) = state.inputs.captured("navi_status_380")? {
            let limit = get(&data, "SPEED_LIMIT")?;
            if limit > 0. && limit < 255. {
                ret.set_speed_limit(float32(limit)?);
            }
        }
    }
    if state.navigation.wrapped {
        let data = super::state_navigation::data(state)?;
        camera = state.navigation.pv5_camera_warning(&data.input())?;
    }
    let step = if state.capabilities.gear {
        pt(state, ("GEAR", "GEAR_STEP"), now)?
    } else {
        0.
    };
    ret.set_gear_step(int16(step)?);
    if (1..=8).contains(&ret.reborrow_as_reader().get_gear_step())
        && ret.reborrow_as_reader().get_gear_shifter()? == GearShifter::Unknown
    {
        ret.set_gear_shifter(GearShifter::Drive);
    }
    if state.capabilities.alt_gear {
        let step = int16(pt(state, ("GEAR_ALT", "GEAR_STEP"), now)?)?;
        // carrot 51058773: GV80 GEAR_ALT holds a step only while in Drive.
        let drive = ret.reborrow_as_reader().get_gear_shifter()? == GearShifter::Drive;
        ret.set_gear_step(
            if matches!(
                state.config.candidate.as_str(),
                "GENESIS_GV80" | super::parser_inputs::GV80_PE
            ) && !(drive && (1..=8).contains(&step))
            {
                0
            } else {
                step
            },
        );
    }
    let lanes = state
        .inputs
        .captured("cam_0x2a4")?
        .or(state.inputs.captured("cam_0x362")?);
    // carrot lane_line_time: the exact cached OEM lane description's time.
    ret.set_lane_line_info_mono_time(if state.inputs.captured("cam_0x2a4")?.is_some() {
        state.inputs.captured_stamp("cam_0x2a4")
    } else if lanes.is_some() {
        state.inputs.captured_stamp("cam_0x362")
    } else {
        0
    });
    if let Some(data) = lanes {
        ret.set_left_lane_line(int16(
            get(&data, "LEFT_LANE_COLOR")? * 10. + get(&data, "LEFT_LANE_TYPE")?,
        )?);
        ret.set_right_lane_line(int16(
            get(&data, "RIGHT_LANE_COLOR")? * 10. + get(&data, "RIGHT_LANE_TYPE")?,
        )?);
    }
    if flags & f::EV != 0 {
        if let Some(data) = state.inputs.captured("manual_speed_limit_assist")? {
            ret.reborrow()
                .get_cruise_state()?
                .set_non_adaptive(get(&data, "MSLA_ENABLED")? == 1.);
        }
    }
    if state.capabilities.local_time {
        if let Some(zone) = &state.zone {
            state
                .inputs
                .signal(Channel::Pt, "LOCAL_TIME", "YEAR", now)?;
            if let Some(value) = super::local_time::timestamp(
                zone,
                &state.inputs.values(Channel::Pt, "LOCAL_TIME")?,
            )? {
                ret.set_datetime(value);
            }
        }
    }
    ret.set_acc_faulted(pt(state, ("TCS", "ACCEnable"), now)? != 0.);
    let speed = pt(state, ("CRUISE_BUTTONS_ALT", "CLU_SPEED"), now)? / 3.6;
    state_fields::cluster_speed(state, ret.reborrow(), speed)?;
    let events = super::fd_buttons::events(state, previous_main, now)?;
    let standstill = ret.reborrow_as_reader().get_standstill();
    ret.set_paddle_pause(paddle_pause(flags, state.paddle_hold, standstill));
    let accel_rising = events
        .iter()
        .any(|(pressed, kind)| *pressed && *kind == car_state::button_event::Type::AccelCruise);
    super::state_navigation::update(state, ret.reborrow(), camera, true, accel_rising)?;
    let events = state.navigation_policy.filter_buttons(events);
    state_fields::button_list(ret, &events)
}

/// Registered from startup: only a received HDA frame names the country (values start at 0).
pub(super) fn hda_zone(inputs: &Inputs, data: &Values) -> Result<Option<&'static str>, Error> {
    if inputs.captured_stamp("hda_info_4a3") == 0 {
        return Ok(None);
    }
    let country = get(data, "CountryCode")?.to_i32().ok_or(Error::Numeric)?;
    Ok(Some(super::local_time::country_zone(country)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_held_paddle_pauses_long_control_only_while_moving_on_camera_scc() {
        let camera_scc = f::CANFD | f::CAMERA_SCC;
        assert!(paddle_pause(camera_scc, 30, false));
        assert!(paddle_pause(camera_scc, 1, false), "the 0.3 s bridge");
        // At a stop LoC must stay in stopping and keep StopReq.
        assert!(!paddle_pause(camera_scc, 30, true));
        assert!(!paddle_pause(camera_scc, 0, false), "paddle released");
        assert!(!paddle_pause(f::CANFD, 30, false), "not camera SCC");
    }
}
