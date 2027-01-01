use super::{
    flags as f,
    jerk::CARROT_SPEED,
    navigation::curve::hda_state,
    parser_inputs::{Channel, Inputs, GV80_PE},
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

pub fn update(state: &mut State, mut ret: car_state::Builder<'_>, now: u64) -> Result<(), Error> {
    let flags = state.config.flags;
    let latest = update_motion(state, ret.reborrow(), now)?;
    update_trailer(state, ret.reborrow())?;
    update_steering_torque(state, ret.reborrow(), now)?;
    update_blinkers(state, ret.reborrow())?;
    update_blindspots(state, ret.reborrow(), now, latest)?;

    let previous_main = super::fd_buttons::main(state, now)?;
    super::fd_cruise::update(state, ret.reborrow(), now)?;
    // captured() clones the signal map. Share one snapshot per CAN cycle.
    let ccnc = state.inputs.captured("ccnc_0x162")?;
    super::fd_corner::update(state, ret.reborrow(), ccnc.as_ref())?;
    let hda = state.inputs.captured("hda_info_4a3")?;
    let camera = update_road(state, ret.reborrow(), latest, ccnc.as_ref(), hda.as_ref())?;
    update_gear(state, ret.reborrow(), now)?;
    update_lane_lines(state, ret.reborrow())?;
    update_cluster(state, ret.reborrow(), now)?;

    let events = super::fd_buttons::events(state, previous_main, now)?;
    let events = super::virtual_shift::update(state, ret.reborrow(), events)?;
    // joongyu01 carstate.py paddlePause: under a held paddle (+0.3 s bridge)
    // the camera SCC message goes out with ACCMode 0 and the car brakes on
    // regen, so our accel is not applied; controlsd runs LoC off meanwhile.
    // Moving only: at a standstill LoC is in stopping and must keep the
    // stop-lead filter and StopReq it has there.
    // Not in the engine mode: it does not push after the gap, and a planner that starts
    // anew in every cycle only repeats aEgo. It could not ask for the end of the gap.
    let paddle_gate = flags & f::CAMERA_SCC != 0 && state.paddle_gap();
    let cs = ret.reborrow_as_reader();
    let plans = state.virtual_shift.active() && f64::from(cs.get_v_ego()) > CARROT_SPEED;
    let pause = paddle_gate && !cs.get_standstill() && !plans;
    ret.set_paddle_pause(pause);
    let accel_rising = events
        .iter()
        .any(|(pressed, kind)| *pressed && *kind == car_state::button_event::Type::AccelCruise);
    super::state_navigation::update(
        state,
        ret.reborrow(),
        hda.as_ref(),
        camera,
        true,
        accel_rising,
    )?;
    let events = state.navigation_policy.filter_buttons(events);
    state_fields::button_list(ret, &events)
}

fn update_motion(
    state: &mut State,
    mut ret: car_state::Builder<'_>,
    now: u64,
) -> Result<u64, Error> {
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
    // carrot carstate.py: only the EV4 camera reports its lane (0 = unknown).
    if state.navigation.ev4 {
        let (lane, count) = super::canfd_signals::ev4_lane_position(&state.inputs, latest)?;
        ret.set_vehicle_navi_current_lane(lane);
        ret.set_vehicle_navi_lane_count(count);
    }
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
    // Read on every car: the first read registers 0x125 for the signed rate below.
    let sensor = pt(state, ("STEERING_SENSORS", "STEERING_ANGLE"), now)?;
    let angle = if state.config.flags & f::ANGLE_CONTROL != 0 {
        pt(state, ("MDPS", "STEERING_ANGLE_2"), now)?
    } else {
        sensor
    };
    ret.set_steering_angle_deg(float32(-angle)?);
    // 0x125 carries an unsigned magnitude on this shared layout; its direction
    // comes from the same sensor, angle-control cars included (carrot 51058773).
    let rate = state.steering_rate_sign.update(&state.inputs, latest)?;
    ret.set_steering_rate_deg(float32(rate)?);
    Ok(latest)
}

fn update_trailer(state: &mut State, mut ret: car_state::Builder<'_>) -> Result<(), Error> {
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
    Ok(())
}

fn update_steering_torque(
    state: &mut State,
    mut ret: car_state::Builder<'_>,
    now: u64,
) -> Result<(), Error> {
    ret.set_steering_torque(float32(pt(state, ("MDPS", "STEERING_COL_TORQUE"), now)?)?);
    ret.set_steering_torque_eps(float32(pt(state, ("MDPS", "STEERING_OUT_TORQUE"), now)?)?);
    let pressed =
        f64::from(ret.reborrow_as_reader().get_steering_torque()).abs() > state.limits.threshold;
    ret.set_steering_pressed(state.steering_pressed.update(pressed, 5));
    ret.set_steer_fault_temporary(
        pt(state, ("MDPS", "LKA_FAULT"), now)? != 0.
            || pt(state, ("MDPS", "LFA2_FAULT"), now)? != 0.,
    );
    Ok(())
}

fn update_blinkers(state: &mut State, mut ret: car_state::Builder<'_>) -> Result<(), Error> {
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
    Ok(())
}

fn update_blindspots(
    state: &mut State,
    mut ret: car_state::Builder<'_>,
    now: u64,
    latest: u64,
) -> Result<(), Error> {
    // carrot 51058773: an admitted front-corner BSD adds to either rear side.
    let front = super::canfd_signals::front_bsd(&state.inputs, latest)?;
    if !state.config.bsm {
        return Ok(());
    }
    if let Some(channel) = state.bsm_channel {
        let mut signal = |name| {
            state
                .inputs
                .signal(channel, "BLINDSPOTS_REAR_CORNERS", name, now)
        };
        let left = signal("FL_INDICATOR")?
            + signal("INDICATOR_LEFT_TWO")?
            + signal("INDICATOR_LEFT_FOUR")?;
        let right = signal("FR_INDICATOR")?
            + signal("INDICATOR_RIGHT_TWO")?
            + signal("INDICATOR_RIGHT_FOUR")?;
        ret.set_left_blindspot(left > 0.);
        ret.set_right_blindspot(right > 0.);
        // carrot rear_gap.tbt_bsd_inputs: fresh OEM right BSD only, for the
        // optional TBT physical-indicator trigger.
        let available =
            state
                .inputs
                .message_fresh(channel, "BLINDSPOTS_REAR_CORNERS", 24, latest, 150_000_000);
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
    if let Some([left, right]) = front {
        let reader = ret.reborrow_as_reader();
        let (rear_left, rear_right) = (reader.get_left_blindspot(), reader.get_right_blindspot());
        ret.set_left_blindspot(rear_left || left);
        ret.set_right_blindspot(rear_right || right);
    }
    Ok(())
}

fn update_road(
    state: &mut State,
    mut ret: car_state::Builder<'_>,
    latest: u64,
    ccnc: Option<&Values>,
    hda: Option<&Values>,
) -> Result<bool, Error> {
    super::lane_hold::update(state, ret.reborrow(), ccnc, hda);
    super::motorway::update(state, ret.reborrow(), hda);
    ret.set_cluster_speed_limit(float32(super::lane_hold::cluster_speed_limit(
        state, latest, ccnc,
    ))?);
    // The last limit and warning of a dead 0x4A3 / 0x364 must not meet the fresh frames of the
    // other navigation inputs of these cars. The rest keep it, as in carrot.
    let other_inputs =
        state.navigation.ev4 || state.config.candidate == GV80_PE || state.navigation.alt.active();
    let hda = hda.filter(|_| {
        let stamp = state.inputs.captured_stamp("hda_info_4a3");
        !other_inputs || hda_state(hda, stamp, state.inputs.pt.last_update).2
    });
    let mut camera = false;
    if let Some(data) = hda {
        let mut limit = get(data, "SPEED_LIMIT")?;
        if !state.metric {
            limit *= 1.609344;
        }
        ret.set_speed_limit(float32(if limit < 255. { limit } else { 0. })?);
        camera = get(data, "MapSource")?.trunc() == 2.;
        if state.time_zone.is_none() {
            if let Some(zone) = hda_zone(&state.inputs, data)? {
                state.time_zone = Some(zone);
                state.zone = Some(super::local_time::Zone::load(zone)?);
            }
        }
    }
    if state.navigation.wrapped {
        let data = super::state_navigation::data(state)?;
        camera = state.navigation.pv5_camera_warning(&data.input(hda))?;
    } else if state.config.candidate == GV80_PE
        && state.metric
        && ret.reborrow_as_reader().get_speed_limit() == 0.
    {
        if let Some(limit) = gv80_pe_status_limit(state) {
            ret.set_speed_limit(limit);
        }
    }
    Ok(camera)
}

/// carrot: A-CAN 0x380 (24 bytes) repeats the cluster speed limit (km/h) in byte 12, used
/// while HDA_INFO_4A3 has none.
fn gv80_pe_status_limit(state: &State) -> Option<f32> {
    const NAME: &str = "CANFD_NAVI_STATUS_380";
    let alt = state.inputs.alt.as_ref()?;
    let now = state.inputs.pt.last_update;
    let limit = *alt
        .raw
        .get(&0x380)
        .filter(|data| data.len() == 24)?
        .get(12)?;
    let age = now.checked_sub(state.inputs.stamp(Channel::Alt, NAME))?;
    (age <= 1_000_000_000 && !alt.bus_timeout() && (1..255).contains(&limit))
        .then(|| f32::from(limit))
}

fn update_gear(state: &mut State, mut ret: car_state::Builder<'_>, now: u64) -> Result<(), Error> {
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
            if matches!(state.config.candidate.as_str(), "GENESIS_GV80" | GV80_PE)
                && !(drive && (1..=8).contains(&step))
            {
                0
            } else {
                step
            },
        );
    }
    Ok(())
}

fn update_lane_lines(state: &mut State, mut ret: car_state::Builder<'_>) -> Result<(), Error> {
    let primary = state.inputs.captured("cam_0x2a4")?;
    let alternate = state.inputs.captured("cam_0x362")?;
    let source = if primary.is_some() {
        "cam_0x2a4"
    } else {
        "cam_0x362"
    };
    if let Some(data) = primary.or(alternate) {
        ret.set_lane_line_info_mono_time(state.inputs.captured_stamp(source));
        ret.set_left_lane_line(int16(
            get(&data, "LEFT_LANE_COLOR")? * 10. + get(&data, "LEFT_LANE_TYPE")?,
        )?);
        ret.set_right_lane_line(int16(
            get(&data, "RIGHT_LANE_COLOR")? * 10. + get(&data, "RIGHT_LANE_TYPE")?,
        )?);
    } else {
        ret.set_lane_line_info_mono_time(0);
    }
    Ok(())
}

fn update_cluster(
    state: &mut State,
    mut ret: car_state::Builder<'_>,
    now: u64,
) -> Result<(), Error> {
    if state.config.flags & f::EV != 0 {
        if let Some(data) = state.inputs.captured("manual_speed_limit_assist")? {
            ret.reborrow().get_cruise_state()?.set_non_adaptive(
                get(&data, "MSLA_ENABLED")? == 1. && !state.virtual_shift.limits(),
            );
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
    Ok(())
}

/// Registered from startup: only a received HDA frame names the country (values start at 0).
pub(super) fn hda_zone(inputs: &Inputs, data: &Values) -> Result<Option<&'static str>, Error> {
    if inputs.captured_stamp("hda_info_4a3") == 0 {
        return Ok(None);
    }
    let country = get(data, "CountryCode")?.to_i32().ok_or(Error::Numeric)?;
    // The head unit sends 1023 (not ready) for up to half a minute after a cold start.
    if matches!(country, 0 | 1023) {
        return Ok(None);
    }
    Ok(Some(super::local_time::country_zone(country)))
}
