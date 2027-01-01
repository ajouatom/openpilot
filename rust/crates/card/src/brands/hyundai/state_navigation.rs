use super::{
    navigation::{Input, Output, Profile},
    parser_inputs::Channel,
    state::State,
    state_fields::{float32, timestamp},
    wire::Values,
    Error,
};
use openpilot_cereal::car_capnp::car_state;

pub struct NavigationData {
    position: Option<Values>,
    segment: Option<Values>,
    curve_segment: Option<Values>,
    profile: Option<Values>,
    profile_slot1: Option<Profile>,
    profile_4b8: Option<Values>,
    status: Option<Values>,
    status_codes: Option<super::navigation::ev4_section::Status>,
    alt: super::navigation::alt_head_unit::AltInput,
    proshort: Option<Values>,
    proshort_4b7: Option<Values>,
    ramp: Option<Values>,
    ramp_4b0: Option<Values>,
    stub: Option<Values>,
    stub_batch: Vec<(u64, Values)>,
    tbt: Option<super::navigation::tbt::Frame>,
    segment_batch: Vec<(u64, Values)>,
    turn_aligned: bool,
    v_ego: f64,
    yaw_rate: f64,
    profile_timestamp: u64,
    profile_4b8_timestamp: u64,
    position_timestamp: u64,
    segment_timestamp: u64,
    hda_timestamp: u64,
    status_timestamp: u64,
    proshort_timestamp: u64,
    proshort_4b7_timestamp: u64,
    ramp_timestamp: u64,
    ramp_4b0_timestamp: u64,
    stub_timestamp: u64,
    proshort_4b7_size: usize,
    ramp_4b0_size: usize,
    blinkers: [bool; 2],
    last_update: u64,
    pt_timeout: bool,
    alt_timeout: bool,
    hda_size: usize,
    status_size: usize,
    metric: bool,
}

impl NavigationData {
    pub fn input<'a>(&'a self, hda: Option<&'a Values>) -> Input<'a> {
        Input {
            hda,
            position: self.position.as_ref(),
            segment: self.segment.as_ref(),
            curve_segment: self.curve_segment.as_ref(),
            profile: self.profile.as_ref(),
            profile_slot1: self.profile_slot1,
            profile_4b8: self.profile_4b8.as_ref(),
            status: self.status.as_ref(),
            status_codes: self.status_codes,
            alt: self.alt,
            proshort: self.proshort.as_ref(),
            proshort_4b7: self.proshort_4b7.as_ref(),
            ramp: self.ramp.as_ref(),
            ramp_4b0: self.ramp_4b0.as_ref(),
            stub: self.stub.as_ref(),
            stub_batch: &self.stub_batch,
            tbt: self.tbt.as_ref(),
            segment_batch: &self.segment_batch,
            turn_aligned: self.turn_aligned,
            v_ego: self.v_ego,
            yaw_rate: self.yaw_rate,
            profile_timestamp: self.profile_timestamp,
            profile_4b8_timestamp: self.profile_4b8_timestamp,
            position_timestamp: self.position_timestamp,
            segment_timestamp: self.segment_timestamp,
            hda_timestamp: self.hda_timestamp,
            status_timestamp: self.status_timestamp,
            proshort_timestamp: self.proshort_timestamp,
            proshort_4b7_timestamp: self.proshort_4b7_timestamp,
            ramp_timestamp: self.ramp_timestamp,
            ramp_4b0_timestamp: self.ramp_4b0_timestamp,
            stub_timestamp: self.stub_timestamp,
            proshort_4b7_size: self.proshort_4b7_size,
            ramp_4b0_size: self.ramp_4b0_size,
            blinkers: self.blinkers,
            last_update: self.last_update,
            pt_timeout: self.pt_timeout,
            alt_timeout: self.alt_timeout,
            hda_size: self.hda_size,
            status_size: self.status_size,
            metric: self.metric,
        }
    }
}

pub fn data(state: &State) -> Result<NavigationData, Error> {
    let wrapped_or_ev4 = state.navigation.wrapped || state.navigation.ev4;
    let (segment_name, stub_name) = if wrapped_or_ev4 {
        ("CANFD_NAVI_SEGMENT_099", "CANFD_NAVI_STUB_09A")
    } else {
        ("NEW_MSG_4B9", "NEW_MSG_4BF")
    };
    let pt = &state.inputs.pt;
    let eight = |address: u32| {
        let raw = <[u8; 8]>::try_from(pt.raw.get(&address)?.as_slice()).ok()?;
        let stamp = *pt.states.get(&address)?.timestamps.back()?;
        Some((stamp, u64::from_le_bytes(raw)))
    };
    Ok(NavigationData {
        position: state.inputs.captured("navi_position_4b4")?,
        segment: state.inputs.captured("navi_segment_4b9")?,
        // PV5 only: 0x099 feeds the curve route state, never the camera route filter (source does the same).
        curve_segment: state.inputs.captured("navi_curve_segment_099")?,
        profile: state.inputs.captured("navi_profile_4be")?,
        profile_slot1: if wrapped_or_ev4 {
            pt.raw.get(&0x093).and_then(|raw| Profile::slot1(raw))
        } else {
            None
        },
        profile_4b8: state.inputs.captured("navi_profile_4b8")?,
        status: state.inputs.captured("navi_status_380")?,
        alt: super::navigation::alt_head_unit::AltInput {
            position_4de: eight(0x4DE),
            segment_4b5: eight(0x4B5),
            position_4b4: eight(0x4B4),
            steering_angle: 0.,
        },
        status_codes: state
            .inputs
            .alt
            .as_ref()
            .and_then(|parser| parser.raw.get(&0x380))
            .and_then(|raw| {
                Some(super::navigation::ev4_section::Status {
                    limit: *raw.get(12)?,
                    warning: *raw.get(10)?,
                })
            }),
        proshort: state.inputs.captured("navi_proshort_094")?,
        proshort_4b7: state.inputs.captured("navi_proshort_4b7")?,
        ramp: state.inputs.captured("navi_ramp_098")?,
        ramp_4b0: state.inputs.captured("navi_ramp_4b0")?,
        stub: state.inputs.captured("navi_stub_09a")?,
        stub_batch: super::navigation::burst::accepted(
            pt,
            stub_name,
            "STUB_OFFSET",
            Some(if wrapped_or_ev4 { 24 } else { 8 }),
        ),
        tbt: state
            .inputs
            .navi_tbt
            .as_ref()
            .and_then(|parser| state.navigation.tbt.frame(parser)),
        segment_batch: super::navigation::burst::accepted(pt, segment_name, "BYTE_1", None),
        turn_aligned: super::navigation::burst::aligned(pt, segment_name, "BYTE_1")
            && super::navigation::burst::aligned(pt, stub_name, "STUB_OFFSET"),
        v_ego: 0.,
        yaw_rate: 0.,
        profile_timestamp: timestamp(
            state,
            Channel::Pt,
            if wrapped_or_ev4 {
                "CANFD_NAVI_PROFILE_093"
            } else {
                "NEW_MSG_4BE"
            },
            None,
        ),
        profile_4b8_timestamp: state.inputs.profile_4b8_timestamp(),
        position_timestamp: timestamp(state, Channel::Pt, "NEW_MSG_4B4", None),
        segment_timestamp: timestamp(
            state,
            Channel::Pt,
            if wrapped_or_ev4 {
                "CANFD_NAVI_SEGMENT_099"
            } else {
                "NEW_MSG_4B9"
            },
            None,
        ),
        hda_timestamp: timestamp(
            state,
            Channel::Pt,
            if wrapped_or_ev4 {
                "CANFD_HDA_INFO_364"
            } else {
                "HDA_INFO_4A3"
            },
            None,
        ),
        status_timestamp: timestamp(state, Channel::Alt, "CANFD_NAVI_STATUS_380", None),
        proshort_timestamp: timestamp(
            state,
            Channel::Pt,
            if wrapped_or_ev4 {
                "CANFD_NAVI_PROSHORT_094"
            } else {
                "NEW_MSG_4BA"
            },
            None,
        ),
        proshort_4b7_timestamp: timestamp(state, Channel::Pt, "NEW_MSG_4B7", None),
        // A car registers one of the two: 0x4DC on the GV80 PE.
        ramp_timestamp: timestamp(state, Channel::Pt, "CANFD_NAVI_RAMP_098", None).max(timestamp(
            state,
            Channel::Pt,
            "NEW_MSG_4DC",
            None,
        )),
        ramp_4b0_timestamp: timestamp(state, Channel::Pt, "NEW_MSG_4B0", None),
        stub_timestamp: timestamp(
            state,
            Channel::Pt,
            if wrapped_or_ev4 {
                "CANFD_NAVI_STUB_09A"
            } else {
                "NEW_MSG_4BF"
            },
            None,
        ),
        proshort_4b7_size: state.inputs.pt.raw.get(&0x4B7).map_or(0, Vec::len),
        ramp_4b0_size: state.inputs.pt.raw.get(&0x4B0).map_or(0, Vec::len),
        blinkers: [false, false],
        last_update: state.inputs.pt.last_update,
        pt_timeout: state.inputs.pt.bus_timeout(),
        alt_timeout: state
            .inputs
            .alt
            .as_ref()
            .is_some_and(openpilot_can::parser::Parser::bus_timeout),
        hda_size: state.inputs.pt.raw.get(&0x364).map_or(0, Vec::len),
        status_size: state
            .inputs
            .alt
            .as_ref()
            .and_then(|parser| parser.raw.get(&0x380))
            .map_or(0, Vec::len),
        metric: state.metric,
    })
}

pub fn update(
    state: &mut State,
    mut ret: car_state::Builder<'_>,
    hda: Option<&Values>,
    camera: bool,
    canfd: bool,
    accel_rising: bool,
) -> Result<(), Error> {
    let (blinkers, v_ego, yaw_rate, steering_angle) = {
        let reader = ret.reborrow_as_reader();
        (
            [reader.get_left_blinker(), reader.get_right_blinker()],
            f64::from(reader.get_v_ego()),
            f64::from(reader.get_yaw_rate()),
            f64::from(reader.get_steering_angle_deg()),
        )
    };
    let mut data = data(state)?;
    data.blinkers = blinkers;
    data.v_ego = v_ego;
    data.yaw_rate = yaw_rate;
    data.alt.steering_angle = steering_angle;
    let input = data.input(hda);
    let changed = state.navigation.refresh(&state.settings)?;
    if canfd && state.navigation.params_counter == 0 {
        state.navigation_config = super::navigation::policy::Config::read(
            &state.settings,
            &mut state.navigation.camera_policy,
        )?;
    }
    let mut output = Output {
        speed_limit: f64::from(ret.reborrow_as_reader().get_speed_limit()),
        ..Output::default()
    };
    let warning = (camera, output.speed_limit);
    let camera = if canfd {
        let camera = state
            .navigation
            .update_events(&input, &mut output, camera)?
            || camera;
        state.navigation.update_turn(&input, &mut output);
        camera
    } else {
        camera
    };
    let context = super::navigation::policy::Context {
        accel_rising,
        gas_tap: if canfd {
            state
                .navigation_policy
                .gas_tap(ret.reborrow_as_reader().get_gas_pressed())
        } else {
            false
        },
        engaged: state.speedcam_engaged,
        cruise_kph: state.speedcam_v_cruise,
        v_ego: f64::from(ret.reborrow_as_reader().get_v_ego()),
        cluster_ratio: f64::from(ret.reborrow_as_reader().get_v_clu_ratio()),
    };
    let camera = if canfd {
        let camera = state.navigation_policy.camera(
            &mut state.navigation,
            &output,
            camera,
            warning,
            context,
            &state.navigation_config,
        )?;
        state.navigation_policy.bump(
            &mut state.navigation,
            &mut output,
            context,
            &state.navigation_config,
        );
        camera
    } else {
        camera
    };
    state.navigation.speed_limit(
        &mut output,
        &input,
        camera,
        f64::from(ret.reborrow_as_reader().get_v_ego()),
        changed,
    );
    if canfd {
        state.navigation_policy.section(
            &state.navigation,
            &mut output,
            context,
            &state.navigation_config,
        );
        state.speedcam_gas_tok_consumed = state.navigation_policy.gas_consumed;
    }
    ret.set_speed_limit(float32(output.speed_limit)?);
    ret.set_speed_limit_distance(float32(output.speed_limit_distance)?);
    if canfd {
        ret.set_speed_bump_distance(float32(output.bump_distance)?);
        ret.set_school_zone_active(output.school_zone);
        ret.set_vehicle_navi_active(output.active);
        ret.set_vehicle_navi_section_active(output.section_active);
        ret.set_vehicle_navi_speed(float32(output.speed)?);
        // The standard availability and every control input stay as they are.
        let mut available = output.available;
        if let Some(navi) = &mut state.carnival_navi {
            let pt = &state.inputs.pt;
            if available || output.tbt.source == 1 || super::navigation::carnival::standard(pt) {
                state.carnival_navi = None;
            } else {
                let (live, preview) =
                    navi.update(pt, state.navigation.total_distance, state.navigation.mode)?;
                available = live;
                if !preview.is_empty() {
                    ret.set_log_carrot(preview.as_str());
                }
            }
        }
        ret.set_vehicle_navi_available(available);
        ret.set_vehicle_navi_curve_distance(float32(output.curve.distance)?);
        ret.set_vehicle_navi_curve_speed(float32(output.curve.speed)?);
        ret.set_vehicle_navi_curve_curvature(float32(output.curve.curvature)?);
        ret.set_vehicle_navi_curve_route_active(output.curve.route_active);
        ret.set_vehicle_navi_curve_route_state(output.curve.route_state);
        ret.set_vehicle_navi_curve_target_speed(float32(output.curve.target_speed)?);
        ret.set_vehicle_navi_curve_is_ramp(output.curve.is_ramp);
        ret.set_vehicle_navi_curve_road_allowed(output.curve.road_allowed);
        ret.set_vehicle_navi_junction_type(output.curve.junction_type);
        ret.set_vehicle_navi_junction_side(output.curve.junction_side);
        ret.set_vehicle_navi_junction_distance(float32(output.curve.junction_distance)?);
        ret.set_vehicle_navi_junction_lane(output.curve.junction_lane);
        ret.set_vehicle_navi_frw_info(output.curve.frw_info);
        ret.set_vehicle_navi_controlled_access_road(output.controlled_access_road);
        ret.set_vehicle_navi_turn_info(output.tbt.turn_info);
        ret.set_vehicle_navi_turn_distance(float32(output.tbt.distance)?);
        ret.set_vehicle_navi_turn_next_distance(float32(output.tbt.next_distance)?);
        ret.set_vehicle_navi_turn_display_type(output.tbt.display_type);
        ret.set_vehicle_navi_turn_source(output.tbt.source);
        let count = u32::try_from(output.exit_points.len()).map_err(|_| Error::Numeric)?;
        let mut points = ret.reborrow().init_vehicle_navi_exit_points(count);
        for (index, &(source, side, distance, length)) in (0..count).zip(&output.exit_points) {
            let mut point = points.reborrow().get(index);
            point.set_source(source);
            point.set_side(side);
            point.set_distance(float32(distance)?);
            point.set_length(float32(length)?);
        }
    }
    Ok(())
}
