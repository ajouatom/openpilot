//! What the browser draws over the road camera: the model's road, radar vehicles
//! and the readings of the car's own cluster. Never raw tensors or point clouds.
use std::sync::OnceLock;

use capnp::primitive_list;
use capnp::raw::get_struct_data_section;
use carrot_protocol::stream::{Cluster, RadarTrack, Reading, RoadLine, VisionLead};

use crate::car_capnp::car_state;
use crate::car_capnp::car_state::GearShifter;
use crate::custom_capnp::carrot_man;
use crate::decode::scalar_end;
use crate::log_capnp::{
    controls_state, longitudinal_plan, model_data_v2, radar_state, x_y_z_t_data,
};
use crate::{DecodeError, Value};

/// The overlay fades out before this distance, in metres.
const DRAW_DISTANCE: f32 = 100.0;

fn fraction(level: f32) -> Option<f32> {
    // Cars without the sensor leave the default zero.
    (level > 0.0 && level <= 1.0).then_some(level)
}

pub(super) fn cluster(car: car_state::Reader<'_>) -> Result<Option<Cluster>, DecodeError> {
    static END: OnceLock<Option<usize>> = OnceLock::new();
    let end = END
        .get_or_init(|| scalar_end::<car_state::Owned, bool>("evModeValid"))
        .ok_or(DecodeError::SchemaMismatch)?;
    if get_struct_data_section(car).len() < end {
        return Ok(None);
    }
    let cruise = car.get_cruise_state()?;
    let set_kph = |v: &f32| *v > 0.0 && *v < 250.0;
    // An undecoded cruise state is not proof that cruise is unavailable.
    let set_speed_kph = if car.has_cruise_state() && !cruise.get_available() {
        None
    } else {
        [car.get_v_cruise_cluster(), car.get_v_cruise()]
            .into_iter()
            .find(set_kph)
            .or_else(|| {
                [cruise.get_speed_cluster(), cruise.get_speed()]
                    .into_iter()
                    .map(|v| v * 3.6)
                    .find(set_kph)
            })
    };
    let tpms = car.get_tpms()?;
    let speed = car.get_v_ego_cluster();
    // Zero is also the unset value. Cars round down to it only below 0.5 km/h.
    let moving = car.get_v_ego().abs() >= 0.5;
    let step = car.get_gear_step();
    Ok(Some(Cluster {
        speed_mps: (speed.is_finite() && (speed != 0.0 || !moving)).then_some(speed),
        set_speed_kph,
        gear_step: u8::try_from(step)
            .ok()
            .filter(|v| *v > 0 && car.get_gear_shifter() == Ok(GearShifter::Drive)),
        left_blinker: car.get_left_blinker(),
        right_blinker: car.get_right_blinker(),
        left_blindspot: car.get_left_blindspot(),
        right_blindspot: car.get_right_blindspot(),
        brake_lights: car.get_brake_lights(),
        left_lane_line: car.get_left_lane_line(),
        right_lane_line: car.get_right_lane_line(),
        lane_mode: car.get_use_lane_line_speed() > 0.0,
        fuel: fraction(car.get_fuel_gauge()),
        urea: fraction(car.get_urea_gauge()),
        tires_psi: [tpms.get_fl(), tpms.get_fr(), tpms.get_rl(), tpms.get_rr()]
            .map(|v| (5.0..=100.0).contains(&v).then_some(v)),
        ev_active: car.get_ev_mode_valid() && car.get_ev_mode_active(),
    }))
}

pub(super) fn controls(
    controls: controls_state::Reader<'_>,
    curvature: f32,
) -> Result<Value, DecodeError> {
    static END: OnceLock<Option<usize>> = OnceLock::new();
    let end = END
        .get_or_init(|| scalar_end::<controls_state::Owned, bool>("activeLaneLine"))
        .ok_or(DecodeError::SchemaMismatch)?;
    let complete = get_struct_data_section(controls).len() >= end;
    // Only the torque controller reports an effort. An angle is not one.
    let lateral_output = match controls.get_lateral_control_state().which() {
        Ok(controls_state::lateral_control_state::TorqueState(torque)) => {
            let torque = torque?;
            Some(torque.get_output()).filter(|v| torque.get_active() && v.is_finite())
        }
        _ => None,
    };
    Ok(Value::Controls {
        curvature,
        lateral_output,
        active_lane_line: complete.then(|| controls.get_active_lane_line()),
    })
}

fn traffic_light(state: i32) -> u8 {
    match state {
        1 => 1,
        2 => 2,
        _ => 0,
    }
}

pub(super) fn carrot_man(carrot: carrot_man::Reader<'_>) -> Result<Value, DecodeError> {
    // The type 22 limit is a speed bump, not a road sign.
    let camera = Some(carrot.get_x_spd_limit()).filter(|_| carrot.get_x_spd_type() != 22);
    let positive = |v: &i32| (1..=300).contains(v);
    let source = carrot.get_desired_source()?;
    Ok(Value::CarrotMan {
        countdown: carrot.get_left_sec(),
        speed_limit_kph: camera
            .filter(positive)
            .or(Some(carrot.get_n_road_limit_speed()).filter(positive)),
        desired_speed_kph: Some(carrot.get_desired_speed()).filter(positive),
        desired_source: source
            .to_str()
            .ok()
            .filter(|v| !v.is_empty() && v.len() <= 24)
            .map(str::to_owned),
        traffic_light: traffic_light(carrot.get_traffic_state()),
    })
}

pub(super) fn plan(plan: longitudinal_plan::Reader<'_>) -> Value {
    let target = plan.get_cruise_target();
    Value::Plan {
        driving_mode: u8::try_from(plan.get_my_driving_mode())
            .ok()
            .filter(|v| (1..=4).contains(v)),
        traffic_light: traffic_light(plan.get_traffic_state()),
        cruise_target_kph: (target > 0.0 && target < 250.0).then_some(target),
    }
}

/// Keep the drawn stretch, to a millimetre. That is finer than any screen pixel.
fn road_line(line: x_y_z_t_data::Reader<'_>) -> Result<RoadLine, DecodeError> {
    let (x, y, z) = (line.get_x()?, line.get_y()?, line.get_z()?);
    if x.len() as usize > RoadLine::MAX_POINTS {
        return Err(DecodeError::TooLarge);
    }
    if x.len() != y.len() || x.len() != z.len() {
        return Err(DecodeError::SchemaMismatch);
    }
    // One point past the limit lets the last segment be cut exactly there.
    let count = x
        .iter()
        .position(|v| v > DRAW_DISTANCE)
        .map_or(x.len(), |i| i as u32 + 1);
    let read = |values: primitive_list::Reader<'_, f32>| {
        (0..count)
            .map(|i| match values.get(i) {
                v if v.is_finite() && v.abs() < 1e4 => Ok((v * 1000.0).round() / 1000.0),
                _ => Err(DecodeError::NonFinite),
            })
            .collect::<Result<Vec<_>, _>>()
    };
    Ok(RoadLine {
        x: read(x)?,
        y: read(y)?,
        z: read(z)?,
    })
}

fn scores(values: primitive_list::Reader<'_, f32>, count: usize) -> Result<Vec<f32>, DecodeError> {
    if values.len() as usize != count {
        return Err(DecodeError::SchemaMismatch);
    }
    values
        .iter()
        .map(|v| match v.is_finite() {
            true => Ok((v * 1000.0).round() / 1000.0),
            false => Err(DecodeError::NonFinite),
        })
        .collect()
}

fn drawable(reading: Reading) -> Result<Value, DecodeError> {
    if !reading.is_drawable() {
        return Err(DecodeError::TooLarge);
    }
    Ok(Value::Scene(reading))
}

pub(super) fn model(model: model_data_v2::Reader<'_>) -> Result<Value, DecodeError> {
    let lines = |list: capnp::struct_list::Reader<'_, x_y_z_t_data::Owned>, limit| {
        if list.len() > limit {
            return Err(DecodeError::TooLarge);
        }
        list.iter().map(road_line).collect::<Result<Vec<_>, _>>()
    };
    let lane_lines = lines(model.get_lane_lines()?, 4)?;
    let road_edges = lines(model.get_road_edges()?, 2)?;
    let leads = model.get_leads_v3()?;
    let lead = if leads.is_empty() {
        None
    } else {
        let lead = leads.get(0);
        let x = lead.get_x()?;
        (!x.is_empty())
            .then(|| VisionLead {
                prob: lead.get_prob(),
                x: x.get(0),
            })
            .filter(|v| v.prob.is_finite() && v.x.is_finite())
    };
    drawable(Reading::Model {
        frame_id: model.get_frame_id(),
        path: road_line(model.get_position()?)?,
        lane_line_probs: scores(model.get_lane_line_probs()?, lane_lines.len())?,
        road_edge_stds: scores(model.get_road_edge_stds()?, road_edges.len())?,
        lane_lines,
        road_edges,
        lead,
    })
}

fn track(lead: radar_state::lead_data::Reader<'_>) -> Option<RadarTrack> {
    let track = RadarTrack {
        d_rel: lead.get_d_rel(),
        y_rel: lead.get_y_rel(),
        v_lead: lead.get_v_lead_k(),
        v_lat: lead.get_v_lat(),
        radar: lead.get_radar(),
        track_id: lead.get_radar_track_id(),
    };
    let finite = [track.d_rel, track.y_rel, track.v_lead, track.v_lat]
        .into_iter()
        .all(f32::is_finite);
    // A lost vehicle keeps the last numbers with its status cleared.
    (lead.get_status() && finite && track.d_rel > 0.0).then_some(track)
}

pub(super) fn radar(radar: radar_state::Reader<'_>) -> Result<Value, DecodeError> {
    let mut tracks = Vec::new();
    for list in [
        radar.get_leads_left()?,
        radar.get_leads_center()?,
        radar.get_leads_right()?,
    ] {
        if list.len() > 64 {
            return Err(DecodeError::TooLarge);
        }
        tracks.extend(list.iter().filter_map(track));
    }
    tracks.sort_by(|a, b| a.d_rel.total_cmp(&b.d_rel));
    tracks.truncate(Reading::MAX_TRACKS);
    let lead = |lead: radar_state::lead_data::Reader<'_>| track(lead);
    drawable(Reading::Radar {
        lead_one: lead(radar.get_lead_one()?),
        lead_two: lead(radar.get_lead_two()?),
        tracks,
    })
}
