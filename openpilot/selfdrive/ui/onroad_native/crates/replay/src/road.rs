//! 도로 모양과 앞차, 레이더.

use model::{Calibration, Curve, CutIn, Lead, LeadSource, Line, Point3, RadarTarget, Road};
use serde_json::Value;

use crate::json::{flag, flag_or, integer, integer_or, number, single, single_or};

/// 이보다 먼 도로 점은 쓰지 않는다. 끝 모양이 달라지지 않게 바로 다음 점 하나까지는 남긴다.
const FAR_LIMIT_M: f64 = 100.0;
/// 거리가 적혀 있지 않은 멈춘 물체의 거리.
const STOP_OBJECT_M: f32 = 3.0;
/// 보일 정도가 적혀 있지 않은 차선은 이만큼 확실해야 그린다.
const SURE_LANE: f32 = 0.25;

pub fn read_road(raw: &Value, started: bool) -> Road {
    let lane_probs = read_levels(&raw["laneLineProbs"], 1.0, 0.0);
    Road {
        path: read_line(&raw["path"]),
        lanes: std::array::from_fn(|lane| read_line(&raw["laneLines"][lane])),
        lane_probs,
        lane_show: read_shows(&raw["laneShow"], lane_probs.map(|p| if p >= SURE_LANE { 1.0 } else { 0.0 })),
        edges: std::array::from_fn(|side| read_line(&raw["roadEdges"][side])),
        edge_stds: read_levels(&raw["roadEdgeStds"], 0.5, 1.0),
        edge_show: read_shows(&raw["edgeShow"], [1.0; 2]),
        curve: read_curve(&raw["curve"]),
        cut_in: read_cut_in(&raw["cutIn"]),
        lane_kinds: [integer_or(&raw["leftLaneLine"], -1), integer_or(&raw["rightLaneLine"], -1)],
        lane_mode: flag(&raw["activeLaneLine"]),
        lead: read_lead(&raw["leadOne"]),
        second_lead: read_lead(&raw["leadTwo"]),
        radar: read_radar(&raw["radarLeads"]),
        stop_object: read_stop_object(raw, started),
        calibration: read_calibration(&raw["calib"]),
    }
}

fn read_line(raw: &Value) -> Line {
    let mut line = Line::new();
    for point in raw.as_array().into_iter().flatten() {
        let [Some(x), Some(y), Some(z)] = [0, 1, 2].map(|axis| number(&point[axis])) else { continue };
        let point = Point3 { x: x as f32, y: y as f32, z: z as f32 };
        if line.try_push(point).is_err() || x > FAR_LIMIT_M {
            break;
        }
    }
    line
}

/// 칸이 비면 `unknown`, 칸이 아예 없으면 `missing`. 둘 다 디자인 시스템이 그때 쓰는 값이다.
fn read_levels<const N: usize>(raw: &Value, unknown: f32, missing: f32) -> [f32; N] {
    std::array::from_fn(|index| raw.get(index).map_or(missing, |level| single_or(level, unknown)))
}

/// 선마다 보일 정도 0 ~ 1. 적혀 있지 않으면 `missing`이다.
fn read_shows<const N: usize>(raw: &Value, missing: [f32; N]) -> [f32; N] {
    std::array::from_fn(|index| single_or(&raw[index], missing[index]).clamp(0.0, 1.0))
}

/// 모르는 칸은 0 이다.
fn read_curve(raw: &Value) -> Curve {
    let mut curve = Curve { travelled: single_or(&raw["travelled"], 0.0), ..Curve::default() };
    let cells = raw["lateral"].as_array().into_iter().flatten();
    curve.lateral.extend(cells.take(curve.lateral.capacity()).map(|cell| single_or(cell, 0.0)));
    curve
}

/// 어느 쪽인지나 얼마나 먼지를 모르면 없는 차다. `side`는 왼쪽이 음수, 오른쪽이 양수다.
fn read_cut_in(raw: &Value) -> Option<CutIn> {
    let side = single(&raw["side"]).filter(|side| *side != 0.0)?;
    Some(CutIn { from_right: side > 0.0, distance: single(&raw["distance"])? })
}

fn read_lead(raw: &Value) -> Option<Lead> {
    let distance = single(&raw["dRel"])?;
    flag_or(raw, "status", true).then(|| Lead {
        distance,
        lateral: single_or(&raw["yRel"], 0.0),
        relative_speed: single(&raw["vRel"]),
        speed: read_lead_speed(raw),
        source: read_lead_source(raw),
    })
}

/// 트랙 번호를 적지 않은 옛 기록의 레이더는 차에 달린 것(SCC)으로 본다.
fn read_lead_source(raw: &Value) -> LeadSource {
    match integer(&raw["radarTrackId"]).unwrap_or(0) {
        0 if flag(&raw["radar"]) => LeadSource::Scc,
        1.. if flag(&raw["radar"]) => LeadSource::Track,
        _ => LeadSource::Vision,
    }
}

fn read_lead_speed(raw: &Value) -> Option<f32> {
    single(&raw["vLeadK"]).or_else(|| single(&raw["vLead"]))
}

fn radar_targets(raw: &Value) -> impl Iterator<Item = &Value> {
    raw.as_array().into_iter().flatten().filter(|target| number(&target["dRel"]).is_some())
}

/// 거리를 아는 대상의 수. 지금 유효한지는 따지지 않는다.
pub fn count_radar(raw: &Value) -> usize {
    radar_targets(&raw["radarLeads"]).count()
}

fn read_radar(raw: &Value) -> arrayvec::ArrayVec<RadarTarget, 48> {
    radar_targets(raw)
        .filter(|target| flag_or(target, "status", true))
        .map(|target| RadarTarget {
            distance: single_or(&target["dRel"], 0.0),
            lateral: single_or(&target["yRel"], 0.0),
            speed: read_lead_speed(target).unwrap_or(0.0),
            lateral_speed: single_or(&target["vLat"], 0.0),
        })
        .take(48)
        .collect()
}

/// 값이 바로 오거나, 기기와 같은 조건이 모두 맞으면 3 m 앞에 둔다.
fn read_stop_object(raw: &Value, started: bool) -> Option<f32> {
    let object = &raw["stopObject"];
    if object.is_object() && object.get("visible") != Some(&Value::Bool(false)) {
        return Some(single_or(&object["dRel"], STOP_OBJECT_M));
    }
    let given = [object, &raw["stopCone"]].contains(&&Value::Bool(true));
    let controlling = started && flag(&raw["carControlEnabled"]) && flag(&raw["carControlLongActive"]);
    let detected = flag(&raw["stopObjectActive"]) && flag(&raw["signalStopObject"]);
    let car_ready = flag_or(raw, "canValid", true) && !flag(&raw["canTimeout"]);
    let pedal_pressed = flag(&raw["gasPressed"]) || flag(&raw["brakePressed"]);
    let has_lead = flag(&raw["leadOne"]["status"]) || flag(&raw["leadTwo"]["status"]);
    let visible = controlling && detected && car_ready && !pedal_pressed && !has_lead;
    (given || visible).then_some(STOP_OBJECT_M)
}

fn read_calibration(raw: &Value) -> Calibration {
    let status = &raw["status"];
    let done = status.is_null() || status.as_f64() == Some(1.0) || status == "calibrated";
    Calibration {
        rpy: read_angles(&raw["rpy"]).filter(|_| done),
        wide_from_device: read_angles(&raw["wideFromDeviceEuler"]),
    }
}

fn read_angles(raw: &Value) -> Option<[f32; 3]> {
    let [Value::Number(roll), Value::Number(pitch), Value::Number(yaw)] = raw.as_array()?.as_slice() else {
        return None;
    };
    Some([roll.as_f64()? as f32, pitch.as_f64()? as f32, yaw.as_f64()? as f32])
}
