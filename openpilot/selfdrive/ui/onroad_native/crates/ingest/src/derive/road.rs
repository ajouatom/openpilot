use arrayvec::ArrayVec;
use model::{Calibration, Lead, Line, RadarTarget, Road};

use super::Frame;
use super::motion::Step;
use super::steady::Steady;
use crate::decode::{LeadCar, ParallaxScene, TrackPoint, finite};
use crate::service::Service as S;

/// 화면용 레이더 점을 쓰는 표시 단계.
const DISPLAY_POINTS_LEVEL: i32 = 3;
const DISPLAY_MAX_AGE: f64 = 0.2;
const DISPLAY_MAX_POINTS: u32 = 20;
/// 레이더 신호가 나타낼 수 있는 끝. 이 밖은 깨진 값이다. `radar_display.py`
const DISPLAY_MAX_DISTANCE: f32 = (4095.0 - 160.0) / 16.0;
const DISPLAY_MAX_LATERAL: f32 = 2048.0 * 0.015;
const TRACK_ID_LIMIT: u64 = 1 << 31;

/// `onroad/model_renderer.py` `_render` · `_update_path_carrot`
pub(crate) fn geometry(out: &mut Road, frame: &Frame, steady: &Steady) {
    let (msg, link) = (frame.msg, frame.link);
    let ready = frame.this_drive(S::LiveCalibration)
        && frame.this_drive(S::ModelV2)
        && link.valid(S::ModelV2)
        && link.valid(S::CarState);
    out.lane_kinds = if link.seen(S::CarState) { msg.car.lane_kinds } else { [-1; 2] };
    out.lane_mode = msg.controls.active_lane_line;
    if !ready {
        lines(out).for_each(Line::clear);
        out.curve.lateral.clear();
        out.cut_in = None;
        return;
    }
    let step = msg.model.motion.zip(frame.inputs.shown_ns);
    let step = step.and_then(|(motion, shown_ns)| Step::until(&motion, shown_ns));
    steady.fill(out, step.as_ref().map_or(0.0, Step::ahead));
    if let Some(step) = step {
        lines(out).for_each(|line| step.apply(line));
    }
}

/// 이번 모델이 본 도로. 패럴랙스가 고친 좌우까지 넣은 것이다.
pub(super) struct Seen {
    pub path: Line,
    pub lanes: [Line; 4],
    pub lane_probs: [f32; 4],
    pub edges: [Line; 2],
    pub edge_stds: [f32; 2],
}

/// `onroad/model_renderer.py` `_update_raw_points`
pub(super) fn seen(frame: &Frame) -> Seen {
    let (msg, model) = (frame.msg, &frame.msg.model);
    let use_lane_path = msg.controls.active_lane_line && frame.link.valid(S::LateralPlan);
    let mut seen = Seen {
        path: if use_lane_path { msg.lateral_plan.path.clone() } else { model.path.clone() },
        lanes: model.lanes.clone(),
        lane_probs: core::array::from_fn(|i| model.lane_probs.get(i).copied().unwrap_or(0.0)),
        edges: model.edges.clone(),
        edge_stds: core::array::from_fn(|i| model.edge_stds.get(i).copied().unwrap_or(1.0)),
    };
    apply_scene(&mut seen, &model.scene);
    seen
}

fn lines(road: &mut Road) -> impl Iterator<Item = &mut Line> {
    core::iter::once(&mut road.path).chain(&mut road.lanes).chain(&mut road.edges)
}

/// `parallax_scene.py` `apply_scene`. 앞뒤 자리와 높이는 두고 좌우만 바꾼다.
///
/// 기존 화면은 모델 버전 목록도 보지만, 그 목록은 버전이 오를 때마다 늘어 따로 적으면 조용히 어긋난다.
/// 차선을 주지 않는 모델은 이 값을 비워 보내므로 값이 다 있는지만 본다.
fn apply_scene(out: &mut Seen, scene: &ParallaxScene) {
    let complete = scene.x.is_full()
        && scene.y.is_full()
        && scene.lane_probs.is_full()
        && scene.edge_stds.is_full()
        && scene.x.is_sorted_by(|a, b| a < b);
    let has_lines = out.lanes.iter().chain(&out.edges).all(|line| !line.is_empty());
    if !complete || !has_lines {
        return;
    }
    for (line, lateral) in out.lanes.iter_mut().chain(&mut out.edges).zip(scene.y.chunks_exact(5)) {
        for point in line.iter_mut() {
            if let Some(y) = interpolate(point.x, &scene.x, lateral) {
                point.y = y;
            }
        }
    }
    for (probability, seen) in out.lane_probs.iter_mut().zip(&scene.lane_probs) {
        *probability = *seen;
    }
    out.edge_stds = [scene.edge_stds[0], scene.edge_stds[5]];
}

/// 범위 밖이면 없다.
fn interpolate(at: f32, x: &[f32], y: &[f32]) -> Option<f32> {
    let segment = x.windows(2).position(|pair| (pair[0]..=pair[1]).contains(&at))?;
    let share = (at - x[segment]) / (x[segment + 1] - x[segment]);
    finite(y[segment] + (y[segment + 1] - y[segment]) * share)
}

/// `onroad/augmented_road_view.py` `_update_calibration`. 보정이 끝난 값만 받아들이고 마지막 것을 지킨다.
pub(crate) fn calibration(out: &mut Calibration, frame: &Frame) {
    let live = &frame.msg.calibration;
    let usable = frame.link.updated(S::LiveCalibration) && frame.link.valid(S::LiveCalibration);
    if !usable || !live.calibrated || live.rpy.is_none() {
        return;
    }
    out.rpy = live.rpy;
    out.wide_from_device = live.wide_from_device.or(out.wide_from_device);
}

/// `onroad/model_renderer.py` `_update_leads`
pub(super) fn radar_lead(frame: &Frame, car: &LeadCar) -> Option<Lead> {
    let usable = frame.link.valid(S::RadarState) && frame.this_drive(S::RadarState);
    (usable && car.present).then_some(Lead {
        distance: car.distance,
        lateral: car.lateral,
        relative_speed: car.relative_speed,
        speed: car.speed,
        source: car.source,
    })
}

/// `onroad/model_renderer.py` `_draw_radar_info`. 표시 단계가 0 이면 셈하지 않는다.
pub(crate) fn radar_targets(out: &mut ArrayVec<RadarTarget, 48>, frame: &Frame) {
    let level = frame.inputs.files.settings.show_radar_info;
    out.clear();
    let usable = |service| frame.link.valid(service) && frame.this_drive(service);
    if level <= 0 || !usable(S::RadarState) || !usable(S::ModelV2) {
        return;
    }
    if level >= DISPLAY_POINTS_LEVEL && frame.msg.tracks.has_display_points {
        display_points(out, frame);
        return;
    }
    out.extend(frame.msg.radar.around.iter().filter_map(|car| {
        Some(RadarTarget {
            distance: car.distance,
            lateral: car.lateral,
            speed: car.speed?,
            lateral_speed: car.lateral_speed?,
        })
    }));
}

/// `radar_display.py` `select_radar_display_points`. 하나라도 이상하면 전부 비운다.
fn display_points(out: &mut ArrayVec<RadarTarget, 48>, frame: &Frame) {
    let (tracks, link) = (&frame.msg.tracks, frame.link);
    let young = |age: f64| (0.0..=DISPLAY_MAX_AGE).contains(&age);
    let trusted = link.healthy(S::LiveTracks)
        && frame.this_drive(S::LiveTracks)
        && young(link.received_age(S::LiveTracks))
        && young(link.logged_age(S::LiveTracks))
        && !tracks.error
        && tracks.count <= DISPLAY_MAX_POINTS;
    if !trusted {
        return;
    }
    for (i, point) in tracks.points.iter().enumerate().filter(|(_, point)| believable(point)) {
        let repeated = tracks.points[..i].iter().any(|other| other.id == point.id && believable(other));
        if repeated || point.id >= TRACK_ID_LIMIT {
            out.clear();
            return;
        }
        out.push(RadarTarget {
            distance: point.distance,
            lateral: point.lateral,
            speed: point.speed,
            lateral_speed: point.lateral_speed,
        });
    }
}

fn believable(point: &TrackPoint) -> bool {
    point.measured_front
        && point.distance > 0.0
        && point.distance <= DISPLAY_MAX_DISTANCE
        && point.lateral.abs() <= DISPLAY_MAX_LATERAL
}
