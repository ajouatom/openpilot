use arrayvec::ArrayVec;
use capnp::{Result, primitive_list, raw, struct_list};
use model::{Line, Point3, Sides};

use super::finite;
use crate::log_capnp::{LaneChangeDirection, LaneChangeState, model_data_v2, x_y_z_t_data};

/// 패럴랙스 모델이 따로 그려 준 차선. 앞쪽 다섯 점만 있다.
#[derive(Debug, Default)]
pub(crate) struct ParallaxScene {
    pub x: ArrayVec<f32, 5>,
    /// 차선 네 줄과 도로 끝 두 줄, 줄마다 다섯 점
    pub y: ArrayVec<f32, 30>,
    pub lane_probs: ArrayVec<f32, 4>,
    pub edge_stds: ArrayVec<f32, 10>,
}

/// 모델이 본 장면을 찍은 순간과 그때 차의 움직임. 축은 [`Point3`]와 같다.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Motion {
    pub seen_ns: u64,
    /// m/s
    pub velocity: [f32; 3],
    /// 구르기 · 숙이기 · 돌기(rad/s)
    pub turning: [f32; 3],
}

/// 앞길의 한 자리에서 몸이 쏠리는 세기.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Lean {
    /// 카메라에서 앞으로(m)
    pub x: f32,
    /// m/s². 오른쪽으로 굽으면 양수
    pub lateral: f32,
}

/// 모델이 본 앞차 하나. 축은 [`Point3`]와 같다.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct SeenLead {
    pub probability: f32,
    pub x: f32,
    pub y: f32,
    /// `x`의 오차(m)
    pub x_std: f32,
}

/// 차가 낼 수 없는 움직임은 깨진 값이다.
const MAX_SPEED: f32 = 100.0;
pub(super) const MAX_TURNING: f32 = 3.0;
const MAX_LEAN: f32 = 30.0;
/// 한 줄로 내다보는 점의 수와, 쏠림을 믿고 쓰는 시간(초)
const HORIZON: usize = 33;
const LEAN_SECONDS: f32 = 6.5;

#[derive(Debug, Default)]
pub(crate) struct Model {
    pub motion: Option<Motion>,
    pub path: Line,
    pub lanes: [Line; 4],
    pub lane_probs: ArrayVec<f32, 4>,
    pub edges: [Line; 2],
    pub edge_stds: ArrayVec<f32, 2>,
    /// 가까운 곳부터. 6.5초 앞까지만 있다
    pub leans: ArrayVec<Lean, HORIZON>,
    /// 지금의 앞차와 2초 뒤에 앞차일 차
    pub leads: [Option<SeenLead>; 2],
    pub brake_disengage: Option<f32>,
    pub steer_override: Option<f32>,
    /// 그쪽으로 차선을 바꾸려고 준비하는 중. 이미 옮기기 시작했으면 거짓이다
    pub preparing_lane_change: Sides<bool>,
    /// 차선 변경을 준비하거나 옮기는 중
    pub changing_lane: bool,
    /// 패럴랙스가 이 장면의 조향까지 정했다
    pub parallax_steers: bool,
    pub scene: ParallaxScene,
}

impl Model {
    pub fn read(&mut self, m: model_data_v2::Reader) -> Result<()> {
        self.motion = read_motion(m)?;
        read_line(&mut self.path, m.get_position()?)?;
        read_lines(&mut self.lanes, m.get_lane_lines()?)?;
        read_lines(&mut self.edges, m.get_road_edges()?)?;
        read_floats(&mut self.lane_probs, m.get_lane_line_probs()?, 0.0);
        read_floats(&mut self.edge_stds, m.get_road_edge_stds()?, 1.0);
        read_leans(&mut self.leans, m)?;
        let leads = m.get_leads_v3()?;
        for (i, lead) in self.leads.iter_mut().enumerate() {
            *lead = leads.try_get(i as u32).map(read_lead).transpose()?.flatten();
        }
        let meta = m.get_meta()?;
        self.changing_lane = meta.get_lane_change_state() != Ok(LaneChangeState::Off);
        let preparing = meta.get_lane_change_state() == Ok(LaneChangeState::PreLaneChange);
        let toward = |side| preparing && meta.get_lane_change_direction() == Ok(side);
        self.preparing_lane_change =
            Sides::new(toward(LaneChangeDirection::Left), toward(LaneChangeDirection::Right));
        let soon = meta.get_disengage_predictions()?;
        self.brake_disengage = highest(soon.get_brake_disengage_probs()?);
        self.steer_override = highest(soon.get_steer_override_probs()?);
        let action = m.get_action()?;
        self.parallax_steers = !m.get_parallax_head()?.is_empty()
            && uses_steering(action.get_parallax_mode(), action.get_parallax_section());
        self.scene.read(m.get_parallax_scene()?)
    }
}

/// `controls/lib/carrot_cruise.py` `uses_steering`. 구간 번호는 `car/parallax_auto.py`
const fn uses_steering(mode: u8, section: u8) -> bool {
    mode == 2 || (mode == 3 && matches!(section, 1 | 3))
}

impl ParallaxScene {
    /// 개수가 다르거나 깨진 수가 있으면 비워 둔다. 반만 맞는 도로를 그리지 않게 한다.
    fn read(&mut self, m: model_data_v2::parallax_scene::Reader) -> Result<()> {
        let (lanes, edges) = (m.get_lane_lines_y()?, m.get_road_edges_y()?);
        let (x, probs, stds) = (m.get_x()?, m.get_lane_line_probs()?, m.get_road_edge_stds()?);
        self.x.clear();
        self.y.clear();
        let complete = [x.len(), lanes.len(), edges.len(), probs.len(), stds.len()] == [5, 20, 10, 4, 10];
        if !complete || [x, lanes, edges, probs, stds].into_iter().any(has_broken) {
            return Ok(());
        }
        self.x.extend(x);
        self.y.extend(lanes.iter().chain(edges));
        read_floats(&mut self.lane_probs, probs, 0.0);
        read_floats(&mut self.edge_stds, stds, 1.0);
        Ok(())
    }
}

fn read_motion(m: model_data_v2::Reader) -> Result<Option<Motion>> {
    let velocity = read_start(m.get_velocity()?, MAX_SPEED)?;
    let turning = read_start(m.get_orientation_rate()?, MAX_TURNING)?;
    let seen_ns = m.get_timestamp_eof();
    Ok(velocity.zip(turning).map(|(velocity, turning)| Motion { seen_ns, velocity, turning }))
}

/// 모델이 장면을 본 순간의 값. 하나라도 없거나 `limit`를 넘으면 없다.
fn read_start(m: x_y_z_t_data::Reader, limit: f32) -> Result<Option<[f32; 3]>> {
    let first = |axis: primitive_list::Reader<f32>| axis.iter().next().filter(|value| value.abs() <= limit);
    let (x, y, z) = (first(m.get_x()?), first(m.get_y()?), first(m.get_z()?));
    Ok(x.zip(y).zip(z).map(|((x, y), z)| [x, y, z]))
}

/// 개수가 다르거나 깨진 수가 있으면 비워 둔다.
fn read_leans(into: &mut ArrayVec<Lean, HORIZON>, m: model_data_v2::Reader) -> Result<()> {
    let position = m.get_position()?;
    let (speed, turning) = (m.get_velocity()?.get_x()?, m.get_orientation_rate()?.get_z()?);
    let lists = [position.get_t()?, position.get_x()?, speed, turning];
    into.clear();
    if lists.into_iter().any(|list| list.len() as usize != HORIZON || has_broken(list)) {
        return Ok(());
    }
    let mut values = [[0.0; HORIZON]; 4];
    for (into, list) in values.iter_mut().zip(lists) {
        copy_floats(into, list);
    }
    let [seconds, x, speed, turning] = values;
    let near = seconds.iter().take_while(|seconds| **seconds <= LEAN_SECONDS).count();
    let leans = x.into_iter().zip(speed).zip(turning);
    into.extend(leans.map(|((x, speed), turning)| Lean { x, lateral: speed * turning }).take(near));
    if into.iter().any(|lean| lean.lateral.abs() > MAX_LEAN) {
        into.clear();
    }
    Ok(())
}

/// 때마다의 값 가운데 첫 자리만 쓴다. 하나라도 없거나 깨졌으면 없는 차다.
fn read_lead(m: model_data_v2::lead_data_v3::Reader) -> Result<Option<SeenLead>> {
    let first = |list: primitive_list::Reader<f32>| list.iter().next().and_then(finite);
    let (x, y, x_std) = (first(m.get_x()?), first(m.get_y()?), first(m.get_x_std()?));
    let place = x.zip(y).zip(x_std).zip(finite(m.get_prob()));
    Ok(place.map(|(((x, y), x_std), probability)| SeenLead { probability, x, y, x_std }))
}

/// 깨진 점이 있으면 줄 전체를 비운다. 한 점만 빼면 줄이 엉뚱한 곳을 가로지를 수 있다.
pub(super) fn read_line<const N: usize>(
    into: &mut ArrayVec<Point3, N>,
    m: x_y_z_t_data::Reader,
) -> Result<()> {
    let axes = [m.get_x()?, m.get_y()?, m.get_z()?];
    into.clear();
    if axes.into_iter().any(has_broken) {
        return Ok(());
    }
    // 모자란 자리는 0 이다.
    let mut values = [[0.0; N]; 3];
    for (into, list) in values.iter_mut().zip(axes) {
        copy_floats(into, list);
    }
    let [x, y, z] = values;
    let points = x.into_iter().zip(y).zip(z).map(|((x, y), z)| Point3 { x, y, z });
    into.extend(points.take(axes[0].len() as usize));
    Ok(())
}

fn copy_floats(into: &mut [f32], list: primitive_list::Reader<f32>) {
    match packed(list) {
        Some(values) => {
            into.iter_mut().zip(values).for_each(|(into, value)| *into = f32::from_le_bytes(*value))
        }
        None => into.iter_mut().zip(list.iter()).for_each(|(into, value)| *into = value),
    }
}

/// 빈틈없이 이어진 목록의 바이트. 하나씩 꺼내면 값마다 범위를 다시 확인해 여러 배 느리다.
/// 스키마가 바뀌어 사이가 벌어졌거나 비었으면 없다.
fn packed(list: primitive_list::Reader<'_, f32>) -> Option<&[[u8; 4]]> {
    (raw::get_list_step_size_in_bits(list) == 32).then(|| raw::get_list_bytes(list).as_chunks().0)
}

fn read_lines(into: &mut [Line], lines: struct_list::Reader<x_y_z_t_data::Owned>) -> Result<()> {
    for (i, line) in into.iter_mut().enumerate() {
        match lines.try_get(i as u32) {
            Some(m) => read_line(line, m)?,
            None => line.clear(),
        }
    }
    Ok(())
}

/// 자리가 밀리지 않게 깨진 수는 `unknown`으로 바꾼다.
fn read_floats<const N: usize>(into: &mut ArrayVec<f32, N>, list: primitive_list::Reader<f32>, unknown: f32) {
    into.clear();
    into.extend(list.iter().take(N).map(|value| finite(value).unwrap_or(unknown)));
}

fn has_broken(list: primitive_list::Reader<f32>) -> bool {
    match packed(list) {
        // 중간에 멈추지 않아야 여러 개를 한 번에 견준다.
        Some(values) => {
            values.iter().fold(false, |broken, value| broken | !f32::from_le_bytes(*value).is_finite())
        }
        None => list.iter().any(|value| !value.is_finite()),
    }
}

fn highest(list: primitive_list::Reader<f32>) -> Option<f32> {
    list.iter().filter_map(finite).reduce(f32::max)
}
