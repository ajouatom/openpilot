use arrayvec::{ArrayString, ArrayVec};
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

#[derive(Debug, Default)]
pub(crate) struct Model {
    pub path: Line,
    pub lanes: [Line; 4],
    pub lane_probs: ArrayVec<f32, 4>,
    pub edges: [Line; 2],
    pub edge_stds: ArrayVec<f32, 2>,
    pub brake_disengage: Option<f32>,
    pub steer_override: Option<f32>,
    /// 그쪽으로 차선을 바꾸려고 준비하는 중. 이미 옮기기 시작했으면 거짓이다
    pub preparing_lane_change: Sides<bool>,
    pub parallax_head: ArrayString<16>,
    pub scene: ParallaxScene,
}

impl Model {
    pub fn read(&mut self, m: model_data_v2::Reader) -> Result<()> {
        read_line(&mut self.path, m.get_position()?)?;
        read_lines(&mut self.lanes, m.get_lane_lines()?)?;
        read_lines(&mut self.edges, m.get_road_edges()?)?;
        read_floats(&mut self.lane_probs, m.get_lane_line_probs()?, 0.0);
        read_floats(&mut self.edge_stds, m.get_road_edge_stds()?, 1.0);
        let meta = m.get_meta()?;
        let preparing = meta.get_lane_change_state() == Ok(LaneChangeState::PreLaneChange);
        let toward = |side| preparing && meta.get_lane_change_direction() == Ok(side);
        self.preparing_lane_change =
            Sides::new(toward(LaneChangeDirection::Left), toward(LaneChangeDirection::Right));
        let soon = meta.get_disengage_predictions()?;
        self.brake_disengage = highest(soon.get_brake_disengage_probs()?);
        self.steer_override = highest(soon.get_steer_override_probs()?);
        self.parallax_head.clear();
        // 아는 이름은 모두 열여섯 글자 안이다. 넘치면 모르는 이름으로 남는다.
        let _ = self.parallax_head.try_push_str(m.get_parallax_head()?.to_str().unwrap_or_default());
        if !self.parallax_head.is_empty() {
            self.scene.read(m.get_parallax_scene()?)?;
        }
        Ok(())
    }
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
