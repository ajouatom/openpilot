use arrayvec::{ArrayString, ArrayVec};
use capnp::{Result, primitive_list, struct_list};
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
pub(super) fn read_line(into: &mut Line, m: x_y_z_t_data::Reader) -> Result<()> {
    let (x, y, z) = (m.get_x()?, m.get_y()?, m.get_z()?);
    let at = |list: primitive_list::Reader<f32>, i| if i < list.len() { list.get(i) } else { 0.0 };
    into.clear();
    if [x, y, z].into_iter().any(has_broken) {
        return Ok(());
    }
    into.extend((0..x.len()).take(into.capacity()).map(|i| Point3 { x: x.get(i), y: at(y, i), z: at(z, i) }));
    Ok(())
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
    list.iter().any(|value| finite(value).is_none())
}

fn highest(list: primitive_list::Reader<f32>) -> Option<f32> {
    list.iter().filter_map(finite).reduce(f32::max)
}
