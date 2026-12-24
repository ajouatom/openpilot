use arrayvec::ArrayVec;
use model::{Line, Point3};
use scene::{Point, RoadProjection};

use crate::tokens::path;
use crate::{Ui, far_end, point_at, state};

/// 경로와 타이어 궤적이 함께 쓰는 길 모양.
#[derive(Clone, Debug, PartialEq)]
pub struct PathSurface {
    /// 길 가운데 선. 앞차 앞에서 멈춘다
    pub segment: Line,
    pub max_distance: f32,
    /// 가까운 곳부터 왼쪽 변과 오른쪽 변
    pub rows: ArrayVec<[Point; 2], 40>,
    /// 화면에서 가장 높은 곳과 낮은 곳
    pub top: f32,
    pub bottom: f32,
}

/// 앞차 박스를 침범하지 않게 이만큼 앞에서 멈춘다
const SHORTEST: f32 = 3.0;

impl PathSurface {
    pub(crate) fn new(ui: &Ui<'_>, projection: &RoadProjection) -> Option<Self> {
        let t = path::get(ui.device);
        let line = &ui.now.road.path;
        if line.len() < 2 {
            return None;
        }
        let reach = far_end(line).clamp(10.0, 95.0) - 2.0;
        let lead = state::lead(ui.now).map(|lead| lead.distance).filter(|distance| *distance > 2.0);
        let max_distance = lead.map_or(reach, |distance| (distance - t.lead_gap).max(SHORTEST).min(reach));
        let mut segment: Line = line.iter().filter(|p| p.x >= 0.0 && p.x <= max_distance).copied().collect();
        if lead.is_some() && !segment.is_empty() && far_end(&segment) < max_distance {
            let _ = segment.try_push(point_at(line, max_distance));
        }
        let rows = project_band(projection, &segment, t.width, t.lift);
        let outer = project_band(projection, &segment, t.outer_width, t.lift);
        if rows.len() < 2 || outer.len() < 2 {
            return None;
        }
        let heights = || outer.iter().flatten().map(|p| p.y);
        Some(Self {
            segment,
            max_distance,
            rows,
            top: heights().fold(f32::INFINITY, f32::min),
            bottom: heights().fold(f32::NEG_INFINITY, f32::max),
        })
    }
}

/// 가운데 선을 폭이 있는 띠로. 높이에 따라 폭을 넓히는 openpilot 규칙을 따른다.
fn project_band(
    projection: &RoadProjection,
    line: &[Point3],
    width: f32,
    lift: f32,
) -> ArrayVec<[Point; 2], 40> {
    let half = (lift.abs().min(3.0) / 3.0 + 0.5) * width;
    line.iter()
        .filter_map(|p| {
            let side = |y| projection.visible(p.x, p.y + y, p.z + lift);
            Some([side(-half)?, side(half)?])
        })
        .collect()
}
