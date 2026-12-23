use crate::Ui;
use crate::tokens::{lane_guide, lane_mode};

/// C3 가운데 아래. 차로 안내를 바닥에 붙이고 바로 위에 lanemode / laneless 를 둔다.
/// 안내가 없으면 글자가 바닥 줄에 선다.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LaneDock {
    /// 보여줄 차로 수
    pub count: usize,
    /// 차로 하나의 폭
    pub step: f32,
    pub width: f32,
    pub center_y: f32,
    /// 주행 방식 글자의 기준선
    pub label_y: f32,
}

impl LaneDock {
    pub fn new(ui: &Ui<'_>) -> Self {
        let (lane, mode) = (lane_guide::C3, lane_mode::C3);
        let count = ui.now.navigation.lanes.as_ref().map_or(0, |lanes| usize::from(lanes.count).min(12));
        let step = if count > 0 { lane.max_cell.min(lane.max_width / count as f32) } else { 0.0 };
        let floor = ui.height() - lane.bottom;
        Self {
            count,
            step,
            width: count as f32 * step,
            center_y: floor - lane.height / 2.0,
            label_y: if count > 0 { floor - lane.height - mode.gap } else { ui.height() - mode.bottom },
        }
    }
}
