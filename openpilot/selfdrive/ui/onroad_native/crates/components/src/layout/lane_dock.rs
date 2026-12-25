use crate::Ui;
use crate::tokens::{lane_guide, lane_mode};

/// C3 가운데 아래. 길 위에 눕힌 차로 안내를 바닥에 붙이고 바로 위에 lanemode / laneless 를 둔다.
/// 안내가 없으면 글자가 바닥 줄에 선다.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LaneDock {
    /// 보여줄 차로 수
    pub count: usize,
    /// 차로 하나의 폭. 눕히기 전 값이다
    pub step: f32,
    /// 눕힌 뒤 가장 넓은 아래 끝의 폭
    pub width: f32,
    /// 주행 방식 글자의 기준선
    pub label_y: f32,
}

impl LaneDock {
    pub fn new(ui: &Ui<'_>) -> Self {
        let lanes = ui.now.navigation.lanes.as_ref().map_or(0, |lanes| usize::from(lanes.count));
        Self::of(lanes.min(12), ui.height())
    }

    fn of(count: usize, height: f32) -> Self {
        let (lane, mode) = (lane_guide::C3, lane_mode::C3);
        let step = if count > 0 { lane.max_cell.min(lane.max_width / count as f32) } else { 0.0 };
        let rise = if count > 0 { lane.height + mode.gap } else { mode.bottom };
        Self { count, step, width: count as f32 * step * lane.near, label_y: height - rise }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lanes_get_narrower_only_when_there_are_many() {
        let of = |count| LaneDock::of(count, 1080.0);
        assert_eq!((of(0).step, of(0).width, of(0).label_y), (0.0, 0.0, 1032.0));
        assert_eq!((of(3).step, of(8).step, of(3).label_y), (98.0, 98.0, 984.0));
        assert_eq!((of(10).step, of(12).step), (88.0, 880.0 / 12.0));
        assert!((of(4).width - 98.0 * 4.0 * 0.84).abs() < 1e-3);
        assert!((of(12).width - 880.0 * 0.84).abs() < 1e-2);
    }
}
