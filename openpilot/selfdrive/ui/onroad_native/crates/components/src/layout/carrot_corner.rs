use crate::Ui;
use crate::state::shows_tire_pressure;
use crate::tokens::{carrot_mark, layout, tire_pressure};

/// C3 오른쪽 위. 공기압이 있으면 당근이 숫자 폭만큼 안쪽으로 들어온다.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CarrotCorner {
    pub x: f32,
    pub y: f32,
    pub has_pressure: bool,
    /// 왼쪽 상태 줄이 끝나야 하는 자리
    pub left_edge: f32,
}

impl CarrotCorner {
    pub fn new(ui: &Ui<'_>) -> Self {
        let (mark, tires) = (carrot_mark::C3, tire_pressure::C3);
        let has_pressure = shows_tire_pressure(ui.now);
        let (reserve, left_reserve) =
            if has_pressure { (tires.reserve, tires.left_reserve) } else { (0.0, carrot_mark::c3::GAP) };
        let x = layout::c3::WIDTH - layout::c3::PAD_X - reserve - mark.size / 2.0;
        Self { x, y: mark.center_y, has_pressure, left_edge: x - mark.size / 2.0 - left_reserve }
    }
}
