use crate::Ui;
use crate::state::{obd_tires, shows_tire_pressure};
use crate::tokens::{carrot_mark, layout, tire_pressure};

const MORE: f32 = 26.0;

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
        // OBD 장치의 공기압은 소수점까지 적어 더 넓다.
        let more = if obd_tires(ui.now).is_some() { MORE } else { 0.0 };
        let (reserve, left_reserve) = (reserve + more, left_reserve + more);
        let x = ui.width() - layout::c3::PAD_X - reserve - mark.size / 2.0;
        Self { x, y: mark.center_y, has_pressure, left_edge: x - mark.size / 2.0 - left_reserve }
    }
}
