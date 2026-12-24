//! lanemode · laneless. 차선을 보고 달리는지 길 전체를 보고 달리는지를 차로 안내 바로 위에 늘 적는다.

use scene::{Painter, Point};

use crate::layout::Layout;
use crate::tokens::lane_mode;
use crate::{Change, Look, Ui};

#[derive(Debug, Default)]
pub struct LaneMode {
    changed: Change<bool>,
}

impl LaneMode {
    pub fn draw(&mut self, ui: &Ui<'_>, layout: &Layout, p: &mut Painter<'_>) {
        let t = lane_mode::C3;
        let (x, y) = (ui.width() / 2.0, layout.dock.label_y);
        let by_lane = ui.now.road.lane_mode;
        // 바뀐 순간만 잠깐 빛난다.
        let fresh = self.changed.follow(ui, Some(by_lane));
        p.glow(Point::new(x, y - 20.0), t.glow_x, t.glow_y, t.on, t.glow_alpha * fresh);
        let color = if ui.drive.is_driving() { t.on } else { t.off.alpha(t.off_alpha) };
        let word = if by_lane { "lanemode" } else { "laneless" };
        ui.text(p, word, x, y, Look::value(t.size, color).centered());
    }
}
