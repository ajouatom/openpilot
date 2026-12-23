//! 분기 배지. 지나는 분기나 나들목 이름이다. C4 에서는 위쪽 상태 줄에 이어 적는다.

use scene::Painter;

use crate::layout::Layout;
use crate::tokens::{junction_badge, layout as screen};
use crate::{Look, Ui};

pub fn draw(ui: &Ui<'_>, _layout: &Layout, p: &mut Painter<'_>) {
    let name = &ui.now.navigation.junction;
    if name.is_empty() {
        return;
    }
    let t = junction_badge::C3;
    let y = ui.height() - screen::c3::BOTTOM - t.lift;
    ui.text(p, name, screen::c3::PAD_X, y, Look::value(t.size, t.color).within(t.max_width));
}
