//! 시동 전에 보이는 안내.

use scene::{Painter, Point};

use super::recording;
use crate::tokens::font::weight;
use crate::tokens::{layout, standby};
use crate::{Look, Ui};

pub fn draw(ui: &Ui<'_>, p: &mut Painter<'_>) {
    let t = standby::get(ui.device);
    // 시동은 켜졌는데 주행 화면이 아니면 시작을 막는 이유가 있다.
    let (line, lines) = if ui.now.drive.ignition { ui.words.blocked } else { ui.words.standby };
    let room = ui.width() - layout::c3::PAD_X * 2.0;
    let size = match ui.is_tight() {
        true => t.size * (room / ui.text_width(line, t.size, weight::TEXT)).min(1.0),
        false => t.size,
    };
    let look = Look::text(size, t.color).centered();
    let (center, middle) = (ui.width() / 2.0, ui.height() / 2.0);
    let mark = if ui.is_c3() {
        ui.text(p, line, center, middle, look);
        Point::new(layout::c3::PAD_X, ui.height() - layout::c3::PAD_Y)
    } else {
        let step = standby::c4::LINE_HEIGHT;
        let first = middle + t.size * 0.35 - step / 2.0;
        for (line, y) in lines.into_iter().zip([first, first + step]) {
            ui.text(p, line, center, y, look);
        }
        Point::new(standby::c4::REC_INSET, ui.height() - standby::c4::REC_INSET)
    };
    if ui.now.recording {
        recording::draw(ui, mark, true, p);
    }
}
