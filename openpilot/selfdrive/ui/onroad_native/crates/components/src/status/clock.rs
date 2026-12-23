//! 왼쪽 위의 시각과 날짜. 녹화 중이면 작은 빨간 점이 함께 선다.

use core::fmt::Write;

use scene::{Painter, Point};

use crate::layout::Row;
use crate::tokens::font::weight;
use crate::tokens::{clock, layout};
use crate::{Look, Ui};

/// 설정에서 고른 것.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Parts {
    pub time: bool,
    pub date: bool,
}

pub fn resolve(ui: &Ui<'_>) -> Parts {
    let mode = ui.now.settings.show_date_time;
    Parts { time: matches!(mode, 1 | 2), date: matches!(mode, 1 | 3) }
}

/// `12-23(수)`
fn date_text(ui: &Ui<'_>) -> Row {
    let clock = &ui.now.clock;
    let mut out = Row::new();
    // 열 자 남짓이라 자리가 모자라지 않는다.
    let _ = write!(out, "{:02}-{:02}({})", clock.month, clock.day, ui.words.day(clock.weekday));
    out
}

pub fn draw(ui: &Ui<'_>, p: &mut Painter<'_>) {
    if ui.is_c3() {
        draw_wide(ui, p);
    } else {
        draw_compact(ui, p);
    }
}

/// C3 에서 시각이 끝나는 자리. 같은 줄에 오는 것은 이보다 왼쪽으로 가지 않는다.
pub(super) fn wide_end(ui: &Ui<'_>) -> f32 {
    let t = clock::C3;
    let shown = if resolve(ui).time { ui.number_width("88:88", t.size, weight::TEXT) } else { 0.0 };
    layout::c3::PAD_X + shown
}

fn draw_wide(ui: &Ui<'_>, p: &mut Painter<'_>) {
    let t = clock::C3;
    let x = layout::c3::PAD_X;
    let parts = resolve(ui);
    if parts.time {
        let look = Look::text(t.size, t.color).tracking(t.tracking);
        let width = ui.number(p, &ui.now.clock.hm(), x, t.y, look);
        if ui.now.recording {
            p.fill_circle(Point::new(x + width + clock::c3::DOT_GAP, t.dot_y), t.dot, t.recording);
        }
    }
    if parts.date {
        let y = if parts.time { t.date_y } else { clock::c3::DATE_ONLY_Y };
        ui.text(p, &date_text(ui), x + 2.0, y, Look::text(t.date_size, t.color));
    }
}

/// C4 에서 고른 것에 따라 정한 크기. 하나만 보이면 크게 적는다.
struct CompactSizes {
    time: f32,
    date: f32,
}

fn compact_sizes(parts: Parts) -> CompactSizes {
    match parts.time && parts.date {
        true => CompactSizes { time: clock::C4.size, date: clock::C4.date_size },
        false => CompactSizes { time: clock::c4::SIZE_ALONE, date: clock::c4::DATE_SIZE_ALONE },
    }
}

fn draw_compact(ui: &Ui<'_>, p: &mut Painter<'_>) {
    let t = clock::C4;
    let parts = resolve(ui);
    let sizes = compact_sizes(parts);
    let (time_y, date_y) = match parts.time && parts.date {
        true => (t.y, t.date_y),
        false => (clock::c4::Y_ALONE, clock::c4::DATE_YALONE),
    };
    if parts.time {
        let look = Look::value(sizes.time, t.color).tracking(t.tracking);
        ui.number(p, &ui.now.clock.hm(), clock::c4::X, time_y, look);
    }
    if parts.date {
        ui.text(p, &date_text(ui), clock::c4::X, date_y, Look::text(sizes.date, t.color));
    }
    if ui.now.recording {
        p.fill_circle(Point::new(clock::c4::DOT_X, t.dot_y), t.dot, t.recording);
    }
}

/// C4 에서 시각과 날짜가 끝나는 x. 옆 글자는 여기서 시작한다.
pub fn compact_end(ui: &Ui<'_>) -> f32 {
    let parts = resolve(ui);
    let sizes = compact_sizes(parts);
    let mut width = 0.0f32;
    if parts.time {
        let text = ui.now.clock.hm();
        let tracking = clock::C4.tracking * (text.len() - 1) as f32;
        width = ui.number_width(&text, sizes.time, weight::VALUE) + tracking;
    }
    if parts.date {
        width = width.max(ui.text_width(&date_text(ui), sizes.date, weight::TEXT));
    }
    clock::c4::X + width
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ui::testing::{fonts, ui};
    use model::{Clock, Device, UiSnapshot};

    fn snapshot(mode: i32) -> UiSnapshot {
        let mut now = UiSnapshot::default();
        now.settings.show_date_time = mode;
        now.clock = Clock { hour: 14, minute: 5, month: 3, day: 7, weekday: 6 };
        now
    }

    #[test]
    fn the_setting_picks_the_parts() {
        let fonts = fonts();
        let parts = |mode| {
            let Parts { time, date } = resolve(&ui(&snapshot(mode), Device::C3, 0.0, &fonts));
            (time, date)
        };
        assert_eq!([0, 1, 2, 3].map(parts), [(false, false), (true, true), (true, false), (false, true)]);
    }

    #[test]
    fn the_date_is_padded_and_has_the_weekday() {
        let (now, fonts) = (snapshot(1), fonts());
        assert_eq!(date_text(&ui(&now, Device::C3, 0.0, &fonts)).as_str(), "03-07(토)");
    }

    #[test]
    fn nothing_shown_takes_no_width() {
        let fonts = fonts();
        let end = |mode| compact_end(&ui(&snapshot(mode), Device::C4, 0.0, &fonts));
        assert_eq!(end(0), clock::c4::X);
        assert!(end(2) > end(1));
    }
}
