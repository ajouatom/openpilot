//! 왼쪽 위의 시각과 날짜. 녹화 중이면 빨간 점과 REC 가 함께 선다.

use core::fmt::Write;

use scene::{Painter, Point, Rect};

use super::recording;
use crate::layout::{Row, compact_recording_x};
use crate::tokens::clock::Tokens;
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

/// 시각과 날짜를 한 덩어리로 맞춘 것.
struct Fit {
    /// 첫 숫자를 왼쪽 끝에 붙이려고 시각을 당기는 폭
    slack: f32,
    /// 시각과 폭이 같아지는 날짜의 크기
    date_size: f32,
    width: f32,
}

/// 분이 바뀌어도 움직이지 않는다. 시각의 폭은 숫자 칸으로 재고 날짜의 크기는 날이 바뀔 때만 달라진다.
fn fit(ui: &Ui<'_>, t: &Tokens, time_weight: u16) -> Fit {
    let (time, date) = (ui.now.clock.hm(), date_text(ui));
    let first = ui.text_width(&time[..1], t.size, time_weight);
    let slack = (ui.digit_width(t.size, time_weight) - first) / 2.0;
    let tracking = t.tracking * (time.len() - 1) as f32;
    let width = ui.number_width(&time, t.size, time_weight) + tracking - slack;
    let date_width = |size: f32| ui.text_width(&date, size, weight::TEXT);
    let date_size = (t.date_size * width / date_width(t.date_size)).clamp(t.date_min, t.date_max);
    Fit { slack, date_size, width: width.max(date_width(date_size)) }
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

/// C3 에서 시각과 날짜가 쓰는 자리.
pub(crate) fn wide_area(ui: &Ui<'_>) -> Option<Rect> {
    let t = clock::C3;
    let parts = resolve(ui);
    let date = if parts.date { ui.text_width("88-88(88)", t.date_max, weight::TEXT) } else { 0.0 };
    let width = (wide_end(ui) - layout::c3::PAD_X).max(date);
    let bottom = if parts.time && parts.date { t.date_y } else { t.y };
    (parts.time || parts.date).then(|| {
        let top = t.y - t.size * 0.75;
        Rect::new(layout::c3::PAD_X, top, width, bottom + 12.0 - top)
    })
}

fn draw_wide(ui: &Ui<'_>, p: &mut Painter<'_>) {
    let t = clock::C3;
    let x = layout::c3::PAD_X;
    let parts = resolve(ui);
    let both = (parts.time && parts.date).then(|| fit(ui, &t, weight::TEXT));
    if parts.time {
        let look = Look::text(t.size, t.color).tracking(t.tracking);
        let slack = both.as_ref().map_or(0.0, |fit| fit.slack);
        ui.number(p, &ui.now.clock.hm(), x - slack, t.y, look);
    }
    if parts.date {
        let (y, size) =
            both.as_ref().map_or((clock::c3::DATE_ONLY_Y, t.date_size), |fit| (t.date_y, fit.date_size));
        ui.text(p, &date_text(ui), x + 2.0, y, Look::text(size, t.color));
    }
    // 시각 줄은 기기 상태가 바로 이어지므로 비어 있는 아랫줄에 둔다.
    if ui.now.recording {
        let left = both.map_or(0.0, |fit| fit.width + t.rec_gap);
        recording::draw(ui, Point::new(x + left, t.rec_y), false, p);
    }
}

fn draw_compact(ui: &Ui<'_>, p: &mut Painter<'_>) {
    let t = clock::C4;
    let x = clock::c4::X;
    let time = |p: &mut Painter<'_>, x: f32, y: f32, size: f32| {
        ui.number(p, &ui.now.clock.hm(), x, y, Look::value(size, t.color).tracking(t.tracking));
    };
    let date = |p: &mut Painter<'_>, y: f32, size: f32| {
        ui.text(p, &date_text(ui), x, y, Look::text(size, t.color));
    };
    // 하나만 보이면 크게 적는다.
    match resolve(ui) {
        Parts { time: true, date: true } => {
            let fit = fit(ui, &t, weight::VALUE);
            time(p, x - fit.slack, t.y, t.size);
            date(p, t.date_y, fit.date_size);
        }
        Parts { time: true, date: false } => time(p, x, clock::c4::Y_ALONE, clock::c4::SIZE_ALONE),
        Parts { time: false, date: true } => date(p, clock::c4::DATE_YALONE, clock::c4::DATE_SIZE_ALONE),
        Parts { time: false, date: false } => {}
    }
    if ui.now.recording {
        recording::draw(ui, Point::new(compact_recording_x(ui), t.rec_y), false, p);
    }
}

/// C4 에서 시각과 날짜가 끝나는 x. 옆 글자는 여기서 시작한다.
pub fn compact_end(ui: &Ui<'_>) -> f32 {
    let width = match resolve(ui) {
        Parts { time: true, date: true } => fit(ui, &clock::C4, weight::VALUE).width,
        Parts { time: true, date: false } => {
            let text = ui.now.clock.hm();
            let tracking = clock::C4.tracking * (text.len() - 1) as f32;
            ui.number_width(&text, clock::c4::SIZE_ALONE, weight::VALUE) + tracking
        }
        Parts { time: false, date: true } => {
            ui.text_width(&date_text(ui), clock::c4::DATE_SIZE_ALONE, weight::TEXT)
        }
        Parts { time: false, date: false } => 0.0,
    };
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

    /// 날짜가 시각과 같은 폭이고, 분이 바뀌어도 둘 다 움직이지 않는다.
    #[test]
    fn time_and_date_share_both_edges() {
        let (mut now, fonts) = (snapshot(1), fonts());
        for (device, t, time_weight) in
            [(Device::C3, clock::C3, weight::TEXT), (Device::C4, clock::C4, weight::VALUE)]
        {
            let mut seen = Vec::new();
            for minute in [0, 11, 48] {
                now.clock.minute = minute;
                let ui = ui(&now, device, 0.0, &fonts);
                let fit = fit(&ui, &t, time_weight);
                let date = ui.text_width(&date_text(&ui), fit.date_size, weight::TEXT);
                assert!((date - fit.width).abs() < 0.5, "{device:?} {date} {}", fit.width);
                seen.push((fit.slack, fit.date_size));
            }
            assert!(seen.windows(2).all(|pair| pair[0] == pair[1]));
        }
    }

    #[test]
    fn nothing_shown_takes_no_width() {
        let fonts = fonts();
        let end = |mode| compact_end(&ui(&snapshot(mode), Device::C4, 0.0, &fonts));
        assert_eq!(end(0), clock::c4::X);
        assert!(end(2) > end(1));
    }
}
