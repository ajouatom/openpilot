//! 자동 방향지시등 안내. 당근이 방향지시등을 켜려 할 때 준비·요청·확인·종료를 두 줄로 알린다.

use model::{Device, Indicator, IndicatorStatus};
use scene::{Painter, Point, Rgba};

use crate::layout::{Layout, Row, row};
use crate::tokens::auto_signal;
use crate::{Look, Stay, Ui};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Notice {
    pub title: Row,
    pub detail: Row,
    pub title_color: Rgba,
}

/// C3 는 어느 한 줄만 있어도, C4 는 첫 줄이 있을 때만 보인다.
pub fn resolve(ui: &Ui<'_>) -> Option<Notice> {
    let now = ui.now.navigation.indicator.as_ref()?;
    let is_empty = now.text1.is_empty() && (!ui.is_c3() || now.text2.is_empty());
    (!is_empty).then(|| Notice {
        title: title(now, ui.device),
        detail: row([now.text2.as_str()]),
        title_color: status_color(now.status, auto_signal::get(ui.device)),
    })
}

fn status_color(status: IndicatorStatus, t: &auto_signal::Tokens) -> Rgba {
    match status {
        IndicatorStatus::Pending => t.color,
        IndicatorStatus::Confirmed => t.confirmed,
        IndicatorStatus::Ended => t.ended,
    }
}

fn title(now: &Indicator, device: Device) -> Row {
    let text = now.text1.as_str();
    match arrow(text).filter(|_| device == Device::C3) {
        Some(Arrow::Left) => row(["‹  ", text]),
        Some(Arrow::Right) => row([text, "  ›"]),
        None => row([text]),
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Arrow {
    Left,
    Right,
}

/// 방향이 문구에만 있으면 놓치기 쉬워 글자 옆에 꺾쇠를 붙인다.
fn arrow(text: &str) -> Option<Arrow> {
    if text.starts_with("좌 ·") {
        return Some(Arrow::Left);
    }
    if text.starts_with("우 ·") {
        return Some(Arrow::Right);
    }
    let has = |hangul: char, word: &str, hanja: char| {
        text.contains([hangul, hanja])
            || text.as_bytes().windows(word.len()).any(|part| part.eq_ignore_ascii_case(word.as_bytes()))
    };
    if has('좌', "left", '左') {
        Some(Arrow::Left)
    } else if has('우', "right", '右') {
        Some(Arrow::Right)
    } else {
        None
    }
}

#[derive(Debug, Default)]
pub struct AutoSignal {
    shown: Stay<Notice>,
}

impl AutoSignal {
    pub fn draw(&mut self, ui: &Ui<'_>, layout: &Layout, p: &mut Painter<'_>) {
        let y = layout.top_text.indicator_y;
        let now = resolve(ui);
        if !ui.is_c3() {
            if let Some(notice) = now {
                draw_rows(ui, &notice, Point::new(auto_signal::c4::X, y), 1.0, p);
            }
            return;
        }
        let Some((notice, shown)) = self.shown.follow(ui, now) else { return };
        // 사라지는 글자가 새로 뜬 경고와 겹치지 않게 한다.
        if shown.on || ui.now.drive.alert.is_none() {
            draw_rows(ui, notice, Point::new(ui.width() / 2.0, y), shown.presence(), p);
        }
    }
}

fn draw_rows(ui: &Ui<'_>, notice: &Notice, at: Point, alpha: f32, p: &mut Painter<'_>) {
    let t = auto_signal::get(ui.device);
    let Point { x, y } = at;
    let place = |look: Look| look.centered().within(t.max_width).faded(alpha);
    ui.text(p, &notice.title, x, y, place(Look::value(t.size, notice.title_color)));
    if !notice.detail.is_empty() {
        ui.text(p, &notice.detail, x, y + t.line_gap, place(Look::text(t.sub_size, t.color)));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ui::testing::{fonts, ui};
    use model::UiSnapshot;

    fn notice(device: Device, text1: &str, text2: &str, status: IndicatorStatus) -> Option<Notice> {
        let mut now = UiSnapshot::default();
        now.navigation.indicator = Some(Indicator { text1: text1.into(), text2: text2.into(), status });
        resolve(&ui(&now, device, 0.0, &fonts()))
    }

    #[test]
    fn the_first_word_decides_the_arrow() {
        for (text, expected) in [
            ("좌 · ATC 차선변경 · 준비", Some(Arrow::Left)),
            // 뒤에 반대쪽 낱말이 있어도 앞의 방향을 따른다.
            ("우 · 좌측 차량 대기", Some(Arrow::Right)),
            ("Turn LEFT", Some(Arrow::Left)),
            ("right lane", Some(Arrow::Right)),
            ("右转", Some(Arrow::Right)),
            ("차선변경 종료", None),
        ] {
            assert_eq!(arrow(text), expected, "{text}");
        }
    }

    #[test]
    fn only_the_wide_screen_adds_the_arrow() {
        let title = |device| notice(device, "우 · 준비", "", IndicatorStatus::Pending).unwrap().title;
        assert_eq!(title(Device::C3).as_str(), "우 · 준비  ›");
        assert_eq!(title(Device::C4).as_str(), "우 · 준비");
    }

    #[test]
    fn colors_follow_the_status() {
        let t = auto_signal::C3;
        for (status, expected) in [
            (IndicatorStatus::Pending, t.color),
            (IndicatorStatus::Confirmed, t.confirmed),
            (IndicatorStatus::Ended, t.ended),
        ] {
            assert_eq!(notice(Device::C3, "우 · 준비", "", status).unwrap().title_color, expected);
        }
    }

    #[test]
    fn a_second_line_alone_shows_only_on_the_wide_screen() {
        let pending = IndicatorStatus::Pending;
        assert!(notice(Device::C3, "", "차량 램프 OFF", pending).is_some());
        assert!(notice(Device::C4, "", "차량 램프 OFF", pending).is_none());
        assert!(notice(Device::C3, "", "", pending).is_none());
    }
}
