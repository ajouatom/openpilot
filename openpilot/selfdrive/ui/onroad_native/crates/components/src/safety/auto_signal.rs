//! 자동 방향지시등 안내. 당근이 방향지시등을 켜려 할 때 준비·요청·확인·종료를 작은 카드로 알린다.

use model::IndicatorStatus;
use scene::{Painter, Rgba};

use super::figures::CardFigure;
use super::notice_card;
use crate::Ui;
use crate::layout::NoticeMemory;
use crate::tokens::auto_signal;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Notice<'t> {
    pub title: &'t str,
    pub detail: &'t str,
    pub figure: Option<CardFigure>,
    pub color: Rgba,
}

/// 어느 한 줄만 있어도 보인다.
pub fn resolve<'t>(ui: &Ui<'t>) -> Option<Notice<'t>> {
    let now = ui.now.navigation.indicator.as_ref()?;
    let (title, detail) = match (now.text1.as_str(), now.text2.as_str()) {
        ("", "") => return None,
        ("", second) => (second, ""),
        words => words,
    };
    let t = auto_signal::get(ui.device);
    let color = match now.status {
        IndicatorStatus::Pending => t.color,
        IndicatorStatus::Confirmed => t.confirmed,
        IndicatorStatus::Ended => t.ended,
    };
    Some(Notice { title, detail, figure: arrow(&now.text1), color })
}

/// 방향이 문구에만 있으면 놓치기 쉬워 가려는 쪽에 꺾쇠를 붙인다.
fn arrow(text: &str) -> Option<CardFigure> {
    if text.starts_with("좌 ·") {
        return Some(CardFigure::Left);
    }
    if text.starts_with("우 ·") {
        return Some(CardFigure::Right);
    }
    let has = |hangul: char, word: &str, hanja: char| {
        text.contains([hangul, hanja])
            || text.as_bytes().windows(word.len()).any(|part| part.eq_ignore_ascii_case(word.as_bytes()))
    };
    if has('좌', "left", '左') {
        Some(CardFigure::Left)
    } else if has('우', "right", '右') {
        Some(CardFigure::Right)
    } else {
        None
    }
}

pub fn draw(ui: &Ui<'_>, memory: &NoticeMemory, p: &mut Painter<'_>) {
    if let Some((card, pose)) = memory.signal() {
        notice_card::draw(ui, card, pose, p);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ui::testing::{fonts, ui};
    use model::{Device, Indicator, UiSnapshot};

    #[test]
    fn the_first_word_decides_the_arrow() {
        for (text, expected) in [
            ("좌 · ATC 차선변경 · 준비", Some(CardFigure::Left)),
            // 뒤에 반대쪽 낱말이 있어도 앞의 방향을 따른다.
            ("우 · 좌측 차량 대기", Some(CardFigure::Right)),
            ("Turn LEFT", Some(CardFigure::Left)),
            ("right lane", Some(CardFigure::Right)),
            ("右转", Some(CardFigure::Right)),
            ("차선변경 종료", None),
        ] {
            assert_eq!(arrow(text), expected, "{text}");
        }
    }

    #[test]
    fn either_line_is_enough_and_colors_follow_the_status() {
        let (fonts, t) = (fonts(), auto_signal::C3);
        for (text1, text2, status, expected) in [
            ("우 · 준비", "대기", IndicatorStatus::Pending, Some(("우 · 준비", "대기", t.color))),
            ("우 · 확인", "", IndicatorStatus::Confirmed, Some(("우 · 확인", "", t.confirmed))),
            ("", "차량 램프 OFF", IndicatorStatus::Ended, Some(("차량 램프 OFF", "", t.ended))),
            ("", "", IndicatorStatus::Pending, None),
        ] {
            for device in [Device::C3, Device::C4] {
                let mut now = UiSnapshot::default();
                now.navigation.indicator =
                    Some(Indicator { text1: text1.into(), text2: text2.into(), status });
                let shown = resolve(&ui(&now, device, 0.0, &fonts));
                assert_eq!(shown.map(|notice| (notice.title, notice.detail, notice.color)), expected);
            }
        }
    }
}
