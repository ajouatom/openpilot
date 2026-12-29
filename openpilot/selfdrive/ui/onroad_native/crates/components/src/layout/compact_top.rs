//! C4 위쪽 글자 두 줄의 자리. 시각이 끝나는 곳에서 시작해 제한속도 앞에서 멈춘다.
//!
//! 첫 줄은 CPU · SR, 둘째 줄은 eGPU · Jetson 과 남는 폭의 비전 상태 · 분기 배지 · NAVI · 길 이름이다.
//! 녹화 중이면 둘째 줄의 오른쪽 끝을 녹화 표시에 내준다.

use super::{Row, row};
use crate::status::compute_badge::{self, Badge};
use crate::status::{clock, recording};
use crate::tokens::font::weight;
use crate::tokens::{clock as clock_tokens, compute_badge as badge_tokens, device_status, link_status};
use crate::{FittedLines, Look, Ui};

/// 이보다 좁으면 둘째 줄 글자를 적지 않는다.
const MIN_LINE: f32 = 40.0;

/// 연산 장치 배지. 왼쪽 끝은 [`CompactTop::start`]다.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CompactBadge {
    pub badge: Badge,
    /// 점을 뺀 글자의 폭
    pub width: f32,
}

/// 둘째 줄에 남는 폭을 쓰는 글자.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CompactLine {
    pub text: Row,
    pub x: f32,
    pub max_width: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CompactTop {
    /// 두 줄이 시작하는 x
    pub start: f32,
    pub badge: Option<CompactBadge>,
    pub line: Option<CompactLine>,
}

impl CompactBadge {
    /// 자리가 좁으면 둘로 나뉜다.
    pub fn lines<'t>(&'t self, ui: &Ui<'_>) -> FittedLines<'t> {
        let t = badge_tokens::C4;
        ui.fit_lines(&self.badge.label, &Look::text(t.size, self.badge.color).within(self.width), t.size).1
    }
}

/// C4 에서 녹화 표시가 시작하는 x.
pub fn recording_x(ui: &Ui<'_>) -> f32 {
    ui.width() - link_status::c4::RIGHT_INSET - recording::width(ui)
}

impl CompactTop {
    pub fn new(ui: &Ui<'_>) -> Self {
        let end = clock::compact_end(ui);
        // 시각과 날짜를 모두 끄면 그 자리에서 시작한다.
        let start = if end > clock_tokens::c4::X { end + device_status::c4::CLOCK_GAP } else { end };
        let limit = match ui.now.recording {
            true => recording_x(ui) - clock_tokens::C4.rec_gap,
            false => ui.width() - link_status::c4::RIGHT_INSET,
        };
        let text_x = badge_tokens::c4::TEXT_X;
        let badge =
            compute_badge::resolve(ui).map(|badge| CompactBadge { badge, width: limit - start - text_x });
        let x = match &badge {
            None => start,
            // 두 줄이 되면 옆자리까지 모두 쓴다.
            Some(badge) if badge.lines(ui).second.is_some() => limit,
            Some(CompactBadge { badge, .. }) => {
                let width = ui.text_width(&badge.label, badge_tokens::C4.size, weight::TEXT);
                start + text_x + width + link_status::C4.gap
            }
        };
        let text = second_row(ui);
        let max_width = limit - x;
        let line = (!text.is_empty() && max_width > MIN_LINE).then_some(CompactLine { text, x, max_width });
        Self { start, badge, line }
    }
}

/// 비전 상태 · 분기 배지 · NAVI · 길 이름 가운데 있는 것만 잇는다.
fn second_row(ui: &Ui<'_>) -> Row {
    let navigation = &ui.now.navigation;
    let vision = ui.now.vision.as_ref().filter(|_| ui.now.settings.share_data);
    let vision = vision.map_or(["", ""], |vision| match vision.state.as_str() {
        "" => ["VIS ", "ON"],
        state => ["VIS ", state],
    });
    let items =
        [vision, [navigation.junction.as_str(), ""], [navigation.source.as_str(), ""], [road_name(ui), ""]];
    let shown = items.into_iter().filter(|item| !item[0].is_empty());
    row(shown.enumerate().flat_map(|(i, [head, tail])| [if i > 0 { "  " } else { "" }, head, tail]))
}

/// 길 이름은 자세한 정보를 켰을 때만 보인다.
fn road_name<'a>(ui: &Ui<'a>) -> &'a str {
    let navigation = &ui.now.navigation;
    let name = match navigation.road_name.as_str() {
        "" => navigation.turn.as_ref().map_or("", |turn| &turn.road_name),
        name => name,
    };
    // `route=` 로 시작하는 것은 길 이름이 아니라 내부 표시다.
    if ui.now.settings.show_debug_ui && !name.starts_with("route=") { name } else { "" }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ui::testing::{fonts, ui};
    use model::{Compute, ComputeState, Device, UiSnapshot, Vision};

    fn top(change: impl FnOnce(&mut UiSnapshot)) -> CompactTop {
        let mut now = UiSnapshot::default();
        change(&mut now);
        CompactTop::new(&ui(&now, Device::C4, 0.0, &fonts()))
    }

    #[test]
    fn the_second_row_joins_only_what_is_known() {
        assert_eq!(top(|_| ()).line, None);
        let line = top(|now| {
            now.vision = Some(Vision::default());
            now.settings.share_data = true;
            now.navigation.source = "NAVI".into();
            now.navigation.road_name = "세종대로".into();
        });
        assert_eq!(line.line.unwrap().text.as_str(), "VIS ON  NAVI  세종대로");
        let hidden = top(|now| {
            now.vision = Some(Vision::default());
            now.navigation.road_name = "route=3".into();
        });
        assert_eq!(hidden.line, None);
    }

    #[test]
    fn the_rows_take_the_place_of_a_hidden_clock() {
        let start = |mode| top(|now| now.settings.show_date_time = mode).start;
        assert_eq!(start(0), clock_tokens::c4::X);
        assert!(start(1) > start(0) + device_status::c4::CLOCK_GAP);
    }

    #[test]
    fn recording_takes_the_end_of_the_second_row() {
        let line = |recording| {
            let top = top(|now| {
                now.recording = recording;
                now.navigation.source = "NAVI".into();
            });
            top.line.unwrap()
        };
        let (still, on) = (line(false), line(true));
        assert_eq!(still.x, on.x);
        assert!(on.max_width > MIN_LINE && on.max_width < still.max_width - 40.0);
    }

    #[test]
    fn a_long_badge_takes_the_whole_row() {
        let with_badge = |label: &str| {
            top(|now| {
                now.compute = Some(Compute { label: label.into(), state: ComputeState::Loading });
                now.navigation.source = "NAVI".into();
            })
        };
        let short = with_badge("eGPU");
        assert!(short.line.unwrap().x > short.start);
        let long = with_badge("Jetson 업데이트 다운로드 중 44% 다시 시작하지 마세요");
        assert!(long.badge.is_some() && long.line.is_none());
    }
}
