//! 디버그 그래프의 자리. 알림 카드가 쓰는 자리와 겹치면 그래프가 물러난다.

use model::Device;
use scene::Rect;

use super::NoticeCards;
use crate::state::is_full_alert;
use crate::tokens::font::{c3, c4, weight};
use crate::tokens::layout::c3::PAD_X;
use crate::{PlotWords, Ui, road};

/// 날짜와 분기 배지 사이의 왼쪽. 가운데 차로와 앞차를 비켜 간다.
const C3: Rect = Rect::new(PAD_X, 250.0, 636.0, 298.0);
/// 앞차 거리의 오른쪽. 회전 안내가 없으면 비어 있다.
const C4: Rect = Rect::new(292.0, 141.0, 174.0, 90.0);
/// 회전 안내가 있으면 그 위. 앞차 거리보다 높고 화살표와 DM 의 왼쪽이다
const C4_RAISED: Rect = Rect::new(250.0, 80.0, 161.0, 90.0);

/// 값이 차지하는 칸. 다섯 자리를 넘는 값은 소수점 아래를 줄인다.
const WIDEST_VALUE: &str = "-0.00";

/// 그래프 하나가 놓이는 자리. 왼쪽에 곡선, 오른쪽에 지금 값과 이름이 온다.
#[derive(Clone, Debug, PartialEq)]
pub struct PlotBlock {
    pub words: &'static PlotWords,
    /// 글자까지 모두 넣은 자리
    pub area: Rect,
    pub curve: Rect,
    /// 모든 글자의 크기
    pub size: f32,
    /// 값의 오른쪽 끝
    pub value_right: f32,
    /// 이름의 왼쪽 끝
    pub name_x: f32,
}

impl PlotBlock {
    pub(super) fn new(ui: &Ui<'_>, cards: &NoticeCards) -> Option<Self> {
        let words = ui.words.plot(ui.now.plot?.mode)?;
        let area = match ui.device {
            Device::C3 => C3,
            Device::C4 if is_turning(ui) => C4_RAISED,
            Device::C4 => C4,
        };
        is_free(ui, cards, area).then(|| Self::within(ui, words, area))
    }

    fn within(ui: &Ui<'_>, words: &'static PlotWords, area: Rect) -> Self {
        // `apart`는 지금 값의 점과 숫자 사이다.
        let (size, head, foot, gap, apart) = match ui.device {
            Device::C3 => (c3::TAG, 56.0, 48.0, 14.0, 28.0),
            Device::C4 => (c4::TAG, 20.0, 18.0, 5.0, 8.0),
        };
        let names = words.lines.iter().map(|name| ui.text_width(name, size, weight::TEXT));
        let name_x = area.right() - names.fold(0.0, f32::max);
        let value_right = name_x - gap;
        let right = value_right - ui.number_width(WIDEST_VALUE, size, weight::VALUE) - apart;
        let curve = Rect::new(area.x, area.y + head, right - area.x, area.h - head - foot);
        Self { words, area, curve, size, value_right, name_x }
    }
}

fn is_turning(ui: &Ui<'_>) -> bool {
    ui.now.navigation.turn.as_ref().is_some_and(|turn| turn.turn_distance > 0.0)
}

/// 먼저 보여야 하는 것이 이 자리에 없는지.
fn is_free(ui: &Ui<'_>, cards: &NoticeCards, area: Rect) -> bool {
    if ui.covered > area.y {
        return false;
    }
    // 전체 화면 경고와, 좁은 C4 의 큰 카드에는 자리를 다 내준다.
    if cards.is_above && (!ui.is_c3() || is_full_alert(ui.now)) {
        return false;
    }
    if cards.rects.iter().any(|card| card.overlaps(&area)) {
        return false;
    }
    // 정차 유지 문구는 앞차를 따라다녀 올려 둔 그래프와 부딪힌다.
    ui.is_c3() || area == C4 || road::phase_label::resolve(ui).is_none()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layout::{Layout, Memory, NoticeMemory};
    use crate::tokens::{driver_monitor, junction_badge, layout, turn_guide};
    use crate::ui::testing::{fonts, ui};
    use crate::{Ambient, Words};
    use model::{Alert, AlertSize, Indicator, PlotSample, TurnGuide, UiSnapshot};

    fn plotting(mode: i32) -> UiSnapshot {
        let mut now = UiSnapshot::default();
        now.drive.started = true;
        now.plot = Some(PlotSample { mode, ..PlotSample::default() });
        now
    }

    fn layout_of(now: &UiSnapshot, device: Device) -> Layout {
        Layout::new(&ui(now, device, 0.0, &fonts()), &mut Memory::default())
    }

    fn turning(mode: i32) -> UiSnapshot {
        let mut now = plotting(mode);
        now.navigation.turn = Some(TurnGuide { turn: 2, turn_distance: 1890.0, ..TurnGuide::default() });
        now
    }

    #[test]
    fn a_graph_that_is_off_takes_no_place() {
        for device in [Device::C3, Device::C4] {
            assert_eq!(layout_of(&UiSnapshot::default(), device).plot, None);
            assert_eq!(layout_of(&plotting(0), device).plot, None);
            assert_eq!(layout_of(&plotting(9), device).plot, None);
        }
    }

    #[test]
    fn every_title_and_name_fits_in_every_language() {
        let fonts = fonts();
        for language in ["ko", "en", "zh-CHS", "zh-CHT"] {
            for (device, turn) in [(Device::C3, false), (Device::C4, false), (Device::C4, true)] {
                for mode in 1..=8 {
                    let now = if turn { turning(mode) } else { plotting(mode) };
                    let words = Words::for_language(language);
                    let ui = Ui::new(&now, device, 0.0, Ambient::default(), words, &fonts);
                    let block =
                        PlotBlock::new(&ui, &NoticeCards::new(&ui, &mut NoticeMemory::default())).unwrap();
                    let scale = ui.number_width("000", block.size, weight::TEXT);
                    let title = ui.text_width(block.words.title, block.size, weight::TEXT);
                    assert!(title + scale < block.area.w, "{language} {device:?} {mode}: {title}");
                    let least = if ui.is_c3() { 280.0 } else { 40.0 };
                    assert!(block.curve.w > least, "{language} {device:?} {mode}: {}", block.curve.w);
                }
            }
        }
    }

    #[test]
    fn the_graph_stands_clear_of_everything_else() {
        let fonts = fonts();
        for (device, now) in [(Device::C3, turning(1)), (Device::C4, turning(1)), (Device::C4, plotting(1))] {
            let layout = layout_of(&now, device);
            let area = layout.plot.as_ref().unwrap().area;
            for other in layout.speed.areas(&ui(&now, device, 0.0, &fonts)) {
                assert!(!area.overlaps(&other), "{device:?} {other:?}");
            }
        }
        let junction = junction_badge::C3;
        let top = layout::c3::HEIGHT - layout::c3::BOTTOM - junction.lift - junction.size * 0.75;
        assert!(C3.bottom() < top);
        // C4 의 오른쪽 위에는 제한속도와 DM 이, 아래에는 회전 안내가 있다.
        let c4 = turn_guide::C4;
        let width = layout::c4::CONTENT_WIDTH;
        let glyph = width - turn_guide::c4::INSET_X - c4.glyph / 2.0;
        let monitor = width - driver_monitor::c4::INSET_X - driver_monitor::C4.radius;
        assert!(C4_RAISED.right() < glyph.min(monitor));
        assert!(C4_RAISED.bottom() < turn_guide::c4::DISTANCE_Y - c4.distance_size * 0.75);
        const { assert!(C4.y > driver_monitor::c4::Y + driver_monitor::C4.radius) };
        assert!(C4.right() < width && C4.bottom() < layout::c4::HEIGHT);
    }

    #[test]
    fn alerts_and_notices_come_first() {
        let shown = |now: &UiSnapshot, device| layout_of(now, device).plot.is_some();
        let mut now = plotting(1);
        let alert = |text: &str, size| Some(Alert { text1: text.into(), size, ..Alert::default() });
        now.drive.alert = alert("짧게", AlertSize::Small);
        assert!(shown(&now, Device::C3), "가운데의 짧은 문구는 왼쪽 그래프에 닿지 않는다");
        assert!(!shown(&now, Device::C4));
        now.drive.alert = alert("전방 주시가 필요합니다 핸들을 잡으세요", AlertSize::Mid);
        now.drive.alert.as_mut().unwrap().text2 = "두 줄이면 그래프까지 내려온다".into();
        assert!(!shown(&now, Device::C3));
        now.drive.alert = alert("즉시 핸들을 잡으세요", AlertSize::Full);
        assert!(!shown(&now, Device::C3));

        let mut now = turning(1);
        let text = "우 · ATC 차선변경 · 점등 확인 · 주변을 확인하세요";
        now.navigation.indicator = Some(Indicator { text1: text.into(), ..Indicator::default() });
        assert!(!shown(&now, Device::C3) && !shown(&now, Device::C4));
        now.navigation.turn = None;
        assert!(shown(&now, Device::C4), "아래쪽 자리는 안내와 떨어져 있다");
    }
}
