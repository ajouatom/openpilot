//! 외부 연산 장치(eGPU · Jetson)의 상태. 색을 못 봐도 알 수 있게 점의 모양도 함께 달라진다.

use core::f32::consts::{FRAC_PI_2, PI};

use model::ComputeState;
use scene::{Cap, Painter, Point, Rgba};

use crate::layout::{CarrotCorner, CompactTop, Layout, Row, row};
use crate::tokens::font::weight;
use crate::tokens::{compute_badge, layout, outline};
use crate::{FittedLines, Look, Stay, Ui};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Badge {
    pub label: Row,
    pub state: ComputeState,
    pub color: Rgba,
}

pub fn resolve(ui: &Ui<'_>) -> Option<Badge> {
    let compute = ui.now.compute.as_ref()?;
    let t = compute_badge::get(ui.device);
    // 장치가 따로 적은 말이 있으면 그대로 두고, 이름뿐이면 할 일을 붙인다.
    let label = match (compute.label.as_str(), compute.state) {
        ("eGPU", ComputeState::CompilePending) => "eGPU REBOOT",
        ("eGPU", ComputeState::Error) => "eGPU ERROR",
        (label, _) => label,
    };
    let color = match compute.state {
        ComputeState::Active | ComputeState::Ready if label == "jetSON" || label == "jetSON READY" => {
            Rgba::hex(0x52F29A)
        }
        ComputeState::Active => t.active,
        ComputeState::Ready => t.ready,
        ComputeState::Loading | ComputeState::CompilePending | ComputeState::NotCompiled => t.busy,
        ComputeState::Error => t.error,
    };
    Some(Badge { label: row([label]), state: compute.state, color })
}

#[derive(Debug, Default)]
pub struct ComputeBadge {
    shown: Stay<Badge>,
}

impl ComputeBadge {
    pub fn draw(&mut self, ui: &Ui<'_>, layout: &Layout, p: &mut Painter<'_>) {
        if let Some(top) = &layout.compact_top {
            draw_compact(ui, top, p);
        } else if let Some((badge, shown)) = self.shown.follow(ui, resolve(ui)) {
            draw_wide(ui, badge, layout.cards.small_half, &mut p.faded(shown.presence()));
        }
    }
}

/// 좁은 화면에서 가운데로 남겨 두는 반폭
const CENTER_HALF: f32 = 240.0;

/// C3: 당근 바로 아래. 짧으면 당근 가운데에 맞추고 길면 오른쪽 끝에서 왼쪽으로 늘어난다. `busy`는 가운데 알림 카드의 반폭이다.
fn draw_wide(ui: &Ui<'_>, badge: &Badge, busy: f32, p: &mut Painter<'_>) {
    let t = compute_badge::C3;
    let (dot_gap, max_width) = (compute_badge::c3::DOT_GAP, compute_badge::c3::MAX_WIDTH);
    let right = ui.width() - layout::c3::PAD_X;
    let lead = t.dot * 2.0 + dot_gap;
    // 좁은 화면에서는 가운데 신호등과 앞차를 비켜 간다.
    let max_width = match ui.is_tight() {
        true => max_width.min(right - (ui.width() / 2.0 + CENTER_HALF)),
        false => max_width,
    };
    let (room, lines) = match busy > 0.0 {
        false => {
            let look = Look::text(t.size, badge.color).within(max_width - lead);
            (max_width, ui.fit_lines(&badge.label, &look, t.size).1)
        }
        // 알림 카드가 먼저다.
        true => (
            max_width.min(right - (ui.width() / 2.0 + busy + 40.0)),
            FittedLines { first: &badge.label, second: None },
        ),
    };
    let line_width = |line: &str| ui.text_width(line, t.size, weight::TEXT);
    let width = lines.iter().map(line_width).fold(0.0, f32::max) + lead;
    if width > room {
        return;
    }
    let x = (CarrotCorner::new(ui).x + width / 2.0).min(right);
    draw_lines(ui, badge, lines, x, Look::text(t.size, badge.color).right(), p);
    let dot = Point::new(x - line_width(lines.first) - dot_gap - t.dot, t.y - t.size * 0.36);
    draw_dot(ui, badge, dot, p);
}

fn draw_compact(ui: &Ui<'_>, top: &CompactTop, p: &mut Painter<'_>) {
    let Some(place) = &top.badge else { return };
    let look = Look::text(compute_badge::C4.size, place.badge.color).within(place.width);
    draw_lines(ui, &place.badge, place.lines(ui), top.start + compute_badge::c4::TEXT_X, look, p);
    let dot = Point::new(top.start + compute_badge::c4::DOT_X, compute_badge::c4::DOT_Y);
    draw_dot(ui, &place.badge, dot, p);
}

fn draw_lines(ui: &Ui<'_>, badge: &Badge, lines: FittedLines<'_>, x: f32, look: Look, p: &mut Painter<'_>) {
    let t = compute_badge::get(ui.device);
    for (line, y) in lines.iter().zip([t.y, t.y + t.line_height]) {
        if badge.state == ComputeState::Error {
            ui.badge(p, line, x, y, look);
        } else {
            ui.text(p, line, x, y, look);
        }
    }
}

/// 채운 점은 일하는 중이나 오류, 덜 닫힌 고리는 준비 중, 고리는 준비됨이나 할 일 남음.
fn draw_dot(ui: &Ui<'_>, badge: &Badge, at: Point, p: &mut Painter<'_>) {
    let r = compute_badge::get(ui.device).dot;
    p.fill_circle(at, r + ui.outline_width(r * 3.0), ui.outline_color(outline::ALPHA));
    let width = r * 0.5;
    match badge.state {
        ComputeState::Active | ComputeState::Error => p.fill_circle(at, r, badge.color),
        ComputeState::Loading => {
            // 구운 그림은 px 격자에 놓이므로 남는 자리는 그림 안에서 옮긴다.
            let origin = Point::new(at.x.floor(), at.y.floor());
            let (x, y) = (at.x - origin.x, at.y - origin.y);
            p.icon(origin, badge.color, None, |icon| {
                icon.stroke(width, Cap::Butt, |path| path.arc(x, y, r - width / 2.0, -FRAC_PI_2, PI * 1.5));
            });
        }
        ComputeState::Ready | ComputeState::CompilePending | ComputeState::NotCompiled => {
            p.stroke_circle(at, r - width / 2.0, width, badge.color);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layout::Memory;
    use crate::ui::testing::{fonts, ui};
    use model::{Compute, Device, Indicator, UiSnapshot};
    use scene::Scene;

    fn snapshot(label: &str, state: ComputeState) -> UiSnapshot {
        UiSnapshot { compute: Some(Compute { label: label.into(), state }), ..UiSnapshot::default() }
    }

    #[test]
    fn the_plain_name_tells_what_to_do() {
        let fonts = fonts();
        let t = compute_badge::C3;
        for (label, state, text, color) in [
            ("eGPU", ComputeState::CompilePending, "eGPU REBOOT", t.busy),
            ("eGPU", ComputeState::Error, "eGPU ERROR", t.error),
            ("eGPU", ComputeState::NotCompiled, "eGPU", t.busy),
            ("eGPU", ComputeState::Active, "eGPU", t.active),
            ("eGPU FILE", ComputeState::Error, "eGPU FILE", t.error),
            ("jetSON ERROR", ComputeState::Error, "jetSON ERROR", t.error),
        ] {
            let badge = resolve(&ui(&snapshot(label, state), Device::C3, 0.0, &fonts)).unwrap();
            assert_eq!((badge.label.as_str(), badge.color), (text, color));
        }
    }

    #[test]
    fn only_connected_jetson_is_green() {
        let fonts = fonts();
        for device in [Device::C3, Device::C4] {
            let t = compute_badge::get(device);
            for (label, state, expected) in [
                ("jetSON", ComputeState::Active, Rgba::hex(0x52F29A)),
                ("jetSON READY", ComputeState::Ready, Rgba::hex(0x52F29A)),
                ("jetSON HOT", ComputeState::Loading, t.busy),
                ("jetSON ERROR", ComputeState::Error, t.error),
                ("eGPU", ComputeState::Active, t.active),
            ] {
                let badge = resolve(&ui(&snapshot(label, state), device, 0.0, &fonts)).unwrap();
                assert_eq!(badge.color, expected);
            }
        }
    }

    #[test]
    fn a_wide_card_keeps_its_place() {
        let fonts = fonts();
        let count = |text: &str| {
            let mut now = snapshot("Jetson 업데이트 다운로드 중 44%", ComputeState::Loading);
            now.navigation.indicator = Some(Indicator { text1: text.into(), ..Indicator::default() });
            let mut scene = Scene::default();
            let ui = ui(&now, Device::C3, 0.0, &fonts);
            let layout = Layout::new(&ui, &mut Memory::default());
            ComputeBadge::default().draw(&ui, &layout, &mut Painter::new(&mut scene));
            scene.items.len()
        };
        assert!(count("") > 0);
        assert_eq!(count("우 · ATC 차선변경 · 점등 확인 · 주변을 확인하세요"), 0);
    }
}
