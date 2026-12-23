//! 외부 연산 장치(eGPU · Jetson)의 상태. 색을 못 봐도 알 수 있게 점의 모양도 함께 달라진다.

use core::f32::consts::{FRAC_PI_2, PI};

use model::{AlertSize, ComputeState};
use scene::{Cap, Painter, Point, Rgba};

use crate::layout::{CarrotCorner, CompactTop, Row, row};
use crate::tokens::font::weight;
use crate::tokens::{alert, auto_signal, compute_badge, layout, outline};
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
    pub fn draw(&mut self, ui: &Ui<'_>, p: &mut Painter<'_>) {
        if !ui.is_c3() {
            draw_compact(ui, p);
        } else if let Some((badge, shown)) = self.shown.follow(ui, resolve(ui)) {
            draw_wide(ui, badge, &mut p.faded(shown.presence()));
        }
    }
}

/// C3: 당근 바로 아래. 짧으면 당근 가운데에 맞추고 길면 오른쪽 끝에서 왼쪽으로 늘어난다.
fn draw_wide(ui: &Ui<'_>, badge: &Badge, p: &mut Painter<'_>) {
    let t = compute_badge::C3;
    let (dot_gap, max_width) = (compute_badge::c3::DOT_GAP, compute_badge::c3::MAX_WIDTH);
    let right = ui.width() - layout::c3::PAD_X;
    let lead = t.dot * 2.0 + dot_gap;
    let (room, lines) = match center_text_half(ui) {
        None => (max_width, ui.fit_lines(&badge.label, max_width - lead, t.size, t.size).1),
        // 가운데 경고 문구가 먼저다.
        Some(busy) => (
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
    draw_lines(ui, lines, x, Look::text(t.size, badge.color).right(), p);
    let dot = Point::new(x - line_width(lines.first) - dot_gap - t.dot, t.y - t.size * 0.36);
    draw_dot(ui, badge, dot, p);
}

fn draw_compact(ui: &Ui<'_>, p: &mut Painter<'_>) {
    let top = CompactTop::new(ui);
    let Some(place) = &top.badge else { return };
    let look = Look::text(compute_badge::C4.size, place.badge.color).within(place.width);
    draw_lines(ui, place.lines(ui), top.start + compute_badge::c4::TEXT_X, look, p);
    let dot = Point::new(top.start + compute_badge::c4::DOT_X, compute_badge::c4::DOT_Y);
    draw_dot(ui, &place.badge, dot, p);
}

fn draw_lines(ui: &Ui<'_>, lines: FittedLines<'_>, x: f32, look: Look, p: &mut Painter<'_>) {
    let t = compute_badge::get(ui.device);
    for (line, y) in lines.iter().zip([t.y, t.y + t.line_height]) {
        ui.text(p, line, x, y, look);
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

/// 화면 가운데 경고·안내 문구가 차지하는 반폭.
fn center_text_half(ui: &Ui<'_>) -> Option<f32> {
    let half = |text: &str, size: f32, weight: u16| ui.text_width(text, size, weight) / 2.0;
    let half = if let Some(shown) = &ui.now.drive.alert {
        let t = alert::C3;
        let (first, second) = ui.alert_text(shown);
        match shown.size == AlertSize::Mid {
            true => {
                half(first, alert::c3::MID_SIZE, weight::VALUE).max(half(second, t.sub_size, weight::TEXT))
            }
            false => half(first, t.small_size, weight::VALUE),
        }
    } else {
        let indicator = ui.now.navigation.indicator.as_ref()?;
        let t = auto_signal::C3;
        half(&indicator.text1, t.size, weight::VALUE).max(half(&indicator.text2, t.sub_size, weight::TEXT))
            + 40.0
    };
    (half > 0.0).then_some(half)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ui::testing::{fonts, ui};
    use model::{Alert, Compute, Device, UiSnapshot};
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
    fn a_wide_alert_keeps_its_place() {
        let fonts = fonts();
        let count = |text: &str| {
            let mut now = snapshot("Jetson 업데이트 다운로드 중 44%", ComputeState::Loading);
            now.drive.alert = Some(Alert { text1: text.into(), size: AlertSize::Mid, ..Alert::default() });
            let mut scene = Scene::default();
            let ui = ui(&now, Device::C3, 0.0, &fonts);
            ComputeBadge::default().draw(&ui, &mut Painter::new(&mut scene));
            scene.items.len()
        };
        assert!(count("") > 0);
        assert_eq!(count("전방을 주시하고 핸들을 잡으세요"), 0);
    }
}
