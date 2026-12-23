//! 신호등. 카메라가 본 신호를 세 칸 신호등으로 그린다. 색을 구별하기 어려워도 켜진 자리로 읽힌다.

use model::{AssistAction, AssistColor, Signal, SignalAssist};
use scene::{Cap, IconBuilder, Painter, Point, Rect, Rgba};

use crate::layout::Layout;
use crate::state::TrafficSignal;
use crate::tokens::{color, traffic_light};
use crate::{Change, Ui};

/// 전체 높이 대비 렌즈 사이
const LENS_GAP: f32 = 0.29;
const SHADOW_ALPHA: f32 = 0.82;

/// 빨강, 노랑, 초록 가운데 켜진 렌즈. 신호를 못 보면 신호 보조가 하려는 동작을 대신 보여준다.
fn lit_lenses(state: &TrafficSignal) -> [bool; 3] {
    match (state.signal, state.assist) {
        _ if state.paused => [false; 3],
        (Signal::Red, _) => [true, false, false],
        (Signal::Green, _) => [false, false, true],
        (Signal::None, None) => [false; 3],
        (Signal::None, Some(assist)) => [
            assist.action == AssistAction::Stop,
            assist.action == AssistAction::Caution || assist.color == AssistColor::Amber,
            assist.action == AssistAction::Go,
        ],
    }
}

/// 테두리 색과 두께. 신호 보조가 있으면 그 색을 굵게 두르고, 지난 값이면 옅게 한다.
fn rim(assist: Option<SignalAssist>) -> (Rgba, f32) {
    let t = traffic_light::C3;
    let Some(assist) = assist else { return (t.rim.alpha(t.rim_alpha), t.rim_width) };
    let color = match assist.color {
        AssistColor::None => t.rim.alpha(t.assist_rim_alpha),
        AssistColor::Red => t.red,
        AssistColor::Green => t.green,
        AssistColor::Amber => t.amber,
    };
    (if assist.stale { color.faded(t.stale_alpha) } else { color }, t.assist_width)
}

#[derive(Debug, Default)]
pub struct TrafficLight {
    changed: Change<Signal>,
}

impl TrafficLight {
    pub fn draw(&mut self, ui: &Ui<'_>, layout: &Layout, p: &mut Painter<'_>) {
        let state = TrafficSignal::of(&ui.now.navigation);
        let fresh = self.changed.follow(ui, state.map(|state| state.signal));
        let (Some(state), Some(block)) = (state, &layout.guide) else { return };
        draw_change(p, state.signal, block.light, fresh);
        draw_body(p, block.light, rim(state.assist));
        draw_lenses(p, block.light, lit_lenses(&state));
        if state.paused {
            draw_pause(p, block.light);
        }
    }
}

/// 신호가 바뀐 순간만 켜진 렌즈 둘레가 빛난다.
fn draw_change(p: &mut Painter<'_>, signal: Signal, center: Point, fresh: f32) {
    let t = traffic_light::C3;
    let (side, color) = match signal {
        Signal::None => return,
        Signal::Red => (-1.0, t.red),
        Signal::Green => (1.0, t.green),
    };
    let lens = Point::new(center.x, center.y + side * t.height * LENS_GAP);
    p.glow(lens, t.glow, t.glow, color, t.glow_alpha * fresh);
}

/// 원점이 가운데인 세로 알약. 원본의 모서리는 원호가 아니라 이차 곡선이라 조금 더 각지다.
fn trace_pill(path: &mut IconBuilder<'_>, width: f32, height: f32) {
    let (x, y, r) = (width / 2.0, height / 2.0, width / 2.0);
    path.move_to(0.0, -y);
    path.quad_to(x, -y, x, r - y);
    path.line_to(x, y - r);
    path.quad_to(x, y, 0.0, y);
    path.quad_to(-x, y, -x, y - r);
    path.line_to(-x, r - y);
    path.quad_to(-x, -y, 0.0, -y);
    path.close();
}

fn draw_body(p: &mut Painter<'_>, center: Point, (rim, rim_width): (Rgba, f32)) {
    let t = traffic_light::C3;
    let body = Rect::new(center.x - t.width / 2.0, center.y - t.height / 2.0, t.width, t.height);
    // canvas 의 그림자는 그리는 것만큼 옅어진다.
    let shadow = color::SCRIM.alpha(SHADOW_ALPHA * t.body_alpha);
    p.soft_shadow(body, t.width / 2.0, t.shadow_y, t.shadow_blur, shadow);
    p.icon(center, t.body.alpha(t.body_alpha), None, |icon| {
        icon.fill(|path| trace_pill(path, t.width, t.height));
    });
    p.icon(center, rim, None, |icon| {
        icon.stroke(rim_width, Cap::Butt, |path| trace_pill(path, t.width, t.height));
    });
}

fn draw_lenses(p: &mut Painter<'_>, center: Point, lit: [bool; 3]) {
    let t = traffic_light::C3;
    for (i, (color, lit)) in [t.red, t.amber, t.green].into_iter().zip(lit).enumerate() {
        let lens = Point::new(center.x, center.y + (i as f32 - 1.0) * t.height * LENS_GAP);
        p.fill_circle(lens, t.lens, if lit { color } else { color.alpha(t.dim_alpha) });
        if lit {
            let shine = Point::new(lens.x - t.lens * 0.26, lens.y - t.lens * 0.26);
            p.fill_circle(shine, t.lens * 0.28, t.shine.alpha(t.shine_alpha));
        }
    }
}

/// 신호 감지를 멈춘 동안 렌즈를 눌러 두고 일시정지 표시를 얹는다.
fn draw_pause(p: &mut Painter<'_>, center: Point) {
    let t = traffic_light::C3;
    p.icon(center, t.body.alpha(t.paused_alpha), None, |icon| {
        icon.fill(|path| trace_pill(path, t.width - 4.0, t.height - 4.0));
    });
    for x in [center.x - 17.0, center.x + 7.0] {
        p.fill_rounded(Rect::new(x, center.y - 22.0, 10.0, 44.0), 2.0, t.pause);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layout::SpeedMemory;
    use crate::ui::testing::{fonts, ui};
    use model::{Device, UiSnapshot};
    use scene::Scene;

    const OFF: [bool; 3] = [false; 3];
    const RED: [bool; 3] = [true, false, false];
    const AMBER: [bool; 3] = [false, true, false];
    const GREEN: [bool; 3] = [false, false, true];

    fn assist(color: AssistColor, action: AssistAction) -> Option<SignalAssist> {
        Some(SignalAssist { color, action, stale: false })
    }

    #[test]
    fn the_seen_signal_wins_over_the_assist() {
        let lit = |signal, assist| lit_lenses(&TrafficSignal { signal, paused: false, assist });
        let stop = assist(AssistColor::Red, AssistAction::Stop);
        assert_eq!(lit(Signal::Red, None), RED);
        assert_eq!(lit(Signal::Green, stop), GREEN);
        assert_eq!(lit(Signal::None, stop), RED);
        assert_eq!(lit(Signal::None, assist(AssistColor::None, AssistAction::Caution)), AMBER);
        assert_eq!(lit(Signal::None, assist(AssistColor::Amber, AssistAction::None)), AMBER);
        assert_eq!(lit(Signal::None, assist(AssistColor::Green, AssistAction::Go)), GREEN);
        // 색만 알고 하려는 동작이 없으면 테두리만 물든다.
        assert_eq!(lit(Signal::None, assist(AssistColor::Red, AssistAction::None)), OFF);
    }

    #[test]
    fn nothing_is_lit_while_paused() {
        for signal in [Signal::None, Signal::Red, Signal::Green] {
            let assist = assist(AssistColor::Red, AssistAction::Stop);
            assert_eq!(lit_lenses(&TrafficSignal { signal, paused: true, assist }), OFF);
        }
    }

    #[test]
    fn the_rim_tells_what_the_assist_saw() {
        let t = traffic_light::C3;
        assert_eq!(rim(None), (t.rim.alpha(t.rim_alpha), t.rim_width));
        assert_eq!(rim(assist(AssistColor::Amber, AssistAction::None)), (t.amber, t.assist_width));
        let held = SignalAssist { color: AssistColor::Red, action: AssistAction::Stop, stale: true };
        assert_eq!(rim(Some(held)).0, t.red.alpha(t.stale_alpha));
    }

    #[test]
    fn the_light_appears_only_with_a_reason() {
        let fonts = fonts();
        let count = |change: fn(&mut model::Navigation)| {
            let mut now = UiSnapshot::default();
            change(&mut now.navigation);
            let ui = ui(&now, Device::C3, 0.0, &fonts);
            let layout = Layout::new(&ui, &mut SpeedMemory::default());
            let mut scene = Scene::default();
            TrafficLight::default().draw(&ui, &layout, &mut Painter::new(&mut scene));
            scene.items.len()
        };
        assert_eq!(count(|_| {}), 0);
        assert!(count(|n| n.signal = Signal::Red) > 0);
        assert!(count(|n| n.carrot_signal = Signal::Green) > 0);
        assert!(count(|n| n.signal_assist = Some(SignalAssist::default())) > 0);
        assert!(count(|n| n.signal_paused = true) > 0);
    }
}
