//! 신호등. 카메라가 본 신호를 세 칸 신호등으로 그린다. 색을 구별하기 어려워도 켜진 자리로 읽힌다.

use model::{AssistAction, AssistColor, Signal};
use scene::{Cap, IconBuilder, Painter, Point, Rect};

use crate::layout::Layout;
use crate::state::TrafficSignal;
use crate::tokens::{color, traffic_light};
use crate::{Settle, Settled, Ui, lerp};

/// 전체 높이 대비 렌즈 사이
const LENS_GAP: f32 = 0.29;
const SHADOW_ALPHA: f32 = 0.82;
/// 신호 보조가 노랑만 보고 할 일을 정하지 못한 상태를 받아들이기까지(초)
const WAIT_MIXED: f32 = 1.2;

/// 지금 알릴 것 하나. 여러 근거를 하나로 줄여야 등이 오락가락하지 않는다.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Seen {
    Nothing,
    /// 신호등은 있는데 색을 모른다
    Mixed,
    Paused,
    Red,
    Amber,
    Green,
}

impl Seen {
    /// 카메라가 본 색이 먼저고, 없으면 신호 보조가 본 색, 그다음은 하려는 동작이다.
    fn of(state: Option<TrafficSignal>) -> Self {
        let Some(state) = state else { return Self::Nothing };
        match (state.signal, state.assist) {
            _ if state.paused => Self::Paused,
            (Signal::Red, _) => Self::Red,
            (Signal::Green, _) => Self::Green,
            (Signal::None, None) => Self::Nothing,
            (Signal::None, Some(assist)) => match (assist.color, assist.action) {
                (AssistColor::Red, _) => Self::Red,
                (AssistColor::Green, _) => Self::Green,
                (_, AssistAction::Stop) => Self::Red,
                (_, AssistAction::Caution) => Self::Amber,
                (_, AssistAction::Go) => Self::Green,
                (AssistColor::Amber, AssistAction::None) => Self::Mixed,
                (AssistColor::None, AssistAction::None) => Self::Nothing,
            },
        }
    }

    /// 빨강은 바로, 초록과 노랑은 확실할 때, 놓친 것은 오래 이어질 때만 받아들인다.
    fn wait(self) -> f32 {
        let t = traffic_light::C3;
        match self {
            Self::Nothing => t.wait_lost,
            Self::Mixed => WAIT_MIXED,
            Self::Paused => t.wait_pause,
            Self::Red => t.wait_red,
            Self::Amber | Self::Green => t.wait_color,
        }
    }

    fn presence(self) -> f32 {
        if self == Self::Nothing { 0.0 } else { 1.0 }
    }
}

#[derive(Debug, Default)]
pub struct TrafficLight {
    seen: Settle<Seen>,
}

impl TrafficLight {
    pub fn draw(&mut self, ui: &Ui<'_>, layout: &Layout, p: &mut Painter<'_>) {
        let now = self.follow(ui);
        let shown = lerp(now.from.presence(), now.value.presence(), now.k);
        let Some(block) = layout.guide.as_ref().filter(|_| shown > 0.01) else { return };
        let p = &mut p.faded(shown);
        draw_glow(p, block.light, &now);
        draw_body(p, block.light);
        draw_lenses(p, block.light, &now);
        draw_pause(p, block.light, now.in_turn(Seen::Paused));
    }

    /// 신호를 놓친 뒤 잠깐 남아 있는 동안에도 자리를 차지한다.
    pub fn is_shown(&self) -> bool {
        self.seen.value().is_some_and(|seen| seen != Seen::Nothing)
    }

    fn follow(&mut self, ui: &Ui<'_>) -> Settled<Seen> {
        let seen = Seen::of(TrafficSignal::of(&ui.now.navigation));
        // 색을 모르게 된 것만으로 알던 색을 지우지 않는다.
        let held = self.seen.value().filter(|held| seen == Seen::Mixed && *held != Seen::Nothing);
        self.seen.follow(ui, held.unwrap_or(seen), Seen::wait, traffic_light::C3.fade)
    }
}

fn lens(center: Point, row: f32) -> Point {
    Point::new(center.x, center.y + row * traffic_light::C3.height * LENS_GAP)
}

/// 켜져 있는 동안 렌즈 둘레가 은은하게 빛난다.
fn draw_glow(p: &mut Painter<'_>, center: Point, now: &Settled<Seen>) {
    let t = traffic_light::C3;
    for (seen, color, row) in [(Seen::Red, t.red, -1.0), (Seen::Green, t.green, 1.0)] {
        p.glow(lens(center, row), t.glow, t.glow, color, t.glow_alpha * now.in_turn(seen));
    }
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

fn draw_body(p: &mut Painter<'_>, center: Point) {
    let t = traffic_light::C3;
    let body = Rect::new(center.x - t.width / 2.0, center.y - t.height / 2.0, t.width, t.height);
    // canvas 의 그림자는 그리는 것만큼 옅어진다.
    let shadow = color::SCRIM.alpha(SHADOW_ALPHA * t.body_alpha);
    p.soft_shadow(body, t.width / 2.0, t.shadow_y, t.shadow_blur, shadow);
    p.icon(center, t.body.alpha(t.body_alpha), None, |icon| {
        icon.fill(|path| trace_pill(path, t.width, t.height));
    });
    p.icon(center, t.rim.alpha(t.rim_alpha), None, |icon| {
        icon.stroke(t.rim_width, Cap::Butt, |path| trace_pill(path, t.width, t.height));
    });
}

fn draw_lenses(p: &mut Painter<'_>, center: Point, now: &Settled<Seen>) {
    let t = traffic_light::C3;
    let lenses = [(Seen::Red, t.red), (Seen::Amber, t.amber), (Seen::Green, t.green)];
    for (row, (seen, color)) in [-1.0, 0.0, 1.0].into_iter().zip(lenses) {
        let (lens, lit) = (lens(center, row), now.in_turn(seen));
        p.fill_circle(lens, t.lens, color.alpha(t.dim_alpha));
        if lit > 0.0 {
            p.fill_circle(lens, t.lens * t.lit_scale, color.alpha(lit));
            let shine = Point::new(lens.x - t.lens * 0.26, lens.y - t.lens * 0.26);
            p.fill_circle(shine, t.lens * 0.28, t.shine.alpha(t.shine_alpha * lit));
        }
    }
}

/// 신호 감지를 멈춘 동안 렌즈를 눌러 두고 일시정지 표시를 얹는다. `k`는 보일 정도다.
fn draw_pause(p: &mut Painter<'_>, center: Point, k: f32) {
    if k <= 0.0 {
        return;
    }
    let t = traffic_light::C3;
    p.icon(center, t.body.alpha(t.paused_alpha * k), None, |icon| {
        icon.fill(|path| trace_pill(path, t.width - 4.0, t.height - 4.0));
    });
    for x in [center.x - 17.0, center.x + 7.0] {
        p.fill_rounded(Rect::new(x, center.y - 22.0, 10.0, 44.0), 2.0, t.pause.alpha(k));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layout::SpeedMemory;
    use crate::ui::testing::{fonts, ui};
    use model::{Device, Navigation, SignalAssist, UiSnapshot};
    use scene::Scene;

    fn assist(color: AssistColor, action: AssistAction) -> Option<SignalAssist> {
        Some(SignalAssist { color, action, stale: false })
    }

    #[test]
    fn the_seen_signal_wins_over_the_assist() {
        let seen = |signal, assist| Seen::of(Some(TrafficSignal { signal, paused: false, assist }));
        let stop = assist(AssistColor::Red, AssistAction::Stop);
        assert_eq!(seen(Signal::Red, None), Seen::Red);
        assert_eq!(seen(Signal::Green, stop), Seen::Green);
        assert_eq!(seen(Signal::None, stop), Seen::Red);
        assert_eq!(seen(Signal::None, assist(AssistColor::Red, AssistAction::None)), Seen::Red);
        assert_eq!(seen(Signal::None, assist(AssistColor::None, AssistAction::Caution)), Seen::Amber);
        assert_eq!(seen(Signal::None, assist(AssistColor::Amber, AssistAction::None)), Seen::Mixed);
        assert_eq!(seen(Signal::None, assist(AssistColor::None, AssistAction::Go)), Seen::Green);
        assert_eq!(seen(Signal::None, assist(AssistColor::None, AssistAction::None)), Seen::Nothing);
        let paused = TrafficSignal { signal: Signal::Red, paused: true, assist: stop };
        assert_eq!(Seen::of(Some(paused)), Seen::Paused);
    }

    /// 20 Hz 로 이어 보여 주고 마지막에 켜진 색을 준다.
    fn after(light: &mut TrafficLight, from: f64, frames: u32, signal: impl Fn(u32) -> Signal) -> Seen {
        let fonts = fonts();
        let mut last = Seen::Nothing;
        for i in 0..frames {
            let mut now = UiSnapshot::default();
            now.navigation.signal = signal(i);
            last = light.follow(&ui(&now, Device::C3, from + f64::from(i) * 0.05, &fonts)).value;
        }
        last
    }

    #[test]
    fn a_lost_or_jumping_signal_does_not_blink() {
        let mut light = TrafficLight::default();
        assert_eq!(after(&mut light, 0.0, 10, |_| Signal::Red), Seen::Red);
        // 한 장씩 빠져도, 1초 놓쳐도 그대로다.
        let blinking = |i: u32| if i.is_multiple_of(2) { Signal::None } else { Signal::Red };
        assert_eq!(after(&mut light, 0.5, 40, blinking), Seen::Red);
        assert_eq!(after(&mut light, 2.5, 20, |_| Signal::None), Seen::Red);
        assert_eq!(after(&mut light, 3.5, 6, |_| Signal::Green), Seen::Red);
        assert_eq!(after(&mut light, 3.8, 6, |_| Signal::Green), Seen::Green);
        assert_eq!(after(&mut light, 4.1, 45, |_| Signal::None), Seen::Nothing);
    }

    #[test]
    fn the_light_appears_only_with_a_reason() {
        let fonts = fonts();
        let count = |change: fn(&mut Navigation)| {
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
        assert!(count(|n| n.signal_paused = true) > 0);
    }
}
