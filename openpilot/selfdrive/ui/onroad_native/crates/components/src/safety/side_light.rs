//! 화면 양옆에서 번지는 빛. 방향지시등은 초록으로 깜박이고 BSD 는 노랑이나 빨강으로 켜져 있다.

use core::f32::consts::PI;

use model::{Blindspot, Sides};
use scene::{Axis, Painter, Point, Rect, Rgba};

use super::blindspot::Spot;
use crate::state::blindspot_color;
use crate::tokens::{motion, side_light};
use crate::{Shown, Stay, Ui, ease_out};

/// 한쪽 빛이 무엇을 알리는지.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Signal {
    Blindspot(Blindspot, Shown),
    Blinker,
}

/// 차가 옆에 있다는 사실이 방향지시등보다 먼저다. 사라지는 중에는 방향지시등에 자리를 넘긴다.
pub fn resolve(spot: Option<(Blindspot, Shown)>, blinking: bool) -> Option<Signal> {
    match spot {
        Some((source, shown)) if shown.on || !blinking => Some(Signal::Blindspot(source, shown)),
        _ => blinking.then_some(Signal::Blinker),
    }
}

/// 방향지시등의 한 번 깜박임. 화면에서 되풀이되는 움직임은 이것뿐이다.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Blink {
    progress: f32,
    strength: f32,
}

impl Blink {
    fn at(time: f64) -> Self {
        let u = (time * f64::from(motion::BLINKER_HZ)).rem_euclid(1.0) as f32 / motion::BLINKER_DUTY;
        Self { progress: u.min(1.0), strength: if u < 1.0 { (u * PI).sin() } else { 0.0 } }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Edge {
    Left,
    Right,
}

impl Edge {
    fn x(self, ui: &Ui<'_>) -> f32 {
        match self {
            Self::Left => 0.0,
            Self::Right => ui.width(),
        }
    }
}

#[derive(Debug, Default)]
pub struct SideLight {
    spots: Sides<(Spot, Stay<Blindspot>)>,
}

impl SideLight {
    pub fn draw(&mut self, ui: &Ui<'_>, p: &mut Painter<'_>) {
        let car = &ui.now.car;
        for (edge, source, blinking, (held, stay)) in [
            (Edge::Left, car.blindspot.left, car.blinker.left, &mut self.spots.left),
            (Edge::Right, car.blindspot.right, car.blinker.right, &mut self.spots.right),
        ] {
            let spot = stay.follow(ui, held.follow(ui, source));
            match resolve(spot.map(|(source, shown)| (*source, shown)), blinking) {
                Some(Signal::Blindspot(source, shown)) => {
                    draw_blindspot(ui, edge, blindspot_color(source), shown, p);
                }
                Some(Signal::Blinker) => draw_blinker(ui, edge, Blink::at(ui.time), p),
                None => {}
            }
        }
    }
}

/// 옆 차가 뒤에서 다가와 앞으로 빠지듯, 켜질 때 아래에서 차오르고 꺼질 때 위로 빠져나간다.
fn draw_blindspot(ui: &Ui<'_>, edge: Edge, color: Rgba, shown: Shown, p: &mut Painter<'_>) {
    let t = side_light::get(ui.device);
    let strength = t.blindspot_alpha * shown.presence();
    if strength <= 0.01 {
        return;
    }
    let Some(flow) = shown.flow else {
        draw_wash(ui, edge, color, Wash { center: 0.5, stretch: 1.0, strength, gain: 1.05 }, p);
        return;
    };
    let u = ease_out(flow);
    let (center, stretch, pass) = match shown.on {
        true => (0.92 - 0.42 * u, 0.45 + 0.55 * u, 1.0 - 0.85 * u),
        false => (0.5 - 0.42 * u, 1.0 - 0.5 * u, 0.5 - 0.5 * u),
    };
    draw_wash(ui, edge, color, Wash { center, stretch, strength, gain: 1.05 }, p);
    let (x, height) = (edge.x(ui), ui.height());
    let passing = t.pass_alpha * (PI * (flow + 0.08).min(1.0)).sin();
    p.glow(Point::new(x, height * pass), t.reach * 0.62, height * 0.2, color, passing);
}

fn draw_blinker(ui: &Ui<'_>, edge: Edge, blink: Blink, p: &mut Painter<'_>) {
    let t = side_light::get(ui.device);
    let strength = if blink.strength > 0.02 { t.blinker_alpha * blink.strength } else { 0.0 };
    if strength <= 0.01 {
        return;
    }
    draw_wash(ui, edge, t.blinker, Wash { center: 0.5, stretch: 1.0, strength, gain: 0.95 }, p);
    if ui.calm {
        return;
    }
    // 안쪽에서 바깥으로 흐르는 빛이 방향을 알린다.
    let inside = (1.0 - ease_out(blink.progress)) * t.reach * 1.5;
    let x = match edge {
        Edge::Left => inside,
        Edge::Right => ui.width() - inside,
    };
    let height = ui.height();
    let sweep = t.sweep_alpha * blink.strength;
    p.glow(Point::new(x, height / 2.0), t.reach * 0.55, height * 0.3, t.blinker, sweep);
}

/// 번지는 빛의 자리와 세기. 자리와 길이는 화면 높이 대비다.
struct Wash {
    center: f32,
    stretch: f32,
    strength: f32,
    gain: f32,
}

/// 넓은 번짐과 화면 끝의 밝은 결.
fn draw_wash(ui: &Ui<'_>, edge: Edge, color: Rgba, wash: Wash, p: &mut Painter<'_>) {
    let t = side_light::get(ui.device);
    let (x, height) = (edge.x(ui), ui.height());
    let Wash { center, stretch, strength, gain } = wash;
    p.glow(Point::new(x, height * center), t.reach, height * 0.56 * stretch, color, strength * gain);

    let clear = color.alpha(0.0);
    let side = color.alpha((strength * 1.9).min(0.95));
    let middle = color.alpha((strength * 2.1).min(1.0));
    let left = if edge == Edge::Left { x } else { x - t.rim };
    let rim = Rect::new(left, height * (center - 0.38 * stretch), t.rim, height * 0.76 * stretch);
    p.fade_rect(rim, Axis::Down, &[(0.0, clear), (0.28, side), (0.5, middle), (0.72, side), (1.0, clear)]);
}

#[cfg(test)]
mod tests {
    use super::*;

    const CAR: Blindspot = Blindspot { oem: true, vision: false };

    #[test]
    fn a_car_beside_wins_over_the_blinker_until_it_leaves() {
        let shown = |on| Shown { on, k: 0.5, flow: Some(0.2) };
        assert_eq!(resolve(None, false), None);
        assert_eq!(resolve(None, true), Some(Signal::Blinker));
        assert_eq!(resolve(Some((CAR, shown(true))), true), Some(Signal::Blindspot(CAR, shown(true))));
        assert_eq!(resolve(Some((CAR, shown(false))), true), Some(Signal::Blinker));
        assert_eq!(resolve(Some((CAR, shown(false))), false), Some(Signal::Blindspot(CAR, shown(false))));
    }

    #[test]
    fn the_blinker_rests_between_blinks() {
        let period = 1.0 / f64::from(motion::BLINKER_HZ);
        let lit = period * f64::from(motion::BLINKER_DUTY);
        assert!(Blink::at(7.0 * period + lit / 2.0).strength > 0.99);
        assert_eq!(Blink::at(7.0 * period + lit * 1.2), Blink { progress: 1.0, strength: 0.0 });
    }
}
