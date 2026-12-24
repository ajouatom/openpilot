//! 타이어 공기압. 당근을 차로 보고 네 바퀴 자리에 적는다.

use scene::{Painter, Rgba};

use crate::layout::{CarrotCorner, Row};
use crate::tokens::{carrot_mark, tire_pressure};
use crate::{Look, Ui, round};

/// 적을 글자와 색. 낮은 바퀴만 빨강이고 믿기 어려운 값은 적지 않는다.
pub fn resolve(psi: f32) -> (Row, Rgba) {
    use core::fmt::Write;
    let t = tire_pressure::C3;
    let mut text = Row::new();
    if !(t.min..=t.max).contains(&psi) {
        text.push_str("--");
        return (text, t.empty);
    }
    // 두 자리 수라 자리가 모자라지 않는다.
    let _ = write!(text, "{}", round(psi));
    (text, if psi < t.low_limit { t.low } else { t.color })
}

pub fn draw(ui: &Ui<'_>, p: &mut Painter<'_>) {
    let corner = CarrotCorner::new(ui);
    let Some(tires) = ui.now.car.tires.filter(|_| corner.has_pressure) else { return };
    let t = tire_pressure::C3;
    let reach = carrot_mark::C3.size / 2.0 + t.gap;
    for (pair, shift) in [(tires.front, t.top_offset), (tires.rear, t.bottom_offset)] {
        for (psi, is_left) in [(pair.left, true), (pair.right, false)] {
            let (text, color) = resolve(psi);
            let look = Look::text(t.size, color);
            let (x, look) = if is_left { (corner.x - reach, look.right()) } else { (corner.x + reach, look) };
            ui.number(p, &text, x, corner.y + shift, look);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_a_low_tire_is_red_and_odd_values_are_blank() {
        let t = tire_pressure::C3;
        for (psi, text, color) in [
            (36.4, "36", t.color),
            (31.0, "31", t.color),
            (30.9, "31", t.low),
            (4.9, "--", t.empty),
            (60.1, "--", t.empty),
            (f32::NAN, "--", t.empty),
        ] {
            let shown = resolve(psi);
            assert_eq!((shown.0.as_str(), shown.1), (text, color), "{psi}");
        }
    }
}
